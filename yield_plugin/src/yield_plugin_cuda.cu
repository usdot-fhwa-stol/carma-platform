/*
 * Copyright (C) 2026 LEIDOS.
 *
 * Licensed under the Apache License, Version 2.0 (the "License"); you may not
 * use this file except in compliance with the License. You may obtain a copy of
 * the License at
 *
 * http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS, WITHOUT
 * WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied. See the
 * License for the specific language governing permissions and limitations under
 * the License.
 */

#include "yield_plugin/yield_plugin_cuda.cuh"

#include <cuda_runtime.h>
#include <float.h>
#include <stdexcept>
#include <algorithm>
#include <cstdio>
#include <cstring>
#include <mutex>
#include <string>

namespace yield_plugin
{

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------

#define CUDA_CHECK(call)                                                      \
  do {                                                                        \
    cudaError_t _err = (call);                                                \
    if (_err != cudaSuccess) {                                                \
      throw std::runtime_error(                                               \
        std::string("CUDA error in " __FILE__ " line ") +                    \
        std::to_string(__LINE__) + ": " + cudaGetErrorString(_err));         \
    }                                                                         \
  } while (0)

// Atomic float minimum via CAS (CUDA lacks a native version for float).
__device__ static void atomic_min_f(float* __restrict__ addr, float val)
{
  int* addr_i = reinterpret_cast<int*>(addr);
  int  old    = *addr_i;
  int  assumed;
  do {
    assumed = old;
    if (__int_as_float(assumed) <= val) return;
    old = atomicCAS(addr_i, assumed, __float_as_int(val));
  } while (old != assumed);
}

// ---------------------------------------------------------------------------
// Kernel
// ---------------------------------------------------------------------------

/**
 * Each thread handles one (ego_segment i, obstacle_segment j) pair for one
 * object.
 *
 * Grid dims:
 *   x → ego segments   (blockIdx.x * blockDim.x + threadIdx.x)
 *   y → obs segments   (blockIdx.y * blockDim.y + threadIdx.y)
 *   z → object index   (blockIdx.z, one block layer per object)
 *
 * For the overlapping time window [overlap_start_t, overlap_end_t] the two
 * endpoints move linearly.  Relative displacement is therefore also linear:
 *
 *   relative_position(s) = (rel_pos_x + rel_vel_x*s, rel_pos_y + rel_vel_y*s),
 *   s ∈ [0, overlap_duration]
 *
 * Squared distance is a convex quadratic in s; its minimum is found
 * analytically and clamped to [0, overlap_duration].  A collision is recorded
 * when the minimum squared distance is ≤ collision_radius².
 *
 * The earliest collision time per object is stored via an atomic float min.
 */
__global__ void collision_kernel(
  const float* __restrict__ ego_x,
  const float* __restrict__ ego_y,
  const float* __restrict__ ego_t,
  int                        n_ego,
  const float* __restrict__ obs_x,
  const float* __restrict__ obs_y,
  const float* __restrict__ obs_t,
  const int*   __restrict__ obs_offsets,
  const int*   __restrict__ obs_sizes,
  float                      collision_radius_sq,
  int                        n_objects,
  float*       __restrict__ out_collision_t   // FLT_MAX = no collision
)
{
  const int ego_i = static_cast<int>(blockIdx.x) * blockDim.x + threadIdx.x;
  const int obs_j = static_cast<int>(blockIdx.y) * blockDim.y + threadIdx.y;
  const int obj   = static_cast<int>(blockIdx.z);

  if (obj >= n_objects)   return;
  if (ego_i >= n_ego - 1) return;

  const int n_obs = obs_sizes[obj];
  if (obs_j >= n_obs - 1) return;

  const int base = obs_offsets[obj];

  // Ego segment endpoints
  const float ego_seg_start_x = ego_x[ego_i],     ego_seg_start_y = ego_y[ego_i],     ego_seg_start_t = ego_t[ego_i];
  const float ego_seg_end_x   = ego_x[ego_i + 1], ego_seg_end_y   = ego_y[ego_i + 1], ego_seg_end_t   = ego_t[ego_i + 1];

  // Obstacle segment endpoints
  const float obj_seg_start_x = obs_x[base + obs_j],     obj_seg_start_y = obs_y[base + obs_j],     obj_seg_start_t = obs_t[base + obs_j];
  const float obj_seg_end_x   = obs_x[base + obs_j + 1], obj_seg_end_y   = obs_y[base + obs_j + 1], obj_seg_end_t   = obs_t[base + obs_j + 1];

  // Temporal overlap between the two segments
  const float overlap_start_t = fmaxf(ego_seg_start_t, obj_seg_start_t);
  const float overlap_end_t   = fminf(ego_seg_end_t, obj_seg_end_t);
  if (overlap_start_t >= overlap_end_t) return;

  const float ego_seg_duration = ego_seg_end_t - ego_seg_start_t;
  const float obj_seg_duration = obj_seg_end_t - obj_seg_start_t;
  if (ego_seg_duration < 1e-6f || obj_seg_duration < 1e-6f) return;

  // Velocities
  const float ego_vel_x = (ego_seg_end_x - ego_seg_start_x) / ego_seg_duration;
  const float ego_vel_y = (ego_seg_end_y - ego_seg_start_y) / ego_seg_duration;
  const float obj_vel_x = (obj_seg_end_x - obj_seg_start_x) / obj_seg_duration;
  const float obj_vel_y = (obj_seg_end_y - obj_seg_start_y) / obj_seg_duration;

  // Positions at the start of the overlap window
  const float ego_interp_ratio = (overlap_start_t - ego_seg_start_t) / ego_seg_duration;
  const float ego_pos_x = ego_seg_start_x + ego_interp_ratio * (ego_seg_end_x - ego_seg_start_x);
  const float ego_pos_y = ego_seg_start_y + ego_interp_ratio * (ego_seg_end_y - ego_seg_start_y);

  const float obj_interp_ratio = (overlap_start_t - obj_seg_start_t) / obj_seg_duration;
  const float obj_pos_x = obj_seg_start_x + obj_interp_ratio * (obj_seg_end_x - obj_seg_start_x);
  const float obj_pos_y = obj_seg_start_y + obj_interp_ratio * (obj_seg_end_y - obj_seg_start_y);

  // Relative position at the start of the overlap window, and relative velocity
  const float rel_pos_x = ego_pos_x - obj_pos_x;
  const float rel_pos_y = ego_pos_y - obj_pos_y;
  const float rel_vel_x = ego_vel_x - obj_vel_x;
  const float rel_vel_y = ego_vel_y - obj_vel_y;
  const float overlap_duration = overlap_end_t - overlap_start_t;

  // Minimise dist²(s) = (rel_pos_x + rel_vel_x*s)² + (rel_pos_y + rel_vel_y*s)²  for s ∈ [0, overlap_duration]
  // d/ds = 0  →  s* = -(rel_pos_x*rel_vel_x + rel_pos_y*rel_vel_y) / (rel_vel_x²+rel_vel_y²)
  const float rel_speed_sq = rel_vel_x * rel_vel_x + rel_vel_y * rel_vel_y;
  float closest_approach_offset_t;
  if (rel_speed_sq < 1e-10f) {
    closest_approach_offset_t = 0.0f;
  } else {
    closest_approach_offset_t = -(rel_pos_x * rel_vel_x + rel_pos_y * rel_vel_y) / rel_speed_sq;
    closest_approach_offset_t = fmaxf(0.0f, fminf(overlap_duration, closest_approach_offset_t));
  }

  const float closest_rel_x  = rel_pos_x + rel_vel_x * closest_approach_offset_t;
  const float closest_rel_y  = rel_pos_y + rel_vel_y * closest_approach_offset_t;
  const float closest_dist_sq = closest_rel_x * closest_rel_x + closest_rel_y * closest_rel_y;

  if (closest_dist_sq <= collision_radius_sq) {
    atomic_min_f(&out_collision_t[obj], overlap_start_t + closest_approach_offset_t);
  }
}

// ---------------------------------------------------------------------------
// Host wrapper
// ---------------------------------------------------------------------------

namespace
{

// Buffers and stream reused by every call. Each blocking CUDA call can wait a
// full GPU time slice when another process (e.g. a simulator) is using the GPU,
// so a check is kept to one upload, one kernel and one download queued on a
// private stream, followed by a single wait.
struct CudaWorkspace
{
  std::mutex   mutex;              // planning callbacks may run on a multi-threaded executor
  cudaStream_t stream = nullptr;
  char*        host   = nullptr;   // pinned (page-locked) host buffer: lets copies be queued without blocking
  char*        device = nullptr;   // device buffer with the same layout as host
  size_t       capacity = 0;       // bytes, same for both buffers

  // 64 KiB holds the ego trajectory plus roughly 100 objects, so the warmup call
  // normally allocates everything and later calls never allocate.
  static constexpr size_t kMinCapacity = 64 * 1024;

  // 128 times kMinCapacity: far more than any real scene needs. Doubling stops
  // here, and growing past it logs a warning.
  static constexpr size_t kWarnCapacity = 8 * 1024 * 1024;

  void reserve(size_t bytes)
  {
    if (stream == nullptr) {
      // Non-blocking: this stream never waits on (or holds up) work queued on the default stream
      CUDA_CHECK(cudaStreamCreateWithFlags(&stream, cudaStreamNonBlocking));
    }
    if (bytes <= capacity) {
      return;
    }
    // Rare (more objects than any earlier call): free and reallocate both buffers.
    // Doubling keeps reallocations few if the object count keeps growing. It is
    // capped at kWarnCapacity, so a request beyond that gets exactly what it needs.
    const size_t new_capacity = std::max({bytes, std::min({2 * capacity, kWarnCapacity}), kMinCapacity});
    if (new_capacity > kWarnCapacity) {
      // This library has no ROS dependency, so the warning goes to stderr
      std::fprintf(stderr,
        "[WARN] [yield_plugin]: GPU collision buffers growing to %zu KiB, above the expected "
        "maximum of %zu KiB. Check how many objects and predicted states are being checked.\n",
        (new_capacity + 1023) / 1024, kWarnCapacity / 1024);
    }
    cudaFreeHost(host);
    cudaFree(device);
    host = nullptr;
    device = nullptr;
    capacity = 0;
    CUDA_CHECK(cudaMallocHost(&host, new_capacity));
    CUDA_CHECK(cudaMalloc(&device, new_capacity));
    capacity = new_capacity;
  }
};

// Deliberately never destroyed: freeing CUDA memory during static destruction can
// crash once the CUDA runtime has been unloaded. The driver releases it at process exit.
CudaWorkspace& workspace()
{
  static CudaWorkspace* const ws = new CudaWorkspace();
  return *ws;
}

}  // namespace

std::vector<CudaCollisionResult> cuda_check_all_collisions(
  const std::vector<CudaPoint>& ego_pts,
  const std::vector<CudaPoint>& obs_pts_flat,
  const std::vector<int>&       obs_offsets,
  const std::vector<int>&       obs_sizes,
  float                         collision_radius)
{
  const int n_ego    = static_cast<int>(ego_pts.size());
  const int n_objects = static_cast<int>(obs_sizes.size());

  std::vector<CudaCollisionResult> results(n_objects);

  if (n_ego < 2 || n_objects == 0 || obs_pts_flat.empty()) {
    return results;
  }

  const int total_obs    = static_cast<int>(obs_pts_flat.size());
  const int max_obs_size = *std::max_element(obs_sizes.begin(), obs_sizes.end());

  // A segment needs two points. With fewer, no object can collide, and the grid's
  // y dimension below would be 0, which CUDA rejects ("invalid configuration argument").
  if (max_obs_size < 2) {
    return results;
  }

  // Everything travels in one buffer of 4-byte words, so it takes one upload:
  // [ego_x | ego_y | ego_t | obs_x | obs_y | obs_t | out_t | obs_offsets | obs_sizes]
  // The *_at values below are word indices into that buffer. obs_offsets and
  // obs_sizes are ints stored in the same buffer (same size as a float).
  static_assert(sizeof(float) == 4 && sizeof(int) == 4, "packed layout assumes 4-byte float and int");
  const size_t ego_x_at   = 0;
  const size_t ego_y_at   = ego_x_at + n_ego;
  const size_t ego_t_at   = ego_y_at + n_ego;
  const size_t obs_x_at   = ego_t_at + n_ego;
  const size_t obs_y_at   = obs_x_at + total_obs;
  const size_t obs_t_at   = obs_y_at + total_obs;
  const size_t out_at     = obs_t_at + total_obs;
  const size_t offsets_at = out_at + n_objects;
  const size_t sizes_at   = offsets_at + n_objects;
  const size_t total_bytes = (sizes_at + n_objects) * sizeof(float);

  // The buffers are shared by all calls, so the lock is held until the results are read below
  CudaWorkspace& ws = workspace();
  std::lock_guard<std::mutex> lock(ws.mutex);
  ws.reserve(total_bytes);

  // Fill the pinned buffer directly. It is safe to overwrite: the previous call
  // waited for its upload and download to finish before returning.
  float* const host_words = reinterpret_cast<float*>(ws.host);
  for (int i = 0; i < n_ego; ++i) {
    host_words[ego_x_at + i] = ego_pts[i].x;
    host_words[ego_y_at + i] = ego_pts[i].y;
    host_words[ego_t_at + i] = ego_pts[i].t;
  }
  for (int i = 0; i < total_obs; ++i) {
    host_words[obs_x_at + i] = obs_pts_flat[i].x;
    host_words[obs_y_at + i] = obs_pts_flat[i].y;
    host_words[obs_t_at + i] = obs_pts_flat[i].t;
  }
  std::fill(host_words + out_at, host_words + out_at + n_objects, FLT_MAX);  // "no collision"
  std::memcpy(host_words + offsets_at, obs_offsets.data(), n_objects * sizeof(int));
  std::memcpy(host_words + sizes_at,   obs_sizes.data(),   n_objects * sizeof(int));

  float* const device_words = reinterpret_cast<float*>(ws.device);

  // 16×16 tile; z-dim = one slice per object
  constexpr int TILE = 16;
  const dim3 block(TILE, TILE, 1);
  const dim3 grid(
    static_cast<unsigned>((n_ego - 1   + TILE - 1) / TILE),
    static_cast<unsigned>((max_obs_size - 1 + TILE - 1) / TILE),
    static_cast<unsigned>(n_objects));

  try {
    // Queue upload, kernel and download; the stream runs them in order on the GPU,
    // so the CPU waits only once, at the end. Because the source is pinned memory,
    // this copy is only queued here and the call returns immediately.
    CUDA_CHECK(cudaMemcpyAsync(ws.device, ws.host, total_bytes, cudaMemcpyHostToDevice, ws.stream));

    collision_kernel<<<grid, block, 0, ws.stream>>>(
      device_words + ego_x_at, device_words + ego_y_at, device_words + ego_t_at, n_ego,
      device_words + obs_x_at, device_words + obs_y_at, device_words + obs_t_at,
      reinterpret_cast<const int*>(device_words + offsets_at),
      reinterpret_cast<const int*>(device_words + sizes_at),
      collision_radius * collision_radius,
      n_objects,
      device_words + out_at);
    // Catches a rejected launch (e.g. an invalid grid); errors while the kernel
    // runs are reported by cudaStreamSynchronize below.
    CUDA_CHECK(cudaGetLastError());

    // Only the per-object results come back
    CUDA_CHECK(cudaMemcpyAsync(host_words + out_at, device_words + out_at, n_objects * sizeof(float),
                               cudaMemcpyDeviceToHost, ws.stream));

    // The only wait: returns once upload, kernel and download have all run. With
    // blocking sync (see cuda_is_available) the thread sleeps here instead of spinning.
    CUDA_CHECK(cudaStreamSynchronize(ws.stream));
  } catch (...) {
    // Let queued work finish before the buffers are reused by the next call
    cudaStreamSynchronize(ws.stream);
    throw;
  }

  // out_t still at FLT_MAX means no segment pair of that object came within the radius
  for (int k = 0; k < n_objects; ++k) {
    if (host_words[out_at + k] < FLT_MAX) {
      results[k].has_collision    = true;
      results[k].collision_t_norm = host_words[out_at + k];
    }
  }
  return results;
}

bool cuda_is_available()
{
  // Checked once per process. This runs before anything else touches CUDA, which
  // is when the wait mode has to be chosen: it applies when the context is created.
  static const bool available = [] {
    int count = 0;
    if (cudaGetDeviceCount(&count) != cudaSuccess || count == 0) {
      cudaGetLastError();  // clear the error so a later cudaGetLastError() does not report it
      return false;
    }
    // Sleep while waiting for the GPU instead of spinning a CPU core
    cudaSetDeviceFlags(cudaDeviceScheduleBlockingSync);
    cudaGetLastError();  // as above, in case another component already created the context
    return true;
  }();
  return available;
}

bool cuda_uses_blocking_sync()
{
  unsigned int flags = 0;
  if (cudaGetDeviceFlags(&flags) != cudaSuccess) {
    cudaGetLastError();
    return false;
  }
  return (flags & cudaDeviceScheduleMask) == cudaDeviceScheduleBlockingSync;
}

}  // namespace yield_plugin
