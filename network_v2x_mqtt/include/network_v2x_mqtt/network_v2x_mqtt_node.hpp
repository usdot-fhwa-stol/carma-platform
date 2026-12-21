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

#pragma once

#include <mosquitto.h>

#include <atomic>
#include <mutex>
#include <string>
#include <vector>

#include <carma_ros2_utils/carma_lifecycle_node.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

#include "network_v2x_mqtt/network_v2x_mqtt_config.hpp"

namespace network_v2x_mqtt
{

/**
 * @brief ROS 2 Lifecycle Node bridging signed V2X UPER payloads between
 * CARMA Platform ROS topics and a remote MQTT broker.
 *
 * Subscribes (ROS):  /signed_outbound_uper (std_msgs/msg/String)
 * Publishes  (ROS):  /signed_inbound_uper  (std_msgs/msg/String)
 */
class NetworkV2xMqttNode : public carma_ros2_utils::CarmaLifecycleNode
{
public:
  explicit NetworkV2xMqttNode(const rclcpp::NodeOptions & options);
  ~NetworkV2xMqttNode() override;

  /**
   * @brief Callback for dynamic parameter updates.
   */
  rcl_interfaces::msg::SetParametersResult parameter_update_callback(
    const std::vector<rclcpp::Parameter> & parameters);

  /**
   * @brief ROS 2 subscription callback for outgoing signed UPER messages.
   */
  void outbound_uper_callback(std_msgs::msg::String::UniquePtr msg);

  /**
   * @brief Returns true if the MQTT client is currently connected to the broker.
   */
  bool is_mqtt_connected() const { return mqtt_connected_.load(); }

  /**
   * @brief Returns a thread-safe copy of the active node configuration.
   */
  Config get_config() const
  {
    std::lock_guard<std::mutex> lock(config_mutex_);
    return config_;
  }

  // Lifecycle overrides
  carma_ros2_utils::CallbackReturn handle_on_configure(
    const rclcpp_lifecycle::State & prev_state) override;
  carma_ros2_utils::CallbackReturn handle_on_activate(
    const rclcpp_lifecycle::State & prev_state) override;
  carma_ros2_utils::CallbackReturn handle_on_deactivate(
    const rclcpp_lifecycle::State & prev_state) override;
  carma_ros2_utils::CallbackReturn handle_on_cleanup(
    const rclcpp_lifecycle::State & prev_state) override;
  carma_ros2_utils::CallbackReturn handle_on_shutdown(
    const rclcpp_lifecycle::State & prev_state) override;

private:
  // Config validation
  static bool validate_config(const Config & cfg, std::string & error_reason);

  // MQTT client lifecycle helpers
  bool connect_mqtt();
  void disconnect_mqtt();
  bool publish_mqtt(const std::string & payload);

  // Mosquitto static callback trampolines
  static void on_connect_cb(struct mosquitto * mosq, void * userdata, int rc);
  static void on_disconnect_cb(
    struct mosquitto * mosq, void * userdata, int rc);
  static void on_message_cb(
    struct mosquitto * mosq, void * userdata,
    const struct mosquitto_message * msg);

  // Instance-level MQTT handlers
  void handle_connect(struct mosquitto * mosq, int rc);
  void handle_disconnect(int rc);
  void handle_message(const struct mosquitto_message * msg);

  // ROS 2 interfaces
  carma_ros2_utils::SubPtr<std_msgs::msg::String> outbound_uper_sub_;
  carma_ros2_utils::PubPtr<std_msgs::msg::String> inbound_uper_pub_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr
    param_callback_handle_;

  // Configuration (guarded by config_mutex_; never acquire mqtt_mutex_ in MQTT callbacks)
  mutable std::mutex config_mutex_;
  Config config_;

  // Mosquitto client state
  mutable std::mutex mqtt_mutex_;
  struct mosquitto * mosq_{nullptr};
  std::atomic<bool> mqtt_connected_{false};

  // Thread-safe reference count for mosquitto_lib_init / mosquitto_lib_cleanup
  static std::mutex lib_mutex_;
  static int lib_ref_count_;
};

}  // namespace network_v2x_mqtt
