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

#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

namespace traffic_auth_adapter
{

  /**
   * \brief Thrown when the SDK cannot be reached, refuses a request, or reports that a message is not valid, and for
   *        invalid hex
   */
  class TrafficAuthSdkError : public std::runtime_error
  {
  public:
    using std::runtime_error::runtime_error;
  };

  /**
   * \brief Convert bytes to a lowercase hex string
   */
  std::string to_hex(const std::vector<uint8_t> &bytes);

  /**
   * \brief Convert a hex string to bytes
   * \throws TrafficAuthSdkError if the string is empty or not valid hex
   */
  std::vector<uint8_t> from_hex(const std::string &hex);

  /**
   * \brief Client for the TrafficAuth SDK HTTP service, which signs and validates IEEE 1609.2 messages.
   *        Certificates and keys stay inside the SDK. Methods may be called from multiple threads.
   */
  class TrafficAuthSdkClient
  {
  public:
    /**
     * \param url Base URL of the SDK, such as http://127.0.0.1:8081
     * \param timeout_ms Longest time to wait for each reply, in milliseconds
     * \param max_message_age_s validate() rejects messages which were signed longer ago than this, in seconds
     */
    TrafficAuthSdkClient(const std::string &url, long timeout_ms, int max_message_age_s);

    /**
     * \brief Get the state of the SDK. READY means that it can sign, NEED_CERTS that it has no certificates
     * \throws TrafficAuthSdkError
     */
    std::string get_state() const;

    /**
     * \brief Sign a UPER encoded J2735 MessageFrame
     * \param uper The message to sign
     * \param psid PSID to sign under. The SDK must hold a certificate which allows it
     * \return The signed message, with the signing certificate attached
     * \throws TrafficAuthSdkError
     */
    std::vector<uint8_t> sign(const std::vector<uint8_t> &uper, uint32_t psid) const;

    /**
     * \brief Validate a signed message
     * \return The UPER encoded J2735 MessageFrame which was signed
     * \throws TrafficAuthSdkError if the message is not valid, was signed too long ago (or too far in the future), or
     *         could not be checked
     */
    std::vector<uint8_t> validate(const std::vector<uint8_t> &signed_message) const;

  private:
    // Sends a GET request, or a POST request if a body is provided. Returns the body of the reply
    std::string request(const std::string &path, const std::string *json_body = nullptr) const;

    std::string url_;
    long timeout_ms_;
    int max_message_age_s_;
  };

} // traffic_auth_adapter
