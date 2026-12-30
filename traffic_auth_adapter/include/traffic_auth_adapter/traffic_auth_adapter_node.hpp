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

#include <memory>

#include <rclcpp/rclcpp.hpp>
#include <carma_driver_msgs/msg/byte_array.hpp>
#include <carma_msgs/msg/signed_message.hpp>
#include <carma_ros2_utils/carma_lifecycle_node.hpp>

#include "traffic_auth_adapter/traffic_auth_adapter_config.hpp"
#include "traffic_auth_adapter/traffic_auth_sdk_client.hpp"

namespace traffic_auth_adapter
{

  /**
   * \brief Node which sits between cpp_message and network_v2x_mqtt. It signs outbound TrafficControlRequests, and
   *        validates inbound TrafficControlMessages, using the TrafficAuth SDK. Other messages are ignored.
   *
   *        Messages which cannot be signed or validated are dropped. They are never forwarded as they are.
   */
  class TrafficAuthAdapter : public carma_ros2_utils::CarmaLifecycleNode
  {

  private:
    static constexpr int THROTTLE_MS = 5000;
    static constexpr int QUEUE_SIZE = 100; // Same as cpp_message

    // The subsystem controller only waits 1000 ms for the node to configure, so the SDK check must be shorter
    static constexpr int CONFIGURE_TIMEOUT_MS = 500;

    // J2735 test message IDs which CARMA uses for traffic control messages
    static constexpr uint16_t TRAFFIC_CONTROL_REQUEST_ID = 244;
    static constexpr uint16_t TRAFFIC_CONTROL_MESSAGE_ID = 245;

    // The SDK does not support the IDs above, so these messages are signed and validated as a PSM
    static constexpr uint16_t PSM_ID = 32;
    static constexpr uint32_t PSM_PSID = 0x27;

    // Subscribers
    carma_ros2_utils::SubPtr<carma_driver_msgs::msg::ByteArray> outbound_binary_sub_;
    carma_ros2_utils::SubPtr<carma_msgs::msg::SignedMessage> signed_inbound_hex_sub_;

    // Publishers
    carma_ros2_utils::PubPtr<carma_msgs::msg::SignedMessage> signed_outbound_hex_pub_;
    carma_ros2_utils::PubPtr<carma_driver_msgs::msg::ByteArray> inbound_binary_pub_;

    // Separate callback groups, so that validating inbound messages does not delay signing outbound messages
    rclcpp::CallbackGroup::SharedPtr outbound_callback_group_;
    rclcpp::CallbackGroup::SharedPtr inbound_callback_group_;

    // Node configuration
    Config config_;

    // Replaced when the node is configured, while a callback may still be running. Only access it with std::atomic_load
    // and std::atomic_store, and keep a copy while using it
    std::shared_ptr<TrafficAuthSdkClient> sdk_client_;

  public:
    /**
     * \brief Node constructor
     */
    explicit TrafficAuthAdapter(const rclcpp::NodeOptions &options);

    /**
     * \brief Signs a TrafficControlRequest from CARMA, and publishes the signed message with the same header and message_type
     * \param msg Message whose content is a UPER encoded J2735 MessageFrame
     */
    void outbound_binary_callback(carma_driver_msgs::msg::ByteArray::UniquePtr msg);

    /**
     * \brief Validates a signed TrafficControlMessage from network_v2x_mqtt, and publishes the message inside it for CARMA
     * \param msg Message whose hex is a signed IEEE 1609.2 message
     */
    void signed_inbound_hex_callback(carma_msgs::msg::SignedMessage::UniquePtr msg);

    ////
    // Overrides
    ////
    carma_ros2_utils::CallbackReturn handle_on_configure(const rclcpp_lifecycle::State &prev_state) override;
    carma_ros2_utils::CallbackReturn handle_on_cleanup(const rclcpp_lifecycle::State &prev_state) override;
  };

} // traffic_auth_adapter
