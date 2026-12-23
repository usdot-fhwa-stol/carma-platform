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
#include <mutex>
#include <string>
#include <vector>
#include <atomic>

#include <carma_ros2_utils/carma_lifecycle_node.hpp>
#include <mqtt/async_client.h>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

#include "network_v2x_mqtt/network_v2x_mqtt_config.hpp"

namespace network_v2x_mqtt
{

class NetworkV2xMqttNode : public carma_ros2_utils::CarmaLifecycleNode
{
public:
  explicit NetworkV2xMqttNode(const rclcpp::NodeOptions & options);
  ~NetworkV2xMqttNode() override;

  static bool validate_config(const Config & cfg, std::string & error_reason);
  Config get_config() const;

protected:
  carma_ros2_utils::CallbackReturn handle_on_configure(
    const rclcpp_lifecycle::State & previous_state) override;
  carma_ros2_utils::CallbackReturn handle_on_activate(
    const rclcpp_lifecycle::State & previous_state) override;
  carma_ros2_utils::CallbackReturn handle_on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;
  carma_ros2_utils::CallbackReturn handle_on_cleanup(
    const rclcpp_lifecycle::State & previous_state) override;
  carma_ros2_utils::CallbackReturn handle_on_shutdown(
    const rclcpp_lifecycle::State & previous_state) override;

private:
  Config load_config_from_params();
  void disconnect_mqtt();

  rcl_interfaces::msg::SetParametersResult parameter_update_callback(
    const std::vector<rclcpp::Parameter> & parameters);
  void outbound_uper_callback(std_msgs::msg::String::UniquePtr msg);

  void check_initial_connection();

  rclcpp::TimerBase::SharedPtr connect_retry_timer_;
  mqtt::token_ptr initial_connect_token_;
  std::atomic<bool> has_connected_once_{false};

  mutable std::mutex config_mutex_;
  Config config_;

  std::mutex mqtt_mutex_;
  std::unique_ptr<mqtt::async_client> mqtt_client_;

  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_callback_handle_;
  carma_ros2_utils::SubPtr<std_msgs::msg::String> outbound_uper_sub_;
  carma_ros2_utils::PubPtr<std_msgs::msg::String> inbound_uper_pub_;
};

}  // namespace network_v2x_mqtt
