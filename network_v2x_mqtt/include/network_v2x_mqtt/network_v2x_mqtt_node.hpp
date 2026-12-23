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

#include <chrono>
#include <functional>
#include <memory>
#include <mutex>
#include <string>

#include <carma_ros2_utils/carma_lifecycle_node.hpp>
#include <mqtt/async_client.h>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

#include "network_v2x_mqtt/network_v2x_mqtt_config.hpp"

namespace network_v2x_mqtt {

// Interface wrapping the MQTT client operations used by NetworkV2xMqttNode.
class IMqttClient {
public:
  using ConnectedHandler = std::function<void(const std::string &)>;
  using ConnectionLostHandler = std::function<void(const std::string &)>;
  using MessageCallback = std::function<void(const std::string &)>;

  virtual ~IMqttClient() = default;

  virtual void set_connected_handler(ConnectedHandler cb) = 0;
  virtual void set_connection_lost_handler(ConnectionLostHandler cb) = 0;
  virtual void set_message_callback(MessageCallback cb) = 0;
  virtual void disable_callbacks() = 0;

  virtual void connect(const mqtt::connect_options &opts) = 0;
  virtual void disconnect(std::chrono::milliseconds timeout) = 0;
  virtual bool is_connected() const = 0;

  virtual void subscribe(const std::string &topic, int qos) = 0;
  virtual void publish(
      const std::string &topic, const std::string &payload, int qos,
      bool retained) = 0;
};

using MqttClientFactory = std::function<std::unique_ptr<IMqttClient>(
    const std::string &uri, const std::string &client_id)>;

class NetworkV2xMqttNode : public carma_ros2_utils::CarmaLifecycleNode {
public:
  explicit NetworkV2xMqttNode(const rclcpp::NodeOptions &options);
  ~NetworkV2xMqttNode() override;

protected:
  carma_ros2_utils::CallbackReturn handle_on_configure(
      const rclcpp_lifecycle::State &previous_state) override;
  carma_ros2_utils::CallbackReturn handle_on_activate(
      const rclcpp_lifecycle::State &previous_state) override;
  carma_ros2_utils::CallbackReturn handle_on_deactivate(
      const rclcpp_lifecycle::State &previous_state) override;
  carma_ros2_utils::CallbackReturn handle_on_cleanup(
      const rclcpp_lifecycle::State &previous_state) override;
  carma_ros2_utils::CallbackReturn handle_on_shutdown(
      const rclcpp_lifecycle::State &previous_state) override;

  void set_mqtt_client_factory(MqttClientFactory factory);
  void outbound_uper_callback(std_msgs::msg::String::UniquePtr msg);
  void retry_initial_connection();
  void disconnect_mqtt();

private:
  Config config_;
  MqttClientFactory mqtt_client_factory_;

  std::mutex mqtt_mutex_;
  std::unique_ptr<IMqttClient> mqtt_client_;
  rclcpp::TimerBase::SharedPtr connect_retry_timer_;

  carma_ros2_utils::SubPtr<std_msgs::msg::String> outbound_uper_sub_;
  carma_ros2_utils::PubPtr<std_msgs::msg::String> inbound_uper_pub_;
};

}  // namespace network_v2x_mqtt
