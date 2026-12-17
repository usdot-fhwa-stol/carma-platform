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

#include "network_v2x_mqtt/network_v2x_mqtt_node.hpp"

#include <functional>

namespace network_v2x_mqtt
{

namespace std_ph = std::placeholders;

std::atomic<int> NetworkV2xMqttNode::lib_ref_count_{0};

NetworkV2xMqttNode::NetworkV2xMqttNode(const rclcpp::NodeOptions & options)
: carma_ros2_utils::CarmaLifecycleNode(options)
{
  if (lib_ref_count_.fetch_add(1) == 0) {
    mosquitto_lib_init();
  }

  config_ = Config();

  config_.broker_address = declare_parameter<std::string>("broker_address", config_.broker_address);
  config_.broker_port = declare_parameter<int>("broker_port", config_.broker_port);
  config_.client_id = declare_parameter<std::string>("client_id", config_.client_id);
  config_.username = declare_parameter<std::string>("username", config_.username);
  config_.password = declare_parameter<std::string>("password", config_.password);
  config_.qos = declare_parameter<int>("qos", config_.qos);
  config_.keepalive_sec = declare_parameter<int>("keepalive_sec", config_.keepalive_sec);
  config_.reconnect_interval_sec =
    declare_parameter<int>("reconnect_interval_sec", config_.reconnect_interval_sec);
  config_.mqtt_publish_topic =
    declare_parameter<std::string>("mqtt_publish_topic", config_.mqtt_publish_topic);
  config_.mqtt_subscribe_topic =
    declare_parameter<std::string>("mqtt_subscribe_topic", config_.mqtt_subscribe_topic);
}

NetworkV2xMqttNode::~NetworkV2xMqttNode()
{
  try {
    disconnect_mqtt();
  } catch (...) {
  }

  if (lib_ref_count_.fetch_sub(1) == 1) {
    mosquitto_lib_cleanup();
  }
}

rcl_interfaces::msg::SetParametersResult NetworkV2xMqttNode::parameter_update_callback(
  const std::vector<rclcpp::Parameter> & parameters)
{
  auto error_str = update_params<std::string>(
    {{"broker_address", config_.broker_address},
     {"client_id", config_.client_id},
     {"username", config_.username},
     {"password", config_.password},
     {"mqtt_publish_topic", config_.mqtt_publish_topic},
     {"mqtt_subscribe_topic", config_.mqtt_subscribe_topic}},
    parameters);

  auto error_int = update_params<int>(
    {{"broker_port", config_.broker_port},
     {"qos", config_.qos},
     {"keepalive_sec", config_.keepalive_sec},
     {"reconnect_interval_sec", config_.reconnect_interval_sec}},
    parameters);

  rcl_interfaces::msg::SetParametersResult result;
  result.successful = !error_str && !error_int;
  return result;
}

carma_ros2_utils::CallbackReturn NetworkV2xMqttNode::handle_on_configure(
  const rclcpp_lifecycle::State &)
{
  RCLCPP_INFO(get_logger(), "Configuring NetworkV2xMqttNode");

  config_ = Config();
  get_parameter<std::string>("broker_address", config_.broker_address);
  get_parameter<int>("broker_port", config_.broker_port);
  get_parameter<std::string>("client_id", config_.client_id);
  get_parameter<std::string>("username", config_.username);
  get_parameter<std::string>("password", config_.password);
  get_parameter<int>("qos", config_.qos);
  get_parameter<int>("keepalive_sec", config_.keepalive_sec);
  get_parameter<int>("reconnect_interval_sec", config_.reconnect_interval_sec);
  get_parameter<std::string>("mqtt_publish_topic", config_.mqtt_publish_topic);
  get_parameter<std::string>("mqtt_subscribe_topic", config_.mqtt_subscribe_topic);

  RCLCPP_INFO_STREAM(get_logger(), "Loaded config: " << config_);

  add_on_set_parameters_callback(
    std::bind(&NetworkV2xMqttNode::parameter_update_callback, this, std_ph::_1));

  outbound_uper_sub_ = create_subscription<std_msgs::msg::String>(
    "/signed_outbound_uper", 10,
    std::bind(&NetworkV2xMqttNode::outbound_uper_callback, this, std_ph::_1));

  inbound_uper_pub_ = create_publisher<std_msgs::msg::String>("/signed_inbound_uper", 10);

  return CallbackReturn::SUCCESS;
}

carma_ros2_utils::CallbackReturn NetworkV2xMqttNode::handle_on_activate(
  const rclcpp_lifecycle::State &)
{
  RCLCPP_INFO(get_logger(), "Activating NetworkV2xMqttNode");

  if (!connect_mqtt()) {
    RCLCPP_ERROR(get_logger(), "Failed to initiate MQTT connection during activation");
    return CallbackReturn::FAILURE;
  }

  return CallbackReturn::SUCCESS;
}

carma_ros2_utils::CallbackReturn NetworkV2xMqttNode::handle_on_deactivate(
  const rclcpp_lifecycle::State &)
{
  RCLCPP_INFO(get_logger(), "Deactivating NetworkV2xMqttNode");
  disconnect_mqtt();
  return CallbackReturn::SUCCESS;
}

carma_ros2_utils::CallbackReturn NetworkV2xMqttNode::handle_on_cleanup(
  const rclcpp_lifecycle::State &)
{
  RCLCPP_INFO(get_logger(), "Cleaning up NetworkV2xMqttNode");
  disconnect_mqtt();
  outbound_uper_sub_.reset();
  inbound_uper_pub_.reset();
  return CallbackReturn::SUCCESS;
}

carma_ros2_utils::CallbackReturn NetworkV2xMqttNode::handle_on_shutdown(
  const rclcpp_lifecycle::State &)
{
  RCLCPP_INFO(get_logger(), "Shutting down NetworkV2xMqttNode");
  disconnect_mqtt();
  return CallbackReturn::SUCCESS;
}

void NetworkV2xMqttNode::outbound_uper_callback(std_msgs::msg::String::UniquePtr msg)
{
  if (!msg || msg->data.empty()) {
    RCLCPP_WARN(get_logger(), "Received empty outbound UPER message; ignoring.");
    return;
  }

  if (!publish_mqtt(msg->data)) {
    RCLCPP_WARN(get_logger(), "Failed to publish outbound UPER message over MQTT.");
  }
}

bool NetworkV2xMqttNode::connect_mqtt()
{
  std::lock_guard<std::mutex> lock(mqtt_mutex_);

  if (mosq_) {
    return true;
  }

  const char * id = config_.client_id.empty() ? nullptr : config_.client_id.c_str();
  mosq_ = mosquitto_new(id, true /* clean_session */, this /* userdata */);
  if (!mosq_) {
    RCLCPP_ERROR(get_logger(), "mosquitto_new() failed");
    return false;
  }

  if (!config_.username.empty()) {
    const char * pw = config_.password.empty() ? nullptr : config_.password.c_str();
    int rc = mosquitto_username_pw_set(mosq_, config_.username.c_str(), pw);
    if (rc != MOSQ_ERR_SUCCESS) {
      RCLCPP_ERROR_STREAM(
        get_logger(), "mosquitto_username_pw_set() failed: " << mosquitto_strerror(rc));
      mosquitto_destroy(mosq_);
      mosq_ = nullptr;
      return false;
    }
  }

  mosquitto_connect_callback_set(mosq_, &NetworkV2xMqttNode::on_connect_cb);
  mosquitto_disconnect_callback_set(mosq_, &NetworkV2xMqttNode::on_disconnect_cb);
  mosquitto_message_callback_set(mosq_, &NetworkV2xMqttNode::on_message_cb);

  mosquitto_reconnect_delay_set(
    mosq_,
    static_cast<unsigned int>(config_.reconnect_interval_sec),
    static_cast<unsigned int>(config_.reconnect_interval_sec * 10),
    true /* exponential_backoff */);

  int rc = mosquitto_loop_start(mosq_);
  if (rc != MOSQ_ERR_SUCCESS) {
    RCLCPP_ERROR_STREAM(get_logger(), "mosquitto_loop_start() failed: " << mosquitto_strerror(rc));
    mosquitto_destroy(mosq_);
    mosq_ = nullptr;
    return false;
  }

  rc = mosquitto_connect_async(
    mosq_, config_.broker_address.c_str(), config_.broker_port, config_.keepalive_sec);
  if (rc != MOSQ_ERR_SUCCESS) {
    RCLCPP_ERROR_STREAM(
      get_logger(), "mosquitto_connect_async() failed: " << mosquitto_strerror(rc));
    mosquitto_loop_stop(mosq_, true /* force */);
    mosquitto_destroy(mosq_);
    mosq_ = nullptr;
    return false;
  }

  RCLCPP_INFO_STREAM(
    get_logger(),
    "Connecting to MQTT broker at " << config_.broker_address << ":" << config_.broker_port);
  return true;
}

void NetworkV2xMqttNode::disconnect_mqtt()
{
  std::lock_guard<std::mutex> lock(mqtt_mutex_);

  if (!mosq_) {
    return;
  }

  mqtt_connected_.store(false);
  mosquitto_disconnect(mosq_);
  mosquitto_loop_stop(mosq_, false /* force */);
  mosquitto_destroy(mosq_);
  mosq_ = nullptr;
}

bool NetworkV2xMqttNode::publish_mqtt(const std::string & payload)
{
  std::lock_guard<std::mutex> lock(mqtt_mutex_);

  if (!mqtt_connected_.load() || !mosq_) {
    RCLCPP_WARN(get_logger(), "Cannot publish: MQTT client is not connected.");
    return false;
  }

  int rc = mosquitto_publish(
    mosq_,
    nullptr,
    config_.mqtt_publish_topic.c_str(),
    static_cast<int>(payload.size()),
    payload.data(),
    config_.qos,
    false /* retain */);

  if (rc != MOSQ_ERR_SUCCESS) {
    RCLCPP_WARN_STREAM(
      get_logger(),
      "MQTT publish failed on topic '" << config_.mqtt_publish_topic
                                       << "': " << mosquitto_strerror(rc));
    return false;
  }

  RCLCPP_DEBUG_STREAM(
    get_logger(),
    "Published " << payload.size() << " bytes to '" << config_.mqtt_publish_topic << "'");
  return true;
}

void NetworkV2xMqttNode::on_connect_cb(struct mosquitto *, void * userdata, int rc)
{
  auto * self = static_cast<NetworkV2xMqttNode *>(userdata);
  if (self) {
    self->handle_connect(rc);
  }
}

void NetworkV2xMqttNode::on_disconnect_cb(struct mosquitto *, void * userdata, int rc)
{
  auto * self = static_cast<NetworkV2xMqttNode *>(userdata);
  if (self) {
    self->handle_disconnect(rc);
  }
}

void NetworkV2xMqttNode::on_message_cb(
  struct mosquitto *, void * userdata, const struct mosquitto_message * msg)
{
  auto * self = static_cast<NetworkV2xMqttNode *>(userdata);
  if (self) {
    self->handle_message(msg);
  }
}

void NetworkV2xMqttNode::handle_connect(int rc)
{
  if (rc == 0) {
    mqtt_connected_.store(true);
    RCLCPP_INFO_STREAM(
      get_logger(),
      "Connected to MQTT broker at " << config_.broker_address << ":" << config_.broker_port);

    int sub_rc = mosquitto_subscribe(
      mosq_, nullptr, config_.mqtt_subscribe_topic.c_str(), config_.qos);
    if (sub_rc != MOSQ_ERR_SUCCESS) {
      RCLCPP_ERROR_STREAM(
        get_logger(),
        "Failed to subscribe to '" << config_.mqtt_subscribe_topic
                                   << "': " << mosquitto_strerror(sub_rc));
    } else {
      RCLCPP_INFO_STREAM(get_logger(), "Subscribed to MQTT topic '" << config_.mqtt_subscribe_topic << "'");
    }
  } else {
    RCLCPP_WARN_STREAM(
      get_logger(),
      "MQTT broker connection failed, rc=" << rc << " (" << mosquitto_connack_string(rc) << ")");
  }
}

void NetworkV2xMqttNode::handle_disconnect(int rc)
{
  mqtt_connected_.store(false);
  if (rc != 0) {
    RCLCPP_WARN_STREAM(
      get_logger(),
      "Unexpected MQTT disconnect, rc=" << rc << ". Auto-reconnect active.");
  } else {
    RCLCPP_INFO(get_logger(), "Cleanly disconnected from MQTT broker.");
  }
}

void NetworkV2xMqttNode::handle_message(const struct mosquitto_message * msg)
{
  if (!msg || !msg->payload || msg->payloadlen <= 0) {
    return;
  }

  RCLCPP_DEBUG_STREAM(
    get_logger(),
    "Received " << msg->payloadlen << " bytes on MQTT topic '" << msg->topic << "'");

  if (!inbound_uper_pub_) {
    return;
  }

  std_msgs::msg::String ros_msg;
  ros_msg.data.assign(static_cast<const char *>(msg->payload), static_cast<size_t>(msg->payloadlen));
  inbound_uper_pub_->publish(ros_msg);
}

}  // namespace network_v2x_mqtt

#include "rclcpp_components/register_node_macro.hpp"

RCLCPP_COMPONENTS_REGISTER_NODE(network_v2x_mqtt::NetworkV2xMqttNode)