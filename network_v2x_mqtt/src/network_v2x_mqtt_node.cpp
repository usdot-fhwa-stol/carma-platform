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

#include <lifecycle_msgs/msg/state.hpp>

namespace network_v2x_mqtt
{

namespace std_ph = std::placeholders;

std::mutex NetworkV2xMqttNode::lib_mutex_;
int NetworkV2xMqttNode::lib_ref_count_{0};

NetworkV2xMqttNode::NetworkV2xMqttNode(const rclcpp::NodeOptions & options)
: carma_ros2_utils::CarmaLifecycleNode(options)
{
  {
    std::lock_guard<std::mutex> lock(lib_mutex_);
    if (lib_ref_count_ == 0) {
      mosquitto_lib_init();
    }
    ++lib_ref_count_;
  }

  Config defaults;
  defaults.broker_address =
    declare_parameter<std::string>("broker_address", defaults.broker_address);
  defaults.broker_port =
    declare_parameter<int>("broker_port", defaults.broker_port);
  defaults.client_id =
    declare_parameter<std::string>("client_id", defaults.client_id);
  defaults.username =
    declare_parameter<std::string>("username", defaults.username);
  defaults.password =
    declare_parameter<std::string>("password", defaults.password);
  defaults.qos = declare_parameter<int>("qos", defaults.qos);
  defaults.keepalive_sec =
    declare_parameter<int>("keepalive_sec", defaults.keepalive_sec);
  defaults.reconnect_interval_sec = declare_parameter<int>(
    "reconnect_interval_sec", defaults.reconnect_interval_sec);
  defaults.mqtt_publish_topic = declare_parameter<std::string>(
    "mqtt_publish_topic", defaults.mqtt_publish_topic);
  defaults.mqtt_subscribe_topic = declare_parameter<std::string>(
    "mqtt_subscribe_topic", defaults.mqtt_subscribe_topic);

  std::lock_guard<std::mutex> lock(config_mutex_);
  config_ = defaults;
}

NetworkV2xMqttNode::~NetworkV2xMqttNode()
{
  try {
    disconnect_mqtt();
  } catch (...) {
  }

  std::lock_guard<std::mutex> lock(lib_mutex_);
  if (--lib_ref_count_ == 0) {
    mosquitto_lib_cleanup();
  }
}

bool NetworkV2xMqttNode::validate_config(
  const Config & cfg, std::string & error_reason)
{
  if (cfg.broker_address.empty()) {
    error_reason = "broker_address must not be empty";
    return false;
  }
  if (cfg.broker_port < 1 || cfg.broker_port > 65535) {
    error_reason = "broker_port must be in range [1, 65535]";
    return false;
  }
  if (cfg.qos < 0 || cfg.qos > 2) {
    error_reason = "qos must be 0, 1, or 2";
    return false;
  }
  if (cfg.keepalive_sec < 0) {
    error_reason = "keepalive_sec must be >= 0";
    return false;
  }
  if (cfg.reconnect_interval_sec < 1) {
    error_reason = "reconnect_interval_sec must be >= 1";
    return false;
  }
  if (cfg.mqtt_publish_topic.empty()) {
    error_reason = "mqtt_publish_topic must not be empty";
    return false;
  }
  if (cfg.mqtt_subscribe_topic.empty()) {
    error_reason = "mqtt_subscribe_topic must not be empty";
    return false;
  }
  return true;
}

rcl_interfaces::msg::SetParametersResult
NetworkV2xMqttNode::parameter_update_callback(
  const std::vector<rclcpp::Parameter> & parameters)
{
  Config updated_config = get_config();

  auto error_str = update_params<std::string>(
    {{"broker_address", updated_config.broker_address},
     {"client_id", updated_config.client_id},
     {"username", updated_config.username},
     {"password", updated_config.password},
     {"mqtt_publish_topic", updated_config.mqtt_publish_topic},
     {"mqtt_subscribe_topic", updated_config.mqtt_subscribe_topic}},
    parameters);

  auto error_int = update_params<int>(
    {{"broker_port", updated_config.broker_port},
     {"qos", updated_config.qos},
     {"keepalive_sec", updated_config.keepalive_sec},
     {"reconnect_interval_sec", updated_config.reconnect_interval_sec}},
    parameters);

  rcl_interfaces::msg::SetParametersResult result;
  if (error_str || error_int) {
    result.successful = false;
    result.reason = error_str ? *error_str : *error_int;
    return result;
  }

  std::string validation_error;
  if (!validate_config(updated_config, validation_error)) {
    result.successful = false;
    result.reason = validation_error;
    return result;
  }

  std::string old_sub_topic;
  int old_qos = 0;
  bool conn_params_changed = false;
  {
    std::lock_guard<std::mutex> lock(config_mutex_);
    old_sub_topic = config_.mqtt_subscribe_topic;
    old_qos = config_.qos;
    conn_params_changed =
      (config_.broker_address != updated_config.broker_address) ||
      (config_.broker_port != updated_config.broker_port) ||
      (config_.client_id != updated_config.client_id) ||
      (config_.username != updated_config.username) ||
      (config_.password != updated_config.password) ||
      (config_.keepalive_sec != updated_config.keepalive_sec) ||
      (config_.reconnect_interval_sec != updated_config.reconnect_interval_sec);
    config_ = updated_config;
  }

  if (conn_params_changed && mqtt_connected_.load()) {
    RCLCPP_WARN(
      get_logger(),
      "MQTT connection parameters updated; deactivate and reactivate the node "
      "to reconnect with the new settings.");
  }

  if (
    old_sub_topic != updated_config.mqtt_subscribe_topic ||
    old_qos != updated_config.qos) {
    std::lock_guard<std::mutex> lock(mqtt_mutex_);
    if (mosq_ && mqtt_connected_.load()) {
      if (old_sub_topic != updated_config.mqtt_subscribe_topic) {
        mosquitto_unsubscribe(mosq_, nullptr, old_sub_topic.c_str());
      }
      int sub_rc = mosquitto_subscribe(
        mosq_, nullptr, updated_config.mqtt_subscribe_topic.c_str(),
        updated_config.qos);
      if (sub_rc != MOSQ_ERR_SUCCESS) {
        RCLCPP_ERROR_STREAM(
          get_logger(),
          "Failed to re-subscribe to '" << updated_config.mqtt_subscribe_topic
                                        << "': " << mosquitto_strerror(sub_rc));
      } else {
        RCLCPP_INFO_STREAM(
          get_logger(),
          "Re-subscribed to MQTT topic '"
            << updated_config.mqtt_subscribe_topic << "'");
      }
    }
  }

  result.successful = true;
  return result;
}

carma_ros2_utils::CallbackReturn NetworkV2xMqttNode::handle_on_configure(
  const rclcpp_lifecycle::State &)
{
  RCLCPP_INFO(get_logger(), "Configuring NetworkV2xMqttNode");

  Config loaded_config;
  get_parameter<std::string>("broker_address", loaded_config.broker_address);
  get_parameter<int>("broker_port", loaded_config.broker_port);
  get_parameter<std::string>("client_id", loaded_config.client_id);
  get_parameter<std::string>("username", loaded_config.username);
  get_parameter<std::string>("password", loaded_config.password);
  get_parameter<int>("qos", loaded_config.qos);
  get_parameter<int>("keepalive_sec", loaded_config.keepalive_sec);
  get_parameter<int>(
    "reconnect_interval_sec", loaded_config.reconnect_interval_sec);
  get_parameter<std::string>(
    "mqtt_publish_topic", loaded_config.mqtt_publish_topic);
  get_parameter<std::string>(
    "mqtt_subscribe_topic", loaded_config.mqtt_subscribe_topic);

  std::string validation_error;
  if (!validate_config(loaded_config, validation_error)) {
    RCLCPP_ERROR_STREAM(
      get_logger(), "Invalid configuration: " << validation_error);
    return CallbackReturn::FAILURE;
  }

  {
    std::lock_guard<std::mutex> lock(config_mutex_);
    config_ = loaded_config;
  }

  RCLCPP_INFO_STREAM(get_logger(), "Loaded config: " << loaded_config);

  param_callback_handle_ = add_on_set_parameters_callback(
    std::bind(&NetworkV2xMqttNode::parameter_update_callback, this, std_ph::_1));

  outbound_uper_sub_ = create_subscription<std_msgs::msg::String>(
    "/signed_outbound_uper", 10,
    std::bind(&NetworkV2xMqttNode::outbound_uper_callback, this, std_ph::_1));

  inbound_uper_pub_ =
    create_publisher<std_msgs::msg::String>("/signed_inbound_uper", 10);

  return CallbackReturn::SUCCESS;
}

carma_ros2_utils::CallbackReturn NetworkV2xMqttNode::handle_on_activate(
  const rclcpp_lifecycle::State &)
{
  RCLCPP_INFO(get_logger(), "Activating NetworkV2xMqttNode");

  if (!connect_mqtt()) {
    RCLCPP_ERROR(
      get_logger(), "Failed to initiate MQTT connection during activation");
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
  param_callback_handle_.reset();
  outbound_uper_sub_.reset();
  inbound_uper_pub_.reset();
  return CallbackReturn::SUCCESS;
}

carma_ros2_utils::CallbackReturn NetworkV2xMqttNode::handle_on_shutdown(
  const rclcpp_lifecycle::State &)
{
  RCLCPP_INFO(get_logger(), "Shutting down NetworkV2xMqttNode");
  disconnect_mqtt();
  param_callback_handle_.reset();
  return CallbackReturn::SUCCESS;
}

void NetworkV2xMqttNode::outbound_uper_callback(
  std_msgs::msg::String::UniquePtr msg)
{
  if (
    get_current_state().id() !=
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE) {
    return;
  }

  if (!msg || msg->data.empty()) {
    RCLCPP_WARN(
      get_logger(), "Received empty outbound UPER message; ignoring.");
    return;
  }

  if (!publish_mqtt(msg->data)) {
    RCLCPP_WARN(
      get_logger(), "Failed to publish outbound UPER message over MQTT.");
  }
}

bool NetworkV2xMqttNode::connect_mqtt()
{
  const Config cfg = get_config();
  std::lock_guard<std::mutex> lock(mqtt_mutex_);

  if (mosq_) {
    return true;
  }

  const char * id = cfg.client_id.empty() ? nullptr : cfg.client_id.c_str();
  mosq_ = mosquitto_new(id, true /* clean_session */, this /* userdata */);
  if (!mosq_) {
    RCLCPP_ERROR(get_logger(), "mosquitto_new() failed");
    return false;
  }

  if (!cfg.username.empty()) {
    const char * pw = cfg.password.empty() ? nullptr : cfg.password.c_str();
    int rc = mosquitto_username_pw_set(mosq_, cfg.username.c_str(), pw);
    if (rc != MOSQ_ERR_SUCCESS) {
      RCLCPP_ERROR_STREAM(
        get_logger(),
        "mosquitto_username_pw_set() failed: " << mosquitto_strerror(rc));
      mosquitto_destroy(mosq_);
      mosq_ = nullptr;
      return false;
    }
  }

  mosquitto_connect_callback_set(mosq_, &NetworkV2xMqttNode::on_connect_cb);
  mosquitto_disconnect_callback_set(
    mosq_, &NetworkV2xMqttNode::on_disconnect_cb);
  mosquitto_message_callback_set(mosq_, &NetworkV2xMqttNode::on_message_cb);

  mosquitto_reconnect_delay_set(
    mosq_, static_cast<unsigned int>(cfg.reconnect_interval_sec),
    static_cast<unsigned int>(cfg.reconnect_interval_sec * 10),
    true /* exponential_backoff */);

  // Call connect_async BEFORE loop_start so host/port are initialized before
  // the background network thread begins running.
  int rc = mosquitto_connect_async(
    mosq_, cfg.broker_address.c_str(), cfg.broker_port, cfg.keepalive_sec);
  if (rc == MOSQ_ERR_ERRNO || rc == MOSQ_ERR_EAI) {
    RCLCPP_WARN_STREAM(
      get_logger(),
      "MQTT broker at " << cfg.broker_address << ":" << cfg.broker_port
                        << " not immediately reachable ("
                        << mosquitto_strerror(rc)
                        << "). Will retry in background.");
  } else if (rc != MOSQ_ERR_SUCCESS) {
    RCLCPP_ERROR_STREAM(
      get_logger(),
      "mosquitto_connect_async() failed: " << mosquitto_strerror(rc));
    mosquitto_destroy(mosq_);
    mosq_ = nullptr;
    return false;
  }

  rc = mosquitto_loop_start(mosq_);
  if (rc != MOSQ_ERR_SUCCESS) {
    RCLCPP_ERROR_STREAM(
      get_logger(), "mosquitto_loop_start() failed: " << mosquitto_strerror(rc));
    mosquitto_destroy(mosq_);
    mosq_ = nullptr;
    return false;
  }

  RCLCPP_INFO_STREAM(
    get_logger(), "Connecting to MQTT broker at " << cfg.broker_address << ":"
                                                  << cfg.broker_port);
  return true;
}

void NetworkV2xMqttNode::disconnect_mqtt()
{
  std::lock_guard<std::mutex> lock(mqtt_mutex_);

  if (!mosq_) {
    return;
  }

  mqtt_connected_.store(false);
  int rc = mosquitto_disconnect(mosq_);
  // If not currently connected, mosquitto_disconnect() fails with
  // MOSQ_ERR_NO_CONN; force=true is required so loop_stop does not hang.
  bool force_stop = (rc != MOSQ_ERR_SUCCESS);
  mosquitto_loop_stop(mosq_, force_stop);
  mosquitto_destroy(mosq_);
  mosq_ = nullptr;
}

bool NetworkV2xMqttNode::publish_mqtt(const std::string & payload)
{
  const Config cfg = get_config();
  std::lock_guard<std::mutex> lock(mqtt_mutex_);

  if (!mqtt_connected_.load() || !mosq_) {
    RCLCPP_WARN(get_logger(), "Cannot publish: MQTT client is not connected.");
    return false;
  }

  int rc = mosquitto_publish(
    mosq_, nullptr, cfg.mqtt_publish_topic.c_str(),
    static_cast<int>(payload.size()), payload.data(), cfg.qos,
    false /* retain */);

  if (rc != MOSQ_ERR_SUCCESS) {
    RCLCPP_WARN_STREAM(
      get_logger(), "MQTT publish failed on topic '"
                      << cfg.mqtt_publish_topic
                      << "': " << mosquitto_strerror(rc));
    return false;
  }

  RCLCPP_DEBUG_STREAM(
    get_logger(),
    "Published " << payload.size() << " bytes to '" << cfg.mqtt_publish_topic
                 << "'");
  return true;
}

void NetworkV2xMqttNode::on_connect_cb(
  struct mosquitto * mosq, void * userdata, int rc)
{
  auto * self = static_cast<NetworkV2xMqttNode *>(userdata);
  if (self) {
    self->handle_connect(mosq, rc);
  }
}

void NetworkV2xMqttNode::on_disconnect_cb(
  struct mosquitto *, void * userdata, int rc)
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

void NetworkV2xMqttNode::handle_connect(struct mosquitto * mosq, int rc)
{
  const Config cfg = get_config();

  if (rc == 0) {
    mqtt_connected_.store(true);
    RCLCPP_INFO_STREAM(
      get_logger(), "Connected to MQTT broker at " << cfg.broker_address << ":"
                                                   << cfg.broker_port);

    int sub_rc = mosquitto_subscribe(
      mosq, nullptr, cfg.mqtt_subscribe_topic.c_str(), cfg.qos);
    if (sub_rc != MOSQ_ERR_SUCCESS) {
      RCLCPP_ERROR_STREAM(
        get_logger(), "Failed to subscribe to '"
                        << cfg.mqtt_subscribe_topic
                        << "': " << mosquitto_strerror(sub_rc));
    } else {
      RCLCPP_INFO_STREAM(
        get_logger(),
        "Subscribed to MQTT topic '" << cfg.mqtt_subscribe_topic << "'");
    }
  } else {
    mqtt_connected_.store(false);
    RCLCPP_WARN_STREAM(
      get_logger(), "MQTT broker connection failed, rc="
                      << rc << " (" << mosquitto_connack_string(rc) << ")");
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
    "Received " << msg->payloadlen << " bytes on MQTT topic '" << msg->topic
                << "'");

  if (!inbound_uper_pub_ || !inbound_uper_pub_->is_activated()) {
    return;
  }

  std_msgs::msg::String ros_msg;
  ros_msg.data.assign(
    static_cast<const char *>(msg->payload),
    static_cast<size_t>(msg->payloadlen));
  inbound_uper_pub_->publish(ros_msg);
}

}  // namespace network_v2x_mqtt

#include "rclcpp_components/register_node_macro.hpp"

RCLCPP_COMPONENTS_REGISTER_NODE(network_v2x_mqtt::NetworkV2xMqttNode)
