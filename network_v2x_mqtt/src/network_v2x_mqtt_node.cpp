#include "network_v2x_mqtt/network_v2x_mqtt_node.hpp"

#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <memory>
#include <utility>

#include <lifecycle_msgs/msg/state.hpp>

namespace network_v2x_mqtt {

namespace {

bool is_active_state(const rclcpp_lifecycle::State &state) {
  return state.id() == lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE;
}

// Cancel and clear a ROS timer if it is active.
template <typename TimerPtr>
void stop_timer(TimerPtr &timer) {
  if (timer) {
    timer->cancel();
    timer.reset();
  }
}

// Check if any MQTT connection settings differ between two configs.
bool connection_params_changed(const Config &a, const Config &b) {
  return a.broker_address != b.broker_address ||
         a.broker_port != b.broker_port || a.client_id != b.client_id ||
         a.username != b.username || a.password != b.password ||
         a.ca_cert_path != b.ca_cert_path ||
         a.keepalive_sec != b.keepalive_sec ||
         a.reconnect_interval_sec != b.reconnect_interval_sec;
}

// Build the broker URI with ssl:// if a CA cert path is set, otherwise tcp://.
std::string build_server_uri(const Config &cfg) {
  const std::string scheme = cfg.ca_cert_path.empty() ? "tcp://" : "ssl://";
  return scheme + cfg.broker_address + ":" + std::to_string(cfg.broker_port);
}

// Build Paho MQTT connect options including reconnect timers, auth, and TLS.
mqtt::connect_options build_connect_options(const Config &cfg) {
  auto builder = mqtt::connect_options_builder()
                     .clean_session(true)
                     .keep_alive_interval(std::chrono::seconds(cfg.keepalive_sec))
                     .connect_timeout(std::chrono::seconds(10))
                     .automatic_reconnect(
                         std::chrono::seconds(cfg.reconnect_interval_sec),
                         std::chrono::seconds(cfg.reconnect_interval_sec * 10));

  // Add username and password if a username is configured.
  if (!cfg.username.empty()) {
    builder.user_name(cfg.username);
    if (!cfg.password.empty()) {
      builder.password(cfg.password);
    }
  }

  // Configure TLS with trust store and server certificate verification.
  if (!cfg.ca_cert_path.empty()) {
    mqtt::ssl_options ssl_opts;
    ssl_opts.set_trust_store(cfg.ca_cert_path);
    ssl_opts.set_enable_server_cert_auth(true);
    ssl_opts.set_verify(true);
    builder.ssl(std::move(ssl_opts));
  }

  return builder.finalize();
}

}  // namespace

NetworkV2xMqttNode::NetworkV2xMqttNode(const rclcpp::NodeOptions &options)
    : carma_ros2_utils::CarmaLifecycleNode(options) {
  // Declare all ROS parameters and save their initial values into config_.
  config_.broker_address =
      declare_parameter<std::string>("broker_address", config_.broker_address);
  config_.broker_port =
      declare_parameter<int>("broker_port", config_.broker_port);
  config_.client_id =
      declare_parameter<std::string>("client_id", config_.client_id);
  config_.username =
      declare_parameter<std::string>("username", config_.username);
  config_.password =
      declare_parameter<std::string>("password", config_.password);
  config_.ca_cert_path =
      declare_parameter<std::string>("ca_cert_path", config_.ca_cert_path);
  config_.qos = declare_parameter<int>("qos", config_.qos);
  config_.keepalive_sec =
      declare_parameter<int>("keepalive_sec", config_.keepalive_sec);
  config_.reconnect_interval_sec = declare_parameter<int>(
      "reconnect_interval_sec", config_.reconnect_interval_sec);
  config_.mqtt_publish_topic = declare_parameter<std::string>(
      "mqtt_publish_topic", config_.mqtt_publish_topic);
  config_.mqtt_subscribe_topic = declare_parameter<std::string>(
      "mqtt_subscribe_topic", config_.mqtt_subscribe_topic);
}

NetworkV2xMqttNode::~NetworkV2xMqttNode() {
  disconnect_mqtt();
}

// --- Configuration & Parameters ---

// Return a thread-safe copy of the current config.
Config NetworkV2xMqttNode::get_config() const {
  std::lock_guard<std::mutex> lock(config_mutex_);
  return config_;
}

// Validate all config fields and write the first error found to error_reason.
bool NetworkV2xMqttNode::validate_config(
    const Config &cfg, std::string &error_reason) {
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
  if (!cfg.ca_cert_path.empty() && !std::filesystem::exists(cfg.ca_cert_path)) {
    error_reason = "ca_cert_path does not exist: " + cfg.ca_cert_path;
    return false;
  }
  return true;
}

// Read all current ROS parameter values into a Config struct.
Config NetworkV2xMqttNode::load_config_from_params() {
  Config cfg;
  get_parameter<std::string>("broker_address", cfg.broker_address);
  get_parameter<int>("broker_port", cfg.broker_port);
  get_parameter<std::string>("client_id", cfg.client_id);
  get_parameter<std::string>("username", cfg.username);
  get_parameter<std::string>("password", cfg.password);
  get_parameter<std::string>("ca_cert_path", cfg.ca_cert_path);
  get_parameter<int>("qos", cfg.qos);
  get_parameter<int>("keepalive_sec", cfg.keepalive_sec);
  get_parameter<int>("reconnect_interval_sec", cfg.reconnect_interval_sec);
  get_parameter<std::string>("mqtt_publish_topic", cfg.mqtt_publish_topic);
  get_parameter<std::string>("mqtt_subscribe_topic", cfg.mqtt_subscribe_topic);

  // Pull the password from the MQTT_PASSWORD env var if the param is empty.
  if (cfg.password.empty()) {
    if (const char *env_pw = std::getenv("MQTT_PASSWORD")) {
      cfg.password = env_pw;
    }
  }
  return cfg;
}

// Handle dynamic ROS parameter updates and re-subscribe on topic/QoS changes.
rcl_interfaces::msg::SetParametersResult
NetworkV2xMqttNode::parameter_update_callback(
    const std::vector<rclcpp::Parameter> &parameters) {
  const Config previous = get_config();
  Config updated = previous;

  // Apply incoming string and integer parameter changes to the temp config.
  auto error_str = update_params<std::string>(
      {{"broker_address", updated.broker_address},
       {"client_id", updated.client_id},
       {"username", updated.username},
       {"password", updated.password},
       {"ca_cert_path", updated.ca_cert_path},
       {"mqtt_publish_topic", updated.mqtt_publish_topic},
       {"mqtt_subscribe_topic", updated.mqtt_subscribe_topic}},
      parameters);

  auto error_int = update_params<int>(
      {{"broker_port", updated.broker_port},
       {"qos", updated.qos},
       {"keepalive_sec", updated.keepalive_sec},
       {"reconnect_interval_sec", updated.reconnect_interval_sec}},
      parameters);

  rcl_interfaces::msg::SetParametersResult result;
  if (error_str || error_int) {
    result.successful = false;
    result.reason = error_str ? *error_str : *error_int;
    return result;
  }

  // Validate the updated config and block connection changes while active.
  std::string validation_error;
  if (!validate_config(updated, validation_error)) {
    result.successful = false;
    result.reason = validation_error;
    return result;
  }

  if (is_active_state(get_current_state()) &&
      connection_params_changed(previous, updated)) {
    result.successful = false;
    result.reason =
        "Cannot modify MQTT connection parameters while active; "
        "deactivate the node first.";
    return result;
  }

  // Save the updated config.
  {
    std::lock_guard<std::mutex> lock(config_mutex_);
    config_ = updated;
  }

  result.successful = true;

  // Skip MQTT re-subscription if neither subscribe topic nor QoS changed.
  const bool topic_changed =
      previous.mqtt_subscribe_topic != updated.mqtt_subscribe_topic;
  const bool qos_changed = previous.qos != updated.qos;
  if (!topic_changed && !qos_changed) {
    return result;
  }

  // Unsubscribe from the old topic and subscribe with the new topic and QoS.
  std::lock_guard<std::mutex> mqtt_lock(mqtt_mutex_);
  if (!mqtt_client_ || !mqtt_client_->is_connected()) {
    return result;
  }

  try {
    if (topic_changed) {
      mqtt_client_->unsubscribe(previous.mqtt_subscribe_topic);
    }
    mqtt_client_->subscribe(updated.mqtt_subscribe_topic, updated.qos);
    RCLCPP_INFO(
        get_logger(), "Re-subscribed to MQTT topic '%s' (QoS %d)",
        updated.mqtt_subscribe_topic.c_str(), updated.qos);
  } catch (const mqtt::exception &e) {
    RCLCPP_ERROR(
        get_logger(), "Failed to re-subscribe to '%s': %s",
        updated.mqtt_subscribe_topic.c_str(), e.what());
  }

  return result;
}

// --- Lifecycle Hooks ---

// Load and validate params, then create the ROS pub/sub and param callback.
carma_ros2_utils::CallbackReturn NetworkV2xMqttNode::handle_on_configure(
    const rclcpp_lifecycle::State &) {
  RCLCPP_INFO(get_logger(), "Configuring NetworkV2xMqttNode");

  Config loaded = load_config_from_params();
  std::string validation_error;
  if (!validate_config(loaded, validation_error)) {
    RCLCPP_ERROR(
        get_logger(), "Invalid configuration: %s", validation_error.c_str());
    return CallbackReturn::FAILURE;
  }

  {
    std::lock_guard<std::mutex> lock(config_mutex_);
    config_ = loaded;
  }

  RCLCPP_INFO_STREAM(get_logger(), "Loaded config: " << loaded);

  param_callback_handle_ = add_on_set_parameters_callback(
      [this](const std::vector<rclcpp::Parameter> &params) {
        return parameter_update_callback(params);
      });

  outbound_uper_sub_ = create_subscription<std_msgs::msg::String>(
      "signed_outbound_uper", 10,
      [this](std_msgs::msg::String::UniquePtr msg) {
        outbound_uper_callback(std::move(msg));
      });

  inbound_uper_pub_ =
      create_publisher<std_msgs::msg::String>("signed_inbound_uper", 10);

  return CallbackReturn::SUCCESS;
}

// Create the MQTT client, register callbacks, connect, and start retry timer.
carma_ros2_utils::CallbackReturn NetworkV2xMqttNode::handle_on_activate(
    const rclcpp_lifecycle::State &) {
  RCLCPP_INFO(get_logger(), "Activating NetworkV2xMqttNode");

  const Config cfg = get_config();
  const std::string uri = build_server_uri(cfg);
  has_connected_once_.store(false);

  {
    std::lock_guard<std::mutex> lock(mqtt_mutex_);
    try {
      mqtt_client_ = std::make_unique<mqtt::async_client>(uri, cfg.client_id);

      // Mark connected and subscribe to the configured MQTT topic on connect.
      auto *raw_client = mqtt_client_.get();
      mqtt_client_->set_connected_handler(
          [this, raw_client](const std::string &) {
            has_connected_once_.store(true);
            const Config c = get_config();
            RCLCPP_INFO(
                get_logger(),
                "Connected to MQTT broker at %s:%d; subscribing to '%s'",
                c.broker_address.c_str(), c.broker_port,
                c.mqtt_subscribe_topic.c_str());
            try {
              raw_client->subscribe(c.mqtt_subscribe_topic, c.qos);
            } catch (const mqtt::exception &e) {
              RCLCPP_ERROR(
                  get_logger(), "Failed to subscribe to '%s': %s",
                  c.mqtt_subscribe_topic.c_str(), e.what());
            }
          });

      // Log a warning whenever the MQTT connection drops.
      mqtt_client_->set_connection_lost_handler(
          [this](const std::string &cause) {
            RCLCPP_WARN(
                get_logger(), "MQTT connection lost (%s). Auto-reconnect on.",
                cause.empty() ? "unknown cause" : cause.c_str());
          });

      // Forward incoming non-empty MQTT messages to the ROS inbound topic.
      mqtt_client_->set_message_callback([this](mqtt::const_message_ptr msg) {
        if (!msg || !inbound_uper_pub_ || !inbound_uper_pub_->is_activated()) {
          return;
        }
        std_msgs::msg::String ros_msg;
        ros_msg.data = msg->get_payload_str();
        if (ros_msg.data.empty()) {
          return;
        }
        inbound_uper_pub_->publish(ros_msg);
      });

      // Kick off the initial async connection to the broker.
      RCLCPP_INFO(get_logger(), "Connecting to MQTT broker at %s", uri.c_str());
      initial_connect_token_ =
          mqtt_client_->connect(build_connect_options(cfg));
    } catch (const mqtt::exception &e) {
      RCLCPP_ERROR(
          get_logger(), "Failed to initialize MQTT client: %s", e.what());
      mqtt_client_.reset();
      initial_connect_token_.reset();
      return CallbackReturn::FAILURE;
    }
  }

  // Start a timer that polls and retries the initial connection.
  connect_retry_timer_ = create_wall_timer(
      std::chrono::seconds(cfg.reconnect_interval_sec),
      [this]() { check_initial_connection(); });

  return CallbackReturn::SUCCESS;
}

carma_ros2_utils::CallbackReturn NetworkV2xMqttNode::handle_on_deactivate(
    const rclcpp_lifecycle::State &) {
  RCLCPP_INFO(get_logger(), "Deactivating NetworkV2xMqttNode");
  disconnect_mqtt();
  return CallbackReturn::SUCCESS;
}

// Disconnect MQTT and reset all ROS pub/sub and parameter handles.
carma_ros2_utils::CallbackReturn NetworkV2xMqttNode::handle_on_cleanup(
    const rclcpp_lifecycle::State &) {
  RCLCPP_INFO(get_logger(), "Cleaning up NetworkV2xMqttNode");
  disconnect_mqtt();
  param_callback_handle_.reset();
  outbound_uper_sub_.reset();
  inbound_uper_pub_.reset();
  return CallbackReturn::SUCCESS;
}

carma_ros2_utils::CallbackReturn NetworkV2xMqttNode::handle_on_shutdown(
    const rclcpp_lifecycle::State &) {
  RCLCPP_INFO(get_logger(), "Shutting down NetworkV2xMqttNode");
  disconnect_mqtt();
  param_callback_handle_.reset();
  return CallbackReturn::SUCCESS;
}

// --- MQTT Helpers & ROS Callbacks ---

// Check the initial connect attempt, log errors, and retry until connected.
void NetworkV2xMqttNode::check_initial_connection() {
  const Config cfg = get_config();
  bool finished_initial_connect = false;

  {
    std::lock_guard<std::mutex> lock(mqtt_mutex_);

    if (!mqtt_client_) {
      finished_initial_connect = true;
    } else if (has_connected_once_.load() || mqtt_client_->is_connected()) {
      // Clear the connect token and mark initial connection complete.
      has_connected_once_.store(true);
      initial_connect_token_.reset();
      finished_initial_connect = true;
    } else if (initial_connect_token_ && !initial_connect_token_->is_complete()) {
      // Current connect attempt is still running; wait for the next tick.
      return;
    } else {
      // Consume the completed connect token and log any connection error.
      if (initial_connect_token_) {
        try {
          initial_connect_token_->wait();
        } catch (const mqtt::exception &e) {
          RCLCPP_ERROR(
              get_logger(),
              "Initial MQTT connection failed: %s. Retrying in %ds...",
              e.what(), cfg.reconnect_interval_sec);
        }
        initial_connect_token_.reset();
      }

      // Start a new connect attempt if we are still disconnected.
      if (mqtt_client_->is_connected()) {
        has_connected_once_.store(true);
        finished_initial_connect = true;
      } else {
        try {
          RCLCPP_INFO(
              get_logger(), "Retrying MQTT connection to %s",
              build_server_uri(cfg).c_str());
          initial_connect_token_ =
              mqtt_client_->connect(build_connect_options(cfg));
        } catch (const mqtt::exception &e) {
          RCLCPP_ERROR(
              get_logger(), "MQTT connect retry threw exception: %s", e.what());
        }
      }
    }
  }

  // Stop the retry timer once the initial connection finishes.
  if (finished_initial_connect) {
    stop_timer(connect_retry_timer_);
  }
}

// Stop the retry timer, disconnect the MQTT client, and clean up its handle.
void NetworkV2xMqttNode::disconnect_mqtt() {
  stop_timer(connect_retry_timer_);

  // Move the MQTT client out of mqtt_client_ under the lock.
  std::unique_ptr<mqtt::async_client> client_to_close;
  {
    std::lock_guard<std::mutex> lock(mqtt_mutex_);
    initial_connect_token_.reset();
    client_to_close = std::move(mqtt_client_);
  }

  has_connected_once_.store(false);

  if (!client_to_close) {
    return;
  }

  // Disable Paho callbacks and disconnect with a 2-second timeout.
  client_to_close->disable_callbacks();
  try {
    if (client_to_close->is_connected()) {
      client_to_close->disconnect()->wait_for(std::chrono::seconds(2));
    }
  } catch (const mqtt::exception &e) {
    RCLCPP_WARN(get_logger(), "Error during MQTT disconnect: %s", e.what());
  }
}

// Publish outbound ROS messages to the configured MQTT publish topic.
void NetworkV2xMqttNode::outbound_uper_callback(
    std_msgs::msg::String::UniquePtr msg) {
  // Ignore messages when the node is inactive or the payload is empty.
  if (!is_active_state(get_current_state())) {
    return;
  }

  if (!msg || msg->data.empty()) {
    RCLCPP_WARN(
        get_logger(), "Received empty outbound UPER message; ignoring.");
    return;
  }

  // Check connection status and publish the payload over MQTT.
  const Config cfg = get_config();
  std::lock_guard<std::mutex> lock(mqtt_mutex_);
  if (!mqtt_client_ || !mqtt_client_->is_connected()) {
    RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Cannot publish: MQTT client is not connected.");
    return;
  }

  try {
    auto mqtt_msg =
        mqtt::make_message(cfg.mqtt_publish_topic, msg->data, cfg.qos, false);
    mqtt_client_->publish(mqtt_msg);
  } catch (const mqtt::exception &e) {
    RCLCPP_WARN(get_logger(), "MQTT publish failed: %s", e.what());
  }
}

}  // namespace network_v2x_mqtt

#include "rclcpp_components/register_node_macro.hpp"

RCLCPP_COMPONENTS_REGISTER_NODE(network_v2x_mqtt::NetworkV2xMqttNode)
