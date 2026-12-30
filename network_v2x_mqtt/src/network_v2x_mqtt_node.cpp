#include "network_v2x_mqtt/network_v2x_mqtt_node.hpp"

#include <chrono>
#include <cstdlib>
#include <exception>
#include <memory>
#include <utility>

#include <lifecycle_msgs/msg/state.hpp>

namespace network_v2x_mqtt {

namespace {

// Production IMqttClient wrapper around Paho's mqtt::async_client.
class PahoMqttClient : public IMqttClient {
public:
  PahoMqttClient(const std::string &uri, const std::string &client_id)
      : client_(uri, client_id) {}

  void set_connected_handler(ConnectedHandler cb) override {
    client_.set_connected_handler(std::move(cb));
  }

  void set_connection_lost_handler(ConnectionLostHandler cb) override {
    client_.set_connection_lost_handler(std::move(cb));
  }

  void set_message_callback(MessageCallback cb) override {
    client_.set_message_callback(
        [cb = std::move(cb)](mqtt::const_message_ptr msg) {
          if (msg && cb) {
            cb(msg->get_payload_str());
          }
        });
  }

  void disable_callbacks() override { client_.disable_callbacks(); }

  void connect(const mqtt::connect_options &opts) override {
    client_.connect(opts);
  }

  void disconnect(std::chrono::milliseconds timeout) override {
    client_.disconnect()->wait_for(timeout);
  }

  bool is_connected() const override { return client_.is_connected(); }

  void subscribe(const std::string &topic, int qos) override {
    client_.subscribe(topic, qos);
  }

  void publish(
      const std::string &topic, const std::string &payload, int qos,
      bool retained) override {
    auto mqtt_msg = mqtt::make_message(topic, payload, qos, retained);
    client_.publish(mqtt_msg);
  }

private:
  mqtt::async_client client_;
};

// Cancel and clear a ROS timer if it is active.
template <typename TimerPtr>
void stop_timer(TimerPtr &timer) {
  if (timer) {
    timer->cancel();
    timer.reset();
  }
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
  // Set the default factory to construct real Paho MQTT clients.
  mqtt_client_factory_ = [](const std::string &uri,
                            const std::string &client_id) {
    return std::make_unique<PahoMqttClient>(uri, client_id);
  };

  // Declare and read all static ROS parameters into config_.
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

  // Pull the password from the MQTT_PASSWORD env var if the param is empty.
  if (config_.password.empty()) {
    if (const char *env_pw = std::getenv("MQTT_PASSWORD")) {
      config_.password = env_pw;
    }
  }
}

NetworkV2xMqttNode::~NetworkV2xMqttNode() {
  disconnect_mqtt();
}

// Replace the MQTT client factory (used to inject a fake client in tests).
void NetworkV2xMqttNode::set_mqtt_client_factory(MqttClientFactory factory) {
  mqtt_client_factory_ = std::move(factory);
}

// --- Lifecycle Hooks ---

// Create the ROS outbound subscriber and inbound publisher.
carma_ros2_utils::CallbackReturn NetworkV2xMqttNode::handle_on_configure(
    const rclcpp_lifecycle::State &) {
  RCLCPP_INFO_STREAM(
      get_logger(), "Configuring NetworkV2xMqttNode with config: " << config_);

  outbound_uper_sub_ = create_subscription<std_msgs::msg::String>(
      "signed_outbound_uper", 10,
      [this](std_msgs::msg::String::UniquePtr msg) {
        outbound_uper_callback(std::move(msg));
      });

  inbound_uper_pub_ =
      create_publisher<std_msgs::msg::String>("signed_inbound_uper", 10);

  return CallbackReturn::SUCCESS;
}

// Create the MQTT client, wire up callbacks, connect, and start retry timer.
carma_ros2_utils::CallbackReturn NetworkV2xMqttNode::handle_on_activate(
    const rclcpp_lifecycle::State &) {
  RCLCPP_INFO(get_logger(), "Activating NetworkV2xMqttNode");
  const std::string uri = build_server_uri(config_);

  {
    std::lock_guard<std::mutex> lock(mqtt_mutex_);
    try {
      mqtt_client_ = mqtt_client_factory_(uri, config_.client_id);
    } catch (const std::exception &e) {
      RCLCPP_ERROR(
          get_logger(), "Failed to create MQTT client: %s", e.what());
      return CallbackReturn::FAILURE;
    }

    // Subscribe to the configured MQTT topic whenever a connection succeeds.
    auto *raw_client = mqtt_client_.get();
    mqtt_client_->set_connected_handler([this, raw_client](const std::string &) {
      RCLCPP_INFO(
          get_logger(),
          "Connected to MQTT broker at %s:%d; subscribing to '%s'",
          config_.broker_address.c_str(), config_.broker_port,
          config_.mqtt_subscribe_topic.c_str());
      try {
        raw_client->subscribe(config_.mqtt_subscribe_topic, config_.qos);
      } catch (const std::exception &e) {
        RCLCPP_ERROR(
            get_logger(), "Failed to subscribe to '%s': %s",
            config_.mqtt_subscribe_topic.c_str(), e.what());
      }
    });

    // Log a warning whenever the MQTT connection drops.
    mqtt_client_->set_connection_lost_handler([this](const std::string &cause) {
      RCLCPP_WARN(
          get_logger(), "MQTT connection lost (%s). Auto-reconnect active.",
          cause.empty() ? "unknown cause" : cause.c_str());
    });

    // Forward incoming non-empty MQTT messages to the ROS inbound topic.
    mqtt_client_->set_message_callback([this](const std::string &payload) {
      if (payload.empty() || !inbound_uper_pub_ ||
          !inbound_uper_pub_->is_activated()) {
        return;
      }
      std_msgs::msg::String ros_msg;
      ros_msg.data = payload;
      inbound_uper_pub_->publish(ros_msg);
    });

    // Kick off the initial async connection to the broker.
    try {
      RCLCPP_INFO(get_logger(), "Connecting to MQTT broker at %s", uri.c_str());
      mqtt_client_->connect(build_connect_options(config_));
    } catch (const std::exception &e) {
      RCLCPP_ERROR(
          get_logger(), "Initial MQTT connect failed: %s. Will retry.",
          e.what());
    }
  }

  // Start a periodic timer to retry connecting until the first connect works.
  connect_retry_timer_ = create_wall_timer(
      std::chrono::seconds(config_.reconnect_interval_sec),
      [this]() { retry_initial_connection(); });

  return CallbackReturn::SUCCESS;
}

carma_ros2_utils::CallbackReturn NetworkV2xMqttNode::handle_on_deactivate(
    const rclcpp_lifecycle::State &) {
  RCLCPP_INFO(get_logger(), "Deactivating NetworkV2xMqttNode");
  disconnect_mqtt();
  return CallbackReturn::SUCCESS;
}

carma_ros2_utils::CallbackReturn NetworkV2xMqttNode::handle_on_cleanup(
    const rclcpp_lifecycle::State &) {
  RCLCPP_INFO(get_logger(), "Cleaning up NetworkV2xMqttNode");
  disconnect_mqtt();
  outbound_uper_sub_.reset();
  inbound_uper_pub_.reset();
  return CallbackReturn::SUCCESS;
}

carma_ros2_utils::CallbackReturn NetworkV2xMqttNode::handle_on_shutdown(
    const rclcpp_lifecycle::State &) {
  RCLCPP_INFO(get_logger(), "Shutting down NetworkV2xMqttNode");
  disconnect_mqtt();
  return CallbackReturn::SUCCESS;
}

// --- MQTT Helpers & ROS Callbacks ---

// Retry connecting if still disconnected, or stop the timer once connected.
void NetworkV2xMqttNode::retry_initial_connection() {
  bool done = false;

  {
    std::lock_guard<std::mutex> lock(mqtt_mutex_);
    if (!mqtt_client_ || mqtt_client_->is_connected()) {
      done = true;
    } else {
      try {
        RCLCPP_INFO(
            get_logger(), "Retrying MQTT connection to %s",
            build_server_uri(config_).c_str());
        mqtt_client_->connect(build_connect_options(config_));
        done = mqtt_client_->is_connected();
      } catch (const std::exception &e) {
        RCLCPP_WARN(
            get_logger(), "MQTT connect retry failed: %s", e.what());
      }
    }
  }

  if (done) {
    stop_timer(connect_retry_timer_);
  }
}

// Stop the retry timer, disconnect the MQTT client, and clear its handle.
void NetworkV2xMqttNode::disconnect_mqtt() {
  stop_timer(connect_retry_timer_);

  std::unique_ptr<IMqttClient> client_to_close;
  {
    std::lock_guard<std::mutex> lock(mqtt_mutex_);
    client_to_close = std::move(mqtt_client_);
  }

  if (!client_to_close) {
    return;
  }

  // Disable callbacks and disconnect with a 2-second timeout.
  client_to_close->disable_callbacks();
  try {
    if (client_to_close->is_connected()) {
      client_to_close->disconnect(std::chrono::seconds(2));
    }
  } catch (const std::exception &e) {
    RCLCPP_WARN(get_logger(), "Error during MQTT disconnect: %s", e.what());
  }
}

// Publish outbound ROS messages to the configured MQTT publish topic.
void NetworkV2xMqttNode::outbound_uper_callback(
    std_msgs::msg::String::UniquePtr msg) {
  // Ignore messages when the node is inactive or the payload is empty.
  if (get_current_state().id() !=
      lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE) {
    return;
  }

  if (!msg || msg->data.empty()) {
    RCLCPP_WARN(
        get_logger(), "Received empty outbound UPER message; ignoring.");
    return;
  }

  // Publish the payload over MQTT if the client is connected.
  std::lock_guard<std::mutex> lock(mqtt_mutex_);
  if (!mqtt_client_ || !mqtt_client_->is_connected()) {
    RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Cannot publish: MQTT client is not connected.");
    return;
  }

  try {
    mqtt_client_->publish(
        config_.mqtt_publish_topic, msg->data, config_.qos, false);
  } catch (const std::exception &e) {
    RCLCPP_WARN(get_logger(), "MQTT publish failed: %s", e.what());
  }
}

}  // namespace network_v2x_mqtt

#include "rclcpp_components/register_node_macro.hpp"

RCLCPP_COMPONENTS_REGISTER_NODE(network_v2x_mqtt::NetworkV2xMqttNode)
