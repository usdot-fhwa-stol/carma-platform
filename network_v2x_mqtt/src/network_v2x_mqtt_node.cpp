#include "network_v2x_mqtt/network_v2x_mqtt_node.hpp"

#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <functional>
#include <memory>

#include <lifecycle_msgs/msg/state.hpp>

namespace network_v2x_mqtt
{

  namespace std_ph = std::placeholders;

  namespace
  {

    bool connection_params_changed(const Config &a, const Config &b)
    {
      return a.broker_address != b.broker_address ||
             a.broker_port != b.broker_port ||
             a.client_id != b.client_id ||
             a.username != b.username ||
             a.password != b.password ||
             a.ca_cert_path != b.ca_cert_path ||
             a.keepalive_sec != b.keepalive_sec ||
             a.reconnect_interval_sec != b.reconnect_interval_sec;
    }

    std::string build_server_uri(const Config &cfg)
    {
      const std::string scheme = cfg.ca_cert_path.empty() ? "tcp://" : "ssl://";
      return scheme + cfg.broker_address + ":" + std::to_string(cfg.broker_port);
    }

    mqtt::connect_options build_connect_options(const Config &cfg)
    {
      auto builder = mqtt::connect_options_builder()
                         .clean_session(true)
                         .keep_alive_interval(std::chrono::seconds(cfg.keepalive_sec))
                         .connect_timeout(std::chrono::seconds(10))
                         .automatic_reconnect(
                             std::chrono::seconds(cfg.reconnect_interval_sec),
                             std::chrono::seconds(cfg.reconnect_interval_sec * 10));

      if (!cfg.username.empty())
      {
        builder.user_name(cfg.username);
        if (!cfg.password.empty())
        {
          builder.password(cfg.password);
        }
      }

      if (!cfg.ca_cert_path.empty())
      {
        mqtt::ssl_options ssl_opts;
        ssl_opts.set_trust_store(cfg.ca_cert_path);
        ssl_opts.set_enable_server_cert_auth(true);
        ssl_opts.set_verify(true); // Enforce hostname/SAN verification
        builder.ssl(std::move(ssl_opts));
      }

      return builder.finalize();
    }

  } // namespace

  NetworkV2xMqttNode::NetworkV2xMqttNode(const rclcpp::NodeOptions &options)
      : carma_ros2_utils::CarmaLifecycleNode(options)
  {
    Config defaults;
    defaults.broker_address = declare_parameter<std::string>("broker_address", defaults.broker_address);
    defaults.broker_port = declare_parameter<int>("broker_port", defaults.broker_port);
    defaults.client_id = declare_parameter<std::string>("client_id", defaults.client_id);
    defaults.username = declare_parameter<std::string>("username", defaults.username);
    defaults.password = declare_parameter<std::string>("password", defaults.password);
    defaults.ca_cert_path = declare_parameter<std::string>("ca_cert_path", defaults.ca_cert_path);
    defaults.qos = declare_parameter<int>("qos", defaults.qos);
    defaults.keepalive_sec = declare_parameter<int>("keepalive_sec", defaults.keepalive_sec);
    defaults.reconnect_interval_sec =
        declare_parameter<int>("reconnect_interval_sec", defaults.reconnect_interval_sec);
    defaults.mqtt_publish_topic =
        declare_parameter<std::string>("mqtt_publish_topic", defaults.mqtt_publish_topic);
    defaults.mqtt_subscribe_topic =
        declare_parameter<std::string>("mqtt_subscribe_topic", defaults.mqtt_subscribe_topic);

    std::lock_guard<std::mutex> lock(config_mutex_);
    config_ = defaults;
  }

  NetworkV2xMqttNode::~NetworkV2xMqttNode()
  {
    disconnect_mqtt();
  }

  // --- Configuration & Parameters ---

  Config NetworkV2xMqttNode::get_config() const
  {
    std::lock_guard<std::mutex> lock(config_mutex_);
    return config_;
  }

  bool NetworkV2xMqttNode::validate_config(const Config &cfg, std::string &error_reason)
  {
    if (cfg.broker_address.empty())
    {
      error_reason = "broker_address must not be empty";
      return false;
    }
    if (cfg.broker_port < 1 || cfg.broker_port > 65535)
    {
      error_reason = "broker_port must be in range [1, 65535]";
      return false;
    }
    if (cfg.qos < 0 || cfg.qos > 2)
    {
      error_reason = "qos must be 0, 1, or 2";
      return false;
    }
    if (cfg.keepalive_sec < 0)
    {
      error_reason = "keepalive_sec must be >= 0";
      return false;
    }
    if (cfg.reconnect_interval_sec < 1)
    {
      error_reason = "reconnect_interval_sec must be >= 1";
      return false;
    }
    if (cfg.mqtt_publish_topic.empty())
    {
      error_reason = "mqtt_publish_topic must not be empty";
      return false;
    }
    if (cfg.mqtt_subscribe_topic.empty())
    {
      error_reason = "mqtt_subscribe_topic must not be empty";
      return false;
    }
    if (!cfg.ca_cert_path.empty() && !std::filesystem::exists(cfg.ca_cert_path))
    {
      error_reason = "ca_cert_path does not exist: " + cfg.ca_cert_path;
      return false;
    }
    return true;
  }

  Config NetworkV2xMqttNode::load_config_from_params()
  {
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

    // Allow supplying password via environment variable instead of YAML
    if (cfg.password.empty())
    {
      if (const char *env_pw = std::getenv("MQTT_PASSWORD"))
      {
        cfg.password = env_pw;
      }
    }
    return cfg;
  }

  rcl_interfaces::msg::SetParametersResult NetworkV2xMqttNode::parameter_update_callback(
      const std::vector<rclcpp::Parameter> &parameters)
  {
    Config previous = get_config();
    Config updated = previous;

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
    if (error_str || error_int)
    {
      result.successful = false;
      result.reason = error_str ? *error_str : *error_int;
      return result;
    }

    std::string validation_error;
    if (!validate_config(updated, validation_error))
    {
      result.successful = false;
      result.reason = validation_error;
      return result;
    }

    const bool is_active =
        get_current_state().id() == lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE;
    if (is_active && connection_params_changed(previous, updated))
    {
      result.successful = false;
      result.reason =
          "Cannot modify MQTT connection parameters while active; deactivate the node first.";
      return result;
    }

    {
      std::lock_guard<std::mutex> lock(config_mutex_);
      config_ = updated;
    }

    std::lock_guard<std::mutex> mqtt_lock(mqtt_mutex_);
    if (mqtt_client_ && mqtt_client_->is_connected())
    {
      if (previous.mqtt_subscribe_topic != updated.mqtt_subscribe_topic ||
          previous.qos != updated.qos)
      {
        try
        {
          if (previous.mqtt_subscribe_topic != updated.mqtt_subscribe_topic)
          {
            mqtt_client_->unsubscribe(previous.mqtt_subscribe_topic);
          }
          mqtt_client_->subscribe(updated.mqtt_subscribe_topic, updated.qos);
          RCLCPP_INFO(
              get_logger(), "Re-subscribed to MQTT topic '%s' (QoS %d)",
              updated.mqtt_subscribe_topic.c_str(), updated.qos);
        }
        catch (const mqtt::exception &e)
        {
          RCLCPP_ERROR(
              get_logger(), "Failed to re-subscribe to '%s': %s",
              updated.mqtt_subscribe_topic.c_str(), e.what());
        }
      }
    }

    result.successful = true;
    return result;
  }

  // --- Lifecycle Hooks ---

  carma_ros2_utils::CallbackReturn NetworkV2xMqttNode::handle_on_configure(
      const rclcpp_lifecycle::State &)
  {
    RCLCPP_INFO(get_logger(), "Configuring NetworkV2xMqttNode");

    Config loaded = load_config_from_params();
    std::string validation_error;
    if (!validate_config(loaded, validation_error))
    {
      RCLCPP_ERROR(get_logger(), "Invalid configuration: %s", validation_error.c_str());
      return CallbackReturn::FAILURE;
    }

    {
      std::lock_guard<std::mutex> lock(config_mutex_);
      config_ = loaded;
    }

    RCLCPP_INFO_STREAM(get_logger(), "Loaded config: " << loaded);

    param_callback_handle_ = add_on_set_parameters_callback(
        std::bind(&NetworkV2xMqttNode::parameter_update_callback, this, std_ph::_1));

    outbound_uper_sub_ = create_subscription<std_msgs::msg::String>(
        "signed_outbound_uper", 10,
        std::bind(&NetworkV2xMqttNode::outbound_uper_callback, this, std_ph::_1));

    inbound_uper_pub_ = create_publisher<std_msgs::msg::String>("signed_inbound_uper", 10);

    return CallbackReturn::SUCCESS;
  }

  carma_ros2_utils::CallbackReturn NetworkV2xMqttNode::handle_on_activate(
      const rclcpp_lifecycle::State &)
  {
    RCLCPP_INFO(get_logger(), "Activating NetworkV2xMqttNode");

    const Config cfg = get_config();
    const std::string uri = build_server_uri(cfg);
    has_connected_once_.store(false);

    {
      std::lock_guard<std::mutex> lock(mqtt_mutex_);
      try
      {
        mqtt_client_ = std::make_unique<mqtt::async_client>(uri, cfg.client_id);
        auto *raw_client = mqtt_client_.get();

        mqtt_client_->set_connected_handler([this, raw_client](const std::string &)
                                            {
        has_connected_once_.store(true);
        const Config c = get_config();
        RCLCPP_INFO(
          get_logger(), "Connected to MQTT broker at %s:%d; subscribing to '%s'",
          c.broker_address.c_str(), c.broker_port, c.mqtt_subscribe_topic.c_str());
        try {
          raw_client->subscribe(c.mqtt_subscribe_topic, c.qos);
        } catch (const mqtt::exception & e) {
          RCLCPP_ERROR(
            get_logger(), "Failed to subscribe to '%s': %s",
            c.mqtt_subscribe_topic.c_str(), e.what());
        } });

        mqtt_client_->set_connection_lost_handler([this](const std::string &cause)
                                                  { RCLCPP_WARN(
                                                        get_logger(), "MQTT connection lost (%s). Auto-reconnect active.",
                                                        cause.empty() ? "unknown cause" : cause.c_str()); });

        mqtt_client_->set_message_callback([this](mqtt::const_message_ptr msg)
                                           {
        if (!msg || msg->get_payload_str().empty()) {
          return;
        }
        if (!inbound_uper_pub_ || !inbound_uper_pub_->is_activated()) {
          return;
        }
        std_msgs::msg::String ros_msg;
        ros_msg.data = msg->get_payload_str();
        inbound_uper_pub_->publish(ros_msg); });

        RCLCPP_INFO(get_logger(), "Connecting to MQTT broker at %s", uri.c_str());
        initial_connect_token_ = mqtt_client_->connect(build_connect_options(cfg));
      }
      catch (const mqtt::exception &e)
      {
        RCLCPP_ERROR(get_logger(), "Failed to initialize MQTT client: %s", e.what());
        mqtt_client_.reset();
        initial_connect_token_.reset();
        return CallbackReturn::FAILURE;
      }
    }

    // Monitor the initial connection and retry until it succeeds
    connect_retry_timer_ = create_wall_timer(
        std::chrono::seconds(cfg.reconnect_interval_sec),
        std::bind(&NetworkV2xMqttNode::check_initial_connection, this));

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

  // --- MQTT Helpers & ROS Callbacks ---

  void NetworkV2xMqttNode::check_initial_connection()
  {
    if (has_connected_once_.load())
    {
      if (connect_retry_timer_)
      {
        connect_retry_timer_->cancel();
        connect_retry_timer_.reset();
      }
      std::lock_guard<std::mutex> lock(mqtt_mutex_);
      initial_connect_token_.reset();
      return;
    }

    const Config cfg = get_config();
    std::lock_guard<std::mutex> lock(mqtt_mutex_);
    if (!mqtt_client_)
    {
      return;
    }

    if (mqtt_client_->is_connected())
    {
      has_connected_once_.store(true);
      initial_connect_token_.reset();
      if (connect_retry_timer_)
      {
        connect_retry_timer_->cancel();
        connect_retry_timer_.reset();
      }
      return;
    }

    if (initial_connect_token_ && !initial_connect_token_->is_complete())
    {
      return; // Connection attempt is still in flight
    }

    if (initial_connect_token_)
    {
      try
      {
        initial_connect_token_->wait();
      }
      catch (const mqtt::exception &e)
      {
        RCLCPP_ERROR(
            get_logger(), "Initial MQTT connection failed: %s. Retrying in %ds...",
            e.what(), cfg.reconnect_interval_sec);
      }
      initial_connect_token_.reset();
    }

    if (!mqtt_client_->is_connected())
    {
      try
      {
        RCLCPP_INFO(
            get_logger(), "Retrying MQTT connection to %s", build_server_uri(cfg).c_str());
        initial_connect_token_ = mqtt_client_->connect(build_connect_options(cfg));
      }
      catch (const mqtt::exception &e)
      {
        RCLCPP_ERROR(get_logger(), "MQTT connect retry threw exception: %s", e.what());
      }
    }
  }

  void NetworkV2xMqttNode::disconnect_mqtt()
  {
    if (connect_retry_timer_)
    {
      connect_retry_timer_->cancel();
      connect_retry_timer_.reset();
    }

    std::unique_ptr<mqtt::async_client> client_to_close;
    {
      std::lock_guard<std::mutex> lock(mqtt_mutex_);
      initial_connect_token_.reset();
      client_to_close = std::move(mqtt_client_);
    }

    has_connected_once_.store(false);

    if (!client_to_close)
    {
      return;
    }

    // Disconnect and destroy outside mqtt_mutex_ to prevent deadlocks with Paho threads
    client_to_close->disable_callbacks();
    try
    {
      if (client_to_close->is_connected())
      {
        client_to_close->disconnect()->wait_for(std::chrono::seconds(2));
      }
    }
    catch (const mqtt::exception &e)
    {
      RCLCPP_WARN(get_logger(), "Error during MQTT disconnect: %s", e.what());
    }
  }

  void NetworkV2xMqttNode::outbound_uper_callback(std_msgs::msg::String::UniquePtr msg)
  {
    if (get_current_state().id() != lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE)
    {
      return;
    }

    if (!msg || msg->data.empty())
    {
      RCLCPP_WARN(get_logger(), "Received empty outbound UPER message; ignoring.");
      return;
    }

    const Config cfg = get_config();
    std::lock_guard<std::mutex> lock(mqtt_mutex_);
    if (!mqtt_client_ || !mqtt_client_->is_connected())
    {
      RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 5000,
          "Cannot publish: MQTT client is not connected.");
      return;
    }

    try
    {
      auto mqtt_msg = mqtt::make_message(cfg.mqtt_publish_topic, msg->data, cfg.qos, false);
      mqtt_client_->publish(mqtt_msg);
    }
    catch (const mqtt::exception &e)
    {
      RCLCPP_WARN(get_logger(), "MQTT publish failed: %s", e.what());
    }
  }

} // namespace network_v2x_mqtt

#include "rclcpp_components/register_node_macro.hpp"

RCLCPP_COMPONENTS_REGISTER_NODE(network_v2x_mqtt::NetworkV2xMqttNode)
