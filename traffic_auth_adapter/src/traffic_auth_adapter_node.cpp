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

#include "traffic_auth_adapter/traffic_auth_adapter_node.hpp"

#include <map>

namespace traffic_auth_adapter
{
  namespace std_ph = std::placeholders;

  namespace
  {
    constexpr uint16_t BSM_ID = 20;
    constexpr int THROTTLE_MS = 5000;

    // J2735 message IDs, and the ByteArray message_type which CARMA uses for each
    const std::map<uint16_t, std::string> MESSAGE_TYPES = {
        {18, "MAP"},
        {19, "SPAT"},
        {BSM_ID, "BSM"},
        {31, "TIM"},
        {240, "MobilityRequest"},
        {241, "MobilityResponse"},
        {242, "MobilityPath"},
        {243, "MobilityOperation"},
        {244, "TrafficControlRequest"},
        {245, "TrafficControlMessage"}};

    // CARMA specific messages use the J2735 test message IDs
    bool is_carma_message(uint16_t id)
    {
      return id >= 240 && id <= 245;
    }

    // The first two bytes of a UPER encoded MessageFrame are its message ID
    uint16_t get_message_id(const std::vector<uint8_t> &uper)
    {
      if (uper.size() < 2)
      {
        throw std::invalid_argument("Message is too short to contain a message ID");
      }
      return static_cast<uint16_t>((uper[0] << 8) | uper[1]);
    }

    void set_message_id(std::vector<uint8_t> &uper, uint16_t id)
    {
      uper[0] = static_cast<uint8_t>(id >> 8);
      uper[1] = static_cast<uint8_t>(id & 0xFF);
    }
  } // namespace

  TrafficAuthAdapter::TrafficAuthAdapter(const rclcpp::NodeOptions &options)
      : carma_ros2_utils::CarmaLifecycleNode(options)
  {
    // Declare parameters
    config_.sdk_url = declare_parameter<std::string>("sdk_url", config_.sdk_url);
    config_.psid = declare_parameter<int>("psid", config_.psid);
    config_.request_timeout_ms = declare_parameter<int>("request_timeout_ms", config_.request_timeout_ms);
    config_.enable_bsm_id_workaround =
        declare_parameter<bool>("enable_bsm_id_workaround", config_.enable_bsm_id_workaround);
  }

  carma_ros2_utils::CallbackReturn TrafficAuthAdapter::handle_on_configure(const rclcpp_lifecycle::State &)
  {
    // Load parameters
    config_ = Config();
    get_parameter<std::string>("sdk_url", config_.sdk_url);
    get_parameter<int>("psid", config_.psid);
    get_parameter<int>("request_timeout_ms", config_.request_timeout_ms);
    get_parameter<bool>("enable_bsm_id_workaround", config_.enable_bsm_id_workaround);
    RCLCPP_INFO_STREAM(get_logger(), "Loaded params: " << config_);

    if (config_.request_timeout_ms <= 0)
    {
      // curl treats 0 as no timeout, which could block the node forever
      RCLCPP_ERROR_STREAM(get_logger(), "request_timeout_ms must be greater than 0");
      return CallbackReturn::FAILURE;
    }

    if (config_.enable_bsm_id_workaround)
    {
      RCLCPP_WARN_STREAM(get_logger(), "enable_bsm_id_workaround is on. CARMA specific messages will be signed with "
                                       "the wrong message ID. This is for testing only.");
    }

    sdk_client_ = std::make_unique<TrafficAuthSdkClient>(config_.sdk_url, config_.psid, config_.request_timeout_ms);

    // The SDK may still be starting, so this is only a warning. Messages are dropped until it is ready
    try
    {
      const std::string state = sdk_client_->get_state();
      if (state != "READY")
      {
        RCLCPP_WARN_STREAM(get_logger(), "TrafficAuth SDK is not ready to sign messages. State: " << state);
      }
    }
    catch (const TrafficAuthSdkError &e)
    {
      RCLCPP_WARN_STREAM(get_logger(), "TrafficAuth SDK is not available: " << e.what());
    }

    // Setup publishers
    outbound_signed_binary_pub_ =
        create_publisher<carma_driver_msgs::msg::ByteArray>("outbound_signed_binary_msg", 10);
    inbound_binary_pub_ = create_publisher<carma_driver_msgs::msg::ByteArray>("inbound_binary_msg", 10);

    // Setup subscribers
    outbound_callback_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    rclcpp::SubscriptionOptions outbound_options;
    outbound_options.callback_group = outbound_callback_group_;
    outbound_binary_sub_ = create_subscription<carma_driver_msgs::msg::ByteArray>(
        "outbound_binary_msg", 10,
        std::bind(&TrafficAuthAdapter::outbound_binary_callback, this, std_ph::_1), outbound_options);

    inbound_callback_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    rclcpp::SubscriptionOptions inbound_options;
    inbound_options.callback_group = inbound_callback_group_;
    inbound_signed_binary_sub_ = create_subscription<carma_driver_msgs::msg::ByteArray>(
        "inbound_signed_binary_msg", 10,
        std::bind(&TrafficAuthAdapter::inbound_signed_binary_callback, this, std_ph::_1), inbound_options);

    // Return success if everything initialized successfully
    return CallbackReturn::SUCCESS;
  }

  void TrafficAuthAdapter::outbound_binary_callback(carma_driver_msgs::msg::ByteArray::UniquePtr msg)
  {
    try
    {
      const uint16_t id = get_message_id(msg->content);
      if (config_.enable_bsm_id_workaround && is_carma_message(id))
      {
        set_message_id(msg->content, BSM_ID);
      }
      msg->content = sdk_client_->sign(msg->content);
    }
    catch (const std::exception &e)
    {
      RCLCPP_ERROR_STREAM_THROTTLE(get_logger(), *get_clock(), THROTTLE_MS,
                                   "Dropped outbound " << msg->message_type << ", unable to sign it: " << e.what());
      return;
    }
    outbound_signed_binary_pub_->publish(std::move(msg));
  }

  void TrafficAuthAdapter::inbound_signed_binary_callback(carma_driver_msgs::msg::ByteArray::UniquePtr msg)
  {
    try
    {
      msg->content = sdk_client_->validate(msg->content);
      uint16_t id = get_message_id(msg->content);

      if (config_.enable_bsm_id_workaround && id == BSM_ID)
      {
        // The signed ID may have been replaced by the sender. The real one is only known from the message type
        for (const auto &type : MESSAGE_TYPES)
        {
          if (is_carma_message(type.first) && type.second == msg->message_type)
          {
            id = type.first;
            set_message_id(msg->content, id);
          }
        }
      }

      // Use the type from the validated message, because the received message_type is not covered by the signature
      const auto type = MESSAGE_TYPES.find(id);
      if (type != MESSAGE_TYPES.end())
      {
        msg->message_type = type->second;
      }
      else
      {
        msg->message_type = "Unknown";
      }
    }
    catch (const std::exception &e)
    {
      RCLCPP_WARN_STREAM_THROTTLE(get_logger(), *get_clock(), THROTTLE_MS,
                                  "Dropped inbound " << msg->message_type << ", unable to validate it: " << e.what());
      return;
    }
    inbound_binary_pub_->publish(std::move(msg));
  }

} // traffic_auth_adapter

#include "rclcpp_components/register_node_macro.hpp"

// Register the component with class_loader
RCLCPP_COMPONENTS_REGISTER_NODE(traffic_auth_adapter::TrafficAuthAdapter)
