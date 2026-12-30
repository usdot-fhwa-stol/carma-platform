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

#include <ament_index_cpp/get_package_share_directory.hpp>

namespace traffic_auth_adapter
{
  namespace std_ph = std::placeholders;

  namespace
  {
    constexpr uint16_t PSM_ID = 32;
    constexpr int THROTTLE_MS = 5000;

    // CARMA specific messages use the J2735 test message IDs
    bool is_carma_message(uint16_t id)
    {
      return id >= 240 && id <= 247;
    }

    // The first two bytes of a UPER encoded MessageFrame are its message ID. The frame starts at offset
    uint16_t get_message_id(const std::vector<uint8_t> &bytes, size_t offset = 0)
    {
      if (bytes.size() < offset + 2)
      {
        throw std::invalid_argument("Message is too short to contain a message ID");
      }
      return static_cast<uint16_t>((bytes[offset] << 8) | bytes[offset + 1]);
    }

    void set_message_id(std::vector<uint8_t> &bytes, size_t offset, uint16_t id)
    {
      if (bytes.size() < offset + 2)
      {
        throw std::invalid_argument("Message is too short to contain a message ID");
      }
      bytes[offset] = static_cast<uint8_t>(id >> 8);
      bytes[offset + 1] = static_cast<uint8_t>(id & 0xFF);
    }

    // Finds where the MessageFrame starts inside a signed IEEE 1609.2 message. Follows a fixed header:
    // version 3, signedData, hash algorithm, payload flags, version 3, unsecuredData, and then the payload length
    size_t find_payload(const std::vector<uint8_t> &signed_message)
    {
      constexpr size_t LENGTH_OFFSET = 6;
      if (signed_message.size() <= LENGTH_OFFSET || signed_message[0] != 0x03 || signed_message[1] != 0x81 ||
          signed_message[3] != 0x40 || signed_message[4] != 0x03 || signed_message[5] != 0x80)
      {
        throw std::invalid_argument("Not a signed IEEE 1609.2 message with an unsecured payload");
      }
      // Lengths over 127 are stored in extra bytes. The low bits of the first byte are the number of them
      const uint8_t length = signed_message[LENGTH_OFFSET];
      return LENGTH_OFFSET + 1 + ((length & 0x80) ? (length & 0x7F) : 0);
    }
  } // namespace

  TrafficAuthAdapter::TrafficAuthAdapter(const rclcpp::NodeOptions &options)
      : carma_ros2_utils::CarmaLifecycleNode(options)
  {
    // Declare parameters
    config_.sdk_url = declare_parameter<std::string>("sdk_url", config_.sdk_url);
    config_.wave_config_path = declare_parameter<std::string>("wave_config_path", config_.wave_config_path);
    config_.request_timeout_ms = declare_parameter<int>("request_timeout_ms", config_.request_timeout_ms);
    config_.enable_psm_id_workaround =
        declare_parameter<bool>("enable_psm_id_workaround", config_.enable_psm_id_workaround);
  }

  carma_ros2_utils::CallbackReturn TrafficAuthAdapter::handle_on_configure(const rclcpp_lifecycle::State &)
  {
    // Load parameters
    config_ = Config();
    get_parameter<std::string>("sdk_url", config_.sdk_url);
    get_parameter<std::string>("wave_config_path", config_.wave_config_path);
    get_parameter<int>("request_timeout_ms", config_.request_timeout_ms);
    get_parameter<bool>("enable_psm_id_workaround", config_.enable_psm_id_workaround);
    RCLCPP_INFO_STREAM(get_logger(), "Loaded params: " << config_);

    if (config_.request_timeout_ms <= 0)
    {
      // curl treats 0 as no timeout, which could block the node forever
      RCLCPP_ERROR_STREAM(get_logger(), "request_timeout_ms must be greater than 0");
      return CallbackReturn::FAILURE;
    }

    try
    {
      if (config_.wave_config_path.empty())
      {
        config_.wave_config_path =
            ament_index_cpp::get_package_share_directory("traffic_auth_adapter") + "/config/wave.json";
      }
      wave_config_ = load_wave_config(config_.wave_config_path);
    }
    catch (const std::exception &e)
    {
      RCLCPP_ERROR_STREAM(get_logger(), "Unable to load wave config " << config_.wave_config_path << ": " << e.what());
      return CallbackReturn::FAILURE;
    }

    if (config_.enable_psm_id_workaround)
    {
      RCLCPP_WARN_STREAM(get_logger(), "enable_psm_id_workaround is on. CARMA specific messages will be signed with "
                                       "the PSM message ID.");
    }

    sdk_client_ = std::make_unique<TrafficAuthSdkClient>(config_.sdk_url, config_.request_timeout_ms);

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
    signed_outbound_hex_pub_ = create_publisher<carma_msgs::msg::SignedMessage>("signed_outbound_hex", 10);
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
    signed_inbound_hex_sub_ = create_subscription<carma_msgs::msg::SignedMessage>(
        "signed_inbound_hex", 10,
        std::bind(&TrafficAuthAdapter::signed_inbound_hex_callback, this, std_ph::_1), inbound_options);

    // Return success if everything initialized successfully
    return CallbackReturn::SUCCESS;
  }

  void TrafficAuthAdapter::outbound_binary_callback(carma_driver_msgs::msg::ByteArray::UniquePtr msg)
  {
    auto signed_msg = std::make_unique<carma_msgs::msg::SignedMessage>();
    try
    {
      const uint16_t id = get_message_id(msg->content);
      const bool replace_id = config_.enable_psm_id_workaround && is_carma_message(id);
      if (replace_id)
      {
        set_message_id(msg->content, 0, PSM_ID);
      }

      const uint16_t signed_id = replace_id ? PSM_ID : id;
      const auto entry = wave_config_.find(signed_id);
      if (entry == wave_config_.end())
      {
        throw std::invalid_argument("Message ID " + std::to_string(signed_id) + " is not in the wave config");
      }
      std::vector<uint8_t> signed_message = sdk_client_->sign(msg->content, entry->second.psid);

      if (replace_id)
      {
        // Put the real ID back. The receiver must set the PSM ID again before it checks the signature
        set_message_id(signed_message, find_payload(signed_message), id);
      }
      signed_msg->hex = to_hex(signed_message);
    }
    catch (const std::exception &e)
    {
      RCLCPP_ERROR_STREAM_THROTTLE(get_logger(), *get_clock(), THROTTLE_MS,
                                   "Dropped outbound " << msg->message_type << ", unable to sign it: " << e.what());
      return;
    }
    // Keep the header and message_type from cpp_message
    signed_msg->header = msg->header;
    signed_msg->message_type = msg->message_type;
    RCLCPP_INFO_STREAM(get_logger(), "Signed outbound " << signed_msg->message_type << ": " << signed_msg->hex);
    signed_outbound_hex_pub_->publish(std::move(signed_msg));
  }

  void TrafficAuthAdapter::signed_inbound_hex_callback(carma_msgs::msg::SignedMessage::UniquePtr msg)
  {
    auto validated_msg = std::make_unique<carma_driver_msgs::msg::ByteArray>();
    try
    {
      std::vector<uint8_t> signed_message = from_hex(msg->hex);
      uint16_t replaced_id = 0;
      if (config_.enable_psm_id_workaround)
      {
        // CARMA specific messages signed under the PSM ID, so the signature is only valid with that ID
        const size_t payload = find_payload(signed_message);
        const uint16_t id = get_message_id(signed_message, payload);
        if (is_carma_message(id))
        {
          replaced_id = id;
          set_message_id(signed_message, payload, PSM_ID);
        }
      }

      validated_msg->content = sdk_client_->validate(signed_message);

      if (replaced_id != 0)
      {
        set_message_id(validated_msg->content, 0, replaced_id);
      }

      // cpp_message chooses its decoder by message_type, and ignores types it does not know. The received message_type
      // is not used, because the signature does not cover it
      const auto entry = wave_config_.find(get_message_id(validated_msg->content));
      validated_msg->message_type = entry != wave_config_.end() ? entry->second.name : "Unknown";
    }
    catch (const std::exception &e)
    {
      RCLCPP_WARN_STREAM_THROTTLE(get_logger(), *get_clock(), THROTTLE_MS,
                                  "Dropped inbound " << msg->message_type << ", unable to validate it: " << e.what());
      return;
    }
    validated_msg->header = msg->header;
    RCLCPP_INFO_STREAM(get_logger(),
                       "Validated inbound " << validated_msg->message_type << ": " << to_hex(validated_msg->content));
    inbound_binary_pub_->publish(std::move(validated_msg));
  }

} // traffic_auth_adapter

#include "rclcpp_components/register_node_macro.hpp"

// Register the component with class_loader
RCLCPP_COMPONENTS_REGISTER_NODE(traffic_auth_adapter::TrafficAuthAdapter)
