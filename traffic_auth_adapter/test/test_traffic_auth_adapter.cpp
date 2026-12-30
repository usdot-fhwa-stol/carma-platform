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

#include <arpa/inet.h>
#include <gtest/gtest.h>
#include <sys/socket.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cstdlib>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <lifecycle_msgs/msg/state.hpp>

#include "traffic_auth_adapter/traffic_auth_adapter_node.hpp"

namespace traffic_auth_adapter
{
  using namespace std::chrono_literals;
  using carma_driver_msgs::msg::ByteArray;
  using carma_msgs::msg::SignedMessage;
  using lifecycle_msgs::msg::State;

  // Start of a signed message with a 40 byte (0x28) payload
  const std::string SIGNED_HEADER = "03810040038028";
  const std::string SIGNATURE = "aabbccdd";

  // Hex of a 40 byte message with the provided message ID
  std::string message(uint8_t id)
  {
    std::vector<uint8_t> bytes(40, 0x5A);
    bytes[0] = 0;
    bytes[1] = id;
    return to_hex(bytes);
  }

  // Hex of a signed message, with the provided message ID in its payload
  std::string signed_message(uint8_t id)
  {
    return SIGNED_HEADER + message(id) + SIGNATURE;
  }

  // Local HTTP server which takes the place of the TrafficAuth SDK. The signature is only valid with the PSM ID
  class FakeSdk
  {
  public:
    std::atomic<int> delay_ms{0};
    std::atomic<int> message_age_s{0};
    std::atomic<bool> send_generation_time{true};

    FakeSdk()
    {
      socket_ = socket(AF_INET, SOCK_STREAM, 0);
      sockaddr_in address{};
      address.sin_family = AF_INET;
      address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
      socklen_t length = sizeof(address);
      if (bind(socket_, reinterpret_cast<sockaddr *>(&address), length) != 0 || listen(socket_, 128) != 0 ||
          getsockname(socket_, reinterpret_cast<sockaddr *>(&address), &length) != 0)
      {
        throw std::runtime_error("Unable to start the fake SDK");
      }
      url = "http://127.0.0.1:" + std::to_string(ntohs(address.sin_port));
      thread_ = std::thread([this] { run(); });
    }

    ~FakeSdk()
    {
      shutdown(socket_, SHUT_RDWR); // Makes accept return
      thread_.join();
      close(socket_);
    }

    std::vector<std::string> requests()
    {
      std::lock_guard<std::mutex> lock(mutex_);
      return requests_;
    }

    std::string url;

  private:
    void run()
    {
      int connection;
      while ((connection = accept(socket_, nullptr, nullptr)) >= 0)
      {
        const std::string request = read_request(connection);
        std::this_thread::sleep_for(std::chrono::milliseconds(delay_ms));
        const std::string body = get_reply(request);
        const std::string reply =
            "HTTP/1.1 200 OK\r\nConnection: close\r\nContent-Length: " + std::to_string(body.size()) + "\r\n\r\n" + body;
        send(connection, reply.data(), reply.size(), MSG_NOSIGNAL);
        close(connection);
      }
    }

    static std::string read_request(int connection)
    {
      std::string request;
      char buffer[4096];
      size_t expected_size = std::string::npos;
      while (request.size() < expected_size)
      {
        const ssize_t count = recv(connection, buffer, sizeof(buffer), 0);
        if (count <= 0) break;
        request.append(buffer, count);
        const size_t header_end = request.find("\r\n\r\n");
        if (header_end != std::string::npos)
        {
          const size_t length = request.find("Content-Length: ");
          expected_size = header_end + 4 + (length < header_end ? std::stoul(request.substr(length + 16)) : 0);
        }
      }
      return request;
    }

    std::string get_reply(const std::string &request)
    {
      if (request.rfind("GET /state", 0) == 0) return "{\"state\":\"READY\"}";
      {
        std::lock_guard<std::mutex> lock(mutex_);
        requests_.push_back(request);
      }
      if (request.rfind("POST /sign", 0) == 0)
      {
        const size_t start = request.find("\"tbsOerHex\":\"") + 13;
        return "{\"signedMessageHex\":\"" + SIGNED_HEADER + request.substr(start, 80) + SIGNATURE + "\"}";
      }
      if (request.find(signed_message(32)) == std::string::npos) return "{\"status\":\"FAILURE\"}";

      // 2004-01-01 in Unix time, without the 5 leap seconds since then
      const int64_t now = std::chrono::duration_cast<std::chrono::seconds>(
          std::chrono::system_clock::now().time_since_epoch()).count() - 1072915195;
      const std::string generation_time = send_generation_time ?
          "\"generationTime\":" + std::to_string((now - message_age_s) * 1000000) : "";
      return "{\"status\":\"VALID\",\"decodedMessage\":{\"content\":{\"signedData\":{\"tbsData\":{\"headerInfo\":{" +
             generation_time + "},\"payload\":{\"data\":{\"content\":{\"unsecuredData\":\"" + message(32) +
             "\"}}}}}}}}";
    }

    int socket_;
    std::mutex mutex_;
    std::vector<std::string> requests_;
    std::thread thread_;
  };

  class TrafficAuthAdapterTest : public ::testing::Test
  {
  protected:
    void SetUp() override
    {
      helper_ = std::make_shared<rclcpp::Node>("test_helper");
      outbound_pub_ = helper_->create_publisher<ByteArray>("outbound_binary_msg", 100);
      inbound_pub_ = helper_->create_publisher<SignedMessage>("signed_inbound_hex", 100);
      signed_sub_ = helper_->create_subscription<SignedMessage>(
          "signed_outbound_hex", 100, [this](SignedMessage::UniquePtr msg) { signed_.push_back(*msg); });
      validated_sub_ = helper_->create_subscription<ByteArray>(
          "inbound_binary_msg", 100, [this](ByteArray::UniquePtr msg) { validated_.push_back(*msg); });
    }

    // Runs the node. The helper node is only spun by wait_for, so its messages do not need a lock
    void start(const std::string &sdk_url)
    {
      node_ = make_node(sdk_url);
      ASSERT_EQ(node_->configure().id(), State::PRIMARY_STATE_INACTIVE);
      ASSERT_EQ(node_->activate().id(), State::PRIMARY_STATE_ACTIVE);
      executor_.add_node(node_->get_node_base_interface());
      executor_thread_ = std::thread([this] { executor_.spin(); });
      ASSERT_TRUE(wait_for([this] {
        return outbound_pub_->get_subscription_count() == 1 && inbound_pub_->get_subscription_count() == 1 &&
               signed_sub_->get_publisher_count() == 1 && validated_sub_->get_publisher_count() == 1;
      }));
    }

    void TearDown() override
    {
      if (executor_thread_.joinable())
      {
        executor_.cancel();
        executor_thread_.join();
      }
    }

    static std::shared_ptr<TrafficAuthAdapter> make_node(
        const std::string &sdk_url, const std::vector<rclcpp::Parameter> &parameters = {})
    {
      auto overrides = parameters;
      overrides.emplace_back("sdk_url", sdk_url);
      return std::make_shared<TrafficAuthAdapter>(rclcpp::NodeOptions().parameter_overrides(overrides));
    }

    bool wait_for(const std::function<bool()> &condition, std::chrono::milliseconds timeout = 5s)
    {
      const auto end = std::chrono::steady_clock::now() + timeout;
      while (!condition() && std::chrono::steady_clock::now() < end)
      {
        rclcpp::spin_some(helper_);
        std::this_thread::sleep_for(1ms);
      }
      return condition();
    }

    void send_outbound(const std::string &hex)
    {
      ByteArray msg;
      msg.header.stamp.sec = 1234;
      msg.message_type = "TrafficControlRequest";
      msg.content = from_hex(hex);
      outbound_pub_->publish(msg);
    }

    void send_inbound(const std::string &hex)
    {
      SignedMessage msg;
      msg.header.stamp.sec = 5678;
      msg.message_type = "untrusted";
      msg.hex = hex;
      inbound_pub_->publish(msg);
    }

    std::shared_ptr<rclcpp::Node> helper_;
    std::shared_ptr<TrafficAuthAdapter> node_;
    std::vector<SignedMessage> signed_;
    std::vector<ByteArray> validated_;

  private:
    rclcpp::Publisher<ByteArray>::SharedPtr outbound_pub_;
    rclcpp::Publisher<SignedMessage>::SharedPtr inbound_pub_;
    rclcpp::Subscription<SignedMessage>::SharedPtr signed_sub_;
    rclcpp::Subscription<ByteArray>::SharedPtr validated_sub_;
    rclcpp::executors::MultiThreadedExecutor executor_;
    std::thread executor_thread_;
  };

  TEST_F(TrafficAuthAdapterTest, signs_requests_as_psm_and_restores_the_id)
  {
    FakeSdk sdk;
    start(sdk.url);
    send_outbound(message(244));
    ASSERT_TRUE(wait_for([this] { return signed_.size() == 1; }));

    EXPECT_EQ(signed_[0].hex, signed_message(244));
    EXPECT_EQ(signed_[0].message_type, "TrafficControlRequest");
    EXPECT_EQ(signed_[0].header.stamp.sec, 1234);
    ASSERT_EQ(sdk.requests().size(), 1u);
    EXPECT_NE(sdk.requests()[0].find("\"psid\":39,\"tbsOerHex\":\"" + message(32) + "\""), std::string::npos);
  }

  TEST_F(TrafficAuthAdapterTest, validates_control_messages_as_psm_and_restores_the_id)
  {
    FakeSdk sdk;
    start(sdk.url);
    send_inbound(signed_message(245));
    ASSERT_TRUE(wait_for([this] { return validated_.size() == 1; }));

    EXPECT_EQ(to_hex(validated_[0].content), message(245));
    EXPECT_EQ(validated_[0].message_type, "TrafficControlMessage");
    EXPECT_EQ(validated_[0].header.stamp.sec, 5678);
  }

  TEST_F(TrafficAuthAdapterTest, ignores_other_messages)
  {
    FakeSdk sdk;
    start(sdk.url);
    for (uint8_t id : {20, 32, 240, 243, 245}) send_outbound(message(id));
    for (uint8_t id : {20, 32, 240, 243, 244}) send_inbound(signed_message(id));
    // Messages are handled in order, so the ones above are done when these arrive
    send_outbound(message(244));
    send_inbound(signed_message(245));
    ASSERT_TRUE(wait_for([this] { return !signed_.empty() && !validated_.empty(); }));

    EXPECT_EQ(signed_.size(), 1u);
    EXPECT_EQ(validated_.size(), 1u);
    EXPECT_EQ(sdk.requests().size(), 2u);
  }

  TEST_F(TrafficAuthAdapterTest, drops_messages_which_fail_validation)
  {
    FakeSdk sdk;
    start(sdk.url);
    std::string tampered = signed_message(245);
    tampered[60] = '0';
    for (const std::string &hex : {tampered, std::string("00f51234"), std::string("xyz"), std::string()})
    {
      send_inbound(hex);
    }
    send_inbound(signed_message(245));
    ASSERT_TRUE(wait_for([this] { return !validated_.empty(); }));

    EXPECT_EQ(validated_.size(), 1u);
    EXPECT_EQ(to_hex(validated_[0].content), message(245));
  }

  TEST_F(TrafficAuthAdapterTest, drops_messages_while_the_sdk_is_unreachable)
  {
    std::string url;
    {
      FakeSdk stopped_sdk;
      url = stopped_sdk.url;
    }
    start(url); // The node still starts
    send_outbound(message(244));
    send_inbound(signed_message(245));
    EXPECT_FALSE(wait_for([this] { return !signed_.empty() || !validated_.empty(); }, 500ms));
    EXPECT_EQ(node_->get_current_state().id(), State::PRIMARY_STATE_ACTIVE);
  }

  TEST_F(TrafficAuthAdapterTest, does_not_lose_messages_in_a_burst)
  {
    FakeSdk sdk;
    start(sdk.url);
    sdk.delay_ms = 5;
    for (int i = 0; i < 100; i++)
    {
      send_inbound(signed_message(245));
      std::this_thread::sleep_for(1ms);
    }
    EXPECT_TRUE(wait_for([this] { return validated_.size() == 100; }));
    EXPECT_EQ(validated_.size(), 100u);
  }

  TEST_F(TrafficAuthAdapterTest, configures_in_time_when_the_sdk_does_not_answer)
  {
    FakeSdk sdk;
    sdk.delay_ms = 1500;
    auto node = make_node(sdk.url);
    const auto begin = std::chrono::steady_clock::now();
    EXPECT_EQ(node->configure().id(), State::PRIMARY_STATE_INACTIVE);
    EXPECT_LT(std::chrono::steady_clock::now() - begin, 900ms); // The subsystem controller waits 1000 ms
  }

  TEST_F(TrafficAuthAdapterTest, can_be_cleaned_up_and_configured_again)
  {
    FakeSdk sdk;
    start(sdk.url);
    // Clean up while a message is being validated
    sdk.delay_ms = 300;
    send_inbound(signed_message(245));
    std::this_thread::sleep_for(100ms);
    ASSERT_EQ(node_->deactivate().id(), State::PRIMARY_STATE_INACTIVE);
    ASSERT_EQ(node_->cleanup().id(), State::PRIMARY_STATE_UNCONFIGURED);
    // The callbacks do nothing without a client
    node_->outbound_binary_callback(std::make_unique<ByteArray>());
    node_->signed_inbound_hex_callback(std::make_unique<SignedMessage>());
    std::this_thread::sleep_for(400ms);

    sdk.delay_ms = 0;
    ASSERT_EQ(node_->configure().id(), State::PRIMARY_STATE_INACTIVE);
    ASSERT_EQ(node_->activate().id(), State::PRIMARY_STATE_ACTIVE);
    validated_.clear();
    EXPECT_TRUE(wait_for([this] {
      send_inbound(signed_message(245));
      return !validated_.empty();
    }));
  }

  TEST_F(TrafficAuthAdapterTest, does_not_configure_with_invalid_parameters)
  {
    FakeSdk sdk;
    for (const std::string name : {"request_timeout_ms", "max_message_age_s"})
    {
      auto node = make_node(sdk.url, {rclcpp::Parameter(name, 0)});
      EXPECT_EQ(node->configure().id(), State::PRIMARY_STATE_UNCONFIGURED) << name;
    }
  }

  TEST(TrafficAuthSdkClientTest, rejects_old_messages)
  {
    FakeSdk sdk;
    const TrafficAuthSdkClient client(sdk.url, 1000, 30);
    const auto msg = from_hex(signed_message(32));
    for (int age_s : {0, 25, -25})
    {
      sdk.message_age_s = age_s;
      EXPECT_EQ(to_hex(client.validate(msg)), message(32)) << age_s;
    }
    for (int age_s : {35, 86400, -35})
    {
      sdk.message_age_s = age_s;
      EXPECT_THROW(client.validate(msg), TrafficAuthSdkError) << age_s;
    }
    sdk.message_age_s = 0;
    sdk.send_generation_time = false;
    EXPECT_THROW(client.validate(msg), TrafficAuthSdkError);
  }

  TEST(TrafficAuthSdkClientTest, ignores_the_proxy)
  {
    FakeSdk sdk;
    setenv("http_proxy", "http://127.0.0.1:1", 1);
    EXPECT_EQ(TrafficAuthSdkClient(sdk.url, 1000, 30).get_state(), "READY");
    unsetenv("http_proxy");
  }

} // traffic_auth_adapter

int main(int argc, char **argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
