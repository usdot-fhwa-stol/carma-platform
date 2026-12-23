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

#include <gtest/gtest.h>

#include <chrono>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

#include "network_v2x_mqtt/network_v2x_mqtt_node.hpp"

namespace {

struct PublishedMessage {
  std::string topic;
  std::string payload;
  int qos;
  bool retained;
};

struct SubscriptionCall {
  std::string topic;
  int qos;
};

// Shared state so tests can inspect calls even after the client is destroyed.
struct FakeMqttState {
  std::string uri;
  std::string client_id;
  bool connected = false;
  bool callbacks_disabled = false;
  int connect_calls = 0;
  int disconnect_calls = 0;

  std::vector<PublishedMessage> published;
  std::vector<SubscriptionCall> subscribed;

  std::function<void(int call_num)> on_connect;

  network_v2x_mqtt::IMqttClient::ConnectedHandler connected_cb;
  network_v2x_mqtt::IMqttClient::ConnectionLostHandler connection_lost_cb;
  network_v2x_mqtt::IMqttClient::MessageCallback message_cb;
};

// In-memory fake MQTT client that records calls and lets tests trigger events.
class FakeMqttClient : public network_v2x_mqtt::IMqttClient {
public:
  explicit FakeMqttClient(std::shared_ptr<FakeMqttState> state)
      : state_(std::move(state)) {}

  void set_connected_handler(ConnectedHandler cb) override {
    state_->connected_cb = std::move(cb);
  }

  void set_connection_lost_handler(ConnectionLostHandler cb) override {
    state_->connection_lost_cb = std::move(cb);
  }

  void set_message_callback(MessageCallback cb) override {
    state_->message_cb = std::move(cb);
  }

  void disable_callbacks() override { state_->callbacks_disabled = true; }

  void connect(const mqtt::connect_options &) override {
    ++state_->connect_calls;
    if (state_->on_connect) {
      state_->on_connect(state_->connect_calls);
    }
  }

  void disconnect(std::chrono::milliseconds) override {
    ++state_->disconnect_calls;
    state_->connected = false;
  }

  bool is_connected() const override { return state_->connected; }

  void subscribe(const std::string &topic, int qos) override {
    state_->subscribed.push_back({topic, qos});
  }

  void publish(
      const std::string &topic, const std::string &payload, int qos,
      bool retained) override {
    state_->published.push_back({topic, payload, qos, retained});
  }

private:
  std::shared_ptr<FakeMqttState> state_;
};

// Subclass that exposes protected methods for direct unit testing.
class TestableNetworkV2xMqttNode : public network_v2x_mqtt::NetworkV2xMqttNode {
public:
  using NetworkV2xMqttNode::NetworkV2xMqttNode;
  using NetworkV2xMqttNode::disconnect_mqtt;
  using NetworkV2xMqttNode::outbound_uper_callback;
  using NetworkV2xMqttNode::retry_initial_connection;
  using NetworkV2xMqttNode::set_mqtt_client_factory;
};

// Create a node wired to a FakeMqttClient with baseline test parameters.
std::pair<std::shared_ptr<TestableNetworkV2xMqttNode>,
          std::shared_ptr<FakeMqttState>>
make_test_node() {
  rclcpp::NodeOptions options;
  options.parameter_overrides({
      {"broker_address", "127.0.0.1"},
      {"broker_port", 1883},
      {"client_id", "test_v2x_client"},
      {"qos", 1},
      {"keepalive_sec", 30},
      {"reconnect_interval_sec", 60},
      {"mqtt_publish_topic", "v2x/outbound"},
      {"mqtt_subscribe_topic", "v2x/inbound"},
  });

  auto node = std::make_shared<TestableNetworkV2xMqttNode>(options);
  auto state = std::make_shared<FakeMqttState>();

  node->set_mqtt_client_factory(
      [state](const std::string &uri, const std::string &client_id) {
        state->uri = uri;
        state->client_id = client_id;
        return std::make_unique<FakeMqttClient>(state);
      });

  return {node, state};
}

}  // namespace

TEST(Testnetwork_v2x_mqtt, test_outbound_publishes_to_mqtt) {
  auto [node, mqtt] = make_test_node();
  node->configure();
  node->activate();
  mqtt->connected = true;

  // Send a sample UPER payload into the outbound callback.
  auto msg = std::make_unique<std_msgs::msg::String>();
  msg->data = "0014250040AABBCC";
  node->outbound_uper_callback(std::move(msg));

  // Verify the payload is published to the configured MQTT topic and QoS.
  ASSERT_EQ(mqtt->published.size(), 1u);
  EXPECT_EQ(mqtt->published[0].topic, "v2x/outbound");
  EXPECT_EQ(mqtt->published[0].payload, "0014250040AABBCC");
  EXPECT_EQ(mqtt->published[0].qos, 1);
  EXPECT_FALSE(mqtt->published[0].retained);
}

TEST(Testnetwork_v2x_mqtt, test_outbound_ignores_empty_inactive_or_disconnected) {
  auto [node, mqtt] = make_test_node();
  node->configure();

  // Send a message while the node is inactive.
  auto inactive_msg = std::make_unique<std_msgs::msg::String>();
  inactive_msg->data = "payload_while_inactive";
  node->outbound_uper_callback(std::move(inactive_msg));
  EXPECT_TRUE(mqtt->published.empty());

  node->activate();

  // Send a message while active but disconnected from the broker.
  mqtt->connected = false;
  auto disconnected_msg = std::make_unique<std_msgs::msg::String>();
  disconnected_msg->data = "payload_while_disconnected";
  node->outbound_uper_callback(std::move(disconnected_msg));
  EXPECT_TRUE(mqtt->published.empty());

  // Send an empty message and a null pointer while connected.
  mqtt->connected = true;
  auto empty_msg = std::make_unique<std_msgs::msg::String>();
  empty_msg->data = "";
  node->outbound_uper_callback(std::move(empty_msg));
  node->outbound_uper_callback(nullptr);
  EXPECT_TRUE(mqtt->published.empty());
}

TEST(Testnetwork_v2x_mqtt, test_inbound_mqtt_publishes_to_ros) {
  auto [node, mqtt] = make_test_node();
  node->configure();
  node->activate();
  ASSERT_TRUE(mqtt->message_cb);

  // Create a helper ROS node subscribed to signed_inbound_uper.
  auto sub_node = std::make_shared<rclcpp::Node>("test_inbound_sub_node");
  std::vector<std::string> received;
  auto sub = sub_node->create_subscription<std_msgs::msg::String>(
      "signed_inbound_uper", 10,
      [&received](std_msgs::msg::String::ConstSharedPtr msg) {
        received.push_back(msg->data);
      });

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node->get_node_base_interface());
  executor.add_node(sub_node->get_node_base_interface());

  // Wait for the test subscription to match the node's publisher.
  auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
  while (sub->get_publisher_count() == 0 &&
         std::chrono::steady_clock::now() < deadline) {
    executor.spin_some();
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  ASSERT_GT(sub->get_publisher_count(), 0u);

  // Trigger an empty MQTT payload followed by a valid UPER payload.
  mqtt->message_cb("");
  mqtt->message_cb("0014250040DDEEFF");

  // Spin until the valid message arrives on signed_inbound_uper.
  deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
  while (received.empty() && std::chrono::steady_clock::now() < deadline) {
    executor.spin_some();
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }

  ASSERT_EQ(received.size(), 1u);
  EXPECT_EQ(received[0], "0014250040DDEEFF");
}

TEST(Testnetwork_v2x_mqtt, test_connect_callback_subscribes_to_topic) {
  auto [node, mqtt] = make_test_node();
  node->configure();
  node->activate();

  // Check URI and client ID passed to the client factory.
  EXPECT_EQ(mqtt->uri, "tcp://127.0.0.1:1883");
  EXPECT_EQ(mqtt->client_id, "test_v2x_client");
  ASSERT_TRUE(mqtt->connected_cb);

  // Trigger the connected handler and check the MQTT subscription call.
  mqtt->connected = true;
  mqtt->connected_cb("tcp://127.0.0.1:1883");

  ASSERT_EQ(mqtt->subscribed.size(), 1u);
  EXPECT_EQ(mqtt->subscribed[0].topic, "v2x/inbound");
  EXPECT_EQ(mqtt->subscribed[0].qos, 1);
}

TEST(Testnetwork_v2x_mqtt, test_initial_connect_retry) {
  auto [node, mqtt] = make_test_node();

  // Fail the first connect attempt and succeed on the second.
  mqtt->on_connect = [mqtt](int call_num) {
    if (call_num == 1) {
      throw std::runtime_error("broker offline");
    }
    mqtt->connected = true;
  };

  node->configure();
  node->activate();
  ASSERT_EQ(mqtt->connect_calls, 1);
  EXPECT_FALSE(mqtt->connected);

  // Trigger a retry and verify the second connect attempt succeeds.
  node->retry_initial_connection();
  EXPECT_EQ(mqtt->connect_calls, 2);
  EXPECT_TRUE(mqtt->connected);

  // Calling retry again once connected does not reconnect.
  node->retry_initial_connection();
  EXPECT_EQ(mqtt->connect_calls, 2);
}

TEST(Testnetwork_v2x_mqtt, test_disconnect_cleans_up_client) {
  auto [node, mqtt] = make_test_node();
  node->configure();
  node->activate();
  mqtt->connected = true;

  // Deactivate the node and verify callbacks are disabled and disconnect runs.
  node->deactivate();
  EXPECT_TRUE(mqtt->callbacks_disabled);
  EXPECT_EQ(mqtt->disconnect_calls, 1);
  EXPECT_FALSE(mqtt->connected);
}

int main(int argc, char **argv) {
  ::testing::InitGoogleTest(&argc, argv);

  // Initialize ROS
  rclcpp::init(argc, argv);

  int res = RUN_ALL_TESTS();

  // Shutdown ROS
  rclcpp::shutdown();

  return res;
}
