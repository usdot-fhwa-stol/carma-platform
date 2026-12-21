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
#include <mosquitto.h>
#include <signal.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include <lifecycle_msgs/msg/state.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

#include "network_v2x_mqtt/network_v2x_mqtt_config.hpp"
#include "network_v2x_mqtt/network_v2x_mqtt_node.hpp"

namespace
{

// Fake signed BSM UPER hex payload for testing
constexpr const char * kFakeSignedBsmUper =
  "00142500405D693A403AD274803FFFFFFC00000000000000000000000000000000";

}  // namespace

// ── Unit Tests (no broker required) ──

TEST(NetworkV2xMqttConfigTest, DefaultValuesAndStreamOutput)
{
  network_v2x_mqtt::Config cfg;
  EXPECT_EQ(cfg.broker_address, "localhost");
  EXPECT_EQ(cfg.broker_port, 1883);
  EXPECT_EQ(cfg.client_id, "carma_network_v2x_mqtt");
  EXPECT_EQ(cfg.qos, 0);
  EXPECT_EQ(cfg.keepalive_sec, 60);
  EXPECT_EQ(cfg.reconnect_interval_sec, 5);
  EXPECT_EQ(cfg.mqtt_publish_topic, "carma/v2x/outbound");
  EXPECT_EQ(cfg.mqtt_subscribe_topic, "carma/v2x/inbound");

  cfg.username = "mqtt_user";
  cfg.password = "super_secret";

  std::ostringstream oss;
  oss << cfg;
  std::string out = oss.str();

  EXPECT_NE(out.find("broker_address: localhost"), std::string::npos);
  EXPECT_NE(out.find("username: mqtt_user"), std::string::npos);
  EXPECT_EQ(out.find("super_secret"), std::string::npos);  // Password must be redacted
}

TEST(NetworkV2xMqttNodeTest, LifecycleConfigureAndCleanup)
{
  rclcpp::NodeOptions options;
  auto node = std::make_shared<network_v2x_mqtt::NetworkV2xMqttNode>(options);

  ASSERT_FALSE(node->is_mqtt_connected());

  auto state = node->configure();
  ASSERT_EQ(state.id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);

  // Sending while disconnected should be a safe no-op
  auto msg = std::make_unique<std_msgs::msg::String>();
  msg->data = kFakeSignedBsmUper;
  EXPECT_NO_THROW(node->outbound_uper_callback(std::move(msg)));

  // Empty message should also be a safe no-op
  auto empty_msg = std::make_unique<std_msgs::msg::String>();
  EXPECT_NO_THROW(node->outbound_uper_callback(std::move(empty_msg)));

  state = node->cleanup();
  ASSERT_EQ(state.id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
}

// ── Integration Tests (local Mosquitto broker) ──

class NetworkV2xMqttIntegrationTest : public ::testing::Test
{
protected:
  static constexpr int kTestBrokerPort = 11883;
  static bool broker_available_;
  static pid_t broker_pid_;

  static void SetUpTestSuite()
  {
    broker_pid_ = fork();
    if (broker_pid_ == 0) {
      execlp("mosquitto", "mosquitto", "-p", "11883", nullptr);
      _exit(1);
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    int status = 0;
    pid_t result = waitpid(broker_pid_, &status, WNOHANG);
    broker_available_ = (result == 0);
  }

  static void TearDownTestSuite()
  {
    if (broker_pid_ > 0) {
      kill(broker_pid_, SIGTERM);
      waitpid(broker_pid_, nullptr, 0);
    }
  }
};

bool NetworkV2xMqttIntegrationTest::broker_available_ = false;
pid_t NetworkV2xMqttIntegrationTest::broker_pid_ = -1;

TEST_F(NetworkV2xMqttIntegrationTest, OutboundRosToMqtt)
{
  if (!broker_available_) {
    GTEST_SKIP() << "mosquitto binary not available in test environment";
  }

  rclcpp::NodeOptions options;
  options.parameter_overrides({
    {"broker_address", "127.0.0.1"},
    {"broker_port", kTestBrokerPort},
    {"client_id", "test_carma_outbound_node"},
    {"mqtt_publish_topic", "carma/test/outbound"},
    {"mqtt_subscribe_topic", "carma/test/inbound"},
  });

  auto node = std::make_shared<network_v2x_mqtt::NetworkV2xMqttNode>(options);
  ASSERT_EQ(node->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  ASSERT_EQ(node->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);

  // Wait for async MQTT connection
  for (int i = 0; i < 20 && !node->is_mqtt_connected(); ++i) {
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
  ASSERT_TRUE(node->is_mqtt_connected());

  // Set up an independent Mosquitto subscriber to verify the outbound publish
  struct ReceivedData
  {
    std::mutex mtx;
    std::vector<std::string> payloads;
  } received;

  struct mosquitto * sub = mosquitto_new("test_verifier_sub", true, &received);
  ASSERT_NE(sub, nullptr);
  mosquitto_message_callback_set(
    sub,
    [](struct mosquitto *, void * userdata, const struct mosquitto_message * msg) {
      auto * data = static_cast<ReceivedData *>(userdata);
      std::lock_guard<std::mutex> lock(data->mtx);
      data->payloads.emplace_back(
        static_cast<const char *>(msg->payload), static_cast<size_t>(msg->payloadlen));
    });

  ASSERT_EQ(mosquitto_connect(sub, "127.0.0.1", kTestBrokerPort, 60), MOSQ_ERR_SUCCESS);
  ASSERT_EQ(mosquitto_subscribe(sub, nullptr, "carma/test/outbound", 0), MOSQ_ERR_SUCCESS);
  ASSERT_EQ(mosquitto_loop_start(sub), MOSQ_ERR_SUCCESS);
  std::this_thread::sleep_for(std::chrono::milliseconds(200));

  // Trigger outbound ROS callback with fake signed BSM UPER
  auto ros_msg = std::make_unique<std_msgs::msg::String>();
  ros_msg->data = kFakeSignedBsmUper;
  node->outbound_uper_callback(std::move(ros_msg));

  std::this_thread::sleep_for(std::chrono::milliseconds(300));

  {
    std::lock_guard<std::mutex> lock(received.mtx);
    ASSERT_EQ(received.payloads.size(), 1u);
    EXPECT_EQ(received.payloads[0], kFakeSignedBsmUper);
  }

  mosquitto_disconnect(sub);
  mosquitto_loop_stop(sub, false);
  mosquitto_destroy(sub);

  ASSERT_EQ(node->deactivate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  ASSERT_EQ(node->cleanup().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
}

TEST_F(NetworkV2xMqttIntegrationTest, InboundMqttToRos)
{
  if (!broker_available_) {
    GTEST_SKIP() << "mosquitto binary not available in test environment";
  }

  rclcpp::NodeOptions options;
  options.parameter_overrides({
    {"broker_address", "127.0.0.1"},
    {"broker_port", kTestBrokerPort},
    {"client_id", "test_carma_inbound_node"},
    {"mqtt_publish_topic", "carma/test/outbound"},
    {"mqtt_subscribe_topic", "carma/test/inbound"},
  });

  auto node = std::make_shared<network_v2x_mqtt::NetworkV2xMqttNode>(options);
  auto listener_node = std::make_shared<rclcpp::Node>("test_inbound_listener");

  std::mutex mtx;
  std::vector<std::string> ros_received;
  auto sub = listener_node->create_subscription<std_msgs::msg::String>(
    "/signed_inbound_uper", 10,
    [&mtx, &ros_received](std_msgs::msg::String::UniquePtr msg) {
      std::lock_guard<std::mutex> lock(mtx);
      ros_received.push_back(msg->data);
    });

  ASSERT_EQ(node->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  ASSERT_EQ(node->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);

  for (int i = 0; i < 20 && !node->is_mqtt_connected(); ++i) {
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
  ASSERT_TRUE(node->is_mqtt_connected());
  std::this_thread::sleep_for(std::chrono::milliseconds(200));

  // Publish fake signed UPER payload from an external Mosquitto publisher
  struct mosquitto * pub = mosquitto_new("test_verifier_pub", true, nullptr);
  ASSERT_NE(pub, nullptr);
  ASSERT_EQ(mosquitto_connect(pub, "127.0.0.1", kTestBrokerPort, 60), MOSQ_ERR_SUCCESS);

  const std::string payload = kFakeSignedBsmUper;
  ASSERT_EQ(
    mosquitto_publish(
      pub, nullptr, "carma/test/inbound",
      static_cast<int>(payload.size()), payload.data(), 0, false),
    MOSQ_ERR_SUCCESS);

  // Spin listener briefly to receive the ROS message
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(listener_node);
  for (int i = 0; i < 10; ++i) {
    exec.spin_some(std::chrono::milliseconds(50));
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }

  {
    std::lock_guard<std::mutex> lock(mtx);
    ASSERT_EQ(ros_received.size(), 1u);
    EXPECT_EQ(ros_received[0], kFakeSignedBsmUper);
  }

  mosquitto_disconnect(pub);
  mosquitto_destroy(pub);

  ASSERT_EQ(node->deactivate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  ASSERT_EQ(node->cleanup().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}