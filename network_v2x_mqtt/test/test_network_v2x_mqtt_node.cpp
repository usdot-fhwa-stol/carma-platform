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

#include <memory>
#include <string>

#include <lifecycle_msgs/msg/state.hpp>
#include <rclcpp/rclcpp.hpp>

#include "network_v2x_mqtt/network_v2x_mqtt_node.hpp"

namespace network_v2x_mqtt
{

class NetworkV2xMqttNodeTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    if (!rclcpp::ok()) {
      rclcpp::init(0, nullptr);
    }
  }

  static void TearDownTestSuite()
  {
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
  }

  void SetUp() override
  {
    node_ = std::make_shared<NetworkV2xMqttNode>(rclcpp::NodeOptions());
  }

  std::shared_ptr<NetworkV2xMqttNode> node_;
};

TEST_F(NetworkV2xMqttNodeTest, ValidateConfigAcceptsDefaults)
{
  Config cfg;
  std::string error;
  EXPECT_TRUE(NetworkV2xMqttNode::validate_config(cfg, error));
  EXPECT_TRUE(error.empty());
}

TEST_F(NetworkV2xMqttNodeTest, ValidateConfigRejectsInvalidValues)
{
  std::string error;

  Config empty_broker;
  empty_broker.broker_address = "";
  EXPECT_FALSE(NetworkV2xMqttNode::validate_config(empty_broker, error));

  Config invalid_port_low;
  invalid_port_low.broker_port = 0;
  EXPECT_FALSE(NetworkV2xMqttNode::validate_config(invalid_port_low, error));

  Config invalid_port_high;
  invalid_port_high.broker_port = 70000;
  EXPECT_FALSE(NetworkV2xMqttNode::validate_config(invalid_port_high, error));

  Config invalid_qos;
  invalid_qos.qos = 3;
  EXPECT_FALSE(NetworkV2xMqttNode::validate_config(invalid_qos, error));

  Config invalid_keepalive;
  invalid_keepalive.keepalive_sec = -1;
  EXPECT_FALSE(NetworkV2xMqttNode::validate_config(invalid_keepalive, error));

  Config invalid_reconnect;
  invalid_reconnect.reconnect_interval_sec = 0;
  EXPECT_FALSE(NetworkV2xMqttNode::validate_config(invalid_reconnect, error));

  Config empty_pub;
  empty_pub.mqtt_publish_topic = "";
  EXPECT_FALSE(NetworkV2xMqttNode::validate_config(empty_pub, error));

  Config empty_sub;
  empty_sub.mqtt_subscribe_topic = "";
  EXPECT_FALSE(NetworkV2xMqttNode::validate_config(empty_sub, error));
}

TEST_F(NetworkV2xMqttNodeTest, ConfigureAndCleanupLifecycleTransitions)
{
  EXPECT_EQ(node_->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  EXPECT_EQ(node_->cleanup().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
}

TEST_F(NetworkV2xMqttNodeTest, ConfigureFailsWithInvalidParameters)
{
  rclcpp::NodeOptions opts;
  opts.parameter_overrides({rclcpp::Parameter("broker_port", -1)});
  auto bad_node = std::make_shared<NetworkV2xMqttNode>(opts);

  EXPECT_EQ(bad_node->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
}

TEST_F(NetworkV2xMqttNodeTest, DynamicParameterUpdatesValidateAndApply)
{
  ASSERT_EQ(node_->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);

  auto ok_result = node_->set_parameter(rclcpp::Parameter("mqtt_subscribe_topic", "v2x/test_in"));
  EXPECT_TRUE(ok_result.successful);
  EXPECT_EQ(node_->get_config().mqtt_subscribe_topic, "v2x/test_in");

  auto cert_result = node_->set_parameter(rclcpp::Parameter("ca_cert_path", "/etc/certs/ca.crt"));
  EXPECT_TRUE(cert_result.successful);
  EXPECT_EQ(node_->get_config().ca_cert_path, "/etc/certs/ca.crt");

  auto bad_qos = node_->set_parameter(rclcpp::Parameter("qos", 99));
  EXPECT_FALSE(bad_qos.successful);
  EXPECT_EQ(node_->get_config().qos, 1);
}

}  // namespace network_v2x_mqtt