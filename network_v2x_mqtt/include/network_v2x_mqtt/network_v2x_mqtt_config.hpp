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

#pragma once

#include <ostream>
#include <string>

namespace network_v2x_mqtt
{

struct Config
{
  std::string broker_address{"localhost"};
  int broker_port{8883};
  std::string client_id{"carma_network_v2x_mqtt"};
  std::string username;
  std::string password;
  std::string ca_cert_path;
  int qos{1};
  int keepalive_sec{60};
  int reconnect_interval_sec{5};
  std::string mqtt_publish_topic{"v2x/outbound"};
  std::string mqtt_subscribe_topic{"v2x/inbound"};

  friend std::ostream & operator<<(std::ostream & os, const Config & c)
  {
    os << "Config { "
       << "broker_address: " << c.broker_address
       << ", broker_port: " << c.broker_port
       << ", client_id: " << c.client_id
       << ", username: " << (c.username.empty() ? "<none>" : c.username)
       << ", ca_cert_path: " << (c.ca_cert_path.empty() ? "<disabled>" : c.ca_cert_path)
       << ", qos: " << c.qos
       << ", keepalive_sec: " << c.keepalive_sec
       << ", reconnect_interval_sec: " << c.reconnect_interval_sec
       << ", mqtt_publish_topic: " << c.mqtt_publish_topic
       << ", mqtt_subscribe_topic: " << c.mqtt_subscribe_topic
       << " }";
    return os;
  }
};

}  // namespace network_v2x_mqtt