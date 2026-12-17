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

#include <iostream>
#include <string>

namespace network_v2x_mqtt
{

struct Config
{
  std::string broker_address = "localhost";
  int broker_port = 1883;
  std::string client_id = "carma_network_v2x_mqtt";
  std::string username = "";
  std::string password = "";
  int qos = 0;
  int keepalive_sec = 60;
  int reconnect_interval_sec = 5;
  std::string mqtt_publish_topic = "carma/v2x/outbound";
  std::string mqtt_subscribe_topic = "carma/v2x/inbound";

  friend std::ostream & operator<<(std::ostream & output, const Config & c)
  {
    output << "network_v2x_mqtt::Config { " << std::endl
           << "  broker_address: " << c.broker_address << std::endl
           << "  broker_port: " << c.broker_port << std::endl
           << "  client_id: " << c.client_id << std::endl
           << "  username: " << (c.username.empty() ? "<anonymous>" : c.username) << std::endl
           << "  password: " << (c.password.empty() ? "<unset>" : "<redacted>") << std::endl
           << "  qos: " << c.qos << std::endl
           << "  keepalive_sec: " << c.keepalive_sec << std::endl
           << "  reconnect_interval_sec: " << c.reconnect_interval_sec << std::endl
           << "  mqtt_publish_topic: " << c.mqtt_publish_topic << std::endl
           << "  mqtt_subscribe_topic: " << c.mqtt_subscribe_topic << std::endl
           << "}" << std::endl;
    return output;
  }
};

}  // namespace network_v2x_mqtt