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

namespace traffic_auth_adapter
{

  /**
   * \brief Struct containing the configuration values for traffic_auth_adapter
   */
  struct Config
  {
    // Base URL of the TrafficAuth SDK HTTP service
    std::string sdk_url = "http://127.0.0.1:8081";
    // PSID that messages are signed under. The SDK must hold a certificate which allows it
    int psid = 32;
    // Longest time to wait for a reply from the SDK, in milliseconds
    int request_timeout_ms = 1000;
    // TEST ONLY: sign CARMA specific messages under the BSM message ID, because the SDK does not support their IDs
    bool enable_bsm_id_workaround = false;

    // Stream operator for this config
    friend std::ostream &operator<<(std::ostream &output, const Config &c)
    {
      output << "traffic_auth_adapter::Config { " << std::endl
           << "sdk_url: " << c.sdk_url << std::endl
           << "psid: " << c.psid << std::endl
           << "request_timeout_ms: " << c.request_timeout_ms << std::endl
           << "enable_bsm_id_workaround: " << c.enable_bsm_id_workaround << std::endl
           << "}" << std::endl;
      return output;
    }
  };

} // traffic_auth_adapter
