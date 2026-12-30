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

#include <cstdint>
#include <map>
#include <string>

namespace traffic_auth_adapter
{

  /**
   * \brief Entry for one message type in wave.json
   */
  struct WaveEntry
  {
    // ByteArray message_type which cpp_message expects
    std::string name;
    // PSID to sign the message under
    uint32_t psid = 0;
  };

  /**
   * \brief Load the message types from a wave.json file. PSIDs in the file are hex, and message IDs are decimal
   * \param path Path of the file
   * \return Entries by J2735 message ID
   * \throws std::runtime_error if the file cannot be read, or is not valid
   */
  std::map<uint16_t, WaveEntry> load_wave_config(const std::string &path);

} // traffic_auth_adapter
