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

#include "traffic_auth_adapter/wave_config.hpp"

#include <rapidjson/document.h>
#include <rapidjson/istreamwrapper.h>

#include <fstream>
#include <limits>
#include <stdexcept>

namespace traffic_auth_adapter
{
  namespace
  {
    std::string get_field(const rapidjson::Value &entry, const char *field)
    {
      if (!entry.IsObject() || !entry.HasMember(field) || !entry[field].IsString())
      {
        throw std::runtime_error(std::string("An entry has no text value for ") + field);
      }
      return entry[field].GetString();
    }

    uint32_t parse_number(const std::string &text, int base, uint32_t max)
    {
      const char *digits = base == 16 ? "0123456789abcdefABCDEF" : "0123456789";
      // 8 digits always fit in an unsigned long
      if (text.empty() || text.size() > 8 || text.find_first_not_of(digits) != std::string::npos)
      {
        throw std::runtime_error("Invalid number: \"" + text + "\"");
      }
      const unsigned long value = std::stoul(text, nullptr, base);
      if (value > max)
      {
        throw std::runtime_error("Number is too large: \"" + text + "\"");
      }
      return static_cast<uint32_t>(value);
    }
  } // namespace

  std::map<uint16_t, WaveEntry> load_wave_config(const std::string &path)
  {
    std::ifstream file(path);
    if (!file)
    {
      throw std::runtime_error("Unable to open the file");
    }

    rapidjson::IStreamWrapper stream(file);
    rapidjson::Document document;
    document.ParseStream(stream);
    if (document.HasParseError() || !document.IsArray())
    {
      throw std::runtime_error("The file is not a JSON array");
    }

    std::map<uint16_t, WaveEntry> entries;
    for (const auto &item : document.GetArray())
    {
      WaveEntry entry;
      entry.name = get_field(item, "name");
      entry.psid = parse_number(get_field(item, "psid"), 16, std::numeric_limits<uint32_t>::max());
      const uint32_t id = parse_number(get_field(item, "dsrc_msg_id"), 10, std::numeric_limits<uint16_t>::max());
      if (!entries.emplace(static_cast<uint16_t>(id), entry).second)
      {
        throw std::runtime_error("Message ID " + std::to_string(id) + " is listed more than once");
      }
    }
    return entries;
  }

} // traffic_auth_adapter
