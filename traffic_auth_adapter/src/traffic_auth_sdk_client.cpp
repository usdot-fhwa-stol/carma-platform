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

#include "traffic_auth_adapter/traffic_auth_sdk_client.hpp"

#include <curl/curl.h>
#include <rapidjson/document.h>
#include <rapidjson/pointer.h>

#include <memory>

namespace traffic_auth_adapter
{
  namespace
  {
    std::string to_hex(const std::vector<uint8_t> &bytes)
    {
      static const char digits[] = "0123456789abcdef";
      std::string hex;
      hex.reserve(bytes.size() * 2);
      for (uint8_t byte : bytes)
      {
        hex.push_back(digits[byte >> 4]);
        hex.push_back(digits[byte & 0x0F]);
      }
      return hex;
    }

    uint8_t hex_digit(char c)
    {
      if ('0' <= c && c <= '9') return c - '0';
      if ('A' <= c && c <= 'F') return c - 'A' + 10;
      if ('a' <= c && c <= 'f') return c - 'a' + 10;
      throw TrafficAuthSdkError("SDK reply contains invalid hex");
    }

    std::vector<uint8_t> from_hex(const std::string &hex)
    {
      if (hex.empty() || hex.size() % 2 != 0)
      {
        throw TrafficAuthSdkError("SDK reply contains invalid hex");
      }
      std::vector<uint8_t> bytes;
      bytes.reserve(hex.size() / 2);
      for (size_t i = 0; i < hex.size(); i += 2)
      {
        bytes.push_back(static_cast<uint8_t>((hex_digit(hex[i]) << 4) | hex_digit(hex[i + 1])));
      }
      return bytes;
    }

    // Reads the string at a JSON pointer, such as /status
    std::string get_string(const std::string &json, const char *pointer)
    {
      rapidjson::Document document;
      document.Parse(json.c_str());
      const rapidjson::Value *value =
          document.HasParseError() ? nullptr : rapidjson::Pointer(pointer).Get(document);
      if (!value || !value->IsString())
      {
        throw TrafficAuthSdkError(std::string("SDK reply has no ") + pointer);
      }
      return value->GetString();
    }

    size_t append_to_string(char *data, size_t size, size_t count, void *output)
    {
      static_cast<std::string *>(output)->append(data, size * count);
      return size * count;
    }
  } // namespace

  TrafficAuthSdkClient::TrafficAuthSdkClient(const std::string &url, int psid, long timeout_ms)
      : url_(url), psid_(psid), timeout_ms_(timeout_ms)
  {
    // Must happen before curl is used by multiple threads
    curl_global_init(CURL_GLOBAL_DEFAULT);
  }

  std::string TrafficAuthSdkClient::get_state() const
  {
    return get_string(request("/state"), "/state");
  }

  std::vector<uint8_t> TrafficAuthSdkClient::sign(const std::vector<uint8_t> &uper) const
  {
    // digestSigner is false so that the full certificate is attached, instead of only its digest
    const std::string body = "{\"psid\":" + std::to_string(psid_) + ",\"tbsOerHex\":\"" + to_hex(uper) +
                             "\",\"digestSigner\":false}";
    return from_hex(get_string(request("/sign", &body), "/signedMessageHex"));
  }

  std::vector<uint8_t> TrafficAuthSdkClient::validate(const std::vector<uint8_t> &signed_message) const
  {
    const std::string body = "{\"messageHex\":\"" + to_hex(signed_message) + "\",\"shouldValidate\":true}";
    const std::string reply = request("/validate", &body);

    // Failed checks are also reported with HTTP 200, so the status must be read
    const std::string status = get_string(reply, "/status");
    if (status != "VALID")
    {
      throw TrafficAuthSdkError("SDK /validate returned status " + status);
    }
    return from_hex(get_string(
        reply, "/decodedMessage/content/signedData/tbsData/payload/data/content/unsecuredData"));
  }

  std::string TrafficAuthSdkClient::request(const std::string &path, const std::string *json_body) const
  {
    std::unique_ptr<CURL, decltype(&curl_easy_cleanup)> curl(curl_easy_init(), curl_easy_cleanup);
    if (!curl)
    {
      throw TrafficAuthSdkError("Unable to initialize curl");
    }

    const std::string url = url_ + path;
    std::string reply;
    curl_easy_setopt(curl.get(), CURLOPT_URL, url.c_str());
    curl_easy_setopt(curl.get(), CURLOPT_TIMEOUT_MS, timeout_ms_);
    curl_easy_setopt(curl.get(), CURLOPT_NOSIGNAL, 1L); // Required for timeouts in multithreaded programs
    curl_easy_setopt(curl.get(), CURLOPT_WRITEFUNCTION, append_to_string);
    curl_easy_setopt(curl.get(), CURLOPT_WRITEDATA, &reply);

    std::unique_ptr<curl_slist, decltype(&curl_slist_free_all)> headers(nullptr, curl_slist_free_all);
    if (json_body)
    {
      headers.reset(curl_slist_append(nullptr, "Content-Type: application/json"));
      // Stops curl from waiting for "100 Continue" before it sends larger messages
      curl_slist_append(headers.get(), "Expect:");
      curl_easy_setopt(curl.get(), CURLOPT_HTTPHEADER, headers.get());
      curl_easy_setopt(curl.get(), CURLOPT_POSTFIELDSIZE, static_cast<long>(json_body->size()));
      curl_easy_setopt(curl.get(), CURLOPT_POSTFIELDS, json_body->c_str());
    }

    const CURLcode result = curl_easy_perform(curl.get());
    if (result != CURLE_OK)
    {
      throw TrafficAuthSdkError("SDK " + path + " request failed: " + curl_easy_strerror(result));
    }

    long http_status = 0;
    curl_easy_getinfo(curl.get(), CURLINFO_RESPONSE_CODE, &http_status);
    if (http_status != 200)
    {
      throw TrafficAuthSdkError("SDK " + path + " returned HTTP " + std::to_string(http_status) + ": " + reply);
    }
    return reply;
  }

} // traffic_auth_adapter
