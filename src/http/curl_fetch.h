// src/http/curl_fetch.h - the https:// path of the HTTP fetcher: one GET over libcurl (Schannel on Windows, pinned
// mbedTLS elsewhere, cmake/deps_tls.cmake). Internal to g2m_http; no curl type leaves curl_fetch.cpp.
//
// Fail closed: peer and host verification are always on and cannot be switched off; where the TLS backend has no
// system certificate store (non-Windows), an empty CA bundle path is an error, never "skip verification". Only the
// https scheme is allowed and redirects are not followed.
#pragma once

#include "g2m/core/result.h"

#include <cstdint>
#include <map>
#include <string>
#include <vector>

namespace g2m::http {

struct RawResponse {
    int status = 0;
    std::vector<std::uint8_t> body;
    std::map<std::string, std::string> headers;   // lower-case names, last value wins
};

struct CurlGetParams {
    std::string url;
    std::vector<std::string> headers;   // "Name: value" lines
    std::string user_agent;
    std::uint32_t timeout_s = 30;
    std::uint32_t connect_timeout_s = 5;
    std::uint64_t max_body_bytes = 0;
    std::string ca_bundle_path;         // empty: the system store (Windows only)
};

Result<RawResponse> curl_https_get(const CurlGetParams& params);

} // namespace g2m::http
