// g2m/http/http_fetcher.h - an IFetcher over cpp-httplib: GET with optional Range and If-Match, the response's
// validators and Content-Range, per-request timeout and body cap. Used by on-demand acquisition (docs/pipeline/
// acquisition.md). Plain http:// only in this build: an https:// URL fails with ErrorCode::Unsupported until a TLS
// stack is chosen (the transport for the real sources is the next decision of increment 1).
//
// Thread safety: fetch() may be called concurrently; each call opens its own connection (no pooling: acquisition
// requests are few and large). Redirects are not followed.
//
// A truncated body (the connection closes before Content-Length bytes), a timeout, a refused connection and a body
// over the cap are errors by value (Io / LimitExceeded); every HTTP status, including 4xx and 5xx, is a response.
#pragma once

#include "g2m/core/result.h"
#include "g2m/server/fetcher.h"

#include <cstdint>
#include <memory>
#include <string>

namespace g2m::http {

struct HttpFetcherConfig {
    std::string user_agent = "geo2map";       // printable ASCII; a request's own user_agent wins
    std::uint32_t default_timeout_s = 30;
    std::uint64_t default_max_body_bytes = std::uint64_t{1} << 30;
    std::uint32_t connect_timeout_s = 5;
};

Result<std::unique_ptr<IFetcher>> make_http_fetcher(HttpFetcherConfig config = {});

} // namespace g2m::http
