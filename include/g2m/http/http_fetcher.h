// g2m/http/http_fetcher.h - an IFetcher over cpp-httplib: GET with optional Range and If-Match, the response's
// validators and Content-Range, per-request timeout and body cap. Used by on-demand acquisition (docs/pipeline/
// acquisition.md). http:// goes through cpp-httplib (local fixtures); https:// through libcurl with Schannel (Windows)
// or pinned mbedTLS (cmake/deps_tls.cmake), certificate and host verification always on (fail closed).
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
    // https:// only: PEM CA bundle (limits.json tls_ca_bundle_path). Empty = the system store, which only the Windows
    // (Schannel) build has; elsewhere an empty path makes https fail closed. Verification cannot be disabled.
    std::string tls_ca_bundle_path;
};

Result<std::unique_ptr<IFetcher>> make_http_fetcher(HttpFetcherConfig config = {});

} // namespace g2m::http
