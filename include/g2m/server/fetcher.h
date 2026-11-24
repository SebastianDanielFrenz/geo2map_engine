// g2m/server/fetcher.h - IFetcher: the ONLY way g2m code reaches the network
// (PLAN.md 3.1). Network upstreams (IUpstream::needs_network() == true)
// receive one through UpstreamContext; everything else has none.
//
// Offline mode is structural: a Server configured offline never stores the
// fetcher it was given and never calls a network upstream, so no code path
// can make a network call (tests/server's FailingFetcher checks it).
// The plain-HTTP implementation is g2m::http::make_http_fetcher (g2m/http/http_fetcher.h).
#pragma once

#include "g2m/core/result.h"

#include <cstdint>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace g2m {

// Inclusive byte range, sent as "Range: bytes=first-last".
struct FetchRange {
    std::uint64_t first = 0;
    std::uint64_t last = 0;
};

// Every field after `url` is optional and defaults to the old behaviour (plain GET, the fetcher's own defaults).
struct FetchRequest {
    FetchRequest() = default;
    FetchRequest(std::string u) : url(std::move(u)) {}   // NOLINT: FetchRequest{url} keeps working
    std::string url;
    std::optional<FetchRange> range;   // partial read
    std::string if_match;              // "If-Match: <value>" (an ETag exactly as the server sent it, quotes included)
    std::string user_agent;            // empty: the fetcher's own
    std::uint32_t timeout_s = 0;       // whole-request budget; 0: the fetcher's own
    std::uint64_t max_body_bytes = 0;  // a larger body fails with LimitExceeded; 0: the fetcher's own cap
};

struct FetchResponse {
    int http_status = 0;
    std::uint32_t retry_after_s = 0;
    std::vector<std::uint8_t> body;
    std::string etag;                  // "ETag" header as sent, empty if none
    std::string last_modified;         // "Last-Modified" header as sent, empty if none
    std::int64_t content_length = -1;  // "Content-Length" of THIS response, -1 if absent
    std::int64_t range_start = -1;     // from "Content-Range: bytes a-b/total" of a 206, else -1
    std::int64_t range_total = -1;     // the total after the slash, -1 if absent or "*"
    bool local_refusal = false;        // set by GovernedFetcher: the request never left (open circuit, exhausted budget); status 503 + retry_after_s
};

// Thread safety: fetch() may be called concurrently.
class IFetcher {
public:
    virtual ~IFetcher() = default;
    // Transport failures are errors; any HTTP status is a response.
    virtual Result<FetchResponse> fetch(const FetchRequest& request) = 0;
};

} // namespace g2m
