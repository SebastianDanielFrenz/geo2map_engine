// g2m/http/batch_wire.h - the HTTP binding of the batched tile fetch (docs/protocol/README.md "Batched tile fetch",
// g2m/server/tile_batch.h). Pure functions, no socket; HttpServer and the tests call them.
//
//   GET {base}/g2m/v1/releases/{rid}/batch?t=<layer>/<utm>/<level>/<x>/<y>[@<64 hex etag>]&t=...
// Repeated `t`, canonical forms only (no percent escapes, no other parameter). The answer is 200
// application/vnd.g2m.tile-batch: u32le header_length, a JSON header "g2m.tile_batch_result/1", then the bodies back to
// back. Header "items" are in request order, each {"i","layer","key","state", ...}:
//   data         "etag" (64 hex), "offset" and "size" into the bodies area (the g2m.tile/1 container)
//   not_modified "etag"
//   tombstone    -
//   pending      "retry_after_s" and/or "degraded": true
//   error        "http_status" (400/410/500), "message", 410: "newest_rid"
// Every state may carry "message". A batch the front end refuses (over the cap, no key, a bad item) is one plain 400.
#pragma once

#include "g2m/core/result.h"
#include "g2m/http/http_wire.h"
#include "g2m/server/tile_batch.h"

#include <string>
#include <string_view>
#include <vector>

namespace g2m::http {

inline constexpr std::string_view kTypeTileBatch = "application/vnd.g2m.tile-batch";
inline constexpr std::string_view kBatchResultFormat = "g2m.tile_batch_result/1";
// httplib's own request-target limit is 8192; a batch target may be longer than a single request's kMaxTargetLength.
inline constexpr std::size_t kMaxBatchTargetLength = 8000;

// "{base_path}/g2m/v1/releases/<rid>/batch" followed by "?" or the end of the target: this target is a batch request.
bool is_batch_target(std::string_view base_path, std::string_view target);

// The request target of `request` (client side; the exact inverse of parse_batch_target).
std::string batch_target(std::string_view base_path, const BatchRequest& request);
// The G2M-Derive request header of a batch (empty unless request.never_derive); the flag covers every item.
std::vector<Header> batch_request_headers(const BatchRequest& request);

// The client side of the target limit: `request` cut, in order, into parts that each hold at most `max_keys` items AND whose
// batch_target(base_path, part) is at most kMaxBatchTargetLength bytes (the same constant parse_batch_target checks), so a
// tile_batch_max_keys value can never make a request reach the 414. An item alone is always a part of its own (its target is a few
// hundred bytes). max_keys 0 is treated as 1. The parts' results concatenated in part order answer `request` in request order.
std::vector<BatchRequest> split_batch_request(std::string_view base_path, const BatchRequest& request, std::size_t max_keys);

// Errors: Unsupported (a method other than GET/HEAD -> 405), Malformed (anything not canonical, or no key, or more keys than
// max_keys -> 400; the message names the cap).
Result<BatchRequest> parse_batch_target(std::string_view base_path, std::string_view method, std::string_view target,
                                        std::size_t max_keys);

Message encode_batch_response(const std::vector<BatchResult>& results);

// The client side: the results of `request` from the answer; Malformed if the payload does not decode or does not answer it.
Result<std::vector<BatchResult>> decode_batch_response(const BatchRequest& request, const Message& message);

} // namespace g2m::http
