// g2m/acquire/range_source.h - IRangeSource over an IFetcher (HTTP Range + If-Match), counting requests and bytes.
// The first read learns the file's ETag and total size (a pin); every later read sends If-Match with that ETag and
// requires the Content-Range total to be unchanged. Anything that says "the remote file is not the pinned one" -
// 412, a 200 answer to a range request, an ETag or total that differs - is ErrorCode::HashMismatch with the message
// prefix "remote changed" so the acquirer can freeze the source (plan 5.5). 429 and 5xx are ErrorCode::Busy (retry
// with backoff, Retry-After in the message); 404 is NotFound.
#pragma once

#include "g2m/acquire/pmtiles.h"
#include "g2m/server/fetcher.h"

#include <atomic>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>

namespace g2m {

struct RangeSourceConfig {
    std::string url;
    std::string pinned_etag;              // empty: learn it from the first read
    std::int64_t pinned_size = -1;        // -1: learn it from the first read
    std::string user_agent;               // empty: the fetcher's own
    std::uint32_t timeout_s = 0;          // 0: the fetcher's own
    std::uint64_t max_range_bytes = 16 << 20;
};

struct RangeSourceStats {
    std::uint64_t requests = 0;
    std::uint64_t bytes = 0;              // response body bytes received
};

class FetcherRangeSource final : public IRangeSource {
public:
    FetcherRangeSource(IFetcher& fetcher, RangeSourceConfig config);

    Result<std::vector<std::uint8_t>> read(std::uint64_t offset, std::uint64_t length) override;
    std::int64_t total_size() const override;

    std::string etag() const;             // the pinned or learned ETag
    RangeSourceStats stats() const;

private:
    IFetcher& fetcher_;
    RangeSourceConfig cfg_;
    mutable std::mutex mu_;
    std::string etag_;
    std::int64_t size_ = -1;
    std::atomic<std::uint64_t> requests_{0};
    std::atomic<std::uint64_t> bytes_{0};
};

} // namespace g2m
