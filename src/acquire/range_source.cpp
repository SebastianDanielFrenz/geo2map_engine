#include "g2m/acquire/range_source.h"

namespace g2m {

FetcherRangeSource::FetcherRangeSource(IFetcher& fetcher, RangeSourceConfig config)
    : fetcher_(fetcher), cfg_(std::move(config)), etag_(cfg_.pinned_etag), size_(cfg_.pinned_size) {}

std::int64_t FetcherRangeSource::total_size() const {
    std::lock_guard lock(mu_);
    return size_;
}

std::string FetcherRangeSource::etag() const {
    std::lock_guard lock(mu_);
    return etag_;
}

RangeSourceStats FetcherRangeSource::stats() const { return RangeSourceStats{requests_.load(), bytes_.load()}; }

Result<std::vector<std::uint8_t>> FetcherRangeSource::read(std::uint64_t offset, std::uint64_t length) {
    if (length == 0) return std::vector<std::uint8_t>{};
    if (length > cfg_.max_range_bytes)
        return make_error(ErrorCode::InvalidArgument, "range read of " + std::to_string(length) + " bytes exceeds max_range_bytes");
    std::string etag;
    std::int64_t size = -1;
    {
        std::lock_guard lock(mu_);
        etag = etag_;
        size = size_;
    }
    if (size >= 0 && offset >= static_cast<std::uint64_t>(size)) return std::vector<std::uint8_t>{};

    FetchRequest req;
    req.url = cfg_.url;
    req.range = FetchRange{offset, offset + length - 1};
    req.if_match = etag;
    req.user_agent = cfg_.user_agent;
    req.timeout_s = cfg_.timeout_s;
    req.max_body_bytes = length;
    requests_.fetch_add(1);
    auto r = fetcher_.fetch(req);
    if (!r) return r.error();
    bytes_.fetch_add(r->body.size());
    const auto changed = [&](const std::string& why) {
        return make_error(ErrorCode::HashMismatch, "remote changed: " + why + " (" + cfg_.url + ")");
    };
    switch (r->http_status) {
    case 206: break;
    case 200: return changed("server answered 200 to a range request");
    case 412: return changed("If-Match failed");
    case 416: return std::vector<std::uint8_t>{};
    case 404: return make_error(ErrorCode::NotFound, "HTTP 404 for " + cfg_.url);
    case 408: case 429: case 500: case 502: case 503: case 504:
        return make_error(ErrorCode::Busy, "HTTP " + std::to_string(r->http_status) + " retry_after_s=" +
                                               std::to_string(r->retry_after_s) + " for " + cfg_.url);
    default: return make_error(ErrorCode::Io, "HTTP " + std::to_string(r->http_status) + " for " + cfg_.url);
    }
    if (r->range_start != static_cast<std::int64_t>(offset))
        return make_error(ErrorCode::Malformed, "range response does not start at the requested offset (" + cfg_.url + ")");
    if (r->body.size() > length) return make_error(ErrorCode::Malformed, "range response is longer than requested");
    {
        std::lock_guard lock(mu_);
        if (r->range_total >= 0) {
            if (size_ >= 0 && size_ != r->range_total) return changed("total size changed from " + std::to_string(size_) + " to " + std::to_string(r->range_total));
            size_ = r->range_total;
        }
        if (!r->etag.empty()) {
            if (etag_.empty()) etag_ = r->etag;
            else if (etag_ != r->etag) return changed("ETag changed");
        }
    }
    return std::move(r->body);
}

} // namespace g2m
