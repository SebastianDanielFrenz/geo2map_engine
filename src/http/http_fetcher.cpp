// src/http/http_fetcher.cpp - see g2m/http/http_fetcher.h.

#include "g2m/http/http_fetcher.h"

#include "curl_fetch.h"

#include <httplib.h>

#include <algorithm>
#include <cctype>
#include <charconv>
#include <string_view>

namespace g2m::http {
namespace {

bool printable_ascii(std::string_view s) {
    return std::all_of(s.begin(), s.end(), [](unsigned char c) { return c >= 0x20 && c <= 0x7e; });
}

struct ParsedUrl {
    std::string host;
    int port = 80;
    std::string target;   // path + query, never empty
};

bool iprefix(std::string_view s, std::string_view prefix) {
    if (s.size() < prefix.size()) return false;
    for (std::size_t i = 0; i < prefix.size(); ++i)
        if (std::tolower(static_cast<unsigned char>(s[i])) != prefix[i]) return false;
    return true;
}

Result<ParsedUrl> parse_url(std::string_view url) {
    const auto bad = [&](const std::string& why) {
        return make_error(ErrorCode::InvalidArgument, "fetch url '" + std::string(url) + "': " + why);
    };
    if (!printable_ascii(url) || url.find(' ') != std::string_view::npos) return bad("not a printable URL");
    if (!iprefix(url, "http://")) return bad("only http:// is supported");
    std::string_view rest = url.substr(7);
    if (const auto hash = rest.find('#'); hash != std::string_view::npos) rest = rest.substr(0, hash);
    const std::size_t slash = rest.find_first_of("/?");
    const std::string_view authority = rest.substr(0, slash);
    ParsedUrl out;
    out.target = slash == std::string_view::npos ? "/" : std::string(rest.substr(slash));
    if (out.target.front() == '?') out.target.insert(out.target.begin(), '/');
    if (authority.empty() || authority.find('@') != std::string_view::npos) return bad("bad authority");
    std::string_view host = authority;
    std::string_view port;
    if (authority.front() == '[') {
        const auto close = authority.find(']');
        if (close == std::string_view::npos || close < 2) return bad("bad IPv6 literal");
        host = authority.substr(1, close - 1);
        const std::string_view after = authority.substr(close + 1);
        if (!after.empty()) {
            if (after.front() != ':') return bad("bad authority");
            port = after.substr(1);
        }
    } else if (const auto colon = authority.rfind(':'); colon != std::string_view::npos) {
        host = authority.substr(0, colon);
        port = authority.substr(colon + 1);
    }
    if (host.empty()) return bad("empty host");
    if (!port.empty()) {
        int p = 0;
        const auto [ptr, ec] = std::from_chars(port.data(), port.data() + port.size(), p);
        if (ec != std::errc{} || ptr != port.data() + port.size() || p < 1 || p > 65535) return bad("bad port");
        out.port = p;
    }
    out.host = std::string(host);
    return out;
}

// "bytes a-b/total" -> start and total; false when it does not parse.
bool parse_content_range(const std::string& v, std::int64_t& start, std::int64_t& total) {
    constexpr std::string_view kPrefix = "bytes ";
    if (v.compare(0, kPrefix.size(), kPrefix) != 0) return false;
    const char* p = v.data() + kPrefix.size();
    const char* end = v.data() + v.size();
    std::int64_t a = 0, b = 0;
    auto r = std::from_chars(p, end, a);
    if (r.ec != std::errc{} || r.ptr == end || *r.ptr != '-') return false;
    r = std::from_chars(r.ptr + 1, end, b);
    if (r.ec != std::errc{} || r.ptr == end || *r.ptr != '/') return false;
    start = a;
    ++r.ptr;
    if (r.ptr != end && *r.ptr == '*') { total = -1; return true; }
    std::int64_t t = 0;
    r = std::from_chars(r.ptr, end, t);
    if (r.ec != std::errc{} || r.ptr != end) return false;
    total = t;
    return b >= a;
}

class HttpFetcher final : public IFetcher {
public:
    explicit HttpFetcher(HttpFetcherConfig cfg) : cfg_(std::move(cfg)) {}

    Result<FetchResponse> fetch(const FetchRequest& request) override {
        const bool https = iprefix(request.url, "https://");
        if (request.range && request.range->last < request.range->first)
            return make_error(ErrorCode::InvalidArgument, "fetch: range last is below first");
        if (!printable_ascii(request.if_match) || !printable_ascii(request.user_agent))
            return make_error(ErrorCode::InvalidArgument, "fetch: header values must be printable ASCII");
        if (!printable_ascii(request.url) || request.url.find(' ') != std::string::npos)
            return make_error(ErrorCode::InvalidArgument, "fetch url '" + request.url + "': not a printable URL");

        const std::uint32_t timeout_s = request.timeout_s ? request.timeout_s : cfg_.default_timeout_s;
        const std::uint64_t max_body = request.max_body_bytes ? request.max_body_bytes : cfg_.default_max_body_bytes;
        const std::string agent = request.user_agent.empty() ? cfg_.user_agent : request.user_agent;

        RawResponse raw;
        if (https) {
            CurlGetParams cp;
            cp.url = request.url;
            cp.user_agent = agent;
            cp.timeout_s = timeout_s;
            cp.connect_timeout_s = cfg_.connect_timeout_s;
            cp.max_body_bytes = max_body;
            cp.ca_bundle_path = cfg_.tls_ca_bundle_path;
            if (request.range)
                cp.headers.push_back("Range: bytes=" + std::to_string(request.range->first) + "-" + std::to_string(request.range->last));
            if (!request.if_match.empty()) cp.headers.push_back("If-Match: " + request.if_match);
            auto r = curl_https_get(cp);
            if (!r) return r.error();
            raw = std::move(*r);
        } else {
            auto r = plain_get(request, agent, timeout_s, max_body);
            if (!r) return r.error();
            raw = std::move(*r);
        }
        return finish(request, std::move(raw));
    }

private:
    Result<RawResponse> plain_get(const FetchRequest& request, const std::string& agent, std::uint32_t timeout_s, std::uint64_t max_body) {
        auto url = parse_url(request.url);
        if (!url) return url.error();
        httplib::Client client(url->host, url->port);
        client.set_connection_timeout(static_cast<time_t>(cfg_.connect_timeout_s), 0);
        client.set_read_timeout(static_cast<time_t>(timeout_s), 0);
        client.set_write_timeout(static_cast<time_t>(timeout_s), 0);
        client.set_max_timeout(static_cast<time_t>(timeout_s) * 1000);
        client.set_keep_alive(false);
        client.set_path_encode(false);
        client.set_follow_location(false);

        httplib::Headers headers;
        headers.emplace("User-Agent", agent);
        if (request.range)
            headers.emplace("Range", "bytes=" + std::to_string(request.range->first) + "-" + std::to_string(request.range->last));
        if (!request.if_match.empty()) headers.emplace("If-Match", request.if_match);

        // Stream the body so the cap is enforced while it arrives, not after it is in memory.
        RawResponse out;
        bool over_cap = false;
        httplib::Result res = client.Get(
            url->target, headers,
            [&](const httplib::Response& r) {
                out.status = r.status;
                return true;
            },
            [&](const char* data, std::size_t n) {
                if (out.body.size() + n > max_body) { over_cap = true; return false; }
                out.body.insert(out.body.end(), reinterpret_cast<const std::uint8_t*>(data),
                                reinterpret_cast<const std::uint8_t*>(data) + n);
                return true;
            });
        if (over_cap)
            return make_error(ErrorCode::LimitExceeded, "fetch " + request.url + ": body is larger than " + std::to_string(max_body) + " bytes");
        if (!res) return make_error(ErrorCode::Io, "fetch " + request.url + ": " + httplib::to_string(res.error()));
        out.status = res->status;
        for (const char* name : {"Retry-After", "ETag", "Last-Modified", "Content-Length", "Content-Range"}) {
            std::string lower(name);
            std::transform(lower.begin(), lower.end(), lower.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
            if (const std::string v = res->get_header_value(name); !v.empty()) out.headers[lower] = v;
        }
        return out;
    }

    static Result<FetchResponse> finish(const FetchRequest& request, RawResponse raw) {
        FetchResponse out;
        out.http_status = raw.status;
        out.body = std::move(raw.body);
        const auto header = [&](const char* name) {
            const auto it = raw.headers.find(name);
            return it == raw.headers.end() ? std::string() : it->second;
        };
        if (const std::string ra = header("retry-after"); !ra.empty()) {
            std::uint32_t seconds = 0;
            const auto [ptr, ec] = std::from_chars(ra.data(), ra.data() + ra.size(), seconds);
            if (ec == std::errc{} && ptr == ra.data() + ra.size()) out.retry_after_s = seconds;   // HTTP-date form: ignored
        }
        out.etag = header("etag");
        out.last_modified = header("last-modified");
        if (const std::string cl = header("content-length"); !cl.empty()) {
            std::int64_t v = 0;
            const auto [ptr, ec] = std::from_chars(cl.data(), cl.data() + cl.size(), v);
            if (ec == std::errc{} && ptr == cl.data() + cl.size()) out.content_length = v;
        }
        if (const std::string cr = header("content-range"); !cr.empty()) {
            std::int64_t start = -1, total = -1;
            if (parse_content_range(cr, start, total)) { out.range_start = start; out.range_total = total; }
        }
        // A declared length the body does not match is a truncation httplib may not report on every path.
        if (out.content_length >= 0 && static_cast<std::uint64_t>(out.content_length) != out.body.size() &&
            request.range == std::nullopt && out.http_status == 200)
            return make_error(ErrorCode::Io, "fetch " + request.url + ": body shorter than Content-Length");
        if (out.http_status == 206 && out.content_length >= 0 && static_cast<std::uint64_t>(out.content_length) != out.body.size())
            return make_error(ErrorCode::Io, "fetch " + request.url + ": body shorter than Content-Length");
        return out;
    }

    HttpFetcherConfig cfg_;
};

} // namespace

Result<std::unique_ptr<IFetcher>> make_http_fetcher(HttpFetcherConfig config) {
    if (config.user_agent.empty() || !printable_ascii(config.user_agent))
        return make_error(ErrorCode::InvalidArgument, "http fetcher: user_agent must be printable ASCII");
    if (config.default_timeout_s == 0 || config.connect_timeout_s == 0)
        return make_error(ErrorCode::InvalidArgument, "http fetcher: timeouts must be positive");
    return std::unique_ptr<IFetcher>(new HttpFetcher(std::move(config)));
}

} // namespace g2m::http
