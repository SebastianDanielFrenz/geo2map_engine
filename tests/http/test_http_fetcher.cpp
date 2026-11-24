// g2m::http::make_http_fetcher against a local cpp-httplib fixture server (127.0.0.1, ephemeral port): Range,
// If-Match, validators, Content-Range, 412/429/503, a server that ignores Range, truncated and slow bodies, the body
// cap, a refused connection. No network beyond loopback (docs/pipeline/acquisition.md, increment 1 gate).

#include "g2m/http/http_fetcher.h"

#include <catch2/catch_test_macros.hpp>
#include <httplib.h>

#include <algorithm>
#include <chrono>
#include <memory>
#include <charconv>
#include <thread>

using namespace g2m;
using namespace g2m::http;

namespace {

constexpr std::size_t kBlobSize = 100000;
const char* kEtag = "\"v1-abc-3\"";   // a multipart-style quoted ETag, like the ones Mapterhorn's bucket sends

std::string blob() {
    std::string b(kBlobSize, '\0');
    for (std::size_t i = 0; i < b.size(); ++i) b[i] = static_cast<char>((i * 131 + 7) & 0xff);
    return b;
}

// httplib re-applies a Range header to any known-length body (even one that already is a 206), so a fixture that
// wants full control of a ranged reply sends it as a chunked body without a declared length.
void send_exact(const httplib::Request& req, httplib::Response& res, std::string body, const char* type) {
    if (!req.has_header("Range")) {
        res.set_content(std::move(body), type);
        return;
    }
    auto shared = std::make_shared<std::string>(std::move(body));
    res.set_chunked_content_provider(type, [shared](std::size_t offset, httplib::DataSink& sink) {
        if (offset == 0) sink.write(shared->data(), shared->size());
        sink.done();
        return true;
    });
}

class Fixture {
public:
    Fixture() {
        const std::string data = blob();
        server_.Get("/blob", [data](const httplib::Request& req, httplib::Response& res) {
            res.set_header("ETag", kEtag);
            res.set_header("Last-Modified", "Tue, 03 Nov 2026 10:00:00 GMT");
            if (req.has_header("If-Match") && req.get_header_value("If-Match") != kEtag) {
                res.status = 412;
                return;
            }
            // httplib itself answers a Range request on a known-length body: 206 + Content-Range, 416 out of range.
            res.set_content(data, "application/octet-stream");
        });
        server_.Get("/ignore-range", [data](const httplib::Request& req, httplib::Response& res) {
            res.set_header("ETag", kEtag);
            send_exact(req, res, data, "application/octet-stream");
        });
        server_.Get("/429", [](const httplib::Request&, httplib::Response& res) {
            res.status = 429;
            res.set_header("Retry-After", "7");
        });
        server_.Get("/503", [](const httplib::Request&, httplib::Response& res) {
            res.status = 503;
            res.set_header("Retry-After", "3");
            res.set_content("busy", "text/plain");
        });
        server_.Get("/date-retry", [](const httplib::Request&, httplib::Response& res) {
            res.status = 503;
            res.set_header("Retry-After", "Wed, 21 Oct 2026 07:28:00 GMT");
        });
        server_.Get("/truncated", [](const httplib::Request&, httplib::Response& res) {
            res.set_content_provider(1000, "application/octet-stream",
                                     [](std::size_t offset, std::size_t, httplib::DataSink& sink) {
                                         if (offset >= 400) return false;   // abort: the connection closes at 400 of 1000
                                         static const std::string chunk(400, 'x');
                                         sink.write(chunk.data(), chunk.size());
                                         return true;
                                     });
        });
        server_.Get("/slow", [](const httplib::Request&, httplib::Response& res) {
            std::this_thread::sleep_for(std::chrono::milliseconds(2500));
            res.set_content("late", "text/plain");
        });
        server_.Get("/echo", [](const httplib::Request& req, httplib::Response& res) {
            send_exact(req, res,
                       "ua=" + req.get_header_value("User-Agent") + ";range=" + req.get_header_value("Range") +
                           ";if-match=" + req.get_header_value("If-Match") + ";target=" + req.target,
                       "text/plain");
        });
        port_ = server_.bind_to_any_port("127.0.0.1");
        REQUIRE(port_ > 0);
        thread_ = std::thread([this] { server_.listen_after_bind(); });
        server_.wait_until_ready();
    }
    ~Fixture() {
        server_.stop();
        thread_.join();
    }
    std::string url(const std::string& path) const { return "http://127.0.0.1:" + std::to_string(port_) + path; }

private:
    httplib::Server server_;
    std::thread thread_;
    int port_ = 0;
};

std::unique_ptr<IFetcher> make(HttpFetcherConfig c = {}) {
    auto f = make_http_fetcher(std::move(c));
    REQUIRE(f.ok());
    return std::move(*f);
}

} // namespace

TEST_CASE("http fetcher: a plain GET and the validators", "[http][fetcher]") {
    Fixture fx;
    auto f = make();
    FetchRequest req;
    req.url = fx.url("/blob");
    const auto r = f->fetch(req);
    REQUIRE(r.ok());
    CHECK(r->http_status == 200);
    CHECK(r->body.size() == kBlobSize);
    CHECK(r->etag == kEtag);
    CHECK(r->last_modified == "Tue, 03 Nov 2026 10:00:00 GMT");
    CHECK(r->content_length == static_cast<std::int64_t>(kBlobSize));
    CHECK(r->range_start == -1);
    CHECK(r->range_total == -1);
}

TEST_CASE("http fetcher: a range read returns 206, the bytes and Content-Range", "[http][fetcher]") {
    Fixture fx;
    auto f = make();
    FetchRequest req;
    req.url = fx.url("/blob");
    req.range = FetchRange{1000, 1999};
    req.if_match = kEtag;
    const auto r = f->fetch(req);
    REQUIRE(r.ok());
    CHECK(r->http_status == 206);
    REQUIRE(r->body.size() == 1000);
    const std::string expect = blob().substr(1000, 1000);
    CHECK(std::equal(r->body.begin(), r->body.end(), expect.begin(),
                     [](std::uint8_t a, char b) { return a == static_cast<std::uint8_t>(b); }));
    CHECK(r->range_start == 1000);
    CHECK(r->range_total == static_cast<std::int64_t>(kBlobSize));
    CHECK(r->etag == kEtag);
}

TEST_CASE("http fetcher: If-Match mismatch answers 412 as a response", "[http][fetcher]") {
    Fixture fx;
    auto f = make();
    FetchRequest req;
    req.url = fx.url("/blob");
    req.range = FetchRange{0, 99};
    req.if_match = "\"some-other-etag\"";
    const auto r = f->fetch(req);
    REQUIRE(r.ok());
    CHECK(r->http_status == 412);
    CHECK(r->body.empty());
}

TEST_CASE("http fetcher: a server that ignores Range answers 200 with the whole body", "[http][fetcher]") {
    Fixture fx;
    auto f = make();
    FetchRequest req;
    req.url = fx.url("/ignore-range");
    req.range = FetchRange{0, 9};
    const auto r = f->fetch(req);
    REQUIRE(r.ok());
    CHECK(r->http_status == 200);                  // the caller sees 200 != 206 and treats it as "remote changed"
    CHECK(r->body.size() == kBlobSize);
    CHECK(r->range_total == -1);

    // The cap stops it early instead of reading the whole file.
    req.max_body_bytes = 1000;
    const auto capped = f->fetch(req);
    REQUIRE_FALSE(capped.ok());
    CHECK(capped.error().code == ErrorCode::LimitExceeded);
}

TEST_CASE("http fetcher: 416, 429 and 503 are responses; Retry-After is read as seconds only", "[http][fetcher]") {
    Fixture fx;
    auto f = make();
    {
        FetchRequest req;
        req.url = fx.url("/blob");
        req.range = FetchRange{kBlobSize, kBlobSize + 10};
        const auto r = f->fetch(req);
        REQUIRE(r.ok());
        CHECK(r->http_status == 416);
    }
    {
        FetchRequest req;
        req.url = fx.url("/429");
        const auto r = f->fetch(req);
        REQUIRE(r.ok());
        CHECK(r->http_status == 429);
        CHECK(r->retry_after_s == 7);
    }
    {
        FetchRequest req;
        req.url = fx.url("/503");
        const auto r = f->fetch(req);
        REQUIRE(r.ok());
        CHECK(r->http_status == 503);
        CHECK(r->retry_after_s == 3);
        CHECK(r->body.size() == 4);
    }
    {
        FetchRequest req;
        req.url = fx.url("/date-retry");
        const auto r = f->fetch(req);
        REQUIRE(r.ok());
        CHECK(r->http_status == 503);
        CHECK(r->retry_after_s == 0);              // HTTP-date form is ignored; the caller's own backoff applies
    }
}

TEST_CASE("http fetcher: a truncated body is an error, never a short success", "[http][fetcher]") {
    Fixture fx;
    auto f = make();
    FetchRequest req;
    req.url = fx.url("/truncated");
    const auto r = f->fetch(req);
    REQUIRE_FALSE(r.ok());
    CHECK(r.error().code == ErrorCode::Io);
}

TEST_CASE("http fetcher: the whole-request timeout fires", "[http][fetcher]") {
    Fixture fx;
    auto f = make();
    FetchRequest req;
    req.url = fx.url("/slow");
    req.timeout_s = 1;
    const auto start = std::chrono::steady_clock::now();
    const auto r = f->fetch(req);
    const auto took = std::chrono::steady_clock::now() - start;
    REQUIRE_FALSE(r.ok());
    CHECK(r.error().code == ErrorCode::Io);
    CHECK(took < std::chrono::milliseconds(2400));
}

TEST_CASE("http fetcher: the body cap applies to a plain GET", "[http][fetcher]") {
    Fixture fx;
    auto f = make();
    FetchRequest req;
    req.url = fx.url("/blob");
    req.max_body_bytes = kBlobSize - 1;
    const auto r = f->fetch(req);
    REQUIRE_FALSE(r.ok());
    CHECK(r.error().code == ErrorCode::LimitExceeded);
    req.max_body_bytes = kBlobSize;
    CHECK(f->fetch(req).ok());
}

TEST_CASE("http fetcher: request headers and the target reach the server unchanged", "[http][fetcher]") {
    Fixture fx;
    HttpFetcherConfig cfg;
    cfg.user_agent = "geo2map/0.1";
    auto f = make(cfg);
    FetchRequest req;
    req.url = fx.url("/echo?a=1&b=two");
    req.range = FetchRange{5, 9};
    req.if_match = "\"x\"";
    auto r = f->fetch(req);
    REQUIRE(r.ok());
    std::string body(r->body.begin(), r->body.end());
    CHECK(body == "ua=geo2map/0.1;range=bytes=5-9;if-match=\"x\";target=/echo?a=1&b=two");

    req.range.reset();
    req.if_match.clear();
    req.user_agent = "geo2map/0.1 (+ops@example.org)";
    r = f->fetch(req);
    REQUIRE(r.ok());
    body.assign(r->body.begin(), r->body.end());
    CHECK(body == "ua=geo2map/0.1 (+ops@example.org);range=;if-match=;target=/echo?a=1&b=two");
}

TEST_CASE("http fetcher: failures by value", "[http][fetcher]") {
    auto f = make();
    // A port nothing listens on.
    int dead_port = 0;
    {
        httplib::Server s;
        dead_port = s.bind_to_any_port("127.0.0.1");
    }
    {
        FetchRequest req;
        req.url = "http://127.0.0.1:" + std::to_string(dead_port) + "/x";
        const auto r = f->fetch(req);
        REQUIRE_FALSE(r.ok());
        CHECK(r.error().code == ErrorCode::Io);
    }
    {
        FetchRequest req;
        req.url = "https://127.0.0.1:" + std::to_string(dead_port) + "/x";
        const auto r = f->fetch(req);
        REQUIRE_FALSE(r.ok());
        CHECK(r.error().code == ErrorCode::Io);   // https is a real path now (tests/http/test_http_tls.cpp)
    }
    for (const char* bad : {"ftp://x/y", "http://", "http://a b/c", "http://user@host/x", "http://host:99999/x", ""}) {
        FetchRequest req;
        req.url = bad;
        const auto r = f->fetch(req);
        INFO(bad);
        REQUIRE_FALSE(r.ok());
        CHECK(r.error().code == ErrorCode::InvalidArgument);
    }
    {
        FetchRequest req;
        req.url = "http://127.0.0.1:1/x";
        req.range = FetchRange{10, 5};
        const auto r = f->fetch(req);
        REQUIRE_FALSE(r.ok());
        CHECK(r.error().code == ErrorCode::InvalidArgument);
    }
    HttpFetcherConfig bad;
    bad.user_agent = "";
    CHECK_FALSE(make_http_fetcher(bad).ok());
    bad = {};
    bad.default_timeout_s = 0;
    CHECK_FALSE(make_http_fetcher(bad).ok());
}
