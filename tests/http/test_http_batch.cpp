// The batched tile fetch (docs/pipeline/acquisition.md "Batched fetch", docs/protocol/README.md): the codec, the front-end
// route over a real socket, and equality with N single calls on the http test world (every protocol status reachable).
//
// Recorded sabotages (verified by hand, each fails the named case):
//   - run_tile_batch stopping at the first item that is not Data         -> "batch: a mixed batch equals N single calls"
//     (also fails "batch: a gated batch equals N single calls" in tests/server/test_acquiring_upstream.cpp)

#include "g2m/http/batch_wire.h"
#include "g2m/http/http_server.h"

#include "http_test_world.h"

#include <catch2/catch_test_macros.hpp>

#include <httplib.h>

#include <map>

using namespace g2m;
using namespace g2m::http;
using namespace g2m_http_test;

namespace {

BatchItem item(const std::string& layer, const TileKey& k, std::optional<ContentHash> inm = std::nullopt) { return BatchItem{layer, k, inm}; }

// One HTTP exchange with the batch route, decoded.
struct Answer {
    int status = 0;
    std::string message;
    std::vector<BatchResult> results;
};

Answer fetch_batch(HttpServer& server, const std::string& base, const BatchRequest& req) {
    httplib::Client c("127.0.0.1", server.port());
    c.set_path_encode(false);
    const auto r = c.Get(batch_target(base, req));
    REQUIRE(r);
    Answer a;
    a.status = r->status;
    Message m;
    m.status = r->status;
    m.body.assign(r->body.begin(), r->body.end());
    if (r->status == 200) {
        auto d = decode_batch_response(req, m);
        REQUIRE(d);
        a.results = std::move(*d);
    } else {
        a.message = r->body;
    }
    return a;
}

} // namespace

TEST_CASE("batch: the target codec round-trips and refuses anything not canonical", "[http][batch][wire]") {
    World w;
    BatchRequest req;
    req.rid = w.release.rid;
    req.items = {item(kLc, home_tile()), item(kSum, home_tile(1, 0), w.body_hash(kLc, home_tile())), item(kOsm, home_tile())};
    for (const char* base : {"", "/maps/v"}) {
        const std::string t = batch_target(base, req);
        CHECK(is_batch_target(base, t));
        auto p = parse_batch_target(base, "GET", t, 64);
        REQUIRE(p);
        CHECK(*p == req);
        CHECK(batch_target(base, *p) == t);
    }
    const std::string good = batch_target("", req);
    const std::string tile = "g2m.src.landcover/" + to_string(home_tile());
    const std::string rid = to_hex(w.release.rid);
    const auto base = "/g2m/v1/releases/" + rid + "/batch";
    for (const std::string& bad : {
             good + "&x=1",                                       // another parameter
             base,                                                // no key
             base + "?",                                          // empty query
             base + "?t=" + tile + "&",                           // trailing '&'
             base + "?T=" + tile,                                 // wrong parameter case
             base + "?t=" + tile.substr(0, 17) + "%2F" + tile.substr(18),   // a percent escape
             base + "?t=" + tile + "@abc",                        // short etag
             base + "?t=" + tile + "@" + std::string(64, 'A'),    // upper-case etag
             base + "?t=g2m.src.landcover/utm32n/02/350/5450",    // non-canonical tile
             base + "?t=BAD LAYER/" + to_string(home_tile()),     // not a layer name
             base + "?t=g2m.src.landcover",                       // no tile
             "/g2m/v1/releases/" + rid.substr(0, 63) + "G/batch?t=" + tile,   // not hex
             "/g2m/v1/releases/" + rid + "/batch/?t=" + tile}) {  // trailing slash: not the batch route at all
        INFO(bad);
        CHECK_FALSE(parse_batch_target("", "GET", bad, 64));
    }
    const auto post = parse_batch_target("", "POST", good, 64);
    REQUIRE_FALSE(post);
    CHECK(post.error().code == ErrorCode::Unsupported);
    CHECK_FALSE(is_batch_target("", "/g2m/v1/releases/" + rid + "/tiles/" + tile));
    CHECK_FALSE(is_batch_target("/x", good));
}

TEST_CASE("batch: a mixed batch equals N single calls", "[http][batch][roundtrip]") {
    World w;
    HttpServerConfig hc;
    hc.tile_batch_max_keys = 64;
    auto s = HttpServer::start(*w.in_process, hc);
    REQUIRE(s);
    const ReleaseId rid = w.release.rid;
    const ContentHash lc_hash = w.body_hash(kLc, home_tile());
    ContentHash stale = lc_hash;
    stale[0] ^= 1;

    BatchRequest req;
    req.rid = rid;
    req.items = {
        item(kLc, home_tile()),                          // data, raw
        item(kSum, home_tile(1, 0)),                     // data, derived
        item(kLc, home_tile(40, 40)),                    // tombstone (outside coverage)
        item("test.none", home_tile()),                  // tombstone (unknown layer)
        item(kDgm1, home_tile()),                        // pending, degraded
        item(kGlo30, home_tile()),                       // pending, retry after 7
        item(kFail, home_tile()),                        // error 500
        item(kLc, home_tile(), lc_hash),                 // not modified
        item(kLc, home_tile(), stale),                   // data again (a different etag)
        item(kLc, home_tile()),                          // a duplicate of item 0
        item(kOsm, home_tile(1, 0)),                     // data
    };
    const Answer a = fetch_batch(**s, "", req);
    REQUIRE(a.status == 200);
    REQUIRE(a.results.size() == req.items.size());

    std::map<BatchState, int> states;
    for (std::size_t i = 0; i < req.items.size(); ++i) {
        INFO("item " << i);
        const TileResponse single = w.server->tile(TileRequest{rid, req.items[i].layer, req.items[i].key, req.items[i].if_none_match});
        const BatchResult& r = a.results[i];
        states[r.state]++;
        CHECK(r.layer == req.items[i].layer);
        CHECK(r.key == req.items[i].key);
        CHECK(r.state == batch_state_of(single.meta.status));
        CHECK(r.meta.status == single.meta.status);
        CHECK(r.meta.etag == single.meta.etag);
        CHECK(r.meta.retry_after_s == single.meta.retry_after_s);
        CHECK(r.meta.degraded == single.meta.degraded);
        CHECK(r.meta.message == single.meta.message);
        CHECK(r.container == single.container);   // byte for byte
    }
    for (BatchState st : {BatchState::Data, BatchState::NotModified, BatchState::Tombstone, BatchState::Pending, BatchState::Error}) CHECK(states[st] > 0);
    CHECK(a.results[4].meta.degraded);
    CHECK(a.results[5].meta.retry_after_s == 7);
    CHECK(a.results[9].container == a.results[0].container);   // a duplicate is answered again, identically
    CHECK(w.net.calls == 0);

    // a retired release: every item is the single call's 410 with the successor named; nothing fails the batch itself
    BatchRequest old;
    old.rid = w.retired;
    old.items = {item(kLc, home_tile()), item(kSum, home_tile(1, 0))};
    const Answer g = fetch_batch(**s, "", old);
    REQUIRE(g.status == 200);
    for (const auto& r : g.results) {
        CHECK(r.state == BatchState::Error);
        CHECK(r.meta.status == Status::Gone);
        CHECK(r.meta.newest_rid == w.release.rid);
    }
}

TEST_CASE("batch: the cap and the refusals", "[http][batch][malformed]") {
    World w;
    HttpServerConfig hc;
    hc.tile_batch_max_keys = 3;
    auto s = HttpServer::start(*w.in_process, hc);
    REQUIRE(s);
    const int calls_before = w.sum.calls;

    BatchRequest req;
    req.rid = w.release.rid;
    for (int i = 0; i < 3; ++i) req.items.push_back(item(kSum, home_tile(1, 0)));
    CHECK(fetch_batch(**s, "", req).status == 200);   // exactly the cap
    req.items.push_back(item(kSum, home_tile(1, 0)));
    const Answer over = fetch_batch(**s, "", req);    // one more: one clear 400, nothing fetched for any item
    CHECK(over.status == 400);
    CHECK(over.message.find("3") != std::string::npos);
    CHECK(over.message.find("tile_batch_max_keys") != std::string::npos);
    CHECK(w.sum.calls == calls_before + 1);           // only the first (in-cap) batch derived the tile, once

    // run_tile_batch itself: the same cap, no key
    BatchRequest none;
    none.rid = w.release.rid;
    CHECK_FALSE(run_tile_batch(*w.in_process, none, 3));
    CHECK_FALSE(run_tile_batch(*w.in_process, req, 3));
    CHECK(run_tile_batch(*w.in_process, req, 4));

    // other methods: 405; the route off (cap 0): 404; the single call still answers
    httplib::Client c("127.0.0.1", (*s)->port());
    const auto post = c.Post(batch_target("", req).c_str(), "", "text/plain");
    REQUIRE(post);
    CHECK(post->status == 405);
    auto off = HttpServer::start(*w.in_process, HttpServerConfig{});
    REQUIRE(off);
    httplib::Client c2("127.0.0.1", (*off)->port());
    const auto r404 = c2.Get(batch_target("", req).c_str());
    REQUIRE(r404);
    CHECK(r404->status == 404);
}

TEST_CASE("batch: a client splits a batch by keys and by target length, so no limit value reaches the 414", "[http][batch][split]") {
    // Recorded sabotage: split_batch_request without the `fixed + length + item_len > kMaxBatchTargetLength` condition ->
    // the first part is 256 items of ~100 bytes = 25 KB, the server refuses it and the length/status checks fail.
    World w;
    HttpServerConfig hc;
    hc.tile_batch_max_keys = 256;   // what `--limits` with tile_batch_max_keys 256 sets
    auto s = HttpServer::start(*w.in_process, hc);
    REQUIRE(s);
    const ContentHash lc_hash = w.body_hash(kLc, home_tile());

    BatchRequest big;
    big.rid = w.release.rid;
    for (int i = 0; i < 300; ++i) big.items.push_back(item(kLc, home_tile(), lc_hash));   // every item carries an ETag
    BatchRequest unsplit = big;
    unsplit.items.resize(150);   // within the 256 cap, but 150 * 101 bytes is far over the target limit
    CHECK(batch_target("", unsplit).size() > kMaxBatchTargetLength);
    httplib::Client c("127.0.0.1", (*s)->port());
    c.set_path_encode(false);
    const auto refused = c.Get(batch_target("", unsplit));
    REQUIRE(refused);
    CHECK(refused->status != 200);   // the 414 the split exists for

    const auto parts = split_batch_request("", big, 256);
    CHECK(parts.size() > 1);
    std::size_t tiles = 0;
    for (const auto& part : parts) {
        CHECK(part.items.size() <= 256);
        CHECK(batch_target("", part).size() <= kMaxBatchTargetLength);
        const Answer a = fetch_batch(**s, "", part);
        REQUIRE(a.status == 200);
        for (const auto& r : a.results) {
            CHECK(r.state == BatchState::NotModified);
            ++tiles;
        }
    }
    CHECK(tiles == 300);
    // the key cap alone, no ETags: 40 short items under a cap of 16 -> 3 parts, order kept
    BatchRequest keys;
    keys.rid = w.release.rid;
    for (int i = 0; i < 40; ++i) keys.items.push_back(item(kLc, home_tile(i % 3, 0)));
    const auto kp = split_batch_request("", keys, 16);
    REQUIRE(kp.size() == 3);
    CHECK(kp[0].items.size() == 16);
    CHECK(kp[2].items.size() == 8);
    std::vector<BatchItem> joined;
    for (const auto& p : kp) joined.insert(joined.end(), p.items.begin(), p.items.end());
    CHECK(joined == keys.items);
    CHECK(split_batch_request("", BatchRequest{w.release.rid, {}}, 4).empty());
}

TEST_CASE("batch: never_derive reaches every item and a NotBaked item round-trips", "[http][batch][never_derive]") {
    struct Recording final : ITransport {
        Response send(const Request& request) override {
            const auto& t = std::get<TileRequest>(request);
            if (t.never_derive) ++flagged;
            TileResponse r;
            r.meta.status = Status::NotBaked;
            r.meta.message = "not baked";
            return r;
        }
        int flagged = 0;
    } transport;
    BatchRequest req;
    req.rid = ReleaseId{};
    req.never_derive = true;
    req.items = {BatchItem{"g2m.roads.geom", TileKey{geo::UtmZone{32, geo::Hemisphere::North}, 2, 350, 5450}, std::nullopt},
                 BatchItem{"g2m.roads.geom", TileKey{geo::UtmZone{32, geo::Hemisphere::North}, 2, 351, 5450}, std::nullopt}};
    auto out = run_tile_batch(transport, req, 16);
    REQUIRE(out);
    CHECK(transport.flagged == 2);
    for (const BatchResult& r : *out) CHECK(r.state == BatchState::NotBaked);
    const Message m = encode_batch_response(*out);
    auto back = decode_batch_response(req, m);
    REQUIRE(back);
    for (const BatchResult& r : *back) {
        CHECK(r.state == BatchState::NotBaked);
        CHECK(r.meta.status == Status::NotBaked);
    }
    CHECK(batch_request_headers(req) == std::vector<Header>{{"G2M-Derive", "never"}});
    for (const BatchRequest& part : split_batch_request("", req, 1)) CHECK(part.never_derive); // a split keeps the flag
    req.never_derive = false;
    CHECK(batch_request_headers(req).empty());
}
