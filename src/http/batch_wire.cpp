#include "g2m/http/batch_wire.h"

#include "g2m/layer/layer_id.h"

#include <nlohmann/json.hpp>

#include <algorithm>

namespace g2m::http {
namespace {

using ojson = nlohmann::ordered_json;

const char* state_name(BatchState s) {
    switch (s) {
    case BatchState::Data: return "data";
    case BatchState::NotModified: return "not_modified";
    case BatchState::Tombstone: return "tombstone";
    case BatchState::Pending: return "pending";
    case BatchState::Error: return "error";
    case BatchState::NotBaked: return "not_baked";
    }
    return "error";
}

std::optional<BatchState> state_from(const std::string& s) {
    for (BatchState b : {BatchState::Data, BatchState::NotModified, BatchState::Tombstone, BatchState::Pending, BatchState::Error, BatchState::NotBaked})
        if (s == state_name(b)) return b;
    return std::nullopt;
}

void add(std::vector<Header>& h, std::string n, std::string v) { h.push_back(Header{std::move(n), std::move(v)}); }

std::optional<ContentHash> canonical_hash(std::string_view hex) {
    if (hex.size() != 64) return std::nullopt;
    auto h = content_hash_from_hex(hex);
    if (!h || to_hex(*h) != hex) return std::nullopt;
    return h;
}

} // namespace

bool is_batch_target(std::string_view base_path, std::string_view target) {
    const std::string prefix = std::string(base_path) + std::string(kApiPath) + "/releases/";
    if (!target.starts_with(prefix) || target.size() < prefix.size() + 64) return false;
    std::string_view rest = target.substr(prefix.size() + 64);
    if (!rest.starts_with("/batch")) return false;
    rest.remove_prefix(6);
    return rest.empty() || rest.front() == '?';
}

std::string batch_target(std::string_view base_path, const BatchRequest& request) {
    std::string t = std::string(base_path) + std::string(kApiPath) + "/releases/" + to_hex(request.rid) + "/batch";
    char sep = '?';
    for (const BatchItem& it : request.items) {
        t += sep;
        sep = '&';
        t += "t=" + it.layer + "/" + to_string(it.key);
        if (it.if_none_match) t += "@" + to_hex(*it.if_none_match);
    }
    return t;
}

std::vector<Header> batch_request_headers(const BatchRequest& request) {
    std::vector<Header> h;
    if (request.never_derive) add(h, std::string(kHeaderDerive), std::string(kDeriveNever));
    return h;
}

std::vector<BatchRequest> split_batch_request(std::string_view base_path, const BatchRequest& request, std::size_t max_keys) {
    std::vector<BatchRequest> parts;
    if (max_keys == 0) max_keys = 1;
    const std::size_t fixed = batch_target(base_path, BatchRequest{request.rid, {}}).size();
    std::size_t length = 0;
    for (const BatchItem& it : request.items) {
        // "?" or "&", "t=", layer, "/", tile key, and "@" + 64 hex with an ETag: exactly what batch_target appends
        const std::size_t item_len = 3 + it.layer.size() + 1 + to_string(it.key).size() + (it.if_none_match ? 65 : 0);
        if (parts.empty() || parts.back().items.size() >= max_keys || fixed + length + item_len > kMaxBatchTargetLength) {
            parts.push_back(BatchRequest{request.rid, {}, request.never_derive});
            length = 0;
        }
        parts.back().items.push_back(it);
        length += item_len;
    }
    return parts;
}

Result<BatchRequest> parse_batch_target(std::string_view base_path, std::string_view method, std::string_view target,
                                        std::size_t max_keys) {
    const auto bad = [](std::string why) { return make_error(ErrorCode::Malformed, "tile batch: " + std::move(why)); };
    if (method != "GET" && method != "HEAD") return make_error(ErrorCode::Unsupported, "only GET and HEAD are served");
    if (target.size() > kMaxBatchTargetLength) return bad("request target too long");
    if (!is_batch_target(base_path, target)) return bad("not a batch target");
    const std::string prefix = std::string(base_path) + std::string(kApiPath) + "/releases/";
    BatchRequest out;
    const auto rid = canonical_hash(target.substr(prefix.size(), 64));
    if (!rid) return bad("not a canonical release id");
    out.rid = *rid;
    std::string_view q = target.substr(prefix.size() + 64 + 6);
    if (q.empty()) return bad("no keys");
    q.remove_prefix(1);   // '?'
    std::size_t pos = 0;
    while (true) {
        const std::size_t amp = q.find('&', pos);
        const std::string_view param = q.substr(pos, amp == std::string_view::npos ? std::string_view::npos : amp - pos);
        if (!param.starts_with("t=")) return bad("only repeated t=<layer>/<tile>[@<etag>] parameters are accepted");
        if (out.items.size() >= max_keys)
            return bad("more than " + std::to_string(max_keys) + " keys (limits.json global.tile_batch_max_keys)");
        std::string_view v = param.substr(2);
        BatchItem it;
        const std::size_t at = v.find('@');
        if (at != std::string_view::npos) {
            const auto h = canonical_hash(v.substr(at + 1));
            if (!h) return bad("a bad etag (expected 64 lower-case hex)");
            it.if_none_match = *h;
            v = v.substr(0, at);
        }
        const std::size_t slash = v.find('/');
        if (slash == std::string_view::npos) return bad("an item is <layer>/<utm>/<level>/<x>/<y>");
        it.layer = std::string(v.substr(0, slash));
        if (!is_valid_layer_name(it.layer)) return bad("not a layer name");
        const std::string_view tile = v.substr(slash + 1);
        const auto key = parse_tile_path(tile);
        if (!key || to_string(*key) != tile) return bad("not a canonical tile path");
        it.key = *key;
        out.items.push_back(std::move(it));
        if (amp == std::string_view::npos) break;
        pos = amp + 1;
    }
    return out;
}

Message encode_batch_response(const std::vector<BatchResult>& results) {
    ojson items = ojson::array();
    std::vector<std::uint8_t> bodies;
    std::size_t i = 0;
    for (const BatchResult& r : results) {
        ojson o = ojson::object();
        o["i"] = i++;
        o["layer"] = r.layer;
        o["key"] = to_string(r.key);
        o["state"] = state_name(r.state);
        if (r.meta.etag) o["etag"] = to_hex(*r.meta.etag);
        if (r.state == BatchState::Data) {
            o["offset"] = bodies.size();
            o["size"] = r.container.size();
            bodies.insert(bodies.end(), r.container.begin(), r.container.end());
        }
        if (r.state == BatchState::Pending) {
            if (r.meta.retry_after_s > 0) o["retry_after_s"] = r.meta.retry_after_s;
            if (r.meta.degraded) o["degraded"] = true;
        }
        if (r.state == BatchState::Error) {
            o["http_status"] = static_cast<int>(r.meta.status);
            if (r.meta.newest_rid) o["newest_rid"] = to_hex(*r.meta.newest_rid);
        }
        if (!r.meta.message.empty()) o["message"] = r.meta.message;
        items.push_back(std::move(o));
    }
    ojson doc = ojson::object();
    doc["format"] = kBatchResultFormat;
    doc["items"] = std::move(items);
    const std::string header = doc.dump();
    Message m;
    m.status = 200;
    add(m.headers, "Cache-Control", "no-store");
    add(m.headers, "Content-Type", std::string(kTypeTileBatch));
    const std::uint32_t n = static_cast<std::uint32_t>(header.size());
    for (int b = 0; b < 4; ++b) m.body.push_back(static_cast<std::uint8_t>(n >> (8 * b)));
    m.body.insert(m.body.end(), header.begin(), header.end());
    m.body.insert(m.body.end(), bodies.begin(), bodies.end());
    return m;
}

Result<std::vector<BatchResult>> decode_batch_response(const BatchRequest& request, const Message& message) {
    const auto bad = [](std::string why) { return make_error(ErrorCode::Malformed, "tile batch answer: " + std::move(why)); };
    if (message.status != 200) return bad("HTTP status " + std::to_string(message.status));
    if (message.body.size() < 4) return bad("too short");
    std::uint32_t n = 0;
    for (int b = 0; b < 4; ++b) n |= static_cast<std::uint32_t>(message.body[static_cast<std::size_t>(b)]) << (8 * b);
    if (n > message.body.size() - 4) return bad("header length beyond the body");
    const char* h = reinterpret_cast<const char*>(message.body.data()) + 4;
    const nlohmann::json doc = nlohmann::json::parse(h, h + n, nullptr, false);
    if (!doc.is_object() || doc.value("format", "") != kBatchResultFormat || !doc.contains("items") || !doc["items"].is_array())
        return bad("not a g2m.tile_batch_result/1 header");
    const auto& arr = doc["items"];
    if (arr.size() != request.items.size()) return bad("item count differs from the request");
    const std::size_t area = 4 + n;
    std::vector<BatchResult> out;
    for (std::size_t i = 0; i < arr.size(); ++i) {
        const auto& o = arr[i];
        if (!o.is_object() || o.value("i", std::uint64_t{~0ull}) != i || o.value("layer", "") != request.items[i].layer ||
            o.value("key", "") != to_string(request.items[i].key))
            return bad("item " + std::to_string(i) + " does not answer the request item");
        BatchResult r;
        r.layer = request.items[i].layer;
        r.key = request.items[i].key;
        const auto st = state_from(o.value("state", ""));
        if (!st) return bad("unknown state");
        r.state = *st;
        if (o.contains("etag")) {
            auto e = canonical_hash(o["etag"].is_string() ? o["etag"].get<std::string>() : "");
            if (!e) return bad("bad etag");
            r.meta.etag = *e;
        }
        r.meta.message = o.value("message", "");
        switch (r.state) {
        case BatchState::Data: {
            r.meta.status = Status::Ok;
            const std::uint64_t off = o.value("offset", std::uint64_t{~0ull}), size = o.value("size", std::uint64_t{~0ull});
            if (off > message.body.size() - area || size > message.body.size() - area - off) return bad("a body beyond the answer");
            const auto begin = message.body.begin() + static_cast<std::ptrdiff_t>(area + off);
            r.container.assign(begin, begin + static_cast<std::ptrdiff_t>(size));
            break;
        }
        case BatchState::NotModified: r.meta.status = Status::NotModified; break;
        case BatchState::Tombstone: r.meta.status = Status::NotFound; break;
        case BatchState::NotBaked: r.meta.status = Status::NotBaked; break;
        case BatchState::Pending:
            r.meta.status = Status::Unavailable;
            r.meta.retry_after_s = o.value("retry_after_s", 0u);
            r.meta.degraded = o.value("degraded", false);
            break;
        case BatchState::Error: {
            const int s = o.value("http_status", 500);
            r.meta.status = s == 400 ? Status::BadRequest : s == 410 ? Status::Gone : Status::Internal;
            if (o.contains("newest_rid") && o["newest_rid"].is_string()) r.meta.newest_rid = canonical_hash(o["newest_rid"].get<std::string>());
            break;
        }
        }
        out.push_back(std::move(r));
    }
    return out;
}

} // namespace g2m::http
