#include "g2m/server/credits.h"

#include "../layer/strict_json.h"

#include "g2m/core/hash.h"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <set>

namespace g2m {
namespace {

using json = nlohmann::json;
using ojson = nlohmann::ordered_json;
using strict::Reader;

bool optional_text(Reader& rd, const json& o, const std::string& path, const char* key, std::string& out) {
    if (!o.contains(key)) return true;
    return rd.text(o, path, key, out);
}

bool printable_text(const std::string& s, std::size_t max) {
    if (s.size() > max) return false;
    return std::none_of(s.begin(), s.end(), [](unsigned char c) { return c < 0x20 || c == 0x7f; });
}

} // namespace

const CreditEntry* CreditsCatalogue::find(const std::string& source_id) const {
    for (const auto& e : entries)
        if (e.source_id == source_id) return &e;
    return nullptr;
}

Result<CreditsCatalogue> load_credits(std::span<const std::byte> bytes) {
    const char* b = reinterpret_cast<const char*>(bytes.data());
    const json j = json::parse(b, b + bytes.size(), nullptr, false);
    if (j.is_discarded()) return make_error(ErrorCode::Malformed, "credits: not valid JSON");
    Reader rd;
    const auto fail = [&]() { return make_error(ErrorCode::InvalidArgument, "credits: " + rd.err); };
    if (!rd.keys(j, "root", {"format", "note", "entries"})) return fail();
    std::string format;
    if (!rd.text(j, "root", "format", format)) return fail();
    if (format != kCreditsFormat) return make_error(ErrorCode::Unsupported, "credits: format '" + format + "'");
    const auto* arr = rd.field(j, "root", "entries");
    if (!arr) return fail();
    if (!arr->is_array() || arr->empty() || arr->size() > 64) { rd.fail("entries must be an array of 1..64 entries"); return fail(); }
    CreditsCatalogue out;
    std::set<std::string> ids;
    for (std::size_t i = 0; i < arr->size(); ++i) {
        const auto& e = (*arr)[i];
        const std::string path = "entries[" + std::to_string(i) + "]";
        CreditEntry c;
        if (!rd.object(e, path) ||
            !rd.keys(e, path, {"source_id", "layers", "name", "licence", "licence_url", "licence_statement", "notice", "notice_when_modified",
                               "citation", "cited_from", "also_stated_at", "retrieved", "catalogue", "credits_screen_note"}) ||
            !rd.text(e, path, "source_id", c.source_id) || !rd.text(e, path, "name", c.name) || !rd.text(e, path, "licence", c.licence) ||
            !rd.text(e, path, "licence_url", c.licence_url) || !rd.text(e, path, "notice", c.notice) ||
            !rd.text(e, path, "cited_from", c.cited_from) || !rd.text(e, path, "retrieved", c.retrieved) ||
            !optional_text(rd, e, path, "licence_statement", c.licence_statement) ||
            !optional_text(rd, e, path, "notice_when_modified", c.notice_when_modified) ||
            !optional_text(rd, e, path, "citation", c.citation) || !optional_text(rd, e, path, "credits_screen_note", c.credits_screen_note) || !optional_text(rd, e, path, "also_stated_at", c.also_stated_at))
            return fail();
        if (c.source_id.empty() || c.source_id.size() > 64 || !ids.insert(c.source_id).second) { rd.fail(path + ": empty, too long or duplicate source_id"); return fail(); }
        for (const std::string* t : {&c.name, &c.licence, &c.licence_url, &c.licence_statement, &c.notice, &c.notice_when_modified, &c.citation,
                                     &c.cited_from, &c.also_stated_at, &c.credits_screen_note})
            if (!printable_text(*t, 2000)) { rd.fail(path + ": a text is too long or has control characters"); return fail(); }
        if (c.notice.empty() || c.cited_from.empty() || c.licence_url.rfind("https://", 0) != 0) { rd.fail(path + ": notice, cited_from and an https licence_url are required"); return fail(); }
        if (c.retrieved.size() != 10 || c.retrieved[4] != '-' || c.retrieved[7] != '-') { rd.fail(path + ".retrieved must be YYYY-MM-DD"); return fail(); }
        const auto* layers = rd.field(e, path, "layers");
        if (!layers) return fail();
        if (!layers->is_array() || layers->empty() || layers->size() > 16) { rd.fail(path + ".layers must be an array of 1..16 layer names"); return fail(); }
        for (const auto& l : *layers) {
            if (!l.is_string() || l.get<std::string>().empty()) { rd.fail(path + ".layers has a non-string entry"); return fail(); }
            c.layers.push_back(l.get<std::string>());
        }
        if (e.contains("catalogue")) {
            const auto& cat = e["catalogue"];
            const std::string cp = path + ".catalogue";
            if (!rd.object(cat, cp) || !rd.keys(cat, cp, {"url", "note"}) || !rd.text(cat, cp, "url", c.catalogue_url) ||
                !rd.text(cat, cp, "note", c.catalogue_note))
                return fail();
            if (c.catalogue_url.rfind("https://", 0) != 0) { rd.fail(cp + ".url must be https"); return fail(); }
        }
        out.entries.push_back(std::move(c));
    }
    std::sort(out.entries.begin(), out.entries.end(), [](const auto& a, const auto& b) { return a.source_id < b.source_id; });
    return out;
}

Result<std::string> CreditsService::credits_json(const CreditsQuery& query) const {
    // The distinct source ids behind the asked served tiles.
    std::set<std::string> served;
    if (query.key && query.layer.empty()) return make_error(ErrorCode::InvalidArgument, "credits: a key needs a layer");
    if (query.key) {
        auto rec = store_.find_served(world_, query.layer, query.key->packed());
        if (!rec) return rec.error();
        if (*rec) served.insert((*rec)->sources.begin(), (*rec)->sources.end());
    } else if (!query.layer.empty()) {
        auto src = store_.served_sources(world_, query.layer, {});
        if (!src) return src.error();
        served.insert(src->begin(), src->end());
    } else {
        auto all = store_.list_served(world_);
        if (!all) return all.error();
        for (const auto& r : *all) served.insert(r.sources.begin(), r.sources.end());
    }

    ojson sources = ojson::array();
    for (const auto& id : served) {
        ojson o = ojson::object();
        o["source_id"] = id;
        const CreditEntry* c = catalogue_.find(id);
        if (!c) {
            o["no_text"] = true;   // served data of a source the catalogue does not know: shown by id, never dropped
            sources.push_back(std::move(o));
            continue;
        }
        o["name"] = c->name;
        if (query.key) {   // the per-tile credit: the short form only
            o["notice"] = c->notice;
            o["licence_url"] = c->licence_url;
            sources.push_back(std::move(o));
            continue;
        }
        o["layers"] = c->layers;
        o["licence"] = c->licence;
        o["licence_url"] = c->licence_url;
        if (!c->licence_statement.empty()) o["licence_statement"] = c->licence_statement;
        o["notice"] = c->notice;
        if (!c->notice_when_modified.empty()) o["notice_when_modified"] = c->notice_when_modified;
        if (!c->citation.empty()) o["citation"] = c->citation;
        o["cited_from"] = c->cited_from;
        o["retrieved"] = c->retrieved;
        if (!c->credits_screen_note.empty()) o["credits_screen_note"] = c->credits_screen_note;
        if (!c->catalogue_url.empty()) {
            ojson cat = ojson::object();
            cat["url"] = c->catalogue_url;
            cat["note"] = c->catalogue_note;
            // The attribution.json this world fetched (the latest fetch of that URL by this source): an origin blob.
            auto fetched = store_.latest_fetch(id, c->catalogue_url);
            if (!fetched) return fetched.error();
            ojson list = ojson::array();
            if (*fetched) {
                auto blob = store_.get_origin(**fetched);
                if (!blob) return blob.error();
                if (blob->has_value()) {
                    cat["sha256"] = to_hex(std::span<const std::uint8_t>((**fetched).data(), (**fetched).size()));
                    const char* b = reinterpret_cast<const char*>((**blob).data());
                    const json parsed = json::parse(b, b + (**blob).size(), nullptr, false);
                    if (parsed.is_array()) {
                        std::vector<json> items;
                        for (const auto& it : parsed)
                            if (it.is_object() && it.contains("source") && it["source"].is_string()) items.push_back(it);
                        std::sort(items.begin(), items.end(), [](const json& a, const json& b2) { return a["source"].get<std::string>() < b2["source"].get<std::string>(); });
                        for (const auto& it : items) {
                            ojson s = ojson::object();
                            for (const char* k : {"source", "name", "producer", "license", "website", "license_pdf", "resolution", "access_year"})
                                if (it.contains(k)) s[k] = it[k];
                            list.push_back(std::move(s));
                        }
                    }
                }
            }
            cat["count"] = list.size();
            cat["sources"] = std::move(list);
            o["catalogue"] = std::move(cat);
        }
        sources.push_back(std::move(o));
    }

    ojson doc = ojson::object();
    doc["format"] = kCreditsResultFormat;
    auto wid = store_.get_world(world_);
    if (!wid) return wid.error();
    if (!*wid || !(*wid)->world_id) return make_error(ErrorCode::InvalidArgument, "credits: the world is not sealed");
    const auto& wh = *(*wid)->world_id;
    doc["world_id"] = to_hex(std::span<const std::uint8_t>(wh.data(), wh.size()));
    doc["layer"] = query.layer;
    doc["key"] = query.key ? ojson(to_string(*query.key)) : ojson(nullptr);
    doc["sources"] = std::move(sources);
    return doc.dump();
}

} // namespace g2m
