#include "g2m/server/acquisition_config.h"

#include "../layer/strict_json.h"

#include <algorithm>
#include <nlohmann/json.hpp>
#include <set>

namespace g2m {
namespace {
using json = nlohmann::json;
using strict::Reader;

constexpr std::int64_t kTiB = std::int64_t{1} << 40;
constexpr std::int64_t kPiB = std::int64_t{1} << 50;

bool printable_ascii(const std::string& s) {
    return std::all_of(s.begin(), s.end(), [](unsigned char c) { return c >= 0x20 && c <= 0x7e; });
}

bool read_source_limits(Reader& rd, const json& o, const std::string& path, SourceLimits& out) {
    return rd.keys(o, path, {"max_concurrent_requests_per_host", "max_requests_per_second_per_host",
                             "max_bytes_per_hour_per_source", "max_bytes_per_day_per_source", "range_merge_gap_bytes",
                             "max_range_bytes", "max_file_bytes", "request_timeout_s", "retry_max_attempts",
                             "retry_base_s", "retry_max_s", "circuit_open_after_failures", "circuit_open_s",
                             "directory_cache_bytes", "prefetch_radius_m", "import_peak_rss_warn_bytes", "import_rss_budget_bytes",
                             "index_disk_budget_bytes", "index_spill_buffer_bytes", "index_node_cache_bytes", "index_sort_chunk_bytes",
                             "background_build"}) &&
           rd.integer(o, path, "max_concurrent_requests_per_host", 1, 64, out.max_concurrent_requests_per_host) &&
           rd.integer(o, path, "max_requests_per_second_per_host", 1, 1000, out.max_requests_per_second_per_host) &&
           rd.integer64(o, path, "max_bytes_per_hour_per_source", 1, kPiB, out.max_bytes_per_hour_per_source) &&
           rd.integer64(o, path, "max_bytes_per_day_per_source", 1, kPiB, out.max_bytes_per_day_per_source) &&
           rd.integer64(o, path, "range_merge_gap_bytes", 0, 64 << 20, out.range_merge_gap_bytes) &&
           rd.integer64(o, path, "max_range_bytes", 1, std::int64_t{1} << 30, out.max_range_bytes) &&
           rd.integer64(o, path, "max_file_bytes", 1, kTiB, out.max_file_bytes) &&
           rd.integer(o, path, "request_timeout_s", 1, 86400, out.request_timeout_s) &&
           rd.integer(o, path, "retry_max_attempts", 1, 20, out.retry_max_attempts) &&
           rd.integer(o, path, "retry_base_s", 0, 3600, out.retry_base_s) &&
           rd.integer(o, path, "retry_max_s", 0, 86400, out.retry_max_s) &&
           rd.integer(o, path, "circuit_open_after_failures", 1, 1000, out.circuit_open_after_failures) &&
           rd.integer(o, path, "circuit_open_s", 1, 86400, out.circuit_open_s) &&
           rd.integer64(o, path, "directory_cache_bytes", 0, kTiB, out.directory_cache_bytes) &&
           rd.integer(o, path, "prefetch_radius_m", 0, 200000, out.prefetch_radius_m) &&
           rd.integer64(o, path, "import_peak_rss_warn_bytes", 0, kTiB, out.import_peak_rss_warn_bytes) &&
           rd.integer64(o, path, "import_rss_budget_bytes", 0, kTiB, out.import_rss_budget_bytes) &&
           rd.integer64(o, path, "index_disk_budget_bytes", 0, kPiB, out.index_disk_budget_bytes) &&
           rd.integer64(o, path, "index_spill_buffer_bytes", 0, kTiB, out.index_spill_buffer_bytes) &&
           rd.integer64(o, path, "index_node_cache_bytes", 0, kTiB, out.index_node_cache_bytes) &&
           rd.integer64(o, path, "index_sort_chunk_bytes", 0, kTiB, out.index_sort_chunk_bytes) &&
           rd.integer(o, path, "background_build", 0, 1, out.background_build);
}

bool check_source_limits(Reader& rd, const std::string& path, const SourceLimits& s) {
    if (s.max_bytes_per_day_per_source < s.max_bytes_per_hour_per_source)
        return rd.fail(path + ": max_bytes_per_day_per_source is below max_bytes_per_hour_per_source");
    if (s.retry_max_s < s.retry_base_s) return rd.fail(path + ": retry_max_s is below retry_base_s");
    return true;
}

// A source in sources.json is fetched from the open internet: https only (verification is always on). Plain http is
// accepted by the fetcher for local fixture servers, never by the data file.
bool valid_url(const std::string& u) {
    const bool scheme = u.rfind("https://", 0) == 0;
    return scheme && u.size() > 8 && u.size() <= 512 && printable_ascii(u) && u.find(' ') == std::string::npos;
}

json parse_or_discard(std::span<const std::byte> bytes) {
    const char* begin = reinterpret_cast<const char*>(bytes.data());
    return json::parse(begin, begin + bytes.size(), nullptr, /*allow_exceptions=*/false);
}
} // namespace

const SourceLimits& AcquisitionLimits::for_source(const std::string& id) const {
    const auto it = sources.find(id);
    return it == sources.end() ? defaults : it->second;
}

std::string AcquisitionLimits::user_agent_header() const {
    return user_agent_contact.empty() ? user_agent : user_agent + " (+" + user_agent_contact + ")";
}

Result<AcquisitionLimits> load_acquisition_limits(std::span<const std::byte> base,
                                                  std::optional<std::span<const std::byte>> overlay) {
    json j = parse_or_discard(base);
    if (j.is_discarded()) return make_error(ErrorCode::Malformed, "acquisition limits: not valid JSON");
    if (overlay) {
        const json o = parse_or_discard(*overlay);
        if (o.is_discarded()) return make_error(ErrorCode::Malformed, "acquisition limits: overlay is not valid JSON");
        if (!o.is_object()) return make_error(ErrorCode::InvalidArgument, "acquisition limits: overlay must be an object");
        j.merge_patch(o);
    }
    Reader rd;
    const auto fail = [&]() { return make_error(ErrorCode::InvalidArgument, "acquisition limits: " + rd.err); };
    if (!rd.keys(j, "root", {"format", "source", "global", "defaults", "sources", "pmtiles"})) return fail();
    std::string format;
    if (!rd.text(j, "root", "format", format)) return fail();
    if (format != "g2m.acquisition_limits/1")
        return make_error(ErrorCode::Unsupported, "acquisition limits: format '" + format + "'");

    AcquisitionLimits out;
    {
        const auto* g = rd.field(j, "root", "global");
        std::string policy;
        if (!g || !rd.keys(*g, "global", {"origin_store_cap_bytes", "origin_inline_max_bytes", "acquisition_queue_max", "tile_batch_max_keys", "tile_batch_max_response_bytes", "on_remote_changed", "user_agent", "user_agent_contact", "tls_ca_bundle_path"}) ||
            !rd.integer64(*g, "global", "origin_store_cap_bytes", 0, kPiB, out.origin_store_cap_bytes) ||
            !rd.integer(*g, "global", "origin_inline_max_bytes", 0, 1 << 20, out.origin_inline_max_bytes) ||
            !rd.integer(*g, "global", "acquisition_queue_max", 1, 1000000, out.acquisition_queue_max) ||
            !rd.integer(*g, "global", "tile_batch_max_keys", 1, 4096, out.tile_batch_max_keys) ||
            !rd.integer(*g, "global", "tile_batch_max_response_bytes", 1 << 20, 1 << 30, out.tile_batch_max_response_bytes) ||
            !rd.text(*g, "global", "on_remote_changed", policy) || !rd.text(*g, "global", "user_agent", out.user_agent) ||
            !rd.text(*g, "global", "user_agent_contact", out.user_agent_contact) ||
            !rd.text(*g, "global", "tls_ca_bundle_path", out.tls_ca_bundle_path)) return fail();
        if (policy != "freeze") { rd.fail("global.on_remote_changed must be \"freeze\""); return fail(); }
        out.on_remote_changed = OnRemoteChanged::Freeze;
        if (out.user_agent.empty() || out.user_agent.size() > 120 || !printable_ascii(out.user_agent)) {
            rd.fail("global.user_agent must be 1..120 printable ASCII characters"); return fail();
        }
        if (out.tls_ca_bundle_path.size() > 400 || !printable_ascii(out.tls_ca_bundle_path)) {
            rd.fail("global.tls_ca_bundle_path must be at most 400 printable ASCII characters"); return fail();
        }
        if (out.user_agent_contact.size() > 200 || !printable_ascii(out.user_agent_contact)) {
            rd.fail("global.user_agent_contact must be at most 200 printable ASCII characters"); return fail();
        }
    }
    const auto* defaults = rd.field(j, "root", "defaults");
    if (!defaults || !read_source_limits(rd, *defaults, "defaults", out.defaults) || !check_source_limits(rd, "defaults", out.defaults)) return fail();
    {
        const auto* sources = rd.field(j, "root", "sources");
        if (!sources || !rd.object(*sources, "sources")) return fail();
        for (auto it = sources->begin(); it != sources->end(); ++it) {
            const std::string path = "sources." + it.key();
            if (it.key().empty() || it.key().size() > 64 || !printable_ascii(it.key())) { rd.fail("sources has an invalid id"); return fail(); }
            if (!rd.object(it.value(), path)) return fail();
            // Overrides: merge the source's block over the defaults, then validate the whole resolved block.
            json resolved = *defaults;
            resolved.merge_patch(it.value());
            SourceLimits s;
            if (!read_source_limits(rd, resolved, path, s) || !check_source_limits(rd, path, s)) return fail();
            out.sources.emplace(it.key(), s);
        }
    }
    {
        const auto* p = rd.field(j, "root", "pmtiles");
        if (!p || !rd.keys(*p, "pmtiles", {"max_archive_bytes", "max_root_bytes", "max_directory_bytes", "max_directory_entries", "max_leaf_directory_bytes", "max_tile_bytes", "max_leaf_depth"}) ||
            !rd.integer64(*p, "pmtiles", "max_archive_bytes", 127, 16 * kTiB, out.pmtiles.max_archive_bytes) ||
            !rd.integer(*p, "pmtiles", "max_root_bytes", 1, 16257, out.pmtiles.max_root_bytes) ||
            !rd.integer(*p, "pmtiles", "max_directory_bytes", 1, 1 << 30, out.pmtiles.max_directory_bytes) ||
            !rd.integer(*p, "pmtiles", "max_directory_entries", 1, 100000000, out.pmtiles.max_directory_entries) ||
            !rd.integer(*p, "pmtiles", "max_leaf_directory_bytes", 1, 1 << 30, out.pmtiles.max_leaf_directory_bytes) ||
            !rd.integer(*p, "pmtiles", "max_tile_bytes", 1, 1 << 30, out.pmtiles.max_tile_bytes) ||
            !rd.integer(*p, "pmtiles", "max_leaf_depth", 1, 8, out.pmtiles.max_leaf_depth)) return fail();
    }
    return out;
}

const AcquisitionSource* AcquisitionSources::find(const std::string& id) const {
    for (const auto& s : sources) if (s.id == id) return &s;
    return nullptr;
}

Result<AcquisitionSources> load_acquisition_sources(std::span<const std::byte> bytes) {
    const json j = parse_or_discard(bytes);
    if (j.is_discarded()) return make_error(ErrorCode::Malformed, "acquisition sources: not valid JSON");
    Reader rd;
    const auto fail = [&]() { return make_error(ErrorCode::InvalidArgument, "acquisition sources: " + rd.err); };
    if (!rd.keys(j, "root", {"format", "sources"})) return fail();
    std::string format;
    if (!rd.text(j, "root", "format", format)) return fail();
    if (format != "g2m.acquisition_sources/1")
        return make_error(ErrorCode::Unsupported, "acquisition sources: format '" + format + "'");
    const auto* arr = rd.field(j, "root", "sources");
    if (!arr) return fail();
    if (!arr->is_array() || arr->empty() || arr->size() > 32) { rd.fail("sources must be an array of 1..32 entries"); return fail(); }
    AcquisitionSources out;
    std::set<std::string> ids;
    for (std::size_t i = 0; i < arr->size(); ++i) {
        const auto& e = (*arr)[i];
        const std::string path = "sources[" + std::to_string(i) + "]";
        AcquisitionSource s;
        std::string kind;
        if (!rd.object(e, path) || !rd.text(e, path, "id", s.id) || !rd.text(e, path, "kind", kind)) return fail();
        if (s.id.empty() || s.id.size() > 64 || !printable_ascii(s.id) || !ids.insert(s.id).second) { rd.fail(path + ": empty, invalid or duplicate id"); return fail(); }
        if (kind == "pmtiles") {
            s.kind = AcquisitionSourceKind::Pmtiles;
            if (!rd.keys(e, path, {"id", "kind", "index_url", "attribution_url", "coverage", "max_zoom", "raw_layer"}) ||
                !rd.text(e, path, "index_url", s.index_url) || !rd.text(e, path, "attribution_url", s.attribution_url) ||
                !rd.text(e, path, "coverage", s.coverage) || !rd.integer(e, path, "max_zoom", 0, 22, s.max_zoom) ||
                !rd.text(e, path, "raw_layer", s.raw_layer)) return fail();
        } else if (kind == "osm_extract") {
            s.kind = AcquisitionSourceKind::OsmExtract;
            if (!rd.keys(e, path, {"id", "kind", "index_url", "coverage", "halo_m", "epoch_rule", "raw_layer"}) ||
                !rd.text(e, path, "index_url", s.index_url) || !rd.text(e, path, "coverage", s.coverage) ||
                !rd.integer(e, path, "halo_m", 0, 100000, s.halo_m) || !rd.text(e, path, "epoch_rule", s.epoch_rule) ||
                !rd.text(e, path, "raw_layer", s.raw_layer)) return fail();
            if (s.epoch_rule != "latest_january_first") { rd.fail(path + ".epoch_rule must be \"latest_january_first\""); return fail(); }
        } else if (kind == "cog_dem") {
            s.kind = AcquisitionSourceKind::CogDem;
            if (!rd.keys(e, path, {"id", "kind", "index_url", "coverage", "raw_layer", "fallback_for"}) ||
                !rd.text(e, path, "index_url", s.index_url) || !rd.text(e, path, "coverage", s.coverage) ||
                !rd.text(e, path, "raw_layer", s.raw_layer) || !rd.text(e, path, "fallback_for", s.fallback_for)) return fail();
            if (s.fallback_for.empty() || s.fallback_for == s.id) { rd.fail(path + ".fallback_for must name another source"); return fail(); }
        } else {
            rd.fail(path + ".kind must be \"pmtiles\", \"osm_extract\" or \"cog_dem\""); return fail();
        }
        if (!valid_url(s.index_url) || (!s.attribution_url.empty() && !valid_url(s.attribution_url))) { rd.fail(path + ": invalid URL"); return fail(); }
        if (s.coverage != "global") { rd.fail(path + ".coverage must be \"global\" in this format version"); return fail(); }
        if (s.raw_layer.empty() || s.raw_layer.size() > 64 || !printable_ascii(s.raw_layer)) { rd.fail(path + ".raw_layer is invalid"); return fail(); }
        out.sources.push_back(std::move(s));
    }
    for (const auto& s : out.sources)
        if (!s.fallback_for.empty() && ids.count(s.fallback_for) == 0) {
            rd.fail("source '" + s.id + "': fallback_for names an unknown source '" + s.fallback_for + "'");
            return fail();
        }
    std::sort(out.sources.begin(), out.sources.end(), [](const auto& a, const auto& b) { return a.id < b.id; });
    return out;
}

} // namespace g2m
