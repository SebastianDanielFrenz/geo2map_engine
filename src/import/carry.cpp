// src/import/carry.cpp - see g2m/import/carry.h.

#include "g2m/import/carry.h"

#include "g2m/import/bake.h"
#include "g2m/layer/layer_id.h"
#include "g2m/layer/derive_terrain.h"
#include "g2m/layer/terrain_layers.h"
#include "g2m/server/tile_store.h"

#include <algorithm>
#include <array>
#include <map>
#include <optional>
#include <string_view>
#include <utility>

namespace g2m::import {
namespace {

// The carry-eligible layers, in dependency order. A layer qualifies only when its derived bytes and its header
// input list are a pure function of (a) its own config and (b) the first-stage inputs deriver.inputs_for()
// names: a single discovery stage, no additional_inputs_for, no rejected-input handling. g2m.roads.graph/geom
// (additional and dynamic inputs recorded in the header), carved/class (read roads.geom) and the opt-in layers are
// NOT on the list: carrying them would need the discovery rerun, so they are derived fresh.
constexpr std::array<std::string_view, 2> kEligible = {kElevBaseLayer, kTerrainHeightLayer};

const IDeriver* eligible_deriver(std::string_view layer, const ElevBaseDeriver& elev, const TerrainHeightDeriver& height) {
    if (layer == kElevBaseLayer) return &elev;
    if (layer == kTerrainHeightLayer) return &height;
    return nullptr;
}

struct InputState {
    enum Kind { Absent, Present, Unknown } kind = Absent;
    ContentHash hash{};
};

} // namespace

Result<CarryReport> carry_layers(TileStore& sources, TileStore& derived, const std::string& source_scope,
                                 const ReleaseManifest& old_manifest, const CarryOptions& options) {
    if (options.release_layers.empty()) {
        return make_error(ErrorCode::InvalidArgument, "carry: options.release_layers is empty");
    }
    Result<ReleaseManifest> target_r = detail::target_manifest(sources, source_scope, options.release_layers, options.lane_surfaces);
    if (!target_r) return target_r.error();
    const ReleaseManifest target = std::move(target_r).value();

    CarryReport report;
    report.old_rid_hex = to_hex(old_manifest.rid);
    report.new_rid_hex = to_hex(target.rid);
    report.dry_run = options.dry_run;
    // A name must be a valid layer name; an ineligible but valid one is NOT an error here: it is reported below as a skipped
    // layer ("not carry-eligible"), so a caller can pass any layer list and read the reasons.
    for (const std::string& name : options.carry_layers) {
        if (!is_valid_layer_name(name)) {
            return make_error(ErrorCode::InvalidArgument, "carry: invalid layer name '" + name + "'");
        }
    }

    const ElevBaseDeriver elev_deriver;
    const TerrainHeightDeriver height_deriver;
    // Rows planned in this call: (layer, key) -> body hash, so a layer's inputs may be the rows just planned.
    std::map<std::pair<std::string, TileKey>, ContentHash> planned;
    std::vector<CarryRow> rows;

    // Process the requested layers in dependency order; unknown (ineligible) ones last, each reported as skipped.
    std::vector<std::string> order;
    for (std::string_view e : kEligible)
        if (std::find(options.carry_layers.begin(), options.carry_layers.end(), std::string(e)) != options.carry_layers.end())
            order.emplace_back(e);
    for (const std::string& name : options.carry_layers)
        if (std::find(order.begin(), order.end(), name) == order.end()) order.push_back(name);

    for (const std::string& layer : order) {
        CarryLayerReport lr;
        lr.layer = layer;
        report.layers.push_back(lr);
        CarryLayerReport& out = report.layers.back();

        const IDeriver* deriver = eligible_deriver(layer, elev_deriver, height_deriver);
        if (deriver == nullptr) {
            out.layer_skipped = "layer is not carry-eligible (additional inputs or a roads dependency): derive it fresh";
            continue;
        }
        if (report.old_rid_hex == report.new_rid_hex) {
            out.layer_skipped = "old and target release ids are equal: nothing to carry";
            continue;
        }
        const ReleaseLayer* old_rl = old_manifest.find_layer(layer);
        const ReleaseLayer* new_rl = target.find_layer(layer);
        if (old_rl == nullptr) {
            out.layer_skipped = "the old manifest has no such layer";
            continue;
        }
        if (new_rl == nullptr) {
            out.layer_skipped = "the target release has no such layer";
            continue;
        }
        if (old_rl->desc.id.version != new_rl->desc.id.version) {
            out.layer_skipped = "layer version differs";
            continue;
        }
        if (old_rl->config_hash != new_rl->config_hash) {
            out.layer_skipped = "config hash differs";
            continue;
        }

        Result<std::vector<TileHeaderEntry>> headers = derived.headers(report.old_rid_hex, layer);
        if (!headers) return headers.error();
        out.rows_old = headers->size();
        // Ascending level, then key: a pyramid level's children are planned before it.
        std::sort(headers->begin(), headers->end(), [](const TileHeaderEntry& a, const TileHeaderEntry& b) {
            if (a.key.level != b.key.level) return a.key.level < b.key.level;
            return a.key < b.key;
        });

        const auto input_state = [&](const InputTileRef& ref) -> Result<InputState> {
            InputState s;
            if (ref.layer.starts_with("g2m.src.")) {
                auto h = sources.peek_hash(TileAddress{source_scope, ref.layer, ref.key});
                if (!h) return h.error();
                if (h->has_value()) s = {InputState::Present, **h};
                return s;
            }
            if (auto it = planned.find({ref.layer, ref.key}); it != planned.end()) return InputState{InputState::Present, it->second};
            auto h = derived.peek_hash(TileAddress{report.new_rid_hex, ref.layer, ref.key});
            if (!h) return h.error();
            if (h->has_value()) return InputState{InputState::Present, **h};
            const ReleaseLayer* in_rl = target.find_layer(ref.layer);
            if (in_rl != nullptr && in_rl->coverage.covers(ref.key)) return InputState{InputState::Unknown, {}};
            return s; // outside the target's coverage of that layer: the server resolves it as absent
        };

        for (const TileHeaderEntry& row : *headers) {
            const TileHeader& h = row.header;
            const auto skip = [&](const char* reason) { ++out.skipped[reason]; };
            if (h.layer_version != new_rl->desc.id.version) { skip("header layer_version differs"); continue; }
            if (h.rid != old_manifest.rid) { skip("header rid is not the old release id"); continue; }
            if (!new_rl->coverage.covers(row.key)) { skip("outside the target release's coverage"); continue; }

            std::vector<ContentHash> expected;
            bool unknown = false;
            for (const InputTileRef& ref : deriver->inputs_for(row.key)) {
                Result<InputState> st = input_state(ref);
                if (!st) return st.error();
                if (st->kind == InputState::Unknown) { unknown = true; break; }
                if (st->kind == InputState::Present) expected.push_back(st->hash);
            }
            if (unknown) { skip("an input is inside coverage but not present in the target scope"); continue; }
            std::sort(expected.begin(), expected.end());
            expected.erase(std::unique(expected.begin(), expected.end()), expected.end());
            if (expected != h.inputs) { skip("input body hashes differ"); continue; }

            auto existing = derived.peek_hash(TileAddress{report.new_rid_hex, layer, row.key});
            if (!existing) return existing.error();
            if (existing->has_value()) {
                if (**existing == h.body_hash) {
                    ++out.already_there;
                    planned[{layer, row.key}] = h.body_hash;
                } else {
                    skip("the target scope holds a different body at this address");
                }
                continue;
            }
            CarryRow cr;
            cr.layer = layer;
            cr.key = row.key;
            cr.old_hash = h.body_hash;
            cr.header = h;
            cr.header.rid = target.rid;
            rows.push_back(std::move(cr));
            planned[{layer, row.key}] = h.body_hash;
            ++out.carried;
        }
    }

    if (!options.dry_run && !rows.empty()) {
        Result<CarryRowsResult> applied = derived.carry_rows(report.old_rid_hex, report.new_rid_hex, rows);
        if (!applied) return applied.error();
        report.applied = applied->carried;
        report.apply_skipped = applied->skipped_changed + applied->skipped_existing;
    }
    // Persist the target manifest too, so the next change can carry from this scope. Dry runs write nothing.
    if (!options.dry_run) {
        if (auto w = write_release_manifest_file(derived.config().dir, target); !w)
            report.warnings.push_back("the target release manifest was not written (" + w.error().message +
                                      "): the next carry from this scope cannot verify its config hashes");
    }
    return report;
}

Result<StoreCheckReport> check_store(TileStore& derived, const ReleaseManifest& manifest,
                                     const std::vector<std::string>& layers, int min_level, int max_level) {
    StoreCheckReport report;
    report.rid_hex = to_hex(manifest.rid);
    Result<std::vector<TileIndexEntry>> index = derived.index(report.rid_hex);
    if (!index) return index.error();
    std::map<std::pair<std::string, int>, std::uint64_t> present;
    for (const TileIndexEntry& e : *index) ++present[{e.layer, e.key.level}];
    for (const std::string& layer : layers) {
        const ReleaseLayer* rl = manifest.find_layer(layer);
        if (rl == nullptr) return make_error(ErrorCode::InvalidArgument, "check-store: the release has no layer '" + layer + "'");
        Result<std::vector<TileKey>> l2 = detail::level2_tiles_of(rl->coverage);
        if (!l2) return l2.error();
        for (int level = min_level; level <= max_level; ++level) {
            if (!has_level(rl->desc.levels, level)) continue;
            StoreCheckLevel lv;
            lv.layer = layer;
            lv.level = level;
            lv.expected = detail::targets_at_level(*l2, level).size();
            if (auto it = present.find({layer, level}); it != present.end()) lv.present = it->second;
            report.levels.push_back(lv);
        }
    }
    return report;
}

} // namespace g2m::import
