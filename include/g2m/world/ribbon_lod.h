// g2m/world/ribbon_lod.h - the ribbon LOD table (item M): per LOD step the plain-drape tolerance, plus the seam band.
// Data file format "g2m.ribbon_lod/1" (data/ribbon_lod/ribbon_lod_default.json); every number is an integer in millimetres.
// Step 0 is never in the file: it is RoadRibbonOptions::drape_tolerance_m, so a build without a step is bit-identical to before.
#pragma once

#include "g2m/core/result.h"
#include "g2m/world/road_ribbons.h"

#include <cstddef>
#include <filesystem>
#include <span>
#include <vector>

namespace g2m::world {

struct RibbonLodTable {
    std::vector<double> drape_tolerance_m; // steps 1..n, strictly ascending, > 0
    double seam_band_m = 2.0;              // > 0
    std::vector<double> junction_cell_m;   // optional "lod_junction_cell_m": whole metres >= 1, one per step, non-decreasing; empty = all 1
    std::size_t steps() const { return drape_tolerance_m.size(); } // the finest step 0 is not counted
};

// Strict loader: unknown keys, a wrong format, an empty or non-ascending list, values <= 0 or a band <= 0 are rejected.
Result<RibbonLodTable> load_ribbon_lod(std::span<const std::byte> json_bytes);
Result<RibbonLodTable> load_ribbon_lod_file(const std::filesystem::path& path);

// Sets options.lod_step / lod_drape_tolerance_m / lod_seam_band_m from the table. step 0 leaves the finest mesh; a step above
// table.steps() throws std::invalid_argument.
void apply_ribbon_lod(RoadRibbonOptions& options, const RibbonLodTable& table, int step);

} // namespace g2m::world
