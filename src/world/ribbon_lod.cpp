#include "g2m/world/ribbon_lod.h"

#include <nlohmann/json.hpp>

#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>

namespace g2m::world {

Result<RibbonLodTable> load_ribbon_lod(std::span<const std::byte> bytes) {
    using json = nlohmann::json;
    const char* begin = reinterpret_cast<const char*>(bytes.data());
    const json j = json::parse(begin, begin + bytes.size(), nullptr, /*allow_exceptions=*/false);
    const auto bad = [](const std::string& m) { return make_error(ErrorCode::InvalidArgument, "ribbon lod: " + m); };
    if (j.is_discarded()) return make_error(ErrorCode::Malformed, "ribbon lod: not valid JSON");
    if (!j.is_object()) return bad("root must be an object");
    for (auto it = j.begin(); it != j.end(); ++it)
        if (it.key() != "format" && it.key() != "source" && it.key() != "lod_drape_tolerance_mm" && it.key() != "seam_band_mm" && it.key() != "lod_junction_cell_m")
            return bad("unknown key '" + it.key() + "' in root");
    const auto fmt = j.find("format");
    if (fmt == j.end() || !fmt->is_string()) return bad("missing key 'format' in root");
    if (fmt->get<std::string>() != "g2m.ribbon_lod/1") return make_error(ErrorCode::Unsupported, "ribbon lod: format '" + fmt->get<std::string>() + "'");
    const auto src = j.find("source");
    if (src != j.end() && !src->is_string()) return bad("source must be a string");
    const auto list = j.find("lod_drape_tolerance_mm");
    if (list == j.end() || !list->is_array() || list->empty()) return bad("lod_drape_tolerance_mm must be a non-empty array");
    RibbonLodTable out;
    std::int64_t prev = 0;
    for (const auto& v : *list) {
        if (!v.is_number_integer()) return bad("lod_drape_tolerance_mm entries must be integers (millimetres)");
        const auto mm = v.get<std::int64_t>();
        if (mm <= 0) return bad("lod_drape_tolerance_mm entries must be > 0");
        if (mm > 10000) return bad("lod_drape_tolerance_mm entries must be <= 10000");
        if (mm <= prev) return bad("lod_drape_tolerance_mm must be strictly ascending");
        prev = mm;
        out.drape_tolerance_m.push_back(static_cast<double>(mm) / 1000.0);
    }
    const auto band = j.find("seam_band_mm");
    if (band == j.end() || !band->is_number_integer()) return bad("seam_band_mm must be an integer (millimetres)");
    const auto bmm = band->get<std::int64_t>();
    if (bmm <= 0 || bmm > 100000) return bad("seam_band_mm out of range (0, 100000]");
    out.seam_band_m = static_cast<double>(bmm) / 1000.0;
    const auto cells = j.find("lod_junction_cell_m");
    if (cells != j.end()) {
        if (!cells->is_array() || cells->size() != out.drape_tolerance_m.size()) return bad("lod_junction_cell_m must be an array with one entry per step");
        std::int64_t prev_cell = 1;
        for (const auto& v : *cells) {
            if (!v.is_number_integer()) return bad("lod_junction_cell_m entries must be integers (metres)");
            const auto m = v.get<std::int64_t>();
            if (m < 1 || m > 64) return bad("lod_junction_cell_m entries must be in [1, 64]");
            if (m < prev_cell) return bad("lod_junction_cell_m must be non-decreasing");
            prev_cell = m;
            out.junction_cell_m.push_back(static_cast<double>(m));
        }
    }
    return out;
}

Result<RibbonLodTable> load_ribbon_lod_file(const std::filesystem::path& path) {
    std::ifstream in(path, std::ios::binary);
    if (!in) return make_error(ErrorCode::NotFound, "ribbon lod: cannot open " + path.string());
    std::ostringstream ss;
    ss << in.rdbuf();
    const std::string text = ss.str();
    return load_ribbon_lod(std::as_bytes(std::span<const char>(text.data(), text.size())));
}

void apply_ribbon_lod(RoadRibbonOptions& options, const RibbonLodTable& table, int step) {
    if (step < 0 || static_cast<std::size_t>(step) > table.steps()) throw std::invalid_argument("apply_ribbon_lod: step beyond the table");
    options.lod_step = step;
    options.lod_drape_tolerance_m = table.drape_tolerance_m;
    options.lod_seam_band_m = table.seam_band_m;
    options.lod_junction_cell_m = table.junction_cell_m;
}

} // namespace g2m::world
