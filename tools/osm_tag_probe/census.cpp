// tools/osm_tag_probe/census.cpp - see census.h.
#include "census.h"

#include <algorithm>
#include <functional>

namespace g2m::tag_probe {
namespace {

enum class Geo { Area, Line, Point };

// One family. `match` decides membership; `value_key` non-null gives one row per
// value of that key (row label "key=value"), else the row label is `label`.
// `tally_key`: values of this key are tallied under the row label.
struct Family {
    const char* section;
    std::string label;
    Geo geo;
    std::vector<const char*> details;
    std::function<bool(TagSpan)> match;
    const char* value_key = nullptr;
    const char* tally_key = nullptr;
    bool usage = false;   // point barrier: measure highway usage
};

bool is_value(TagSpan tags, std::string_view key, std::string_view value) {
    const std::string* v = find_tag(tags, key);
    return v != nullptr && *v == value;
}
bool has(TagSpan tags, std::string_view key) { return find_tag(tags, key) != nullptr; }
bool is_mp(TagSpan tags) { return is_value(tags, "type", "multipolygon"); }

bool detail_present(TagSpan tags, std::string_view key) {
    if (key == "handrail" || key == "ramp") {
        for (const Tag& t : tags)
            if (!t.value.empty() && (t.key == key || (t.key.size() > key.size() && t.key.compare(0, key.size(), key) == 0 &&
                                                       t.key[key.size()] == ':')))
                return true;
        return false;
    }
    return has(tags, key);
}

std::function<bool(TagSpan)> kv(const char* k, const char* v) {
    return [k, v](TagSpan t) { return is_value(t, k, v); };
}
std::function<bool(TagSpan)> key_any(const char* k) {
    return [k](TagSpan t) { return has(t, k); };
}

const char* const kSecAreas = "Areas";
const char* const kSecLinear = "Linear barriers";
const char* const kSecPoint = "Point barriers";
const char* const kSecVertical = "Vertical connections";
const char* const kSecFurniture = "Street furniture";
const char* const kSecBuildings = "Buildings";
const char* const kSecWater = "Water";

const std::vector<Family>& families() {
    static const std::vector<Family> f = [] {
        std::vector<Family> v;
        const auto hw_area = [](const char* value) {
            return [value](TagSpan t) { return is_value(t, "highway", value) && (is_value(t, "area", "yes") || is_mp(t)); };
        };
        // Areas
        v.push_back({kSecAreas, "place=square", Geo::Area, {"surface"}, kv("place", "square")});
        v.push_back({kSecAreas, "highway=pedestrian area", Geo::Area, {"surface"}, hw_area("pedestrian")});
        v.push_back({kSecAreas, "highway=service area", Geo::Area, {"surface"}, hw_area("service")});
        v.push_back({kSecAreas, "highway=footway area", Geo::Area, {"surface"}, hw_area("footway")});
        v.push_back({kSecAreas, "area:highway", Geo::Area, {"surface"}, key_any("area:highway"), "area:highway"});
        v.push_back({kSecAreas, "amenity=parking", Geo::Area, {"surface", "parking"}, kv("amenity", "parking"), nullptr, "parking"});
        v.push_back({kSecAreas, "amenity=parking_space", Geo::Area, {"surface"}, kv("amenity", "parking_space")});
        for (const char* l : {"pitch", "playground", "park", "garden"}) {
            const std::string lab = std::string("leisure=") + l;
            v.push_back({kSecAreas, lab, Geo::Area, {"surface"}, kv("leisure", l)});
        }
        v.push_back({kSecAreas, "landuse", Geo::Area, {"surface"}, key_any("landuse"), "landuse"});
        // Linear barriers
        for (const char* b : {"fence", "wall", "hedge", "retaining_wall", "guard_rail", "kerb", "city_wall", "handrail"}) {
            const std::string lab = std::string("barrier=") + b;
            v.push_back({kSecLinear, lab, Geo::Line, {"height", "fence_type", "material"}, kv("barrier", b)});
        }
        v.push_back({kSecLinear, "man_made=embankment", Geo::Line, {"height"}, kv("man_made", "embankment")});
        v.push_back({kSecLinear, "man_made=cutting", Geo::Line, {"height"}, kv("man_made", "cutting")});
        v.push_back({kSecLinear, "natural=cliff", Geo::Line, {"height"}, kv("natural", "cliff")});
        // Point barriers
        for (const char* b : {"bollard", "gate", "lift_gate", "block", "cycle_barrier", "entrance", "stile"}) {
            const std::string lab = std::string("barrier=") + b;
            Family fam{kSecPoint, lab, Geo::Point, {"access"}, kv("barrier", b)};
            fam.usage = true;
            v.push_back(fam);
        }
        // Vertical connections
        v.push_back({kSecVertical, "highway=steps", Geo::Line, {"step_count", "incline", "handrail", "ramp", "width"},
                     kv("highway", "steps")});
        v.push_back({kSecVertical, "highway=elevator", Geo::Point, {"level"}, kv("highway", "elevator")});
        v.push_back({kSecVertical, "conveying", Geo::Line, {}, key_any("conveying"), "conveying"});
        for (const char* h : {"footway", "path", "pedestrian", "cycleway"}) {
            const std::string lab = std::string("highway=") + h + " (line)";
            v.push_back({kSecVertical, lab, Geo::Line, {"bridge", "tunnel", "covered", "level", "layer"},
                         [h](TagSpan t) { return is_value(t, "highway", h) && !is_value(t, "area", "yes"); }});
        }
        // Street furniture
        v.push_back({kSecFurniture, "highway=street_lamp", Geo::Point, {"lamp_mount", "support"}, kv("highway", "street_lamp")});
        for (const char* a : {"bench", "waste_basket", "fountain", "bicycle_parking"}) {
            const std::string lab = std::string("amenity=") + a;
            v.push_back({kSecFurniture, lab, Geo::Point, {}, kv("amenity", a)});
        }
        for (const char* m : {"mast", "tower", "flagpole"}) {
            const std::string lab = std::string("man_made=") + m;
            v.push_back({kSecFurniture, lab, Geo::Point, {"height"}, kv("man_made", m)});
        }
        v.push_back({kSecFurniture, "power=tower", Geo::Point, {"height"}, kv("power", "tower")});
        v.push_back({kSecFurniture, "power=pole", Geo::Point, {"height"}, kv("power", "pole")});
        v.push_back({kSecFurniture, "power=line", Geo::Line, {"voltage"}, kv("power", "line")});
        v.push_back({kSecFurniture, "power=minor_line", Geo::Line, {"voltage"}, kv("power", "minor_line")});
        v.push_back({kSecFurniture, "advertising", Geo::Point, {}, key_any("advertising"), "advertising"});
        v.push_back({kSecFurniture, "tourism=information", Geo::Point, {}, kv("tourism", "information"), nullptr, "information"});
        // Buildings (height, roof:shape, roof:levels of all buildings: section 3)
        v.push_back({kSecBuildings, "building:part", Geo::Area, {"height", "min_height", "building:levels", "roof:shape", "roof:levels"},
                     [](TagSpan t) { const std::string* p = find_tag(t, "building:part"); return p != nullptr && *p != "no"; }});
        v.push_back({kSecBuildings, "building=roof", Geo::Area, {"height", "roof:shape", "layer"}, kv("building", "roof")});
        v.push_back({kSecBuildings, "covered=yes", Geo::Area, {"highway", "layer"}, kv("covered", "yes")});
        v.push_back({kSecBuildings, "entrance", Geo::Point, {"level", "access"}, key_any("entrance"), "entrance"});
        // Water
        v.push_back({kSecWater, "natural=water", Geo::Area, {"water"}, kv("natural", "water"), nullptr, "water"});
        v.push_back({kSecWater, "waterway", Geo::Line, {"width", "bridge", "tunnel"}, key_any("waterway"), "waterway"});
        v.push_back({kSecWater, "leisure=swimming_pool", Geo::Area, {}, kv("leisure", "swimming_pool")});
        return v;
    }();
    return f;
}

const std::vector<const char*>& section_order() {
    static const std::vector<const char*> s = {kSecAreas, kSecLinear, kSecPoint, kSecVertical, kSecFurniture, kSecBuildings, kSecWater};
    return s;
}

std::string row_label(const Family& fam, TagSpan tags) {
    if (fam.value_key == nullptr) return fam.label;
    const std::string* v = find_tag(tags, fam.value_key);
    return std::string(fam.value_key) + "=" + (v ? *v : std::string());
}

std::string md_cell(std::string_view s) {
    std::string o;
    for (const char c : s) {
        if (c == '|') o += "\\|";
        else if (c == '`') o += '\'';
        else if (c == '\n' || c == '\r') o += ' ';
        else o += c;
    }
    return o;
}

const Census::Row kEmptyRow{};

} // namespace

bool Census::node_relevant(TagSpan tags) {
    if (tags.empty()) return false;
    for (const Family& f : families())
        if (f.geo == Geo::Point && f.match(tags)) return true;
    return false;
}
bool Census::node_wants_usage(TagSpan tags) {
    for (const Family& f : families())
        if (f.usage && f.match(tags)) return true;
    return false;
}
bool Census::way_relevant(TagSpan tags) {
    for (const Family& f : families())
        if (f.match(tags)) return true;
    return false;
}
bool Census::relation_relevant(TagSpan tags) {
    if (!is_mp(tags)) return false;
    for (const Family& f : families())
        if (f.geo != Geo::Line && f.match(tags)) return true;
    return false;
}

void Census::add(Elem e, TagSpan tags, std::int64_t length_mm, std::int64_t area_m2, bool closed, std::int64_t node_id) {
    for (const Family& f : families()) {
        if (e == Elem::Node && f.geo != Geo::Point) continue;
        if (e == Elem::Relation && f.geo == Geo::Line) continue;
        if (!f.match(tags)) continue;
        const std::string label = row_label(f, tags);
        Row& r = rows_[std::string(f.section) + "\x1f" + label];
        std::int64_t len = 0, area = 0;
        if (e == Elem::Node) {
            ++r.nodes;
        } else if (e == Elem::Relation || (closed && f.geo != Geo::Line)) {
            ++r.polygons;
            area = area_m2;
        } else {
            ++r.lines;
            len = length_mm;
        }
        r.length_mm += len;
        r.area_m2 += area;
        for (const char* k : f.details)
            if (detail_present(tags, k)) r.with[k].add(len, area);
        if (f.tally_key != nullptr)
            if (const std::string* v = find_tag(tags, f.tally_key)) ++tallies_[label][*v];
        if (e == Elem::Node && f.usage) usage_.push_back({node_id, std::string(f.section) + "\x1f" + label, 0, 0});
    }
}

void Census::add_node(std::int64_t id, TagSpan tags) {
    ++stats_.nodes_in_region;
    add(Elem::Node, tags, 0, 0, false, id);
}

void Census::count_way_usage(std::span<const std::int64_t> node_refs, bool carriageway) {
    if (usage_.empty()) return;
    for (const std::int64_t ref : node_refs) {
        auto it = std::lower_bound(usage_.begin(), usage_.end(), ref, [](const Usage& u, std::int64_t v) { return u.id < v; });
        for (; it != usage_.end() && it->id == ref; ++it) {
            ++it->hw;
            if (carriageway) ++it->cw;
        }
    }
}

void Census::finish_usage() {
    for (const Usage& u : usage_) {
        Row& r = rows_[u.row];
        if (u.hw > 0) ++r.on_highway;
        if (u.cw > 0) ++r.on_carriageway;
    }
    usage_.clear();
}

void Census::add_way(TagSpan tags, std::int64_t length_mm, std::int64_t area_m2, bool closed) {
    ++stats_.ways_in_region;
    add(Elem::Way, tags, length_mm, area_m2, closed, 0);
}

void Census::add_relation_polygon(TagSpan tags, std::int64_t area_m2) {
    add(Elem::Relation, tags, 0, area_m2, true, 0);
}

const Census::Row& Census::row(std::string_view label) const {
    for (const auto& [key, r] : rows_) {
        const std::size_t sep = key.find('\x1f');
        if (key.compare(sep + 1, std::string::npos, label) == 0) return r;
    }
    return kEmptyRow;
}

std::vector<std::pair<std::string, std::uint64_t>> Census::tally(std::string_view name) const {
    std::vector<std::pair<std::string, std::uint64_t>> out;
    const auto it = tallies_.find(std::string(name));
    if (it == tallies_.end()) return out;
    out.assign(it->second.begin(), it->second.end());
    std::stable_sort(out.begin(), out.end(), [](const auto& a, const auto& b) { return a.second > b.second; });
    return out;
}

std::string Census::to_markdown() const {
    constexpr std::size_t kTopValues = 20;
    std::string out;
    out += "\n## 5. Street-environment census\n\n";
    out += "Areas, barriers, vertical connections, street furniture, building details and water (ROADS tag census). Same "
           "region test and geometry as above. Census-relevant inside the region: " +
           std::to_string(stats_.nodes_in_region) + " nodes, " + std::to_string(stats_.ways_in_region) + " ways, " +
           std::to_string(stats_.relations_in_region) + " multipolygon relations (lenient ring areas: " +
           std::to_string(stats_.relations_lenient) + ").\n\n";
    out += "- Columns: `nodes`, `lines` (open ways; for line families every way, closed ones by perimeter), `polygons` "
           "(closed ways and multipolygons of area families), `km` (lines), `ha` (polygons).\n";
    out += "- Detail cells: `key` share of features / share of km (line families) or ha (area families); point families "
           "only by count. Present = non-empty value, so `bridge=no` counts. `handrail` and `ramp` include `:*` subkeys.\n";
    out += "- Rows split by value (`landuse`, `area:highway`, `waterway`, `conveying`, `advertising`, `entrance`) show the "
           "top " + std::to_string(kTopValues) + " by feature count, the rest summed in an `other` row.\n";
    out += "- Height, `roof:shape` and `roof:levels` of buildings are in section 3.\n";

    const auto row_line = [&](const std::string& label, const Row& r, const Family& f) {
        std::string details;
        for (const char* k : f.details) {
            const auto it = r.with.find(k);
            const Counts c = it == r.with.end() ? Counts{} : it->second;
            if (!details.empty()) details += "; ";
            details += "`" + std::string(k) + "` " + format_pct(c.n, r.count(), 1);
            if (f.geo == Geo::Line) details += " / " + format_pct(static_cast<std::uint64_t>(c.length_mm), static_cast<std::uint64_t>(r.length_mm), 1);
            else if (f.geo == Geo::Area) details += " / " + format_pct(static_cast<std::uint64_t>(c.area_m2), static_cast<std::uint64_t>(r.area_m2), 1);
        }
        std::string s = "| " + md_cell(label) + " | " + std::to_string(r.nodes) + " | " + std::to_string(r.lines) + " | " +
                        std::to_string(r.polygons) + " | " + format_km(r.length_mm) + " | " + format_ha(r.area_m2) + " |";
        if (f.usage) s += " " + std::to_string(r.on_highway) + " / " + std::to_string(r.on_carriageway) + " |";
        s += " " + (details.empty() ? std::string("-") : details) + " |\n";
        return s;
    };
    const auto add_into = [](Row& a, const Row& b) {
        a.nodes += b.nodes; a.lines += b.lines; a.polygons += b.polygons;
        a.length_mm += b.length_mm; a.area_m2 += b.area_m2;
        a.on_highway += b.on_highway; a.on_carriageway += b.on_carriageway;
        for (const auto& [k, c] : b.with) {
            Counts& t = a.with[k];
            t.n += c.n; t.length_mm += c.length_mm; t.area_m2 += c.area_m2;
        }
    };

    int sec_no = 0;
    for (const char* sec : section_order()) {
        ++sec_no;
        const bool usage = std::string_view(sec) == kSecPoint;
        out += "\n### 5." + std::to_string(sec_no) + " " + sec + "\n\n";
        out += usage ? "| family | nodes | lines | polygons | km | ha | on highway / carriageway (nodes) | details |\n|---|---:|---:|---:|---:|---:|---:|---|\n"
                     : "| family | nodes | lines | polygons | km | ha | details |\n|---|---:|---:|---:|---:|---:|---|\n";
        std::vector<const Family*> tallied;
        for (const Family& f : families()) {
            if (std::string_view(f.section) != sec) continue;
            const std::string prefix = std::string(sec) + "\x1f";
            if (f.value_key == nullptr) {
                const auto it = rows_.find(prefix + f.label);
                out += row_line(f.label, it == rows_.end() ? kEmptyRow : it->second, f);
            } else {
                const std::string vprefix = prefix + f.value_key + "=";
                std::vector<std::pair<std::string, const Row*>> vals;
                Row total;
                for (auto it = rows_.lower_bound(vprefix); it != rows_.end() && it->first.compare(0, vprefix.size(), vprefix) == 0; ++it) {
                    vals.emplace_back(it->first.substr(prefix.size()), &it->second);
                    add_into(total, it->second);
                }
                std::stable_sort(vals.begin(), vals.end(), [](const auto& a, const auto& b) { return a.second->count() > b.second->count(); });
                out += row_line(std::string("**") + f.value_key + "=* (all, " + std::to_string(vals.size()) + " values)**", total, f);
                Row other;
                std::size_t n_other = 0;
                for (std::size_t i = 0; i < vals.size(); ++i) {
                    if (i < kTopValues) out += row_line(vals[i].first, *vals[i].second, f);
                    else { add_into(other, *vals[i].second); ++n_other; }
                }
                if (n_other > 0) out += row_line("_other (" + std::to_string(n_other) + " values)_", other, f);
            }
            if (f.tally_key != nullptr) tallied.push_back(&f);
        }
        for (const Family* f : tallied) {
            const auto vals = tally(f->label);
            std::uint64_t total = 0;
            for (const auto& kv : vals) total += kv.second;
            out += "\n`" + std::string(f->tally_key) + "` values on " + f->label + " (" + std::to_string(total) + " tagged): ";
            std::size_t shown = 0;
            for (const auto& [v, c] : vals) {
                if (shown == 10) { out += ", ..."; break; }
                out += (shown ? ", `" : "`") + md_cell(v) + "` " + std::to_string(c);
                ++shown;
            }
            if (vals.empty()) out += "none";
            out += ".\n";
        }
    }
    return out;
}

} // namespace g2m::tag_probe
