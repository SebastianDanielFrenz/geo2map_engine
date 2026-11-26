// tools/osm_tag_probe/census.h - the street-environment census: areas, linear and
// point barriers, vertical connections, street furniture, building details and
// water (ROADS tag census, 2026-11). It is fed by the same PBF passes as the
// Accumulator (scan.h) but keeps its own counters, so the Accumulator's report
// and its scan statistics are unchanged by it.
//
// Every feature family is one row of a fixed spec table (census.cpp). A family
// either has one row or one row per value of a key (landuse=*, waterway=*, ...).
// Geometry per family:
//   Area  - closed ways and multipolygon relations count as polygons (area);
//           open ways are counted as lines (length) but do not enter the area.
//   Line  - every way counts as a line (length, closed ways by their perimeter);
//           relations are ignored.
//   Point - nodes; ways are counted as in Area.
// A detail key is present when it exists with a non-empty value (as in the
// Accumulator), with two prefix keys: `handrail` and `ramp` also match
// `handrail:*` / `ramp:*`.
//
// Point barriers additionally report how many sit on a way tagged highway=*
// and how many on a carriageway (Accumulator::is_carriageway).
//
// Determinism: std::map / fixed vectors only; integer formatting only.
#pragma once

#include "tag_probe.h"

#include <cstdint>
#include <map>
#include <string>
#include <string_view>
#include <vector>

namespace g2m::tag_probe {

struct CensusStats {
    std::uint64_t nodes_in_region = 0;      // census-relevant nodes inside the region
    std::uint64_t ways_in_region = 0;       // census-relevant ways whose anchor is inside the region
    std::uint64_t relations_in_region = 0;  // census-relevant multipolygons inside the region
    std::uint64_t relations_lenient = 0;    // of these, areas from the lenient ring chaining
    friend bool operator==(const CensusStats&, const CensusStats&) = default;
};

class Census {
public:
    struct Row {
        std::uint64_t nodes = 0, lines = 0, polygons = 0;
        std::int64_t length_mm = 0;     // lines
        std::int64_t area_m2 = 0;       // polygons
        std::uint64_t on_highway = 0, on_carriageway = 0;   // point barriers only
        std::map<std::string, Counts> with;                  // detail key -> features carrying it (n, length, area)
        std::uint64_t count() const { return nodes + lines + polygons; }
        friend bool operator==(const Row&, const Row&) = default;
    };

    static bool node_relevant(TagSpan tags);
    static bool way_relevant(TagSpan tags);
    // Multipolygon relations of an Area family (type=multipolygon checked here).
    static bool relation_relevant(TagSpan tags);
    // Is the node one whose highway usage is measured (a point barrier)?
    static bool node_wants_usage(TagSpan tags);

    // One region node. `id` is used only for nodes that want usage counts;
    // they must arrive in ascending id order (the PBF order).
    void add_node(std::int64_t id, TagSpan tags);
    // Usage of tracked nodes by one way (any region): call for every way with a
    // highway=* tag; `carriageway` = Accumulator::is_carriageway(tags).
    void count_way_usage(std::span<const std::int64_t> node_refs, bool carriageway);
    // After the way pass.
    void finish_usage();
    void add_way(TagSpan tags, std::int64_t length_mm, std::int64_t area_m2, bool closed);
    void add_relation_polygon(TagSpan tags, std::int64_t area_m2);

    CensusStats& stats() { return stats_; }
    const CensusStats& stats() const { return stats_; }

    // "## 5." section, appended after Accumulator::to_markdown.
    std::string to_markdown() const;

    // Read access for tests: the row of a family ("barrier=fence", "landuse=farmland", ...).
    const Row& row(std::string_view label) const;
    std::vector<std::pair<std::string, std::uint64_t>> tally(std::string_view name) const;

    friend bool operator==(const Census&, const Census&) = default;

private:
    enum class Elem { Node, Way, Relation };
    void add(Elem e, TagSpan tags, std::int64_t length_mm, std::int64_t area_m2, bool closed, std::int64_t node_id);

    std::map<std::string, Row> rows_;
    std::map<std::string, std::map<std::string, std::uint64_t>> tallies_;
    struct Usage {
        std::int64_t id = 0;
        std::string row;
        unsigned hw = 0, cw = 0;
        friend bool operator==(const Usage&, const Usage&) = default;
    };
    std::vector<Usage> usage_;
    CensusStats stats_;
};

} // namespace g2m::tag_probe
