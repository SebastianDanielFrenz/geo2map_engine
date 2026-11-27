# g2m.roads.geom encoding 10 / version 1 (encoding 11: section 9)

Level-2 baked geometry, explicitly selected. Complete original topology and
midpoint ownership are retained. Every canonical graph stretch has exactly
one accepted parametric profile or explicit declined outcome. A geometry tile
does not promise every road is driveable; consumers must inspect declines.

Encoding 10 (merge lanes and exits, decision G2M-028) has the byte layout of
encoding 9; the value domains grew: JoinKind 5 (Landing, a merge ramp's end
beside the added lane) in the cross-section joins of section 3, JunctionDecline
6 (MergeLane, a node where a ramp lands has no patch) in section 5, and the
ribbon flag bits 64/128 (broken edge) and 512/1024 (hidden edge) the renderer
sets near them. An encoding-9 decoder rejects a tile that uses them; the
deriver writes 10. Encoding 9 still decodes and is written when a tile asks for
it. The decoder requires exactly sections 1 to 8 for encodings 9 and 10.

Encoding 9 (underpass decks, decisions D53-D58, the deriver wrote it from
2026-10-15) is encoding 8 plus section 8: the spans of ground stretches that
pass over a lower road in a cutting and are served as decks (the profile there
is the rim chord, not the DEM). Encoding 8 still decodes (no section 8, no
decks) and is written when a tile asks for it and holds no deck. The decoder
requires exactly sections 1 to 8 for encoding 9.

Encoding 8 (terrain migration phase 4, decision D47) has
the byte layout of encoding 7; it adds provenance 4 (TunnelFloor) to section 7,
and a tunnel stretch may then carry a profile (its tunnel floor). Encoding 7
still decodes (provenance 0..3, no tunnel profile) and is written when a tile
asks for it and holds no tunnel floor.

Encoding 7 (street fidelity P2 slice 8) adds junction
polygons, junction furniture and the profile provenance of the completion tier
(sections 5-7) to encoding 6. Encoding 6 (P1 slice 5: lane-aware cross-sections
and profile features) still decodes, with no junctions, furniture or origins
(`RoadGeomTile::encoding == 6`), and is written only when a tile asks for it
(`RoadGeomTile::encoding = 6`, no junctions or furniture, every origin Strict);
the compatibility tests reproduce the P1 bodies that way. Encoding 5 bodies
(sections 1 and 2 only) still decode, with no cross-sections, and are never
written. The decoder requires exactly sections 1 to 7 in that order for encoding
7, 1 to 4 for encoding 6 and 1 and 2 for encoding 5.

| Section | Codec | Content |
|---|---|---|
| 1 | as roads.graph | the roads.graph payload: encoding 5 (nodes with whitelisted tags) in a 6/7 body, encoding 4 (no tags) in a 5 body, byte-identical to the standalone tile's section |
| 2 | Zstd | entries: way id, stretch, outcome, profile (unchanged since encoding 5, byte for byte) |
| 3 | Zstd | one cross-section record per section-2 entry, same order |
| 4 | Zstd | profile features |
| 5 | Zstd | junctions owned by this tile (encoding 7) |
| 6 | Zstd | junction furniture: crossings, stop and give-way lines, signals (encoding 7) |
| 7 | Zstd | profile provenance, one record per entry (encoding 7) |
| 8 | Zstd | underpass decks on ground entries (encodings 9 and 10) |

Sections 1-4 of an encoding-7 body have the encoding-6 format byte for byte;
their content differs where the completion tier (design 6.6) gives a declined
stretch a profile (section 2) and therefore a cross-section (section 3).

Section 2 stores a canonical varint entry count, then entries in ascending
way id / stretch order. Integers use little endian, ids use signed LEB128,
counts use unsigned LEB128, and floating values use IEEE-754 binary64 bits.
All sections are Zstd encoded by the writer; standard container bounds apply.

Each entry contains signed way id, u32 start/end original ref indices and u16
outcome. Outcome zero means success; other values are ErrorCode plus varint
byte count and error text (at most 512 bytes).

Successful entries contain:

- u8 flags: inferred start/end (bits 0/1), adjusted start/end (2/3),
  horizontal curvature exception (4); remaining bits are rejected.
- binary64 reference length, requested/fitted minimum radii; coincident count.
- reference-piece count, then each original u32 pair index, u8 piece index,
  station, x0/y0/heading0/length/curvature0/curvature-rate binary64 values.
- anchor count, then signed node id and binary64 station per anchor.
- u32 solver iterations, cubic count, then binary64 station/length/heights/
  endpoint grades per cubic.

## Section 3: cross-section records (encoding 6)

`varint record_count` (equals the entry count), then per entry:

```
u8 record_kind     0 Absent (the entry has no profile), 1 CrossSection, 2 Declined
kind 2: u16 decline_code (1 TooManyBands, 2 TotalWidthLimit, 3 NoCountedLane), svarint detail
kind 1:
  u16 flags              bits outside kXsDefinedMask are 0; bit 15 is reserved for the P1b licence bit
  u32 field_declines     bits outside kDeclineDefinedMask are 0
  u8  section_provenance bits 0-1 count, 2-3 placement, 4-7 zero
  varint band_count      1..32
  per band (left to right in the way direction):
    u8 kind (0..7), u8 direction (0..3), u8 change (0..4), u8 band_flags (bit0 counted, bit1 paved, bit2 marked_right)
    varint width_mm (0..20000), u16 turn (TurnBit mask), u16 provenance (2 bits each: kind, direction, width, turn, change)
    varint start_length_mm, start_from_width_mm, end_length_mm, end_from_width_mm
  u8 anchor_band (a counted band), u8 anchor_edge (0..2), u8 anchor_source (0..2)
  u8 offset_mode (0 None, 1 Ramps, 2 Hold, 3 Transition)
  svarint offset_start_mm, varint offset_start_length_mm, svarint offset_end_mm, varint offset_end_length_mm
  start join, end join: u8 join_kind (0..4), svarint neighbour_way_id, svarint raw_delta_mm
```

The cross-section's own `length_m` is not stored; the decoder copies the
profile's reference length. Boundaries are computed on demand
(`RoadCrossSection::boundaries_at`).

## Section 4: profile features (encoding 6)

`varint feature_count` (at most 65536), then per feature, sorted by entry
index, station bits (as u64) and node id: `varint entry_index` (an entry with a
cross-section), `svarint node_id`, binary64 station, `u8 kind` (0..9: Bump,
MiniBumps, RumbleStrip, Cushion, Hump, Table, Chicane, Choker, Island, Dip),
`u8 carve` (0 render only, 1 carved), `varint length_mm` (at most 50000),
`varint height_mm` (at most 300), `varint width_mm` (0 = full carriageway),
`u8 provenance` (0..3: 0 Tagged, 1 Derived, 2 Inferred, 3 Official as in
`Provenance`). Street fidelity P1 slice 7 fills it from the way-node tag
`traffic_calming` of every interior shape node of an entry's stretch (end nodes
belong to the junction and are skipped; unknown values and `yes` are ignored;
`painted_island` counts as Island). The nominal length is the clean
`traffic_calming:length` in metres (0 < L <= 50, Tagged) or the rules default
(`data/road_rules/de.json`, Inferred); a feature that would leave the stretch is
shortened to fit (Derived) or dropped when less than 1 m of room remains. `station`
is the reference point nearest the node (a clothoid knot, or the middle of the
rounded corner arc before it). `carve` is 1 exactly when `height_mm` > 0; the
lateral kinds (Chicane, Choker, Island) have height 0 and are render only.

Height function (`feature_height_m`, sum over the entry's features, only + - * /):
a plateau with two C1 smooth-step ramps (`road_smooth_step`). The ramp is half the
stored length, but at least 1 m (`kFeatureMinRampMm`, the grid's Nyquist limit), and
for a Table at most `10 * height` (1:10, `kFeatureTableRampRatio`), again not under
1 m. The carved length is `max(length_mm, 2 * ramp)`, so the narrowest carved feature
is 2 m; the nominal length stays in the file and the carved length is computed.
Dip is a depression (negative height). `width_mm` 0 means the whole carriageway;
cushions are carved across the lane group they sit in like any other feature
(owner decision 2026-10-05). Several features add.

Section 4 stores the features as built from the tags. It is **not** adjusted for
junctions: a consumer that carves runs `adjust_features_for_junctions` (it drops
features whose footprint reaches into a junction ring and adds the approach ramps
of a raised junction, design 4.4, D22/D23) on the decoded tile itself.

## Section 5: junctions (encoding 7)

```
varint junction_count                         <= 65536
per junction (ascending by owner node id; for one owner a single-node record precedes its ClusterTooLarge record):
  svarint owner_node_id                       == nodes[0]
  u16 flags                                   1 Cluster, 2 OnStructure, 4 HullFallback, 8 Partial, 16 RaisedTable; other bits 0
  u16 decline                                 0 None, 1 ClusterTooLarge, 2 ReachExceeded, 3 SingleApproach, 4 Degenerate, 5 Underground, 6 MergeLane
  varint node_count                           1..4096; svarint node_id each, strictly ascending
  varint approach_count                       1..4096
  per approach: varint entry_index, u8 at_end (0/1), u8 status (0 Used, 1 NoProfile, 2 NoCrossSection, 3 Tunnel), binary64 trim_m
  varint absorbed_count; varint entry_index each, strictly ascending
  3 rings (road bed, paved, outer):
    varint vertex_count                       0 iff declined, else 3..1024
    svarint x_mm, y_mm of the first vertex (absolute UTM mm), then svarint dx_mm, dy_mm per further vertex
  binary64 raised_height_m                    RaisedTable: (0, 0.3]; else +0
  svarint raised_node                         RaisedTable: the node whose table/hump tag sets the height; else 0
```

Ownership (design 5.1): a tile stores exactly the junctions whose owner node
(`nodes[0]`, the smallest id) lies in the tile, by half-open floor membership on
integer millimetres (`road_tile_contains`). A junction is therefore stored once
in the world; its entry indices refer to this tile's entries, which hold every
approach and absorbed stretch (the halo). Approaches are the used ones in ring
order, then the excluded ones; `trim_m` is the distance from the junction-side
stretch end to the trim line. A ClusterTooLarge record carries the component's
nodes, untrimmed approaches and linking entries and no rings.

## Section 6: furniture (encoding 7)

```
varint count                                  <= 65536
per item:
  u8 kind (0 Crossing, 1 StopLine, 2 GiveWayLine, 3 Signal), u16 decline (0..7, FurnitureDecline)
  svarint node_id, varint entry_index, varint junction_index (0 = an entry item, else 1 + index into section 5)
  binary64 station_m, u8 travel (0 Forward, 1 Backward)
  svarint t_from_mm, svarint t_to_mm (|t| <= 200 m), varint length_mm (<= 100 m)
  u8 pattern (0..5, CrossingPattern), u8 flags (1 signalised, 2 lowered kerb, 4 spans join, 16 left post; bit 3 reserved, rejected)
```

Sorted strictly by (junction_index, entry_index, kind, station, node_id,
travel, t_from, flags). Entry items (crossings, lines and signals on a node
inside a stretch) are stored with their entry in every tile that holds the entry,
like the features; junction items (lines and signals derived from a junction
node) are stored once, with their junction. A declined item keeps its identity
(kind, node, entry, travel) and has no extent; the entry index of a
`JunctionDeclined` item is 0. Bit 3 (`kFurnitureInsideJunction`) stays reserved
(decision D28/D33): a consumer derives "inside a junction ring" from the owner
junction's approach trims.

## Section 7: provenance (encoding 7)

`varint count` (equals the entry count), then per entry `u8 provenance`
(0 Strict, 1 Retry, 2 BridgeCompleted, 3 GroundCompleted, encoding 8 also 4
TunnelFloor) and `u16
strict_decline_code` (0 for Strict; for a completed profile the ErrorCode of the
strict pass's decline, 1..ReadOnly).

## Section 8: underpass decks (encodings 9 and 10)

`varint count` (at most 65536), then per deck: `varint entry_index`, `varint
start_mm`, `varint length_mm` (the deck is [start, start + length] in integer
mm of the entry's reference station), `varint depth_mm` (the cutting depth
under the rim chord at the crossing, 1..1000000), `u16 flags` (0; every bit
reserved), `varint lower_way_count` (1..64), then the lower way ids as
ascending varint deltas from 0 (every id > 0, strictly ascending).

Validation (hard errors, `tests/layer/test_road_underpass.cpp` `[format]`):
the entry has a profile and is neither bridge nor tunnel; 0 < start < end <
reference length (a deck never reaches a stretch end); flags zero; decks
ascending by entry and, within one entry, disjoint and ascending by station
(`end` of one < `start` of the next). An encoding-8 tile with decks is
rejected by the writer. The profile of the entry over the deck is the masked
fit (D54); a consumer builds the deck mesh and collider from that profile and
leaves the terrain under it uncarved by the upper road (D58).

## Section 9: lane surfaces (encoding 11, not yet written by the deriver)

Encoding 11 (street fidelity P3 layer 5, phase R5, design
`docs/street_fidelity/p3_lane_surface_design.md` 2.7, vault G2M-037) is encoding
10 plus section 9. Sections 1-8 are byte-identical to encoding 10's. The decoder
requires exactly sections 1 to 9 for encoding 11. Encoding 10 and older reject
a tile with lane surfaces, and an encoding-10 decoder rejects 11. The deriver
writes 11 only with `RoadGeomDeriverOptions::lane_surfaces` (off by default; with
it off the deriver, its config text and every tile are as before, so the
encoding-10 goldens are unchanged). With it on, the deriver also walks the
lane-surface ring (`lane_surface_dependencies`, after the tunnel walk, 24 more
discovery stages): every roads.graph tile within 2 x `component_max_extent_m` +
`shared_max_m` (1500 + 400 m) of the tile ways' nodes, round after round until
nothing new, so every tile holding a way sees that way's whole components and
writes the same bytes for it.

All values are integers: stations, values and lengths in mm, Hermite slopes in
nm/m. The solver truncates its slopes to 1e-9 m/m, so the slopes are stored
exactly.

Every bound and quantisation step below comes from the `lane_surface` block of
`data/road_rules/de_lane_graph.json` (plus the `profile` block's `max_knots`),
loaded by `load_lane_surface_limits`; the numbers here are that file's values
today. The writer, the validator and the decoder all take the limit set; the
decoder rejects a count above a limit before reading it. A stored station, open
end or run length must be a multiple of `station_step_mm`, a knot value of
`value_step_mm`, a Hermite slope of `slope_step_nm_per_m` (all 1 today), and
`lane_part_record` rounds to those steps.

Reconstruction bound: a boundary read from the record (`lane_surface_boundaries`) differs from the
solver's (`served_boundaries`) at station s by at most n x value_step_mm / 2 + station_step_mm / 2 x
the sum of the involved parts' segment slopes at s. n is the number of non-empty parts the boundary
is built from (the offset's, the anchor band's weighted by the anchor's side - 0 left, 1/2 centre, 1
right, its complement for the boundary across it - and every band between it and the anchor); the
slope of a part is the largest |dv/ds| of the segment holding s (2 dv/ds for a smooth step, the
extremum of the slope polynomial for a Hermite cubic, 0 outside the knots), weighted the same way.
Every term is read from the record and the limit set; no part knot shares a station with another
part's, so the roundings do not cancel and cannot be quantised cumulatively without adding knots.
The lane census gate (`g2m_lane_census --gates`) checks it every metre on every inner-tile entry.

Layout:
- `varint component_count`, then per component `svarint id` (a delta from the
  previous id, starting at 0) and `u8 fallback` (`ProfileFallback`; 0 = none).
- `varint entry_count`. It must equal section 1's entry count.
- Per entry, `u8 kind`:
  - 0: no record. Section 3's cross-section serves the entry (a fallback
    component, or a way with no linked end).
  - 1: a lane-profile record:
    - `varint component_count`, then that many `svarint` component ids, in way
      direction (the component holding the way's start side first), never
      sorted by id;
    - `varint edge_band_mm`: the way class's `taper.edge_band_m` (R5 D3): outside an open
      interval the facing non-counted bands ramp back in over this length; 0 when the record
      has no open interval;
    - the offset parts;
    - the width parts of each band of the entry's section-3 cross-section;
    - `varint open_count`, then per open interval: `u8 side` (1 left),
      `svarint from_mm`, `varint length_mm`, `varint node_count`, `svarint`
      nodes;
    - `varint boundary_count`, then per interior boundary: `u16 boundary`,
      `varint run_count`, then per run `varint length_mm`, `u8 MarkingKind`.
- Parts: `varint part_count`, then per part:
  - `u8 flags`: bit 0 = Hermite (else step), bit 1 = secondary rule, bit 2 = taper;
  - `svarint node`;
  - `varint knot_count`;
  - per knot: the station (the first knot `svarint s_mm`, every later one
    `varint ds_mm`, a delta from the previous station), `svarint v_mm`, and
    `svarint slope_nm_per_m` for a Hermite part only.
- `varint gore_count`, then per gore: `svarint node`, `svarint secondary_way`,
  `u8 hatched`, `varint widest_mm`, `varint vertex_count`, and the vertices as
  `svarint` x/y deltas in world mm, starting at (0, 0).

Validation (hard errors, `tests/layer/test_road_lane_surface.cpp` LS3, LS6, LS7):
- Entry length at most `max_length_mm` (100 km).
- Knots:
  - 1..`max_knots` (128) per part, strictly ascending; every knot in [0, round(length)], except that the first may
    lie before 0 and the last beyond round(length), each by at most `max_length_mm`: a kind-1 entry is the
    whole-way solve cut at its stretch stations, and a part keeps the knots that bracket the cut, so the stored
    function equals the solver's on the entry (a smooth-step or Hermite segment cannot be split exactly);
  - |value| <= `max_value_mm` (100 m);
  - on the quantisation grid;
  - no slope on a step part.
- Parts: at most `max_parts` (64) per function.
- Bands: a record has exactly one width function per band, and only an entry
  with a cross-section and a profile may carry one.
- Open intervals:
  - at most `max_open` (64), each with -edge_band <= from < to <= length + edge_band, ends on the grid: an
    interval of the way up to one edge band beyond the entry still ramps the entry's facing bands, so it is kept;
  - edge band in [0, `max_length_mm`], on the grid, and 0 when the record has no open interval;
  - 1..`max_open_nodes` (16) nodes per interval, ascending and unique;
  - ascending by (side, from) and non-overlapping per side.
- Boundaries:
  - at most `max_boundaries` (64), interior (1..bands-1), ascending and unique;
  - 1..`max_runs` (1024) runs: length > 0 and on the grid, a valid kind, neighbours differ, lengths sum to the
    entry's length in mm.
- Components: a record lists 1..`max_record_components` (2) components, distinct,
  each listed with fallback 0; the section's component list is ascending and
  unique.
- Gores: 3..`max_gore_points` (2048, was 512 until the ROADS R6 bake ruling) vertices, 0 <= widest <= `max_length_mm`, ascending and unique by (node,
  secondary way).
- The section has no trailing bytes.

`lane_part_function` evaluates a stored part as the solver's `KnotFunction`, and
`lane_part_record` converts a solved part.

Consumer evaluation (R5 D3): `lane_surface_boundaries(xs, record, s, out)` (allocation-free; it
reads each part through `lane_part_value`, bit-identical to `lane_part_function(part).at(s)`) gives
the entry's band boundaries at station s: section 3's free widths plus the width parts, the anchor
band placed at the summed offset parts (the arithmetic of `WayProfile::boundaries_at`), then on each
side with an open interval the non-counted bands outside the outermost counted non-parking band
scaled by m = smoothstep(distance to the nearest interval of that side / edge band), m = 0 inside
one (`LaneProfileSolver::served_boundaries`). The consumer API (`carriageway_edges`,
`driving_lane_edges`, `carve_footprint`, `driving_lanes_at`) takes the record as an optional last
argument (`lane_record_of(tile, entry)`: the kind-1 record or null); without it (kind 0, encoding 10)
it reads `boundaries_at` as before. Every tile consumer reads kind-1 entries through it: the
junctions, the road surface, the furniture (lane groups, crossing and signal edges; the decode-time
line-span check too), the signal plans, the road envelope, and the terrain carve, whose merged tile
carries the record of the chosen copy of each entry (test E6b).

Free ends (ROADS ruling 1): a solved way's first or last node that is not a linked node of any of
its solved components (a fallback component's node, or no link) is governed by no solved rule, so
the entry there keeps encoding 10's join ramp as exact Step parts tagged with that node
(`keep_join_ramps`): an offset ramp d over a becomes the part (L - a, 0) -> (L, d) at the end and
(0, d) -> (a, 0) at the start; a band taper the same on the width delta (from width - width). A Hold
or Transition offset at a free end (ROADS ruling 2026-11-25 (3)) goes by the record's open intervals:
wholly outside them the solved parts set the centre and it is dropped (the served centre is the
solver's, to the bit); wholly inside one it is kept as one whole-entry Step part, (0, start) -> (L,
start) for Hold and (0, start) -> (L, end) for Transition, so the surface there is encoding 10's; an
offset partly inside is clipped to them (ROADS ruling B1: the solver governs where solved, encoding 10's
shift where open, no re-fit): one part per merged open piece [f, t] of the entry, tagged with the node,
whose value inside the piece is the encoding-10 shift - a Step part (f, start) -> (t, start) for Hold,
a Hermite part with knots at f, t and L/2 when inside (the transition's value and slope there; it is
quadratic on each half, so the cubic reproduces it) for Transition. A part holds its end values beyond
its knots, so at a clip point inside the entry the part returns to 0 over one station step on the
solved side; that step in served centre is what the census reports. The solver's parts are not touched
(`KeptJoinRamps::clipped_offsets`, test SV4 with the unclipped whole-entry part as the recorded
sabotage). The shift and the solver's offset are never added (ROADS ruling 2026-11-25 (1, C)): a
piece, whole-entry or clipped, keeps the shift only where the solver's own offset is identically
zero there, decided per piece from the record's integers (every knot value and slope of every offset
part whose knots, or held end values, reach into the piece is 0); wherever it is not, the solver
owns the centre and the shift is dropped for that piece (`KeptJoinRamps::pieces`,
`solver_owned_pieces`; test SV4, the sum of the two as the recorded sabotage).
A band count differing from the record's is counted and not translated. Test E6: the merge solved and the diverge a fallback (extent bound 250 m), way 10's band
edges at its free end equal encoding 10's exactly (0.0 m); without the kept parts (the recorded
sabotage) they differ by 1.87 m. Test
`test_road_lane_serving.cpp` E8: on every kind-1 entry of the fork graph, every 0.25 m, the record
reproduces the solver within 1.5 mm (the mm grid) and `carve_footprint` equals it exactly; with the
open intervals dropped (the recorded sabotage) the facing bands stand and differ by more than 0.5 m.

### A way in two solved components (ROADS ruling D2, 2026-11-25)

An anchored way (length > start claim + end claim) has its two ends in two
components (design 2.5). When both are solved, its record serves both:
- **Parts and open intervals**: the union of both components' parts and open
  intervals. After the merge rounds the two sides' parts live on disjoint
  stations (the start side's support, the anchor gap, the end side's support
  tile [0, L]), so the summed profile equals each component's solve on its own
  side. Tested in `test_road_lane_serving.cpp` E7b.
- **Markings**: each component classifies the whole way. The split lies at
  start.claim + (L - start.claim - end.claim) / 2 (polyline metres scaled to the
  fit length); the start side's runs serve [0, split], the end side's
  [split, L], and a station exactly on the split belongs to the start side.
  Where both sides give the same kind at the split, the run continues across it
  as one run. Where they differ inside the anchor gap, the length is counted as a
  split disagreement (census row `MKSPLIT`, by class `MKSPLITC`, worst ways
  `MKSPLITX`; gate: 0).
- **Gore and open sides are a property of the way** (ROADS C2 ruling,
  2026-11-26). A landing is solved only in the component that owns its node,
  and a node can be junction-only in one component and a landing in the other.
  So each component's own view of a way would differ in its gore stretches
  (marking table row 4, a solid gore edge) and in which open intervals it
  counts (row 3, unmarked). Serving therefore first collects, per way, every
  solved component's own gore stretches and the open intervals it counts at the
  nodes it holds (a node lies in exactly one component), plus the nodes the
  solved components hold (`way_edge_stretches`, sorted, duplicates removed).
  Every component then classifies its ways' gore sides from the gore list, and
  an open side as open when the open list has it, or, for an interval none of
  whose nodes a solved component holds (a fallback component's node), by its
  own rule as before. A component therefore no longer counts an open interval
  at a node it does not hold, which the holder had closed as junction-only.
  On the home box this took the split disagreements from 47 ways (35 unmarked
  end runs, 12 short gore edges on minor roads) to 0. Served runs changed on 7
  ways, 3.07 m in all, each piece at most 1.17 m, each from unmarked to solid on
  the half served by the component that does not hold the node (census A/B row
  `MKSHARE`; the switch `LaneSurfaceRules::share_way_edges` exists for that row
  only). Test: `test_road_marking_table.cpp` M10.
- **One solved, one fallback**: the record lists the solved component only; the
  fallback end adds nothing and is served as before (E7c).
- **Component ids** in the record are written in way direction. The bound
  `max_record_components` (2) is limits data: a way has two ends and anchors
  exist only at way ends.

Decision record. Chosen: one record per entry listing both components, with the
summed parts and a midpoint marking split. Alternatives:
- *A single owning component per way* (the start or the larger side): one id per
  record and no split, but the other side's parts are dropped, so the served
  profile is wrong on one side of every anchored way. Rejected.
- *Two records per entry*, one per component: each side exact on its own, but the
  client must sum them and pick markings, doubling the decoder's work and the
  section's size for the common case. Rejected.
- *Merging the two components at serving time* into one solve: no split at all,
  but it breaks the component bounds (extent, way count) the solver is sized
  for, and a tile's bytes would depend on a larger context. Rejected by ROADS.
The chosen form keeps every component's solve unchanged, needs one extra count
byte per record, and keeps the marking choice local to the anchor gap, where the
solver puts no parts.

## Junction, furniture and provenance validation (encoding 7)

Hard errors (design 9.2), each with its own rejection test
(`tests/layer/test_road_geom_enc7.cpp`):

- **Ownership and nodes.** Nodes 1..4096, strictly ascending, all in the graph;
  the owner lies in the tile; records ascending by owner (the ClusterTooLarge pair
  excepted); Cluster flag iff more than one node; a ClusterTooLarge record has at
  least two nodes; flags and decline in range.
- **Approaches.** 1..4096; entry index < entries; status consistent with the entry
  (Used: profile and cross-section; NoProfile: no profile; Tunnel: no profile or
  a tunnel profile (encoding 8); NoCrossSection:
  profile without cross-section); the junction-side end node is one of the
  junction's nodes; no (entry, end) twice; trim finite in [0, max(0, L - 0.5)] (0
  without a profile); absorbed entries ascending, both ends held, not an approach.
- **Rings.** Empty iff declined; otherwise 3..1024 vertices, within 1 km of the
  owner, counter-clockwise and simple (exact predicates), and nested: every road
  bed vertex inside, on, or within 2 mm of the paved ring, every paved vertex
  likewise for the outer ring (decision D34; each layer is mm-rounded on its own).
  At most 262144 ring vertices per tile.
- **Raised table.** With the flag the height is in (0, 0.3] and `raised_node` one of
  the junction's nodes; without it both are zero.
- **Furniture.** Enums and flags in range, bit 3 clear; indices in range; t and
  length mm-exact and bounded; strict order; the node on the junction (junction
  item) or in the graph; a declined item has no extent, a JunctionDeclined or
  Ambiguous item belongs to a junction and is no crossing, a JunctionDeclined
  item's junction is declined. A placed item sits on an entry with a profile and
  a cross-section at a station in [-length, L + length]; a junction item's junction
  is built, its node is the owner and its entry a Used approach. A crossing runs
  Forward with t_from < t_to and length > 0; a line has t_from < t_to, length > 0
  and **spans exactly one lane group of its travel** at its station, recomputed
  from the cross-section (`furniture_lane_groups`, mm-rounded: the acceptance rule
  of design 7.2, enforced at decode); a signal has t_from == t_to and length 0.
- **Provenance.** One record per entry; a Strict record names no decline, a
  completed one a decline code and its entry has a profile. A profile on a
  tunnel stretch is TunnelFloor and a TunnelFloor profile is on a tunnel; it is
  certified at 30 % grade and a 20 m vertical radius (the outer bounds of the
  tunnel options).
  Phase 7a-2 (first half) changes no byte layout: with the design floor on, a TunnelFloor profile is the
  component design floor of `structure_floor.h` (grade at most the de.json `structure.max_grade_per_mille`
  except where the 7a-1 reach handler has to give way), still encoded as before. The served runs
  (encoding 11) are the second half and not yet written.

## Cross-section validation

Hard errors (design section 7.2): record count differs from the entry count;
Absent versus profile mismatch; any enum or reserved bit out of range; band
count outside 1..32; anchor band not a counted band; any ramp or offset length
above ceil(reference length mm) + 1, or the longest start ramp plus the longest
end ramp above that bound (offset ramps included); Hold with start/end lengths or
an end offset, Transition with lengths; a width above 20000 mm or nominal
widths summing above 100000 mm; join kind None with a neighbour or delta;
features unsorted, a station outside [0, L], a node not on the entry's stretch,
length above 50000 mm or height above 300 mm. Trailing bytes, over-size
sections and over-long varints fail like in every other section. A legacy
(encoding 5) tile must carry no cross-section or feature.


Physical attributes and all OSM tags, including directional maxspeed, resolve
from the retained source graph under the versioned class policy. Source ids
and ref indices survive exceptions and rejected profiles. Each stretch is a
single G1 chain; break-before flags are prohibited within a stored stretch.

Validation enforces complete canonical outcomes, finite values, bounded
counts (100,000 entries, 1,000,000 pooled pieces/anchors/cubics), 64 MiB section
bounds, reference extents and joins, node/pair membership, vertical C1 joins,
Bernstein grade bounds and endpoint second-derivative bounds. Truncated,
trailing, forged-count and invalid-profile inputs fail by value.

Derivation first resolves the target roads.graph, then discovers every L0
elev.base dependency for complete ways plus 65 m support margin and the roads.graph
tiles of every node of the tile's ways (stretch context); a second discovery
stage (decision D35) adds the DEM along every bridge incident to those nodes
and the roads.graph tiles of its nodes (the far end of the span). Missing
dependencies, mixed datums, hash/header mismatches and offset overflow fail
the whole derivation before a cache write. Native 1/256 m height offsets are
applied once; output offset is zero and datum is retained. Every dependency
body hash enters the standard server header. Only roads.graph drives output
coverage; DEM provides supporting context.

`BuiltinTerrainDerivers::ordered(false, true)` registers graph and geometry.
`g2m_tiler bake --layers g2m.roads.geom --levels 2` selects this path. Default
terrain-only releases and graph-only opt-in releases retain their identities.

The canonical flat-profile + tunnel-decline fixture has SHA-256
`a453aed52159ea3e3bac6ce41c3e98eaaebaeb57f0cc68004cf66e4d6791a618` as an encoding-7 body
(sections 1-4 as below, empty sections 5 and 6, two Strict provenance records),
`17d9b7c708b1bda9513ae80f8be1255d1f7c7cc1d6977af8e98a24dfd05ee2f9` as an encoding-6 body
(`test_road_geom.cpp` writes both) and
`4dcfcbca39838a8922c2749a9513eae7eecdbb398dec9a81b724d2970ff445f8` as the former
encoding-5 body, which `test_road_geom_xs.cpp` still reproduces from sections 1 and 2.

The release id changes with the encoding: the deriver config hash
(`road_geom_config_text()`) carries `xs=1 enc=7 rules=de:<sha256 of de.json>`
and, since slice 8, `junction=1 furniture=1 completion=1
completion-retry=20/16384 completion-abutment=32/60 completion-ground=40/32
strict-anchor=1 ring-nesting=2mm bridge-far-end=1 ground-ease=8/0.05` - every value of
`served_road_completion_options()` the deriver builds with (retry spacing and
iterations, abutment ground path and walk budget, ground spacing and ramp), the
strict-anchor rule (D30) and the nesting allowance (D34). Terrain-only release
ids are unchanged. Goldens: `testdata/golden/g3xs_golden.txt` (the served
bodies), `testdata/golden/g3j_golden.txt` (sections 5-7).
