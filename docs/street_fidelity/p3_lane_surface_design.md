# Street fidelity P3: lanes and paved surfaces (rewrite of the road join logic)

Status: R6 default switch done (2026-11-27). Branch `claude/road-rewrite` (from main 86ae54a). roads.geom encoding 11
(lane surfaces) is the default; `lane_surfaces` off still serves encoding 10 bit for bit (section 2.9). Decision record:
vault G2M-037.

## 1. Why

Today every OSM way is its own ribbon with its own cross-section (`road_cross_section.h`). Where ways meet, the
sections are repaired pairwise: degree-two joins, the degree-three merge-lane classification, landing offsets, centre
corrections, gore shoulders, tapers, each with refusal reasons and a guard that re-resolves without the rule. Sixteen
stages of this (ROADS 1-16, vault G2M-036) fixed the measured cases and left a structure in which

- the paved surface is never represented: two ways that share pavement each bring their own shoulders, edge lines and
  edge falloff, and a rule has to take them away again (gore shoulders);
- a lane has no identity across a node: lane continuity is re-derived per rule from counts and positions;
- markings are a per-way flag (`marked_right`, edge-line bits), so a line between a ramp lane and a through lane is
  whatever each way's own edge happens to be;
- each new interchange shape needs a new case.

Three defects at the A 66 lane add near 50.116392 / 8.535834 are the acceptance cases and are structural:

- A1: a strip of edge falloff lies inside the pavement between the two continuing lanes and the off-ramp.
- A2: opposite carriageway: the on-ramp carries solid lines into the lanes it joins.
- A3: the B 8 north-west-bound carriageway at the A 66 / B 8 interchange (from the A 66 bridge north-west past the
  Main-Taunus-Zentrum, where the on-ramp from the A 66 joins it) was reported as drawn with 3 lanes where it has 2. Checked
  against the DOP20 imagery (2026-11-22, report r1 "M4b"): 2 lanes south of the ramp join and 3 for about 130 m north of it,
  and every way is drawn with its tagged count, which matches the imagery. No way is drawn with more lanes than the ground
  has, so A3 is withdrawn as an acceptance case. What remains is the taper position: lane 3 is narrowed over its last 60 m
  where the imagery shows it at full width.

## 2. Model

The unit is the lane and the paved surface, not the way. Five layers, each a pure function of the one before.

### 2.1 Lane graph (layer 1)

- A **lane** is (way id, counted-lane index, travel direction) with the tags `resolve_cross_section_base` already
  reads (kind, width, turn, change). That function stays; it is the only reader of way tags.
- At every OSM node shared by two or more road ways, one **matcher** produces **lane links**: (lane in, lane out,
  link kind). Link kinds: `Continue` (one in, one out), `Split` (one in, two out: a lane that widens into two),
  `Join` (two in, one out), `Begin` (a lane that starts at the node with no predecessor: an added lane), `End`
  (a lane that ends: a dropped lane), `Turn` (links through an at-grade junction area; kept for traffic, never used
  for geometry).
- The matcher is one cost assignment, not a classifier with refusal reasons. For a node it enumerates the order-
  preserving assignments of incoming to outgoing lanes (lanes never cross; with at most 32 bands per way and usually
  <= 6 lanes the count is small) and takes the cheapest. Cost terms, all weights in `de.json` (`lane_graph`):
  - turn:lanes tokens against the arm a lane is sent to (through / slight / merge_to tokens);
  - `destination:lanes` / ref and name continuity of the arm;
  - lateral distance between the lane centres at the node in the ways' own free placement (geometry as a cost,
    not as a gate);
  - a price per `Begin`, `End`, `Split`, `Join`.
  Ties break on way ids, so the result is a pure function of the node's star: the incident ways' tags and their
  geometry within `direction_probe_m`. That is tile invariant by construction, like today's join resolve.
- Node classes fall out of the result and are only names for census output: fork, merge, lane add, lane drop, taper,
  plain join. No code path branches on them.
- An **at-grade junction** (the P2 junction rings, `road_junction.h`) is where the matcher finds crossing movements
  (links whose in and out arms are not both one-way continuations of each other). There the lane graph records `Turn`
  links and geometry stays with the junction builder, unchanged.
- **Lateral layout at a fork or merge (R1c).** The lateral cost there does not use the free placement of the multi
  side. The single arm's lanes keep their free lateral positions; each of the k arms on the other side is a block of
  its lanes (own widths, no gap inside the block, arms ordered left to right). The outer pavement edges are
  continuous and the extra width opens at the split: the leftmost block is left-aligned to the single row (left edges
  equal), the rightmost block right-aligned (right edges equal), and a middle block's offset is interpolated
  linearly between those two by arm index. Blocks may overlap or leave a gap. There is one layout and no alignment
  choice; the arms' geometry enters only through their order. So 2 -> 2+1 with through|slight_right continues the
  left lane, sends the right lane to the branch and begins the through's interior lane; 4 -> 2+2 continues every
  lane; a carriageway of equal width with a one-lane link continues every lane and begins or ends the link lane.

### 2.2 Carriageway roles (layer 2a)

At a node with `Continue`/`Split`/`Join`/`Begin`/`End` links between one arm on one side and two arms on the other
(a fork or a merge), exactly one of the two arms is **primary**, chosen by the first criterion that tells them apart
(R1b order):

1. class continuity: the arm whose highway class equals the single arm's class (a `*_link` never beats a non-link
   when the single arm is not a link);
2. ref continuity;
3. direction, only when the two deflections differ by at least `role_deflection_margin_deg`: the straighter one;
4. more linked lanes;
5. the smaller deflection;
6. the lower way id.

The other arm is **secondary** at that node. At a plain join both ways are primary. Roles are per (way, end).

At a fork or merge a lane of a `*_link` arm beside a non-link single
arm begins or ends at `begin_end_link_factor_percent` of the price. turn:lanes at a fork are read ordinally: the
distinct direction groups of the single arm's tokens in lane order (none / through = one group, merge_to_* none) go to
the out arms left to right when their number equals k; otherwise the angle rule applies.

### 2.3 Shared surfaces (layer 2b)

- At a secondary end, the secondary way and the primary carriageway beside it are **one paved surface** from the node
  to the **nose**: the station where the free gap between their facing lane edges reaches `nose_gap_m` (the room
  two shoulders and a verge need; data). The **facing lane edge** is the outer edge of the outermost counted
  non-Parking (driving) band on the facing side, everywhere: the plan's nose, placement (rule 3) and I5 use the same
  edge (ROADS ruling M1, 2026-11-23). A facing Cycle or Parking band is non-counted and absent on an open side (2.7),
  so it cannot define the nose. Rejected: the carriageway edge (counted plus Cycle/Parking bands) for the nose - it
  located the nose where the driving lanes were 3.0 + 1.85 m apart at a facing cycle lane (12 region components failed
  I5 by +1.85 m); measuring I5 on carriageway edges instead failed the same 12 at -1.60 m inside the shared interval,
  where the cycle lane is not served. Region (home-2026-09r1): exactly those 12 -> none, nothing else moved, fm
  fallback 16.28 % -> 14.55 %. The projection guard (rule 4) keeps the paved (carriageway) widths. The search steps `nose_step_m` and is capped at `shared_max_m`; the station
  is **located, not quantised** (ROADS ruling I5 (ii), 2026-11-23, same principle as L_ov in rule 3 (b)): inside the
  bracketing `nose_step_m` segment the free gap is evaluated at every 1 m chain sample (`shared_knot_min_step_m`) and
  the crossing of `nose_gap_m` is interpolated linearly in the bracketing 1 m pair; the primary's open length likewise
  between the two samples' projections. Free geometry only, so it is classification. Rejected: (i) the I5 upper bound
  only before the nose (it would accept a gore opened up to `nose_step_m` too late as built); (iii) a finer
  `nose_step_m` alone (still quantised).
  Rejected (ROADS V2, 2026-11-23): scaling the facing non-counted bands by k(s) = g_lane / (w_p + w_s) before the nose
  - the gore area would have zero area, the k = 1 station would be a second nose definition read from solved
  geometry, and the band ramp would reach past the way-end claim. The open side, the gore polygon and the class-taper
  ramp-in after the nose stand.
- Inside a shared interval the facing side of both ways is **open**: no shoulder, no verge, no edge line, no edge
  falloff, no carve boundary. The pavement between the facing lane edges is filled by the surface builder (the gore
  area). This replaces the gore-shoulder rule and removes defect A1 by construction: an edge can only exist on a side
  that is not open.
- Past the nose both ways have their own full outer bands; the bands ramp in from the nose with the class taper.
- A surface therefore has exactly one left and one right outer edge at every station.
- **No partner on the own way (R2b, ruling Q2).** A secondary whose nearest primary end is another end of the same way
  (a closed way, typically a roundabout ring tagged as one way, paired with itself at a node it passes) has no partner:
  no interval, no claim, no dependency. Counted in the census as `SW-same`.
- **Nose not reached within `shared_max_m` (R2b, ruling Q3).** Two cases, decided from the graph only:
  - (a) **rejoin**: the secondary chain (the chain rule below) ends at a node of one of the
    primary chain's ways. The whole secondary chain is then a **lane group** of the primary's surface: its facing side
    is open over its full length, there is no nose, and it is one component with the primary chain (a collector lane or
    a weaving lane beside the carriageway). The primary chain claims the shared length up to the secondary chain's
    length. No `shared_max_m` claim.
  - (b) **no rejoin** (a service road hugging a carriageway, a branch whose chain stops at a node that is not on the
    primary chain): no shared surface. The node is built by the fallback (2.4; plain separate ribbons at that node) and
    counted with reason `no_rejoin`. No `shared_max_m` claim.
  The R2 rule (claim `shared_max_m` when the nose is not reached) is withdrawn: it tied 400 m of the primary to a way it
  does not share pavement with.
- **Chains (R2c, ruling N1; replaces "follows plain joins").** The secondary chain and the primary chain are walked by
  the same code. At every node a chain follows the lane links of its **facing lane** (the lane on the side toward the
  other chain): `Continue` -> that arm; `Split` -> the target on the facing side; `Join` -> the joined arm; `End` (the
  facing lane drops) -> the next lane inward that leads on becomes the facing lane; then a lane that `Begin`s on the
  facing side of the target becomes the facing lane. A walk against travel (a merge) reads every link reversed. A chain
  ends only at: no outgoing link for any of its lanes (`dead_end`), a node classified at-grade (`at_grade`), the partner
  chain (`partner`: the rejoin of (a)), or `shared_max_m` of chain length. Order: the primary is walked once without a
  partner, the secondary stops on that chain, the primary is walked again stopping on the secondary chain (fixed, no
  iteration).
- **Open intervals (N1 rule 3).** Each interval opens the facing side of every way its chains cover, up to the nose (or
  the rejoin). A way may carry open intervals from several nodes, on both sides; overlapping intervals on one side are
  merged into one, keeping the list of owning nodes. A nested node keeps its own interval; nothing is suppressed.
- **Projection guard (N1 rule 4).** A nose-search sample whose gap is below minus the primary paved width at that
  station is invalid; a node with more than `projection_invalid_max_fraction` (data) invalid samples is built by the
  fallback with reason `bad_projection`. (R2d, ruling P1) The threshold is minus the primary AND secondary paved widths at
  the sample: at the node the two ways overlap by half their summed widths, so the primary width alone was crossed by every
  secondary at least as wide as its primary (53 of 75 region `bad_projection` nodes had reached their nose).
- **To the junction (R2d, ruling P2).** A third outcome next to nose and rejoin, not a fallback: when the secondary chain
  stops at an at-grade node before the nose is reached, or the primary chain stops at one first (also when a nose would only
  be found beyond the primary chain's end), the two ways are one surface up to that node: the facing sides of both chains
  are open from the fork/merge node to that station, there is no nose, the interval is recorded `to_junction` and unioned
  into one component as for a rejoin. The at-grade node itself is not this layer's work. Only `dead_end` and `limit`
  stops remain case (b) (`no_rejoin`).
- **Node angle (ROADS ruling P2', 2026-11-23).** Pass 1 measures the node sample's free tangents with
  `node_tangent_cos` (the dot product of the secondary's walk tangent and the tangent of the primary sample its free
  facing edge projects onto; the one function rule 3 uses for cos(theta)). An end below `surface.shared_min_cos`
  (0.5, moved here from the profile block; one value) is **flagged** `angle_junction` and nothing else changes: walk,
  interval, nose, open sides, claim and dependency stay as without the flag. The flag is no plan class change (the
  plan's fork/merge node count is unchanged); layer 3 treats the flagged interval as a junction (2.4 (b)). Region
  (home-2026-09r1): 716 of 2289 ends flagged; 673 reach rule 3, 655 of them already junctions by the open rate, 18 only
  by the flag (exactly the 18 former `angle` components; their 19 dropped stretches were collinear-opposite ends
  carrying about 0 offset). Rejected (vault G2M-037): (i) the flagged end gets no shared interval (no walk, nose, open
  side or claim) - it changed the served surface at 716 ends (670 of them had reached a nose) to cure 18 components,
  and one passing component merged into an I1 one; (ii) R1 reads the angle from the lane graph's arm chords - not the
  function rule 3 uses, and R1 has no geometry by design; (iii) R1 demotes the pair to at_grade - changes links and
  roles, too wide.
- Rejected P3: count the fallback share only over grade-separated fork/merge nodes. A slip lane at a junction is the same
  pavement defect as a gore; hiding it from the metric hides A1-type defects.
- Rejected alternatives (vault G2M-037): N2 (end the interval at the secondary's stop node: re-creates defect A1 one
  node further on) and N3 (keep (b) as ruled and raise the 2 % limit: most (b) cases were an artefact of the chain rule).

### 2.4 Lateral placement (layer 3)

**Ordering principle (ROADS, 2026-11-23): classify on free geometry, then place.** Every decision about what an end
or interval *is* - the junction test (rule 3 (b)), the extent of a shared interval (its first and last overlapping
sample), the nose search and the angle test (rule 3 (c)) - reads the free geometry only: the fitted reference lines
and the tag-derived free widths, no knot of any rule. The placement rules (the rule-2 node targets incl. the
`Begin`/`End` width-0 tapers, A2's held facing edge, Q-b's node targets, rule 3's -g/cos, rule 4's length budget)
run only inside intervals already declared shared; they never create, extend or remove an interval and never turn a
junction into a shared interval or back. Checked places where a solved value could feed classification: rule 3's
junction / extent / angle test and the Q-a fine-sample gate (both moved to the free gap g_free); not classification
(read after or apart from placement): I5's nose check (the solved gap, an invariant), I4 (ii)'s gate (g_free), the
check's live-interval list (the junction notes), A1 roles (lane-graph links only), Q-b's k0 (cos theta(0), geometry).
(Rejected: classifying on the held edge - placement fed classification, A2 turned 228 junctions into steep 5 m
shared stubs.)

Each way keeps its fitted reference line (`road_reference.h`), with one lane-profile setting: **no corner at a way's interior
junction** (ROADS ruling AA1, 2026-11-24). The fitter splits a way into stretches at every node of degree != 2, also inside the
way, and fits each stretch alone; a stretch end took the extrapolated or end-segment heading, so the frame had a corner at every
interior junction (the T1 frame split, AA0). With `lane_profile_fit_limits` (`smooth_interior_junctions`) both stretch ends at a
junction inside the way take the interior-vertex heading - the length-weighted bisector of the way's own segments, the way's
continuation as far point, as a degree-2 way join already does. Junctions at a way's end are unchanged. Rejected: the chain's
continuation across a different way (the reference is per way and shared by every chain through the node: 204 ambiguous nodes in
the region, three new I5 and one I4). The plan and the old path keep their own limits. Region (home-2026-09r1, on Y3b): fm 691 ->
695 (four passing components newly measured), failing 30 -> 28: 9574617618 shear -> none, 5869442109 I4 -> none.
Its lanes are placed by a lateral offset
function c(s) added to the tag-derived free placement, and by per-band width functions w_b(s). Both are sums of
parts; a part is a C1 function over a knot list, either a **smooth step** between knots (rules 2 and 4) or a
**monotone cubic Hermite** (rule 3, ROADS ruling 3). The values come from a **construction in
dependency order**, not from pairwise repair and not from a numerical optimiser:

1. **Free placement**: anchor and widths from the way's own tags (as `resolve_cross_section_base` gives them).
2. **Primary-primary node** (plain join, or the primary pair of a fork/merge): the world position of every linked
   lane boundary at the node is the mean of the two ways' free positions; each way reaches it with an offset knot at
   the node that decays over `relax_m_per_m * |offset|`, clamped to [`relax_min_m`, `relax_max_m`]. A `Begin`/`End`
   lane has width 0 at the node and its class taper length, but only where the road continues through the node
   (ROADS ruling Q1, 2026-11-23): (i) its way has a pair partner there (a rule-2 group, or a lane-count change along a
   continuing road, at any node degree), or (ii) the end lies in a live shared interval (A2). Elsewhere the lane meets
   the node at full width with no width part, and I2 asks no width-0 boundary of it. One predicate
   (`begin_end_tapers`) serves placement and the I2 check. Region (home-2026-09r1): 1390 Begin/End ends dropped by the
   earlier degree-two-only rule, 60 of them kept by (i) at degree >= 3, 1351 without a taper; shear unchanged (12),
   12 components newly fail I1 closed-side abreast at s 0 where a ramp lane meets a junction-classed taper fork/merge
   at full width (reported, not exempted). **Split/Join (R3 ruling Q1):** at the node the pair of lanes
   shares the single lane's width in proportion to the pair's own widths (integer mm, the remainder to the lane on the
   facing side of the pair), so the pair's outer boundaries are the single lane's; each lane of the pair then ramps to its
   own width over the class `width_change_m`.
   **Same-band groups (ROADS stop 3, option a):** the Split/Join rule is written generally. Every non-`Turn` link
   between lanes of two different ways is an edge; a lane linked to two or more distinct lanes is the single lane of
   one **group**, the lanes it is linked to are its pair, all taken in the single lane's travel frame (a pair lane
   reached through the other travel direction of a `Both` band is mirrored). The group's target for the single lane's
   band is the hull (outer edges) of the pair, widths shared by the integer-mm proportional rule above. A `Split`, a
   `Join` and two opposite `Continue`s onto one `Both` band (a two-way two-lane road meeting a one-band service road)
   all come out of this one path; the paved width step between them is an ordinary width change over
   `width_change_m`, mean at the node. A pair lane that is itself the single lane of another group (many-to-many)
   forms no group: its links stay plain continues and are counted (`tangled`).
   A `Begin`/`End` on a band that the same way end also continues or groups (one travel direction of a `Both` band
   ends while the other continues, e.g. a two-way road meeting a oneway one) starts or ends a travel direction, not the
   band: it gets no width-0 target.
   **Zero relax (R2b, ruling Q1):** a join claims relax 0 when every linked lane boundary on both sides matches within
   `relax_zero_offset_mm` (0.5 mm, data) AND every linked lane's width matches within the same value; otherwise the clamp
   applies as written (so a 1 mm mismatch still claims `relax_min_m`). The width test matters: two ways whose outer
   boundaries agree but whose lane split differs still need a ramp.
   **What a node measures against (ROADS ruling W1, 2026-11-23):** the offset c0 and the width deltas a node's targets
   become are measured on the way's current profile WITHOUT the parts anchored at the way's other end that rule 4 will
   compress (rule-2 ramps, rule-3 class ramp-outs, end ramps: an anchored part that is no transition and no read part,
   beyond its own data stretch). On a way shorter than such a ramp the ramp still carries a value at this end before
   rule 4; measured against it, the node's parts compensated a value rule 4 then removes, and the joint moved by exactly
   that value (all five split groups of V3). Pointwise data parts and transitions stay in. The width deltas are part of
   ruling W1 (ROADS accepted them on the same principle; with c0 alone two continuations got worse, I2 -0.21 -> -0.43 and -0.18 -> -0.36,
   because the width deltas still compensated the far width ramps). Region box (home-2026-09r1), against V2: fm I2
   8 -> 1 (295710017, -0.001 mm rounding), non-fm I2 cured in 13 components (60469452 and fm 507110 now report their old I4 failure), nothing fails anew; falling margins that
   still pass: 27422154 I4 0.0928 -> 0.0923, 544620 I4 0.1118 -> 0.1048, 1949135149 I5 0.2545 -> 0.2500; 560732 I4
   -4.889 -> -4.954 (already on the length fallback).
   **Rule 3 reads its pointwise data the same way (ROADS ruling Z2, 2026-11-24).** The overlap data o = -g_cur / cos
   measures the secondary's current edge without its parts anchored at the far end that rule 4 compresses (W1's set);
   classification (g_free) and d_shift are unchanged. Region home-r1: failing 34 -> 34, no class changes for the worse;
   36140661 I1 -0.518 -> +0.161 and I5 -0.518 -> +0.244, 507009 I5 -0.563 -> +0.246. Both still fail on their I4
   (-1.954 on way 62227915, -2.449), so 36140661 now reports I4 and 507009 stays I1: its I1 -0.646 at dd 40 (tag 5) is
   the primary way-switch case, untouched by Z2. The only margin loss: 61147614 I1 0.2211 -> 0.2176 (passing).
   **What "free" means for rule 3 (ROADS ruling Z4, 2026-11-24).** "Free" for rule 3 is the secondary's raw edge against
   the primary as the interval finds it: the primary's FROZEN edge tpF, i.e. its solved edge with every part it carries when
   rule 3 reads it (a primary read by rule 3 takes no later parts). g_free, g and d_shift below read tpF, so d_shift is 0 and
   the d_p terms vanish: the primary's own rule-2 steps, its rule-3 parts as an earlier interval's secondary and its way
   switches are part of the reference, not data rule 3 carries. In an interval-order cycle tpF is the previous sweep's edge.
   Rejected: the raw surface-plan edge with d_shift carrying the primary's shift (Z2; a rule-2 step at a primary way switch
   past the overlap reached the secondary's data as a step, I4 -4.83 on 286895830); the primary's edge with its rule-2 parts
   only (Z3 tp2; it leaves out the rule-3 parts of a primary that was an earlier interval's secondary, 507110 I4 -7.90, and
   it still steps at a way switch, 507147 I4 -4.29).
   **The nose on that reference (ruling Z4).** For a reached interval the nose rule 3 and I5 use is located on tpF: the
   first crossing of g_free = `nose_gap_m` on the `shared_knot_min_step_m` grid, linear between samples, inside
   +-(the primary's shift at the plan's nose station, |g_free(tpF) - g_free(raw)|, rounded up to `nose_step_m`) of the
   plan's station. No shift there: the plan's station; no crossing in the window: the plan's station is kept. The plan's
   station itself is unchanged (it is the surface plan's business).
   **The claim (ruling Z4-claim).** A located nose beyond the plan's claim (the claim of every secondary leg the plan's
   station reaches, max(relax, nose) + taper; a plain reached nose's claim ends exactly at the plan's nose) is not a
   fallback while its station lies on a way of the interval's own component (after the J2b merges). It is counted
   (ComponentProfile::nose_beyond_claim and the largest forward move past the claim). Only when the located station's way,
   or - moved forward - a way the nose now reaches past the plan's station, lies outside the component: fallback
   `nose_outside_component`. No tolerance key. Rejected: a fallback for any move past the claim (the Z4 experiment's
   nose_outside_claim): it fired on noise, 7 of 12 such intervals moved forward by less than 0.1 m, and 5 passing
   components became fallbacks.
   **The verifier on the same reference (ruling Z4-verify).** Every check that classifies a sample pair as overlapping
   or open on free geometry (I4 (ii)'s pair gate, I5's stations up to the located nose, the landing figures) reads the
   same gap function with the same reference as rule 3, so solver and verifier classify a pair identically.
   Region home-r1 (home-2026-09r1, against 64275f0): fm 677 -> 691, failing 34 -> 29 (fm fallback 5.02 % -> 4.20 %),
   none 643 -> 662, I1 5 -> 3, I4 15 -> 9, I5 4 -> 7; nose_outside_component 0; 356 noses located away from the plan's
   station, 11 beyond the claim (largest forward move 1.990 m). Cured: 286895830, 471124, 507147, 640907, 24639450,
   27240581, 296038838, 3873520224 (I4) and 61153424, 601576693 (I1); 507110 I4 -4.958 -> -0.106, 560732 I4 -4.94 -> -1.06.
   New failures: 552866, 558215, 1038636375 I5 -0.30..-0.37 and 1949135149 I4 -0.465.
   **Known and accepted for now (ROADS, 2026-11-24):** the three I5 cases are the secondary's own node-push ramp-out,
   which the located nose does not touch: the SOLVED gap reaches `nose_gap_m` 3.6-4.3 m before the located nose (552866
   at 6.36 m vs nose 9.95 m, 558215 6.24 vs 9.93, 1038636375 6.99 vs 11.28) and is 4.80-4.84 at the nose, above the
   upper bound. 1949135149 is I4 (i) (tag 4, the last knot segment of the secondary's rule-3 part on a ~9 m way at a
   junction interval), not a pair classification, so ruling Z4-verify does not reach it.
3. **Secondary end (R3 ruling Q4, rewritten by ruling A, 2026-11-22)**: the secondary's lanes are placed against the
   primary carriageway's solved boundary. The facing edge is the outer edge of the primary's outermost DRIVING lane on
   the facing side (on an open side the lanes abut, no shoulder, verge or edge line between them). At the node each
   linked lane of the secondary lies on the lane it is linked to (that gives c(0); without a linked lane, c(0) is the
   rule below at the node). From the node to the open end, sampled every `nose_step_m` plus the located open end itself
   (a sample and a knot of its own when it lies between two samples, ruling I5 (ii)), with g_free(s) the free facing
   gap (free secondary edge against free primary edge; it decides which samples overlap, see the ordering principle),
   g(s) the placement gap (the secondary edge with every part placed so far against the free primary edge; it gives
   the amount at an overlapping sample) and theta(s) the angle between the
   two directions at the sample (cos from the dot product of the two unit tangents, no trig call), all lanes of the
   secondary shift rigidly (widths unchanged by rule 3, no squeezing) by
   - c_s(s) = -g(s) / cos(theta(s)) + d_p(s') while g_free(s) < 0 (0 for the first term once g(s) >= 0), with **no rate limit**: inside the overlap the
     secondary's own centreline is a mapper's connector, so a rate in its frame has no physical meaning; the rate the
     driver sees is the facing edge's in the primary's frame (I4 ii);
   - c_s(s) = d_p(s') while g_free(s) >= 0, except the ramp-out of the residual at d_last' (below), which rounds the
     tangent change at the gore tip outward and never adds overlap,
   d_p the primary facing edge's shift from its free position at the projected station s'.
   Why the d_p tail runs past the overlap (ROADS ruling L3, 2026-11-23): g_free is measured against the FREE primary edge, so
   g_free >= 0 does not mean the solved surfaces are apart while d_p != 0; the tail keeps the facing gap (I1) and the nose gap
   (I5) at their free values. Rejected (L3): end the d_p data at d_last' like the overlap part and ramp out from there. On the
   region (home-2026-09r1, against 67b7f86) it passed all 19 I4 tail cases and removed the 1 m sampling stairs, but 7 components
   paid for it: where d_p moves the primary edge toward the secondary the surfaces overlap (I1: 2), where it moves it away the nose
   gap becomes 3 - d_shift (I5: 3), one ramp-out was cut by the way end (I4), one new merge failed I2; fm I4 25 -> 14, I1 7 -> 9,
   I5 24 -> 28, I2 15 -> 16, fm fallback 16.28 % -> 15.75 %.
   Also rejected (L3b): keep the tail but as two knots (block_m at the data's end slope, secondary_open_m at d_p with slope 0)
   joined by the Hermite. fm I4 25 -> 20, I1 7 -> 8, I5 24 -> 26, fallback 16.28 % -> 15.99 %; the Hermite leaves the pointwise
   d_p by p50 0.000 / p90 0.055 / max 3.506 m over the 823 tails and that made a new I1 loser (1.75 m off where the projection
   switches primary way); 6 tail cases still failed I4. The tail stays pointwise; the tail I4 cases stay fallbacks.
   **Angle limit (ROADS ruling 4, 2026-11-22):**
   - (a) when c(0) comes from linked lanes, the node sample is left out of the angle test and of -g/cos (the link
     fixes c(0));
   - (b) (ROADS ruling (c), 2026-11-23, replaces Q1 of stop 4) an end is a **junction** when its free geometry opens
     faster than `profile.junction_open_rate` (0.5 [assumed], about 30 deg between the ways): with g_free(0) < 0 the
     opening rate is r = |g_free(0)| / L_ov, L_ov the station of the first g_free >= 0, **located** like the nose
     (ROADS ruling d_last', 2026-11-23): on the `shared_knot_min_step_m` samples inside the bracketing `nose_step_m`
     segment, linear in the bracketing fine pair (a crossing inside the first step is fine; on the region 12 ends moved
     junction -> shared and 5 shared -> junction of 2262 against the coarse interpolation); an end with g_free(0) >= 0 and no free
     overlap after the node (L_ov = 0) is a junction as before; an end whose free overlap never closes up to the open
     end has no rate and stays shared. Two straight ways leaving one node always overlap for
     d < (hw_p + hw_s) / sin(theta), so r is about sin(theta). A junction has no shared interval and no open sides: a
     plain end that keeps its lane-linked c(0) at the node (I2 holds there) and decays it as any unshared secondary
     end; not a fallback and not a fork/merge for this layer (out of the fallback numerator and denominator). An end
     with r <= the value is a shared interval; every placement rule applies and shear / angle judge it.
     Superseded: Q1's sample criterion (no g < 0 sample after s = 0) worked only through the 5 m sampling - it called
     everything steeper than about 45 deg a junction by accident and made 30-45 deg ends shared stubs. Rejected:
     (a) keep Q1 on free geometry and let shear judge the steep stubs (a 47 deg stub is a junction; a shear fallback
     is the wrong outcome); (b) count R1's `Begin`/`End` width-0 taper as free geometry (a width target is placement).
     The first form (free c(0), g < 0 only at the node, theta(0) failing `shared_min_cos`) left lane-linked
     right-angle branches placed with open sides.
     **Known limitation** (ROADS, 2026-11-23): one-way links whose OSM line starts with a steep stub across the
     primary's lanes (DOP20 shows real shallow forks at r 0.50-0.54) are built as junction arms with the lane link kept
     at the node and no gore. Making them shared does not give good shared stretches (region census: of the 183
     link/ref ends with r 0.5-0.8 made shared, 38 pass; shear and I4 take most of the rest). The cure is reshaping the
     stub, which is geometry repair, not placement; candidate for R5 (the overlap hosted as lanes of the primary's
     ribbon), not R3. Rejected: a oneway rule (R1 already makes every node with a two-way arm at_grade, so every
     fork/merge-linked end is one-way and the rule separates nothing); every fork/merge-linked end shared whatever r
     (fallback 32.1 -> 63.3 %, 712 of the 778 non-link ends with r >= 0.8 become angle fallbacks); lowering the rate
     to cut fallback (tuning to the metric). The criterion stays r against `junction_open_rate` 0.5 [assumed];
     (ROADS ruling P2', 2026-11-23) an interval the plan flagged `angle_junction` (2.3, node angle) is a junction
     exactly as one by the open rate: nothing placed, no angle fallback. Since ruling 4b's "not a fork/merge for this
     layer" applies to it as well, 15 components whose only secondary ends are flagged left the census denominator
     (region fm components 693 -> 678); the plan's fork/merge count is unchanged. (ROADS ruling P1, 2026-11-23, design
     (b)): a junction interval carries no angle flag, not even one a steep sample after the node set;
   - (c) a sample after the node with g < 0 and cos(theta) < `surface.shared_min_cos`, or the node sample failing it
     with overlap beyond the node: the component takes the fallback with reason `angle`. Since ruling P2' the node
     sample is judged by the plan already (a flagged end is a junction), so (c) fires only for a later sample; region
     after P2': 0 components.
   **Shape (ROADS ruling 3):** the two offset parts (the overlap part -g/cos and the d_p part) are monotone cubic
   Hermite functions through the samples, Fritsch-Carlson slopes: an interior knot takes the mean of its two secants
   when they have the same sign, else 0; per segment both slopes are limited to [0, 3] x the secant (the box inside
   the monotonicity region), so no segment overshoots its knot values - an overshoot would be an I1/I5 failure by
   construction (Catmull-Rom is rejected for that reason). End slopes: at the node the linked lane's own profile
   slope (the primary facing edge's slope for the d_p part; for the overlap part the target's data slope at every end -
   at a lane-linked end the linked lane's heading, ROADS ruling B below, and at a free end the target's data secant,
   ruling 3 as amended by ROADS 2026-11-26; it was 0 there); at the last
   sample of the d_p part 0, at the overlap part's data end d_last' its own data slope (the secant of its last data
   segment). Closed form, + - * / and min only, slopes truncated toward zero to 1e-9, so the same knots give the
   same bits from any tile context.
   **Data end d_last' (ROADS ruling d_last', 2026-11-23):** the overlap part's data stretch ends at d_last', the last
   `shared_knot_min_step_m` sample with g_free < 0 inside the `nose_step_m` segment that brackets the crossing (the Q-a
   samples; a data knot like any other), not at the last 5 m sample d_last: stations are located, not quantised. At a
   lane-linked end whose free overlap closes before the first 5 m sample there is no d_last; the search then runs from the
   node on the same fine samples up to the first 5 m sample (ROADS R6 item 6, `landing_fine_data_end`), so the node is the
   coarse anchor and d_last' the last fine sample with g_free < 0 (skipped when every overlap target in [0, d_last'] is 0).
   On the
   5 m sample the ramp-out started from a push the free geometry no longer needed (region p50 0.71 m, max 7.0 m; the
   nose missed `nose_gap_m` by p50 0.40 m, max 3.0 m). The ramp-out joins at d_last' by value only: the Hermite keeps
   its data slope there, bounded to 0 .. 3 x the ramp secant (0 when its sign differs) so the ramp-out stays monotone.
   **The refinement judges the curve that is built (ROADS, 2026-11-23):** every slope limit - Fritsch-Carlson, the box,
   the end slope at d_last' - is applied before the fit error is measured, and again after each split. (The bound was
   applied after the refinement: the cut end slope bent the last accepted segment under its target, unchecked - the
   I4 (ii) failures at the pair ending at d_last'. Measured, region box with the dependency order below: I4 inside the
   overlap 75 -> 16, I4 fallback 114 -> 57.)
   Rejected: (a) a zero-value knot at L_ov (the whole tangent change, 6-17 deg on links, in one metre); (b) clamping
   the overlap part to 0 at L_ov (a kink); (c) keeping the 1-2 m outward displacement as a design choice (it is an
   artefact of the sample step).
   **Ramp-out:** the class rate `1 / taper.shift_m_per_m` (de.json, read only) applies only to returning the remaining
   overlap shift to 0 after d_last', and the d_p part to 0 after the open end, each by one cubic
   with zero end slopes (the last Hermite segment, length max(2 |v| x `taper.shift_m_per_m`, `nose_step_m`)). There is no iteration. Every sample is a knot; a function with more than `profile.max_knots` knots
   takes the fallback (reason `knots`).
   (Superseded: a forward pass rate-limited by the class rate. Measured on MTZ it lagged the OSM gap shape by 5-15x and
   sent 93 % of the fork/merge components to the fallback; see vault G2M-037, R3 ruling A.)
   **Landing ends (ROADS ruling B, 2026-11-26, vault G2M-037).** *Node end:* at a lane-linked end the overlap part's
   node slope is the target's data slope there - the linked lane's heading in the secondary's frame, less the d_p
   part's built node slope (the target's own data slope when the linked lane cannot be read) - so the centre leaves the
   node parallel to the lane it links to; c(0) is unchanged. At a lane-linked end the secondary's reference heading is
   therefore *not* the lane heading: the reference is the way's own fit, the centre is reference + c, and only the
   centre follows the lane. Census gate h0: |centre heading - linked lane heading| at the node <=
   `landing_node_heading_tol_deg` (1 deg, [assumed]). There is no node arc: a one-sided arc that starts at heading 0
   cannot rejoin a line through the node, and the data-slope start already removes the node break.
   *Free node end (ruling 3 amended by ROADS 2026-11-26, item 4):* at an end that is not lane-linked the overlap part's
   node slope is the target's data secant at the node, read from the same data knots as the lane-linked fallback (the
   first two fine samples after the node, within d_last'), less the d_p part's built node slope; the Hermite's sign rule
   and the 3 x secant box apply to it as to every end slope, and the d_last' arc and `arc_plain` are unchanged. With
   slope 0 the centre left the node parallel to the secondary's reference at the lateral offset c(0), and the first
   data knot carried the whole heading difference: of the region's landings over 20 deg, 121 had that break at the
   node. Rejected: slope 0 plus a one-sided arc at the first corner (it cannot remove a heading difference at the node
   and left the target data by up to 0.52 m inside the overlap stretch: 27 g1 failures). Measured on home-r1 (all 283 free ends): the node break median falls from 20.59 to 3.48 deg, over 20 deg from 148 to 4; landings over 20 deg from 187 to 72 (fork 36, merge 36). One landing newly passes 20 deg (far half 12.4 -> 34.5 deg): the steeper node slope turns the plain corner more, and the d_last' arc's beyond-d_last' slope cap then leaves only a tight T 0.75 m arc.
   *d_last' end:* the corner between the overlap part's data stretch and its ramp-out becomes a two-sided arc - the
   Hermite segment between two tangent points d_last' -/+ T, each carrying the plain curve's exact value and slope -
   of the largest radius R = T / tan(beta/2) that fits (beta: the turn of the centre's heading between the tangent
   points; T on a quarter-knot-step grid up to the room on both sides). An arc fits when R >= `landing_arc_floor_radius_m`
   (1 m, the 7a470b0 floor), it deviates from the plain corner only away from the primary (the overlap part only grows)
   and by at most min(`landing_arc_dev_mm_per_deg` x beta, `landing_arc_dev_max_mm`) (I5's nose tolerance by break
   angle; 17.5 mm/deg, 600 mm, [assumed]), its heading stays between its legs' headings (every secant between the two
   tangent slopes, so it never steepens the profile), and beyond d_last' - where it leaves the shared-overlap stretch
   and I4 (i) judges it against the class limit (ruling K1) - its slope is within that limit or the plain ramp-out's.
   A corner whose 2 m break is at most `join_floor_break_deg` stays; so does one no arc fits (counted: room too short
   for the floor radius, or no arc inside the bounds). Rule 4 moves only knots beyond D and would squeeze the arc's
   far half: when it must compress a way it first restores every arc part's plain corner (`ProfilePart::arc_plain`).
   A ramp-out cap (ruling S3) at or before the arc's end drops the arc too. g1 is restated inside the arc's stretch:
   <= the landing target tolerance plus the arc's deviation tolerance. The two extra fit conditions (heading between
   the legs, K1 beyond d_last') and the rule-4 restore are what keep the fallback table at its baseline: without them
   the arc added 7 I4 fallbacks (a far half squeezed by rule 4 to slope 0.58; a far half at 0.344 over the 1/3 class
   limit). Measured, region home-r1: fallback table unchanged (2070, inner 128); arcs built fork 379 / merge 343 of
   410 / 370 (kept: small 14 / 13, no fit 10 / 12, room too short 0), R min 1.9 / 2.0 m, median 26.4 / 24.6 m;
   721 arc parts survive rule 4; h0 16 of 497 over 1 deg (max 25.6 deg; old node slope 494 over, max 36.5).
   2 m break histogram, bins <= 3 / 3-10 / 10-20 / > 20 deg: forks 7 / 47 / 149 / 207 before, 54 / 191 / 87 / 78
   after; merges 2 / 43 / 128 / 197 before, 48 / 159 / 54 / 109 after.
4. **Length budget (R3 rulings Q3 and Q3b, 2026-11-23)**: a way constrained at both ends. The rule-3 data stretches
   (the knots that follow -g/cos and d_p, up to the last data knot) are **geometry**: placed first at their true
   stations, never scaled, never moved. The authored ramps - the rule-2 width/offset parts, the relax parts, the rule-3
   ramp-out after the last data knot and the rule-3 width tapers - share what is left of the way with one factor f per
   way: a knot at distance x from its end beyond that end's data stretch D moves to D + (x - D) f (slopes / f, so a
   Hermite keeps its curve); node values stay exact. Where the secondary chain ends, its last way carries the whole
   ramp-out (never cut off at the way end) and rule 4 compresses it. A chain stop ends the DATA, not the part (ROADS ruling
   S2, 2026-11-23): when the overlap data reaches the chain end and the chain's last way continues beyond that station
   (an at-grade or partner node mid-way; more than 1 m left, the chain samples being whole metres), the ramp-out is
   placed on that way from there, rule 4 and K1 as above. When the way itself ends at the stop the ramp-out is dropped
   as before (I2 fallback) at a node of degree >= 3; a plain two-way joint never stops the walk but by its limit or a
   lane-link end and is only counted (census PN ramp_o / ramp_p). Region home-r1: 7 intervals placed on the same way,
   2 components to none (the two I2 joints of ruling P4a), no other fallback moved; the stop node is no component node,
   so no I2 joint reads the offset there. A ramp-out never crosses a node of degree >= 3 (ROADS ruling S3, 2026-11-23):
   it ends at the first such node inside it - a chain leg's start node, or a junction on the way beyond an S2 stop -
   with value 0 there; the ramp-out being one segment, only its end knot moves (rule 4's D + (x - D) f), and I4 (i)
   against the K1 limit judges it (census PN cap_o / cap_p). Region home-r1: 18 crossings in 13 intervals before
   (|value at the node| p50 0.007, p90 0.72, max 2.24 m); I2 10 -> 9, one conflict merge less (a component split
   in two passing ones). **Pointwise data is never compressed (ROADS ruling T3, 2026-11-23).** On a way where rule 4
   gives f < 1, a rule-3 offset part whose data tail reaches beyond D (its last data knot farther from its end than the
   blocking extent) has that tail replaced by its class ramp-out from v(D) - one Hermite to 0 over
   max(2 |v| x `taper.shift_m_per_m`, `nose_step_m`), its slope at D the part's own bounded 0..3 x the ramp secant
   (0 on a sign mismatch) - and the budget is taken again; that ramp-out is then scaled like every authored ramp.
   Ways where rule 4 compresses nothing keep their pointwise tail. Region home-r1: 96 parts on 80 ways replaced,
   failing 61 -> 55 of 679 (8.98 % -> 8.11 %); I4 -> none for 2630538876, 30433025, 41819026, 507713, 557971,
   392776649, 60296132, 612414630 (24639450 stays I4, -3.29 -> -0.006). Known cost: 36687472 none -> I4 (-0.036) and
   61153424 none -> I1 (-0.024) - the uncompressed ramp-out reaches farther than the compressed tail did and leaves
   the other end's ramp less room. **Facing ramps on one way join into one transition (ROADS ruling U1, 2026-11-23).**
   On a way where rule 4 gives f < 1 (after T3) and both ends carry a rule-3 offset ramp beyond their data stretch, each
   end keeps its data up to its D, and the ramps (each to 0) become one Hermite from (D0, v0, d0) to (L - D1, v1, d1)
   across the room between them: every facing part keeps its knots before its D, takes a knot at D (its value there; its
   slope scaled so the summed end slope is the data stretch's, bounded 0..3 x the transition secant, 0 on a sign mismatch,
   rounded to 1e-9) and a zero knot at the other D; the parts' Hermites over that interval add to the one transition. It
   is not compressed - I4 (i) against the K1 limit judges it - and the remaining ramps take the budget again without it.
   A rule-3 end ramp without data (smooth-step kind) joins as the Hermite of the same curve: road_smooth_step is quadratic
   on each half of a segment, so knots at its ends (slope 0) and its midpoint (half the rise, slope 2 x the secant)
   reproduce it exactly (ROADS confirmed this reading of "an offset ramp part": the end ramps without data belong in; a
   Hermite-only join cured none of the region cases). D0 >= L - D1 cannot occur here (rule 4 fails `length` first); one-ended ways and width parts are
   unchanged. Dependency: the two ends of a way are solved together only when they are in one component. J2b merges two
   components whose live part supports overlap on a way and solves them again, so facing ramps whose reaches overlap are
   always in one solve; ramps of two components that stay separate do not overlap and U1 does not apply to them.
   Region home-r1: 29 ways joined; failing 55 -> 47 of 678 (8.11 % -> 6.93 %), I4 22 -> 14: I4 -> none for
   2143265242, 2143265244, 2182503165, 287166695, 534709906, 558124, 629119545 and T3's 36687472 (plus the non-fm
   1645509674, 469937065); no class worse. Smallest passing margins left: 298171944 I4 0.084 (was 0.105), 53192712 I4
   0.115 (0.160). Restricted to Hermite parts the rule joined 16 ways and cured none: on 9 of the 10 named ways one end's
   ramp is a data-less smooth-step part. (Rejected, ROADS ruling T2: ending the d_p data before the primary chain crosses a
   node of degree >= 3. Region: 10 intervals capped, failing 61 -> 60, one component net; 557971 I4 -> shear (I1/I5
   -5.62): the overlap part carries a step mirroring the d_p step at the same station (-6.04 against +5.90), which
   cancel in the sum - capping only d_p leaves the overlap step standing, so it would have to cap both; 471124
   I4 -> I1 (-0.044). 286895830 and 471124 stay fallbacks.) Consecutive chain legs on one way make one part with one
   knot list, the boundary knot taken once at the next leg's node station (ROADS ruling T1, 2026-11-23; one part per
   leg double-counted the held end value of the leg before). The data stretches of the two ends overlapping, or
   nothing left for a ramp with a nonzero amount, is the fallback `length` (counted separately); I4 (i) judges the
   scaled ramps. Called after rule 2 and once more per way when its profile is final (below). Every probe that reads
   a neighbour's boundary uses the served lengths.
   **An offset ramp continues across a plain degree-2 joint (ROADS ruling Y2b, 2026-11-23).** Before each rule 4 an
   offset part (not read, not a transition) whose knots reach beyond its way's far end is continued onto the next way
   when that end's node joins exactly two ways of the component with no group and no Begin / End there, the next way
   not frozen: on its own way it becomes a Hermite through its knots ending at the joint with its value and slope there
   (marked a transition - rule 4 neither counts nor scales it), the rest goes onto the next way as a Hermite part of the
   same rule and node anchored at the joint (sign and slope taken into the next way's frame); a Step part is first
   written as its Hermite (S2 / U1 above). The walk repeats up to 8 ways and stops at a node of degree >= 3 (S3). Width
   parts are not continued. Region home-r1: 138 continuations; failing 35 -> 34 (151310824 I4 -> none, plus the non-fm
   625122, 13807901, 833030698, 1975688158 I4 -> none), two passing components merged into passing ones (J2b), no
   margin below 0 that was not. Known not cured: 24639450 (its next way is in another component) and 3873520224 (its
   next way 400199990 is already frozen as a primary; no exception to stale d_p).
   **Order: a secondary reads its primary's final profile (ROADS ruling stale d_p, 2026-11-23).** Rule 3 runs over the
   live intervals in dependency order: a primary before its secondaries, so a way that is secondary in one interval and
   primary in another comes after its own primary (its own interval first). A way's second rule 4 runs right before
   the first interval that reads it as a primary; from then on the way is frozen - no further rule 4 and, in a
   well-ordered component, no further rule-3 part. Ways never read get their second rule 4 after rule 3.
   **A cycle in the order is solved by sweeps (ROADS ruling V1, 2026-11-23).** The intervals that reach each other
   through the dependencies form one cycle set (strongly connected, from the transitive closure of "primary legs of i
   meet secondary legs of j"); sets run in dependency order, ties by their first member in plan order, and inside a set
   by ascending node id (then secondary way id, then plan order) - a pure function of the plan, so deterministic. A
   sweep is a whole construct pass in that order: the first member reads the free primary (no part of a later member
   yet), each later one the fresh parts of the earlier ones; from sweep 2 on, a member also reads the parts the members
   after it wrote in the previous sweep (taken out again right after its rule 3). Sweeps repeat until the largest change
   of any knot value between two sweeps (every part, at the knot stations of both; a different fallback, way set or
   part count counts as infinite) is below `order_converge_m` (0.005 m [assumed]), at most `order_max_sweeps` (4
   [assumed]); not converged is the fallback `plan` as before. A component without a cycle runs one pass, bit-identical
   to the order without sweeps. Census fields `order_cycle`, `order_sweeps`, `order_change_m`; region box: 5 cycle
   components - four converge in 2 sweeps with change exactly 0: these cycles are nominal (the later member writes
   nothing the earlier one reads); one is a real cycle, it drifts (2.54, 2.20, 1.95 m between sweeps, still 1.6 m after
   12, no convergence with a higher cap) and stays `plan`. Cost: only cycle components run more than one pass (here 5
   components, 2-4 passes); whole region census 135.9 / 144.6 s without, 145.9 / 144.5 s with sweeps - inside the run-to-run
   noise. There is
   no second rule-4 pass over a primary after a secondary's d_p part has copied it. (The old order ran rule 4 once
   more over every way after all of rule 3: a primary's Relax ramp, squeezed by its own later data stretch, moved
   after the secondary's d_p part had copied the unsqueezed one - measured v_dp -1.28 against d_shift / cos -0.12.) (Stage 16's bug was the absence of this rule. Rejected: scaling every part by f - it steepens the
   data stretch by 1/f, measured dc/ds 0.478 -> 1.030 at f 0.32.)
   **Blocking stretch (ROADS ruling rule-2 I4, 2026-11-23, option a).** A data stretch blocks authored ramps only
   where it constrains the secondary: the stations with g_free < 0, padded by one `shared_knot_min_step_m` on each
   side (`ProfilePart::block_m`, never beyond the data stretch). D above is that blocking extent. The runs where
   g_free >= 0 - the zero knots between two overlap runs, or before the first one seen from the other end - are free:
   a ramp from the other end may use the way from its node up to the first blocking station. A part's reach ends at
   the zero knot that closes its last nonzero one (a tail of zero knots takes nothing out). Inside a blocking run the
   parts still add to the target, so no ramp reaches into one. `length` stays for no room at all, or the blocking
   stretches of both ends colliding; a ramp that still gets too little shows as I4. (Rejected: (b) reporting
   `length` for a squeezed ramp - the end still fails. Measured, region box: I4 at a rule-2 part 26 -> 17, fallback
   32.1 -> 30.9 %; the three worked Relax ramps got 0.037-0.053 m of their 30 m and now keep all of it.)

Invariants, checked by the census on every surface and asserted in tests:

All tolerances and bounds are keys of the `profile` block of `data/road_rules/de_lane_graph.json` (R3 rulings Q2, Q3, Q5).

- I1 no overlap: lanes of one surface never overlap by more than `overlap_tol_mm`; on a closed side no other way of
  the component is abreast within `overlap_tol_mm`. A live interval is checked at its node, at its samples beyond
  the node, and (ROADS, 2026-11-23: no holes in an invariant) on 0.1 m samples over the last metre before its
  located L_ov, where the ramp-out joins the data. (Y3b, ROADS ruling 2026-11-24) Its samples beyond the node are every
  whole metre up to the located open end, not only the `nose_step_m` stations (tag 4 for both): rule 3's data knots
  sit on the 5 m grid, so an overlap between two of them was never seen. Region (home-2026-09r1, on Z4): one class change
  in 691 fm components, 504306 none -> I1 (+0.040 at dd 40 -> -0.183 at dd 36); failing 29 -> 30 (4.20 % -> 4.34 %).
  For a pair of ways sharing a node (ROADS ruling abreast I1, 2026-11-23) the abreast check starts at the pair's
  located L_ov from that node: the free overlap of the two ways, walked from the node on `shared_knot_min_step_m`
  samples (nearest sample within 1 m along, no angle test - the rule-3 L_ov routine is pure geometry), located
  linearly in the bracketing pair where it reaches 0. A pair with no crossing within the way is abreast all the way
  and is checked from the node on. Pairs sharing no node are unchanged. The inner corner at a shared node is the
  node's surface (junction area or shared interval), not two carriageways abreast.
  (J1, ROADS ruling 2026-11-23) L_ov is a property of the pair at the node, one number: the largest crossing located
  on any walk of either way from that node (every ref at the node, both directions); each way skips [0, min(L_ov, its
  room)] in every direction from the node. A partner way ending under the walk is no crossing: the pair is abreast up
  to that end and the walk's L_ov is there. Rejected: a per-way L_ov (a short stub never crosses within its own length
  and then fails against its partner's junction area).
  (J1b, ROADS ruling 2026-11-23) At a node with a live rule-3 interval the skip is also a property of the pair of
  CHAINS (the plan's `walk_chain` legs, the same continuation rule 3 walks): L_ov = the largest crossing located on the
  walk of either chain against the other chain; a partner way ending inside the walk is no crossing (the walk reads
  the partner chain's next way), only a chain ending ends it (abreast to the chain end). Every way on either chain
  skips its part of [0, L_ov] along its chain, against every way of the other chain; a leg L_ov passes in full skips
  to its way's end (the legs are whole metres). The pair's skip is the union of the J1 node skip and the chain skip:
  the chain skip alone newly failed 6 region components on the junction side the chain does not walk. Region
  (home-2026-09r1): I1 27 (base) -> 18 (J1) -> 15 (J1b). The three left (two pairs sharing no node; one pair of service
  ways that merge at one end and start abreast at the other, forking off a third way at two different nodes) are
  outside both rules.
  (V2, ROADS ruling 2026-11-23, the L2 principle) A closed-side abreast pair off every shared interval (not on the chains
  of a live interval) is bounded by max(`overlap_tol_mm`, its free overlap at the same sample pair): the fallback serves
  the free overlap, the solve may not add to it (`i1_pair_margin`). A pair on the chains of a live interval keeps the
  strict `overlap_tol_mm`. Census `free_overlap_pairs` counts the pairs off shared intervals whose free geometry already
  overlaps beyond `overlap_tol_mm` (the map gap R2 leaves): region 12 pairs in 11 components. Region: fm I1 9 -> 8
  (586611 cured; the other fm I1 are chain pairs, strict by the ruling, or overlaps the solve creates), 9 non-fm
  components cured, nothing worse. Rejected: the same bound for chain pairs (fm I1 9 -> 6) - the strict path stays strict.
  (X2, ROADS ruling 2026-11-23) "On a shared interval" is a property of the STATION, not of chain membership: a sample
  pair is a shared pair only if both stations lie inside the interval's reach on their ways - the chain distance from the
  node to the end of the interval's last part on the secondary chain, ramp-out included, the same distance on both chains
  (`i1_station_in_reach`). Outside the reach the V2 bound applies. Region: fm I1 8 -> 6 (277649146: the failing sample
  lies 3.2 m beyond the ramp-out end; 69360770: 147 m from the interval, at two dead forks), plus non-fm 586617;
  free = solved at all three, nothing worse; `free_overlap_pairs` 12 in 11 -> 16 in 14 components.
  (d) The outer bands of a landing (ROADS ruling Q2, 2026-11-23) are counted, not checked: a landed stretch whose outer
  non-counted band overlaps the through way's is reported (census `outer_overlap_landings`, region 54 landings in 50
  components) and is no fallback. A cap on the landing walk was rejected (vault G2M-037).
- I2 continuity: across every non-`Turn` link the two lane boundaries agree within `continuity_tol_mm` (a group's
  pair's outer boundaries - its hull - against the single lane's band edges; their widths sum to the single lane's
  exactly, in integer mm). (ROADS ruling P4a, 2026-11-23) At a way continuation the bound is max(`continuity_tol_mm`,
  the free step at that joint) - the step the lane edges already have without a profile; the solve may not add to it
  (the L2 principle). Correction of the ruling's premise: the three joints it was aimed at (components 27240578,
  218483074, 544551) have a free step of 0; their step comes from profile parts that end at a non-zero value at the
  way end (P4b), so they still fail.
  (Y0', ROADS ruling 2026-11-23) The integer-mm sum (`split_sum_exact`) is a bookkeeping check on `share()`: each pair
  lane's realized width is taken back to the frame `share()` produced it in (times its I2 frame factor, cos(theta(0)) for
  a Q-b scaled secondary end, else 1) and rounded to mm; it never sums the realized widths (a Q-b secondary is w/cos wide
  at the node, which is geometrically right). The geometric side is the group edge check (tag 3, `continuity_tol_mm`) on
  the realized edges in the primary frame. Region: fm I2 1 -> 0 (295710017: shares 2086 + 2564 = 4650 mm exact, realized
  2168 + 2564; its tag-3 residual at the joint is below 0.1 mm), nothing else moves (`i2_split_sum_exact`).
- I3 width (Q3): a lane the construction gives a width is inside [`min_lane_mm`, `max_lane_mm`], widened to include
  the lane's own free (tagged) width, except inside a taper, and inside a rule-2 Relax width part to the partner's counted free width too (amendment D). Lanes outside the band by their own tags are counted
  separately by the census, never as violations.
- I4 shift rate (Q2, split by ruling A): (i) outside shared-overlap stretches |dc/ds| <= `profile.max_shift_per_m`
  (one value, 2 / `relax_m_per_m`, the peak slope of the relax smooth step); since ROADS ruling K1 (2026-11-23) the
  bound of (i) is the hard limit `profile.shift_max_m_per_m` of the way's class group (motorway, trunk 0.25; every
  other class 0.333, [assumed]), separate from the design rate the parts are built at (`shift_m_per_m`, unchanged):
  rule 4 may compress a ramp up to that limit (a design-rate ramp passes down to f = 0.5 on the 0.333 group). The
  loader rejects a value below `max_shift_per_m` and a class in two groups; (ii) and every other check keep
  `max_shift_per_m`. Region (home-2026-09r1) against J2b: I4 109 -> 39, I5 17 -> 23, I2 70 -> 73; fm fallback
  19.02 % -> 16.57 %, all 1.90 % -> 1.47 %; of the 52 fm I4, 22 pass (one through a merge), 24 stay I4, 6 now
  fail I5 (hidden behind I4 before). Side effect through J2b: cured components serve their parts, so 32 components
  merge into 16 (was 16 into 8); one passing fm component merges into an I4 component, three I4 into I2. The fm I4
  left: 14 design-rate ramps compressed below f 0.5 (too short), 10 with steep uncompressed data (Fp tail), 4 I4 (ii).
  (ii) Inside them (ROADS, binding, R3): the
  rate along the primary's station of (secondary facing edge - primary outer driving-lane edge), i.e. of the solved
  gap, evaluated only between samples whose free gap g < 0 at both, is within max(`profile.max_shift_per_m`, the free
  gap's own rate over the same pair) (ROADS ruling L2, 2026-11-23: where the free gap itself closes faster than the limit
  the fallback serves that same free geometry, so failing gains nothing; the solve may not make the rate worse than free
  and may not exceed the limit where free is under it; region: 507508, 463085, 61153424 pass I4 (ii), 507508 then fails
  I5 (margin -1.75), 25675133 (solved 0.232 vs free 0.203) still fails; I4 39 -> 36, fm fallback 16.57 % -> 16.28 %) (0 by
  construction up to interpolation error; once g >= 0 the facing edge leaves at the link's divergence angle, which is
  no shift and is not bounded - beyond the last g < 0 sample only (i) applies, to the secondary's own ramp-out); the shear (|dc/ds| of the secondary's own sections) is within
  `profile.max_shared_shift_per_m`; beyond it the fallback reason is `shear`. ROADS ruling S1 (2026-11-23, the R-1 principle): the shear is
  measured on the served geometry - the secant |dc|/|ds| between consecutive served stations of the fit stretch (the I6
  sampling: stretch start, every whole metre, stretch end; the mesh is linear between them), each station pair clipped to the
  shared-overlap stretch. A Hermite peak between two stations is not meshed and cannot shear the surface. Region home-r1: shear
  fallbacks 14 -> 4 (28200261 1.07, 6005563309 1.06, 13312037253 1.74, 9574617618 2.47 /m stay); of the 10, 5 pass and 5 show
  the invariant the shear masked (I4 x2, I2 x2, I1); fm failing 70 -> 65. Rejected: the analytic peak (Hermite midpoints and
  every metre) - it judges slopes no quad serves.
- I5 one edge (Q5): at every `nose_step_m` station of an open side before its located open end (ruling I5 (ii)) the
  partner way is abreast (a valid projection) with a facing gap in [-`overlap_tol_mm`, `nose_gap_m` +
  `overlap_tol_mm`]; a closed side is I1's. Since ROADS ruling d_last' (2026-11-23) the located nose station itself
  is checked too (dd <= open). ROADS ruling M2 (2026-11-23): at a reached nose's located station and at the stations
  within one `nose_step_m` before it the upper bound is `nose_gap_m` + `nose_gap_excess_max_m` (1.5 m, data; a wider
  gore, no overlap - pending owner view); further back, and with no reached nose, `nose_gap_m` + `overlap_tol_mm` as
  before, so a gore opened early is still caught; the lower side is unchanged. Rejected: a symmetric tolerance (it would
  accept an overlap of up to 1.5 m at the nose and an early opening anywhere); re-locating the nose on the solved geometry
  (the nose is classification and stays on free geometry). Region (home-2026-09r1, fm): I5 12 -> 4; 8 components pass,
  of which 39050663's now-live parts merge it with 1818072826 (passing alone before) and the merged component falls back
  on shear at 1818072826 (1.09 /m): fm shear 12 -> 13, fm none 593 -> 599. The early openings that pass (e.g. +0.24 m
  9.4 m before a nose) lie inside `overlap_tol_mm`.
- I6 mesh (ROADS V3, 2026-11-23): the served geometry (facing non-counted bands absent on an open side and ramping in
  over the class `edge_band_m` outside it, 2.7) on the way's fitted reference, 1 m samples: no band narrower than
  -`overlap_tol_mm` across the sample chord (negative width) and no band quad with a triangle of signed area below
  -`overlap_tol_mm` x the step where the band is wider than `overlap_tol_mm` (fold). Checked after I1-I5.
  Most failures were tight curves of the whole-way fitted reference (offset > radius), not placement. ROADS ruling R-1
  (2026-11-23): I6 is a meshing matter. The served geometry is meshed per fit stretch (encoding 10's `fit_stretch`
  boundaries: a stretch starts at a segment with `break_before`; the whole-way reference is their concatenation with
  the same limits), no quad spans a stretch boundary. I6 is counted but is not a fallback reason (`mesh` stays reserved).
  Region: fork/merge components failing I6 33 -> 3, all components 1147 -> 53.
A component failing any invariant takes the fallback with the invariant id (`I1`..`I5`, or `angle`, `shear`, `knots`, `length`, `mesh`) as reason.

**Fallback (the only one)**: a component (2.5) in which the construction cannot meet I1-I5, or that exceeds the
component bounds, is built as plain separate ribbons from the free placements (what encoding 10 does at a refused
node) and counted. There are no per-rule guards.

### 2.5 Components and tile determinism (the go/no-go)

Tiles derive independently and must agree byte for byte. The construction of a way depends on its neighbours; the
dependency must have a bounded, tile-independent extent.

- A way end is **anchored** when the way is longer than the sum of the relax / shared lengths claimed at its two
  ends: its two ends are then independent.
- A **component** is the set of way ends connected through nodes (always) and through unanchored ways. All ways of a
  component are solved together, in a fixed order (primaries before the secondaries that attach to them; ties by way
  id).
- **Cycles (R2b ruling).** A cyclic attachment (secondary -> primary dependencies that form a cycle of two or more ways)
  is broken at the cycle's **highest** way id: that way's secondary end(s) whose primary lies in the cycle are built by
  the fallback at that node and counted with reason `cycle`. Deterministic, no role swap. A self-dependency (a way
  paired with itself) cannot occur: it has no partner (2.3, Q2).
- Bounds, data: `component_max_ways`, `component_max_extent_m`. A component over either bound, or one truncated by the
  census window, takes the fallback as a whole and is counted (`over_ways`, `over_extent`, `truncated`); the bounds are
  not changed to fit it. Because the component is a property of the graph, every tile that touches it computes the same
  component and the same result, provided its dependency ring covers `component_max_extent_m` plus the profile margins.
- **Merge rounds (ROADS ruling J2b, 2026-11-23).** The claims (2.4) are a free estimate that decides the first
  partition; a rule-3 ramp-out or d_p part can reach past them. After placement two components conflict when live
  parts of both (a part is live where its knot span holds a nonzero value, widened to the way end on such a side)
  overlap in station on one way; only components without a fallback count (a failed component is built from plain
  ribbons, its parts are never served). The conflicting components of a round are merged by union-find (the result
  does not depend on order; the merged component is the union of ways and nodes, its id the smallest member id, its
  extent the union bounding box's diagonal) and re-solved, to a fixed point, at most `profile.max_merge_rounds`
  (4) rounds. A merged component over `component_max_ways` / `component_max_extent_m` takes the fallback (`over_ways` /
  `over_extent`); a component still conflicting after the cap takes the fallback `plan`. Census:
  `parts_overlap_across_components` must be 0. Tile determinism: parts are placed only on a component's own ways, so
  every tile holding the way holds both components; the ring has to reach the merged component (R5: one more walk
  per round). Region (home-2026-09r1): 16 components merged into 8 in round 1, fixed point after one round, none
  unresolved, largest component 55 ways before and after, components with >= 10 ways 50 before and after, plan 6,
  I2 69 -> 70, I4 108 -> 109, largest merged extent 547 m.
  Rejected (ruling J2b): a rule-3 claim bound from free geometry, (d_last coarse + 5) + max(2 G shift_m_per_m, 5)
  with G the largest free overlap: it held the overlap part in 841 of 842 intervals but was 21x the real ramp-out at
  the median (p90 69.5x), took the largest component from 55 to 128 ways, components with >= 10 ways from 50 to 98,
  plan from 6 to 16 and I1 from 27 to 32; the d_p part has no free bound. Also rejected: the tighter bound from the
  push at the last overlapping sample (3.7x at the median, but it reads the solve, so it is no claim, and missed 2
  intervals by 1.77 m).
- **Ring discovery is R5 work.** A tile finds its components by walking the surface graph from the ways it holds,
  through nodes and unanchored ways, out to `component_max_extent_m`, as extra discovery stages of the same form as the
  tunnel walk. R3 solves components on a whole-region graph (census) and does not need the walk; R5 adds it with the
  encoding-11 bake.
- **Check T1 (R3).** At the B 8 lane drop of A3 (report r1, section "M4b"), a lane that `End`s at a node where the
  imagery shows it at full width up to the nose must not taper earlier than its marking table says. R3 reports what it
  draws there; it is not tuned to pass.
- R2 measures the component size distribution on the home region (L2 x 442-467, y 5409-5453) before any geometry
  is written. Go when p100 fits a ring the bake can afford (today's context ring is the reference) and the fallback
  share is below 1 % of nodes; otherwise the bounds or the anchoring rule are revised first.

### 2.6 Markings (layer 4)

One table, keyed on what lies on the two sides of a lane boundary at a station. No per-way marking flags.

| left of boundary | right of boundary | marking |
|---|---|---|
| lane, same direction, both `Continue` ahead | lane | broken lane line (class pattern) |
| lane | lane that ends, begins, or links to the other arm within `block_marking_m` | wide broken block marking |
| lane, opposite direction | lane | centre line of the class (existing rules) |
| lane | open side (shared pavement, before the lines diverge) | none |
| lane | gore area (boundaries diverged, before the nose) | solid edge, hatched area between |
| lane | outer edge (shoulder or verge) | solid edge line |
| change=no / not_left / not_right tagged | | solid or solid+broken, overrides the rows above |

Defect A2 is the second row: a ramp lane that ends beside a through lane gets a block marking, never an edge line.

**Phase R4 (implemented, measurement only).** The table is its own data file `data/road_rules/de_marking_table.json`
(`g2m.marking_table/1`, ROADS ruling 1), loaded by `load_marking_table` (`include/g2m/layer/road_marking_table.h`).
`LaneProfileSolver::markings` classifies every interior boundary of a solved component; nothing served reads it, roads.geom
stays encoding 10 until R5.

- Side kinds: `lane_through`, `lane_change_end`, `lane_opposite` (counted lanes), `open`, `gore`, `outer` (the side beyond
  the outermost counted lane). A row matches a side pattern (one kind, `lane` = through or change_end, `any`) and a forbid
  pattern; rows are tried in order and the first match wins; a symmetric row also matches mirrored. Rows: forbid both ->
  solid; left only -> solid_broken; right only -> broken_solid; lane/open -> none; lane/gore -> solid; lane/change_end ->
  block; opposite/opposite -> centre; through/through -> broken; lane/outer -> solid. Centre, lane line, edge and gore edge
  carry an `if_unmarked: none` (the gore edge since the ROADS C2 (ii) ruling, 2026-11-26, [assumed]: the row's source is a
  marked-road rule; an unmarked road has no gore edge line. Home box: 199 of the 806 landings with gore samples changed,
  census A/B row `MKUNMARK`).
- Coverage: the loader enumerates every side pair the classifier can produce and rejects a table that leaves one
  uncovered, naming the pair (`marking_valid_pairs`).
- `lane_change_end` within the class group's `block_marking_m` (motorway/trunk 300 m, primary to tertiary 100 m, other
  50 m, all [assumed]) of a way end where the lane has a Begin or End link, or where it continues to the other arm of a
  fork or merge (a Continue/Split/Join from a non-secondary end to a secondary way). Not when its neighbour lane goes to
  the same way: a two-lane exit keeps the lane line between its two lanes.
- Two lanes of different travel directions are both `lane_opposite`, so the centre line is never replaced by a block
  marking. A change tag counts only between two lanes (`change=no` both sides; `not_left`/`not_right` translated from
  the lane's travel direction to the boundary's refs side).
- ROADS ruling 2: `change=no` beats the block marking (row order). The census counts the boundaries where an ending lane
  (End link) forbids its only possible lane change; no special case.
- Open sides from the surface plan's open intervals (junction-node intervals excluded as in R5 serving), gore sides from
  the gore samples of each landing (ordered from the node to the nose): only the monotone opening counts (ROADS gore-start
  ruling) - walking back from the nose, the first sample at or below `overlap_tol` ends it (`gore_monotone_opening`). Each
  sample of the opening is widened by half the 1 m sample step, two consecutive samples of one landing on the same way and
  side are joined over the stretch between them (on the primary the samples land at uneven stations; without the join the
  gore edge broke into 1 m pieces), and a stretch end within one sample step of the end of an open interval it lies in
  reaches that end (the gore is resolved to the sample step only; without it a sub-step open piece sat between the gore edge
  and the outer edge: 141 such pieces in the region, 6 left, all 1.0-1.35 m).
- A sample above `overlap_tol` before the opening is a pre-nose bulge: an R3 solve defect (the facing edges should touch
  there), not a marking fact. No gore side there (open: none on the ramp side, the through way keeps its lane|lane row); the
  census counts the landings with one, the largest gap and its station. Rejected: the first upcrossing (ROADS option c, an
  edge line far before the nose wherever a bulge exists) and a start at a fraction of the full shoulders (option b, a new
  number). The A1/A2 "bulges" of up to 0.67 m seen on the census sheets were not in the solve (the solved gap there stays
  below 0.02 m until 8 m before the nose): the gore polygon's primary points sat on the nearest chain vertex instead of the
  projection foot, so up to half a chain step of along-road offset was drawn as width. The points now sit at the foot and
  the polygon's paired points are exactly the solved gap apart.
- A way's lanes are marked when a counted band has encoding 10's `marked_right`; a way with one counted lane has none, so
  the class `markings_default` stands for it.
- Runs: event stations (ends, `block_marking_m` from each end, open and gore stretch ends), the key at each interval's
  midpoint, integer mm; neighbouring runs of one kind are merged, so a boundary's runs tile `[0, round(length)]`.
- Gore areas: a landing with a gore polygon whose widest solved facing gap exceeds `overlap_tol`; hatched when that width
  is at least `gore_hatch_min_m` (ROADS ruling 3: 2.2 m [assumed], from four gores on DOP20: 2.999 m (A1) and 5.314 m
  hatched, 1.476 m and 0.749 m urban junction lane splits not; the midpoint of 1.476 and 2.999 rounded down to 0.1 m).
- A fallback component gets no runs; its boundaries stay on encoding 10's flags and are counted.

Alternatives considered: per-way marking flags (encoding 10, rejected by design: they cannot describe a run that changes
along a way); the forbid rows after the block row (rejected by ROADS ruling 2); a special case for an ending lane with
`change=no` (rejected by ruling 2: counted instead).

### 2.7 Output (layer 5): roads.geom encoding 11

Evolution of the entry, not a new product:

- `RoadCrossSection` becomes the **lane profile**: bands as today, but `WidthRamp start/end` and `OffsetCorrection`
  are replaced by knot lists (station mm, value mm; at most `kMaxKnots` per function). Each profile part carries a
  **kind flag** (step: smooth step between knots; hermite: cubic Hermite) and every hermite knot carries its slope
  (mm/m, truncated as in 2.4), so a consumer evaluates the part exactly as layer 3 built it (ROADS ruling 3, for R5).
- Per side: a list of **open intervals** (from mm, to mm, neighbour way id). Consumers draw no shoulder, verge, edge
  line or falloff on an open side.
- Per interior boundary: a list of **marking runs** (from mm, to mm, marking kind).
- Per tile: **gore areas** (polygon in mm, hatched or plain) and the lane links of the tile's nodes (for traffic).
- `JoinRecord`, `MergeLaneRules`, the merge trace and the join kinds are removed. `carriageway_edges`,
  `carve_footprint`, `driving_lanes_at`, `boundaries_at` keep their signatures and read the knot lists, so carving,
  the grip raster, junctions, furniture and traffic need no change beyond honouring open sides.
- `road_ribbons.cpp` draws lines from marking runs instead of `marked_right` and edge-line flag bits, skips open
  sides, and fills gore areas. racing_game reads encoding 11 through the same g2m::world ribbon product; its own
  change is the pin and any shader flag that goes away.

- **R5 part 1 (codec):** section 9 of encoding 11 is written and read by `road_lane_surface.h/.cpp`. Its byte layout
  is in `docs/formats/road_geom.md` section 9. An entry is kind 0 (section 3 serves it) or kind 1 (a lane-profile
  record). All values are integers: mm, and Hermite slopes in nm/m (exact). Per tile the section adds gores and the
  touched components with their fallback. The deriver does not write it yet (switch off, goldens unchanged).
- **R5 frame (ROADS ruling, 2026-11-24): option (a), one reference.** A solved way (kind 1) has one reference, the solver's
  whole-way fit (`lane_profile_fit_limits`, smoothed interior junctions, AA1). Its entries are that curve cut at the stations
  of its interior junction nodes; section 3 of those entries holds the free cross-section on that reference, and the knots
  become per-entry stations by exact subtraction of the cut station (no re-map, no residual). Kind-0 ways (fallback
  components) keep the served per-stretch fit exactly as in encoding 10. Carving, junction rings and trims, terrain and every
  other consumer read the entry reference from the tile, so they follow. At a node shared by a kind-1 and a kind-0 way the two
  references are independent fits; the kind-1 way takes the exact step part at the boundary (ruling 1) and E6 checks it
  against the node-side end points as the junction core sees them.
  - Measured on home-2026-09r1, each solved way once (25409 ways, 7188 with interior junctions):
    - Station re-map residual (option b), 22022 deduplicated entries on multi-stretch ways: p50 0.114, p90 1.44,
      p99 4.30, max 11.33 m; 86.8 % over 1 mm.
    - a. cross-track, served fit sampled every 1 m to the closest point of the solver fit (2.12 M samples): p50 0,
      p99 2.72 m, max 8.57 m; 21.1 % over 0.1 m, 9.0 % over 0.5 m.
    - b. Hausdorff to the OSM polyline: solver fit p99 4.29 m, served fits p99 4.06 m, same worst way (10.68 m) in both.
    - c. every anchor node (interior and end, 65652) to the solver fit: 0.000 m.
    - d. heading at interior cuts, solver vs served stretch end (29668): p50 0.014, p99 1.43, max 2.83 rad.
  - Why (a): one frame, and it is the frame every R3 gate was measured in. The move is large but neutral in fidelity (b);
    nodes are exact (c); its cause is the heading at degree >= 3 nodes (d): the solver fit runs the through road smoothly
    (AA1 bisector), the served stretches leave the node on end-segment headings.
  - Rejected: (b) re-map the knots by station onto the served stretch (residual above, 86.8 % over 1 mm); (c) re-map by
    projection (a nonlinear station map changes the Hermite shapes, so it is not exact); (d) re-solve R3 in the served
    per-stretch frame (throws away AA1 and every R3 gate).
  - **Fit reference is the OSM line (owner, 2026-11-24).** On the DOP sheet of way 25458920 the owner judged "both the
    blue and red lines are wrong, the yellow line is right". So positional fidelity is measured as absolute distance to
    the raw OSM polyline (true two-sided Hausdorff), never relative to the served fit. ROADS then ruled that (a) stays a
    principle, but the solver's frame must change: smoothing across an interior junction may not pull the line off the
    road. This pulls G2M-20 (fit exceeds class tolerance) into R5 for the solver frame. Experiment AD measures the
    candidates (X1 tolerance-gated smoothing, X2 turn-angle-gated smoothing, X3/X3t hard corridor); its outcome follows.
  - **Outcome: X3ts (ROADS ruling, 2026-11-24).** The solver frame (`lane_profile_fit_limits`) fits inside a hard corridor of
    `profile.frame_corridor_m` (0.5 m, de_lane_graph.json) around the raw OSM polyline. Interior junction headings are
    smoothed (AA1) only where the smoothed fit stays inside it, otherwise the frame breaks at that node. Non-junction
    vertices are smoothed as before, but the corridor is checked against the raw OSM line, not the smoothed one. No
    relaxation: a stretch that cannot fit takes the rounded fallback, and a component whose way cannot be fitted at all
    takes the geometry fallback. Tests: test_road_reference.cpp "X3t frame" and "X3ts" cases, with recorded sabotages.
    - **Gate (permanent census row):** `FR2 abs_hausdorff_osm_m over_0.5 == 0`, every solved way's two-sided Hausdorff
      distance to its raw OSM polyline. The census also prints `geometry_fallback`, `boundary_crossings`, the per-class
      curvature rows `FR2C` and the way-end join rows `FR2J`.
    - **Raw vs smoothed check (addition 2):** 30000 random polylines with hill-climbing never separated the two checks
      (max 0.4996 m against the smoothed line). The region census with the check against the smoothed line gives 8 ways
      over 0.5 m (max 0.5845 m; tracks, residential, unclassified); the worst one is the test fixture.
    - Region census rows (home box, scope home-2026-09r1):

      | run | R3 fm | failing | geometry-fallback comps | abs H p50 | p99 | max | > 0.5 m |
      |---|---|---|---|---|---|---|---|
      | baseline 3e36e3d (no frame corridor) | 695 | 28 | 1 | 0.264 | 4.293 | 10.676 | 9236 |
      | X3t (junction rule only, smoothed check) | 695 | 31 | 80 | 0.117 | 0.484 | 0.500 | 0 |
      | **X3ts (this commit)** | 695 | 32 | 78 | 0.123 | 0.487 | 0.500 | 0 |

      X1, X2 and X3 rows: vault G2M-037. R3 class changes against 3e36e3d: new 5 I5, 3 geometry (the geometry fallback,
      cause A), 1 I4; 1 I1 -> I4; cleared 2 I5, 1 knots, 1 shear. Totals: I1 3, I4 9, I5 10, geometry 3, length 2, plan 2,
      shear 3.
    - **Known limitations of the frame:**
      - Cause A: a non-junction vertex turning more than 96.4 deg cannot be rounded inside 0.5 m at the 1 m minimum radius
        (r(sec(theta/2) - 1) > 0.5 m), so its way does not fit and the component takes the geometry fallback (76 components).
      - Cause B: 4 components whose corner tangents are longer than the segment ("overlapping rounded corners").
      - End-node variant of A/B, fixed by the join rule (ROADS rulings 2026-11-25): where a way's join-headed clothoid
        leaves the corridor, the rounded fallback used to ignore the join heading and kink the frame at a plain way-end
        join (S1k in test_road_lane_profile.cpp, now a real assert). The fallback now meets the join heading with one
        clothoid transition onto the end segment, inside the corridor of the raw OSM line:
        1. It takes the largest radius that fits. If that radius reaches the class radius, it is used.
        2. Otherwise the join's TOTAL break decides: the angle between the two raw end segments, the same for both sides
           whatever the way order. A total break up to `join_floor_break_deg` (3.0 deg, de_lane_graph.json, [assumed])
           is kept as a break on both sides (`join_small_breaks_kept`). A larger one takes the largest fitting radius
           down to the 1 m floor (a floor arc). If nothing fits at 1 m, the break is kept and counted
           (`join_heading_breaks`).
        The census rows: FR2J (`new_over_3deg`: the base fit runs through, X3ts breaks by more than 3 deg), FR2C (per
        class: floor arcs, small breaks kept, join breaks), FR2JS/FR2JT (heading continuity at traced joins). Home region,
        13612 degree-2 way-end joins:

        | run | x3ts over 3 deg | new over 3 deg | motorway / trunk / primary new | R3 fm | failing | geometry-fallback comps | abs H p50 |
        |---|---|---|---|---|---|---|---|
        | X3ts 7944290 (no join rule) | 5066 | 1973 | 3 / 6 / 12 | 695 | 32 | 78 | 0.123 |
        | join rule, per-side break (rejected) | 1025 | 31 | 2 / 1 / 0 | 694 | 33 | 78 | 0.210 |
        | **join rule, total break (this commit)** | 998 | 33 | 0 / 0 / 0 | 694 | 33 | 78 | 0.211 |

        The 33 new breaks are service 17, track 10, residential 4, tertiary 1, service|track 1: OSM corners of 3.6-62.4 deg
        where nothing fits at 1 m; the kept break equals the OSM turn. Per-class curvature (FR2C, 7944290 -> this commit):

        | class | ways below class min | pieces below | min radius m | floor arcs | small breaks kept | join breaks |
        |---|---|---|---|---|---|---|
        | motorway | 37 -> 82 | 334 -> 406 | 62.5 -> 2.9 | 68 | 73 | 2 |
        | trunk | 28 -> 61 | 149 -> 201 | 31.2 -> 6.9 | 51 | 11 | 5 |
        | primary | 80 -> 153 | 823 -> 972 | 6.2 -> 1.2 | 87 | 22 | 9 |

        ROADS gate: ways and pieces below class min may rise by at most the number of floor arcs on that class (two pieces
        per arc). A floor arc at a join whose break was already above 3 deg replaces an existing kink. The per-side rule
        was rejected because two sides below 3 deg each added up to more than 3 deg at the join (motorway 3.43 and 3.05 deg,
        trunk 3.27 deg). R3 class changes against 7944290: component 558998 none -> I5, 1028001783 I1 -> I4.
      - Heading continuity at traced joins (FR2JS, a known R3 limitation): 11 traced joins, 10 over the 0.02 m tolerance,
        max 0.1835 m, all on link classes. The exceedance does not depend on the frame: nearly all sit on sides with no
        transition (FR2JT), so the join rule neither causes nor fixes them.
      - Cause A (above) stays parked: 76 components, nothing implemented.
      - `boundary_crossings` (solved boundaries that cross) is counted, not gated.
      - No design speed in the data: a lateral-acceleration check on the fitted curvature (FR2C) has no input. Not invented.
- **R5 D1 (deriver core):** `build_road_geom_tile` takes `RoadLaneSurfaceOptions` (off by default: the tile is byte-identical
  to before). On, `solve_lane_surfaces` (`road_lane_serving.h`) runs plan, solver, merge rounds and marking table over the
  context graph; every way of a solved component is fitted with `lane_profile_fit_limits`, its strict entries carry the free
  cross-section in section 3 and `lane_surface_record` in section 9: the parts cut at the entry's cut station (the sum of the
  way's earlier stretch lengths, as `RoadReferenceBuilder::fit` sums them), the open intervals clipped, the marking runs
  clipped to [round(cut), round(cut) + round(length)] mm and re-tiled. A cut keeps the knots that bracket the entry (format
  change, `docs/formats/road_geom.md` section 9: only the first knot may lie before the entry, only the last beyond it; the
  first station is an svarint), because a smooth-step or Hermite segment cannot be split exactly at a cut; a part constant on
  the entry keeps one knot, a part zero on it is dropped. Gores are kept by the tile that owns their node; the components of
  the tile's ways are listed. A component with a node outside the context is truncated and takes the plan fallback (kind 0)
  until the ring walk (D2) widens the context. Tests: test_road_lane_serving.cpp SV1 (off = before, on without links = only
  the encoding differs), SV2 (records equal the whole-way solve within 1.5 mm at every metre, round trip);
  test_road_lane_surface.cpp LS3 bracketing-knot rejections.
- **R5 D2 (ring walk, two-component ways):** `RoadGeomDeriverOptions::lane_surfaces` switches the deriver to encoding 11 (off:
  deriver, config text and tiles as before, 24 discovery stages; on: 48, and the config text adds the lane rule files' hashes).
  After the tunnel walk, `lane_surface_dependencies` adds every roads.graph tile within 2 x `component_max_extent_m` +
  `shared_max_m` (1500 + 400 m) of the bbox of the tile ways' nodes, repeated until a round adds nothing: a component's claimed
  geometry fits the extent bound, so two rounds of that reach cover every component touching the tile, plus the shared-interval
  search. An anchored way whose ends lie in two solved components is served by both (ROADS ruling D2, 2026-11-25; decision
  record in `docs/formats/road_geom.md` section 9): the union of parts and open intervals (disjoint after the merge rounds), the
  start side's marking runs up to the midpoint of the anchor gap and the end side's after it (one run across where they agree),
  component ids in way direction, at most `max_record_components` (2, limits data). A solved + fallback pair lists the solved
  side only. Disagreements inside the anchor gap are counted (census `MKSPLIT`, gate 0). Gore stretches and counted open
  intervals are per way, not per component (ROADS C2 ruling, 2026-11-26): every component's markings read the union of
  all solved components' lists for the way, an open interval decided by the solved component holding its node
  (`way_edge_stretches`; test_road_marking_table.cpp M10). Tests: test_road_lane_serving.cpp E7
  (two tiles serve the shared ways byte-identically; tile 0 fetches tile 2 only with the walk: the recorded sabotage, walk off,
  fails here), E7b (two solved components: disjoint parts, summed profile, one run across the split, two tiles agree), E7c
  (solved + fallback); test_road_lane_surface.cpp component-count rejections. On synthetic graphs a component's parts are local
  to its junctions, so a far tile did not change tile 0's bytes in any variant tried; the walk is a guarantee by construction.
- **R5 D3 step 1 (consumer evaluator):** a consumer must reproduce `served_boundaries` from the record alone. Two inputs were
  missing from the D1 record: the class edge band (the facing bands' ramp length), and open intervals of the way lying just
  beyond the entry, which still ramp it within one edge band. The record gains `edge_band_mm` (0 when no open interval reaches the entry's window [-edge, length + edge], so the validator's "edge band without an open interval" cannot occur) and
  keeps open intervals clipped to [-edge, length + edge] (from now an `svarint`). `lane_surface_boundaries`
  (`road_lane_surface.h`) evaluates it; the consumer API takes the record as an optional argument. Encoding 10 is unchanged
  (goldens identical). Tests E8 (record vs solver <= 1.5 mm, API exact, sabotage open sides dropped > 0.5 m), LS3 window and
  edge-band rejections, LS3b round trip of an interval before the entry.
- **R5 D3 step 2 (record read directly, junctions, free ends):** the evaluator object is gone: `lane_surface_boundaries` reads
  the record through `lane_part_value` (allocation-free, bit-identical to `lane_part_function(p).at(s)`, LS3b; one segment
  formula `knot_segment_value` shared with `KnotFunction::at`), so the noexcept per-point consumers need no cache. The deriver
  builds section 9 before the junctions, and the junction carve and the road surface pass `lane_record_of(tile, entry)`.
  ROADS ruling 1 (plan item 3), applied to every free end (a way end not linked in any of its solved components, a fallback
  node included): the entry keeps encoding 10's join ramp as exact step parts (`keep_join_ramps`; Hold / Transition offsets and
  band-count mismatches counted, not translated). Test E6: mixed tile, edges at the free end identical to encoding 10 (0.0 m),
  sabotage (kept parts dropped) 1.87 m.
  Amendment B (ROADS ruling, R6 item 9): an aux lane (`resolve_lane_cross_section_base`) makes the served base narrower than
  encoding 10's. At a free end the kept width ramp is taken against the served base, d = encoding-10 end width - served
  width, so the end meets the kind-0 neighbours exactly. Its length is encoding 10's ramp where it has one, else
  relax_m_per_m x |d| clamped to [relax_min_m, relax_max_m], rounded up to the station step and capped by the entry length
  (counted as `aux_capped`). The ramp sits on the aux band and its shoulder only, so the boundary to the through lanes does
  not move. Without an aux lane the served width equals encoding 10's and d is today's, bit for bit. Home box: 20 kept aux ramps, 0 capped. Test E6c (a free end without an encoding-10 ramp: widths at the end
  equal encoding 10's to 1e-15, the inner boundaries unchanged, nothing beyond the relax length; sabotage, the kept parts
  stripped, misses by 0.5 m).
  Amendment C (ROADS ruling 2026-11-29, CLIP option A; amends ruling B1 of 2026-11-25): a kept Hold / Transition piece that touches the free
  end's node and ends inside the entry no longer returns to 0 in one station step when that step to the solved side at the clip point
  passes the gate (`value_step_mm` + `kClipStepSlackMm`, 1 mm). The piece is not written; its shift is kept AT THE NODE (station 0 / L,
  edge-continuous with the kind-0 neighbour) and blended to the solver value by the way-end join part d (1 - S(s / a)), d = encoding-10
  shift at the node minus the solver offset there, a = relax_m_per_m |d| clamped to [relax_min_m, relax_max_m], rounded up to the station
  step and capped by the room to the next piece / the entry. No new literal. Peak lateral slope 2 |d| / a (smooth step); above
  `LaneProfileRules::max_shared_shift_per_m` (1.0) the blend is refused, today's clip step stays and the piece is listed as a clip residual
  (`HoldPiece::blend_refused`). Tile-invariant: it reads only the entry's own record and encoding 10. Why: dropping the piece (option B) moved
  the 1.5 m step to the node join; blending from the clip point left the node edge off the neighbour. Measured: Hessen way 152309696
  (component 401565999 falls back on `shear` 1.2477 > 1.0, so its neighbours stay kind 0): 1.5 m over 30 m, peak slope 0.1, the CLIP row
  is gone, the node edges are unchanged. Test SV5 (recorded sabotage SA59).
  Amendment D (ROADS ruling 2026-11-29, item 13a; I3 widening): the I3 band is widened to the partner's counted free width over the stations
  of a rule-2 Relax width part (not a taper). Such a part moves the boundary between two primary ways of different counted width
  toward each other, so at their node the constructed width lies between the two free widths; the way's own tag knows only its own.
  `ProfilePart::partner_m` records the partner's counted width (continuation: the other side's `width()`; a group's single lane: the
  outer lane's); inside the part's knot span lo = min(lo, partner), hi = max(hi, partner). Outside such parts and inside tapers nothing
  changes; the construction is unchanged, only the checker's bound. Measured (item 13): all 37 Hessen / 4 home I3 fallbacks were of
  this kind (constructed width above hi, never below lo). Test I3-13a (recorded sabotage SA60).
  Amendment E (ROADS ruling 2026-11-29, item 13b; room-weighted relax width target): rule 2's continuation target at a node between two
  ways was the midpoint of the two edge positions. When a way's relax part is short (a 2-6 m stub between ways of 3 and 8 m, relax length
  scaled by rule 4 to the way's room) the half-difference ramps over that few metres: edge rates of 0.5-1.5 m/m. The target is now
  `ea + w (ec - ea)`, w the weight of way c: one weight per linked pair of ways, from each side's capacity `shift_max_m_per_m x relax
  room / 2` (relax room = the part's relax length after rule 4; shift_max_m_per_m 0.333, motorway/trunk 0.25, NOT the 0.1667 half rate).
  A node whose half difference both sides can absorb keeps the midpoint bit for bit; otherwise the side with room takes the rest
  (`cap_a / M` or `1 - cap_c / M`), and when neither can, the weight is the ratio of the rooms. Ends that also sit in a group, a
  begin/end taper or a second pair, and ways inside a shared interval, keep the midpoint (a per-band or per-way weight broke I2 in four
  components and I4 in a fork/merge). Measured (home + Hessen, 46 components with a width rate above 0.333 before): 5 + 11 components
  change, no fallback status flips, no component's max edge rate gets worse (e.g. 604256: 1.446 -> 0.718; 760656599: 1.548 -> 0.667;
  31383411: 1.076 on the stub -> 0.185, the long side 0.108 -> 0.198); golden g3xs11 tile 464.5428 and `all` move (one byte).
  Known residual: 12 components / 1.9 km (home) and 26 / 4.3 km (Hessen) still carry a non-taper relax width part above 0.333 m/m
  (stubs between two ways whose combined room is below half the width difference; real squeeze). They are solved, not fallbacks. No
  width-slope check exists in I4 (dropped by ruling). Test I4-13b (recorded sabotage SA61).
  Known coverage gap (ROADS ruling 2026-11-29, item 13 Step B): rule-3 ramp-outs of a secondary on a short connector (7-50 m, landing
  shift 2-8.75 m, needed slope 2d/L above the I4 bound 0.333 / 0.25) stay fallbacks: 69 components / 21.9 km in Hessen (home 9 / 2.5 km),
  all other margins passing. Neither "blend over the way's own length" (already today's rule) nor "continue onto the neighbour"
  (a linked far end for only 18 of the 69) is adopted; only a ruling on a partial return at an unlinked far end or on the landing
  distance would reach them.
  Amendment F (ROADS ruling 2026-11-29, item 14; capped landing): a rule-3 decay landing (the ramp-out part of a secondary, data_m < 0)
  whose peak slope 2 d / room, after rule 4 squeezed its length to `room`, is above the way's class limit `shift_max_m_per_m` has its shift
  reduced to `d_fit = shift_max_m_per_m x room / 2`, so the ramp-out runs at the limit and I4 passes. No new data key. It runs right after
  the second rule-4 pass in `construct_pass`, for the ways that are not frozen (a frozen way is already read as a primary edge by an earlier
  interval and takes no later part, so it is never capped) and for parts outside a shared-overlap stretch (I4 (ii) measures those
  differently). A landing that fits is bit-identical. The cost is a mismatch at the node: the secondary's primary-side edge stands
  `d - d_fit` away from the primary's outer edge (home 9 landings, median 0.82 m, max 1.94 m; Hessen 70, median 1.29 m, max 3.97 m, all above 100 mm),
  the same figure the fallback ribbon leaves with its full `d`. It is a residual class, not a failure: `ComponentProfile::
  capped_landings` (not serialized) and the census rows `CAPL comp way node end d_mm d_fit_mm gap_mm room_mm` plus `CAPLTOT`. Where the capped end
  is a joint with a further way that keeps the full shift, the joint steps by the gap and I2 reports it (3 Hessen components, I4 -> I2).
  Not covered, still residual: landings that are data-stretch parts (stacked landings at one end, 7 ways) and ramp-outs on frozen ways.
  Test I14 (recorded sabotage SA62).
  Amendment G (ROADS ruling 2026-11-30, item 15; corner last resort): a way whose reference fit failed on "road reference: rounded corner
  corridor" put its component on the geometry fallback (77 home, 54 Hessen components: field/forest track and service-road right-angle
  to near-hairpin corners at an interior vertex). Now, only after EVERY rescue of the stretch has failed (vertex smoothing, class-radius
  halving down to 1 m, chord-bound relaxation), `RoadReferenceBuilder::fit_stretch` runs one more fit at the 1 m floor radius with
  `ReferenceFitLimits::corner_last_resort_m` (data key `corner_corridor_last_resort_m`, profile block of `de_lane_graph.json`, [AS],
  0.75 m shipped, optional: absent or 0 = today's behaviour bit for bit) as the largest fillet deviation R(1 / cos(turn / 2) - 1) a
  corner may have; at R 1.00 m that is a turn up to 110.3 deg. The radius stays 1.00 m (a smaller one folds the inner edge). A fit that
  passes today never reaches the pass, so it is bit-identical; "overlapping rounded corners" (trims longer than the segment) and a
  hairpin (a turn within 1e-6 rad of 180 deg) are not relaxed. The decision lives inside the shared builder entry both the lane-profile solver
  and the tile deriver call with the same `lane_profile_fit_limits`, so one way gives one answer in both (stateless, no per-way flag
  or id list in the plan; a relaxed fit only in the solver made the deriver's tiles fail with status 500 in the experiment). Accepted corners
  are listed in `RoadReferenceLine::relaxed_corners` -> `ComponentProfile::relaxed_corners` (not serialized) and the census rows
  `RELC comp way x y turn_deg deviation_m` plus `RELCTOT`. Measured (home / Hessen sub-box): 46 / 41 corners on 40 / 35 ways, median deviation
  0.57 / 0.55 m, max 0.748 m (today's limit at the 1 m fillet is the 0.5 m frame corridor); 45 / 39 geometry components solve
  (class none, no other fallback), residual 33 / 15 components still geometry (corners needing more than 0.75 m, or overlapping
  corners); the built surface shows no negative band width at an accepted corner and inner-edge folds like at the corners
  that pass today (none of the 45 / 39 newly solved components has a negative band width; all have I6 folds, counted, not failed, ROADS R-1; 1358 of 14141 home components have folds today). D = 1.40 m would solve 26 / 6 more components at up to 1.36 m off the line: a data
  change for after the test drive. Tests I15 (three cases, recorded sabotage: relaxation inside `rounded()` at the first attempt fails the
  "passing corner stays identical" scan).
  Amendment H (ROADS ruling 2026-11-30, item 16; rule-2 relax parts squeezed past the I4 (i) limit): rule 4 scales every end's rule-2 relax
  part by one factor f = avail / (r0 + r1); a short way whose two ends each claim more than half of it got a relax part whose peak slope
  2 d / len passed `shift_max_m_per_m` (I4 (i), tag 2) although the way had room the other end did not need (pattern B), or whose room
  beyond the other end's rule-3 landing was shorter than the part (pattern C). Now, in `apply_length_budget`, only for a part the I4 (i) test
  itself calls violating (`i4_slope_margin(limit, slope) < 0` on the stations the check samples - one shared helper pair
  `i4_part_stations` / `i4_metre_stations`, not a second comparison): V-B gives the part the length at which it sits at the limit
  (a hair over, so rounding does not put it above), taken from the room the other end does not need (that end shrinks to its own need:
  an offset part to its length at the limit, a width relax part to 2 d / limit, any other part keeps its length); two violating ends
  share the room in proportion to their needs. V-C, where the room beyond the other end's data stretch (L - data_o - data_e) is shorter
  than that length and the other end has a rule-3 landing, drops the relax part and adds its end value to the nearest knot of the
  landing with the largest blocking extent (the ramp absorbs it), then reruns the budget. A part within the limit is untouched
  (uniform factor, bit for bit); no data key. Records: `WayProfile::relax_fixes` -> `ComponentProfile::relax_fixes` (not serialized, not
  part of a profile's identity) and census rows `RLXF comp way variant end d_mm len_before_mm len_after_mm slope_after` plus `RLXFTOT`.
  Measured (home / Hessen sub-box): newly solved 3 / 5 components (home 507110, 36140661, 507009; Hessen also 519459 and 480748;
  7.1 km on the Hessen set), 611939 changes class shear -> I1 (m4 -15.9 -> -0.02), 519577 / 630739259 / 1524605973 / 132498124 /
  256574851 improve their I4 / I1 / I2 margin without leaving their class; nothing solved before changes, nothing newly falls back,
  every other PC / PW / PS row identical. Residual: B 256574851 and 132498124 (the other end's width / relax claim leaves too little
  room), S2 611939 (now I1), 561830, 563665 (rule-3 landings, shear), pattern A (parked), D / S1 / S4 / E and the tag-4 landings.
  I4 (ii) note: a facing-edge rate slightly above `max_shift_per_m` (519459: PS column 0.168 against 0.167, unchanged from before this
  change) is not an overshoot: the bound of a pair is max(`max_shift_per_m`, the free gap's own rate over the same pair) (ruling L2);
  the census PS column prints the raw rate. Tests I16 (three cases, recorded sabotage: acting on every relax part, `viol = rr > 1e-9`,
  fails the passing-today case).
- **R5 D3 step 3 (the other tile consumers):** furniture (`furniture_lane_groups` takes the record; crossing / signal edges;
  the decode-time line-span check reads the decoded record), signal plans, the road envelope and the terrain carve pass
  `lane_record_of`. The carve's merged tile copies each chosen entry's record (a way's record is the same in every tile, E7).
  lane_graph, surface_plan and lane_profile keep reading the base cross-section: they are the solver's inputs. Test E6b.

### 2.8 Known R3 limitations (parked by ROADS, 2026-11-24)

1. **The bend at B8 (way 697211523).** Rule 3 turns the secondary's heading back over the transition way: it overshoots
   and comes back.

   Three attempts were made, all rejected:

   | run | fm | failing | I1 | I2 | I3 | I4 | I5 | knots | length | plan | shear | turn-back on 697211523 |
   |---|---|---|---|---|---|---|---|---|---|---|---|---|
   | baseline 3e36e3d | 695 | 28 | 4 | 0 | 0 | 8 | 7 | 1 | 2 | 2 | 4 | 1.36 m |
   | AC1: a single monotone blend in place of the two compressed relax parts | - | - | - | - | - | - | - | - | - | - | - | earlier and further (turns back at +15.5 vs +21 solved, free +25; peak slope 0.0736 vs linear 0.0491) |
   | AC2 | 695 | 32 | 5 | 0 | 3 | 8 | 7 | 1 | 2 | 2 | 4 | - |
   | AC2b | 695 | 40 | 4 | 14 | 0 | 7 | 6 | 1 | 2 | 2 | 4 | 2.73 m |

   - AC1 was measured on the way alone, with no region census. Its premise was that the reversal comes from the
     compressed relax pair. It does not: the free OSM line already turns back, as an arc of about 1.2 m against the two
     straight lines.
   - In the region, 74 (component, way) pairs carry compressed rule-2 relax parts at both ends:
     - 31 have opposite signs (16 of them in fm components);
     - 43 have the same sign, i.e. a bulge (25 in fm components).
   - AC2 added a new I1 (component 251192132) and 3 I3 cases.
   - AC2b failed on 14 I2 group edges.

   **Finding:** the short way's own OSM line is 1.4-1.7 m off the neighbours' line (vertices -5.29 / -3.54 / -3.89 m
   from line A). So offset-only rules either move the long ways (3e36e3d) or double the turn-back (AC2b, 2.73 m). A
   later fix would have to change the reference line of transition ways, not their offsets.

2. **Bend overlay, component 507508 (I5).**
   - Ways: 155798153, 155798158, 23712061 (the bend's red piece), 248251648, 589699372, 8602229.
   - The failure is at the fork at node 771738173 (primary 248251648, secondary 4811557).
   - At the located nose (16.12 m) the solved gap is 5.10 m. The free gap there is 3.006 m with no primary shift, so
     the secondary is pushed 2.10 m outward.
   - The I5 margin is -0.603 against the 4.5 m upper bound. This is the same kind of case as the three accepted I5
     cases listed under rule 3 ("Known and accepted for now"). It was I5 at baseline and passed only incidentally under AC2b.

3. **Pre-nose bulges.** The gap rises before the nose and falls again:

   | component | secondary way | node | station | gap |
   |---|---|---|---|---|
   | 33432515 | 2700636792 | 1076986938 | 47.254 m | 1.807 m |
   | 392776649 | 392776649 | 34248410 | 4.000 m | 0.472 m |
   | 482636 | 2053307537 | 1272524460 | 6.000 m | 0.259 m |
   | 601576693 | 601576693 | 396813644 | 6.000 m | 0.257 m |

4. **Fit tolerance (a defect in main, HyDPP G2M-20).** Both reference fit paths leave the OSM line by more than their class
   tolerance (0.5 / 3.0 m): solver fit 9.4 % of solved ways, served fits 6.5 % of stretches, max ratio 12.6 (way 24327054,
   10.68 m); suspected chord-bound relaxation. The solver frame is settled by X3ts (section 2.7 outcome: every solved way
   within 0.5 m of its OSM line); the served limit set stays open until R6.

5. **Open-interval ownership when the holding component is a fallback (open for R6).** Since C2 (i) (e6b344c) a way's
   gore and open sides are a property of the way: every component reads the open intervals counted at the nodes the
   SOLVED components hold (`way_edge_stretches`). An open interval whose node lies in a fallback component has no solved
   owner, so each component keeps its own rule there and the two halves of a way can still disagree at such a node. R6
   has to decide who owns the interval then (the fallback's own count, or the solved neighbour's) before the switch.

6. **Lane-linked landing ends without a located data end (open for R6).** Of the h0 rows over the 1 deg tolerance
   after ruling B, 9 are ends where the target way has no located data end. The data slope is then taken from a
   one-knot Hermite, which gives slope 0, so the centre does not leave parallel to the linked lane. R6 has to decide where the data
   slope comes from at such ends: a secant over the next data knots, or the linked lane's heading alone.
   Cause: at all 9 the free overlap closes at 1.8-4.9 m, before the first `nose_step_m` sample, so there is no coarse data
   end (the node sample is no data sample at a lane-linked end) and the overlap part is the one-knot curve.
   Done (ROADS R6 item 6, ruling B, 2026-11-27): `landing_fine_data_end` (`de_lane_graph.json`, true, [assumed]; false =
   the one-knot curve bit for bit) runs the d_last' search from the node at such an end: d_last' is the last
   `shared_knot_min_step_m` sample with g_free < 0 before the first 5 m sample, the node is the coarse anchor; skipped when
   every overlap target in [0, d_last'] is 0. The lane-linked node slope (ruling B) and the d_last' arc then apply as at
   every other end. Rejected: the lane heading alone inside the 3 x ramp-out secant box (clipped to 0.04-0.10: h0 still
   3.0-19.9 deg, 0.58-1.80 m off the data), and without the box (6-22 x the secant: the overlap part turns toward the
   primary, against ruling 3); a secant over the next data knots is clipped by the same box. Accepted: the centre misses the linked lane by up to 0.31 m at 1 m
   from the node - the data is the position truth, the lane gives only the heading. Home box: 8 of the 9 ends change
   (h0 7.7-25.6 deg -> 0, g1 <= 0.011 m, d_last' 2-4 m, each now with a d_last' arc); the largest offset beyond d_last'
   falls from 0.85-2.66 m to 0.24-0.81 m (the one-knot ramp-out ran 34-151 m, now 13-34 m) and no station leaves
   `frame_corridor_m` where it was inside; the data stretch's steepest slope (0.35-0.76) passes I4 against the free rate,
   I4 fallbacks unchanged (19). h0 over 1 deg 16 -> 8. Follow-on: three components that failed I5 at such an end now solve
   (552866, 558215, 1038636375 - the Z4 residual pinned in V1; region I5 11 -> 8, gate_a I5 9 -> 7, five new landing
   rows); one landing in the same component as a changed end moves (835488667, d_last 37 -> 33 m); no other landing row
   changes. g1/g2 0, tile conflicts 0, hard gates pass. Residual: 392776649 (zero overlap part: every overlap target in
   [0, d_last'] is 0, h0 10.5 deg, kept by the guard). Test "B lane profile: an overlap closing before the first
   nose_step_m sample" (sabotage SA56), V1 re-pinned (its I5 now passes; the old pin is the switch-off control).

7. **Tight d_last' arcs (open for R6).** 37 arcs have half-length T <= 1 m. They fit every condition but barely round
   the corner. The census summary should count them as their own quantity (GSUM, next to landing_arc.fork/merge), so
   that a later change of the floor radius or the deviation bound shows up in that number.
   Since item 4 (x) one of them is landing 2137219249 (secondary_link fork, d_last 7 m): the arcs with T 1.0-2.75 m
   miss the slope cap beyond d_last' (mh <= max(k1, mp)) by only 0.003-0.02, so only T 0.75 m fits (R 2.44 m) and the
   far half breaks 34.5 deg. With node slope 0 it had fit at T 2.75 m, 0.0005 inside the cap.
   Done (ROADS R6 item 7, rulings (b') and (i), 2026-11-27): when the symmetric search's best T is at most
   `landing_arc_lengthen_below_t_m` (`de_lane_graph.json`, 1.0 m, [assumed], 0 = off), a second search tries asymmetric
   arcs from d_last' - Ta to d_last' + Tb (Ta up to d_last' - 1 m, Tb from Ta up to the ramp-out room, the way's free
   length and its next junction node (three or more ends), each less one knot step; grid h/4), with every check of the
   symmetric arc, R = (Ta + Tb) / 2 / tan(beta / 2). A lengthened candidate is admissible only if its centre stays inside
   `frame_corridor_m` at every sample of [d_last', d_last' + Tb] where the plain corner is inside; among admissible ones
   the largest radius wins, else the symmetric arc stays. Home box (46 tight arcs): 18 improve, 0 worse; breaks over
   20 deg 40 -> 26; median break 35.7 -> 27.2 deg (without the corridor check it was 36 improved, 7 over 20 deg, median
   10.7, but 25 landings left the corridor where the plain corner was inside). No other landing row changes (780 rows, 0
   diffs outside the tight set). Residuals over 20 deg: 19 corridor (every lengthening that rounds the corner leaves the
   corridor; 2137219249 is lengthened to 22.6 deg), 6 K1 cap (558227, 27240581, 671472398, 119662524, 4889611717 with no
   lengthened fit, 1166985788 lengthened to 21.0 deg), 1 node (295710017: the break lies at the node, 20.8 deg). Test
   "B lane profile: a tight d_last' arc lengthens its ramp-out side" (sabotages SA54 gate, SA55 corridor check).

8. **Open interval clipped at an at-grade chain stop (accepted for R6).** At 4 landings the needed open interval ends
   at an at-grade stop node, 0.15-0.40 m short. Rule: carry the interval across the stop node onto the primary's
   continuation, only up to the clipped remainder. Two conditions:
   - the continuation is the same way through the node, or the single arm deflecting less than the shared_min_cos bound;
   - no other arm at the stop node leaves on the facing side (the junction surface owns a facing-side mouth).
   The decision reads only the stop node's arms, so it is tile-invariant; the carried part goes into the continuation
   way's own list. Expected: 3 of the 4 nodes gain, 3158544185 stays clipped (a tertiary leaves on the facing side).
   Done (ROADS R6 item 8, 2026-11-27): `SharedInterval::primary_carry` (`road_surface_plan.h`) holds the carry leg the
   plan finds when the primary chain stops `AtGrade`: the arriving end is the chain's last way at the stop node, the
   continuation is that way's end leaving the node, else the single other arm whose direction meets the walk direction at
   or above `shared_min_cos`; every other arm must leave on the far side (cross-product sign in the walk frame). Arm
   directions are read as the lane graph reads them (chord to the first node `direction_probe_m` away). The leg runs from
   `primary_chain_m` to `primary_chain_m + min(at_grade_carry_max_m, the continuation's length to its next node)`; the
   new key `surface.at_grade_carry_max_m` (`de_lane_graph.json`, 1.0 m, [assumed]: the home-box remainders are
   0.149-0.401 m) bounds it, 0 switches it off. Only rule c reads it: `solve_lane_surfaces` clips an extension at the
   carry leg's end instead of the chain's end, and `build_open` lets the opened primary interval run onto the leg. Home
   box: the landings at 27240578, 2876845018 and 267009406 go from a listed g2 remainder of 0.149 / 0.304 / 0.401 m to
   0; 3158544185 keeps 0.180 m (arm on the facing side); no other landing row changes. Test P10 in
   `test_road_surface_plan.cpp`.

9. **Auxiliary lane width and shoulder on a motorway/trunk primary (accepted for R6).** An auxiliary (added or
   dropped) lane on a motorway or trunk primary without width tags takes its lane width and shoulder from new
   limits-data keys (`aux_lane` width, `aux_lane` shoulder), not from `outer_lane` and the full hard shoulder. Today it
   counts as a through lane: 3.75 m plus a 2.5 m hard shoulder, so the outer edge lies 3.5-5 m past the marking
   (owner reference 4000567). 104 exact cases (58 merge.add, 46 fork.drop), 179 in the wider family. The lane end
   stays tag-driven (the lane-count tags are the truth); no marking-based taper. Done (ROADS R6 item 9, 2026-11-27):
   the keys live in `de_lane_graph.json` (`surface.aux_lane`: groups per highway class, motorway lane 3.25 m /
   shoulder 0.75 m, trunk lane 3.25 m / shoulder 0.5 m, `walk_max_m` 600, all [assumed]) and are read only on the
   lane_surfaces path, so de.json, encoding 10 and its goldens do not move. `resolve_lane_cross_section_base`
   (`road_surface_plan.h`) is the cross-section plan, profile solver and served kind-1 entries read: the way's base with
   the aux bands' inferred lane width set to `lane_mm` and an inferred outer shoulder next to an outermost aux lane set to
   `shoulder_mm` (the anchor band is never changed, so the boundary to the through lanes stays where it was).
   `aux_lane_bands` finds the aux bands: the lanes that a merge.add / fork.drop node (census predicate: one arm in, two
   out or the reverse, every lane link into the secondary arm a Continue) links from the way's single arm into the
   secondary arm, followed back over plain degree-two joins of the same highway within `walk_max_m`; nodes flagged
   NotShared, ArmNoSection, NoDirection, TooManyLanes or AtGrade stop the walk. Home box: 299 ways (197 motorway, 102
   trunk), 472 bands; of the 104 exact cases 94 landings move (median -0.255 m shift, -0.127 to -0.518 m), 9 have no
   landing row, 1 is unchanged (the merging way is itself a motorway); of the 179, 155 move. Hard gates pass (g1 0,
   g2 0, tile conflicts 0, cross-tile record mismatches 0); no landing row outside the 398 components holding an aux way
   changes (216 change, all inside). Free ends: amendment B to ruling 1 (section R5 D3 step 2).
   Test E6c.

10. **Symmetric d_last' arcs leaving the frame corridor (open for R6, ROADS ruling (i) item 3).** The corridor check of
   item 7 applies to lengthened arcs only. Of the 751 committed symmetric arcs in the home box, 231 already put the centre
   more than `frame_corridor_m` (0.5 m) off the way's reference somewhere in [d_last', d_last' + T] where the plain corner
   is inside. The deviation tolerance lets this happen: an arc may deviate away from the primary by up to
   min(`landing_arc_dev_mm_per_deg` 17.5 mm/deg x beta, `landing_arc_dev_max_mm` 600 mm), which is larger than the 0.5 m
   corridor at a break above about 28.6 deg. Needs a look at which is the right bound for a landing arc, the tolerance
   or the corridor (applying the corridor to every arc would shorten or remove some of these 231).
   Done (ROADS R6 item 10, ruling B, 2026-11-27): the set is 234 of 712 symmetric arcs on d4aae57 (the 231 were counted on
   an older tree). The tolerance is measured from the plain corner, the corridor from the OSM line, so the arc's deviation
   stacks on the plain offset (215 of the 234 are over only because of the arc). Applying the corridor to every arc (option
   A) would cost 76 more landings with a 2 m break over 20 deg and 30 lost arcs, so the corridor applies only where the
   heading stays good: a symmetric arc (not lengthened by item 7) is replaced by the largest symmetric arc that passes item
   7 (i)'s corridor check (K1 strict) when that arc's largest 2 m heading break of the centre (overlap part + d_p part), over
   every 2 m window on a 0.25 m grid touching today's arc or the new one, is at most `landing_corridor_break_max_deg`
   (`de_lane_graph.json`, 10 deg, [assumed]: half item 7's 20 deg defect level; 0 = off); with no arc inside the corridor,
   or a larger break, today's arc stays. The windows cover today's arc too because a shorter arc can expose a plain corner
   near the node: checking only the new arc's windows changed 68 rows and pushed one landing to a 22.4 deg break. Home
   box: 64 landing rows change, all in the 234 set, none outside; their 2 m break median 5.38 -> 6.93 deg, max 13.48 ->
   13.48; landings over 20 deg unchanged (37 arc rows, 59 in all); hard gates pass. The other 170 of the 234 keep today's arc:
   corridor and heading genuinely conflict there (accepted, residual list below). G3xs11 moves (5 tiles of hoechst_a66,
   re-recorded); G3xs does not (lane surfaces off). Test "B lane profile: a symmetric d_last' arc is limited to the frame
   corridor when its break stays low (ROADS R6 item 10)" (sabotage SA57: the break gate ignored).

### 2.9 R6: default on (ROADS, 2026-11-27)

`lane_surfaces` is on by default: `RoadGeomDeriverOptions{}` and `LayerOptIn{}` (both true, a `static_assert` in
`terrain_service.cpp` keeps them equal; `BakeOptions::lane_surfaces` likewise in `bake.cpp`). The switch stays, so off
reproduces encoding 10 (`g2m_tiler bake --no-lane-surfaces`, `g2m_server --no-lane-surfaces`); the join code of
section 3 therefore stays until the off path is retired. No existing golden moved: none goes through the deriver
default (g2 is terrain-only, g2roads / g2paint hash the OSM paint raster and never build roads.geom, g3xs / g3j / g3d /
g3c call the builder with lane surfaces off). Two goldens now pin both paths over the committed OSM fixtures: G3xs the
switch-off path (encoding 10), new G3xs11 the default (encoding 11, the real `RoadGeomDeriver{}` through the server
protocol, which also checks that the switch-off deriver gives G3xs's builder bytes).

R6 bake (ROADS ruling, 2026-11-27): the first full home bake with the default failed 8 halo tiles. Two causes, both fixed:
- Dependency union: the lane-surface ring walk (`closure_dependencies`, `derive_road_geom.cpp`) is not monotone: a later round
  runs on a grown context and can name fewer tiles than an earlier one. The server keeps every input it was ever told about, so
  returning the last round's set made the deriver's own count check fail ("incomplete dependency set", 6 tiles). The closure now
  returns the union of every round. Tile bytes elsewhere do not move: a tile whose rounds never shrank gets the same set.
- Format limits as a fallback: two tiles failed "roads.geom section 9: gore polygon" (514 and 714 vertices over the 512 limit,
  long legitimate secondary gores). Every section-9 limit (`LaneSurfaceLimits`: parts, knots, knot values, open intervals and
  their nodes, boundaries, runs, gore points and width, record components) is now checked in `solve_lane_surfaces` per solved
  component (`lane_surface_over_limit`) before encoding. A component over any limit is served through the existing single
  fallback (kind 0, encoding 10's ribbons) with the new reason `ProfileFallback::OverLimit` (`over_limit` in the census fallback
  table). The check reads only the component's own whole-way data as an upper bound of every entry's record (an entry keeps a
  subset of the parts, knots, open intervals and runs; `keep_join_ramps` adds at most one part per free end and band and one
  offset part per open interval), so every tile that serves the component decides alike; a way in two solved components sums
  both components' parts and runs. Leaving a component out changes the shared gore / open lists of its neighbours, so the check
  repeats until the over set stops growing. No encoder limit can fail a tile any more. `max_gore_points` is 2048 (was 512,
  [assumed]: 1 m sampling covers gores up to about 1 km; the home-box maximum is 714). Rejected: a per-tile fallback decided at
  encode time (tile-variant: two tiles serving one component could disagree). Test SV6 in `test_road_lane_serving.cpp` shrinks
  each limit in turn: the component falls back, the tile builds, encodes and validates against the shrunk limits; sabotage SB2
  (the check always passes) fails it.

Done (ROADS R6 item 11, ruling R-A narrowed, 2026-11-28): a landing whose result (the rules above) still has a 2 m heading break over
`landing_defect_break_deg` (20 deg [assumed]) searches again, without item 7's lengthen gate and also when the symmetric search
found no arc, over every (Ta, Tb) arc with the corridor widened by `landing_corridor_excess_m` (0.5 m [assumed]) beyond
`frame_corridor_m` where the plain corner is inside it; K1 strict, the other arc checks as ever; of the candidates whose break over every
2 m window touching the old and new arc is at most the defect level the one with the smallest excess past `frame_corridor_m` wins (tie:
the larger radius); none inside the cap: the landing stays exactly as found. Home census (c9261ec -> item 11): 25 rows changed, all
of them over 20 deg before (0 rows at or under 20 deg changed, 0 rows with a larger break), rows over 20 deg 59 -> 34 (the 58
matched rows of the analysis -> 33), changed rows' break median 35.9 -> 17.3 deg, max 40.1 -> 20.0; distance to the OSM line over
[d_last', arc end] median 0.74 m, max 1.04 m (the 1.04 m row is 1182568543, whose plain corner is already outside the corridor), excess past the corridor median 0.15 m, max 0.41 m.
Hard gates, K1 and the fallback table unchanged. Test "B lane profile: a landing over the defect break may exceed the corridor by the
item 11 key, never more" (sabotage SA58: the defect gate dropped). Rejected: a K1 tolerance for the 5 K1-class rows (K1 stays
strict, ROADS ruling 2026-11-28; the fallback table would move).

Open R6 residuals (accepted for the default switch, each listed with its census quantity):
- Item 10: of the 234 symmetric d_last' arcs that put the centre more than `frame_corridor_m` off the reference in
  [d_last', d_last' + T], 64 are corridor-limited; the rest keep their arc because the corridor-limited one would break
  more than `landing_corridor_break_max_deg` (or none fits), excess up to 0.47 m (item 10's Done paragraph).
- Item 6: 392776649 / way 34248410, a zero overlap part (every overlap target in [0, d_last'] is 0), h0 10.5 deg; the
  other 7 h0 rows over 1 deg have a data end. Ruled a residual (ROADS 2026-11-29): the 10.5 deg is the fork angle between the two
  OSM ways at the shared node, not a landing defect; the centre is on the OSM line, the position truth.
- Item 11: 34 landings still break over 20 deg after the home census (59 before): 5 K1 class (strict K1: 4288150@558227, 389819829@119662524, 52720778@1975697674, 1005355777@1166985535, 636939619@6005563312, way@node); 17 multi (K1 + deviation tolerance + direction-within, 15 of them with the corridor: 5890920@552891, 190594868@1954843205, 30447217@27240581, 275831143@2804987999, 34027890@2804989320, 195772035@671472398, 11647284@725471983, 23611345@255723483, 26167077@267009406, 27643937@273097273, 249888432@2204802389, 1085476384@9946225661, 88509098@2294796057, 1148042907@2692935317, 456848628@4889611717, 989280831@9143735751, 1111631240@10596586190; more than one check binds, needing 1.2-1.9 m excess); 3 geometry (the plain corner stays at 21 deg or more with every check dropped: 45674352@6548314990, 101064358@1166985788, 1410943184@1647787810); 8 node rows (the break sits at the node, the lane-linked heading or the free-end data slope against the way's reference, the arc is not involved: 69901651@835488667, 83535973@28806476, 48456463@30015435, 195772034@671472415, 1367187116@292127634, 386314924@295710017, 246483126@2535201998, 750275582@2719432873). The node rows need item 3's node heading reopened (proposal in the item 11 note, not done).
- Item 7: its 26 tight-arc landings are the subset item 11 now covers.
- Item 8: 3158544185 / way 326892028 stays clipped (g2 remainder 0.180 m, a tertiary 310433652 leaves on the facing side): by design
  (`SharedInterval::primary_carry`, listed as `g2_clipped`, not a g2 failure); ruled a residual (ROADS 2026-11-29).
- Item 9: the trunk auxiliary lane width (3.25 m / 0.5 m shoulder) is [assumed] and not measured.

## 3. What stays, what goes

Stays: road graph, reference fitting, profiles / completion / DEM, bridges, tunnels, underpasses, structures, the
at-grade junction builder and furniture, rules loading, tile baking and its determinism tests, the census and probe
tools (re-pointed at the new records).

Goes at R6: `road_cross_section_join.cpp` (1866 lines), the join half of `road_cross_section.cpp`, the merge-lane
rule block of `de.json` and `road_rules`, the ROADS-n config marker tokens, `JunctionDecline::MergeLane`.

## 4. Module layout (new files; nothing existing is edited before R5)

- `include/g2m/layer/road_lane_graph.h`, `src/layer/road_lane_graph.cpp`: lanes, links, the matcher, roles.
- `include/g2m/layer/road_surface_plan.h`, `src/layer/road_surface_plan.cpp`: components, anchoring, shared
  intervals, noses.
- `include/g2m/layer/road_lane_profile.h`, `src/layer/road_lane_profile.cpp`: knot functions, the construction,
  invariant checks, the fallback.
- `include/g2m/layer/road_marking_table.h`, `src/layer/road_marking_table.cpp`: the table of 2.6.
- `tools/g2m_lane_census`: per-node matcher output, component sizes, invariant violations, fallback counts.
- `data/road_rules/de.json` block `lane_graph` / `surface` (every weight, tolerance and bound above; none in code).

All of it uses only + - * / and the det math already in the layer (D7), allocates nothing per station, and takes the
same `RoadReferenceBuilder` the join resolve takes.

## 5. Phases

| phase | content | who | exit |
|---|---|---|---|
| R0 | this document, vault ticket | coordinator (Fable) | committed |
| R1 | lane graph + matcher + roles, `g2m_lane_census` on the region; no geometry, no served change | Opus worker | matcher agrees with the encoding-10 classification on the 459 landed nodes or the difference is explained per node; A3 diagnosed |
| R2 | components, anchoring, shared intervals / noses, size distribution | Opus worker | go/no-go of 2.5, owner sign-off |
| R3 | knot functions, the construction, I1-I5 census, fallback | Opus worker, tests by a Sonnet session | I1-I5 hold on >= 99 % of region components, no worse than encoding 10 on the stage 16 acceptance set |
| R4 | marking table and gore areas | Sonnet session, reviewed | A1, A2 views correct |
| R5 | encoding 11, consumer API on knot lists, ribbons from marking runs, racing_game pin | Opus worker (encoding), Sonnet (ribbons, game side) | goldens re-recorded once, CI all legs |
| R6 | switch default, delete the join code and rule block, re-bake both stores | Opus worker | owner drive; default switch done 2026-11-27 (2.9), join code kept while the off path is served, re-bake open |

Until R6 both paths build; `g2m_lane_census` compares them.

## 6. Open points for the owner

- Go/no-go after R2 (component sizes).
- Encoding 11 changes what racing_game reads; old stores need a re-bake (allowed).
- Lanes wider than 5 m on one-lane streets (1066 ways, 88 km): the lane profile gives the excess to shoulders unless
  ruled otherwise.
- Ribbon overlap of non-counted bands (ROADS ruling J3, 2026-11-23; HyDPP G2M-15): R2 has no general rule for the
  shoulder/verge bands of two ribbons overlapping outside a shared node's surface; road_ribbons draws both and only terrain
  carving resolves the point (paved over verge, lowest core among equals, G2M-032). Census (1 m stations; a point counts
  when its own outer edge lies in the other way's non-counted strip outside its counted span +- tol, depth past the other's
  outer edge capped at the own strip width; crossings/junction cores, differing layer/bridge/tunnel and the shared-node
  zone skipped): 1623 way pairs above overlap_tol - 238 landed pairs (worst 2.50 m), 399 sharing a node (2.60 m), 986
  sharing none (3.33 m). Not R3 work.
