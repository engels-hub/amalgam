# Additive build preparation: conventions, overhang math, orientation and slicer hand-off

Design note for [S16](../specs/S16-additive-manufacturing.md). Written during S16 refinement
(2026-10-20). It covers:
- frames and angle conventions;
- the overhang and support-volume definitions that AM-02, AM-04 and the S10 overhang shader
  must all agree on;
- the orientation search;
- how profiles are imported from the owner's slicers and how the hand-off works.

Status: **Written** (refinement output; revisit after AM-02 and AM-06 land).

---

## 1. Frames and conventions

| Thing | Convention |
|---|---|
| Plate frame | Right-handed, mm. Origin at the **front-left corner of the printable area's bounding rectangle**. +X right, +Y back, +Z up (build direction). Same for every technology. |
| Build direction `d` | +Z of the plate frame. In body-local coordinates it is `d_local = R⁻¹·Z`, where `R` is the item's rotation. |
| Item transform | `T = translate(t) · R`, mapping body-local → plate. It is rigid (no scale, no mirror): `R` is a unit `DQuat`. |
| Placement anchor | `Placement.xy` is the plate position of the **centre of the rotated footprint AABB**. `ZMode::OnPlate { elevation }` puts the rotated minimum at `z = elevation` (0 for FFF; the support lift for resin). The translation is recomputed from the geometry every time (see §4), so the item stays on the plate and in place when an upstream feature changes the body. |
| Slicer frame | Each machine stores `slicer_origin`: the position of the slicer's (0,0) in the plate frame. OrcaSlicer and PrusaSlicer use the bed corner, so it is `printable_area.min`, normally (0,0). Chitubox centres the plate, so it is the plate centre. The hand-off applies `translate(-slicer_origin)`. |
| Angles | Radians internally (S00). Degrees only in the UI. |

### 1.1 Overhang angle convention
For a face with unit normal `n` (body-local) and build direction `d_local`, let

    c = −n · d_local          (cosine of the angle between n and "straight down")
    ψ = acos(clamp(c, −1, 1)) ∈ [0, π]      ("down angle": 0 = ceiling facing straight down,
                                              π/2 = vertical wall, π = facing straight up)

For a downward-facing face (`c > 0`), ψ is also the **slope of the face from the horizontal**.
The face needs support when ψ is less than the critical angle α:

    overhang  ⇔  c > cos α     (strict; c == cos α is self-supporting)

This is the **OrcaSlicer / PrusaSlicer convention**. Orca's "Threshold angle" tooltip says
supports are generated for overhangs whose slope angle is below the threshold; its default is
30° (`support_threshold_angle`, `PrintConfig.cpp`). Cura measures the "support overhang angle"
from the vertical. It converts as `α = 90° − α_cura`. The UI shows Amalgam's convention and
says so in the tooltip.

Default `α`:
- **45°** for FFF: the usual DfAM rule, and Fusion's default.
- **45°** for resin, until the owner says otherwise (QUESTIONS proposal in the S16 report).
- When an Orca *process* preset is imported (AM-10), its `support_threshold_angle` can be
  offered as the setup value. A value of 0 there means "use threshold overlap", so we ignore it.

### 1.2 Face classes
Computed per face. Heights `z` are in the plate frame after the effective transform.

| Class | Rule (evaluated in this order) |
|---|---|
| `Degenerate` | `face_normal == ZERO` (S07 `IndexedMesh::face_normal`) |
| `Contact` | `c > 0` and the face's **max** z − z_min ≤ `contact_tolerance` |
| `Overhang` | `c > cos α` |
| `Supported` | everything else (upward faces, walls, self-supporting slopes) |

`contact_tolerance` defaults to half the machine's first-layer height (0.1 mm for 0.2 mm). The
fallback is 0.1 mm. It is relative to the item's minimum z, so an elevated resin item still
gets `Contact` faces for the faces that touch the raft. Orca uses a similar first-layer slab
test (`z_max < min_z + FIRST_LAY_H`) to measure "bottom" area.

**Islands (point overhangs).** A vertex is a *local minimum* if, in every face that contains it,
no other vertex is lower than it by more than `1e-9` mm (one O(F) pass; ties are broken by
vertex index). It is an **island** if it is a local minimum and its height is > `contact_tolerance`.
A downward-pointing cone tip or the bottom of a sphere that is not on the plate is an island,
even though none of its faces is an overhang at a steep α. Downward ridges (edges) are not
detected in Phase 1. This is a documented limitation; AM-07's layer-island check covers them.

### 1.3 Shader parity (S10)
The live overlay is computed in a shader (S10 RND-08 "overhang mode") from the same inputs:
`d_local`, `cos α`, the contact plane (`dot(d_local, p) + w ≤ contact_tolerance`) and the face
normal. To keep shader and CPU in agreement, AM-02 ships `tests/golden/am/overhang_classes.toml`:
5 000 random (normal, d, α, height) tuples with the expected class. The RND-08 shader test
evaluates the WGSL function on them. Only tuples within 1e-6 of a threshold may disagree, and
they are flagged in the file.

---

## 2. Metrics (AM-02)

All metrics are for one item at one transform. Areas are in mm², volumes in mm³.

| Metric | Definition |
|---|---|
| `overhang_area` | Σ area of `Overhang` faces |
| `overhang_projected_area` | Σ area · c over `Overhang` faces (shadow on the plate) |
| `contact_area` | Σ area · c over `Contact` faces |
| `footprint_area` | area of the 2D convex hull of all transformed vertices projected to XY |
| `height` | z_max − z_min (+ elevation is reported separately) |
| `island_count` | number of island vertices (§1.2) |
| `stable` | `Some(true)` if the XY projection of the volume centroid lies inside the convex hull of the `Contact` vertices, with margin ≥ 0. `Some(false)` if outside. `None` if there is no contact (elevated / resin) or the mesh is not closed. `com_margin` gives the signed distance. |
| `support` | the support estimate (§3), optional because it costs rays |
| `approximate` | true when the mesh is not watertight (S07 `AnalysisReport::is_watertight`) and the support estimate fell back to the face-centroid method |

Rotating about the build axis must not change any metric beyond floating-point noise. The grid
metrics (§3) may change by at most the documented cell bound. Both are tested.

---

## 3. Support volume estimate

### 3.1 Column method (closed meshes)
Prior art:
- Ezair, Massarwi & Elber (2015) compute support volume on the GPU by depth layers along `d`,
  and show that volume is continuous but non-smooth in the orientation.
- PrusaSlicer's and Orca's FFF slicers compute the real supports by layer overlap. That is too
  expensive for orientation scoring.

We use an exact-per-column definition that works on the CPU (BVH rays, S07 MESH-03) and maps 1:1
to a GPU depth-peeling path (AM-13):

> Cast a ray along `+d` from below the plate through the cell centre of a square grid (cell `s`)
> covering the footprint AABB. Walk the hits sorted by t. Track `last_exit_z`, which starts at
> 0 (the plate, or the raft top for elevated items). At a hit on a **downward-facing** face
> (entry, c > 0), add `(z_entry − last_exit_z) · s²` to the support volume **if that face is
> `Overhang`**. At an upward-facing hit (exit), set `last_exit_z = z_exit`. For consecutive
> entries without an exit (open or non-manifold input), only the first entry counts.

Properties:
- The gap under a self-supporting downward slope (ψ ≥ α) is not counted. It needs no support.
- `on_part_volume` is the part of the volume where `last_exit_z > plate`: the support stands
  on the model, which is bad for cosmetic surfaces and hard to remove.
  `on_plate_volume = volume − on_part_volume`.
- `footprint_area` (support) = number of cells with any counted gap · s².
- Error: O(s · perimeter of the support footprint · max gap) from cell quantisation. Golden tests
  check convergence as s → 0.

Cell size: `support_cell` defaults to 0.5 mm, and grows automatically so that the ray count
stays ≤ `max_rays` (default 262 144 = 512²). The report carries the cell size actually used.
Rays use `MeshSpatial::ray_cast_all` in body-local coordinates (origin and direction transformed
by `T⁻¹`), so the BVH never has to be rebuilt when the item rotates.

### 3.2 Face-centroid fallback (open meshes)
For each `Overhang` face, cast one ray from the centroid along `−d`. If it hits, h = t;
otherwise h = centroid height above the plate. Add `area · c · h`. Faces larger than `4 s²` are
subsampled at their barycentric-grid points. The result is flagged `approximate`. This is the
approximation the PrusaSlicer SLA "least supports" score and Tweaker use (area-weighted
per-face terms with no visibility), and it is only used when columns are ill-defined.

### 3.3 Analytic check values (golden tests)
- **Sphere r = 10 tangent to the plate, α = 45°:**
  - overhang cap area = 2πr²(1 − cos α) = **184.030 mm²**;
  - projected area = π(r sin α)² = **157.080 mm²**;
  - support volume = π a² r − (2π/3)(r³ − (r² − a²)^{3/2}) with a = r sin α = **216.882 mm³**.

  The contact patch makes the discrete values slightly smaller. The tests assert convergence:
  the error at least halves when the triangle count quadruples and the cell halves.
- **T-shape** (stem 10×10×20, bar 30×10×5 centred on top): overhang area = projected area =
  200 mm²; support volume = 200 × 20 = **4 000 mm³**, all on the plate.
- **Shelf over a base** (base 30×30×5, post 5×5×15 at one corner, top plate 30×30×3 on the
  post): support under the top plate stands on the base. `on_part_volume` = (900 − 25) × 15 =
  13 125 mm³; `on_plate_volume` = 0.
- **10 mm cube on a face:** overhang 0; contact 100 mm²; support 0; height 10; stable.
- **Cube balanced on an edge** (45° about X): the two lower faces are at exactly ψ = 45°. At
  α = 45° they are `Supported` (strict rule); at α = 46° they are `Overhang`. `stable = false`.

### 3.4 Tree supports (AM-08)
Prior art:
- Vaněk, Galicia & Beneš (2014), "Clever Support": support points on overhangs, then a
  top-down sweep that joins neighbouring points where their downward cones meet, so branches
  share material.
- Schmidt & Umetani (2014), "Branching support structures": the same cone-intersection merge,
  posed as a minimum-length tree.
- Slicers: PrusaSlicer organic and OrcaSlicer tree supports (FFF), and the Lychee and Chitubox
  resin trees (contact tip → branch → base on a raft). Their visual vocabulary (thin tips that
  widen into branches, joints as spheres, a raft under resin parts) is what the preview copies.

Method (`amg_am::supports`, plate frame, after `effective_transform`):
1. **Points.** Faces that need support are the AM-02 `Overhang` faces, plus (elevated items,
   resin) the bottom faces steeper than α, which AM-02 calls `Contact` on a lifted part. Each
   face is rasterised on a plate-aligned grid of pitch `spacing` (cell centres inside the
   face's xy projection, deduplicated per cell and height), so stacked overhangs each get
   points. Faces and strips narrower than a cell get extra points from a Poisson-disk fill of
   the face centroids at 0.75 × spacing. Islands (§1.2) get one point at the lowest vertex.
   Points lower than `min_height` (1 mm) above the plate or raft are dropped: they print on the
   first layers. The spacing grows when the count would pass `max_points`.
2. **Tips.** A frustum from `tip_radius` at the contact to `branch_radius` at the node, along
   the face normal (within α of vertical by the overhang rule; islands straight down), ending
   `contact_gap` short of the part. Fallbacks in order: half length, vertical, a thin branch
   (tip radius), and near the ground a short tip on a vertical foot. Every candidate is checked
   triangle by triangle against the part (exact segment–triangle distance). A point with no
   fitting tip is reported as **no room**.
3. **Sweep.** Nodes are processed highest first (ties by id). A node merges with the lower node
   that gives the highest meeting point inside both downward cones of half-angle
   β = min(α, 50°): `z_m = (z_a + z_b − d / tan β) / 2`, with the xy split by height so both
   legs have the same slope. A merge must save material (the shared vertical run is longer than
   the extra length of the slanted legs) and both legs must clear the part as capsules of their
   radius plus `clearance`. Up to 4 candidates within `max_merge_distance` are tried. Otherwise
   the node steps down (a vertical capsule check), lands on the plate (base cone) or on an
   upward part face whose normal is within β of vertical (with a foot tip pushed into it), or
   steps sideways at β around an obstacle, at most 12 times per lineage, in 16 directions
   starting away from the nearest surface. A node with no way down is **blocked**: its points are
   reported and its branch is dropped. Radii grow as `r₀ √n` with the number of tips carried.
4. **Raft (resin).** When the item is lifted at least the raft thickness plus clearance, a slab
   from z = 0 to its thickness covers the convex hull of the plate feet grown by
   `base_radius + margin`. Branches stand on its top. Lower items get no raft
   (`raft_skipped`).
5. **Mesh.** One closed frustum per segment (straight vertical runs of equal radius are joined),
   a base cone per plate foot, a sphere at each bend or multi-way joint, and the raft prism.
   The volume counts frustums and raft, not the joint spheres. The export mesh is the same with
   the tips pushed `contact_depth` into the part.

Defaults:

| | Resin (Lychee/Chitubox medium) | FFF (Orca/Prusa organic) |
|---|---|---|
| Spacing | 2.5 mm | 3.0 mm |
| Tip radius / length | 0.2 / 2.0 mm | 0.4 / 1.5 mm |
| Contact gap / depth | 0.02 / 0.2 mm | layer height / 0 |
| Branch radius (max) | 0.5 (1.5) mm | 1.0 (4.0) mm |
| Base radius / height | 1.5 / 1.0 mm | 2.5 / 0.6 mm |
| Clearance (xy distance) | 0.5 mm | 0.4 mm (Orca `support_object_xy_distance` 0.35) |
| Raft | 1.0 mm, margin 1.5 mm | none |

**Volume versus AM-02.** A tree is sparse: its material is 0.03–0.7× the AM-02 column volume on
the test set, which is the right behaviour (AM-02 fills every column under an overhang). The
comparable number is the tree's **envelope**: the AM-02 column integral restricted to the same
faces and sampled at the tree's points, where each `Overhang` face gives its projected area to
the nearest support point and each point contributes that area × its drop to the first surface
below. On the test set the envelope is within 0.95–1.72× of AM-02 for FFF and within 0.99–1.11×
for resin (only the faces AM-02 counts, see the AM-02 gap in S16). The material volume is shown
next to the estimate in the Plate panel.

---

## 4. Placement (AM-03)

- **Effective transform:** `T = translate(t) · R` with
  `t.xy = Placement.xy − centre_xy(AABB(R·V))` and `t.z = elevation − min_z(R·V)`, or `z` for
  `ZMode::Fixed`.
  - Cost: one pass over vertices (rayon, ordered min/max reductions; deterministic).
  - The result is memoised by the caller, keyed by (`content_hash`, placement).
- **Place face on plate** (Fusion "place on build plate"): the picked face's normal `n`, rotated
  by R, must map to −Z.
  - Use the shortest-arc quaternion `q = rotation_arc(R·n, −Z)` and set `R' = q·R`. This keeps
    the yaw that is not involved.
  - The anti-parallel case (`R·n ≈ +Z`) rotates 180° about plate X.
  - For a mesh, the picked "face" is the face group of the triangle if the group has a planar
    fitted primitive or a normal spread ≤ 1°, using the area-weighted mean normal. Otherwise
    the triangle's own normal is used.
- **Rotate about the build axis:** `R' = rot_z(θ)·R`. The anchor is unchanged, so the item spins
  in place.
- **Fit check:**
  - Height: `max_z ≤ volume.height`.
  - Footprint: the convex hull of the projected transformed vertices is computed with Andrew's
    monotone chain over the vertices, after an AABB early-out. Each hull vertex must lie inside
    the bed polygon, and no hull edge may cross it, which also handles non-convex beds. The hull
    must not intersect any `exclude` polygon.
  - Tolerance: 1e-6 mm (`Tolerance::DEFAULT.linear`).
  - The report gives the max outside distance, so the UI can say "3.2 mm too wide".
- **Item overlap:** convex hulls are tested with SAT, with a minimum gap (default 0). Overlap
  is a warning, not an error. Slicers accept touching items.
- **Build volume geometry** for display:
  - the plate as a thin polygon mesh;
  - a 10 mm grid as `Polyline3`s;
  - the volume edges as polylines;
  - exclude areas as separate meshes.

  amg-ui::am hands these to RND-03/RND-07 as non-pickable helper items. `amg-render` never sees
  `amg-am` types.

### 4.1 Arrange (AM-05)

2D packing of the items of a plate by their convex footprints (`amg_am::arrange`).

- **Footprint:** the AM-03 footprint hull at the item's current placement. Arrange only turns
  an item about the build axis (`R' = rot_z(ψ)·R`), so the build direction chosen by
  Auto-Orient is unchanged and the footprint just rotates in the plane. Hulls with more than
  24 vertices are enclosed by a 24-gon for the packing (greedy removal of the edge whose
  neighbours, extended to their crossing, add the least area); the exact hull still gives the
  final `Placement::xy` (its bounding-box centre).
- **Spacing:** the moving polygon `B` is grown by the 16-gon circumscribed about a disc of
  radius `s` (Minkowski sum), so the distance between placed hulls is ≥ `s` (up to 2 % more at
  corner-to-corner contacts). Keep-out areas are grown by the margin `m`; the bed's edge
  half-planes are shifted inwards by `m`.
- **No-fit polygons (Burke et al. 2007, convex case):** `NFP(P, B) = P ⊕ (−B)`, the Minkowski
  sum of two convex polygons, built by merging the edge vectors sorted by angle from the
  lowest vertices. The interior of the NFP is the set of reference positions where `B`
  overlaps `P`. The **inner-fit polygon** of a convex bed is the intersection of the bed's
  edge half-planes `n·t ≥ c + m − min_v n·v` (support of `B`), clipped from a box. A
  non-convex bed uses its convex hull for the inner-fit polygon plus an exact containment test
  (AM-03 `outside_bed`) of each candidate.
- **Bottom-left fill:** candidates are the inner-fit vertices, the NFP vertices inside it, NFP
  edges crossing inner-fit edges, and NFP edges crossing each other (only below the best
  position found so far). Sorted by (y, x), the first feasible one (inside the inner-fit
  polygon within 1e-9 mm, not strictly inside any NFP by more than 1e-9 mm) and then the
  leftmost within 1e-6 mm of its height wins.
- **Yaw:** every multiple of the step (15° default, 24 yaws) is tried in parallel; the yaw
  whose placed footprint has the lowest top edge, then the leftmost right edge, wins (ties
  within 1e-6 mm to the smaller yaw, so 0° keeps the item as it is). Choosing by the top edge
  lays long parts along x, which fills rows.
- **Plates:** first fit over the plates in order, with an area pre-check; an item that fits no
  plate opens a new one (overflow), an item that does not fit an empty plate is unplaced. Fixed
  items (not selected) are obstacles on the target plate.
- **Order:** footprint area descending, ties by key. Against the best of 1 000 random orders
  of the same packer, this order reached 99.8 % of the best utilisation on the 50-item corpus
  test (mean of the random orders: 93 %).
- **Alignment:** the packed items of each plate move together so their bounding box is centred
  on the bed (slicers do the same), unless the plate holds fixed items or the shift would leave
  the bed or touch a keep-out area (then x only, y only, or not at all).
- **Utilisation** (the Done-when measure): footprint area over the area used, where every plate
  but the last counts with the bed area and the last with the bounding box of its footprints.

---

## 5. Orientation optimisation (AM-04, AM-13)

### 5.1 Prior art and what we take from it

| Source | Approach | Take / reject |
|---|---|---|
| Tweaker-3 (Schranz; Cura "Auto Orientation" plugin) | Candidates are the 10 most frequent face normals by area ("area cumulation"), plus 18 fixed supplements. Unprintability = `A(overhang + B) + F(overhang + C) / (D + contour·k + bottom·k')`, with constants fitted by an evolutionary algorithm. Lower is better. | **Take:** area-cumulated normal candidates and an explicit bottom/contact term. **Reject:** the opaque fitted rational score; we use a normalised weighted sum the user can understand. |
| OrcaSlicer / Bambu Studio `Orient.cpp` (AGPL-3.0, reference only) | Tweaker derivative: candidates from area cumulation (10 directions) + hull normals (14) + supplements. Adds a bottom convex-hull area term, a penalty on "appearance" faces (×3) and low-angle-face handling, and uses per-object overhang angle `ASCENT = cos(π − α)`. | **Take:** convex-hull candidates, the cosmetic-face penalty concept (×3 default weight), and a minimum bottom area guard. |
| PrusaSlicer SLA `Rotfinder.cpp` (AGPL-3.0, reference only) | "Least supports": if the object sits on the floor, the candidates are the 3D convex-hull face rotations; otherwise a brute-force grid over X/Y rotations (≈ √N × √N). Per-face score is `√area · (1 − ψ/π)³`. Also has "best misalignment" (avoid axis-aligned faces, against resin layer artefacts) and "fit Z to bed". | **Take:** hull faces = stable poses for on-plate machines, and the 2-DOF search space (yaw is irrelevant to supports). **Reject:** the √area heuristic in favour of the real support volume (§3). |
| Ezair, Massarwi & Elber 2015, *Computers & Graphics* 51:117–124 | GPU support volume per orientation by depth layers. Volume is continuous but non-smooth, so derivative-free search is needed. | **Take:** the volume definition (§3.1) and the GPU depth-layer path (AM-13). |
| Zhang et al. 2015, *Perceptual models of preference in 3D printing direction*, ACM TOG 34(6) | Learned visual-saliency penalty for supports on visible regions. | **Defer.** User-selected cosmetic face groups give the same control without a learned model. |
| Delfs, Tows & Schmid 2016, *Additive Manufacturing* 12 | Surface-quality (roughness) model per face as a function of build angle, plus build time. | **Take:** a stair-stepping / cusp term (below). |
| Pandey, Reddy & Dhande 2003; Thrimurthulu, Pande & Reddy 2004 (FDM orientation, cusp height) | Cusp height `h·|n·d|` per face; area-weighted average as a surface-finish objective; GA search. | **Take:** the cusp formula. **Reject:** GA (deterministic sphere sampling + local refine is cheaper and reproducible). |

### 5.2 Search
The search is over the build direction `d` on S² (2 DOF). Yaw is chosen afterwards: keep the
current one, or (AM-05) the one that minimises the footprint AABB.
1. **Stable poses** (on-plate technologies): faces of the 3D convex hull of the vertices, with
   coplanar hull triangles merged within 0.5°. Keep a pose only if the projection of the volume
   centroid lies inside the merged hull face. Rank by face area; keep up to 64.
2. **Normal clusters:** area-weighted histogram of face normals on a 2 562-cell geodesic grid
   (icosphere level 4). Take the 10 heaviest cells and use −n as the build direction (face
   down).
3. **Sphere sampling:** Fibonacci sphere, N = 1 024 by default (mean spacing ≈ 6.3°;
   4 096 ≈ 3.2° for "thorough"). It covers elevated / resin cases and non-hull optima.
4. **Local refinement:** take the top-k = 8 distinct candidates (≥ 10° apart). Run a
   compass/pattern search on the tangent plane of S²: step 4° halving to 0.25°, 4 directions
   per step, accept on strict improvement. On-plate items must stay on a stable pose. For them
   refinement only runs when the stable pose set is empty or `elevated` is set.
5. Deduplicate (< 2°) and return the best `n_results` (default 5) with full metrics, so the user
   can choose (like Fusion's orientation study results).

Determinism comes from fixed candidate order, scores compared with ties broken by candidate
index, and no RNG.

### 5.3 Score
Each term is normalised to be dimensionless and O(1) for typical parts:

    S = w_v · V_support / V_ref
      + w_a · A_overhang_proj / A_total
      + w_h · height / diag
      + w_c · (1 − min(A_contact, A_cref) / A_cref)            (FFF only; A_cref = largest merged hull face)
      + w_k · A_support_on_cosmetic / max(A_cosmetic, ε)       (cosmetic faces; ×3 Orca-style emphasis via w_k)
      + w_s · Σ_i A_i · |n_i·d| · [0.02 < |n_i·d| < 0.999] / A_total   (stair-stepping; cusp ∝ h·|n·d|,
                                                                 flats and walls excluded)
      + 100 · [contact_area < A_min]                           (FFF stability guard, A_min = 1 mm²)
      + 100 · [does not fit build volume in any yaw]           (fit guard)

`V_ref` is the part volume (or the AABB volume for open meshes), and `diag` is the AABB
diagonal of the part.

| Preset | w_v | w_a | w_h | w_c | w_k | w_s |
|---|---|---|---|---|---|---|
| Minimise supports (default FFF) | 1.0 | 0.5 | 0.1 | 0.3 | 1.0 | 0.0 |
| Minimise height / time | 0.3 | 0.2 | 1.0 | 0.3 | 0.5 | 0.0 |
| Surface quality | 0.5 | 0.3 | 0.1 | 0.2 | 3.0 | 0.5 |
| Resin (elevated) | 1.0 | 0.5 | 0.3 | 0 | 2.0 | 0.0 |

Resin-specific terms come from AM-15 (`amg_am::resin`, landed 2026-12-02) and are added to the
Resin preset's score when AM-04 lands:

    S_resin = S + 0.5 · peak_area / V^(2/3)          (peel force ∝ largest layer cross-section)
                + 2.0 · V_suction / V                (air sealed against the vat film while printing)
                + 1.0 · V_trapped / V                (resin that cannot drain while the part hangs)

`resin_orientation_terms(s, rotation, elevation, opts, ctx)` returns the three terms
(`ResinScoreTerms`, weights `RESIN_PRESET_WEIGHTS`) on a coarse grid (≤ 200 000 rows, about
0.1–0.5 s per candidate at 1 M triangles), so it is meant for the refined top-k candidates, not
for all 1 024 sphere samples. Enclosed cavities do not depend on the orientation; they are
reported (`cavities`) for a guard or a hint, not scored.

### 5.4 GPU path (AM-13)
For each candidate direction, rasterise the mesh orthographically along `d` into an A-buffer
(per-pixel fragment lists via an atomic counter and linked lists; fragment = depth + face
class). Then sort each pixel's fragments and run the §3.1 walk in a compute pass. Reduce with
CMP-01. Face classes per direction come from one dot-product dispatch.

The CPU path is the reference. The GPU result must agree within 1 % of support volume at equal
cell size.


### 5.5 Resin checks (AM-15)
Bottom-up MSLA prints the part hanging from the plate, one layer at a time against the vat
film. Plate frame: +Z away from the plate. The item is sliced at every resin layer (AM-07
preview) and each layer is rasterised with cell centres (like the LCD); a grid row is stored as
its air spans, 6-connected across rows and layers, with one padding cell around the part.
- **Suction cup** (PreForm's "cup"): air of layers ≤ k enclosed by the part (and by the plate
  when the item sits on it) but open to the film at layer k. Union-find over the spans, adding
  layers bottom-up; a span of the newest layer not connected to the outside is sealed.
- **Trapped resin** (the S16 "cups", open only towards the plate): when the part hangs, liquid
  flows along +Z. A pocket drains if it reaches the outside moving sideways or along +Z, so the
  drainable air is a flood from the outside moving sideways and along −Z ("flood fill along
  −d"); air connected to the outside but not reached is trapped. A pocket closed only by the
  plate counts as trapped, not as a cavity.
- **Enclosed cavity:** an air component without any connection to the outside. Drain hole at the
  lowest point (ray down from the cavity cell nearest the centroid of its lowest layer), drilled
  −Z when that path reaches outside air without hitting the plate, else sideways (±X/±Y) through
  the thinnest wall at hole-radius height; a vent straight up from the highest layer.
- **Cross-section:** the exact section polygon area per layer, its peak and the peak outline.
- **Islands at the pixel grid:** the AM-07 island test (every region of layer 0 too when the item
  is elevated), with the LCD pixels each lights (pixel centres on the machine grid from the plate
  origin); fewer than ⌈min_feature² / pixel area⌉ (4 on the Mars 3 Pro) is too small.

Grid budget: cell = pixel pitch, grown so that rows × layers ≤ 2 M (≈ 80 MB of spans).

---

## 6. Machine profiles and slicer hand-off (AM-01, AM-10, AM-06)

### 6.1 Owner's setup (inspected on the owner's machine, 2026-10-20)
- **OrcaSlicer 2.4.0** at `D:\OrcaSlicer\orca-slicer.exe`. Its registry `DisplayIcon` is
  malformed: `D:\OrcaSlicer\D:\OrcaSlicer\orca-slicer.exe`. Detection must take the **last**
  `X:\` segment. This is a unit-test fixture.
- **Orca data dir** `%APPDATA%\OrcaSlicer\`:
  - `user\default\{machine,process,filament}\*.json` (+ `.info` sidecars);
  - `system\<Vendor>\machine\*.json`;
  - `OrcaSlicer.conf` (JSON, `app.version`).
- **Owner's printer:** user preset `Creality Ender-3 V3 KE 0.4 nozzle - Connected KCM`.
  - It has `"from": "User"` and `inherits` = `Creality Ender-3 V3 KE 0.4 nozzle` (system).
  - That inherits `fdm_creality_common`, which inherits `fdm_machine_common`.
  - The user preset overrides `printable_area` and `printable_height` = 240. The system preset
    has 220×220, height 245, and `fdm_creality_common` has 250.
  - Per-extruder arrays have **4** entries (CoPrint KCM 4-slot filament changer, one nozzle).
    The filament slot count is the length of `nozzle_diameter`, or of `extruder_colour` when
    that differs.
- **Resin:** CHITUBOX v1.2.0 (`D:\CHITUBOX\CHITUBOX.exe`) and CHITUBOX Basic 2.x.
  `%LOCALAPPDATA%\chitubox2_0\Conf\MachineConfig\<VENDOR>\<uuid>.cfgx` is JSON with
  `printerinfo.{machinewidth, machinedepth, machineheight, resolutionx, resolutiony,
  machinetype}.currentvalue`.
  - The configured machine is an **ELEGOO Mars 3 Pro**: 143.43 × 89.60 × 175 mm,
    4098 × 2560 px (≈ 35 µm). Owner confirmation is requested.
  - `addMachineList.cfgx` lists the configured machines (YAML-like).
- The `.3mf` file association points at Creality Print 7.1, so the hand-off must launch the
  configured slicer by executable path, **never** via the shell association.
- PrusaSlicer is also installed (`%APPDATA%\PrusaSlicer`, INI bundles).

### 6.2 Orca profile resolution (AM-10)
1. Search roots, in order:
   - `user\*\machine\` (all user ids; `default` first);
   - `system\*\machine\`;
   - `<install>\resources\profiles\*\machine\`.
2. Parse JSON with `serde_json`. Values are strings (`"220x0"`) or arrays of strings.
3. Resolve `inherits` by name through the same roots. Child keys override parent keys (whole
   value, no array merging). The depth limit is 16, and cycles are an error.
4. Map to `Machine`:
   - `printable_area` → bed polygon (rect detection when it has 4 axis-aligned points);
   - `printable_height`;
   - `bed_exclude_area`;
   - `nozzle_diameter` → nozzles / slot count;
   - `printer_model`, `name`;
   - `min_layer_height` / `max_layer_height` (first element).
   
   The key is `orca:<preset name>`. `MachineSource::Orca` keeps the preset name, which the
   hand-off and IO-04 can write as the printer preset name in the project config.
5. Presets with `"instantiation": "false"` (abstract bases) are not listed.

Prusa INI (`bed_shape = 0x0,250x0,…`, `max_print_height`, `nozzle_diameter = 0.4,0.4`) and
Chitubox `.cfgx` map the same way.

### 6.3 Hand-off (AM-06)
1. Resolve the plate items to meshes and effective transforms (`amg-features::am`).
2. Build an `amg_io` 3MF model:
   - one object per item, with the mesh in body coordinates;
   - build-item transform = `translate(−slicer_origin) · T`;
   - object name = body name;
   - per-object extruder = item filament slot;
   - per-object colour from the body appearance;
   - unit = millimetre;
   - plate thumbnail when RND-09 is available.

   With `SlicerFlavor::Orca` / `Prusa`, IO-03/IO-04 add the per-object extruder metadata the
   slicer reads (see S16 requests to S12).
3. Write to `<handoff dir>\<design>-<plate>-<yyyymmdd-hhmmss>.3mf`. The default dir is
   `%LOCALAPPDATA%\Amalgam\handoff`; the 20 newest files are kept. Write to `.tmp` and rename.
4. Launch with `std::process::Command::new(exe).args(args with {file} substituted)`:
   - spawned detached, never waited on;
   - on Windows with `CREATE_NEW_PROCESS_GROUP | DETACHED_PROCESS`, so closing Amalgam does not
     kill the slicer.

   Orca's documented CLI is `orca-slicer [input files…] [options…]`, so a bare path opens the
   file in the GUI. Chitubox takes the file path as its first argument (verified in AM-06).
5. Chitubox format: 3MF if the AM-06 check shows Chitubox imports our 3MF with positions;
   otherwise STL (the plate's items merged in plate coordinates). Chitubox re-places objects on
   import anyway, so STL is no real loss for resin.

---

## 7. References
- B. Ezair, F. Massarwi, G. Elber. *Orientation analysis of 3D objects toward minimal support
  volume in 3D-printing.* Computers & Graphics 51 (2015) 117–124.
- X. Zhang, X. Le, A. Panotopoulou, E. Whiting, C. C. L. Wang. *Perceptual models of preference
  in 3D printing direction.* ACM TOG 34(6), 2015.
- J. Vaněk, J. A. G. Galicia, B. Beneš. *Clever Support: efficient support structure generation
  for digital fabrication.* CGF 33(5), 2014. (AM-08)
- R. Schmidt, N. Umetani. *Branching support structures for 3D printing.* SIGGRAPH 2014 Studio.
  (AM-08)
- P. Delfs, M. Tows, H.-J. Schmid. *Optimized build orientation of additive manufactured parts
  for improved surface quality and build time.* Additive Manufacturing 12 (2016).
- P. M. Pandey, N. V. Reddy, S. G. Dhande. *Improvement of surface finish by staircase machining
  in fused deposition modeling.* JMPT 132 (2003); K. Thrimurthulu, P. M. Pandey, N. V. Reddy.
  *Optimum part deposition orientation in FDM.* IJMTM 44 (2004).
- M. Langelaar. *An additive manufacturing filter for topology optimization of print-ready
  designs.* SMO 55 (2017). (S14 GEN-06 overhang constraint uses the same α convention.)
- E. K. Burke et al. *Complete and robust no-fit polygon generation for the irregular stock
  cutting problem.* EJOR 179 (2007). (AM-05)
- C. Schranz, *Tweaker-3* (GitHub `ChristophSchranz/Tweaker-3`), `MeshTweaker.py`.
- OrcaSlicer `src/libslic3r/Orient.cpp`, `src/libslic3r/SLA/Rotfinder.cpp`,
  `src/libslic3r/PrintConfig.cpp` (AGPL-3.0). Read for behaviour; **no code is copied**.
- OrcaSlicer wiki, *CLI mode* (`orca-slicer [input files...] [options...]`).
