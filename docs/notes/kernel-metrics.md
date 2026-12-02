# Kernel metrics: corpus pass rates and strategy timings

Measured numbers for the S20 hardening WPs (design note `kernel-robustness.md` §6). Each
hardening WP adds a dated section with its before/after table; the KH-02 (fillet) and KH-05
(loft) harnesses append their rows here as well. Numbers come from the tests and benches named
in each section, on the shared development machine (16 logical cores, other workers running), OCCT 8.0.1.

Column meanings (robustness note §6):
- **valid Ok**: `Ok` that passes an independent check: BRepCheck, every face in a closed solid
  with positive volume, and the case's volume oracle within its slack.
- **invalid Ok**: `Ok` that fails that check (target 0).
- **valid Ok above 1e-3 mm tol**: valid `Ok`s whose largest sub-shape tolerance exceeds the
  1e-3 mm cap ("valid but sloppy"; the robust gate refuses them).
- **Err**: a classified error (`FailureClass` other than `Other`).
- **non-direct**: accepted by a strategy other than the direct op.

## 2026-11-28 — KH-17: booleans, raw OCCT vs `robust_boolean`

Source: `cargo nextest run -p amg-brep --features occt -E 'binary(robust)' --no-capture`
(`robust_boolean_beats_raw_occt_on_near_coincident_cases`). Raw = `OcctKernel::boolean` /
`split` with the validation policy off (so OCCT's own invalid results are visible); robust =
`robust_boolean` / `robust_split` with `RetryPolicy::recompute()` (and `exhaustive()`). The
BREP-04 corpus rows count the 131 cases that expect a result (the 5 expected-error cases stay
errors under both). The near-coincident set is `robust::corpus::near_coincident(100, 0x4b483137)`:
10 families × 10 cases, face offsets `{0, ±1e-7, ±1e-6, ±1e-5, ±1e-4}` mm, rotations
`{0, ±1e-7, ±1e-6}` rad and tilts `{±1e-6 … ±1e-3}` rad, each with an analytic volume oracle.
Times are wall times of the whole call (debug-optimised test profile), not criterion.

| set | cases | valid Ok | invalid Ok | valid Ok above 1e-3 mm tol | Err | non-direct | p50 ms | p95 ms |
|---|---|---|---|---|---|---|---|---|
| BREP-04 corpus, raw OCCT | 131 | 131 (100.0 %) | 0 | 0 | 0 | 0 | 2.90 | 6.80 |
| BREP-04 corpus, robust recompute | 131 | 131 (100.0 %) | 0 | 0 | 0 | 0 | 4.29 | 9.56 |
| near-coincident 100, raw OCCT | 100 | 99 (99.0 %) | 1 | 3 | 0 | 0 | 2.70 | 14.12 |
| near-coincident 100, robust recompute | 100 | 99 (99.0 %) | 0 | 0 | 1 | 3 | 4.03 | 18.68 |
| near-coincident 100, robust exhaustive | 100 | 99 (99.0 %) | 0 | 0 | 1 | 3 | 4.07 | 15.43 |

Per family (near-coincident set; every family not listed is 10/10 valid for both):

| family | raw | robust recompute |
|---|---|---|
| `ShiftedCopy` (a copy of the box moved by `(d, d, 0)`) | 9 valid, **1 invalid Ok** (`BadOrientationOfSubshape`, near-035) | 10 valid (1 via the fuzzy ladder) |
| `SkewCoaxial` (coaxial cylinders, second axis tilted 1e-6…1e-3 rad) | 10 "valid", **3 above the tolerance cap** (1.4e-3, 3.3e-2, 5.4e-2 mm) | 9 valid within the cap (2 via the ladder), 1 `ToleranceTooLarge` error (near-039: every strategy keeps 5.4e-2 mm) |

**Reading.** OCCT 8.0.1 handles plain near-coincidence (offsets down to 1e-7 mm, tangent
cylinders, flush pockets, point and line contact) without help: raw and robust both reach 100 %
there. The robust layer's gain is in correctness, not in pass rate. Raw OCCT returned
4 unusable `Ok`s (1 invalid, 3 "valid" with tolerances up to 54× the cap). `robust_boolean`
fixes 3 of them (1 invalid → valid through `fuzzy 1e-5 mm`, 2 sloppy → within the cap through
the ladder) and reports the fourth as a classified `ToleranceTooLarge` error instead of
returning it. Usable results (valid and within the cap): **96 → 99** of 100, invalid `Ok`
**1 → 0**. `exhaustive()` (adds `Full` healing) does not recover near-039. Done-when 1 target
(≥ 95 % valid `Ok`, zero invalid `Ok`) is met.

**exact_only** (Done-when 2): `RetryPolicy::exact_only()` gives byte-identical `.brep` text,
history and warnings to the raw op on all 136 corpus cases and on 97 of the 100 generated
cases. The remaining 3 are the `SkewCoaxial` results above the 1e-3 mm cap, which the gate
refuses (`exact_only` is the raw op plus the gate).

**Determinism** (Done-when 3): 119 inputs (the 100 generated cases + the 19 boolean corpus
cases flagged `determinism`; 3 of them accept a non-direct strategy) give identical `.brep`
bytes, history and `RobustReport` (timing removed) over three runs, on 1-thread and 8-thread
rayon pools.

**Deadline** (Done-when 4): a 1030-face plate cut (about 10 s to finish) under a 300 ms
attempt deadline returns `Timeout` after 341 ms through `Chain` (the strategy behind it never
runs) and after 568 ms through `robust_boolean` (operand volumes for the gate included).

**KH-17 fix (2026-11-28, `POLICY_VERSION` 2).** The proptest's random draws hit
`SkewCoaxial` fuses at offset 1e-7 mm and tilt ±1e-3 rad. There OCCT's exact fuse returns both
cylinders unmerged (volume `ΣV` = 1570.80 against 1178.10 mm³), and the volume bounds accepted
it. The gate now refuses overlapping result solids (`Validation::disjoint_solids`).

| set | cases | valid Ok | classified Err | invalid Ok |
|---|---|---|---|---|
| proptest case space, every distinct case | 612 | 610 (99.7 %) | 2 | 0 |
| proptest sampling, seeds 0..200 × 48 | 9600 | 9575 (99.74 %) | 25 | 0 |

The 100-case table above is unchanged: its seed draws neither case.

### Overhead of the direct path (S20 target: ≤ raw op + validation, < 5 %)

`cargo bench -p amg-brep --features occt --bench robust`, criterion medians, release:

| case | raw | raw + gate | robust (direct accepted) | robust vs raw + gate |
|---|---|---|---|---|
| blind hole (box − cylinder) | 1.66 ms | 2.87 ms | 2.93 ms | +2.2 % |
| 202-face plate pair cut | 409 ms | 687 ms | 704 ms | +2.4 % |

The gate itself (BRepCheck, closed-solid and volume checks) costs 70–75 % on top of the raw
op. A first version spawned one deadline thread per attempt and summed every operand face
area up front: +15.7 % / +7.3 %. A single process-wide deadline thread and computing the
areas only for fuzzy attempts brought it under 5 %.

## 2026-11-28 — KH-20: kernel speed of extrude-cut and shell

Measured on the shared development machine with another worker building (13–16 GB free RAM),
**not on an idle machine**; the owner re-measures. Release (`bench`) profile, OCCT 8.0.1 with
8 OCCT threads (the default, half the cores). "Before" is the same binary with the KH-20 fast
paths off (`AMG_KERNEL_FAST_PATHS=0`), so both columns ran under the same load. 25-run medians
come from the fixed samples the benches print before criterion runs; criterion medians from
two full criterion runs each.

### Budgets (S04 benches, `amg-features`)

| bench (budget) | before | after | change |
|---|---|---|---|
| `budget/sol-extrude-cut`, 25-run medians (< 80 ms) | 116.3, 116.4, 121.7, 122.1, 122.9 ms | 101.4, 102.2, 104.8, 106.0, 106.4 ms | median 121.7 → 104.8 ms (−14 %) |
| `budget/sol-extrude-cut`, criterion | 112.9, 113.0 ms | 99.7, 99.9 ms | −11.6 % |
| `budget/sol-shell-preview`, 25-run (< 100 ms) | 336.3 ms (KH-20 start), 369 ms (SOL-06) | 311.6, 336.2 ms | no change (no valid fast path, below) |
| `budget/sol-shell-preview`, criterion | — | 315.0, 313.6 ms | |
| `budget/sol-shell-full`, criterion | — | 336.7, 337.8 ms | |

Neither budget is met. The extrude-cut's boolean alone is above 80 ms (below).

### Kernel level (`cargo bench -p amg-brep --features occt --bench kernel_speed`)

Same inputs as the S04 benches, built in `tests/common/speed_parts.rs`.

| call | 25-run medians | criterion |
|---|---|---|
| boolean cut 198-gon prism (200 faces) − 100-gon prism, default `BoolOpts`, before the inverted-check cache | 89.4, 91.5, 90.6 ms | |
| same, with the cache (the body's check cached, the tool's still run) | 85.9, 87.7, 84.1 ms | |
| same, `check_inverted: false` (both checks skipped) | 79.7–82.0 ms | |
| same, serial (`parallel: Some(false)`) | 120.0–128.5 ms | |
| same, `use_obb: true` | 82.0–89.2 ms | |
| `unify_same_domain` of the 300-face cut result, plain / skip | 21.6–22.4 / 11.1–11.6 ms | |
| boolean + unify, fast paths off / on (`kh20/cut-198-100-{plain,fast}`) | — / 91.7–99.6 ms | 111.8, 112.6 / 95.8, 93.3 ms |
| shell of the star prism (100 faces), top removed, −0.3 mm, intersection join | 308–316 ms | 318.7, 312.3 ms |
| shell of the 94-hole plate (100 faces), same | 636–648 ms | 642.7, 637.2 ms |

### Where the time goes (`AMG_OCCT_PROFILE=1`)

Per-call averages over the 26 runs of `budget/sol-extrude-cut`, from OCCT's progress scopes and
the shim's own steps (tracing on, so about 10 % above the plain timings).

**Boolean cut (`BRepAlgoAPI_BooleanOperation`, CUT, parallel), ~95 ms traced:**

| phase | ms |
|---|---|
| shim: detach operands, set up, DS init before the first progress step | 4.8 |
| intersection (`BOPAlgo_PaveFiller`): init 0.9, VF 0.6, VE 0.7, EF 7.0, FF 6.6, repeat 0.6, section edges 11.0, section edge intersection 1.5, projections 0.8, the rest between named steps 8.4 | 38.1 |
| result: splits of edges 1.2, splits of containers 7.8, splits of faces 13.1, **splits of solids 22.6** (incl. the inverted-solid checks), history 4.3, post-treatment 0.5, rest 0.8 | 50.3 |
| shim: status 0.4, history recording 1.2 | 1.6 |

**`unify_same_domain` (SOL-01 `simplify`), plain run ~22 ms:** `BRepBuilderAPI_Copy` 6.8 ms,
`ShapeUpgrade_UnifySameDomain::Build` 11–18 ms, history 2.4 ms. With the skip: copy, the
candidate scan and the history (~9–11 ms in all).

**Shell of the star prism (`BRepOffset_MakeOffset::MakeThickSolid`), ~362 ms traced:**

| phase | ms |
|---|---|
| shim: copy 2.9, curvature check 1.1, set-up and input check 3.1 | 7.1 |
| edge analysis 0.5, offset faces 2.5 | 3.0 |
| **`BRepOffset_Inter3d::ConnexIntByInt`** ("Intersecting offset faces") | **91.1** |
| **`BRepOffset_Inter3d::ContextIntByInt`** (the removed top face against every offset face; printed under "Creating unique intersection", the scope before it) | **207.1** |
| edge intersections (3D 8.6, from vertices 6.4, on faces 20.2), loops 2.3, history 2.4, shells 2.2, solid 2.4 | 44.5 |
| shim: canonical order 6.1, regularity 0.5, history 3.2 | 9.8 |

**Reading.** For an inward offset, `ContextIntByInt` intersects the removed face *as it is*
(bounded, 98 edges) with every enlarged offset face. `BRepOffset_Tool::Inter3D` then cannot
use its analytic plane–plane path (both faces must be unbounded) and runs a full
`BOPAlgo_PaveFiller` per pair, so the cost grows with (offset faces × edges of the removed
face). Outward (`offset > 0`) OCCT enlarges the removed face first (`ExtentContext`), and the
same shell takes 73 ms. `ConnexIntByInt` also runs one PaveFiller per adjacent pair of enlarged
offset faces. Together they are ~300 of ~313 ms, and none of OCCT's options reach them.

## 2026-11-28 — KH-02: fillet corpus, raw `MakeFillet` baseline

Source: the ignored test `kernel_corpus::full_fillet_corpus`
(`cargo nextest run -p amg-brep --features occt --run-ignored only -E 'test(full_fillet_corpus)'`),
or `cargo run -p amg-brep --features occt --example kernel-harness -- run --report fillet.json`
(same numbers; `amg-cli kernel harness` with `--features occt` wraps the same calls). Every case
runs in a worker process (4 slots, 50 cases per worker, 60 s timeout). **Raw** =
`OcctKernel::fillet` (`BRepFilletAPI_MakeFillet`) with the validation policy off, so OCCT's own
invalid results are visible. Times are the fillet call alone (input build and judging excluded),
test profile (opt-level 1, dependencies 2), shared machine; the whole run takes 0.7 s wall.

Corpus (`tests/golden/kernel/fillet/`, report schema 1): 216 cases = 150 synthetic from
`seeds.toml` (`prism_vertical_edges` 60, `prism_mixed_edges` 35, `boolean_stack` 35,
`radius_too_large` 20) + 66 handmade (`handmade/<name>/`, 5 of them clean failures). No
owner/harvested cases yet (`AMG_TESTDATA_DIR` unset). The `smoke` subset has 44 cases.

Column meanings as above, plus: **valid Ok / expecting success** = the success rate;
**clean failures** = classified `Err` (any `FailureClass` but `Other`/`Panic`) on cases that
expect one. A *valid* `Ok` passes BRepCheck, is one closed solid of positive volume, and matches
the case's volume oracle (exact: 1e-6 relative; bounds: generator-specific) and face count.

| set | cases | valid Ok / expecting success | clean failures / expecting one | invalid Ok | crashes | timeouts | p50 ms | p95 ms |
|---|---|---|---|---|---|---|---|---|
| all, raw | 216 | 183 / 191 (95.8 %) | 25 / 25 | 3 | 1 | 0 | 2.94 | 17.97 |
| `synthetic`, raw | 150 | 126 / 130 (96.9 %) | 20 / 20 | 3 | 1 | 0 | 3.68 | 21.08 |
| `handmade`, raw | 66 | 57 / 61 (93.4 %) | 5 / 5 | 0 | 0 | 0 | 1.58 | 9.99 |
| `smoke`, raw | 44 | 39 / 39 (100.0 %) | 5 / 5 | 0 | 0 | 0 | 2.50 | 11.75 |
| `prism_vertical_edges`, raw | 60 | 60 / 60 (100.0 %) | – | 0 | 0 | 0 | 3.21 | 7.84 |
| `prism_mixed_edges`, raw | 35 | 32 / 35 (91.4 %) | – | 3 | 0 | 0 | 15.24 | 40.07 |
| `boolean_stack`, raw | 35 | 34 / 35 (97.1 %) | – | 0 | 1 | 0 | 3.88 | 8.88 |
| `radius_too_large` (20 synthetic + 5 handmade), raw | 25 | – | 25 / 25 | 0 | 0 | 0 | 2.18 | 3.35 |
| `corner3`, raw | 23 | 19 / 23 (82.6 %) | – | 3 | 0 | 0 | 10.00 | 31.49 |
| `concave`, raw | 35 | 34 / 35 (97.1 %) | – | 1 | 0 | 0 | 6.80 | 32.68 |
| `near_limit`, raw | 8 | 6 / 8 (75.0 %) | – | 0 | 0 | 0 | 1.60 | 10.69 |

Baseline counts (Done-when 3): **success 183 of 191 (95.8 %), clean failure 25 of 25,
invalid Ok 3, crash 1, timeout 0; p50 2.94 ms, p95 17.97 ms.** A second full run gave the same
verdicts for every case (times within ±20 %). `HardenedKernel` (`--strategy hardened`) gives
identical verdicts: it forwards `fillet` until KH-03. Volume deviation of valid results with an
exact oracle: p50 2.2e-16, max 7.2e-11 relative (the polynomial-blend case; every
`prism_vertical_edges` result is within 1.6e-15).

The 8 cases that do not pass (the targets for KH-03/KH-04/KH-19):

| case | verdict | what |
|---|---|---|
| `synthetic/prism_mixed_edges-0008`, `-0013`, `-0016` | **invalid Ok** | top-edge + vertical fillets meeting at `corner3` vertices: `SelfIntersectingWire`, `UnorientableShape`; two also lose 3.7–4.3 mm³ below the volume bounds |
| `synthetic/boolean_stack-0005` | **crash** | `STATUS_ACCESS_VIOLATION` (0xC0000005) inside `MakeFillet` (box 22.7 × 25.3 × 13.6 with a pocket and a box boss, 5 edges, r = 0.553); reproducible on every run (KH-09 candidate) |
| `handmade/cube-edge-r10-full` | NotDone | r = the face width: both adjacent faces consumed (a quarter-round prism) |
| `handmade/cube-all-edges-r5-sphere` | NotDone | r = half the cube side: the rounded cube degenerates to a sphere |
| `handmade/near-flat-vertex-r5`, `-r50` | InvalidInput | `MakeFillet::Add` refuses a 178° crease as a tangent (G1) edge, so no blend is possible |

**Reading.** Raw OCCT 8.0.1 fillets single vertical edges of prisms, rims, holes, bosses,
pockets, loops and plain three-edge cube corners reliably and exactly. Its failures cluster in
mixed vertical + top edges meeting at a vertex (all 3 invalid Oks), in limit radii that consume
a whole face, and in nearly flat creases. Two kinds of failure are not fixed by a better
blend alone. The invalid Oks come back as `Ok`, so only an independent validation gate (KH-03's
chain runs every result through `robust::validate`) catches them. The crash ends the process,
so until KH-09 has an upstream fix only a process boundary (this harness, or `WriteAhead`
capture for the app) turns it into a record. Every `radius_too_large` case fails
cleanly, but with class `NotDone`, not `RadiusTooLarge` (0 of 25 class matches): naming the
class and the max radius is KH-03 Done-when 3–4.

**Exact-volume oracle check** (Done-when 2, `kernel_corpus::exact_volume_oracle_matches_tessellation`):
on `prism_vertical_edges` seeds 0–19 (1–8 fillets each), the formula
`V = h·(A − Σ_convex f + Σ_concave f)`, `f(a) = r²(cot(a/2) − (π − a)/2)` agrees with the
signed volume of a 2e-4 mm / 0.01 rad tessellation of OCCT's result within **7.7e-7** relative
(worst case; target 1e-4), and with `BRepGProp` within **6.5e-16**.

**Smoke subset** (Done-when 4, `kernel_corpus::golden_fillet_smoke`): 44 cases in 0.23 s
under nextest (target < 2 min), checked against `tests/golden/kernel/fillet-baseline.toml`
(the 208 ids raw passes). `golden_fillet_smoke_catches_a_broken_case` breaks two
baseline-passing cases on purpose (an injected `NotDone`, a volume oracle off by 1 %) and both
come back as regressions.

**Process isolation** (Done-when 5, `kernel_corpus::harness_survives_crashes_and_hangs`): a
worker that ends with `STATUS_ACCESS_VIOLATION` inside a case gives a `Crash` record
("exit code: 0xc0000005 … during op"), an aborting one a `Crash`, a hanging one a `Timeout`
after the 5 s test timeout. The cases after each run in a fresh worker and pass. The real
access violation of `boolean_stack-0005` goes through the same path in every full run.

### Upstream candidates (KH-09)

| corpus case | issue | status |
|---|---|---|
| `fillet/synthetic/boolean_stack-0005` | access violation in `BRepFilletAPI_MakeFillet::Build` (OCCT 8.0.1) | found by KH-02; reproducer (`kernel-harness show --id boolean_stack-0005`, then a Draw script) still to write |
| `fillet/synthetic/prism_mixed_edges-0008` (and `-0013`, `-0016`) | `MakeFillet` returns an invalid shape (`SelfIntersectingWire`) at a convex vertex where a vertical and two top edges are filleted | found by KH-02 |

## 2026-11-29 — KH-05: loft corpus, raw `ThruSections` and `MakePipeShell` baselines

Source: the ignored test `kernel_corpus::full_loft_corpus`
(`cargo nextest run -p amg-brep --features occt --run-ignored only -E 'test(full_loft_corpus)'`),
or `cargo run -p amg-brep --features occt --example kernel-harness -- run --loft --report loft.json`
(same verdicts). Worker processes as for KH-02 (4 slots, 50 cases per worker, 60 s timeout).
Two strategies, both raw OCCT 8.0.1 with the validation policy off:
- **raw** = `OcctKernel::thru_sections` (`BRepOffsetAPI_ThruSections`, compatibility check on,
  smooth or ruled as the case asks; the op every loft case records);
- **pipe_shell** = `OcctKernel::pipe` (`BRepOffsetAPI_MakePipeShell`) with every section as a
  profile (point sections as vertices), corrected Frenet, transformed corners, along the case's
  centerline or, without one, the spine through the section centres (a line when they are
  collinear, else a C1 spline). This is the third engine of the KH-08 chain
  (`robust::corpus::loft::to_pipe`).

Times are the op alone, test profile, shared machine. The whole run takes 195 s wall, because
three `pipe_shell` cases hit the 60 s timeout.

Corpus (`tests/golden/kernel/loft/`): **164 cases** = 120 synthetic from `seeds.toml`
(`loft_translated` 16, `loft_similar_ruled` 14, `loft_random_stack` 40, `loft_tangent_chains` 14,
`loft_apex` 14, `loft_rails` 10, `loft_centerline` 12) + 44 handmade classics
(`handmade/<name>/`: 2 clean failures, 3 shells). 56 cases have an exact volume (prism `A·h`,
frustum `h/3·(A₁ + A₂ + √(A₁A₂))`, cone `A·h/3`, Pappus `A·L`); the rest have volume bounds. No
owner lofts: `AMG_TESTDATA_DIR` is unset on this machine, so `$AMG_TESTDATA_DIR/kernel/loft/owner/`
(QUESTIONS #7) is skipped with a notice. The `smoke` subset has 35 cases.

A *valid* loft `Ok` passes BRepCheck and is one closed solid (a shell for the 3 open-section
cases). It matches the volume oracle (`mass_props`, see below) **and** reproduces its input:
- every section sample is within **1e-4 mm** of the result;
- every rail sample is within **1e-3 mm**;
- on `g1` cases, no normal jumps by more than **1e-6 rad** across a smooth lateral edge.

| set | cases | valid Ok / expecting success | clean failures / expecting one | invalid Ok | crashes | timeouts | p50 ms | p95 ms |
|---|---|---|---|---|---|---|---|---|
| all, raw | 164 | 146 / 162 (90.1 %) | 1 / 2 | 14 | 0 | 0 | 4.60 | 254.84 |
| all, pipe_shell | 164 | 111 / 162 (68.5 %) | 2 / 2 | 44 | 0 | 3 | 8.41 | 619.87 |
| `synthetic`, raw | 120 | 106 / 120 (88.3 %) | – | 11 | 0 | 0 | 5.56 | 392.96 |
| `handmade`, raw | 44 | 40 / 42 (95.2 %) | 1 / 2 | 3 | 0 | 0 | 2.42 | 12.31 |
| `smoke`, raw | 35 | 31 / 33 (93.9 %) | 1 / 2 | 3 | 0 | 0 | 3.09 | 68.49 |
| `exact`, raw | 56 | 56 / 56 (100.0 %) | – | 0 | 0 | 0 | 2.62 | 9.10 |
| `loft_translated`, raw | 16 | 16 / 16 (100.0 %) | – | 0 | 0 | 0 | 4.47 | 16.74 |
| `loft_similar_ruled`, raw | 14 | 14 / 14 (100.0 %) | – | 0 | 0 | 0 | 2.06 | 6.12 |
| `loft_random_stack`, raw | 40 | 37 / 40 (92.5 %) | – | 0 | 0 | 0 | 43.43 | 850.68 |
| `loft_tangent_chains`, raw | 14 | 14 / 14 (100.0 %) | – | 0 | 0 | 0 | 3.81 | 5.43 |
| `loft_apex`, raw | 14 | 14 / 14 (100.0 %) | – | 0 | 0 | 0 | 2.62 | 9.10 |
| `loft_rails`, raw | 10 | 0 / 10 (0.0 %) | – | 10 | 0 | 0 | 3.17 | 4.55 |
| `loft_centerline`, raw | 12 | 11 / 12 (91.7 %) | – | 1 | 0 | 0 | 9.26 | 15.21 |
| `orientation`, raw | 23 | 23 / 23 (100.0 %) | – | 0 | 0 | 0 | 62.09 | 850.68 |
| `start_vertex`, raw | 47 | 44 / 47 (93.6 %) | – | 0 | 0 | 0 | 30.91 | 850.68 |
| `edge_count`, raw | 49 | 46 / 49 (93.9 %) | – | 0 | 0 | 0 | 30.56 | 850.68 |
| `tangent_chain`, raw | 79 | 74 / 79 (93.7 %) | – | 2 | 0 | 0 | 9.57 | 550.84 |
| `point_section`, raw | 19 | 19 / 19 (100.0 %) | – | 0 | 0 | 0 | 2.42 | 9.10 |
| `synthetic`, pipe_shell | 120 | 73 / 120 (60.8 %) | – | 40 | 0 | 3 | 10.85 | 808.98 |
| `handmade`, pipe_shell | 44 | 38 / 42 (90.5 %) | 2 / 2 | 4 | 0 | 0 | 3.43 | 17.92 |
| `smoke`, pipe_shell | 35 | 24 / 33 (72.7 %) | 2 / 2 | 9 | 0 | 0 | 5.89 | 373.47 |
| `exact`, pipe_shell | 56 | 49 / 56 (87.5 %) | – | 7 | 0 | 0 | 4.60 | 11.05 |
| `loft_translated`, pipe_shell | 16 | 16 / 16 (100.0 %) | – | 0 | 0 | 0 | 5.03 | 13.22 |
| `loft_similar_ruled`, pipe_shell | 14 | 14 / 14 (100.0 %) | – | 0 | 0 | 0 | 5.23 | 11.60 |
| `loft_random_stack`, pipe_shell | 40 | 9 / 40 (22.5 %) | – | 24 | 0 | 3 | 85.93 | 2569.12 |
| `loft_tangent_chains`, pipe_shell | 14 | 14 / 14 (100.0 %) | – | 0 | 0 | 0 | 9.19 | 15.20 |
| `loft_apex`, pipe_shell | 14 | 8 / 14 (57.1 %) | – | 6 | 0 | 0 | 5.78 | 13.18 |
| `loft_rails`, pipe_shell | 10 | 0 / 10 (0.0 %) | – | 10 | 0 | 0 | 4.69 | 6.90 |
| `loft_centerline`, pipe_shell | 12 | 12 / 12 (100.0 %) | – | 0 | 0 | 0 | 28.60 | 58.34 |
| `orientation`, pipe_shell | 23 | 6 / 23 (26.1 %) | – | 11 | 0 | 3 | 114.90 | 2551.90 |
| `start_vertex`, pipe_shell | 47 | 16 / 47 (34.0 %) | – | 24 | 0 | 3 | 52.49 | 2551.90 |
| `edge_count`, pipe_shell | 49 | 19 / 49 (38.8 %) | – | 23 | 0 | 3 | 51.39 | 2551.90 |
| `point_section`, pipe_shell | 19 | 11 / 19 (57.9 %) | – | 8 | 0 | 0 | 5.21 | 13.18 |

Baselines (Done-when 3):
- **Raw `ThruSections`:** success 146 of 162 (90.1 %), clean failure 1 of 2, invalid Ok 14,
  crash 0, timeout 0, p50 4.60 ms, p95 254.84 ms.
- **Raw `MakePipeShell`:** success 111 of 162 (68.5 %), clean failure 2 of 2, invalid Ok 44,
  crash 0, timeout 3, p50 8.41 ms, p95 619.87 ms.

Accuracy of the valid results:
- Volume deviation where an exact oracle exists: raw p50 2.5e-15, max 3.6e-3 (the Pappus cases,
  slack 5e-3); pipe_shell p50 3.4e-15, max 9.2e-7.
- Largest section deviation: 8.9e-8 mm (raw), 7.7e-5 mm (pipe_shell).
- Largest G1 jump on the 17 `g1` cases: 2.1e-8 rad (raw), 1.5e-8 rad (pipe_shell). OCCT's
  smooth loft is G1 across tangent joints.

Both clean-failure counts are classified `Err`s with class `NotDone`, not the `SectionPreprocess`
the cases expect (0 of 2 class matches; KH-06's job). Repeated runs gave the same verdicts.

**Failure taxonomy** (Done-when 2). `robust::corpus::loft::label_record` labels every failing
loft record, and the test asserts that none is left unlabelled. The class is the case's
preprocessing hazard where it has one, in the priority order `open_closed`, `coincident`,
`orientation`, `edge_count`, `start_vertex`, `point_section`, `tangent_chain`. Without a hazard it
is the stage the failure showed up in. Missed rails and a missed Pappus volume on a centerline
case count as `surface`.

| class | stage | raw | pipe_shell |
|---|---|---|---|
| `preprocessing:coincident` | preprocessing | 1 | 0 |
| `preprocessing:orientation` | preprocessing | 0 | 17 |
| `preprocessing:edge_count` | preprocessing | 3 | 13 |
| `preprocessing:start_vertex` | preprocessing | 0 | 1 |
| `preprocessing:point_section` | preprocessing | 0 | 8 |
| `surface` | surface | 13 | 12 |

The stage each of these failures showed up in (`CaseRecord::loft_stage`):
- raw: surface 14 (3 `NotDone`, 11 missed rails), validity 2, sewing 1;
- pipe_shell: surface 42 (missed sections or rails, `uncompatible wires`, 3 timeouts), validity 8
  (point-section volumes), sewing 1.

What fails:

| case(s) | strategy | verdict | what |
|---|---|---|---|
| `loft_rails-*` (10), `handmade/rails-pinched-square` | both | invalid Ok, `surface` | neither engine has rails: the lofts miss the bulging rails by 0.24–3.2 mm (KH-18) |
| `loft_random_stack-0007`, `-0009`, `-0030` | raw | `NotDone`, `edge_count` | `ThruSections` gives up on mixed segment counts (star, ellipse and blob mixes) |
| `loft_centerline-0009`, `handmade/s-bend-rounded-rects` | raw | invalid Ok, `surface` | `ThruSections` ignores the centerline: 0.96–1.06 % above the Pappus volume |
| `handmade/coincident-sections` | raw | invalid Ok, `coincident` | two sections in one plane give an open shell instead of a clean failure |
| `loft_random_stack-*` (31 of 40) | pipe_shell | 24 invalid Ok, 4 `uncompatible wires`, 3 timeouts | `MakePipeShell` does not match reversed, shifted or differently segmented sections: sections missed by up to 5.4 mm |
| `loft_apex-*` cones and bicones (6), `handmade/bicone-hexagon`, `handmade/dome-circles-apex` | pipe_shell | invalid Ok, `point_section` | a vertex as the **last** profile gives 1.6–2.0× the cone volume (BREP-15's golden has the vertex first, which works) |
| `handmade/open-arcs-shell` | pipe_shell | invalid Ok, `surface` | open sections missed by 4.5e-3 mm |

**Reading.** With its compatibility check, raw `ThruSections` is a strong baseline for section
preparation. Every exact case passes: prisms through shifted, reversed and differently split
sections, frusta and cones. So does every orientation, start-vertex and point-section case. Its
failures are missing features (rails, centerlines) and three mixed-segment `NotDone`s.
`MakePipeShell` is only a fallback for sections that are already matched. It reproduces
translated, similar, tangent-chain and centerline lofts exactly. But it loses 31 of 40 random
stacks to unmatched sections, and every cone with a trailing apex (KH-08's fallback should
reverse the order). The measurable work for KH-06 is the 3 `edge_count` `NotDone`s, the
coincident case and the clean-failure classes; for KH-18 it is the rails and centerline cases.

**Volume measurement.** Loft and pipe results are measured with `mass_props` (BREP-19). The
fixed-order `Shape::volume` that the fillet corpus uses misreads many-span B-spline lateral faces.
On the blob lofts it was 2.6–6 % off the exact prism and frustum volumes; raw and pipe_shell
agreed with each other. With `mass_props` both match the oracle to 1e-15.

**Smoke subset** (Done-when 4, `kernel_corpus::golden_loft_smoke`): 35 cases × 2 strategies in
50–56 s under nextest (target < 2 min). It is checked against its own baseline,
`tests/golden/kernel/loft-baseline.toml` (raw passes 147 ids, pipe_shell 113). On the subset, raw
gets 31/33 + 1/2 and pipe_shell 24/33 + 2/2. `golden_loft_smoke_catches_a_broken_case` breaks two
baseline-passing cases on purpose (an injected `NotDone`, a volume oracle off by 1 %), and both
come back as labelled regressions. The test runs in CI's `occt` job (the `golden_` selection).
The `golden` job's archive has no OCCT, as for the fillet smoke.

## 2026-11-28 — KH-03: fillet strategy chain (`robust::fillet`), before/after

Source: `kernel_corpus::full_fillet_corpus`, which since KH-03 runs every case with both
strategies (`raw` = `OcctKernel::fillet` with the validation policy off; `hardened` =
`HardenedKernel` with `RetryPolicy::recompute()`, which now routes `fillet` through
`robust::fillet::fillet`). Same machine, harness and profile as the KH-02 baseline; times are the
fillet call alone, test profile. Before = the KH-02 baseline re-run at the start of KH-03 (raw
and hardened were identical then: the decorator forwarded fillets). Reports:
`D:/coding/amalgam-handoff/kh03/{before-raw,after}.json` (not committed).

| set | before (raw = hardened) | after, hardened | change |
|---|---|---|---|
| all: valid Ok / expecting success | 183 / 191 (95.8 %) | 183 / 191 (95.8 %) | 0 |
| all: clean failures / expecting one | 25 / 25 | 25 / 25 | 0 |
| all: **invalid Ok** | **3** | **0** | −3 (now classified `VertexBlend` errors) |
| all: crashes | 1 | 1 | 0 (`boolean_stack-0005`, OCCT access violation, still isolated) |
| expected class matched (`RadiusTooLarge` on the 25 too-large cases) | 0 / 25 | **25 / 25** | +25 |
| errors naming ≥ 1 failing edge and a meaningful class | 29 / 29 (OCCT names all) | 32 / 32 | |
| regressions against the KH-02 baseline | – | **0** | |
| p50 / p95 ms, all | 3.18 / 18.41 | 7.65–11.29 / 59–83 | gate on every result; failures run isolation + max radius |
| p50 ms, `prism_vertical_edges` (all direct) | 3.61 | 5.44–7.57 | gate (BRepCheck, volume) |
| p50 ms, `radius_too_large` | 1.75 | 50–71 | `max_radius` bisection (12 + 2 fillets per failing edge) |

Per tag, after (hardened): `synthetic` 126/130, 0 invalid; `handmade` 57/61; `smoke` 39/39;
`prism_vertical_edges` 60/60; `prism_mixed_edges` 32/35, 0 invalid (raw 3); `boolean_stack`
34/35 + 1 crash; `corner3` 19/23, 0 invalid (raw 3); `concave` 34/35, 0 invalid (raw 1);
`near_limit` 6/8. Raw numbers are unchanged from KH-02. Hardened errors by class: 26
`RadiusTooLarge`, 3 `VertexBlend`, 2 `InvalidInput`, 1 `NotDone`. No corpus case is accepted by
a non-direct strategy: every direct result that the gate refuses (the 3 corner-3 invalid Oks)
also fails with every later strategy (shape variants and healing give the same invalid shape;
the sequential ones end in `ChFiDS_WalkingFailure` or in a radius propagated into a neighbour
edge, see below). The later strategies are exercised by injected-fault tests
(`robust_fillet::chain`).

**The 8 cases that still fail** (unchanged set; none is reachable by a strategy around
`MakeFillet`):

| case | after | owner |
|---|---|---|
| `prism_mixed_edges-0008`, `-0013`, `-0016` | `VertexBlend`, 9 / 6 / 3 edges named (was invalid Ok) | KH-19 corner patches |
| `boolean_stack-0005` | `Crash` (access violation in `MakeFillet`, every strategy dies in the direct attempt) | KH-09 |
| `cube-edge-r10-full` | `RadiusTooLarge`, max radius 9.99756 mm (r = the face width) | KH-04 (a blend that consumes a face) |
| `cube-all-edges-r5-sphere` | `NotDone`, edge 0 | KH-04/KH-19 |
| `near-flat-vertex-r5`, `-r50` | `InvalidInput` (`MakeFillet::Add` refuses a 2° crease) | KH-04 (analytic plane/plane blend) |

**Done-when 1 is not met:** "+10 percentage points" is above 100 % from a 95.8 % baseline, and
"≥ 50 % of the 8 baseline failures fixed" needs 4 of the cases above, which belong to other WPs.

**Max radius** (`robust_fillet::corpus_failures_name_edges_classes_and_max_radii`): on the 25
cases with an analytic limit (20 `radius_too_large` + 5 handmade too-large), `max_radius` is
within **6.0e-4** relative of the limit (worst; target 2 %), all exact (`r̂` works, `1.02·r̂`
fails), class `RadiusTooLarge`. On the other failures (`max_radius_is_consistent_on_inflated_radii`:
the 95 `prism_vertical_edges` + `boolean_stack` cases with every radius ×4, 52 failures, 69 failing
edges with `r̂` below the request): **69 of 69 exact**.

**Proptest** (`robust_fillet::generated_parts_are_valid_or_classified`, seed `0x4b483033`, 256
distinct parts from the four generators, seeds 1000–999999, worker processes): hardened 199
valid Ok + 57 classified Err (each naming edges), 0 invalid Ok, 0 crashes; raw on the same parts
199 valid, 53 classified, **4 invalid Ok**.

**Overhead when the direct attempt is accepted** (`cargo bench -p amg-brep --features occt
--bench robust -- robust-fillet`, criterion medians; target "≤ raw + validation, < 5 %"):

| part | raw | raw + gate | robust (direct accepted) | vs raw + gate |
|---|---|---|---|---|
| 10 mm cube, 4 vertical edges r 2 | 3.04 ms | 5.19 ms | 5.25 ms | +1.1 % |
| 10 mm cube, 12 edges r 1 | 7.03 ms | 12.72 ms | 12.68 ms | −0.3 % (noise) |

A first version computed the gate's volume bound from `sub_geom` lengths and projected normals
(+12.6 % / +6.7 %); lines and circles now take their length from the parameter range and planes
their normal from the surface.

## 2026-11-29 — KH-04: analytic fast-path fillet, before/after

Source: `kernel_corpus::full_fillet_corpus` (both strategies in worker processes, 4 slots, test
profile, shared machine with another worker building), plus the in-process tests of
`tests/robust_fillet_analytic.rs`. `hardened` = `HardenedKernel` with `RetryPolicy::recompute()`,
whose `fillet` now runs the analytic fast path (`robust::fillet::fillet` → `robust::analytic`)
before the KH-03 chain. Before = the KH-03 numbers above (same corpus, same baseline). Reports:
`D:/coding/amalgam-handoff/kh04/{after.json,after.txt,scope.txt}` (not committed).

**Scope as built.** Constant radius, the default `Rational` blend shape, one input solid, and
every edge (after `MakeFillet`-style tangent propagation) either straight between two planes or a
circle between planes, cylinders and cones on its axis. Each contact strip must lie inside its
face (boundary edges and other strips sampled at a quarter of the contact distance), and each end
vertex must be one the booleans resolve exactly: a perpendicular planar end face, a tangent
junction with the same section, or a vertex of three planes and three edges of the same
convexity, where the tool runs on past the end face (two filleted edges there make a miter). Three
filleted edges at a vertex are out of scope (KH-19).

| set | before (KH-03, hardened) | after (KH-04, hardened) | raw `MakeFillet` (same run) |
|---|---|---|---|
| **`analytic & !corner3`: valid Ok / expecting success** (Done-when 1) | 161 / 165 (97.6 %) | **164 / 165 (99.4 %)** | 161 / 165 (97.6 %) |
| all: valid Ok / expecting success | 183 / 191 (95.8 %) | 186 / 191 (97.4 %) | 183 / 191 |
| all: clean failures / expecting one | 25 / 25 | 25 / 25 | 25 / 25 |
| all: invalid Ok | 0 | 0 | 3 |
| all: crashes | 1 | 1 (`boolean_stack-0005`, out of scope: two filleted edges meet at a vertex of mixed convexity) | 1 |
| regressions against `fillet-baseline.toml` | – | **0** (Done-when 5) | – |
| cases the fast path accepts | – | 147 of 215 run in process (68 out of scope, 0 refused) | – |
| p50 / p95 ms, all | 7.65–11.29 / 59–83 | 22.20 / 74.50 | 3.43 / 16.56 |
| p50 / p95 ms, `analytic & !corner3` | 9.95 | 23.39 / 69.54 | 2.96 / 12.78 |
| **p50 / p95 ms, the 147 fast-path cases** (Done-when 3) | – | **17.93 / 60.06** | **3.20 / 8.95** |

The three cases KH-04 gains (all `handmade`, now in the hardened baseline):

| case | raw / KH-03 | KH-04 |
|---|---|---|
| `cube-edge-r10-full` | `NotDone` (r = the face width) | valid, both faces consumed, volume exact |
| `near-flat-vertex-r5` | `InvalidInput` (`MakeFillet::Add` refuses a 178° crease) | valid, 2° cylinder blend, volume exact |
| `near-flat-vertex-r50` | `InvalidInput` | valid, volume exact |

The one remaining failure of the subset is the OCCT access violation `boolean_stack-0005`
(KH-09): two of its five edges meet at a vertex of mixed convexity, which the fast path leaves to the chain, so `MakeFillet` still
runs and crashes.

**Exactness** (Done-when 2, `robust_fillet_analytic::fast_path_results_are_exact_and_tight`):
all 147 fast-path results are one BRepCheck-valid solid; 99 have an exact volume oracle, worst
deviation **1.4e-11** relative (target 1e-6; the harness median is 0). Every result's
`max_tolerance` is ≤ 1e-5 mm except `fillet-after-chamfer-r1`, whose input already has 1e-4 mm
(the fast path caps at `max(1e-5, input tolerance)`). All fast-path acceptances used the exact
boolean; no fuzzy rung was needed. Where every tool ends exactly the gate's volume bounds shrink to
the analytic volume ± 1e-7 relative, so a wrong boolean result cannot pass.

**Out of scope = unchanged** (Done-when 4, `robust_fillet_analytic::other_cases_equal_the_chain_alone`):
for all 68 corpus cases the fast path does not accept, `fillet` returns the same `.brep` text,
history and report (timings aside) as `chain_only`, the KH-03 chain alone.

**Time** (Done-when 3, **not met**): on the cases it takes, the fast path is about 6× slower than
raw `MakeFillet` (p50 17.9 vs 3.2 ms; per-case median ratio 6.3). Its time is the General Fuse
cut (and fuse for concave edges) plus the gate: `AMG_OCCT_PROFILE=1` on a 6-edge prism shows
about 25 ms in BOPAlgo's intersection phases and 1–2 ms in tools, scope and history. One cube
edge costs about 5 ms in the boolean against about 1.5 ms for `MakeFillet`. Tried without effect:
`check_inverted: false`, `use_obb`, serial booleans (2× slower). Running tools past
perpendicular end faces instead of stopping in them (no coplanar caps) brought the fast-path
p50 from about 25 to 18–20 ms. With OCCT 8.0.1's booleans the fast path cannot beat `MakeFillet`
on cases `MakeFillet` already does; it pays where `MakeFillet` fails.

Criterion (`cargo bench -p amg-brep --features occt --bench robust -- robust-fillet`): the group
`robust-fillet/cube-4-vertical` gains `fast-path` (`fillet`, fast path accepted) next to `raw`,
`raw+gate` and `robust-direct` (now `chain_only`).

## 2026-11-29 — KH-04 follow-up: the fast path only after a direct failure (QUESTIONS #105)

Owner decision (QUESTIONS #105, option (b)): `robust::fillet::fillet` runs `Direct` first and
the analytic fast path only when the direct attempt fails, is rejected by the gate, or is refused
as invalid input (`MakeFillet::Add` on a 2° crease); then the rest of the KH-03 chain.
`POLICY_VERSION` 5. Source: `kernel_corpus::full_fillet_corpus` (worker processes, 4 slots, test
profile, shared machine), report `D:/coding/amalgam-handoff/kh04/after-105.json` (not committed),
plus `tests/robust_fillet_analytic.rs`. "Direct-solved" = the 183 cases raw `MakeFillet` passes
(in process: the 183 cases whose chain accepts `Direct`).

| Done-when | KH-03 (policy 3) | KH-04, fast path first (policy 4) | **KH-04, fast path after `Direct` (policy 5)** |
|---|---|---|---|
| 1. `analytic & !corner3` valid Ok / 165 | 161 (97.6 %) | 164 (99.4 %) | **164 (99.4 %)**, same 3 gains |
| 2. fast-path results: exact-oracle worst deviation, tolerance | – | 1.4e-11, ≤ 1e-5 mm | **1.37e-11** (147 cases, `analytic_only`), ≤ 1e-5 mm¹ |
| 3. direct-solved: hardened p50 / p95 ms | 9.26 / 32.74 | 19.47 / 60.32 | **6.07 / 22.57** |
| 3. direct-solved: raw p50 / p95 ms (same run) | 5.10 / 21.88 | 3.82 / 15.91 | 3.27 / 14.80 |
| 3. direct-solved: per-case median hardened / raw (same run) | 1.76 | 5.58 | **1.83** |
| 4. direct-solved + out-of-scope + refused, same as `chain_only` | – | 68 (out of scope) | **183 + 29 + 0** (bit-identical `.brep`, history, report) |
| 5. regressions against `fillet-baseline.toml` | 0 | 0 | **0** |
| all: valid Ok / 191, invalid Ok, crashes | 183, 0, 1 | 186, 0, 1 | 186, 0, 1 |

¹ `fillet-after-chamfer-r1`: its input already has 1e-4 mm (cap `max(1e-5, input)`). The three
gains through `fillet`: volume deviation 0, 0 and 5.6e-16, tolerance ≤ 1e-6 mm, 7–9 ms each
(direct failure + fast path).

**Done-when 3 (reworded: unchanged vs KH-03).** For the cases `MakeFillet` does, `fillet` *is*
the KH-03 chain: `other_cases_equal_the_chain_alone` checks the same `.brep` text, history and
report as `chain_only` for all 183, and the fast path does not run (no attempt logged). Absolute
harness times move with the machine load (the KH-03 run's raw p50 was 5.10 ms, this run's 3.27
ms); the load-independent per-case ratio to raw `MakeFillet` is 1.83 (KH-03: 1.76, the first
KH-04 order: 5.58).

Criterion (`cargo bench -p amg-brep --features occt --bench robust -- robust-fillet`, shared
machine): `robust` (`fillet`) now matches `robust-direct` (`chain_only`): cube-4-vertical
4.87 vs 4.99 ms (raw 2.73, raw+gate 4.75), cube-12-edges 14.2 vs 16.2 ms (raw 6.74), inside each
other's noise. `fast-path` (`analytic_only`, the fast path alone) on cube-4-vertical: 12.4 ms;
that cost is now paid only where `MakeFillet` failed.

## 2026-11-30 — KH-06: loft section preprocessing (`robust::loft::prepare`), before/after

Source: `kernel_corpus::full_loft_corpus` (OCCT 8.0.1, `--features occt`, 4 workers), which since
KH-06 also runs the strategy `prepared`: `robust::loft::prepare` on the sections, then raw
`ThruSections` on the prepared wires. This stubs KH-08's builder with OCCT, so failures that
remain are surface, sewing or validity failures of `ThruSections`.

The stub (`corpus::loft::to_prepared`) needed two adjustments:
- A prepared segment that lies on the curve of one input edge is rebuilt on that edge's own
  curve (line, circle, ellipse, B-spline) over the matching parameter range. Only merged chains
  stay B-splines. Converting the circle and ellipse edges of a stack to their exact rational
  B-spline copies alone, with no other change, already made `ThruSections` fail (`NotDone`) on
  4 of 4 probed random stacks.
- The merged form (tangent chains joined into one curve) is tried first. When `ThruSections`
  returns an error on it, the stub uses the unmerged preparation. Without merging, 5
  tangent-chain cases broke G1 (up to 0.10 rad). With merging only, 13 random stacks gave
  `NotDone`.

| set | cases | valid Ok / expecting success | clean failures / expecting one | invalid Ok | crashes | timeouts | p50 ms | p95 ms |
|---|---|---|---|---|---|---|---|---|
| all, raw | 164 | 146 / 162 (90.1 %) | 1 / 2 | 14 | 0 | 0 | 4.90 | 296.16 |
| all, pipe_shell | 164 | 111 / 162 (68.5 %) | 2 / 2 | 43 | 0 | 4 | 8.57 | 662.77 |
| all, prepared | 164 | 148 / 162 (91.4 %) | 2 / 2 | 14 | 0 | 0 | 2.89 | 26.38 |
| `orientation`, prepared | 23 | 22 / 23 (95.7 %) | 0 / 0 | 1 | 0 | 0 | 14.22 | 36.94 |
| `start_vertex`, prepared | 47 | 46 / 47 (97.9 %) | 0 / 0 | 1 | 0 | 0 | 10.40 | 31.50 |
| `edge_count`, prepared | 49 | 48 / 49 (98.0 %) | 0 / 0 | 1 | 0 | 0 | 9.37 | 31.50 |
| `tangent_chain`, prepared | 79 | 76 / 79 (96.2 %) | 0 / 0 | 3 | 0 | 0 | 4.52 | 31.49 |
| `point_section`, prepared | 19 | 19 / 19 (100.0 %) | 0 / 0 | 0 | 0 | 0 | 1.75 | 7.54 |
| `coincident`, prepared | 3 | 2 / 2 (100.0 %) | 1 / 1 | 0 | 0 | 0 | 1.60 | 1.85 |
| `open_closed`, prepared | 1 | 0 / 0 (100.0 %) | 1 / 1 | 0 | 0 | 0 | 0.00 | 0.00 |

(The raw and pipe_shell rows are this run's; their passing sets equal `loft-baseline.toml`.
The p50/p95 of `prepared` time only the `ThruSections` op. The rewrite before it, which runs
`prepare`, builds the wires and makes the trial loft of the merged form, took p50 5.2 ms, p95
25.1 ms and at most 46.3 ms.)

Failure taxonomy (KH-06 Done-when 1: zero `preprocessing:*` failures for `prepared`):

| class | stage | raw | pipe_shell | prepared |
|---|---|---|---|---|
| `preprocessing:coincident` | preprocessing | 1 | 0 | 0 |
| `preprocessing:orientation` | preprocessing | 0 | 17 | 0 |
| `preprocessing:edge_count` | preprocessing | 3 | 13 | 0 |
| `preprocessing:start_vertex` | preprocessing | 0 | 1 | 0 |
| `preprocessing:point_section` | preprocessing | 0 | 8 | 0 |
| `surface` | surface | 13 | 12 | 13 |
| `validity` | validity | 0 | 0 | 1 |

For `prepared`, a failure is labelled with the case's hazard only when `prepare` itself
reported it. A failure of `ThruSections` on prepared wires gets its observed stage. What fails:
- the 11 rail cases and 2 centerline cases, as with raw (KH-18);
- `loft_random_stack-0021`: an invalid `Ok` (`InvalidPointOnCurve`) on both the merged and the
  unmerged preparation. Raw passes this case. It is tagged `orientation`, `edge_count`,
  `start_vertex` and `tangent_chain`, so the strict count of hazard-tagged `prepared` failures
  is 1.

Fixed against raw: the 3 mixed-segment `NotDone`s (`loft_random_stack-0007`, `-0009`, `-0030`)
and `handmade/coincident-sections`, which is now a classified `SectionPreprocess` failure and
not an open shell. Both clean-failure cases now report the expected class (2 of 2
`class_matches`; raw had 0 of 2).

Accuracy of the valid `prepared` results:
- largest section deviation 1.1e-7 mm;
- volume deviation where an exact oracle exists: p50 2.7e-15, max 3.5e-3 (the Pappus cases,
  slack 5e-3);
- the 17 `g1` cases have no smooth lateral edge left: merged chains give one lateral face per
  chain.

**Tangent-merge threshold (S20 Open question 5, `loft_corpus_joint_angles`).** The corpus has 2827
section joints. 1316 of them are G1 to within 2.1e-14 rad, and the smallest corner is 0.162 rad.
Nothing lies between 1e-12 and 1e-3 rad. `MERGE_ANGLE` stays at the design note's 1e-6 rad
(`1e3 × Tolerance::angular`). The corpus has no DXF-imported sketches; the looser 1e-4 rad
suggested for those is still unmeasured.

**Speed** (Done-when 4, `benches/loft_prepare.rs`, release, on a machine shared with another
build):
- `budget/loft-prepare-6x32`: 6 irregular 32-gons, median 1.65 ms (budget 5 ms);
- `loft-prepare/6x32-mixed`: every other section a circle of 32 arcs (merged, free seams),
  median 3.86 ms;
- `loft_prepare::prepare_is_fast_enough` at the test profile (opt-level 1): median 1.8–2.9 ms.

## 2026-11-30 — KH-08: the loft builder (`robust::loft::build`), before/after

Source: `kernel_corpus::full_loft_corpus` (OCCT 8.0.1, `--features occt`, 4 workers), which since
KH-08 also runs the strategy `builder`: `robust::loft::build` under `RetryPolicy::recompute()`
(own engine → `ThruSections` on the prepared wires → `MakePipeShell`, each result through the
validation gate), with the case's rails or centerline as the guide. The raw, pipe_shell and
prepared rows are this run's; their passing sets equal `loft-baseline.toml` (unchanged), which
gained `[strategy.builder]` (149 ids).

| set | cases | valid Ok / expecting success | clean failures / expecting one | invalid Ok | crashes | timeouts | p50 ms | p95 ms |
|---|---|---|---|---|---|---|---|---|
| all, raw | 164 | 146 / 162 (90.1 %) | 1 / 2 | 14 | 0 | 0 | 4.08 | 275.54 |
| all, pipe_shell | 164 | 111 / 162 (68.5 %) | 2 / 2 | 43 | 0 | 4 | 6.58 | 557.89 |
| all, prepared | 164 | 148 / 162 (91.4 %) | 2 / 2 | 14 | 0 | 0 | 2.13 | 23.11 |
| all, builder | 164 | 149 / 162 (92.0 %) | 2 / 2 | 1 | 0 | 0 | 16.30 | 362.83 |
| `loft_translated`, builder | 16 | 16 / 16 (100.0 %) | 0 / 0 | 0 | 0 | 0 | 6.96 | 23.29 |
| `loft_similar_ruled`, builder | 14 | 14 / 14 (100.0 %) | 0 / 0 | 0 | 0 | 0 | 12.41 | 59.82 |
| `loft_random_stack`, builder | 40 | 39 / 40 (97.5 %) | 0 / 0 | 0 | 0 | 0 | 48.36 | 624.74 |
| `loft_tangent_chains`, builder | 14 | 14 / 14 (100.0 %) | 0 / 0 | 0 | 0 | 0 | 57.54 | 135.73 |
| `loft_apex`, builder | 14 | 14 / 14 (100.0 %) | 0 / 0 | 0 | 0 | 0 | 4.78 | 35.00 |
| `loft_rails`, builder | 10 | 0 / 10 (0.0 %) | 0 / 0 | 0 | 0 | 0 | 0.21 | 0.28 |
| `loft_centerline`, builder | 12 | 12 / 12 (100.0 %) | 0 / 0 | 0 | 0 | 0 | 129.89 | 562.27 |
| `exact`, builder | 56 | 55 / 56 (98.2 %) | 0 / 0 | 1 | 0 | 0 | 7.89 | 32.78 |
| `g1`, builder | 17 | 17 / 17 (100.0 %) | 0 / 0 | 0 | 0 | 0 | 57.71 | 135.73 |
| `tangent_chain`, builder | 79 | 77 / 79 (97.5 %) | 0 / 0 | 1 | 0 | 0 | 57.54 | 562.27 |

**Done-when 1** (≥ 98 % without rails and centerlines): 135 of 137 cases expecting success
(98.5 %). Engines of the 150 builder `Ok`s: own 131, `MakePipeShell` 14 (13 of them centerline
cases, the only engine that follows a centerline until KH-18), `ThruSections` 5. The rail cases
fail cleanly (no engine takes rails before KH-18). The two misses:
- `loft_random_stack-0019`: every engine's result self-intersects (the own patch check, OCCT's
  tessellation and, in an earlier run, OCCT's `BOPAlgo_ArgumentAnalyzer` with 9 findings all
  agree), and the `MakePipeShell` result misses the sections by 2.99 mm. Raw and prepared pass
  it only because the corpus judge has no self-interference check.
- `handmade/circle-3-arcs-to-4-arcs`: valid, but 2.4e-5 below its exact volume (see Done-when 3).

Fixed against raw: `coincident-sections` (clean `SectionPreprocess`), the 3 mixed-segment
`NotDone` stacks (`-0007`, `-0009`, `-0030`), `handmade/s-bend-rounded-rects` and
`loft_centerline-0009`; against prepared also `loft_random_stack-0021` (KH-06's leftover
`InvalidPointOnCurve`: the own engine builds it).

**Done-when 2**: the one invalid `Ok` is the volume miss above; every builder `Ok` passes
BRepCheck and the solid check, and every own-engine `Ok` passes the cross-check of its
self-interference on OCCT's tessellation. Closed sections give one closed solid
(`loft_build::closed_sections_give_closed_solids_and_open_ones_shells`, the ring loft included).

**Done-when 3**: section deviation on the B-rep (corpus judge, against the input wires): own
engine ≤ 7.7e-6 mm (131 results), `ThruSections` ≤ 1.1e-8 mm, `MakePipeShell` ≤ 5.9e-5 mm (its
gate allows 1e-4; 7 centerline results are above `fit_tol`). Exact-oracle volumes: 55 of 56
within 1e-6 (p50 5.9e-15, max 6.6e-11). The exception, `circle-3-arcs-to-4-arcs`, is a merged
3-arc circle lofted to a merged 4-arc one: `amg_nurbs`' G1 repair re-approximates the patch at the
tangent seam (sections within 6.1e-7 mm), and the volume comes out 2.4e-5 low.
`loft_build::exact_oracle_volumes`: prism 0, frustum 0, cone 5.6e-12.

**Done-when 4** (`loft_build`, OCCT `eval_surface` on the result faces at 100 boundary points):

| end condition | target face | G1 (rad) | G2 (relative to 1/r) |
|---|---|---|---|
| `Tangent` | cylinder side (rim section) | 1.5e-8 | — |
| `Smooth` | cylinder side (rim section) | 1.5e-8 | 5.0e-15 |
| `Tangent` | planar disc (rim section) | 0 | — |
| `Smooth` | planar disc (rim section) | 0 | 3.4e-14 |
| `Tangent` | half cylinder across a ruling (κ = 1/r) | 0 | — |
| `Smooth` | half cylinder across a ruling (κ = 1/r) | 0 | 1.8e-15 |

**Done-when 6** (`benches/loft_build.rs`, release, machine shared with another worker):
- `budget/loft-build-6x8-preview` (6 octagons, `interactive` without BRepCheck): 14.6 ms
  (budget 100 ms);
- `budget/loft-build-6x8-validated` (`recompute`: BRepCheck, solid, self-interference): 16.8 ms
  (budget 300 ms);
- `loft-build/6x8-circles-g1` (G1 start to a cylinder, validated): 11.4 ms.

OCCT's `BOPAlgo_ArgumentAnalyzer` (`check` with `self_interference`) took 350–400 ms on the
typical loft alone, flags every closed one-face lateral (a face meeting itself at its seam) and
ran for more than 10 minutes on 14-patch random stacks, so the loft gate does not use it: the own
engine tests its sampled patches for crossings, the OCCT engines' results are tested on OCCT's
tessellation the same way. Corpus timing of own-engine results: p50 14 ms, p95 143 ms; the
slowest are two random stacks with 14 matched segments (625 ms, 2.3 s).

## 2026-11-30 — KH-18: rails and centerlines in the loft builder, before/after

Source: `kernel_corpus::full_loft_corpus` (OCCT 8.0.1, `--features occt`, 4 workers), strategy
`builder` = `robust::loft::build` under `RetryPolicy::recompute()`, which since KH-18 takes the
case's rails (own engine with Gordon patches, then the own topology with OCCT `GeomFill_Gordon`
patches) and centerline (own engine with RMF intermediate sections, then `MakePipeShell`). The raw,
pipe_shell and prepared rows are unchanged; `loft-baseline.toml` `[strategy.builder]` gained the 11
rail ids (160), no other list changed.

| set | cases | valid Ok / expecting success | clean failures / expecting one | invalid Ok | crashes | timeouts | p50 ms | p95 ms |
|---|---|---|---|---|---|---|---|---|
| all, builder (KH-08) | 164 | 149 / 162 (92.0 %) | 2 / 2 | 1 | 0 | 0 | 16.30 | 362.83 |
| **all, builder (KH-18)** | 164 | **160 / 162 (98.8 %)** | 2 / 2 | 1 | 0 | 0 | 18.33 | 186.11 |
| `loft_rails`, builder | 10 | 10 / 10 (100.0 %) | 0 / 0 | 0 | 0 | 0 | 47.94 | 86.59 |
| `loft_centerline`, builder | 12 | 12 / 12 (100.0 %) | 0 / 0 | 0 | 0 | 0 | 19.93 | 483.45 |
| `rails` (+ `rails-pinched-square`), builder | 11 | 11 / 11 (100.0 %) | 0 / 0 | 0 | 0 | 0 | 47.94 | 86.59 |
| `centerline` (+ 2 handmade), builder | 14 | 14 / 14 (100.0 %) | 0 / 0 | 0 | 0 | 0 | 19.93 | 483.45 |
| `synthetic`, builder | 120 | 119 / 120 (99.2 %) | 0 / 0 | 0 | 0 | 0 | 29.15 | 269.49 |
| `handmade`, builder | 44 | 41 / 42 (97.6 %) | 2 / 2 | 1 | 0 | 0 | 6.95 | 80.79 |
| `loft_random_stack`, builder | 40 | 39 / 40 (97.5 %) | 0 / 0 | 0 | 0 | 0 | 53.36 | 678.27 |
| `exact`, builder | 56 | 55 / 56 (98.2 %) | 0 / 0 | 1 | 0 | 0 | 6.93 | 34.70 |

**Done-when 1** (≥ 98 % on the whole corpus, rails and centerlines included): 160 of 162 cases
expecting success (98.8 %); without rails and centerlines unchanged at 135 / 137 (98.5 %).
Engines of the 161 builder `Ok`s: own 155 (11 railed, 13 centerline), `ThruSections` 5,
`MakePipeShell` 1 (`loft_centerline-0000`, below). The two misses are KH-08's:
`loft_random_stack-0019` (self-intersecting with every engine) and the one invalid `Ok`,
`handmade/circle-3-arcs-to-4-arcs` (valid solid, volume 2.4e-5 below its cylinder oracle from
`amg_nurbs`' G1 repair; excepted by name since KH-08). No other invalid `Ok`.

**Done-when 2** (railed own results, corpus judge on the B-rep): rails within 2.0e-6 mm (`fit_tol`
1e-5; p50 4.6e-7), sections within 7.2e-11 mm, largest result tolerance after sewing 4.4e-6 mm
(sewing at 1e-5 adds nothing above it). `loft_guides` tests: hexagons with an outward and an
inward rail 7.8e-7 / 9.0e-7 mm (rail / tolerance), circles with one rail 2.7e-11 / 1e-7, a square
with four pinching rails 3.9e-15 / 1e-7; the OCCT `GeomFill_Gordon` engine alone on the hexagons
8.4e-15 / 1e-7.

**Done-when 3**: a rail ending 0.5 mm off the last hexagon gives `RailMiss { rail: 1, section: 2,
distance: 0.482 }` (the closest approach is to an edge next to the vertex), a rail missing the
middle section `RailMiss { rail: 0, section: 1, .. }`.

**Done-when 4**: centerline own results keep their sections within 1.3e-13 mm (13 cases;
`MakePipeShell` gave up to 5.9e-5). Pappus volumes of constant sections: −7.0e-4 … +1.9e-4
relative (oracle slack 5e-3). `loft_guides::centerline_loft_keeps_sections_and_does_not_flip`:
four turned rectangles on a non-planar spline path, 4 intermediates per gap; the largest frame
step between neighbouring skinned sections (first-vertex direction after a minimal-rotation
transport between their normals) is 3.0° (limit 5°), sections within 2.6e-14 mm. Circles on a
120° arc: volume 1.1e-6 off Pappus with the centerline, 4.3e-3 without it.

`loft_centerline-0000` (rounded rects scaled 0.7–1.3 along an arc) still goes to `MakePipeShell`:
with the intermediate sections the own skin crosses its start cap (the first two sections differ
by a factor 1.8 in area 6.6 mm apart), which the own patch test finds and the gate rejects.

**Speed** (`benches/loft_build.rs`, release, shared machine): `4x8-rails-2` (four octagons, two
rails) 50.0 ms preview / 59.8 ms validated; `4x8-centerline` (four octagons on a quarter circle,
4 intermediates per gap) 33.7 / 44.4 ms; KH-08's typical 6 × 8 loft unchanged at 14.7 / 17.2 ms
(budgets 100 / 300 ms). Corpus: railed results p95 87 ms (the validated railed result is also
tessellated for the crossing test, since Gordon patches do not share v-samples).

## 2026-12-02 — KH-19: three-edge corner patches, own patch vs `GeomPlate` (Open question 2)

The analytic fast path (KH-04) now plans three-edge corners of planes: setback blends, the
corner region cut out along Bézier face paths, a G1 patch over the 6-sided hole, sewing, and a
continuity check inside the fillet (G0 ≤ 1e-5 mm, G1 ≤ 0.5° at 50 samples per patch edge).
`POLICY_VERSION` 6. Sources: `kernel_corpus::full_fillet_corpus` (worker processes, 4 slots,
test profile, shared machine; reports `D:/coding/amalgam-handoff/kh19/{before,after}.json`, not
committed) and `tests/robust_fillet_corner.rs`.

**Done-when 1 and 4 (harness, hardened = `HardenedKernel` → `robust::fillet::fillet`).**

| set | before (policy 5) | **after (policy 6)** |
|---|---|---|
| `corner3` hardened valid Ok / 23 | 19 (82.6 %) | **22 (95.7 %)** |
| `corner3` hardened p50 / p95 ms | 27.44 / 450.51 | 16.57 / 526.88 |
| `prism_mixed_edges` hardened / 35 | 32 | **35** |
| all hardened valid Ok / 191, invalid Ok, crashes | 186, 0, 1 | **189**, 0, 1 |
| all raw valid Ok / 191 (unchanged code path) | 183 | 183 |
| regressions against `fillet-baseline.toml` | – | **0** (3 ids added) |

Gains: `prism_mixed_edges-0008` (also needs the KH-19 mixed two-blend vertex: two convex top
edges at a reflex polygon vertex, each blend ending in its section plane), `-0013`, `-0016`;
`MakeFillet` returns invalid shapes on all three (self-intersecting wires), and the chain now
accepts `CornerPatch` after the failed `Direct` attempt: 949 / 527 / 470 ms through the whole
chain. Still failing: `cube-all-edges-r5-sphere` (r = half the cube, the strips meet at the
face centres; no setback fits) and the KH-09 crash `boolean_stack-0005` (not corner3). The
other 19 corner3 cases are still solved by `Direct` (OCCT's own vertex blend), bit-identically
(`robust_fillet_analytic::other_cases_equal_the_chain_alone`).

**Done-when 2 (`corner_patches_are_g1`).** Every corner the fast path builds on the corpus with
the default (own) patch, 41 corners in 19 cases (`analytic_only`, so also cases `Direct`
solves): worst G0 1.1e-7 mm and G1 0.0009° to the faces around the patch, 1.9e-14 mm and 0.22°
between the patch's own quads, at 50 samples per edge (foot points on both faces' surfaces).

**Done-when 3: both candidates (`both_candidates_are_measured`, `print_corner_patches`).**
Same corners, same setbacks, cut-out and sewing; only the fill differs. `GeomPlate` =
`BRepOffsetAPI_MakeFilling` through `BrepKernel::fill_patch` (G1 to every support face, its
defaults: degree 3, 15 points per edge, 2 iterations); for `GeomPlate` the numbers are those
of the first corner of the case the fillet's own check (50 samples per edge) refused. The own
patch's inner G0 is ≤ 1.9e-14 mm on every case.

| case | corners | own: ms / corner | own: G0 mm | own: G1° faces / quads | `GeomPlate`: gap mm / G1° |
|---|---|---|---|---|---|
| `prism_mixed_edges-0007` | 1 | 363 | 6.5e-8 | 0.0001 / 0.020 | 1.75e-3 / 1.53 |
| `prism_mixed_edges-0008` | 2 | 327 | 1.5e-8 | 0.0003 / 0.043 | 3.95e-4 / 0.60 |
| `prism_mixed_edges-0013` | 1 | 364 | 1.6e-8 | 0.0001 / 0.020 | 6.93e-4 / 1.02 |
| `prism_mixed_edges-0015` | 1 | 397 | 3.1e-8 | 0.0001 / 0.023 | 2.91e-4 / 0.25 |
| `prism_mixed_edges-0016` | 1 | 312 | 2.0e-8 | 0.0009 / 0.045 | 1.67e-3 / 1.92 |
| `prism_mixed_edges-0017` | 1 | 328 | 6.3e-8 | 0.0001 / 0.197 | 1.01e-3 / 1.01 |
| `prism_mixed_edges-0025` | 1 | 377 | 2.7e-8 | 0.0001 / 0.019 | 6.55e-4 / 0.66 |
| `prism_mixed_edges-0026` | 1 | 299 | 1.1e-7 | 0.0002 / 0.020 | 1.59e-3 / 1.04 |
| `prism_mixed_edges-0030` | 1 | 296 | 8.5e-8 | 0.0003 / 0.053 | 9.57e-4 / 0.65 |
| `prism_mixed_edges-0033` | 1 | 376 | 7.6e-8 | 0.0009 / 0.220 | 2.81e-3 / 1.79 |
| `prism_mixed_edges-0034` | 1 | 286 | 4.8e-8 | 0.0001 / 0.007 | 3.62e-4 / 0.36 |
| `boolean_stack-0019` | 1 | 282 | 1.0e-8 | 0.0001 / 0.003 | 1.14e-4 / 0.23 |
| `cube-all-edges-r1` | 8 | 257 | 1.6e-8 | 0.0001 / 0.003 | 1.45e-4 / 0.23 |
| `cube-all-edges-r3` | 8 | 263 | 4.7e-8 | 0.0001 / 0.003 | 5.03e-4 / 0.26 |
| `cube-corner3-mixed-radii` | 1 | 254 | 4.7e-8 | 0.0001 / 0.017 | 1.17e-3 / 1.06 |
| `cube-corner3-r2` | 1 | 271 | 3.1e-8 | 0.0001 / 0.003 | 3.52e-4 / 0.27 |
| `cube-corner3-r4` | 1 | 243 | 6.3e-8 | 0.0001 / 0.003 | 7.04e-4 / 0.27 |
| `l-block-concave-corner` | 1 | 295 | 1.6e-8 | 0.0001 / 0.050 | 4.03e-4 / 1.50 |
| `pocket-all-edges-r1` | 8 | 260 | 1.6e-8 | 0.0001 / 0.045 | 1.28e-3 / 1.91 |
| **within bounds** | 41 | p50 296, p95 377 | ≤ 1.1e-7 | **19 / 19** | **0 / 19** |

**Winner: the own patch** (`corner::DEFAULT_PATCH = Own`; S20 Open question 2 closed).
`GeomPlate` misses G0 by 11–280× at these defaults, so tuning its angle tolerance alone would
not do; a tuned shim (R14 `plate.cpp`) was not built.

**Timings (own patch).** Per corner, the whole fast path (`analytic_only_with`: setback tools
and General Fuse booleans, split, cut-out, patch, sewing, continuity check, history) divided by
the corners: p50 296 ms, p95 377 ms (`both_candidates_are_measured` run alone, debug test
profile, shared machine; 519 / 1083 ms with four test threads at once). Debug-trace laps of one
corner: split 5–10 ms, quads 30–60 ms (up to 4 variants), sewing 10–20 ms, continuity check
~0.1 s (Gauss–Newton foot points on NURBS; 1 s with OCCT projections), history 30 ms; the rest
is the booleans. Above 100 ms, so it only runs inside the chain, which
`amg-features::solid::fillet` runs
in an `amg-jobs` job (deadline, cancel, progress); the corner pass checks cancellation between
steps and quads.

## 2026-12-02 — KH-22: shell on fully filleted parts, raw `MakeThickSolid` vs `robust::shell`

Shell corpus: `tests/golden/kernel/shell/handmade/`, 26 cases written by
`cargo run -p amg-brep --features occt --example gen_shell_corpus`. Each case has an exact
volume oracle at rel. 1e-6: Steiner for the rounded boxes, KH-02's top-loop formula for the
top-rounded box, Pappus for the puck. Run with
`cargo run -p amg-brep --features occt --example kernel-harness -- run --shell --strategy all --jobs 2`
(dev profile, optimized + debuginfo, shared machine). `raw` = `BrepKernel::shell`
(`MakeThickSolid`); `hardened` = `robust::shell::shell` (direct, then the cavity cut). The test
`kernel_corpus::golden_shell_corpus` gates the numbers against
`tests/golden/kernel/shell-baseline.toml`.

| set | cases | raw valid Ok | raw invalid Ok | hardened valid Ok | hardened invalid Ok | hardened p50 / p95 ms |
|---|---|---|---|---|---|---|
| all | 26 | 5 (19.2 %) | 10 | 26 (100 %) | 0 | 54.4 / 85.6 |
| `shell_filleted` | 24 | 3 (12.5 %) | 10 | 24 (100 %) | 0 | 55.7 / 85.6 |
| `collapse` (t ≥ r) | 11 | 0 | 0 | 11 | 0 | 54.2 / 61.9 |
| `tangent_opening` | 19 | 0 | 10 | 19 | 0 | 60.5 / 228.5 |
| `inward` | 22 | 3 | 8 | 22 | 0 | 54.4 / 85.6 |
| `outward` | 4 | 2 | 2 | 4 | 0 | 19.0 / 63.0 |
| `hollow` (no opening) | 3 | 2 | 0 | 3 | 0 | 24.4 / 47.5 |
| `sharp` (direct path) | 2 | 2 | 0 | 2 | 0 | 3.8 / 7.9 |

The raw invalid `Ok`s are the body returned unchanged (inward, intersection join) or invalid
shapes (arc join, outward with an opening). Raw p50 / p95: 3.0 / 19.8 ms. Most raw calls fail
fast in the collapse check.

`filleted_box.step` and the modelled rounded boxes (`tests/robust_shell.rs`, debug-optimized,
single runs):

| part (top removed unless noted) | t (mm) | faces | volume | rel. error vs closed form | accepted | ms |
|---|---|---|---|---|---|---|
| `filleted_box.step` (r 1) | 0.5 | 54 | 930.8997 | 4.2e-14 | `shell_cavity` | 62 |
| `filleted_box.step` | 1 | 30 | 1773.8348 | 4.4e-14 | `shell_cavity` | 65 |
| `filleted_box.step` | 2 | 31 | 3261.8348 | 2.4e-14 | `shell_cavity` | 40 |
| 30 × 20 × 15, r 1 | 0.5 / 1 / 1.5 | 54 / 30 / 31 | | ≤ 8.3e-16 | `shell_cavity` | 39–73 |
| 30 × 20 × 15, r 2 | 1 / 2 / 3 | 54 / 30 / 31 | | ≤ 4.9e-16 | `shell_cavity` | 38–67 |
| 30 × 20 × 15, r 5 | 1 / 5 / 6 | 54 / 30 / 31 | | ≤ 3.2e-16 | `shell_cavity` | 41–67 |
| r 2, outward | 1 / 3 | 54 | | ≤ 1e-15 | `shell_cavity` | 63–71 |
| r 2, hollow | −1 / +1 | 52 | | ≤ 2.6e-15 | `direct` | 20–39 |
| r 2, hollow | −3 | 32 | | 0 | `shell_cavity` | 34 |
| r 2, top and bottom removed | 1 | 56 | | 1.3e-15 | `shell_cavity` | 163 |

Both joins give the same results. Raw `MakeThickSolid` fails every row except the two direct
hollow ones.

Regressions: none. The full fillet corpus is unchanged (raw 183 / 191, hardened 189 / 191).
The full loft corpus is unchanged against its baseline (builder 160 / 162). A sharp box keeps
the direct result bit for bit (same history, same volume).
