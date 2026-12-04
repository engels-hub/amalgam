//! Build-orientation optimisation, CPU reference (S16 AM-04; method in
//! `docs/notes/am-build-prep.md` §5).
//!
//! The search is over the build direction `d` on S² (2 DOF); yaw does not change the score.
//! 1. **Candidates**, in a fixed order: the 6 axis-aligned directions (the "manual" baseline),
//!    the stable poses of the convex hull (merged facets the volume centroid stands on, by
//!    area, ≤ 64; on-plate technologies), the 10 heaviest cells of the area-weighted normal
//!    histogram on a 2 562-cell geodesic grid (face down) and a Fibonacci sphere (1 024, or
//!    4 096 "thorough").
//! 2. **Screen** every candidate at a coarse support resolution (twice the cell, ≤
//!    [`SCREEN_RAYS`] rays). The sphere samples are scored with a bound: a sample whose other
//!    terms already reach the k-th best score of the non-sphere candidates skips its support
//!    pass (all terms are ≥ 0, so it cannot enter the top k).
//! 3. **Refine** the best `refine_top_k` candidates that are ≥ 10° apart by a compass search on
//!    the tangent plane at the full resolution (4° halving to `refine_min_step`, 4 directions,
//!    strict improvement), for elevated items or when there is no stable pose (on-plate items
//!    stay on their stable poses).
//! 4. **Final:** the refined results, the best screened candidates (≥ 10° apart, 2·k) and the 6
//!    axis directions are scored at the full resolution (plus the AM-15 resin terms for the
//!    Resin preset), de-duplicated (< 2°) and the best `n_results` are returned with the AM-02
//!    metrics. Including the axis directions makes the result never worse than the best
//!    axis-aligned orientation.
//!
//! Determinism: fixed candidate order, scores compared with ties broken by candidate index,
//! ordered parallel reductions and no RNG, so the result is the same for any thread count.

mod eval;
mod hull;
pub mod sphere;

use std::sync::atomic::{AtomicU32, Ordering};

use amg_core::glam::{DQuat, DVec3};
use amg_jobs::JobCtx;
use amg_jobs::gpu::Gpu;
use amg_mesh::{ComputeBackend, FaceId, MeshSpatial};
use rayon::prelude::*;
use serde::{Deserialize, Serialize};

pub use eval::{
    GUARD_PENALTY, MIN_CONTACT_AREA, OrientScorer, STAIR_RANGE, build_dir_of, rotation_for,
    rotation_keeping_yaw,
};

use crate::AmError;
use crate::machine::{BuildVolume, Machine, ProcessParams};
use crate::overhang::{AnalysisSettings, OverhangMetrics, OverhangOpts, analyze_overhang};
use crate::resin::{RESIN_PRESET_WEIGHTS, ResinOpts, resin_orientation_terms};

/// Ray budget of the screening pass.
pub const SCREEN_RAYS: u32 = 4096;
/// Maximum stable hull poses used as candidates.
pub const MAX_HULL_POSES: usize = 64;
/// Refinement seeds are at least this far apart (rad).
pub const SEED_SEPARATION: f64 = 10.0 * std::f64::consts::PI / 180.0;
/// Results are at least this far apart (rad).
pub const RESULT_SEPARATION: f64 = 2.0 * std::f64::consts::PI / 180.0;
/// First pattern-search step (rad).
pub const REFINE_START_STEP: f64 = 4.0 * std::f64::consts::PI / 180.0;
/// Cap on the pattern-search evaluations per seed.
const MAX_REFINE_EVALS: usize = 160;

/// Weights of the score terms (note §5.3). All terms are dimensionless and ≥ 0.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct OrientWeights {
    /// `V_support / V_ref`.
    pub support_volume: f64,
    /// `A_overhang_projected / A_total`.
    pub overhang_area: f64,
    /// `height / diag`.
    pub height: f64,
    /// `1 − min(A_contact, A_cref) / A_cref` (FFF).
    pub contact: f64,
    /// `A_support_on_cosmetic / A_cosmetic`.
    pub cosmetic: f64,
    /// Stair-stepping `Σ A·|n·d| / A_total` over sloped faces.
    pub staircase: f64,
    /// Resin peel force `peak_area / V^(2/3)` (AM-15).
    #[serde(default)]
    pub peel: f64,
    /// Resin suction cups `V_suction / V` (AM-15).
    #[serde(default)]
    pub suction: f64,
    /// Trapped resin `V_trapped / V` (AM-15).
    #[serde(default)]
    pub trapped: f64,
}

/// Weight presets (note §5.3 table).
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum OrientPreset {
    /// Minimise supports (default for FFF).
    MinSupport,
    /// Minimise height / print time.
    MinHeight,
    /// Surface quality: cosmetic faces and stair-stepping weigh more.
    SurfaceQuality,
    /// Resin, elevated: supports plus peel force, suction cups and trapped resin.
    Resin,
}

impl OrientPreset {
    /// Every preset, in display order.
    pub const ALL: [OrientPreset; 4] = [
        OrientPreset::MinSupport,
        OrientPreset::MinHeight,
        OrientPreset::SurfaceQuality,
        OrientPreset::Resin,
    ];

    /// The preset's weights.
    pub fn weights(self) -> OrientWeights {
        let w = |v, a, h, c, k, s| OrientWeights {
            support_volume: v,
            overhang_area: a,
            height: h,
            contact: c,
            cosmetic: k,
            staircase: s,
            peel: 0.0,
            suction: 0.0,
            trapped: 0.0,
        };
        match self {
            OrientPreset::MinSupport => w(1.0, 0.5, 0.1, 0.3, 1.0, 0.0),
            OrientPreset::MinHeight => w(0.3, 0.2, 1.0, 0.3, 0.5, 0.0),
            OrientPreset::SurfaceQuality => w(0.5, 0.3, 0.1, 0.2, 3.0, 0.5),
            OrientPreset::Resin => OrientWeights {
                peel: RESIN_PRESET_WEIGHTS.peel,
                suction: RESIN_PRESET_WEIGHTS.suction,
                trapped: RESIN_PRESET_WEIGHTS.trapped,
                ..w(1.0, 0.5, 0.3, 0.0, 2.0, 0.0)
            },
        }
    }

    /// Display name.
    pub fn label(self) -> &'static str {
        match self {
            OrientPreset::MinSupport => "Minimise supports",
            OrientPreset::MinHeight => "Minimise height",
            OrientPreset::SurfaceQuality => "Surface quality",
            OrientPreset::Resin => "Resin",
        }
    }

    /// One-line description.
    pub fn description(self) -> &'static str {
        match self {
            OrientPreset::MinSupport => "Least support material, stable on the bed",
            OrientPreset::MinHeight => "Lowest build height (shortest print time)",
            OrientPreset::SurfaceQuality => {
                "Keeps supports off cosmetic faces and reduces stair-stepping"
            }
            OrientPreset::Resin => {
                "Elevated on supports; also low peel force, no suction cups or trapped resin"
            }
        }
    }

    /// The default preset for a machine: Resin on resin machines, else Minimise supports.
    pub fn default_for(m: &Machine) -> OrientPreset {
        if m.technology.is_resin() {
            OrientPreset::Resin
        } else {
            OrientPreset::MinSupport
        }
    }
}

/// Options of [`optimize_orientation`].
#[derive(Clone, Debug)]
pub struct OrientOpts {
    /// Score weights.
    pub weights: OrientWeights,
    /// Overhang options; `support: Some(..)` is required (the full resolution).
    pub analysis: OverhangOpts,
    /// Fibonacci-sphere candidates (1 024; 4 096 "thorough").
    pub sphere_samples: u32,
    /// Stable hull poses as candidates (on-plate technologies).
    pub hull_poses: bool,
    /// Normal-cluster candidates.
    pub normal_clusters: u32,
    /// Candidates refined by pattern search.
    pub refine_top_k: u32,
    /// Smallest pattern-search step, rad (0.25°).
    pub refine_min_step: f64,
    /// Results returned.
    pub n_results: u32,
    /// Faces whose finish matters (support on them is penalised).
    pub cosmetic_faces: Vec<FaceId>,
    /// Fit guard: the item must fit this volume in some yaw.
    pub volume: Option<BuildVolume>,
    /// Elevated (resin): no stable-pose restriction, no contact term or bed guards.
    pub elevated: bool,
    /// Where the scoring runs (CPU until AM-13; `Auto` uses the CPU).
    pub backend: ComputeBackend,
    /// Elevation of the item's lowest point above the plate, mm (resin support height).
    pub elevation: f64,
    /// Resin check options for the peel / suction / trapped terms (weights `peel`,
    /// `suction`, `trapped`); `None` leaves those terms at 0.
    pub resin: Option<ResinOpts>,
}

impl OrientOpts {
    /// Options for `preset` with the analysis `analysis`: on-plate (FFF-like) search with the
    /// default candidate counts and no build-volume guard.
    pub fn new(preset: OrientPreset, analysis: OverhangOpts) -> OrientOpts {
        OrientOpts {
            weights: preset.weights(),
            analysis,
            sphere_samples: 1024,
            hull_poses: true,
            normal_clusters: 10,
            refine_top_k: 8,
            refine_min_step: 0.25f64.to_radians(),
            n_results: 5,
            cosmetic_faces: Vec::new(),
            volume: None,
            elevated: false,
            backend: ComputeBackend::Cpu,
            elevation: 0.0,
            resin: None,
        }
    }

    /// Options for `preset` on machine `m` with a setup's analysis settings: on-plate for
    /// FFF, elevated at the default elevation for resin, the machine's volume as fit guard and
    /// the resin terms for the Resin preset.
    pub fn for_machine(m: &Machine, settings: &AnalysisSettings, preset: OrientPreset) -> Self {
        let mut o = OrientOpts::new(preset, OverhangOpts::from_settings(settings, m));
        let on_plate = m.technology.is_on_plate();
        o.hull_poses = on_plate;
        o.elevated = !on_plate;
        o.elevation = match &m.process {
            ProcessParams::Resin(r) if !on_plate => r.default_elevation.max(0.0),
            _ => 0.0,
        };
        o.volume = Some(m.volume.clone());
        if preset == OrientPreset::Resin {
            o.resin = Some(ResinOpts::for_machine(m));
        }
        o
    }

    /// The "thorough" search: 4 096 sphere samples.
    pub fn thorough(mut self) -> Self {
        self.sphere_samples = 4096;
        self
    }

    fn validate(&self) -> Result<(), AmError> {
        let bad = |s: &str| Err(AmError::InvalidOption(s.to_owned()));
        if self.analysis.support.is_none() {
            return bad("orientation needs analysis.support (the support resolution)");
        }
        if !(self.refine_min_step > 0.0 && self.refine_min_step.is_finite()) {
            return bad("refine_min_step must be finite and > 0");
        }
        if !(self.elevation >= 0.0 && self.elevation.is_finite()) {
            return bad("elevation must be finite and ≥ 0");
        }
        let w = &self.weights;
        let ws = [
            w.support_volume,
            w.overhang_area,
            w.height,
            w.contact,
            w.cosmetic,
            w.staircase,
            w.peel,
            w.suction,
            w.trapped,
        ];
        if ws.iter().any(|v| !(v.is_finite() && *v >= 0.0)) {
            return bad("weights must be finite and ≥ 0");
        }
        Ok(())
    }
}

/// The score terms of one orientation (unweighted, dimensionless; `guards` is the sum of the
/// guard penalties).
#[derive(Clone, Debug, PartialEq, Default)]
pub struct OrientTerms {
    /// `V_support / V_ref`.
    pub support: f64,
    /// `A_overhang_projected / A_total`.
    pub overhang: f64,
    /// `height / diag`.
    pub height: f64,
    /// `1 − min(A_contact, A_cref) / A_cref`.
    pub contact: f64,
    /// Support on cosmetic faces / cosmetic area.
    pub cosmetic: f64,
    /// Stair-stepping.
    pub staircase: f64,
    /// Guard penalties: [`GUARD_PENALTY`] each for contact < [`MIN_CONTACT_AREA`] and tipping
    /// over (on-plate), and for not fitting the build volume in any yaw.
    pub guards: f64,
    /// Resin peel force term.
    pub peel: f64,
    /// Resin suction-cup term.
    pub suction: f64,
    /// Trapped-resin term.
    pub trapped: f64,
}

/// Where a result came from.
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash)]
pub enum CandidateSource {
    /// One of the 6 axis-aligned directions.
    Axis,
    /// A stable pose on a convex-hull facet.
    StablePose,
    /// A face-normal cluster (face down).
    NormalCluster,
    /// A Fibonacci-sphere sample.
    Sphere,
    /// Pattern-search refinement of another candidate.
    Refined,
    /// An orientation given by the caller ([`score_orientation`]).
    Given,
}

impl CandidateSource {
    /// Display text.
    pub fn label(self) -> &'static str {
        match self {
            CandidateSource::Axis => "Axis-aligned",
            CandidateSource::StablePose => "Flat on a face",
            CandidateSource::NormalCluster => "Face down",
            CandidateSource::Sphere => "Sampled",
            CandidateSource::Refined => "Refined",
            CandidateSource::Given => "Current",
        }
    }
}

/// One orientation with its score.
#[derive(Clone, Debug)]
pub struct OrientResult {
    /// Rotation body-local → plate (shortest arc from the build direction to +Z; yaw is free).
    pub rotation: DQuat,
    /// Weighted score (lower is better).
    pub score: f64,
    /// The terms.
    pub terms: OrientTerms,
    /// AM-02 metrics at this orientation (full resolution).
    pub metrics: OverhangMetrics,
    /// Build direction in body-local coordinates (`R⁻¹·Z`).
    pub build_dir: DVec3,
    /// The candidate it came from.
    pub source: CandidateSource,
}

/// The 6 axis-aligned build directions (+Z, −Z, +X, −X, +Y, −Y): the "manual" baseline.
pub fn axis_directions() -> [DVec3; 6] {
    [
        DVec3::Z,
        DVec3::NEG_Z,
        DVec3::X,
        DVec3::NEG_X,
        DVec3::Y,
        DVec3::NEG_Y,
    ]
}

#[derive(Clone, Debug)]
struct Scored {
    d: DVec3,
    source: CandidateSource,
    /// Candidate index (tie-break).
    idx: usize,
    score: f64,
    terms: OrientTerms,
    partial: bool,
}

fn better(a: &Scored, b: &Scored) -> std::cmp::Ordering {
    a.score.total_cmp(&b.score).then(a.idx.cmp(&b.idx))
}

/// Picks up to `k` entries of `sorted` (best first) that are at least `sep` apart.
fn distinct(sorted: &[Scored], sep: f64, k: usize) -> Vec<Scored> {
    let cos = sep.cos();
    let mut out: Vec<Scored> = Vec::new();
    for s in sorted {
        if out.len() >= k {
            break;
        }
        if out.iter().all(|o| o.d.dot(s.d) < cos) {
            out.push(s.clone());
        }
    }
    out
}

/// Directions whose resin terms are scored regardless of their screen score, so the Resin
/// preset sees the whole sphere (the AM-15 terms are too expensive for every candidate).
pub const RESIN_COVERAGE: u32 = 64;

/// Resin terms during the search: 4× the layer height and cell of the final ones, ≤ 50 000
/// grid rows (about 6× cheaper, the same terms within ~0.1 % on the AM-15 cup).
pub fn resin_search_opts(o: &ResinOpts) -> ResinOpts {
    ResinOpts {
        layer_height: o.layer_height * 4.0,
        cell: if o.cell > 0.0 {
            o.cell * 4.0
        } else {
            o.pixel_size.x.max(o.pixel_size.y) * 4.0
        },
        max_grid_rows: o.max_grid_rows.min(50_000),
        ..o.clone()
    }
}

/// Which resin terms an evaluation adds.
#[derive(Copy, Clone, PartialEq, Eq)]
enum ResinLevel {
    /// None (screening).
    Off,
    /// [`resin_search_opts`] (seeds, refinement).
    Search,
    /// The options as given (final ranking).
    Final,
}

/// The search state shared by the stages of [`optimize_orientation`].
struct Search<'a, 's> {
    sc: &'a OrientScorer<'s>,
    s: &'s MeshSpatial,
    opts: &'a OrientOpts,
    resin: Option<(&'a ResinOpts, ResinOpts)>,
}

impl Search<'_, '_> {
    /// `S` at `support` (bounded) plus the AM-15 resin terms at `level`. Resin terms are
    /// skipped when `S` alone reaches the bound (they are ≥ 0).
    fn eval(
        &self,
        base: &Scored,
        support: &crate::overhang::SupportOpts,
        bound: f64,
        level: ResinLevel,
        ctx: &JobCtx,
    ) -> Result<Scored, AmError> {
        let e = self
            .sc
            .eval(rotation_for(base.d), Some(support), bound, ctx)?;
        let mut out = Scored {
            score: e.score,
            terms: e.terms,
            partial: e.partial,
            ..base.clone()
        };
        if level != ResinLevel::Off
            && !out.partial
            && let Some((fin, search)) = &self.resin
        {
            if out.score >= bound {
                out.partial = true;
                return Ok(out);
            }
            let ro = if level == ResinLevel::Final {
                fin
            } else {
                search
            };
            self.add_resin(&mut out, ro, ctx)?;
        }
        Ok(out)
    }

    fn add_resin(&self, x: &mut Scored, ro: &ResinOpts, ctx: &JobCtx) -> Result<(), AmError> {
        let rt = resin_orientation_terms(self.s, rotation_for(x.d), self.opts.elevation, ro, ctx)?;
        x.terms.peel = rt.peel;
        x.terms.suction = rt.suction;
        x.terms.trapped = rt.trapped;
        x.score = x.terms.weighted(&self.opts.weights);
        Ok(())
    }
}

/// Finds the best build orientations of the mesh behind `s` (note §5): up to `n_results`
/// results sorted by score (best first), at least 2° apart, with the AM-02 metrics.
/// Deterministic for any thread count. `gpu` is unused until AM-13 (CPU reference).
///
/// With the resin terms on (`opts.resin` and non-zero `peel`/`suction`/`trapped` weights),
/// the candidates are screened on the other terms, then the resin terms are scored on the
/// best 2·k screened candidates (≥ 10° apart), [`RESIN_COVERAGE`] Fibonacci directions and the
/// axis directions; seeds, refinement and the final ranking use the full score.
///
/// # Errors
/// [`AmError::InvalidOption`] for bad options or `ComputeBackend::Gpu` (until AM-13),
/// [`AmError::Cancelled`].
pub fn optimize_orientation(
    s: &MeshSpatial,
    opts: &OrientOpts,
    gpu: Option<&Gpu>,
    ctx: &JobCtx,
) -> Result<Vec<OrientResult>, AmError> {
    let _ = gpu;
    if opts.backend == ComputeBackend::Gpu {
        return Err(AmError::InvalidOption(
            "GPU orientation scoring arrives with AM-13; use the CPU backend".to_owned(),
        ));
    }
    ctx.progress_msg(0.0, "Preparing the mesh");
    let sc = OrientScorer::new(s, opts, &ctx.sub(0.0, 0.08))?;
    ctx.checkpoint()?;
    let k = opts.refine_top_k.max(1) as usize;
    let w = &opts.weights;
    let resin = opts
        .resin
        .as_ref()
        .filter(|_| w.peel > 0.0 || w.suction > 0.0 || w.trapped > 0.0);
    let search = Search {
        sc: &sc,
        s,
        opts,
        resin: resin.map(|r| (r, resin_search_opts(r))),
    };

    // 1. Candidates in a fixed order.
    let mut cands: Vec<Scored> = Vec::new();
    let push = |cands: &mut Vec<Scored>, d: DVec3, source: CandidateSource| {
        cands.push(Scored {
            d: d.normalize(),
            source,
            idx: cands.len(),
            score: f64::INFINITY,
            terms: OrientTerms::default(),
            partial: true,
        });
    };
    for d in axis_directions() {
        push(&mut cands, d, CandidateSource::Axis);
    }
    let poses = if opts.hull_poses {
        sc.stable_pose_dirs(MAX_HULL_POSES)
    } else {
        Vec::new()
    };
    for &d in &poses {
        push(&mut cands, d, CandidateSource::StablePose);
    }
    for n in sphere::normal_clusters(sc.normals(), sc.areas(), opts.normal_clusters as usize) {
        push(&mut cands, -n, CandidateSource::NormalCluster);
    }
    let n_fixed = cands.len();
    for d in sphere::fibonacci_sphere(opts.sphere_samples) {
        push(&mut cands, d, CandidateSource::Sphere);
    }
    let n_screen = cands.len();
    if resin.is_some() {
        for d in sphere::fibonacci_sphere(RESIN_COVERAGE) {
            push(&mut cands, d, CandidateSource::Sphere);
        }
    }

    // 2. Screen (without resin terms).
    let screen = sc.screen();
    let total = cands.len() as f32;
    let done = AtomicU32::new(0);
    let screen_ctx = ctx.sub(0.08, 0.4);
    screen_ctx.progress_msg(0.0, "Scoring candidate orientations");
    let screen_one = |c: &Scored, bound: f64| -> Result<Scored, AmError> {
        let r = search.eval(c, &screen, bound, ResinLevel::Off, &screen_ctx)?;
        let n = done.fetch_add(1, Ordering::Relaxed) + 1;
        screen_ctx.progress(n as f32 / total);
        Ok(r)
    };
    let mut scored: Vec<Scored> = cands[..n_fixed]
        .par_iter()
        .map(|c| screen_one(c, f64::INFINITY))
        .collect::<Result<_, _>>()?;
    let mut fixed_sorted = scored.clone();
    fixed_sorted.sort_by(better);
    let keep = (2 * k).max(opts.n_results as usize);
    let bound = fixed_sorted
        .get(keep - 1)
        .map_or(f64::INFINITY, |s| s.score);
    let sampled: Vec<Scored> = cands[n_fixed..n_screen]
        .par_iter()
        .map(|c| screen_one(c, bound))
        .collect::<Result<_, _>>()?;
    scored.extend(sampled);
    if resin.is_some() {
        // Coverage directions: no bound (their resin terms are scored whatever S is).
        let cover: Vec<Scored> = cands[n_screen..]
            .par_iter()
            .map(|c| screen_one(c, f64::INFINITY))
            .collect::<Result<_, _>>()?;
        scored.extend(cover);
    }
    ctx.checkpoint()?;
    let mut ranked: Vec<Scored> = scored.iter().filter(|s| !s.partial).cloned().collect();
    ranked.sort_by(better);

    // 2b. Resin terms on a diverse pool; the ranking then uses the full score.
    if let Some((_, ro)) = &search.resin {
        let resin_ctx = ctx.sub(0.4, 0.5);
        resin_ctx.progress_msg(0.0, "Scoring peel force, suction cups and trapped resin");
        let mut pool = distinct(&ranked, SEED_SEPARATION, 2 * k);
        for c in &scored {
            let cover = c.idx >= n_screen || c.idx < 6;
            if cover && !pool.iter().any(|p| p.idx == c.idx) {
                pool.push(c.clone());
            }
        }
        ranked = pool
            .par_iter()
            .map(|c| {
                let mut c = c.clone();
                search.add_resin(&mut c, ro, &resin_ctx)?;
                Ok(c)
            })
            .collect::<Result<_, AmError>>()?;
        ranked.sort_by(better);
    }

    // 3. Refine.
    let fine = sc.fine();
    let refine = opts.elevated || poses.is_empty();
    let seeds = distinct(&ranked, SEED_SEPARATION, k);
    let refine_ctx = ctx.sub(0.5, 0.85);
    let refined: Vec<Scored> = if refine {
        refine_ctx.progress_msg(0.0, "Refining the best orientations");
        let rdone = AtomicU32::new(0);
        let n_seeds = seeds.len().max(1) as f32;
        seeds
            .par_iter()
            .enumerate()
            .map(|(j, seed)| {
                let r = pattern_search(&search, seed, &fine, &refine_ctx)?;
                let n = rdone.fetch_add(1, Ordering::Relaxed) + 1;
                refine_ctx.progress(n as f32 / n_seeds);
                Ok(Scored {
                    idx: cands.len() + j,
                    source: if r.d == seed.d {
                        seed.source
                    } else {
                        CandidateSource::Refined
                    },
                    ..r
                })
            })
            .collect::<Result<_, AmError>>()?
    } else {
        Vec::new()
    };

    // 4. Final pool at full resolution: refined results, the best screened candidates and the
    // 6 axis directions (so the result is never worse than the best axis orientation).
    let final_ctx = ctx.sub(0.85, 1.0);
    final_ctx.progress_msg(0.0, "Scoring the best orientations");
    let mut rescore: Vec<Scored> = distinct(&ranked, SEED_SEPARATION, 2 * k);
    for c in cands.iter().take(6) {
        if !rescore.iter().any(|s| s.idx == c.idx) {
            rescore.push(c.clone());
        }
    }
    // Refined results keep their place; with resin terms on they are re-scored with the
    // final resin resolution like everything else.
    let mut pool: Vec<Scored> = Vec::new();
    if search.resin.is_some() {
        rescore.extend(refined);
    } else {
        pool = refined;
    }
    let rescored: Vec<Scored> = rescore
        .par_iter()
        .map(|c| search.eval(c, &fine, f64::INFINITY, ResinLevel::Final, &final_ctx))
        .collect::<Result<_, AmError>>()?;
    pool.extend(rescored);
    pool.sort_by(better);
    final_ctx.progress(0.6);

    let best = distinct(&pool, RESULT_SEPARATION, opts.n_results as usize);
    let out = best
        .par_iter()
        .map(|b| {
            let rot = rotation_for(b.d);
            let t = sc.transform(rot);
            let rep = analyze_overhang(s, &t, &opts.analysis, &final_ctx)?;
            Ok(OrientResult {
                rotation: rot,
                score: b.score,
                terms: b.terms.clone(),
                metrics: rep.metrics,
                build_dir: b.d,
                source: b.source,
            })
        })
        .collect::<Result<Vec<_>, AmError>>()?;
    ctx.progress(1.0);
    Ok(out)
}

/// Compass search on the tangent plane of S² at the full resolution (with the resin terms
/// when they are on), from `seed`.
fn pattern_search(
    search: &Search<'_, '_>,
    seed: &Scored,
    fine: &crate::overhang::SupportOpts,
    ctx: &JobCtx,
) -> Result<Scored, AmError> {
    let opts = search.opts;
    let mut cur = search.eval(seed, fine, f64::INFINITY, ResinLevel::Search, ctx)?;
    let mut step = REFINE_START_STEP.max(opts.refine_min_step);
    let mut evals = 1;
    while step >= opts.refine_min_step * (1.0 - 1e-9) && evals < MAX_REFINE_EVALS {
        let (u, v) = hull::basis(cur.d);
        let (sn, cs) = step.sin_cos();
        let tries: Vec<Scored> = [u, -u, v, -v]
            .iter()
            .map(|&t| Scored {
                d: (cur.d * cs + t * sn).normalize(),
                ..cur.clone()
            })
            .collect();
        let bound = cur.score;
        let res: Vec<Scored> = tries
            .par_iter()
            .map(|t| search.eval(t, fine, bound, ResinLevel::Search, ctx))
            .collect::<Result<_, AmError>>()?;
        evals += 4;
        let mut best: Option<Scored> = None;
        for e in res {
            if !e.partial && e.score < cur.score && best.as_ref().is_none_or(|b| e.score < b.score)
            {
                best = Some(e);
            }
        }
        match best {
            Some(b) => cur = b,
            None => step *= 0.5,
        }
    }
    Ok(cur)
}

/// Scores `rotation` as given (full resolution, plus the resin terms when `opts.resin` is
/// set), with the AM-02 metrics. Yaw does not change the terms beyond the support grid's cell
/// bound.
///
/// # Errors
/// [`AmError::InvalidOption`], [`AmError::Cancelled`].
pub fn score_orientation(
    s: &MeshSpatial,
    rotation: DQuat,
    opts: &OrientOpts,
    ctx: &JobCtx,
) -> Result<OrientResult, AmError> {
    let sc = OrientScorer::new(s, opts, ctx)?;
    let rot = rotation;
    let e = sc.eval(rot, Some(&sc.fine()), f64::INFINITY, ctx)?;
    let mut terms = e.terms;
    if let Some(ro) = &opts.resin {
        let rt = resin_orientation_terms(s, rot, opts.elevation, ro, ctx)?;
        terms.peel = rt.peel;
        terms.suction = rt.suction;
        terms.trapped = rt.trapped;
    }
    let rep = analyze_overhang(s, &sc.transform(rot), &opts.analysis, ctx)?;
    Ok(OrientResult {
        rotation: rot,
        score: terms.weighted(&opts.weights),
        terms,
        metrics: rep.metrics,
        build_dir: build_dir_of(rot),
        source: CandidateSource::Given,
    })
}
