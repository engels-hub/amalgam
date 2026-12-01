//! The loft builder (KH-08): [`build`] = [`super::prepare`] → engine chain (own skin builder,
//! OCCT `ThruSections` on the prepared wires, OCCT `MakePipeShell`) → validation gate, with
//! failure capture. See the module docs of [`super`] and S20 §5.

use std::cell::{OnceCell, RefCell};

use amg_core::{Dir3, Plane, Point3, Tolerance, Vec3};
use amg_jobs::JobCtx;
use amg_nurbs::gordon::{DEFAULT_MAX_POLES, GordonOpts};
use amg_nurbs::skin::CompatOpts;
use amg_nurbs::skin::{EndCondition, Section, SkinOpts, loft_surfaces};
use amg_nurbs::{NurbsCurve3, NurbsError, NurbsSurface3, Side, UV};

use super::field::{DraftField, FaceField};
use super::guide::{
    RAIL_NET_TOL, centerline_curve, orient_to, own_gordon, rail_columns, rail_patches, rail_plan,
    split_single_segments,
};
use super::interference::{Cap, interference, mesh_interference};
use super::wires::{Original, originals_of, originals_of_edges, prepared_wires};
use super::{
    EndSpec, Guide, LoftEngine, LoftError, LoftOutput, LoftSpec, LoftSpecRecord, LoftWarning,
    SectionInput, prepare, read_sections,
};
use crate::capture::{FailureClass, FailureInfo, InputRef, KernelOp};

use crate::error::{KResult, KernelError};
use crate::geom::{Curve3, CurveSeg, FaceBounds, Surface, Tag};
use crate::history::{OpResult, OpRole, Relation};
use crate::kernel::BrepKernel;
use crate::opts::{
    LoftSection, PipeMode, PipeOpts, SewOpts, TessQuality, ThruSectionsOpts, Transition,
};
use crate::robust::chain::{Chain, Strategy};
use crate::robust::{RetryPolicy, RobustCtx, StrategyId, Validation};
use crate::shape::{Shape, SubKind, SubShape};

/// The largest section deviation an OCCT engine's result may have, mm (the loft corpus's
/// section tolerance, KH-05; a `MakePipeShell` along a spine through the centres can miss
/// sections by millimetres).
const OCCT_SECTION_TOL: f64 = 1e-4;

/// Samples per segment for section centres, plane fits and the section-error measure.
const SAMPLES: usize = 16;

/// What the own engine learned while building (read after the chain).
#[derive(Default)]
struct OwnInfo {
    /// The skin's largest section deviation, mm.
    max_section_error: Option<f64>,
    /// Largest deviation of an approximated patch, mm.
    approximated: Option<f64>,
    /// Sections whose cap is not planar and has no section face.
    non_planar_caps: Vec<usize>,
    /// Where a result interferes with itself (the first engine that found it).
    interference: Vec<Point3>,
    /// The section error of the last OCCT result that reached the gate, mm.
    occt_section_error: Option<f64>,
}

/// The prepared `ThruSections` wires, built once (fallback and failure dump).
type Wires = KResult<(Vec<Shape>, Vec<LoftSection>)>;

/// Every engine of the loft chain, in chain order.
const ENGINES: [StrategyId; 4] = [
    StrategyId::LoftOwn,
    StrategyId::LoftThruSections,
    StrategyId::LoftPipeShell,
    StrategyId::LoftOcctGordon,
];

/// The guides of a spec as curves (KH-18).
#[derive(Clone, Debug, Default)]
struct Guides {
    /// Rails, each running from the first section toward the last.
    rails: Vec<NurbsCurve3>,
    /// The centerline and the intermediate sections per gap.
    centerline: Option<(NurbsCurve3, usize)>,
}

/// Reads the spec's guides. With rails, the returned spec has the rail crossings appended to
/// its mapping (hard split points, `guide` module docs).
fn read_guides(spec: &LoftSpec) -> Result<(LoftSpec, Guides), LoftError> {
    match &spec.guide {
        Guide::None => Ok((spec.clone(), Guides::default())),
        Guide::Rails(shapes) => {
            let sections = read_sections(spec)?;
            let plan = rail_plan(&sections, shapes, RAIL_NET_TOL)?;
            let mut guided = spec.clone();
            guided.mapping.extend(plan.mapping);
            Ok((
                guided,
                Guides {
                    rails: plan.rails,
                    centerline: None,
                },
            ))
        }
        Guide::Centerline { path, per_gap } => Ok((
            spec.clone(),
            Guides {
                rails: Vec::new(),
                centerline: Some((centerline_curve(path)?, usize::from(*per_gap))),
            },
        )),
    }
}

/// The sections the own engine skins for `prepared` (KH-18): with rails, closed one-segment
/// sections split in two (every patch needs two different bounding split lines); with a
/// centerline, `per_gap` intermediate sections per gap on rotation-minimising frames
/// (`amg_nurbs::frames::centerline_sections`, the originals unchanged).
fn skin_sections(
    prepared: &[Section],
    guides: &Guides,
    compat: &CompatOpts,
    tol: &Tolerance,
) -> Result<Vec<Section>, NurbsError> {
    let mut out = if guides.rails.is_empty() {
        prepared.to_vec()
    } else {
        split_single_segments(prepared)
    };
    if let Some((c, per_gap)) = &guides.centerline {
        // The local sections go through `make_compatible`: when approximation needs too many
        // poles, the exact path (as for the skin).
        out = amg_nurbs::frames::centerline_sections(&out, c, *per_gap, compat, tol).or_else(
            |e| match e {
                NurbsError::TooManyPoles { .. } => {
                    let exact = CompatOpts {
                        exact_pole_limit: Some(usize::MAX),
                        ..compat.clone()
                    };
                    amg_nurbs::frames::centerline_sections(&out, c, *per_gap, &exact, tol)
                }
                e => Err(e),
            },
        )?;
    }
    Ok(out)
}

/// KH-18: the sections the own engine skins for `spec`: [`prepare`]'s sections (with the rail
/// crossings as hard split points) plus, for a centerline, `per_gap` intermediate sections per
/// gap on rotation-minimising frames. The dialog can draw them; the tests measure the frame
/// continuity on them.
///
/// # Errors
/// As [`prepare`], plus [`LoftError::RailMiss`] and [`LoftError::Guide`] (also when the
/// intermediate sections cannot be placed, e.g. sections not in order along the centerline).
pub fn centerline_skin_sections(
    k: &dyn BrepKernel,
    spec: &LoftSpec,
    tol: &Tolerance,
) -> Result<Vec<Section>, LoftError> {
    let (guided, guides) = read_guides(spec)?;
    let (prepared, _) = prepare(k, &guided, tol)?;
    skin_sections(&prepared, &guides, &guided.compat, tol).map_err(|e| LoftError::Guide {
        index: 0,
        error: KernelError::InvalidInput {
            what: "centerline",
            reason: e.to_string(),
            offending: Vec::new(),
        },
    })
}

/// Full pipeline with the fallback chain (S20 §5, design note §4):
///
/// 1. Guides (KH-18): rails and the centerline are read as curves ([`LoftError::Guide`]); every
///    rail must cross every section within [`super::RAIL_NET_TOL`] ([`LoftError::RailMiss`]),
///    and its crossings are added to the mapping as hard split points.
/// 2. [`prepare`]: a preprocessing error is returned at once ([`LoftError::Section`],
///    [`LoftError::Input`]); it never falls through to another engine.
/// 3. The engines run as a [`Chain`] under `p` (deterministic order, per-attempt deadline,
///    validation gate):
///    1. [`StrategyId::LoftOwn`]: `amg_nurbs::skin::loft_surfaces` on the prepared sections
///       (end conditions from [`EndSpec`]: adjacent faces through [`FaceField`]; a centerline
///       adds `per_gap` intermediate sections per gap on rotation-minimising frames), one
///       B-spline face per patch (KH-16 `nurbs_face`; with rails, a Gordon surface for every
///       patch next to a rail, `guide` module docs), planar caps from the boundary iso-curves
///       (the section face when the section is a non-planar face), sewing at
///       `max(fit_tol, tol.linear)` and the solid;
///    2. [`StrategyId::LoftThruSections`]: OCCT `ThruSections` on the prepared wires (merged
///       tangent chains, then unmerged when OCCT fails on the merged form; KH-06 log);
///    3. [`StrategyId::LoftPipeShell`]: OCCT `MakePipeShell` with every prepared section as a
///       profile along the centerline, or a spine through the section centres (an apex fed
///       first);
///    4. [`StrategyId::LoftOcctGordon`] (rails only): the own engine with OCCT
///       `GeomFill_Gordon` patches (OCCT ≥ 8.0.0p1; `BackendUnavailable` without OCCT).
///
///    The OCCT engines cannot honour end conditions, so they run only when both ends are
///    [`EndSpec::Free`]; `ThruSections` ignores guides, so it runs only without one, and
///    `MakePipeShell` does not take rails. `MakePipeShell` cannot close a loft, and rails on a
///    closed loft are not supported (the own engines fail).
/// 4. The gate: `p.validation` with `require_solid` when a solid of closed sections is asked
///    for, and the self-interference check whenever BRepCheck runs (a policy with
///    `brepcheck: false` is a preview without validation).
///
/// # Errors
/// [`LoftError::Guide`] / [`LoftError::RailMiss`] from the guides; [`LoftError::Section`] /
/// [`LoftError::Input`] from preprocessing; [`LoftError::Cancelled`];
/// [`LoftError::AllEnginesFailed`] when every engine failed, was rejected or the deadline
/// expired (the report says which), after the failure was dumped through `cx.recorder`.
pub fn build(
    k: &dyn BrepKernel,
    spec: &LoftSpec,
    p: &RetryPolicy,
    cx: &RobustCtx<'_>,
) -> Result<LoftOutput, LoftError> {
    build_with(k, spec, &ENGINES, p, cx)
}

/// [`build`] with the chain restricted to `engines` (kept in the chain's own order; other
/// strategies are ignored). Tests and benches use it to run one engine alone.
///
/// # Errors
/// As [`build`].
pub fn build_with(
    k: &dyn BrepKernel,
    original: &LoftSpec,
    engines: &[StrategyId],
    p: &RetryPolicy,
    cx: &RobustCtx<'_>,
) -> Result<LoftOutput, LoftError> {
    cx.job.checkpoint()?;
    let (guided, guides) = read_guides(original)?;
    let spec = &guided;
    let (prepared, mut diagnostics) = prepare(k, spec, &cx.tol)?;
    cx.job.checkpoint()?;
    let on = |id: StrategyId| engines.contains(&id);
    let chains_closed = prepared.iter().all(|s| match s {
        Section::Chain(c) => is_closed(c),
        Section::Point(_) => true,
    });
    let want_solid = spec.solid && chains_closed;
    let mut validation = p.validation.clone();
    validation.require_solid = want_solid;
    validation.self_interference = p.validation.brepcheck || p.validation.self_interference;

    let originals = section_originals(spec);
    let own = RefCell::new(OwnInfo::default());
    let wires: OnceCell<Wires> = OnceCell::new();
    let merged_wires = || {
        wires
            .get_or_init(|| prepared_wires(k, &prepared, &originals, spec.closed))
            .clone()
    };
    let free_ends = matches!(spec.start, EndSpec::Free) && matches!(spec.end, EndSpec::Free);
    let no_guide = matches!(spec.guide, Guide::None);
    let rails = matches!(spec.guide, Guide::Rails(_));

    let mut strategies: Vec<Strategy<'_>> = Vec::new();
    // The own engine checks self-interference on its patches (`interference`); OCCT's
    // analyzer would take ~400 ms on a typical loft.
    let check_si = validation.self_interference;
    let own_validation = Validation {
        self_interference: false,
        ..validation.clone()
    };
    let own_run = |ctx: &JobCtx, occt_gordon: bool| {
        let run = OwnRun {
            spec,
            guides: &guides,
            prepared: &prepared,
            want_solid,
            check_si,
            occt_gordon,
        };
        own_engine(k, &run, &cx.tol, ctx, &own)
    };
    if on(StrategyId::LoftOwn) {
        strategies.push(Strategy::new(
            StrategyId::LoftOwn,
            own_validation.clone(),
            "the own loft builder",
            |ctx| own_run(ctx, false),
        ));
    }
    // The OCCT engines' results get the crossing test on their tessellation
    // (`occt_self_interference`).
    let occt_validation = Validation {
        self_interference: false,
        ..validation.clone()
    };
    // ... and must reproduce the sections within `OCCT_SECTION_TOL`.
    let occt_gate = |r: KResult<OpResult>, ctx: &JobCtx| {
        let r = match r {
            Ok(r) if check_si => occt_self_interference(k, r, &own, ctx)?,
            r => r?,
        };
        let e = section_error(k, &r.shape, &prepared);
        own.borrow_mut().occt_section_error = Some(e);
        if e > OCCT_SECTION_TOL {
            return Err(engine_error(
                FailureClass::SurfaceConstruction,
                "sections",
                format!("missed by {e:.3e} mm (above {OCCT_SECTION_TOL:e})"),
            ));
        }
        Ok(r)
    };
    if no_guide && free_ends && on(StrategyId::LoftThruSections) {
        strategies.push(Strategy::new(
            StrategyId::LoftThruSections,
            occt_validation.clone(),
            "OCCT ThruSections",
            |ctx| {
                occt_gate(
                    thru_sections_engine(k, spec, &originals, want_solid, &merged_wires, ctx),
                    ctx,
                )
            },
        ));
    }
    if free_ends && !spec.closed && !rails && on(StrategyId::LoftPipeShell) {
        strategies.push(Strategy::new(
            StrategyId::LoftPipeShell,
            occt_validation,
            "OCCT MakePipeShell",
            |ctx| {
                occt_gate(
                    pipe_shell_engine(k, spec, &merged_wires, want_solid, ctx),
                    ctx,
                )
            },
        ));
    }
    // KH-18: the own topology with OCCT `GeomFill_Gordon` patches (OCCT >= 8.0.0p1, R15).
    if rails && on(StrategyId::LoftOcctGordon) {
        strategies.push(Strategy::new(
            StrategyId::LoftOcctGordon,
            own_validation,
            "the loft builder with OCCT GeomFill_Gordon patches",
            |ctx| own_run(ctx, true),
        ));
    }

    let chain = Chain::new(k, "loft", p, cx);
    let result = chain.run(strategies);
    let own = own.into_inner();
    if let Some(e) = own.approximated {
        diagnostics
            .warnings
            .push(LoftWarning::Approximated { max_error: e });
    }
    for &section in &own.non_planar_caps {
        diagnostics
            .warnings
            .push(LoftWarning::NonPlanarCap { section });
    }
    match result {
        Ok(out) => {
            let engine = match out.report.accepted {
                Some(StrategyId::LoftThruSections) => LoftEngine::OcctThruSections,
                Some(StrategyId::LoftPipeShell) => LoftEngine::OcctPipeShell,
                Some(StrategyId::LoftOcctGordon) => LoftEngine::OcctGordon,
                _ => LoftEngine::Own,
            };
            let max_section_error = match engine {
                LoftEngine::Own | LoftEngine::OcctGordon => own.max_section_error,
                _ => own.occt_section_error,
            }
            .unwrap_or_else(|| section_error(k, &out.result.shape, &prepared));
            Ok(LoftOutput {
                result: out.result,
                engine,
                max_section_error,
                diagnostics,
                report: out.report,
            })
        }
        Err(e) => {
            if e.class == FailureClass::Cancelled {
                return Err(LoftError::Cancelled(amg_core::Cancelled));
            }
            diagnostics.self_interference.clone_from(&own.interference);
            if diagnostics.offending_section.is_none() {
                diagnostics.offending_section = own.non_planar_caps.first().copied();
            }
            record_loft_failure(k, original, cx, &merged_wires, want_solid, &e);
            Err(LoftError::AllEnginesFailed {
                diagnostics: Box::new(diagnostics),
                report: Box::new(e.report),
            })
        }
    }
}

// ---------------------------------------------------------------------------------------------
// Own engine

/// A non-final engine error (the chain goes on with the next engine): `LocalOpFailed { op:
/// "loft" }` tagged with `class`. Cancellation and a missing backend stay what they are.
fn engine_error(class: FailureClass, what: &str, e: impl std::fmt::Display) -> KernelError {
    KernelError::LocalOpFailed {
        op: "loft",
        message: format!("{class:?}: {what}: {e}"),
        offending: Vec::new(),
        partial: None,
    }
}

/// `e` passed through when it is a cancellation or a missing backend, else wrapped by
/// [`engine_error`].
fn wrap(class: FailureClass, what: &str, e: KernelError) -> KernelError {
    match e {
        KernelError::Cancelled | KernelError::BackendUnavailable => e,
        e => engine_error(class, what, e),
    }
}

/// What one run of the own engine works on.
struct OwnRun<'a> {
    spec: &'a LoftSpec,
    guides: &'a Guides,
    prepared: &'a [Section],
    want_solid: bool,
    check_si: bool,
    /// Rail patches from OCCT's `GeomFill_Gordon` instead of `amg_nurbs::gordon` (KH-18).
    occt_gordon: bool,
}

fn own_engine(
    k: &dyn BrepKernel,
    run: &OwnRun<'_>,
    tol: &Tolerance,
    ctx: &JobCtx,
    info: &RefCell<OwnInfo>,
) -> KResult<OpResult> {
    let OwnRun {
        spec,
        guides,
        prepared,
        want_solid,
        check_si,
        occt_gordon,
    } = *run;
    let rails = !guides.rails.is_empty();
    if rails && spec.closed {
        return Err(engine_error(
            FailureClass::SurfaceConstruction,
            "rails",
            "rails on a closed loft are not supported",
        ));
    }
    let n = prepared.len();
    let centre = |i: usize| section_centre(&prepared[i]);
    // End-condition fields live here; the conditions borrow them.
    let start_face = face_field(k, &spec.start, centre(1.min(n - 1)));
    let end_face = face_field(k, &spec.end, centre(n.saturating_sub(2)));
    let start_draft = draft_field(&spec.start, prepared, 0, 1.min(n - 1));
    let end_draft = draft_field(&spec.end, prepared, n - 1, n.saturating_sub(2));
    let start = end_condition(
        &spec.start,
        prepared,
        0,
        1.min(n - 1),
        start_face.as_ref(),
        start_draft.as_ref(),
    )?;
    let end = end_condition(
        &spec.end,
        prepared,
        n - 1,
        n.saturating_sub(2),
        end_face.as_ref(),
        end_draft.as_ref(),
    )?;
    // The skinned sections: the prepared ones plus the guides' changes (KH-18).
    let expand = |sections: &[Section]| {
        skin_sections(sections, guides, &spec.compat, tol)
            .map_err(|e| engine_error(FailureClass::SurfaceConstruction, "guide sections", e))
    };
    let skin_with = |sections: &[Section], compat: &CompatOpts| {
        loft_surfaces(
            sections,
            &SkinOpts {
                degree_v: 3,
                v_params: &spec.v_params,
                start,
                end,
                closed: spec.closed,
                ruled: spec.ruled,
                compat,
            },
        )
    };
    // Rungs: the spec's compatibility options; when approximation needs too many poles, the
    // exact path (degree elevation + knot union, whatever the union's size); then the sections
    // without tangent-chain merging (simpler segments, smaller unions).
    let first_sections = expand(prepared)?;
    let (skinned, skin) = match skin_with(&first_sections, &spec.compat) {
        Ok(s) => (first_sections, s),
        Err(first) => {
            let exact = CompatOpts {
                exact_pole_limit: Some(usize::MAX),
                ..spec.compat.clone()
            };
            let retry = match &first {
                NurbsError::TooManyPoles { .. } => skin_with(&first_sections, &exact).ok(),
                _ => None,
            };
            match retry {
                Some(s) => (first_sections, s),
                None if spec.merge_tangent_edges => {
                    let unmerged = LoftSpec {
                        merge_tangent_edges: false,
                        ..spec.clone()
                    };
                    let (sections, _) = prepare(k, &unmerged, tol)
                        .map_err(|e| engine_error(FailureClass::SurfaceConstruction, "skin", e))?;
                    let sections = expand(&sections)?;
                    let s = skin_with(&sections, &spec.compat)
                        .or_else(|_| skin_with(&sections, &exact))
                        .map_err(|_| {
                            engine_error(FailureClass::SurfaceConstruction, "skin", first)
                        })?;
                    (sections, s)
                }
                None => {
                    return Err(engine_error(
                        FailureClass::SurfaceConstruction,
                        "skin",
                        first,
                    ));
                }
            }
        }
    };
    ctx.checkpoint()?;
    // Rails: Gordon patches between the split lines (`guide` module docs).
    let (patches, gordon_error) = if rails {
        let columns = rail_columns(&skinned, &guides.rails, RAIL_NET_TOL)
            .map_err(|e| engine_error(FailureClass::SurfaceConstruction, "rails", e))?;
        let opts = GordonOpts {
            net_tol: RAIL_NET_TOL,
            compat: CompatOpts {
                max_poles: spec.compat.max_poles.max(DEFAULT_MAX_POLES),
                ..spec.compat.clone()
            },
            ..GordonOpts::default()
        };
        let made = if occt_gordon {
            rail_patches(
                &skinned,
                &skin.patches,
                &guides.rails,
                &columns,
                &occt_patch_gordon,
            )
        } else {
            rail_patches(
                &skinned,
                &skin.patches,
                &guides.rails,
                &columns,
                &own_gordon(&opts),
            )
        };
        made.map_err(|e| engine_error(FailureClass::SurfaceConstruction, "rails", e))?
    } else {
        (skin.patches.clone(), 0.0)
    };
    ctx.checkpoint()?;
    {
        let mut i = info.borrow_mut();
        i.max_section_error = Some(skin.max_section_error.max(gordon_error));
        i.approximated = skin
            .compat
            .iter()
            .filter_map(|c| match c {
                amg_nurbs::skin::CompatMethod::Approximated { max_error } => Some(*max_error),
                amg_nurbs::skin::CompatMethod::Exact => None,
            })
            .chain((gordon_error > 0.0).then_some(gordon_error))
            .reduce(f64::max);
    }
    let sew_tol = spec.compat.fit_tol.max(tol.linear);
    let mut faces: Vec<Shape> = Vec::with_capacity(skin.patches.len() + 2);
    for patch in &patches {
        for piece in split_c0_v(patch) {
            let f = crate::nurbs_conv::nurbs_face(k, &piece, &FaceBounds::Natural, tol.linear)
                .map_err(|e| wrap(FailureClass::SurfaceConstruction, "lateral face", e))?;
            faces.push(f.face);
        }
    }
    let laterals = faces.len();
    let mut cap_sections = Vec::new();
    let mut caps = Vec::new();
    if want_solid && !spec.closed {
        for (index, side) in [(0, Side::VMin), (n - 1, Side::VMax)] {
            if matches!(prepared[index], Section::Point(_)) {
                continue;
            }
            match cap_face(k, spec, &patches, index, side, sew_tol, tol)? {
                Some((f, planar)) => {
                    faces.push(f);
                    cap_sections.push(index);
                    if planar {
                        let boundary: Vec<NurbsCurve3> =
                            patches.iter().map(|p| p.boundary(side)).collect();
                        caps.push(Cap {
                            boundary: chain_samples(&boundary),
                        });
                    }
                }
                None => {
                    info.borrow_mut().non_planar_caps.push(index);
                    return Err(engine_error(
                        FailureClass::SurfaceConstruction,
                        "cap",
                        format!("section {index} is not planar and is not a face"),
                    ));
                }
            }
        }
    }
    // Rail patches have their own v-parametrisations, so their boundary samples do not weld:
    // railed results get the crossing test on the tessellation after sewing instead.
    if check_si && !rails {
        let hits = interference(&patches, &caps);
        if !hits.is_empty() {
            let n = hits.len();
            info.borrow_mut().interference = hits;
            return Err(engine_error(
                FailureClass::SelfInterference,
                "skin",
                format!("{n} self-interference point(s)"),
            ));
        }
    }
    ctx.checkpoint()?;
    let mut sewn = k
        .sew(
            &faces,
            &SewOpts {
                tol: sew_tol,
                non_manifold: false,
                make_solid: want_solid,
            },
            ctx,
        )
        .map_err(|e| wrap(FailureClass::SewingFailed, "sewing", e))?;
    // Roles as `thru_sections` gives them: caps `LoftSection { index }`, laterals `Lateral`.
    let mut roles = Vec::new();
    for (input, relation) in &sewn.history.entries {
        if input.sub.kind != SubKind::Face {
            continue;
        }
        let Relation::Modified(outs) = relation else {
            continue;
        };
        let op = usize::from(input.operand);
        let role = if op < laterals {
            OpRole::Lateral
        } else {
            #[allow(clippy::cast_possible_truncation, reason = "section counts are small")]
            let index = cap_sections.get(op - laterals).copied().unwrap_or(0) as u32;
            OpRole::LoftSection { index }
        };
        roles.extend(outs.iter().map(|o| (*o, role.clone())));
    }
    roles.sort_by_key(|(s, _)| (s.kind, s.index));
    roles.dedup_by_key(|(s, _)| (s.kind, s.index));
    sewn.history.roles = roles;
    if check_si && rails {
        let hits = mesh_self_interference(k, &sewn.shape, ctx)?;
        if !hits.is_empty() {
            let n = hits.len();
            info.borrow_mut().interference = hits;
            return Err(engine_error(
                FailureClass::SelfInterference,
                "tessellation",
                format!("{n} self-interference point(s)"),
            ));
        }
    }
    Ok(sewn)
}

/// One rail patch from OCCT's `GeomFill_Gordon` (the KH-18 fallback engine), turned like the
/// own patches; its network error is measured here (32 samples per curve).
fn occt_patch_gordon(
    profiles: &[NurbsCurve3],
    guides: &[NurbsCurve3],
) -> Result<(NurbsSurface3, f64), String> {
    use crate::nurbs_conv::oracle::{GordonOracle, gordon};
    let o = gordon(profiles, guides, RAIL_NET_TOL).map_err(|e| e.to_string())?;
    let surface = match o.surface {
        Some(s) if o.status == GordonOracle::DONE => s,
        _ => return Err(format!("GeomFill_Gordon status {}", o.status)),
    };
    let Some(first) = profiles.first() else {
        return Err("no profile".to_owned());
    };
    let s = orient_to(&surface, first.start(), first.end());
    let tol = Tolerance::DEFAULT;
    let err = profiles
        .iter()
        .chain(guides)
        .map(|c| amg_nurbs::check::curve_surface_deviation(c, &s, 32, &tol))
        .fold(0.0, f64::max);
    Ok((s, err))
}

/// `patch` split at its interior v-knots of full multiplicity (C0 across a section: every
/// section of a ruled loft): one face per gap there, as OCCT's ruled `ThruSections` gives.
/// OCCT's mass properties misread a C0-in-v face slightly (1.5e-5 relative on a ruled
/// translated stack, KH-08 log), and its other algorithms prefer C1 faces.
fn split_c0_v(patch: &NurbsSurface3) -> Vec<NurbsSurface3> {
    let q = patch.degree(UV::V);
    let (v0, v1) = patch.domain()[1];
    let mut cuts: Vec<f64> = patch
        .knots(UV::V)
        .as_slice()
        .iter()
        .copied()
        .filter(|t| *t > v0 && *t < v1)
        .collect();
    cuts.dedup();
    cuts.retain(|t| patch.knots(UV::V).multiplicity(*t, 0.0) >= q);
    let mut out = Vec::with_capacity(cuts.len() + 1);
    let mut rest = patch.clone();
    for t in cuts {
        match rest.split(UV::V, t) {
            Ok((a, b)) => {
                out.push(a);
                rest = b;
            }
            Err(_) => break,
        }
    }
    out.push(rest);
    out
}

/// The field of a `Tangent`/`Smooth` end spec.
fn face_field<'a>(k: &'a dyn BrepKernel, e: &'a EndSpec, toward: Point3) -> Option<FaceField<'a>> {
    match e {
        EndSpec::Tangent {
            face: (shape, face),
            ..
        }
        | EndSpec::Smooth {
            face: (shape, face),
            ..
        } => Some(FaceField::new(k, shape, *face, toward)),
        _ => None,
    }
}

/// The draft field of a `Direction` spec with a non-zero angle at a chain section.
fn draft_field(e: &EndSpec, prepared: &[Section], i: usize, next: usize) -> Option<DraftField> {
    match e {
        EndSpec::Direction { angle, .. } if *angle != 0.0 => {
            let Section::Chain(_) = &prepared[i] else {
                return None;
            };
            Some(DraftField {
                normal: section_normal(prepared, i, next),
                centre: section_centre(&prepared[i]),
                angle: *angle,
            })
        }
        _ => None,
    }
}

/// The skin's end condition for `e` at section `i` (neighbour `next`).
fn end_condition<'a>(
    e: &EndSpec,
    prepared: &[Section],
    i: usize,
    next: usize,
    face: Option<&'a FaceField<'a>>,
    draft: Option<&'a DraftField>,
) -> KResult<EndCondition<'a>> {
    let bad = |what: &str| {
        engine_error(
            FailureClass::SurfaceConstruction,
            "end condition",
            format!("section {i}: {what}"),
        )
    };
    Ok(match e {
        EndSpec::Free => EndCondition::Free,
        EndSpec::Direction { weight, .. } => match draft {
            Some(field) => EndCondition::Tangent {
                field,
                weight: *weight,
            },
            None => {
                let dir = Dir3::new(section_normal(prepared, i, next), &Tolerance::DEFAULT)
                    .ok_or_else(|| bad("no section normal"))?;
                EndCondition::Direction {
                    dir,
                    weight: *weight,
                }
            }
        },
        EndSpec::Tangent { weight, .. } => EndCondition::Tangent {
            field: face.ok_or_else(|| bad("no face"))?,
            weight: *weight,
        },
        EndSpec::Smooth { weight, .. } => EndCondition::Smooth {
            field: face.ok_or_else(|| bad("no face"))?,
            weight: *weight,
        },
        EndSpec::PointTangent { normal, weight } => EndCondition::PointTangent {
            normal: *normal,
            weight: *weight,
        },
    })
}

/// The cap of section `index` and whether it is planar: a planar face bounded by the skin's
/// boundary iso-curves when the section is planar, the section's own face when it came from
/// one, else `None`.
fn cap_face(
    k: &dyn BrepKernel,
    spec: &LoftSpec,
    patches: &[NurbsSurface3],
    index: usize,
    side: Side,
    sew_tol: f64,
    tol: &Tolerance,
) -> KResult<Option<(Shape, bool)>> {
    let boundary: Vec<NurbsCurve3> = patches.iter().map(|p| p.boundary(side)).collect();
    let pts = chain_samples(&boundary);
    if let Some(plane) = fitted_plane(&pts, sew_tol) {
        let segs: Vec<CurveSeg> = boundary
            .iter()
            .zip(950u64..)
            .map(|(c, tag)| {
                let (t0, t1) = c.domain();
                CurveSeg {
                    curve: Curve3::BSpline(c.into()),
                    t0,
                    t1,
                    tag: Tag(tag),
                }
            })
            .collect();
        let f = k
            .make_face(
                &Surface::Plane(plane),
                &FaceBounds::Loops(vec![segs]),
                sew_tol.max(tol.linear),
            )
            .map_err(|e| wrap(FailureClass::SurfaceConstruction, "planar cap", e))?;
        return Ok(Some((f.face, true)));
    }
    if let Some(SectionInput::Face { shape, face }) = spec.sections.get(index) {
        let f = shape
            .sub_shape(SubShape {
                kind: SubKind::Face,
                index: face.0,
            })
            .map_err(|e| wrap(FailureClass::SurfaceConstruction, "section face", e))?;
        return Ok(Some((f, false)));
    }
    Ok(None)
}

// ---------------------------------------------------------------------------------------------
// OCCT engines

fn thru_sections_engine(
    k: &dyn BrepKernel,
    spec: &LoftSpec,
    originals: &[Vec<Original>],
    want_solid: bool,
    merged: &dyn Fn() -> Wires,
    ctx: &JobCtx,
) -> KResult<OpResult> {
    let opts = ThruSectionsOpts {
        solid: want_solid,
        ruled: spec.ruled,
        ..ThruSectionsOpts::default()
    };
    let run = |(w, s): (Vec<Shape>, Vec<LoftSection>)| k.thru_sections(&w, &s, &opts, ctx);
    let wires = merged().map_err(|e| wrap(FailureClass::SurfaceConstruction, "wires", e))?;
    let first = match run(wires) {
        Ok(r) => return Ok(r),
        Err(e @ (KernelError::Cancelled | KernelError::BackendUnavailable)) => return Err(e),
        Err(e) => e,
    };
    // OCCT fails on some stacks whose merged chains are rational B-splines with C0 knots at
    // the joints; the unmerged preparation often lofts (KH-06 log).
    if spec.merge_tangent_edges {
        let mut unmerged = spec.clone();
        unmerged.merge_tangent_edges = false;
        if let Ok((prep, _)) = prepare(k, &unmerged, &Tolerance::DEFAULT)
            && let Ok(w) = prepared_wires(k, &prep, originals, spec.closed)
            && let Ok(r) = run(w)
        {
            return Ok(r);
        }
    }
    Err(wrap(
        FailureClass::SurfaceConstruction,
        "ThruSections",
        first,
    ))
}

fn pipe_shell_engine(
    k: &dyn BrepKernel,
    spec: &LoftSpec,
    merged: &dyn Fn() -> Wires,
    want_solid: bool,
    ctx: &JobCtx,
) -> KResult<OpResult> {
    let fail = |what: &str, e: KernelError| wrap(FailureClass::SurfaceConstruction, what, e);
    let (wires, sections) = merged().map_err(|e| fail("wires", e))?;
    let mut profiles = Vec::with_capacity(sections.len() + 1);
    let mut centres = Vec::with_capacity(sections.len());
    for s in &sections {
        match s {
            LoftSection::Wire(i) => {
                let w = wires[*i].clone();
                centres.push(wire_centre(&w));
                profiles.push(w);
            }
            LoftSection::Point(pt) => {
                centres.push(*pt);
                profiles.push(
                    crate::robust::corpus::loft::vertex_shape(k, *pt)
                        .map_err(|e| fail("apex", e))?,
                );
            }
        }
    }
    let spine = match &spec.guide {
        Guide::Centerline { path, .. } => path.clone(),
        _ => {
            // `MakePipeShell` gives the wrong volume with a vertex as the last profile (KH-05):
            // feed an apex first.
            if matches!(sections.last(), Some(LoftSection::Point(_)))
                && !matches!(sections.first(), Some(LoftSection::Point(_)))
            {
                profiles.reverse();
                centres.reverse();
            }
            crate::robust::corpus::loft::centroid_spine(k, &centres)
                .map_err(|e| fail("spine", e))?
        }
    };
    let n = profiles.len();
    profiles.push(spine);
    k.pipe(
        &profiles,
        n,
        &PipeOpts {
            mode: PipeMode::CorrectedFrenet,
            twist: None,
            scale: None,
            solid: want_solid,
            transition: Transition::Transformed,
            tol: None,
        },
        ctx,
    )
    .map_err(|e| fail("MakePipeShell", e))
}

// ---------------------------------------------------------------------------------------------
// Failure capture and diagnostics

/// Dumps a final loft failure through `cx.recorder` (not for `Cancelled`): the op is OCCT
/// `ThruSections` on the prepared wires (replayable with KH-01's `replay`), and next to the
/// manifest `loft/spec.json` holds the [`LoftSpecRecord`] with its section shapes as
/// `loft/<n>.brep` (text). Recording errors are logged, never returned.
fn record_loft_failure(
    k: &dyn BrepKernel,
    spec: &LoftSpec,
    cx: &RobustCtx<'_>,
    merged: &dyn Fn() -> Wires,
    want_solid: bool,
    e: &crate::robust::RobustError,
) {
    let Some(recorder) = cx.recorder else {
        return;
    };
    if matches!(e.error.as_deref(), Some(KernelError::BackendUnavailable)) {
        return;
    }
    let _ = k;
    let (wires, sections) = match merged() {
        Ok(w) => w,
        Err(err) => {
            tracing::warn!("loft failure capture: no prepared wires: {err}");
            return;
        }
    };
    #[allow(clippy::cast_possible_truncation, reason = "section counts are small")]
    let refs = (0..wires.len()).map(|i| InputRef(i as u32)).collect();
    let op = KernelOp::ThruSections {
        wires: refs,
        sections,
        opts: ThruSectionsOpts {
            solid: want_solid,
            ruled: spec.ruled,
            ..ThruSectionsOpts::default()
        },
    };
    let inputs: Vec<&Shape> = wires.iter().collect();
    let info = match e.error.as_deref() {
        Some(err) => {
            let mut info = FailureInfo::from_kernel_error(err, None);
            info.class = e.class;
            info.message.clone_from(&e.message);
            info
        }
        None => FailureInfo::new(e.class, e.message.clone()),
    };
    match recorder.record(&op, &inputs, &info, &e.report.dump_attempts()) {
        Ok(id) => {
            tracing::info!("loft failure captured: {id}");
            let dir = recorder.config().dir.join(&id).join("loft");
            if let Err(err) = write_spec(&dir, spec) {
                tracing::warn!("loft failure capture: spec not written: {err}");
            }
        }
        Err(err) => tracing::warn!("loft failure capture failed: {err}"),
    }
}

/// Writes `spec` as `dir/spec.json` plus its shapes as `dir/<n>.brep`.
fn write_spec(dir: &std::path::Path, spec: &LoftSpec) -> std::io::Result<()> {
    let (record, shapes) = LoftSpecRecord::from_spec(spec);
    std::fs::create_dir_all(dir)?;
    for (i, s) in shapes.iter().enumerate() {
        let file = std::fs::File::create(dir.join(format!("{i}.brep")))?;
        s.write_text(std::io::BufWriter::new(file))
            .map_err(std::io::Error::other)?;
    }
    let json = serde_json::to_string_pretty(&record).map_err(std::io::Error::other)?;
    std::fs::write(dir.join("spec.json"), json)
}

/// The self-interference gate of an OCCT engine's result `r`: the crossing test of
/// [`interference`] on OCCT's tessellation of the result ([`mesh_self_interference`]). A
/// crossing rejects it (`SelfInterference: …`), its points kept in `info`.
fn occt_self_interference(
    k: &dyn BrepKernel,
    r: OpResult,
    info: &RefCell<OwnInfo>,
    ctx: &JobCtx,
) -> KResult<OpResult> {
    let hits = mesh_self_interference(k, &r.shape, ctx)?;
    if hits.is_empty() {
        return Ok(r);
    }
    let n = hits.len();
    let mut i = info.borrow_mut();
    if i.interference.is_empty() {
        i.interference = hits;
    }
    Err(engine_error(
        FailureClass::SelfInterference,
        "tessellation",
        format!("{n} self-interference point(s)"),
    ))
}

/// Points where the triangles of `s`'s tessellation (0.1 % of the box diagonal, 0.35 rad)
/// cross; empty when they do not. Also the corpus's independent cross-check of own results.
///
/// # Errors
/// The tessellation's errors (cancellation and a missing backend pass through; others are
/// wrapped as [`engine_error`]s).
pub fn mesh_self_interference(k: &dyn BrepKernel, s: &Shape, ctx: &JobCtx) -> KResult<Vec<Point3>> {
    mesh_self_interference_at(k, s, &TessQuality::display(), ctx)
}

/// [`mesh_self_interference`] at tessellation quality `q`. Crossings within 3 % of the box
/// diagonal of a degenerated edge (an apex, a pole) are ignored: OCCT's mesh folds next to
/// them (KH-08 log: two apex lofts whose volumes match their oracle within 1e-11).
///
/// # Errors
/// As [`mesh_self_interference`].
pub fn mesh_self_interference_at(
    k: &dyn BrepKernel,
    s: &Shape,
    q: &TessQuality,
    ctx: &JobCtx,
) -> KResult<Vec<Point3>> {
    let mesh = k
        .tessellate(s, q, ctx)
        .map_err(|e| wrap(FailureClass::InvalidResult, "tessellation", e))?;
    let (points, tris, _) = mesh.to_indexed_parts();
    let poles: Vec<Point3> = s
        .edges()
        .filter(|e| s.curve(*e).is_none())
        .flat_map(|e| {
            let [a, b] = s.edge_vertices(e);
            [s.vertex_point(a), s.vertex_point(b)]
        })
        .collect();
    let near = 0.03 * s.bbox().diagonal();
    Ok(mesh_interference(points, tris)
        .into_iter()
        .filter(|p| poles.iter().all(|q| q.distance(*p) > near))
        .collect())
}

/// Largest distance from points of the prepared chains (3 per segment) to the faces of `s`,
/// mm. Each face is taken as its surface over its parameter box (`surface_to_nurbs`; loft
/// laterals are untrimmed, and section points lie on the boundary of planar caps) and queried
/// with the Rust closest point, faces whose box is farther than the best distance so far
/// skipped. OCCT's `closest_point` on the shape took about 0.1 s per query on a messy fallback
/// result (KH-08 log). Falls back to OCCT where a face has no NURBS form.
fn section_error(k: &dyn BrepKernel, s: &Shape, prepared: &[Section]) -> f64 {
    let surfaces: Option<Vec<(NurbsSurface3, amg_core::Aabb3)>> = s
        .faces()
        .map(|f| {
            let [u0, u1, v0, v1] = s.face_uv_bounds(f);
            let n =
                crate::nurbs_conv::surface_to_nurbs(&s.surface(f), [(u0, u1), (v0, v1)]).ok()?;
            let bbox = n.bbox();
            Some((n, bbox))
        })
        .collect();
    let samples = prepared.iter().flat_map(|sec| match sec {
        Section::Chain(c) => c
            .iter()
            .flat_map(|seg| {
                let (a, b) = seg.domain();
                [0.0, 1.0 / 3.0, 2.0 / 3.0].map(|f| seg.eval(a + (b - a) * f))
            })
            .collect(),
        Section::Point(p) => vec![*p],
    });
    let mut worst: f64 = 0.0;
    for p in samples {
        let d = match &surfaces {
            Some(list) => {
                let mut best = f64::INFINITY;
                for (n, bbox) in list {
                    if box_distance(bbox, p) >= best {
                        continue;
                    }
                    best = best.min(n.closest_point(p, None, &Tolerance::DEFAULT).distance);
                }
                best
            }
            None => k.closest_point(s, p).map_or(0.0, |d| d.distance),
        };
        if d.is_finite() {
            worst = worst.max(d);
        }
    }
    worst
}

/// Distance from `p` to box `b` (0 inside).
fn box_distance(b: &amg_core::Aabb3, p: Point3) -> f64 {
    let d = (b.min - p).max(p - b.max).max(Vec3::ZERO);
    d.length()
}

// ---------------------------------------------------------------------------------------------
// Section geometry

/// The originals of every section (for the `ThruSections` wires).
fn section_originals(spec: &LoftSpec) -> Vec<Vec<Original>> {
    spec.sections
        .iter()
        .map(|s| match s {
            SectionInput::Wire(w) => originals_of(w),
            SectionInput::Face { shape, face } => {
                let edges = shape
                    .face_wires(*face)
                    .into_iter()
                    .next()
                    .unwrap_or_default();
                originals_of_edges(shape, edges)
            }
            SectionInput::Point(_) => Vec::new(),
        })
        .collect()
}

fn is_closed(chain: &[NurbsCurve3]) -> bool {
    match (chain.first(), chain.last()) {
        (Some(a), Some(b)) => a.start().distance(b.end()) <= 1e-6,
        _ => false,
    }
}

/// [`SAMPLES`] points per segment (start included, end excluded except for the last).
fn chain_samples(chain: &[NurbsCurve3]) -> Vec<Point3> {
    let mut out = Vec::with_capacity(chain.len() * SAMPLES + 1);
    for c in chain {
        let (a, b) = c.domain();
        #[allow(clippy::cast_precision_loss, reason = "small counts")]
        out.extend((0..SAMPLES).map(|i| c.eval(a + (b - a) * i as f64 / SAMPLES as f64)));
    }
    if let Some(last) = chain.last() {
        out.push(last.end());
    }
    out
}

/// The mean of a section's samples (a point section: the point).
fn section_centre(s: &Section) -> Point3 {
    match s {
        Section::Point(p) => *p,
        Section::Chain(c) => {
            let pts = chain_samples(c);
            let n = pts.len().max(1);
            #[allow(clippy::cast_precision_loss, reason = "small counts")]
            let inv = 1.0 / n as f64;
            pts.iter().fold(Vec3::ZERO, |s, p| s + *p) * inv
        }
    }
}

/// The plane normal of section `i` (Newell over its samples) turned toward section `next`; for
/// a straight or point section the direction to `next`'s centre, without its component along a
/// straight section.
fn section_normal(prepared: &[Section], i: usize, next: usize) -> Vec3 {
    let c = section_centre(&prepared[i]);
    let axis = section_centre(&prepared[next]) - c;
    let normal = match &prepared[i] {
        Section::Chain(chain) => {
            let pts = chain_samples(chain);
            let mut n = Vec3::ZERO;
            for w in 0..pts.len() {
                let a = pts[w] - c;
                let b = pts[(w + 1) % pts.len()] - c;
                n += a.cross(b);
            }
            if n.length() > 1e-12 * axis.length_squared().max(1e-12) {
                n.normalize()
            } else {
                // A straight section: the axis without its component along the line.
                let line = chain.last().map_or(Vec3::ZERO, |l| l.end())
                    - chain.first().map_or(Vec3::ZERO, |f| f.start());
                let line = line.normalize_or_zero();
                (axis - line * axis.dot(line)).normalize_or_zero()
            }
        }
        Section::Point(_) => axis.normalize_or_zero(),
    };
    if normal.dot(axis) < 0.0 {
        -normal
    } else {
        normal
    }
}

/// The plane through `pts` (Newell normal about their mean) when every point is within `tol` of
/// it.
fn fitted_plane(pts: &[Point3], tol: f64) -> Option<Plane> {
    let n = pts.len();
    if n < 3 {
        return None;
    }
    #[allow(clippy::cast_precision_loss, reason = "small counts")]
    let c = pts.iter().fold(Vec3::ZERO, |s, p| s + *p) / n as f64;
    let mut normal = Vec3::ZERO;
    for i in 0..n {
        normal += (pts[i] - c).cross(pts[(i + 1) % n] - c);
    }
    let normal = Dir3::new(normal, &Tolerance::DEFAULT)?;
    let dev = pts
        .iter()
        .map(|p| (*p - c).dot(normal.get()).abs())
        .fold(0.0, f64::max);
    (dev <= tol).then(|| Plane::from_normal(c, normal))
}

/// The length-weighted centre of a wire's edges (sampled on their curves).
fn wire_centre(w: &Shape) -> Point3 {
    let mut sum = Vec3::ZERO;
    let mut total = 0.0;
    for e in w.edges() {
        let Some((c, t0, t1)) = w.curve(e) else {
            continue;
        };
        let pts: Vec<Point3> = (0..=SAMPLES)
            .filter_map(|i| {
                #[allow(clippy::cast_precision_loss, reason = "small counts")]
                let t = t0 + (t1 - t0) * i as f64 / SAMPLES as f64;
                c.point_at(t)
            })
            .collect();
        for s in pts.windows(2) {
            let l = s[0].distance(s[1]);
            sum += (s[0] + s[1]) * (0.5 * l);
            total += l;
        }
    }
    if total > 0.0 {
        sum / total
    } else {
        w.vertices()
            .next()
            .map_or(Point3::ZERO, |v| w.vertex_point(v))
    }
}
