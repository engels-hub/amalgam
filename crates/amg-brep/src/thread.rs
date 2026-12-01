//! Helices and modelled screw threads (S02 §5, BREP-11): the `helix` parameters, the ISO 68-1
//! basic profile, the ISO 261 coarse pitches and the thread helper S04 SOL-12 (tapped holes),
//! SOL-25 (thread feature) and SOL-19 (coil) build on.
//!
//! A thread is a *groove* swept along a helix in constant-binormal mode (the binormal is the
//! thread axis, so the profile only screws about the axis) and cut from the body:
//! - an **external** thread cuts the space between the teeth from a rod of the major diameter,
//!   so the crests stay on the rod's own cylinder and the roots are the groove's flat;
//! - an **internal** thread cuts the tooth of the mating external thread from a body with a
//!   hole of the minor diameter D1, so the crests stay on the hole's wall.
//!
//! Profile (ISO 68-1, basic): fundamental triangle of height `H = √3/2 P`, flanks at 30° to the
//! radial direction, crest flat `P/8` at the major diameter, root flat `P/4` at the minor
//! diameter `D1 = d − 5/4 H`, pitch diameter `D2 = d − 3/4 H`. The groove reaches `H/16` past
//! the body's surface, so the boolean sees transversal intersections only (no coincident faces),
//! and stays narrower than a pitch there, so neighbouring turns never touch.
//!
//! Everything in this module except [`thread_tool`] and [`cut_thread`] is plain Rust.

use std::collections::BTreeMap;

use amg_core::{Dir3, Plane, Point2, Point3, Tolerance, Transform, Vec3};
use amg_jobs::JobCtx;

use crate::error::{KResult, KernelError};
use crate::geom::{Curve3, CurveSeg, Tag};
use crate::history::{InputSub, OpResult, OpRole, Relation, ShapeHistory};
use crate::kernel::BrepKernel;
use crate::opts::{BoolOp, BoolOpts, HelixSpec, PipeMode, PipeOpts, SewOpts};
use crate::shape::{Shape, ShapeKind, SubKind, SubShape};

/// Turns per helix edge. Whole turns make every full edge the same curve screwed along the axis,
/// and keep each swept face (and so each boolean face pair) to one turn.
pub(crate) const HELIX_TURNS_PER_EDGE: f64 = 1.0;

/// Tolerance of the helix's 3D B-spline approximation (`BRepLib::BuildCurves3d`), mm; at least
/// the kernel's linear tolerance.
pub const HELIX_APPROX_TOL: f64 = 1e-7;

/// Approximation tolerance of the groove sweep, mm. OCCT's default (1e-4) left the swept root
/// diameter 1.4e-4 mm off (M6 internal); 1e-6 measures within 3.4e-6 mm (BREP-11 log).
pub const THREAD_SWEEP_TOL: f64 = 1e-6;

fn invalid(what: &'static str, reason: impl Into<String>) -> KernelError {
    KernelError::InvalidInput {
        what,
        reason: reason.into(),
        offending: Vec::new(),
    }
}

/// The checked `make_helix` parameters of `spec`: `[radius, pitch, height, taper, left, tol,
/// turns_per_edge]`.
pub(crate) fn helix_params(spec: &HelixSpec, tol: &Tolerance) -> KResult<[f64; 7]> {
    crate::ops::check_frame(&spec.axis)?;
    let positive = |v: f64| v.is_finite() && v > tol.linear;
    if !positive(spec.radius) {
        return Err(invalid(
            "radius",
            "the helix radius must be finite and positive",
        ));
    }
    if !positive(spec.pitch) {
        return Err(invalid(
            "pitch",
            "the helix pitch must be finite and positive",
        ));
    }
    if !positive(spec.height) {
        return Err(invalid(
            "height",
            "the helix height must be finite and positive",
        ));
    }
    let max_taper = std::f64::consts::FRAC_PI_2 - 1e-6;
    if !spec.taper.is_finite() || spec.taper.abs() >= max_taper {
        return Err(invalid(
            "taper",
            "the taper must be finite and within (−π/2, π/2)",
        ));
    }
    let end_radius = spec.radius + spec.height * spec.taper.tan();
    if end_radius.is_nan() || end_radius <= tol.linear {
        return Err(invalid(
            "taper",
            format!("the taper shrinks the radius to {end_radius:.6} mm before the top"),
        ));
    }
    let turns = spec.height / spec.pitch;
    if turns > 1.0e5 {
        return Err(invalid(
            "pitch",
            format!("{turns:.0} turns is too many (max 1e5)"),
        ));
    }
    Ok([
        spec.radius,
        spec.pitch,
        spec.height,
        spec.taper,
        if spec.left_handed { 1.0 } else { 0.0 },
        HELIX_APPROX_TOL.max(tol.linear),
        HELIX_TURNS_PER_EDGE,
    ])
}

// ---- ISO 68-1 and ISO 261 ----------------------------------------------------------------------

/// The ISO 68-1 basic profile of an ISO metric thread: nominal (major) diameter `d` and pitch `P`.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Iso68 {
    /// Basic major diameter `d = D`, mm.
    pub major: f64,
    /// Pitch `P`, mm.
    pub pitch: f64,
}

impl Iso68 {
    /// Height of the fundamental triangle, `H = √3/2 P`.
    pub fn h(&self) -> f64 {
        0.75_f64.sqrt() * self.pitch
    }

    /// Basic minor diameter `D1 = d1 = d − 5/4 H = d − 1.082532 P`.
    pub fn minor(&self) -> f64 {
        self.major - 1.25 * self.h()
    }

    /// Basic pitch diameter `D2 = d2 = d − 3/4 H = d − 0.649519 P`.
    pub fn pitch_diameter(&self) -> f64 {
        self.major - 0.75 * self.h()
    }

    /// Minor diameter of an external thread with the ISO 965-1 rounded root,
    /// `d3 = d − 17/12 H = d − 1.226869 P` (for tables; the modelled thread has the basic
    /// profile's flat root at `D1`).
    pub fn minor_external(&self) -> f64 {
        self.major - 17.0 / 12.0 * self.h()
    }

    /// Crest flat (at the major diameter), `P/8`.
    pub fn crest_flat(&self) -> f64 {
        self.pitch / 8.0
    }

    /// Root flat (at the minor diameter), `P/4`.
    pub fn root_flat(&self) -> f64 {
        self.pitch / 4.0
    }
}

/// ISO 261 coarse pitches (first, second and third choice, M1 to M68), `(d, P)` in mm. ISO 262
/// selects a subset of these sizes for screws, bolts and nuts.
pub const ISO_COARSE: &[(f64, f64)] = &[
    (1.0, 0.25),
    (1.1, 0.25),
    (1.2, 0.25),
    (1.4, 0.3),
    (1.6, 0.35),
    (1.8, 0.35),
    (2.0, 0.4),
    (2.2, 0.45),
    (2.5, 0.45),
    (3.0, 0.5),
    (3.5, 0.6),
    (4.0, 0.7),
    (4.5, 0.75),
    (5.0, 0.8),
    (6.0, 1.0),
    (7.0, 1.0),
    (8.0, 1.25),
    (10.0, 1.5),
    (11.0, 1.5),
    (12.0, 1.75),
    (14.0, 2.0),
    (16.0, 2.0),
    (18.0, 2.5),
    (20.0, 2.5),
    (22.0, 2.5),
    (24.0, 3.0),
    (27.0, 3.0),
    (30.0, 3.5),
    (33.0, 3.5),
    (36.0, 4.0),
    (39.0, 4.0),
    (42.0, 4.5),
    (45.0, 4.5),
    (48.0, 5.0),
    (52.0, 5.0),
    (56.0, 5.5),
    (60.0, 5.5),
    (64.0, 6.0),
    (68.0, 6.0),
];

/// The ISO 261 coarse pitch of nominal diameter `d` (mm), if `d` is a listed size.
pub fn iso_coarse_pitch(d: f64) -> Option<f64> {
    ISO_COARSE
        .iter()
        .find(|(size, _)| (size - d).abs() < 1e-9)
        .map(|&(_, pitch)| pitch)
}

// ---- the thread helper ---------------------------------------------------------------------

/// Which side of the material the thread is on.
#[derive(Copy, Clone, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum ThreadKind {
    /// A bolt: cut into a rod of the major diameter.
    External,
    /// A nut or tapped hole: cut into the wall of a hole of the minor diameter D1.
    Internal,
}

/// How the thread ends at one of its two end planes.
#[derive(Copy, Clone, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum ThreadEnd {
    /// The groove runs one pitch past the plane, so the thread is complete up to it (the plane
    /// is a face of the body: a rod end, a hole's entry).
    Through,
    /// The groove stops here: its end section is centred on the plane (a thread that ends
    /// inside the material, the bottom of a tapped length shorter than the hole).
    Blind,
}

/// A modelled ISO 68-1 thread (S04 SOL-12, SOL-25).
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct ThreadSpec {
    /// The thread axis: `origin` on the axis at the start plane, `normal` along the thread
    /// (from the start to the end plane); `x` is where the start section lies (the groove is
    /// centred on the start plane at angle 0 about `normal` from `x`).
    pub axis: Plane,
    /// Basic profile: nominal diameter and pitch.
    pub profile: Iso68,
    /// Axial length from the start to the end plane, mm.
    pub length: f64,
    /// External (bolt) or internal (nut, tapped hole).
    pub kind: ThreadKind,
    /// Left-handed thread.
    pub left_handed: bool,
    /// Radial shift of the whole profile, mm (+ outward): every diameter grows by `2 offset`.
    /// S04's per-feature print `clearance` (QUESTIONS #53) is `+clearance` on an internal and
    /// `−clearance` on an external thread. Default 0 (pure ISO).
    pub offset: f64,
    /// How the thread ends at the start and the end plane.
    pub ends: [ThreadEnd; 2],
}

impl ThreadSpec {
    /// An ISO metric coarse thread (ISO 261) of nominal diameter `d`, right-handed, through at
    /// both ends, no offset; `None` if `d` is not an ISO 261 size.
    pub fn iso_coarse(axis: Plane, d: f64, length: f64, kind: ThreadKind) -> Option<ThreadSpec> {
        Some(ThreadSpec {
            axis,
            profile: Iso68 {
                major: d,
                pitch: iso_coarse_pitch(d)?,
            },
            length,
            kind,
            left_handed: false,
            offset: 0.0,
            ends: [ThreadEnd::Through; 2],
        })
    }

    /// Major diameter of the modelled thread (`d + 2 offset`).
    pub fn major(&self) -> f64 {
        self.profile.major + 2.0 * self.offset
    }

    /// Minor diameter of the modelled thread (`D1 + 2 offset`).
    pub fn minor(&self) -> f64 {
        self.profile.minor() + 2.0 * self.offset
    }

    /// Radius of the blank the thread is cut into: the rod (external) or the hole (internal).
    pub fn blank_radius(&self) -> f64 {
        match self.kind {
            ThreadKind::External => self.major() / 2.0,
            ThreadKind::Internal => self.minor() / 2.0,
        }
    }

    /// The axial range `[start, end]` of the groove's helix, relative to the start plane. A
    /// through start runs one pitch before its plane; a through end at least one pitch past
    /// its plane, rounded up to whole turns from the start (the groove is then whole copies of
    /// one swept turn, [`thread_tool`]). A blind end stops on its plane.
    pub fn helix_range(&self) -> (f64, f64) {
        let pitch = self.profile.pitch;
        let start = match self.ends[0] {
            ThreadEnd::Through => -pitch,
            ThreadEnd::Blind => 0.0,
        };
        let end = match self.ends[1] {
            ThreadEnd::Through => {
                let turns = ((self.length + pitch - start) / pitch - 1e-9).ceil();
                start + turns * pitch
            }
            ThreadEnd::Blind => self.length,
        };
        (start, end)
    }

    fn check(&self, tol: &Tolerance) -> KResult<()> {
        crate::ops::check_frame(&self.axis)?;
        let Iso68 { major, pitch } = self.profile;
        if !(pitch.is_finite() && pitch > tol.linear) {
            return Err(invalid("pitch", "the pitch must be finite and positive"));
        }
        if !(major.is_finite() && major > 0.0) {
            return Err(invalid(
                "major",
                "the major diameter must be finite and positive",
            ));
        }
        if !self.offset.is_finite() {
            return Err(invalid("offset", "the offset must be finite"));
        }
        // The groove's inner end (H/16 inside D1 for an internal thread) must stay off the axis.
        let inner = self.minor() / 2.0 - self.profile.h() / 16.0;
        if inner.is_nan() || inner <= tol.linear {
            return Err(invalid(
                "pitch",
                format!(
                    "the pitch {pitch} mm is too coarse for {:.4} mm",
                    self.major()
                ),
            ));
        }
        if !(self.length.is_finite() && self.length > tol.linear) {
            return Err(invalid("length", "the length must be finite and positive"));
        }
        Ok(())
    }
}

/// The groove section in the axial half-plane at angle 0, as a closed polygon of
/// `(radius, axial)` points (mm) centred on axial 0, counter-clockwise in (radius, axial):
/// - external: the space between two teeth, root flat `P/4` at `D1/2`, opening to `15P/16` at
///   `d/2 + H/16`;
/// - internal: the tooth of the mating bolt, flat `P/8` at `d/2`, widening to `13P/16` at
///   `D1/2 − H/16`.
///
/// Both include the `offset`. Edge `i` runs from point `i` to point `i + 1`: edge 0 is the flat
/// deepest in the material (the thread's root), edges 1 and 3 the flanks, edge 2 the cap outside
/// the material. [`thread_tool`] tags the profile edges with their index.
pub fn groove_profile(spec: &ThreadSpec) -> Vec<Point2> {
    let p = spec.profile.pitch;
    let h = spec.profile.h();
    let tan30 = 1.0 / 3.0_f64.sqrt();
    let (r_major, r_minor) = (spec.major() / 2.0, spec.minor() / 2.0);
    let reach = 5.0 / 8.0 * h + h / 16.0;
    match spec.kind {
        ThreadKind::External => {
            let half_root = p / 8.0;
            let half_open = half_root + reach * tan30;
            let r_out = r_major + h / 16.0;
            vec![
                Point2::new(r_minor, -half_root),
                Point2::new(r_minor, half_root),
                Point2::new(r_out, half_open),
                Point2::new(r_out, -half_open),
            ]
        }
        ThreadKind::Internal => {
            let half_root = p / 16.0;
            let half_open = half_root + reach * tan30;
            let r_in = r_minor - h / 16.0;
            vec![
                Point2::new(r_major, half_root),
                Point2::new(r_major, -half_root),
                Point2::new(r_in, -half_open),
                Point2::new(r_in, half_open),
            ]
        }
    }
}

/// The 3D point of `(radius, axial)` in the axial half-plane through `frame.x`.
fn on_axis_plane(frame: &Plane, q: Point2) -> Point3 {
    frame.origin + frame.x.get() * q.x + frame.normal.get() * q.y
}

/// The helix the groove of `spec` is swept along: on the pitch diameter, over
/// [`ThreadSpec::helix_range`], starting in the axial half-plane through `axis.x`.
pub fn thread_helix(spec: &ThreadSpec) -> HelixSpec {
    let (z0, z1) = spec.helix_range();
    let mut axis = spec.axis;
    axis.origin = spec.axis.origin + spec.axis.normal.get() * z0;
    HelixSpec {
        axis,
        radius: spec.profile.pitch_diameter() / 2.0 + spec.offset,
        pitch: spec.profile.pitch,
        height: z1 - z0,
        taper: 0.0,
        left_handed: spec.left_handed,
    }
}

/// Sewing tolerance of the groove's turns, mm. Neighbouring copies meet within the helix and
/// sweep approximations (~1e-7 mm); distinct boundaries are at least `P/16` apart.
const THREAD_SEW_TOL: f64 = 1e-5;

fn face(index: u32) -> SubShape {
    SubShape {
        kind: SubKind::Face,
        index,
    }
}

/// One sweep of the groove and the axial offsets it is copied to.
struct Piece {
    sweep: OpResult,
    offsets: Vec<f64>,
}

/// The groove solid of `spec`: [`groove_profile`] swept along [`thread_helix`] with
/// `PipeMode::Binormal(axis)` (a pure screw motion about the axis), as a solid.
///
/// The groove is screw-periodic, so only one turn is swept ([`BrepKernel::pipe`] along a one-turn
/// [`BrepKernel::helix`]); its lateral faces are copied along the axis one pitch apart (a whole
/// turn of the screw is a translation by the pitch) and sewn with the two end caps
/// ([`BrepKernel::sew`]). A blind end that is not a whole number of turns from the start adds
/// one partial-turn sweep. This is the solid one long sweep gives, at a quarter of its cost
/// (BREP-11 log), with one face per profile edge per turn.
///
/// History, operand 0 = the profile (edge `i` is [`groove_profile`]'s edge `i`): each lateral
/// face is `Generated` from the profile edge that swept it. Roles `StartCap`, `EndCap` and
/// `Lateral`.
///
/// # Errors
/// `InvalidInput { what: "pitch" | "major" | "offset" | "length" | "frame" }` for a bad spec;
/// the kernel's `helix`, `make_wire`, `pipe` and `sew` errors; `OpFailed { op: "thread" }` when
/// the turns do not sew into one solid; `Cancelled`.
pub fn thread_tool(k: &dyn BrepKernel, spec: &ThreadSpec, ctx: &JobCtx) -> KResult<OpResult> {
    spec.check(&Tolerance::DEFAULT)?;
    let helix = thread_helix(spec);
    let pitch = spec.profile.pitch;
    let axis = helix.axis.normal.get();
    let turns = helix.height / pitch;
    let whole = (turns + 1e-9).floor();
    let rest = if turns - whole > 1e-9 {
        turns - whole
    } else {
        0.0
    };
    let profile = profile_wire(k, spec, &helix.axis)?;
    ctx.checkpoint()?;
    let opts = PipeOpts {
        mode: PipeMode::Binormal(spec.axis.normal),
        tol: Some(THREAD_SWEEP_TOL),
        ..PipeOpts::default()
    };
    let mut pieces = Vec::new();
    if whole >= 1.0 {
        let one = k.helix(&HelixSpec {
            height: pitch,
            ..helix.clone()
        })?;
        let sweep = k.pipe(&[profile.shape.clone(), one.shape], 1, &opts, ctx)?;
        // At most 1e5 turns (`helix_params`), so the count fits.
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
        let offsets = (0..whole as u32).map(|i| f64::from(i) * pitch).collect();
        pieces.push(Piece { sweep, offsets });
        ctx.checkpoint()?;
    }
    if rest > 0.0 {
        let shift = whole * pitch;
        let mut frame = helix.axis;
        frame.origin = helix.axis.origin + axis * shift;
        let part = k.helix(&HelixSpec {
            axis: frame,
            height: rest * pitch,
            ..helix.clone()
        })?;
        let moved = profile
            .shape
            .transformed(&Transform::from_translation(axis * shift))?;
        let sweep = k.pipe(&[moved, part.shape], 1, &opts, ctx)?;
        pieces.push(Piece {
            sweep,
            offsets: vec![0.0],
        });
        ctx.checkpoint()?;
    }
    assemble(k, &profile, &pieces, axis, ctx)
}

/// Sews the copies of `pieces` into the groove solid, with the history from the profile.
fn assemble(
    k: &dyn BrepKernel,
    profile: &OpResult,
    pieces: &[Piece],
    axis: Vec3,
    ctx: &JobCtx,
) -> KResult<OpResult> {
    let last = pieces.len() - 1;
    // The faces to sew, and where each came from: (piece, face of its sweep).
    let mut faces = Vec::new();
    let mut origin = Vec::new();
    for (p, piece) in pieces.iter().enumerate() {
        let swept = &piece.sweep;
        for f in 0..swept.shape.count(SubKind::Face) {
            let offsets: &[f64] = match swept.history.role_of(face(f)) {
                Some(OpRole::StartCap) if p == 0 => &piece.offsets[..1],
                Some(OpRole::EndCap) if p == last => &piece.offsets[piece.offsets.len() - 1..],
                Some(OpRole::StartCap | OpRole::EndCap) => &[],
                _ => &piece.offsets,
            };
            let shape = swept.shape.sub_shape(face(f))?;
            for &offset in offsets {
                faces.push(if offset == 0.0 {
                    shape.clone()
                } else {
                    shape.transformed(&Transform::from_translation(axis * offset))?
                });
                origin.push((p, f));
            }
        }
    }
    let sewn = k.sew(
        &faces,
        &SewOpts {
            tol: THREAD_SEW_TOL,
            non_manifold: false,
            make_solid: true,
        },
        ctx,
    )?;
    if sewn.shape.kind() != ShapeKind::Solid {
        return Err(KernelError::OpFailed {
            op: "thread",
            message: format!(
                "the groove's {} faces sewed into a {:?}, not one solid",
                faces.len(),
                sewn.shape.kind()
            ),
            offending: Vec::new(),
        });
    }
    // The profile wire's edge index -> its `groove_profile` edge index (the tag).
    let edge_of = |sub: SubShape| profile.history.tag_of(sub).map(|t| t.0);
    // Per profile edge: (position in the sewn list = turn order, output face).
    let mut generated: BTreeMap<u64, Vec<(u16, SubShape)>> = BTreeMap::new();
    let mut roles = Vec::new();
    for o in 0..sewn.shape.count(SubKind::Face) {
        let out = face(o);
        let Some((input, _)) = sewn.history.sources_of(out).into_iter().next() else {
            continue;
        };
        let (p, f) = origin[usize::from(input.operand)];
        let swept = &pieces[p].sweep;
        roles.push((
            out,
            swept
                .history
                .role_of(face(f))
                .cloned()
                .unwrap_or(OpRole::Lateral),
        ));
        for (src, _) in swept.history.sources_of(face(f)) {
            if src.operand == 0
                && src.sub.kind == SubKind::Edge
                && let Some(e) = edge_of(src.sub)
            {
                generated.entry(e).or_default().push((input.operand, out));
            }
        }
    }
    let entries = generated
        .into_iter()
        .map(|(e, mut outs)| {
            // Bottom to top. This is BREP-05's split order (area descending, then centroid):
            // the copies of a face have one area and rise along the axis, and the partial
            // turn, the smallest, is the last. Computing it would integrate every face.
            outs.sort();
            outs.dedup();
            let sub = SubShape {
                kind: SubKind::Edge,
                // The profile has 4 edges.
                #[allow(clippy::cast_possible_truncation)]
                index: e as u32,
            };
            (
                InputSub { operand: 0, sub },
                Relation::Generated(outs.into_iter().map(|(_, o)| o).collect()),
            )
        })
        .collect();
    roles.sort_by_key(|(sub, _)| *sub);
    let history = ShapeHistory {
        entries,
        roles,
        tags: Vec::new(),
        operand_counts: vec![crate::ops::counts(&profile.shape)],
    };
    // Every face has a role, so the completeness half of `history::finish` has nothing to do.
    debug_assert!(
        history
            .unexplained_faces(sewn.shape.count(SubKind::Face))
            .is_empty()
    );
    Ok(OpResult {
        shape: sewn.shape,
        history,
        warnings: sewn.warnings,
    })
}

/// The closed groove profile wire of `spec` in the axial half-plane of `frame`; edge tags are
/// the [`groove_profile`] edge indices.
fn profile_wire(k: &dyn BrepKernel, spec: &ThreadSpec, frame: &Plane) -> KResult<OpResult> {
    let pts: Vec<Point3> = groove_profile(spec)
        .into_iter()
        .map(|q| on_axis_plane(frame, q))
        .collect();
    let segs: Vec<CurveSeg> = (0..pts.len())
        .map(|i| {
            let (a, b) = (pts[i], pts[(i + 1) % pts.len()]);
            let d = b - a;
            let len = d.length();
            CurveSeg {
                curve: Curve3::Line {
                    origin: a,
                    dir: Dir3::new_unchecked(d / len),
                },
                t0: 0.0,
                t1: len,
                tag: Tag(i as u64),
            }
        })
        .collect();
    k.make_wire(&segs, &Tolerance::DEFAULT)
}

/// `body` with the thread of `spec` cut into it: `boolean(Cut, [body], [thread_tool(spec)])`.
/// The body must hold the blank: a rod of radius [`ThreadSpec::blank_radius`] (external) or a
/// hole of that radius (internal) on `spec.axis` over the thread's length; the helper does not
/// check it. History is the boolean's: operand 0 the body, operand 1 the groove tool. Thread
/// faces are `Modified` from tool faces; [`thread_tool`]'s own history maps those to the profile
/// edges (root, flanks), when a caller needs to name them.
///
/// # Errors
/// As [`thread_tool`], and the boolean's.
pub fn cut_thread(
    k: &dyn BrepKernel,
    body: &Shape,
    spec: &ThreadSpec,
    opts: &BoolOpts,
    ctx: &JobCtx,
) -> KResult<OpResult> {
    let tool = thread_tool(k, spec, ctx)?;
    ctx.checkpoint()?;
    k.boolean(
        BoolOp::Cut,
        std::slice::from_ref(body),
        std::slice::from_ref(&tool.shape),
        opts,
        ctx,
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn iso68_basic_dimensions() {
        // ISO 724 (the ISO 68-1 values tabulated) for M6x1: D2 5.350, D1 4.917, d3 4.773.
        let m6 = Iso68 {
            major: 6.0,
            pitch: 1.0,
        };
        assert!((m6.pitch_diameter() - 5.350).abs() < 5e-4);
        assert!((m6.minor() - 4.917).abs() < 5e-4);
        assert!((m6.minor_external() - 4.773).abs() < 5e-4);
        // M20x2.5: D2 18.376, D1 17.294, d3 16.933.
        let m20 = Iso68 {
            major: 20.0,
            pitch: 2.5,
        };
        assert!((m20.pitch_diameter() - 18.376).abs() < 5e-4);
        assert!((m20.minor() - 17.294).abs() < 5e-4);
        assert!((m20.minor_external() - 16.933).abs() < 5e-4);
    }

    #[test]
    fn coarse_pitches() {
        assert_eq!(iso_coarse_pitch(3.0), Some(0.5));
        assert_eq!(iso_coarse_pitch(6.0), Some(1.0));
        assert_eq!(iso_coarse_pitch(10.0), Some(1.5));
        assert_eq!(iso_coarse_pitch(20.0), Some(2.5));
        assert_eq!(iso_coarse_pitch(9.0), None);
        assert!(
            ISO_COARSE
                .windows(2)
                .all(|w| w[0].0 < w[1].0 && w[0].1 <= w[1].1)
        );
    }

    #[test]
    fn groove_profiles_match_the_basic_profile() {
        let tan30 = 1.0 / 3.0_f64.sqrt();
        for kind in [ThreadKind::External, ThreadKind::Internal] {
            let spec = ThreadSpec::iso_coarse(Plane::XY, 6.0, 10.0, kind).unwrap();
            let p = 1.0;
            let poly = groove_profile(&spec);
            assert_eq!(poly.len(), 4);
            // Width of the groove at the radius r, from its two flanks.
            let flank = |a: Point2, b: Point2, r: f64| a.y + (b.y - a.y) * (r - a.x) / (b.x - a.x);
            let width = |r: f64| (flank(poly[1], poly[2], r) - flank(poly[0], poly[3], r)).abs();
            let (maj, min) = (3.0, spec.profile.minor() / 2.0);
            match kind {
                // Space between teeth: 7P/8 at d, P/4 at D1.
                ThreadKind::External => {
                    assert!((width(maj) - 7.0 * p / 8.0).abs() < 1e-12);
                    assert!((width(min) - p / 4.0).abs() < 1e-12);
                }
                // The tooth: P/8 at d, 3P/4 at D1.
                ThreadKind::Internal => {
                    assert!((width(maj) - p / 8.0).abs() < 1e-12);
                    assert!((width(min) - 3.0 * p / 4.0).abs() < 1e-12);
                }
            }
            // 60° flanks, and narrower than a pitch everywhere.
            let slope = (poly[2].y - poly[1].y) / (poly[2].x - poly[1].x);
            assert!((slope.abs() - tan30).abs() < 1e-12);
            assert!(poly.iter().all(|q| q.y.abs() < p / 2.0));
        }
    }

    #[test]
    fn helix_parameters_are_checked() {
        let tol = Tolerance::DEFAULT;
        let good = HelixSpec {
            axis: Plane::XY,
            radius: 3.0,
            pitch: 1.0,
            height: 10.0,
            taper: 0.0,
            left_handed: true,
        };
        let p = helix_params(&good, &tol).unwrap();
        assert!((p[4] - 1.0).abs() < f64::EPSILON);
        let bad = |f: &dyn Fn(&mut HelixSpec)| {
            let mut s = good.clone();
            f(&mut s);
            helix_params(&s, &tol).is_err()
        };
        assert!(bad(&|s| s.radius = 0.0));
        assert!(bad(&|s| s.pitch = -1.0));
        assert!(bad(&|s| s.height = f64::NAN));
        assert!(bad(&|s| s.taper = 1.6));
        assert!(bad(&|s| s.taper = -0.5)); // radius 3 - 10 tan 0.5 < 0
        assert!(!bad(&|s| s.taper = -0.2));
        assert!(bad(&|s| s.pitch = 1e-5));
    }

    #[test]
    fn the_helix_runs_a_pitch_past_through_ends() {
        let mut spec = ThreadSpec::iso_coarse(Plane::XY, 6.0, 20.0, ThreadKind::External).unwrap();
        assert_eq!(spec.helix_range(), (-1.0, 21.0));
        // Through ends round up to whole turns: 4.37 + 2 pitches -> 7 turns.
        spec.length = 4.37;
        assert_eq!(spec.helix_range(), (-1.0, 6.0));
        spec.length = 20.0;
        spec.ends = [ThreadEnd::Through, ThreadEnd::Blind];
        assert_eq!(spec.helix_range(), (-1.0, 20.0));
        let h = thread_helix(&spec);
        assert!((h.height - 21.0).abs() < 1e-12);
        assert!((h.axis.origin.z + 1.0).abs() < 1e-15);
        assert!(spec.check(&Tolerance::DEFAULT).is_ok());
        spec.length = 0.0;
        assert!(spec.check(&Tolerance::DEFAULT).is_err());
    }
}
