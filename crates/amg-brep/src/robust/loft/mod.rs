//! Loft hardening (S20 §5, design note `kernel-robustness.md` §4).
//!
//! KH-06: the loft **types** of the S20 Interfaces and the **section preprocessing** [`prepare`],
//! pure Rust over `amg-nurbs` chains ([`prepare_sections`] is the kernel-free core). KH-08: the
//! **builder** [`build`] (own skin builder → `ThruSections` → `MakePipeShell`, validation gate,
//! failure capture; [`FaceField`] for end conditions from adjacent faces, [`LoftSpecRecord`]
//! for dumps). KH-18 adds rails (crossings as hard split points, Gordon patches between split
//! lines, OCCT `GeomFill_Gordon` as a fallback engine) and centerlines (rotation-minimising
//! frames plus intermediate sections); see the `guide` module.
//!
//! `prepare` runs, in this order:
//! 1. **Extract** each section as a chain of [`NurbsCurve3`] in wire order
//!    ([`crate::nurbs_conv::wire_to_chain`]; a face gives its outer wire) or a point.
//! 2. **Validate:** at least two sections and one chain; segments connected; zero-length
//!    segments dropped (a section that is all zero length is [`SectionProblem::ZeroLength`]);
//!    closed and open sections not mixed; point sections only first or last (and never in a
//!    closed loft); no self-intersection of a planar section (2D test in its plane); no two
//!    neighbouring sections in one plane ([`SectionProblem::Coincident`]); the user mapping in
//!    range and not crossing.
//! 3. **Tangent-chain merge** (`LoftSpec::merge_tangent_edges`): consecutive segments meeting
//!    G1 within [`MERGE_ANGLE`] are joined into one curve (`NurbsCurve::join`, exact). A closed
//!    section that is G1 everywhere becomes one curve with a *free seam*.
//! 4. **Orientation:** closed sections run counter-clockwise about a common direction (the
//!    first one about the loft direction, the rest consistently with their predecessor); open
//!    sections run so that their ends are closest to the previous section's ends.
//! 5. **User mapping** points become hard split points.
//! 6. **Start alignment** of closed sections: the start of each section is the vertex (or, for a
//!    free seam, the point) that minimises the twist against its already aligned neighbour
//!    (radial-angle plus corresponding-distance cost over 64 arc-length samples). A gap with
//!    user mapping takes its start from the mapping instead. Alignment starts at the first
//!    section that has corners.
//! 7. **Edge-count matching** at arc-length-proportional positions: all section vertices are
//!    merged into one list of matched vertices; a vertex within [`SNAP_FRACTION`] of the arc
//!    length of a matched vertex is reused (each at most once, order kept), every other one
//!    becomes a new matched vertex that the other sections are split at (proportionally between
//!    their own matched vertices).
//! 8. **Diagnostics:** correspondence lines per gap, twist per gap
//!    ([`LoftWarning::HighTwist`] above [`HIGH_TWIST_DEG`]), crossing correspondence lines in
//!    projection ([`LoftWarning::CrossingCorrespondence`]).
//!
//! Splits and joins are exact (knot insertion, `join`), so the prepared chains are the input
//! curves, only cut differently: arc length is kept and every mapped point is a vertex.

use amg_core::{Diagnostic, Dir3, Point3, Tolerance};
use amg_nurbs::NurbsCurve3;
use amg_nurbs::skin::{CompatOpts, Section, VParams};

use crate::capture::{FailureClass, InputRef};
use crate::error::KernelError;
use crate::history::OpResult;
use crate::kernel::BrepKernel;
use crate::nurbs_conv::{edge_to_nurbs, wire_to_chain};
use crate::shape::{FaceId, Shape};

use super::RobustReport;

mod build;
mod field;
mod guide;
mod interference;
mod prepare;
pub(crate) mod wires;

pub use build::{
    build, build_with, centerline_skin_sections, mesh_self_interference, mesh_self_interference_at,
};
pub use field::{DraftField, FaceField};
pub use guide::RAIL_NET_TOL;
pub use prepare::{PrepareOpts, prepare_sections};

/// Consecutive segments whose tangents differ by at most this are merged, rad (design note §4:
/// `1e3 × Tolerance::angular`; measured on the loft corpus by KH-06, S20 Open question 5).
pub const MERGE_ANGLE: f64 = 1e-6;
/// A vertex within this fraction of the arc length of a matched vertex is reused instead of
/// adding a split (design note §4: 2 %).
pub const SNAP_FRACTION: f64 = 0.02;
/// Twist between neighbouring sections above which [`LoftWarning::HighTwist`] is reported, deg.
pub const HIGH_TWIST_DEG: f64 = 90.0;

/// A section of a loft.
#[derive(Clone, Debug)]
pub enum SectionInput {
    /// A wire shape (an edge shape is accepted as a one-edge wire).
    Wire(Shape),
    /// The outer wire of a face.
    Face {
        /// The shape holding the face.
        shape: Shape,
        /// The face.
        face: FaceId,
    },
    /// An apex point (first or last section only).
    Point(Point3),
}

/// An end condition of a loft (consumed by KH-08's builder).
#[derive(Clone, Debug)]
pub enum EndSpec {
    /// No condition.
    Free,
    /// A direction relative to the section plane normal.
    Direction {
        /// Angle to the section normal, rad.
        angle: f64,
        /// Weight.
        weight: f64,
    },
    /// G1 to an adjacent face.
    Tangent {
        /// The face.
        face: (Shape, FaceId),
        /// Weight.
        weight: f64,
    },
    /// G2 to an adjacent face.
    Smooth {
        /// The face.
        face: (Shape, FaceId),
        /// Weight.
        weight: f64,
    },
    /// Surface normal at an apex point section.
    PointTangent {
        /// The normal.
        normal: Dir3,
        /// Weight.
        weight: f64,
    },
}

/// A user correspondence: the point at arc-length fraction `s_this` of section `section` ↔ the
/// point at `s_next` of section `section + 1`. Fractions are measured on the sections as given
/// (their own start and direction), in `[0, 1)` for closed and `[0, 1]` for open sections.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct MapPoint {
    /// The first section of the gap.
    pub section: usize,
    /// Arc-length fraction on `section`.
    pub s_this: f64,
    /// Arc-length fraction on `section + 1`.
    pub s_next: f64,
}

/// Rails or a centerline (KH-18).
#[derive(Clone, Debug)]
pub enum Guide {
    /// Neither.
    None,
    /// Rails (edge or wire shapes).
    Rails(Vec<Shape>),
    /// A centerline (an edge or wire shape) with `per_gap` intermediate sections.
    Centerline {
        /// The path.
        path: Shape,
        /// Intermediate sections per gap.
        per_gap: u8,
    },
}

/// What to loft.
#[derive(Clone, Debug)]
pub struct LoftSpec {
    /// The sections in order.
    pub sections: Vec<SectionInput>,
    /// Rails or a centerline.
    pub guide: Guide,
    /// Condition at the first section.
    pub start: EndSpec,
    /// Condition at the last section.
    pub end: EndSpec,
    /// User correspondences.
    pub mapping: Vec<MapPoint>,
    /// Loop back from the last section to the first.
    pub closed: bool,
    /// Ruled (degree 1 across the sections).
    pub ruled: bool,
    /// A solid (closed sections) rather than a shell.
    pub solid: bool,
    /// v-parametrisation.
    pub v_params: VParams,
    /// Compatibility options.
    pub compat: CompatOpts,
    /// Merge tangent edge chains into single curves (default true).
    pub merge_tangent_edges: bool,
}

impl LoftSpec {
    /// A smooth solid loft through `sections`: no guide, free ends, no mapping, open,
    /// centripetal, default compatibility, tangent chains merged.
    pub fn new(sections: Vec<SectionInput>) -> LoftSpec {
        LoftSpec {
            sections,
            guide: Guide::None,
            start: EndSpec::Free,
            end: EndSpec::Free,
            mapping: Vec::new(),
            closed: false,
            ruled: false,
            solid: true,
            v_params: VParams::Centripetal,
            compat: CompatOpts::default(),
            merge_tangent_edges: true,
        }
    }
}

/// A [`SectionInput`] in a [`LoftSpecRecord`].
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum SectionRecord {
    /// [`SectionInput::Wire`].
    Wire(InputRef),
    /// [`SectionInput::Face`].
    Face {
        /// The shape.
        shape: InputRef,
        /// The face index.
        face: u32,
    },
    /// [`SectionInput::Point`].
    Point(Point3),
}

/// An [`EndSpec`] in a [`LoftSpecRecord`].
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum EndSpecRecord {
    /// [`EndSpec::Free`].
    Free,
    /// [`EndSpec::Direction`].
    Direction {
        /// Angle, rad.
        angle: f64,
        /// Weight.
        weight: f64,
    },
    /// [`EndSpec::Tangent`].
    Tangent {
        /// The shape.
        shape: InputRef,
        /// The face index.
        face: u32,
        /// Weight.
        weight: f64,
    },
    /// [`EndSpec::Smooth`].
    Smooth {
        /// The shape.
        shape: InputRef,
        /// The face index.
        face: u32,
        /// Weight.
        weight: f64,
    },
    /// [`EndSpec::PointTangent`].
    PointTangent {
        /// The normal.
        normal: Dir3,
        /// Weight.
        weight: f64,
    },
}

/// A [`Guide`] in a [`LoftSpecRecord`].
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum GuideRecord {
    /// [`Guide::None`].
    None,
    /// [`Guide::Rails`].
    Rails(Vec<InputRef>),
    /// [`Guide::Centerline`].
    Centerline {
        /// The path.
        path: InputRef,
        /// Intermediate sections per gap.
        per_gap: u8,
    },
}

/// A [`VParams`] in a [`LoftSpecRecord`].
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum VParamsRecord {
    /// [`VParams::Centripetal`].
    Centripetal,
    /// [`VParams::ChordLength`].
    ChordLength,
    /// [`VParams::Uniform`].
    Uniform,
    /// [`VParams::Explicit`].
    Explicit(Vec<f64>),
}

/// Serializable form of a [`LoftSpec`] for failure dumps (KH-08): every shape is replaced by an
/// [`InputRef`] into the shape list [`LoftSpecRecord::from_spec`] returns (one entry per shape
/// occurrence, in field order).
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct LoftSpecRecord {
    /// The sections.
    pub sections: Vec<SectionRecord>,
    /// The guide.
    pub guide: GuideRecord,
    /// Start condition.
    pub start: EndSpecRecord,
    /// End condition.
    pub end: EndSpecRecord,
    /// User correspondences.
    pub mapping: Vec<MapPoint>,
    /// Closed loft.
    pub closed: bool,
    /// Ruled.
    pub ruled: bool,
    /// Solid.
    pub solid: bool,
    /// v-parametrisation.
    pub v_params: VParamsRecord,
    /// Compatibility options.
    pub compat: CompatOpts,
    /// Merge tangent chains.
    pub merge_tangent_edges: bool,
}

impl LoftSpecRecord {
    /// The record of `spec` and the shapes its [`InputRef`]s index.
    pub fn from_spec(spec: &LoftSpec) -> (LoftSpecRecord, Vec<Shape>) {
        let mut shapes: Vec<Shape> = Vec::new();
        let mut put = |s: &Shape| {
            #[allow(clippy::cast_possible_truncation, reason = "a handful of shapes")]
            let r = InputRef(shapes.len() as u32);
            shapes.push(s.clone());
            r
        };
        let sections = spec
            .sections
            .iter()
            .map(|s| match s {
                SectionInput::Wire(w) => SectionRecord::Wire(put(w)),
                SectionInput::Face { shape, face } => SectionRecord::Face {
                    shape: put(shape),
                    face: face.0,
                },
                SectionInput::Point(p) => SectionRecord::Point(*p),
            })
            .collect();
        let guide = match &spec.guide {
            Guide::None => GuideRecord::None,
            Guide::Rails(r) => GuideRecord::Rails(r.iter().map(&mut put).collect()),
            Guide::Centerline { path, per_gap } => GuideRecord::Centerline {
                path: put(path),
                per_gap: *per_gap,
            },
        };
        let mut end = |e: &EndSpec| match e {
            EndSpec::Free => EndSpecRecord::Free,
            EndSpec::Direction { angle, weight } => EndSpecRecord::Direction {
                angle: *angle,
                weight: *weight,
            },
            EndSpec::Tangent {
                face: (s, f),
                weight,
            } => EndSpecRecord::Tangent {
                shape: put(s),
                face: f.0,
                weight: *weight,
            },
            EndSpec::Smooth {
                face: (s, f),
                weight,
            } => EndSpecRecord::Smooth {
                shape: put(s),
                face: f.0,
                weight: *weight,
            },
            EndSpec::PointTangent { normal, weight } => EndSpecRecord::PointTangent {
                normal: *normal,
                weight: *weight,
            },
        };
        let start = end(&spec.start);
        let end = end(&spec.end);
        let v_params = match &spec.v_params {
            VParams::Centripetal => VParamsRecord::Centripetal,
            VParams::ChordLength => VParamsRecord::ChordLength,
            VParams::Uniform => VParamsRecord::Uniform,
            VParams::Explicit(v) => VParamsRecord::Explicit(v.clone()),
        };
        let record = LoftSpecRecord {
            sections,
            guide,
            start,
            end,
            mapping: spec.mapping.clone(),
            closed: spec.closed,
            ruled: spec.ruled,
            solid: spec.solid,
            v_params,
            compat: spec.compat.clone(),
            merge_tangent_edges: spec.merge_tangent_edges,
        };
        (record, shapes)
    }

    /// The spec again, with the shapes `from_spec` returned (or read back from a dump);
    /// `None` when a reference is out of range.
    pub fn to_spec(&self, shapes: &[Shape]) -> Option<LoftSpec> {
        let get = |r: &InputRef| shapes.get(r.0 as usize).cloned();
        let sections = self
            .sections
            .iter()
            .map(|s| {
                Some(match s {
                    SectionRecord::Wire(r) => SectionInput::Wire(get(r)?),
                    SectionRecord::Face { shape, face } => SectionInput::Face {
                        shape: get(shape)?,
                        face: FaceId(*face),
                    },
                    SectionRecord::Point(p) => SectionInput::Point(*p),
                })
            })
            .collect::<Option<Vec<_>>>()?;
        let guide = match &self.guide {
            GuideRecord::None => Guide::None,
            GuideRecord::Rails(r) => Guide::Rails(r.iter().map(get).collect::<Option<_>>()?),
            GuideRecord::Centerline { path, per_gap } => Guide::Centerline {
                path: get(path)?,
                per_gap: *per_gap,
            },
        };
        let end = |e: &EndSpecRecord| {
            Some(match e {
                EndSpecRecord::Free => EndSpec::Free,
                EndSpecRecord::Direction { angle, weight } => EndSpec::Direction {
                    angle: *angle,
                    weight: *weight,
                },
                EndSpecRecord::Tangent {
                    shape,
                    face,
                    weight,
                } => EndSpec::Tangent {
                    face: (get(shape)?, FaceId(*face)),
                    weight: *weight,
                },
                EndSpecRecord::Smooth {
                    shape,
                    face,
                    weight,
                } => EndSpec::Smooth {
                    face: (get(shape)?, FaceId(*face)),
                    weight: *weight,
                },
                EndSpecRecord::PointTangent { normal, weight } => EndSpec::PointTangent {
                    normal: *normal,
                    weight: *weight,
                },
            })
        };
        Some(LoftSpec {
            sections,
            guide,
            start: end(&self.start)?,
            end: end(&self.end)?,
            mapping: self.mapping.clone(),
            closed: self.closed,
            ruled: self.ruled,
            solid: self.solid,
            v_params: match &self.v_params {
                VParamsRecord::Centripetal => VParams::Centripetal,
                VParamsRecord::ChordLength => VParams::ChordLength,
                VParamsRecord::Uniform => VParams::Uniform,
                VParamsRecord::Explicit(v) => VParams::Explicit(v.clone()),
            },
            compat: self.compat.clone(),
            merge_tangent_edges: self.merge_tangent_edges,
        })
    }
}

/// Which engine built a loft (KH-08).
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum LoftEngine {
    /// The own builder (`amg_nurbs::skin`).
    Own,
    /// OCCT `BRepOffsetAPI_ThruSections` on the prepared wires.
    OcctThruSections,
    /// OCCT `BRepOffsetAPI_MakePipeShell`.
    OcctPipeShell,
    /// OCCT `GeomFill_Gordon`.
    OcctGordon,
}

/// What the loft dialog shows (SOL-11).
#[derive(Clone, Debug, Default, serde::Serialize, serde::Deserialize)]
pub struct LoftDiagnostics {
    /// Per gap (`closed`: plus the closing gap), per matched vertex: the vertex on the first
    /// and the second section of the gap.
    pub correspondence: Vec<Vec<(Point3, Point3)>>,
    /// Per gap: the rotation of the second section against the first about the gap axis, deg
    /// (signed, mean over 64 corresponding points; 0 next to a point section).
    pub twist_deg: Vec<f64>,
    /// Warnings.
    pub warnings: Vec<LoftWarning>,
    /// The section a failure is blamed on.
    pub offending_section: Option<usize>,
    /// Self-interference points of the result (KH-08).
    pub self_interference: Vec<Point3>,
}

/// A non-fatal loft finding.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum LoftWarning {
    /// The twist of a gap is above [`HIGH_TWIST_DEG`].
    HighTwist {
        /// The gap (its first section).
        gap: usize,
        /// The twist, deg.
        deg: f64,
    },
    /// Correspondence lines of a gap cross in projection along the gap axis.
    CrossingCorrespondence {
        /// The gap.
        gap: usize,
    },
    /// Sections were approximated (KH-08).
    Approximated {
        /// Largest deviation, mm.
        max_error: f64,
    },
    /// A cap is not planar (KH-08).
    NonPlanarCap {
        /// The section.
        section: usize,
    },
}

/// A finished loft (KH-08).
#[derive(Clone, Debug)]
pub struct LoftOutput {
    /// The result.
    pub result: OpResult,
    /// The engine that built it.
    pub engine: LoftEngine,
    /// Largest deviation of a section from the result, mm.
    pub max_section_error: f64,
    /// Dialog diagnostics.
    pub diagnostics: LoftDiagnostics,
    /// The strategy report.
    pub report: RobustReport,
}

/// Why a loft failed.
#[derive(Debug, thiserror::Error)]
#[non_exhaustive]
pub enum LoftError {
    /// A section cannot be lofted (preprocessing; never falls through to another engine).
    #[error("section {section}: {reason}")]
    Section {
        /// The offending section (for mapping problems the mapping's `section`).
        section: usize,
        /// What is wrong.
        reason: SectionProblem,
    },
    /// The section's shape could not be read as a curve chain (KH-06, additive).
    #[error("section {section}: {error}")]
    Input {
        /// The section.
        section: usize,
        /// The kernel's error.
        error: KernelError,
    },
    /// A rail misses a section (KH-18).
    #[error("rail {rail} misses section {section} by {distance:e} mm")]
    RailMiss {
        /// The rail.
        rail: usize,
        /// The section.
        section: usize,
        /// The distance, mm.
        distance: f64,
    },
    /// A rail (`index`) or the centerline (`index` 0) cannot be read as one curve: not an edge
    /// or wire, a curve without an exact NURBS form, or edges that do not meet (KH-18,
    /// additive).
    #[error("guide {index}: {error}")]
    Guide {
        /// The rail's index (0 for a centerline).
        index: usize,
        /// The kernel's error.
        error: KernelError,
    },
    /// Every engine failed (KH-08).
    #[error("loft failed with every engine")]
    AllEnginesFailed {
        /// Diagnostics (boxed: keeps `LoftError` small, clippy `result_large_err`).
        diagnostics: Box<LoftDiagnostics>,
        /// The strategy report (boxed, as `diagnostics`).
        report: Box<RobustReport>,
    },
    /// Cancelled.
    #[error(transparent)]
    Cancelled(#[from] amg_core::Cancelled),
}

impl LoftError {
    /// The capture class: [`FailureClass::SectionPreprocess`] for `Section` and `Input`.
    pub fn class(&self) -> FailureClass {
        match self {
            LoftError::Section { .. }
            | LoftError::Input { .. }
            | LoftError::RailMiss { .. }
            | LoftError::Guide { .. } => FailureClass::SectionPreprocess,
            LoftError::AllEnginesFailed { .. } => FailureClass::SurfaceConstruction,
            LoftError::Cancelled(_) => FailureClass::Cancelled,
        }
    }

    /// The section a failure is blamed on.
    pub fn section(&self) -> Option<usize> {
        match self {
            LoftError::Section { section, .. }
            | LoftError::Input { section, .. }
            | LoftError::RailMiss { section, .. } => Some(*section),
            LoftError::AllEnginesFailed { diagnostics, .. } => diagnostics.offending_section,
            LoftError::Guide { .. } | LoftError::Cancelled(_) => None,
        }
    }

    /// As a [`KernelError`]: `Cancelled`, else `LocalOpFailed { op: "loft" }` whose message
    /// starts with the class (`"SectionPreprocess: section 2: …"`, see
    /// [`FailureClass::tagged`]).
    pub fn to_kernel_error(&self) -> KernelError {
        match self {
            LoftError::Cancelled(_) => KernelError::Cancelled,
            e => KernelError::LocalOpFailed {
                op: "loft",
                message: format!("{:?}: {e}", e.class()),
                offending: Vec::new(),
                partial: None,
            },
        }
    }
}

impl Diagnostic for LoftError {
    fn hint(&self) -> Option<String> {
        let hint = match self {
            LoftError::Section { reason, .. } => reason.hint(),
            LoftError::Input { .. } => "Use a connected sketch profile or a face as the section.",
            LoftError::RailMiss { .. } => "Make the rail touch every section.",
            LoftError::Guide { .. } => "Use a connected sketch curve or edge chain as the guide.",
            LoftError::AllEnginesFailed { .. } => {
                "Simplify the sections, reduce the twist or add intermediate sections."
            }
            LoftError::Cancelled(_) => return None,
        };
        Some(hint.to_owned())
    }

    fn severity(&self) -> amg_core::Severity {
        if self.is_cancelled() {
            amg_core::Severity::Info
        } else {
            amg_core::Severity::Error
        }
    }

    fn is_cancelled(&self) -> bool {
        matches!(self, LoftError::Cancelled(_))
    }
}

/// What is wrong with a section.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum SectionProblem {
    /// Closed and open sections are mixed (blamed on the first section that differs from the
    /// first curve section).
    MixedClosedOpen,
    /// A planar section crosses itself.
    SelfIntersecting,
    /// The section has no length.
    ZeroLength,
    /// A point section that is neither first nor last (or any point in a closed loft).
    PointNotAtEnd,
    /// Consecutive segments of the section do not meet.
    NotConnected,
    /// A mapping names a section or gap that does not exist, a point section, a fraction
    /// outside the section, or the closing gap of a closed loft (not supported).
    MappingOutOfRange,
    /// Mapping points of one gap cross each other (KH-06, additive).
    MappingConflict,
    /// The section lies in the plane of its predecessor: no loft exists between them (KH-06,
    /// additive).
    Coincident,
    /// Fewer than two sections, or no curve section (blamed on index = the section count;
    /// KH-06, additive).
    TooFew,
}

impl SectionProblem {
    /// Every variant.
    pub const ALL: [SectionProblem; 9] = [
        SectionProblem::MixedClosedOpen,
        SectionProblem::SelfIntersecting,
        SectionProblem::ZeroLength,
        SectionProblem::PointNotAtEnd,
        SectionProblem::NotConnected,
        SectionProblem::MappingOutOfRange,
        SectionProblem::MappingConflict,
        SectionProblem::Coincident,
        SectionProblem::TooFew,
    ];

    fn hint(self) -> &'static str {
        match self {
            SectionProblem::MixedClosedOpen => "Use only closed or only open sections.",
            SectionProblem::SelfIntersecting => "Fix the section so it does not cross itself.",
            SectionProblem::ZeroLength => "Remove the empty section.",
            SectionProblem::PointNotAtEnd => "Points can only be the first or last section.",
            SectionProblem::NotConnected => "Close the gaps in the section's profile.",
            SectionProblem::MappingOutOfRange | SectionProblem::MappingConflict => {
                "Check the mapping points."
            }
            SectionProblem::Coincident => "Move the section out of its neighbour's plane.",
            SectionProblem::TooFew => "A loft needs at least two sections.",
        }
    }
}

impl std::fmt::Display for SectionProblem {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            SectionProblem::MixedClosedOpen => "closed and open sections are mixed",
            SectionProblem::SelfIntersecting => "the section crosses itself",
            SectionProblem::ZeroLength => "the section has no length",
            SectionProblem::PointNotAtEnd => "a point section must be first or last",
            SectionProblem::NotConnected => "the section's segments do not connect",
            SectionProblem::MappingOutOfRange => "a mapping point is out of range",
            SectionProblem::MappingConflict => "mapping points cross each other",
            SectionProblem::Coincident => "the section lies in its neighbour's plane",
            SectionProblem::TooFew => "a loft needs at least two sections",
        })
    }
}

/// KH-06 preprocessing only (fast; the dialog's live correspondence lines): reads the sections
/// as curve chains and runs [`prepare_sections`] with the spec's mapping, closure and merge
/// options at [`MERGE_ANGLE`]. The output has one [`Section`] per input, every chain with the
/// same segment count, ready for `amg_nurbs::skin::loft_surfaces` (KH-08). Guides are ignored
/// here: [`build`] adds the rail crossings to the mapping first (KH-18).
///
/// # Errors
/// [`LoftError::Section`] for a section that cannot be lofted (module docs);
/// [`LoftError::Input`] when a shape is not a wire, edge or face, or a curve has no exact NURBS
/// form.
pub fn prepare(
    k: &dyn BrepKernel,
    spec: &LoftSpec,
    tol: &Tolerance,
) -> Result<(Vec<Section>, LoftDiagnostics), LoftError> {
    // The kernel is not needed to read sections today (the Interfaces keep it for KH-08's
    // filling faces and for sections that need a kernel query).
    let _ = k;
    let sections = read_sections(spec)?;
    let opts = PrepareOpts {
        closed: spec.closed,
        merge_tangent_edges: spec.merge_tangent_edges,
        merge_angle: MERGE_ANGLE,
        mapping: spec.mapping.clone(),
    };
    prepare_sections(&sections, &opts, tol)
}

/// The sections of `spec` as `prepare` reads them (chains in wire order, points).
fn read_sections(spec: &LoftSpec) -> Result<Vec<Section>, LoftError> {
    let mut sections = Vec::with_capacity(spec.sections.len());
    for (i, s) in spec.sections.iter().enumerate() {
        let input = |error| LoftError::Input { section: i, error };
        sections.push(match s {
            SectionInput::Wire(w) => Section::Chain(wire_to_chain(w).map_err(input)?),
            SectionInput::Face { shape, face } => {
                Section::Chain(face_outer_chain(shape, *face).map_err(input)?)
            }
            SectionInput::Point(p) => Section::Point(*p),
        });
    }
    Ok(sections)
}

/// The outer wire of face `f` of `s` as a chain, each edge turned to follow its predecessor.
fn face_outer_chain(s: &Shape, f: FaceId) -> crate::error::KResult<Vec<NurbsCurve3>> {
    if f.0 >= s.faces().len() as u32 {
        return Err(KernelError::InvalidInput {
            what: "face",
            reason: format!("face {} is out of range", f.0),
            offending: Vec::new(),
        });
    }
    let wires = s.face_wires(f);
    let Some(outer) = wires.first() else {
        return Err(KernelError::InvalidInput {
            what: "face",
            reason: "the face has no wire".to_owned(),
            offending: Vec::new(),
        });
    };
    let mut chain: Vec<NurbsCurve3> = Vec::with_capacity(outer.len());
    let curves = outer
        .iter()
        .map(|e| edge_to_nurbs(s, *e))
        .collect::<Result<Vec<_>, _>>()?;
    for (i, c) in curves.iter().enumerate() {
        let c = match chain.last() {
            Some(prev) => {
                let end = prev.end();
                if c.start().distance(end) <= c.end().distance(end) {
                    c.clone()
                } else {
                    c.reversed()
                }
            }
            // The first edge runs towards the second one.
            None => match curves.get(i + 1) {
                Some(next) => {
                    let gap = |p: Point3| next.start().distance(p).min(next.end().distance(p));
                    if gap(c.end()) <= gap(c.start()) {
                        c.clone()
                    } else {
                        c.reversed()
                    }
                }
                None => c.clone(),
            },
        };
        chain.push(c);
    }
    Ok(chain)
}
