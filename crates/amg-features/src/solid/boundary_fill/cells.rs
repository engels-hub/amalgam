//! The cells of a boundary fill (SOL-14): the closed regions its tools bound, and the match
//! of stored [`CellRef`]s against them.
//!
//! **Enumeration.** Bodies and faces are the bounded tools; their boxes give the work box `W`.
//! A box `B` a margin larger than `W` is split by every tool at once (`BrepKernel::split`, one
//! General Fuse of all tools; origin and construction planes become square faces crossing `B`).
//! The pieces of `B` that reach its boundary are open to the outside; every other piece is a
//! cell. Cells are ordered by volume (descending), then centroid x, y, z, quantised to 1e-6 so
//! round-off never swaps equal cells.
//!
//! **Matching.** A cell is stored as a [`CellRef`]: its [`GeomFingerprint`] (class `Other`,
//! measure = volume, centroid, bbox) and the indices of the tools whose faces bound it. A
//! stored cell is looked for among the current cells bounded by the *same tools* (volume and
//! position alone can't tell the region between three cylinders from the region between two of
//! them: both sit at the same centroid), like the resolver's stages (naming note §6.4) with
//! these cells as the candidates:
//! - none: the cell no longer exists (an error on field `cells`);
//! - one: it is the match, with a `FarMatch` warning when its distance is above `FAR`;
//! - several: the nearest; ambiguous (an error) when `d_best > PICK_RATIO · d_second`, a
//!   `LowMargin` warning above `QUIET_RATIO`, `FarMatch` above `FAR`.
//!
//! The distance ([`cell_distance`]) is the §6.3 metric with the cube root of the volume as the
//! measure (a size, like the area of a face or the length of an edge: a 10 % larger tool makes
//! a cell about 33 % larger in volume but 10 % in size), plus the bbox term
//! `db = (|Δmin| + |Δmax|) / 2s` (weight 1, `s` the stored bbox diagonal as for the centroid):
//! `d = sqrt(dc² + 0.5 dm² + db²)`.

use amg_brep::{BoolOpts, BrepKernel, InputSub, Relation, Shape, SubKind, SubShape};
use amg_core::{Aabb3, Plane};
use amg_doc::naming::{OperandNaming, Role, TopoKind, thresholds};
use amg_doc::{
    BodyNaming, Diagnostic, EntityRef, FeatureError, FeatureOutput, GeomClass, GeomFingerprint,
    RecomputeCtx,
};

use super::CellRef;
use crate::construct::RefInput;
use crate::solid::common::{finish_naming, identity_result, with_job};
use crate::solid::error::{kernel_failure, kerr};
use crate::solid::split::split_tool;

/// One closed region of the tools.
#[derive(Clone, Debug)]
pub struct Cell {
    /// The region as a solid.
    pub shape: Shape,
    /// Its names: faces from a tool body keep that body's names; faces from a plane or face
    /// tool are `Gen { self, FillFace#i, source }` (`i` = the tool's index).
    pub naming: BodyNaming,
    /// Volume, centroid and bbox (what a [`CellRef`] stores).
    pub fingerprint: GeomFingerprint,
    /// Indices into the tools of the tools whose faces bound the cell, ascending.
    pub tools: Vec<u32>,
}

impl Cell {
    /// The reference that selects this cell.
    pub fn cell_ref(&self) -> CellRef {
        CellRef {
            fingerprint: self.fingerprint.clone(),
            tools: self.tools.clone(),
        }
    }
}

fn invalid(field: &'static str, msg: impl Into<String>) -> FeatureError {
    crate::solid::error::SolidError::Invalid {
        field,
        msg: msg.into(),
    }
    .into()
}

/// Whether `r` is an unbounded tool (an origin or construction plane).
fn unbounded(r: &RefInput) -> bool {
    matches!(
        r,
        RefInput::Origin(_) | RefInput::Ref(EntityRef::Construction(_))
    )
}

/// The split tool of `r`, its errors reported on field `tools`.
fn tool_of<'a>(
    ctx: &RecomputeCtx<'a>,
    k: &dyn BrepKernel,
    r: &RefInput,
    w: &Aabb3,
) -> Result<crate::solid::split::SplitTool<'a>, FeatureError> {
    if let RefInput::Origin(o) = r
        && !o.is_plane()
    {
        return Err(invalid(
            "tools",
            "a boundary fill tool must be a body, a face or a plane",
        ));
    }
    split_tool(ctx, k, r, false, w).map_err(|e| match e {
        FeatureError::InvalidValue { field: "tool", msg } => FeatureError::InvalidValue {
            field: "tools",
            msg: msg.replace("the split tool", "a boundary fill tool"),
        },
        e => e,
    })
}

/// A solid's fingerprint: class `Other`, measure = volume, centroid, bbox.
///
/// # Errors
/// The mass-properties kernel error.
pub fn solid_fingerprint(k: &dyn BrepKernel, s: &Shape) -> Result<GeomFingerprint, FeatureError> {
    let m = k.mass_props(s).map_err(kerr)?;
    Ok(GeomFingerprint {
        class: GeomClass::Other,
        measure: m.volume,
        centroid: m.centroid,
        axis: None,
        radius: None,
        bbox: s.bbox(),
    })
}

#[allow(
    clippy::cast_possible_truncation,
    reason = "model-sized values, far below 2^63 µm"
)]
fn q(x: f64) -> i64 {
    (x * 1e6).round() as i64
}

/// Every cell of `tools` (module docs), in cell order.
///
/// # Errors
/// No tool; no body or face among the tools; tool resolution errors (highlighted); kernel
/// failures.
pub fn enumerate(ctx: &RecomputeCtx<'_>, tools: &[RefInput]) -> Result<Vec<Cell>, FeatureError> {
    if tools.is_empty() {
        return Err(invalid(
            "tools",
            "select the bodies, faces and planes that bound the cells",
        ));
    }
    let k = crate::solid::common::op_kernel(ctx);
    // Bounded tools first: they give the work box.
    let mut resolved: Vec<Option<crate::solid::split::SplitTool<'_>>> =
        (0..tools.len()).map(|_| None).collect();
    let mut w = Aabb3::EMPTY;
    for (i, r) in tools.iter().enumerate() {
        if unbounded(r) {
            continue;
        }
        let t = tool_of(ctx, k, r, &Aabb3::EMPTY)?;
        w = w.union(&t.shape.bbox());
        resolved[i] = Some(t);
    }
    if w.is_empty() {
        return Err(invalid(
            "tools",
            "planes alone bound no cell; add a body or a face to the tools",
        ));
    }
    let margin = (0.1 * w.diagonal()).max(1.0);
    let b = w.expanded(margin);
    for (i, r) in tools.iter().enumerate() {
        if resolved[i].is_none() {
            resolved[i] = Some(tool_of(ctx, k, r, &b)?);
        }
    }
    let resolved: Vec<crate::solid::split::SplitTool<'_>> =
        resolved.into_iter().flatten().collect();
    ctx.check_cancelled()?;

    let frame = Plane {
        origin: b.min,
        ..Plane::XY
    };
    let bx = k.make_box(&frame, b.size()).map_err(kerr)?.shape;
    let shapes: Vec<Shape> = resolved.iter().map(|t| t.shape.clone()).collect();
    let mut scratch = FeatureOutput::default();
    let split = with_job(ctx, |job| {
        k.split(
            std::slice::from_ref(&bx),
            &shapes,
            &BoolOpts::default(),
            job,
        )
    })
    .map_err(|e| kernel_failure(ctx, None, e, &mut scratch))?;
    ctx.check_cancelled()?;

    // Names of the whole split: tool bodies' faces keep their names; plane and face tools'
    // faces are `FillFace#i`; the box's faces (open pieces only) `FillBox#0`.
    let mut nb = ctx.naming_builder();
    let mut operands: Vec<(u16, OperandNaming<'_>)> = vec![(0, OperandNaming::Anonymous)];
    for (i, t) in (1u16..).zip(&resolved) {
        operands.push((
            i,
            match t.naming {
                Some(n) => OperandNaming::Named(n),
                None => OperandNaming::Anonymous,
            },
        ));
    }
    nb.from_history(&operands, &split.history);
    for face in 0..split.shape.count(SubKind::Face) {
        let o = SubShape {
            kind: SubKind::Face,
            index: face,
        };
        let src = split.history.sources_of(o);
        let from = |operand: u16| {
            src.iter().any(|(i, rel)| {
                i.operand == operand
                    && i.sub.kind == SubKind::Face
                    && matches!(rel, Relation::Modified(_) | Relation::Kept(_))
            })
        };
        if from(0) {
            nb.generated(TopoKind::Face, face, Role::new("FillBox", 0), None);
            continue;
        }
        if let Some((i, t)) = (1u16..)
            .zip(&resolved)
            .find(|(i, t)| t.naming.is_none() && from(*i))
        {
            nb.generated(
                TopoKind::Face,
                face,
                Role::new("FillFace", u32::from(i - 1)),
                t.source.clone(),
            );
        }
    }
    let whole = finish_naming(nb, k, &split.shape, &mut scratch)?;

    // Pieces that stay clear of the box's boundary are cells.
    let inner = margin * 0.5;
    let pieces = identity_result(&split.shape).per_solid().map_err(kerr)?;
    let mut cells = Vec::new();
    for p in pieces {
        let bb = p.shape.bbox();
        let open = (0..3).any(|a| {
            let (lo, hi) = (bb.min.to_array()[a], bb.max.to_array()[a]);
            lo <= b.min.to_array()[a] + inner || hi >= b.max.to_array()[a] - inner
        });
        if open {
            continue;
        }
        let mut bounding: Vec<u32> = Vec::new();
        for (InputSub { operand, sub }, rel) in &p.history.entries {
            if *operand != 0 || sub.kind != SubKind::Face || !matches!(rel, Relation::Kept(_)) {
                continue;
            }
            for (i, _) in split.history.sources_of(*sub) {
                if i.operand >= 1 && i.sub.kind == SubKind::Face {
                    bounding.push(u32::from(i.operand - 1));
                }
            }
        }
        bounding.sort_unstable();
        bounding.dedup();
        let mut cb = ctx.naming_builder();
        cb.from_history(&[(0, OperandNaming::Named(&whole))], &p.history);
        let naming = finish_naming(cb, k, &p.shape, &mut scratch)?;
        let fingerprint = solid_fingerprint(k, &p.shape)?;
        cells.push(Cell {
            shape: p.shape,
            naming,
            fingerprint,
            tools: bounding,
        });
    }
    cells.sort_by_key(|c| {
        let f = &c.fingerprint;
        [
            q(-f.measure),
            q(f.centroid.x),
            q(f.centroid.y),
            q(f.centroid.z),
        ]
    });
    Ok(cells)
}

/// How a stored cell matched.
#[derive(Clone, Debug, PartialEq)]
pub struct CellMatch {
    /// Index into the enumerated cells.
    pub cell: usize,
    /// §6.3 distance to it.
    pub distance: f64,
    /// `d_best / d_second` (0 with a single cell).
    pub ratio: f64,
}

/// The distance of a current cell `b` from a stored cell `a` (module docs); `None` when the
/// fingerprints are not both cells (class `Other`).
pub fn cell_distance(
    a: &GeomFingerprint,
    b: &GeomFingerprint,
    tol: &amg_core::Tolerance,
) -> Option<f64> {
    if a.class != GeomClass::Other || b.class != GeomClass::Other {
        return None;
    }
    let size = |f: &GeomFingerprint| GeomFingerprint {
        measure: f.measure.max(0.0).cbrt(),
        ..f.clone()
    };
    let d = size(a).distance(&size(b), tol)?;
    let diag = a.bbox.diagonal();
    let s = if diag.is_finite() {
        diag.max(10.0 * tol.linear)
    } else {
        10.0 * tol.linear
    };
    let db = ((a.bbox.min - b.bbox.min).length() + (a.bbox.max - b.bbox.max).length()) / (2.0 * s);
    let d = (d * d + db * db).sqrt();
    d.is_finite().then_some(d)
}

/// Why a stored cell has no match.
#[derive(Clone, Debug, PartialEq)]
pub enum CellMiss {
    /// No current cell is bounded by the stored cell's tools.
    NoCells,
    /// Two cells are about equally near (`ratio > PICK_RATIO`).
    Ambiguous {
        /// The two nearest cells.
        cells: [usize; 2],
    },
}

/// The current cell `r` selects among `cells` (module docs). A reference without tools (none
/// recorded) is matched against every cell.
///
/// # Errors
/// [`CellMiss`].
pub fn match_cell(
    r: &CellRef,
    cells: &[CellRef],
    tol: &amg_core::Tolerance,
) -> Result<CellMatch, CellMiss> {
    let mut d: Vec<(f64, usize)> = cells
        .iter()
        .enumerate()
        .filter(|(_, c)| r.tools.is_empty() || c.tools == r.tools)
        .filter_map(|(i, c)| cell_distance(&r.fingerprint, &c.fingerprint, tol).map(|d| (d, i)))
        .collect();
    d.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
    let Some(&(best, cell)) = d.first() else {
        return Err(CellMiss::NoCells);
    };
    let ratio = match d.get(1) {
        None => 0.0,
        Some(&(second, _)) if second <= 1e-12 => 1.0,
        Some(&(second, _)) => best / second,
    };
    if ratio > thresholds::PICK_RATIO {
        return Err(CellMiss::Ambiguous {
            cells: [cell, d[1].1],
        });
    }
    Ok(CellMatch {
        cell,
        distance: best,
        ratio,
    })
}

/// Every stored cell matched against the current cells' fingerprints (module docs): indices
/// into `cells` without repeats, and the
/// warnings (`LowMargin`, `FarMatch`, two picks on one cell).
///
/// # Errors
/// `InvalidValue { field: "cells" }` for an empty pick, a cell that no longer exists or an
/// ambiguous one, naming the cell by its 1-based position in the pick.
pub fn match_cells(
    refs: &[CellRef],
    cells: &[CellRef],
    tol: &amg_core::Tolerance,
) -> Result<(Vec<usize>, Vec<Diagnostic>), FeatureError> {
    if refs.is_empty() {
        return Err(invalid("cells", "check at least one cell to fill"));
    }
    let mut out: Vec<usize> = Vec::with_capacity(refs.len());
    let mut warnings = Vec::new();
    let warn = |message: String| Diagnostic {
        message,
        cause: None,
        entities: Vec::new(),
    };
    for (n, r) in (1..).zip(refs) {
        let m = match_cell(r, cells, tol).map_err(|e| {
            let c = r.fingerprint.centroid;
            let what = format!(
                "selected cell {n} ({:.3} mm³ at ({:.3}, {:.3}, {:.3}))",
                r.fingerprint.measure, c.x, c.y, c.z
            );
            invalid(
                "cells",
                match e {
                    CellMiss::NoCells => format!(
                        "{what} no longer exists: its tools no longer enclose a region \
                         together; check the cells to fill again"
                    ),
                    CellMiss::Ambiguous { cells } => format!(
                        "{what} matches cells {} and {} equally well; check the cells to fill again",
                        cells[0] + 1,
                        cells[1] + 1
                    ),
                },
            )
        })?;
        if m.ratio > thresholds::QUIET_RATIO {
            warnings.push(warn(format!(
                "Selected cell {n} matched cell {} with a low margin (ratio {:.2}); check the cells.",
                m.cell + 1,
                m.ratio
            )));
        } else if m.distance > thresholds::FAR {
            warnings.push(warn(format!(
                "Selected cell {n} matched cell {} only loosely (distance {:.2}); check the cells.",
                m.cell + 1,
                m.distance
            )));
        }
        if out.contains(&m.cell) {
            warnings.push(warn(format!(
                "Selected cell {n} is the same cell as an earlier one; it is filled once."
            )));
        } else {
            out.push(m.cell);
        }
    }
    Ok((out, warnings))
}

/// Polylines along every edge of `cell` (the dialog's viewport outline).
///
/// # Errors
/// Tessellation errors.
pub fn outline(
    k: &dyn BrepKernel,
    cell: &Shape,
) -> Result<Vec<Vec<amg_core::Point3>>, FeatureError> {
    let q = amg_brep::TessQuality::preview();
    (0..cell.count(SubKind::Edge))
        .map(|e| {
            k.tessellate_edge(cell, amg_brep::EdgeId(e), &q)
                .map_err(kerr)
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use amg_core::{Point3, Tolerance, Vec3};

    fn r(v: f64, c: [f64; 3], half: f64, tools: &[u32]) -> CellRef {
        let c = Point3::new(c[0], c[1], c[2]);
        CellRef {
            fingerprint: GeomFingerprint {
                class: GeomClass::Other,
                measure: v,
                centroid: c,
                axis: None,
                radius: None,
                bbox: Aabb3::new(c - Vec3::splat(half), c + Vec3::splat(half)),
            },
            tools: tools.to_vec(),
        }
    }

    #[test]
    fn a_cell_is_matched_only_among_cells_of_the_same_tools() {
        let tol = Tolerance::default();
        // The common cell of three tools and the two-tool cell at the same centroid.
        let cells = [
            r(5333.0, [0.0; 3], 10.0, &[0, 1]),
            r(4686.0, [0.0; 3], 10.0, &[0, 1, 2]),
            r(160.0, [8.0, 8.0, 0.0], 2.0, &[0, 1, 2]),
        ];
        let stored = r(4000.0, [0.1, 0.0, 0.0], 9.0, &[0, 1, 2]);
        let m = match_cell(&stored, &cells, &tol).unwrap();
        assert_eq!(m.cell, 1);
        assert!(m.distance < thresholds::FAR && m.ratio < thresholds::QUIET_RATIO);
        let (picked, warnings) = match_cells(std::slice::from_ref(&stored), &cells, &tol).unwrap();
        assert_eq!(picked, vec![1]);
        assert!(warnings.is_empty());
        // Without the third tool the region is gone, whatever its fingerprint.
        assert_eq!(
            match_cell(&stored, &cells[..1], &tol),
            Err(CellMiss::NoCells)
        );
        // A reference without tools matches by fingerprint alone: here the two cells at the
        // centroid are too close to tell apart (sizes 15.9 → 16.7 / 17.5: ratio > PICK_RATIO).
        let legacy = CellRef {
            tools: Vec::new(),
            ..stored.clone()
        };
        assert!(matches!(
            match_cell(&legacy, &cells, &tol),
            Err(CellMiss::Ambiguous { cells: [1, 0] })
        ));
        assert_eq!(match_cell(&legacy, &cells[1..], &tol).unwrap().cell, 0);
    }

    #[test]
    fn far_ambiguous_and_repeated_matches() {
        let tol = Tolerance::default();
        // Two mirror cells: a stored cell half way between them is ambiguous.
        let cells = [
            r(100.0, [-10.0, 0.0, 0.0], 2.0, &[0]),
            r(100.0, [10.0, 0.0, 0.0], 2.0, &[0]),
        ];
        let mid = r(100.0, [0.0; 3], 2.0, &[0]);
        assert!(matches!(
            match_cell(&mid, &cells, &tol),
            Err(CellMiss::Ambiguous { .. })
        ));
        let e = match_cells(std::slice::from_ref(&mid), &cells, &tol).unwrap_err();
        assert!(e.to_string().contains("equally well"), "{e}");
        // A single candidate is the match, however far; above FAR with a warning.
        let one = [cells[1].clone()];
        // 10 mm off over a 4·√3 mm diagonal: dc = db ≈ 1.44, d ≈ 2.04 > FAR.
        let far = r(100.0, [0.0, 0.0, 0.0], 2.0, &[0]);
        let (picked, w) = match_cells(std::slice::from_ref(&far), &one, &tol).unwrap();
        assert_eq!(picked, vec![0]);
        assert_eq!(w.len(), 1, "{w:?}");
        assert!(w[0].message.contains("loosely"));
        // 3 mm off: dc = db ≈ 0.43, d ≈ 0.61, quiet.
        let near = r(100.0, [7.0, 0.0, 0.0], 2.0, &[0]);
        let (_, w) = match_cells(std::slice::from_ref(&near), &one, &tol).unwrap();
        assert!(w.is_empty(), "{w:?}");
        // Another tool set: gone.
        let other = r(100.0, [10.0, 0.0, 0.0], 2.0, &[0, 1]);
        let e = match_cells(std::slice::from_ref(&other), &one, &tol).unwrap_err();
        assert!(e.to_string().contains("no longer exists"), "{e}");
        // The same cell picked twice is filled once, with a warning.
        let (picked, w) = match_cells(&[cells[0].clone(), cells[0].clone()], &cells, &tol).unwrap();
        assert_eq!(picked, vec![0]);
        assert_eq!(w.len(), 1);
        // Nothing picked.
        assert!(match_cells(&[], &cells, &tol).is_err());
    }
}
