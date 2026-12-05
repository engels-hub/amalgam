//! Section statistics of a body on one plane (S18 SCR-17, open question 1): S05
//! `inspect::section::section_mesh` with the plane taken from a planar [`Handle`] or given by a
//! point and a normal.

use std::sync::Arc;

use amg_core::{Dir3, Plane, Point3, Tolerance, Transform, Vec3};
use amg_doc::{BodyGeom, BodyId, Evaluated, GeomClass, TopoKind};
use amg_features::inspect::section::{CapOpts, SectionPlanes, section_mesh, tessellate_solid};
use amg_jobs::{CancelToken, JobCtx, Priority};
use amg_mesh::MeshBody;
use serde::Serialize;

use super::REPORT_SCHEMA;
use crate::ScriptError;
use crate::host::ScriptDoc;
use crate::select::{Handle, SelectView};

/// The plane of a section.
#[derive(Copy, Clone, Debug, PartialEq)]
pub enum SectionPlane {
    /// The plane of a planar face (solids) or face group fitted to a plane (meshes), moved
    /// `offset` mm along the entity's outward normal (negative: into the material of a face of
    /// the sectioned body). Placed at the first placement of the entity's body.
    Face {
        /// A planar face or face group of the current revision.
        face: Handle,
        /// Distance along the outward normal, mm.
        offset: f64,
    },
    /// The world plane through `origin` with `normal` (any length but zero).
    Point {
        /// A point of the plane, world, mm.
        origin: Point3,
        /// The plane normal, world.
        normal: Vec3,
    },
}

/// Section statistics of one body on one plane (S05 `SectionStats`), world space at the body's
/// first placement.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct SectionStatsReport {
    /// [`REPORT_SCHEMA`].
    pub schema: u32,
    /// The sectioned body.
    pub body: BodyId,
    /// The plane's origin, world, mm (the face's centroid moved by the offset).
    pub origin: [f64; 3],
    /// The plane's unit normal, world.
    pub normal: [f64; 3],
    /// Area of the section (the material inside the closed loops), mm².
    pub area_mm2: f64,
    /// Total length of the closed loops, mm.
    pub perimeter_mm: f64,
    /// Number of closed loops (an outer boundary and each hole count one).
    pub loops: u32,
    /// Open section curves (bodies that are not closed: shells, broken meshes); never part of
    /// the area or the perimeter.
    pub open_loops: u32,
}

fn field(msg: impl Into<String>) -> ScriptError {
    ScriptError::Field {
        field: "plane".to_owned(),
        msg: msg.into(),
    }
}

fn body_label(id: BodyId) -> String {
    format!("{}.{}", id.origin.0, id.slot)
}

/// The world transform of a body's first placement.
fn first_placement(eval: &Evaluated, id: BodyId) -> Result<Transform, ScriptError> {
    eval.instances(id)
        .first()
        .map(|i| i.world)
        .ok_or_else(|| ScriptError::NotFound {
            what: "body placement",
            name: body_label(id),
        })
}

/// The world plane of `plane` in `view`.
///
/// # Errors
/// [`ScriptError::StaleEntity`] / [`ScriptError::NotFound`] for the handle;
/// [`ScriptError::Field`] (field `plane`) for an entity that is not a planar face or face
/// group, a zero or non-finite normal, or a non-finite origin or offset.
pub fn section_plane(view: &SelectView<'_>, plane: &SectionPlane) -> Result<Plane, ScriptError> {
    let tol = Tolerance::default();
    let (origin, normal) = match *plane {
        SectionPlane::Point { origin, normal } => {
            if !origin.is_finite() {
                return Err(field("the origin is not finite"));
            }
            (origin, normal)
        }
        SectionPlane::Face { face, offset } => {
            view.check(&face)?;
            if !matches!(face.kind, TopoKind::Face | TopoKind::FaceGroup) {
                return Err(field(format!(
                    "a {} is not a plane; give a planar face or a point and a normal",
                    kind_name(face.kind)
                )));
            }
            if !offset.is_finite() {
                return Err(ScriptError::Field {
                    field: "offset".to_owned(),
                    msg: "not finite".to_owned(),
                });
            }
            let g = view.geometry(&face)?;
            let axis = match (g.class, g.axis) {
                (GeomClass::Plane, Some(a)) => a,
                (c, _) => {
                    return Err(field(format!(
                        "the {} is not planar ({}); give a planar face or a point and a normal",
                        kind_name(face.kind),
                        class_name(c)
                    )));
                }
            };
            // Body frame → world at the face body's first placement (normals by the
            // inverse transpose).
            let world = first_placement(view.evaluated(), face.body)?;
            let n = world.matrix3.inverse().transpose() * axis;
            let n = Dir3::new(n, &tol).ok_or_else(|| field("the face normal is degenerate"))?;
            let o = world.transform_point3(g.centroid) + n.get() * offset;
            (o, n.get())
        }
    };
    let n = Dir3::new(normal, &tol)
        .ok_or_else(|| field("the normal is zero or not finite; give a direction"))?;
    Ok(Plane::from_normal(origin, n))
}

/// Section statistics of `body` on `plane`, in `view` (so a script reuses the revision's
/// tessellation of a solid, kept in the view's [`SelectCache`](crate::select::SelectCache)).
/// Runs on the caller's thread and rayon pool; `ctx` carries cancel and progress.
///
/// Solids are cut on their B-rep tessellation at `section_quality` (S05 INS-11): planar
/// sections are exact up to rounding, curved boundaries are polygons within the export
/// deflection (≤ 0.01 mm). Meshes are cut as they are.
///
/// # Errors
/// As [`section_plane`]; [`ScriptError::NotFound`] for an unknown body, a body without a
/// placement, a solid without geometry (no OCCT backend) and an implicit or form body;
/// [`ScriptError::Inspect`] from the tessellation or the section; [`ScriptError::Cancelled`].
pub fn section_stats_in(
    view: &SelectView<'_>,
    body: BodyId,
    plane: &SectionPlane,
    ctx: &JobCtx,
) -> Result<SectionStatsReport, ScriptError> {
    let plane = section_plane(view, plane)?;
    let eval = view.evaluated();
    let b = eval.body(body).ok_or_else(|| ScriptError::NotFound {
        what: "body",
        name: body_label(body),
    })?;
    let to_world = first_placement(eval, body)?;
    let mesh = match &b.geom {
        BodyGeom::Mesh(m) => MeshBody::from_arc(Arc::clone(m)),
        BodyGeom::Solid(s) => {
            let shape = s.brep().ok_or_else(|| ScriptError::NotFound {
                what: "solid geometry",
                name: body_label(body),
            })?;
            view.cache()
                .tessellation(body, || Ok(tessellate_solid(shape, ctx)?))?
        }
        BodyGeom::Implicit(_) | BodyGeom::Form(_) => {
            return Err(ScriptError::NotFound {
                what: "section of an implicit or form body",
                name: body_label(body),
            });
        }
    };
    let section = section_mesh(
        &mesh,
        &to_world,
        &SectionPlanes(vec![plane]),
        &CapOpts::default(),
        ctx,
    )?;
    let (area, perimeter, loops, open_loops) =
        section.stats.first().map_or((0.0, 0.0, 0, 0), |s| {
            (s.area.get(), s.perimeter.to_mm(), s.loops, s.open_loops)
        });
    Ok(SectionStatsReport {
        schema: REPORT_SCHEMA,
        body,
        origin: plane.origin.to_array(),
        normal: plane.normal.get().to_array(),
        area_mm2: area,
        perimeter_mm: perimeter,
        loops,
        open_loops,
    })
}

/// Section statistics of `body` on `plane` (S05 `section_mesh`): area, perimeter and loop
/// count, world space at the body's first placement. Recomputes first if needed; a face
/// handle must be from the current revision.
///
/// # Errors
/// [`ScriptError::StaleEntity`] for a handle of an older revision; otherwise as
/// [`section_stats_in`].
pub fn section_stats(
    doc: &mut ScriptDoc,
    body: BodyId,
    plane: &SectionPlane,
    cancel: &CancelToken,
) -> Result<SectionStatsReport, ScriptError> {
    let eval = doc.evaluated(cancel)?;
    let revision = doc.document().history().revision();
    let view = SelectView::new(&eval, amg_doc::naming::default_kernel(), revision);
    let jobs = Arc::clone(doc.jobs());
    jobs.install(Priority::Interactive, || {
        let ctx = JobCtx::with_token(cancel.clone());
        section_stats_in(&view, body, plane, &ctx)
    })
}

fn kind_name(k: TopoKind) -> &'static str {
    match k {
        TopoKind::Face => "face",
        TopoKind::Edge => "edge",
        TopoKind::Vertex => "vertex",
        TopoKind::FaceGroup => "face group",
    }
}

fn class_name(c: GeomClass) -> &'static str {
    match c {
        GeomClass::Plane => "plane",
        GeomClass::Cylinder => "cylinder",
        GeomClass::Cone => "cone",
        GeomClass::Sphere => "sphere",
        GeomClass::Torus => "torus",
        GeomClass::BSpline => "B-spline",
        GeomClass::Line => "line",
        GeomClass::Circle => "circle",
        GeomClass::Ellipse => "ellipse",
        GeomClass::Curve => "curve",
        GeomClass::Point => "point",
        GeomClass::Other => "no fitted primitive",
    }
}

#[cfg(test)]
#[allow(clippy::float_cmp, reason = "exact unit normals and empty sections")]
mod tests {
    use super::*;
    use amg_doc::{ComponentId, EvalBody, FeatureId, Revision};
    use amg_mesh::IndexedMesh;

    const B: BodyId = BodyId {
        origin: FeatureId(5),
        slot: 0,
    };

    /// A mesh box `[0, 40] × [0, 30] × [0, 10]` in the root component (the default
    /// placements' root, component 0).
    fn mesh_box() -> Evaluated {
        let t = amg_testkit::shapes::cube(Point3::ZERO, 1.0);
        let positions = t
            .positions
            .iter()
            .map(|p| *p * Vec3::new(40.0, 30.0, 10.0))
            .collect();
        let m = IndexedMesh::new(positions, t.triangles).unwrap();
        let mut eval = Evaluated::new(Revision(2));
        eval.set_body(
            B,
            Arc::new(EvalBody {
                component: ComponentId(0),
                geom: BodyGeom::Mesh(Arc::new(m)),
                naming: None,
            }),
        );
        eval
    }

    fn view(e: &Evaluated) -> SelectView<'_> {
        SelectView::new(e, amg_doc::naming::default_kernel(), e.revision)
    }

    #[test]
    fn point_and_normal_planes() {
        let e = mesh_box();
        let v = view(&e);
        let ctx = JobCtx::with_token(CancelToken::new());
        let mid = SectionPlane::Point {
            origin: Point3::new(1.0, 2.0, 5.0),
            normal: Vec3::new(0.0, 0.0, -3.0),
        };
        let r = section_stats_in(&v, B, &mid, &ctx).unwrap();
        assert!((r.area_mm2 - 1200.0).abs() <= 1e-9 * 1200.0);
        assert!((r.perimeter_mm - 140.0).abs() <= 1e-9 * 140.0);
        assert_eq!((r.loops, r.open_loops), (1, 0));
        assert_eq!(r.normal, [0.0, 0.0, -1.0]);
        // A plane that misses the body has an empty section.
        let miss = SectionPlane::Point {
            origin: Point3::new(0.0, 0.0, 50.0),
            normal: Vec3::Z,
        };
        let r = section_stats_in(&v, B, &miss, &ctx).unwrap();
        assert_eq!((r.area_mm2, r.perimeter_mm, r.loops), (0.0, 0.0, 0));
    }

    #[test]
    fn bad_planes_are_field_errors() {
        let e = mesh_box();
        let v = view(&e);
        let ctx = JobCtx::with_token(CancelToken::new());
        for (origin, normal) in [
            (Point3::ZERO, Vec3::ZERO),
            (Point3::ZERO, Vec3::new(f64::NAN, 0.0, 1.0)),
            (Point3::new(f64::INFINITY, 0.0, 0.0), Vec3::Z),
        ] {
            let r = section_stats_in(&v, B, &SectionPlane::Point { origin, normal }, &ctx);
            assert!(
                matches!(&r, Err(ScriptError::Field { field, .. }) if field == "plane"),
                "{r:?}"
            );
        }
        let other = BodyId {
            origin: FeatureId(9),
            slot: 0,
        };
        let p = SectionPlane::Point {
            origin: Point3::ZERO,
            normal: Vec3::Z,
        };
        assert!(matches!(
            section_stats_in(&v, other, &p, &ctx),
            Err(ScriptError::NotFound { what: "body", .. })
        ));
    }
}
