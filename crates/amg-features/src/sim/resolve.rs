//! Load-case resolution (FEM-13): document targets ([`SimRef`]) → patch targets ([`Target`]).
//!
//! Each reference resolves on its own: B-rep faces, edges and vertices through the DOC-06
//! resolver (`Evaluated::resolve`), mesh face groups by id then fingerprint
//! (`mesh::resolve_group`), whole bodies and points directly. The parts of one item are
//! combined with [`Target::union`]. A reference that does not resolve gives one diagnostic
//! naming the item and why, never a panic; a weak match (fingerprint only, widened, split) gives
//! a warning and is used.

use amg_core::Point3;
use amg_core::Triangle3;
use amg_core::intersect::point_triangle_closest;
use amg_doc::{BodyGeom, BodyId, Design, EntityRef, Evaluated, MatchQuality, TopoKind};
use amg_fem::model::{Load, LoadCase, Target};
use amg_fem::{FemDiagnostic, Severity};

use super::geometry::{PatchKey, StudyGeometry};
use super::{BcDef, LoadCaseDef, SimRef, body_label, codes};
use crate::mesh::resolve_group;

/// A point target must lie within this fraction of the model's bounding-box diagonal of a
/// study body's surface.
const POINT_TOL_REL: f64 = 1e-3;

/// Fills each active item's `Target` from its [`SimRef`]s. Suppressed items are left out, so
/// `constraints[i]` of the result is the `i`-th active constraint of `c` (and likewise for
/// loads). Body loads (gravity, acceleration, rotation) ignore their references, except that a
/// temperature load with references acts on the bodies they name.
///
/// Diagnostics, each with the item label `"<case> / <item>"` as its target:
/// - [`codes::UNRESOLVED_TARGET`] (error), one per reference that no longer resolves (deleted
///   face, missing body, unmatched face group, point off every body);
/// - [`codes::UNSUPPORTED_TARGET`] (error), one per reference that cannot be a target (sketch or
///   construction geometry, a seam edge that borders only one face);
/// - [`codes::TARGET_OUTSIDE_STUDY`] (error), per reference on a body outside `g`;
/// - [`codes::WEAK_TARGET`] (warning), per reference resolved only by geometry or with a
///   resolver warning;
/// - [`codes::EMPTY_TARGET`] (error), per item that needs a region and picked nothing.
pub fn resolve_load_case(
    c: &LoadCaseDef,
    g: &StudyGeometry,
    d: &Design,
    e: &Evaluated,
) -> (LoadCase, Vec<FemDiagnostic>) {
    let mut r = Resolver {
        g,
        d,
        e,
        diags: Vec::new(),
    };
    let mut constraints = Vec::new();
    for bc in c.constraints.iter().filter(|bc| !bc.suppressed) {
        let mut item = bc.item.clone();
        *item.target_mut() = r.item_target(&c.name, bc);
        constraints.push(item);
    }
    let mut loads = Vec::new();
    for bc in c.loads.iter().filter(|bc| !bc.suppressed) {
        let mut item = bc.item.clone();
        if item.needs_target() {
            let t = r.item_target(&c.name, bc);
            if let Some(slot) = item.target_mut() {
                *slot = t;
            }
        } else if let Load::Temperature { bodies, .. } = &mut item
            && !bc.targets.is_empty()
        {
            *bodies = r.item_target(&c.name, bc).bodies();
        }
        loads.push(item);
    }
    (
        LoadCase {
            name: c.name.clone(),
            constraints,
            loads,
        },
        r.diags,
    )
}

struct Resolver<'a> {
    g: &'a StudyGeometry,
    d: &'a Design,
    e: &'a Evaluated,
    diags: Vec<FemDiagnostic>,
}

impl Resolver<'_> {
    fn item_target<T>(&mut self, case: &str, bc: &BcDef<T>) -> Target {
        let label = format!("{case} / {}", bc.name);
        if bc.targets.is_empty() {
            self.push(
                Severity::Error,
                codes::EMPTY_TARGET,
                &label,
                format!("`{label}` has nothing selected"),
            );
            return Target::unresolved();
        }
        let parts: Vec<Target> = bc
            .targets
            .iter()
            .filter_map(|r| self.one(&label, r))
            .collect();
        Target::union(parts)
    }

    fn push(&mut self, severity: Severity, code: &str, label: &str, message: String) {
        self.diags
            .push(FemDiagnostic::new(severity, code, message).with_target(label));
    }

    fn unresolved<T>(&mut self, label: &str, what: String) -> Option<T> {
        self.push(
            Severity::Error,
            codes::UNRESOLVED_TARGET,
            label,
            format!("`{label}`: {what}"),
        );
        None
    }

    fn unsupported<T>(&mut self, label: &str, what: String) -> Option<T> {
        self.push(
            Severity::Error,
            codes::UNSUPPORTED_TARGET,
            label,
            format!("`{label}`: {what}"),
        );
        None
    }

    /// The analysis body of `b`, or a diagnostic.
    fn ix(&mut self, label: &str, b: BodyId) -> Option<amg_fem::BodyIx> {
        if let Some(ix) = self.g.ix_of(b) {
            return Some(ix);
        }
        if self.e.body(b).is_some() {
            self.push(
                Severity::Error,
                codes::TARGET_OUTSIDE_STUDY,
                label,
                format!(
                    "`{label}` acts on {}, which is not in the study",
                    body_label(self.d, b)
                ),
            );
            None
        } else {
            self.unresolved(label, format!("{} no longer exists", body_label(self.d, b)))
        }
    }

    fn one(&mut self, label: &str, r: &SimRef) -> Option<Target> {
        match r {
            SimRef::Body(b) | SimRef::Solid(EntityRef::Body(b)) => {
                let ix = self.ix(label, *b)?;
                Some(Target::Bodies(vec![ix]))
            }
            SimRef::Solid(EntityRef::Topo(t)) => self.topo(label, t),
            SimRef::MeshGroup { body, group } => {
                let ix = self.ix(label, *body)?;
                let Some(BodyGeom::Mesh(m)) = self.e.body(*body).map(|b| &b.geom) else {
                    return self.unresolved(
                        label,
                        format!("{} is not a mesh body any more", body_label(self.d, *body)),
                    );
                };
                let Ok(found) = resolve_group(m, group) else {
                    return self.unresolved(
                        label,
                        format!(
                            "face group {} of {} no longer exists",
                            group.group.0,
                            body_label(self.d, *body)
                        ),
                    );
                };
                if found.quality != MatchQuality::Exact {
                    self.push(
                        Severity::Warning,
                        codes::WEAK_TARGET,
                        label,
                        format!(
                            "`{label}`: face group {} of {} was found by its shape only; check \
                             the selection",
                            group.group.0,
                            body_label(self.d, *body)
                        ),
                    );
                }
                self.patch_face(label, *body, ix, PatchKey::MeshGroup(found.group.0))
            }
            SimRef::Point(p) => self.point(label, *p),
            SimRef::Solid(other) => self.unsupported(
                label,
                format!("{} cannot carry a load or constraint", ref_word(other)),
            ),
        }
    }

    fn topo(&mut self, label: &str, t: &amg_doc::TopoRef) -> Option<Target> {
        let found = match self.e.resolve(t) {
            Ok(f) => f,
            Err(err) => {
                return self.unresolved(
                    label,
                    format!(
                        "{} of {}: {err}",
                        kind_word(t.kind),
                        body_label(self.d, t.body)
                    ),
                );
            }
        };
        let ix = self.ix(label, found.body)?;
        if found.quality != MatchQuality::Exact || found.warning.is_some() {
            let why = found.warning.as_ref().map_or_else(
                || "it was found by its shape only".to_owned(),
                |w| amg_doc::naming::warning_message(w, found.kind),
            );
            self.push(
                Severity::Warning,
                codes::WEAK_TARGET,
                label,
                format!("`{label}`: {why} Check the selection."),
            );
        }
        match found.kind {
            TopoKind::Face => {
                self.patch_face(label, found.body, ix, PatchKey::BrepFace(found.index))
            }
            TopoKind::FaceGroup => {
                self.patch_face(label, found.body, ix, PatchKey::MeshGroup(found.index))
            }
            TopoKind::Edge => self.edge(label, found.body, ix, found.index),
            TopoKind::Vertex => self.vertex(label, found.body, ix, found.index),
        }
    }

    fn patch_face(
        &mut self,
        label: &str,
        b: BodyId,
        ix: amg_fem::BodyIx,
        key: PatchKey,
    ) -> Option<Target> {
        match self.g.patch(b, key) {
            Some(p) => Some(Target::Faces(vec![(ix, p)])),
            None => self.unresolved(
                label,
                format!(
                    "the face is not part of the analysis surface of {}",
                    body_label(self.d, b)
                ),
            ),
        }
    }

    fn brep(&self, b: BodyId) -> Option<&amg_brep::Shape> {
        match &self.e.body(b)?.geom {
            BodyGeom::Solid(s) => s.brep(),
            _ => None,
        }
    }

    fn edge(&mut self, label: &str, b: BodyId, ix: amg_fem::BodyIx, index: u32) -> Option<Target> {
        let Some(shape) = self.brep(b) else {
            return self.unresolved(label, format!("{} has no B-rep", body_label(self.d, b)));
        };
        if index >= shape.count(amg_brep::SubKind::Edge) {
            return self.unresolved(label, "the edge index is out of range".to_owned());
        }
        let mut faces: Vec<u32> = shape
            .edge_faces(amg_brep::EdgeId(index))
            .iter()
            .map(|f| f.0)
            .collect();
        faces.sort_unstable();
        faces.dedup();
        let [fa, fb] = faces[..] else {
            return self.unsupported(
                label,
                format!(
                    "the edge borders {} face(s) of {}; pick an edge between two faces, or the \
                     face",
                    faces.len(),
                    body_label(self.d, b)
                ),
            );
        };
        let (Some(a), Some(bp)) = (
            self.g.patch(b, PatchKey::BrepFace(fa)),
            self.g.patch(b, PatchKey::BrepFace(fb)),
        ) else {
            return self.unresolved(
                label,
                "the edge's faces are not part of the analysis surface".to_owned(),
            );
        };
        Some(Target::Edge { body: ix, a, b: bp })
    }

    fn vertex(
        &mut self,
        label: &str,
        b: BodyId,
        ix: amg_fem::BodyIx,
        index: u32,
    ) -> Option<Target> {
        let Some(shape) = self.brep(b) else {
            return self.unresolved(label, format!("{} has no B-rep", body_label(self.d, b)));
        };
        if index >= shape.count(amg_brep::SubKind::Vertex) {
            return self.unresolved(label, "the vertex index is out of range".to_owned());
        }
        let local = shape.vertex_point(amg_brep::VertexId(index));
        let world = self
            .g
            .placement
            .iter()
            .find(|(id, _)| *id == b)
            .map_or(local, |(_, t)| t.transform_point3(local));
        Some(Target::Vertex {
            body: ix,
            at: world,
        })
    }

    /// The closest point on the nearest study body, if it is within [`POINT_TOL_REL`] of the
    /// model's size.
    fn point(&mut self, label: &str, p: Point3) -> Option<Target> {
        let mut lo = Point3::splat(f64::INFINITY);
        let mut hi = Point3::splat(f64::NEG_INFINITY);
        let mut best: Option<(f64, amg_fem::BodyIx, Point3)> = None;
        for s in &self.g.input.bodies {
            for &q in &s.positions {
                lo = lo.min(q);
                hi = hi.max(q);
            }
            for t in 0..s.tris.len() {
                let [a, b, c] = s.triangle(t);
                let q = point_triangle_closest(p, &Triangle3 { a, b, c });
                let d2 = q.distance_squared(p);
                if best.is_none_or(|(bd, _, _)| d2 < bd) {
                    best = Some((d2, s.body, q));
                }
            }
        }
        let tol = POINT_TOL_REL * (hi - lo).length();
        match best {
            Some((d2, body, q)) if d2.sqrt() <= tol => Some(Target::Vertex { body, at: q }),
            _ => self.unresolved(
                label,
                format!(
                    "the point ({:.3}, {:.3}, {:.3}) is not on a study body",
                    p.x, p.y, p.z
                ),
            ),
        }
    }
}

fn kind_word(k: TopoKind) -> &'static str {
    match k {
        TopoKind::Face => "a face",
        TopoKind::Edge => "an edge",
        TopoKind::Vertex => "a vertex",
        TopoKind::FaceGroup => "a face group",
    }
}

fn ref_word(r: &EntityRef) -> &'static str {
    match r {
        EntityRef::Body(_) | EntityRef::Topo(_) => "this reference",
        EntityRef::SketchCurve { .. } | EntityRef::SketchPoint { .. } => "sketch geometry",
        EntityRef::Profile { .. } => "a sketch profile",
        EntityRef::Construction(_) | EntityRef::Origin(_) => "construction geometry",
        EntityRef::InContext { .. } => "a reference into another component",
    }
}
