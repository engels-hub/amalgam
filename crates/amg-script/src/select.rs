//! Selectors: picking faces, edges, vertices and mesh face groups from a script (S18 SCR-09,
//! scripting note §6).
//!
//! A [`Selection`] is a list of [`Handle`]s `(body, kind, index)` of one evaluated revision.
//! [`entities`] lists every entity of a body; [`filter`], [`order`], [`nearest`] and
//! [`children`] narrow, sort and walk a selection; [`to_entity_ref`] turns a handle into the
//! persistent [`EntityRef`] a feature stores (naming note §10 `topo_ref_at`). Every call checks
//! that its handles come from the view's revision and fails with
//! [`ScriptError::StaleEntity`] otherwise: a handle does not survive an edit, the reference a
//! feature stores does.
//!
//! **Determinism.** Every order is a total order on integer keys: the measured value
//! quantised like naming keys (`round(x / 1e-6)`, naming note §4.3), then `(body, index)`.
//! Ties are therefore broken by index, and the result does not depend on the thread count or
//! on the order entities were computed in.
//!
//! **Cost.** Class, axis and radius come from the surface and curve of each entity (no
//! integration). Area, length, centroid and box come from `BrepKernel::sub_geom`: per entity
//! for small selections, one `sub_geom_all` for a whole body. Both are cached in a
//! [`SelectCache`], which a caller keeps for as long as the revision stays the same.

use std::collections::{BTreeSet, HashMap};
use std::sync::{Arc, Mutex, OnceLock, PoisonError};

use amg_brep::geom::{Curve3, Surface};
use amg_brep::{BrepKernel, EdgeId, FaceId, SubKind, SubShape, VertexId};
use amg_core::geom::Triangle3;
use amg_core::geom::intersect::point_triangle_closest;
use amg_core::{Aabb3, Point3, Vec3};
use amg_doc::{
    BodyGeom, BodyId, EntityRef, Evaluated, FeatureId, GeomClass, GeomFingerprint, NameSeg,
    Revision, TopoKind, TopoName,
};

use crate::ScriptError;

/// One entity of one evaluated revision: sub-shape `index` (`amg-brep` in-shape index) of a
/// solid, or face group `index` (`FaceGroupId`) of a mesh.
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct Handle {
    /// The body.
    pub body: BodyId,
    /// Face, edge, vertex or mesh face group.
    pub kind: TopoKind,
    /// Index in the body's index space of `kind`.
    pub index: u32,
    /// The revision the handle was selected at.
    pub revision: Revision,
}

/// An ordered list of handles (the result of every selector).
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Selection(pub Vec<Handle>);

impl Selection {
    /// Number of handles.
    pub fn len(&self) -> usize {
        self.0.len()
    }

    /// True if there are none.
    pub fn is_empty(&self) -> bool {
        self.0.is_empty()
    }

    /// The handles in order.
    pub fn iter(&self) -> std::slice::Iter<'_, Handle> {
        self.0.iter()
    }

    /// The first handle.
    pub fn first(&self) -> Option<Handle> {
        self.0.first().copied()
    }
}

impl<'a> IntoIterator for &'a Selection {
    type Item = &'a Handle;
    type IntoIter = std::slice::Iter<'a, Handle>;
    fn into_iter(self) -> Self::IntoIter {
        self.0.iter()
    }
}

/// Default angle tolerance of [`Filter::Parallel`] / [`Filter::Perpendicular`] (rad).
pub const ANGLE_TOL: f64 = 1e-6;

/// A predicate on entities.
#[derive(Clone, Debug)]
pub enum Filter {
    /// Surface or curve class (`Plane`, `Cylinder`, ..., `Line`, `Circle`, ...).
    Class(GeomClass),
    /// Planar faces (and planar mesh face groups) whose outward normal is within `tol_rad` of
    /// `dir`.
    Normal {
        /// Direction (need not be unit).
        dir: Vec3,
        /// Angle tolerance, rad.
        tol_rad: f64,
    },
    /// Entities whose axis is parallel to `dir` (either sense): line edges (direction; other
    /// edges never match, as in CadQuery's `|Z`), planar faces and face groups (normal),
    /// cylinder, cone and torus faces (axis).
    Parallel {
        /// Direction.
        dir: Vec3,
        /// Angle tolerance, rad.
        tol_rad: f64,
    },
    /// Entities whose axis (as for `Parallel`) is perpendicular to `dir`.
    Perpendicular {
        /// Direction.
        dir: Vec3,
        /// Angle tolerance, rad.
        tol_rad: f64,
    },
    /// Circles, cylinders, spheres (radius), cones (reference radius), tori (minor radius)
    /// with `|radius - r| <= tol`.
    Radius {
        /// Radius, mm.
        r: f64,
        /// Tolerance, mm.
        tol: f64,
    },
    /// Entities within `tol` of `p` (distance from the point to the entity).
    At {
        /// The point, mm.
        p: Point3,
        /// Tolerance, mm.
        tol: f64,
    },
    /// Entities created by `feature` (optionally with this role tag): faces whose name starts
    /// with `Gen { feature, role }` or carries `Inst { feature }` (pattern copies); edges and
    /// vertices whose adjacent faces all are (naming note §3.1, §4.3).
    CreatedBy {
        /// The feature.
        feature: FeatureId,
        /// Role tag (`"Blend"`, `"Lateral"`, ...), or any.
        role: Option<String>,
    },
    /// Entities that touch `of` (same body, not `of` itself): faces sharing an edge with a
    /// face, edges sharing a vertex with an edge, and between kinds the incident entities
    /// (edges of a face, faces of an edge, ...).
    Adjacent(Handle),
}

/// A sort order. Ties are broken by `(body, index)`.
#[derive(Copy, Clone, Debug)]
pub enum Order {
    /// Largest measure (area of faces, length of edges) first.
    Largest,
    /// Smallest measure first.
    Smallest,
    /// Nearest to the point first (distance from the point to the entity).
    Nearest(Point3),
    /// Ascending centroid coordinate `0..3` (x, y, z).
    Axis(usize),
    /// Ascending measure (as `Smallest`; `sort("area")` / `sort("length")`).
    Size,
}

// ---- the cache ---------------------------------------------------------------------------------

/// Class, axis and radius of one entity (no integration).
#[derive(Copy, Clone, Debug)]
struct Light {
    class: GeomClass,
    axis: Option<Vec3>,
    radius: Option<f64>,
}

/// Geometry of one body, filled lazily.
#[derive(Default)]
struct BodyGeo {
    /// Faces, edges, vertices (solids) by kind slot.
    light: [OnceLock<Arc<Vec<Light>>>; 3],
    /// Every fingerprint of every kind (one `sub_geom_all`).
    all: OnceLock<Option<Arc<[Vec<GeomFingerprint>; 3]>>>,
    /// Single fingerprints computed one by one.
    some: Mutex<HashMap<(TopoKind, u32), GeomFingerprint>>,
    /// Bounding boxes of every face, edge, vertex (solids; no mass properties), for `nearest`.
    boxes: [OnceLock<Arc<Vec<Aabb3>>>; 3],
    /// Mesh face groups: `(group id, fingerprint)` in id order.
    groups: OnceLock<Arc<Vec<(u32, GeomFingerprint)>>>,
    /// The section tessellation of a solid (SCR-17 `ops::section_stats`), body frame.
    tess: Mutex<Option<amg_mesh::MeshBody>>,
}

/// Geometry computed by selectors at one revision, reusable by later views of the same
/// [`Evaluated`] (the Python layer keeps one per document revision).
#[derive(Default)]
pub struct SelectCache {
    bodies: Mutex<HashMap<BodyId, Arc<BodyGeo>>>,
}

impl std::fmt::Debug for SelectCache {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("SelectCache").finish_non_exhaustive()
    }
}

impl SelectCache {
    /// An empty cache.
    pub fn new() -> SelectCache {
        SelectCache::default()
    }

    /// The section tessellation of solid `id` at this revision, computed by `make` on first
    /// use (SCR-17 `ops::section_stats`: a script cutting one body by many planes tessellates
    /// it once). Concurrent first calls for one body wait for one computation; a failed
    /// `make` is not cached.
    ///
    /// # Errors
    /// What `make` returns.
    pub fn tessellation(
        &self,
        id: BodyId,
        make: impl FnOnce() -> Result<amg_mesh::MeshBody, ScriptError>,
    ) -> Result<amg_mesh::MeshBody, ScriptError> {
        let geo = self.body(id);
        let mut slot = geo.tess.lock().unwrap_or_else(PoisonError::into_inner);
        if let Some(m) = &*slot {
            return Ok(m.clone());
        }
        let m = make()?;
        *slot = Some(m.clone());
        Ok(m)
    }

    fn body(&self, id: BodyId) -> Arc<BodyGeo> {
        Arc::clone(
            self.bodies
                .lock()
                .unwrap_or_else(PoisonError::into_inner)
                .entry(id)
                .or_default(),
        )
    }
}

/// Above this many entities of a body, fingerprints are computed for the whole body at once.
const BULK: usize = 32;

/// Evaluated state plus kernel at one revision: what every selector reads.
pub struct SelectView<'a> {
    eval: &'a Evaluated,
    kernel: &'a dyn BrepKernel,
    revision: Revision,
    cache: Arc<SelectCache>,
}

impl std::fmt::Debug for SelectView<'_> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("SelectView")
            .field("revision", &self.revision)
            .finish_non_exhaustive()
    }
}

impl<'a> SelectView<'a> {
    /// A view of `eval` with geometry from `kernel` and an empty cache. `revision` is the
    /// document's `History::revision` that `eval` is the evaluated state of: handles carry it,
    /// and it moves on every edit, undo and redo (unlike `Evaluated::revision`, the design
    /// revision, which goes back on undo).
    pub fn new(
        eval: &'a Evaluated,
        kernel: &'a dyn BrepKernel,
        revision: Revision,
    ) -> SelectView<'a> {
        SelectView::with_cache(eval, kernel, revision, Arc::new(SelectCache::new()))
    }

    /// A view reusing `cache`, which must come from a view of the same `eval` and `revision`.
    pub fn with_cache(
        eval: &'a Evaluated,
        kernel: &'a dyn BrepKernel,
        revision: Revision,
        cache: Arc<SelectCache>,
    ) -> SelectView<'a> {
        SelectView {
            eval,
            kernel,
            revision,
            cache,
        }
    }

    /// The view's cache, to pass to the next view of the same revision.
    pub fn cache(&self) -> &Arc<SelectCache> {
        &self.cache
    }

    /// The revision handles of this view carry.
    pub fn revision(&self) -> Revision {
        self.revision
    }

    /// The evaluated state.
    pub fn evaluated(&self) -> &'a Evaluated {
        self.eval
    }

    /// The kernel.
    pub fn kernel(&self) -> &'a dyn BrepKernel {
        self.kernel
    }

    /// [`ScriptError::StaleEntity`] if `h` is from another revision; [`ScriptError::NotFound`]
    /// if its entity does not exist in this view.
    ///
    /// # Errors
    /// As described.
    pub fn check(&self, h: &Handle) -> Result<(), ScriptError> {
        if h.revision != self.revision() {
            return Err(ScriptError::StaleEntity {
                held: h.revision,
                now: self.revision(),
            });
        }
        let exists = match (self.geom(h.body)?, h.kind) {
            (BodyGeom::Solid(_), TopoKind::FaceGroup) => false,
            (BodyGeom::Solid(s), k) => {
                let s = brep(s, h.body)?;
                h.index < s.count(sub_kind(k))
            }
            (BodyGeom::Mesh(m), TopoKind::FaceGroup) => m.groups.ids().any(|g| g.0 == h.index),
            _ => false,
        };
        if exists {
            Ok(())
        } else {
            Err(not_found("entity", format!("{:?} {}", h.kind, h.index)))
        }
    }

    /// Fingerprint of an entity: class, area or length, centroid, axis, radius and box.
    ///
    /// # Errors
    /// Stale or missing handle; a kernel failure ([`ScriptError::NotFound`] naming it).
    pub fn geometry(&self, h: &Handle) -> Result<GeomFingerprint, ScriptError> {
        self.check(h)?;
        let mut v = self.fingerprints(h.body, h.kind, &[h.index])?;
        v.pop()
            .ok_or_else(|| not_found("geometry of", format!("{:?} {}", h.kind, h.index)))
    }

    /// Distance in mm from `p` to an entity (0 on it).
    ///
    /// # Errors
    /// Stale or missing handle; a kernel failure.
    pub fn distance(&self, h: &Handle, p: Point3) -> Result<f64, ScriptError> {
        self.check(h)?;
        self.distance_unchecked(h.body, h.kind, h.index, p)
    }

    /// The persistent name of an entity, if the body has naming.
    pub fn name(&self, h: &Handle) -> Option<&'a TopoName> {
        self.eval
            .body(h.body)?
            .naming
            .as_deref()?
            .name_of(h.kind, h.index)
    }

    // ---- internals ----------------------------------------------------------------------

    fn geom(&self, body: BodyId) -> Result<&'a BodyGeom, ScriptError> {
        self.eval
            .body(body)
            .map(|b| &b.geom)
            .ok_or_else(|| body_not_found(body))
    }

    fn light(&self, body: BodyId, kind: TopoKind) -> Result<Arc<Vec<Light>>, ScriptError> {
        match (self.geom(body)?, kind) {
            (BodyGeom::Mesh(_), TopoKind::FaceGroup) => {
                let groups = self.groups(body)?;
                Ok(Arc::new(
                    groups
                        .iter()
                        .map(|(_, fp)| Light {
                            class: fp.class,
                            axis: fp.axis,
                            radius: fp.radius,
                        })
                        .collect(),
                ))
            }
            (BodyGeom::Solid(s), k) if k != TopoKind::FaceGroup => {
                let s = brep(s, body)?;
                let geo = self.cache.body(body);
                let slot = slot(k);
                Ok(Arc::clone(
                    geo.light[slot].get_or_init(|| Arc::new(light_of(s, sub_kind(k)))),
                ))
            }
            (g, k) => Err(wrong_kind(g, k)),
        }
    }

    fn groups(&self, body: BodyId) -> Result<Arc<Vec<(u32, GeomFingerprint)>>, ScriptError> {
        let BodyGeom::Mesh(m) = self.geom(body)? else {
            return Err(wrong_kind(self.geom(body)?, TopoKind::FaceGroup));
        };
        let geo = self.cache.body(body);
        Ok(Arc::clone(geo.groups.get_or_init(|| {
            Arc::new(
                m.groups
                    .ids()
                    .filter_map(|g| {
                        let fp = m.groups.fingerprint(m, g)?;
                        Some((g.0, GeomFingerprint::from_group(&fp)))
                    })
                    .collect(),
            )
        })))
    }

    /// Position of face group `id` in [`SelectView::groups`] order.
    fn group_pos(groups: &[(u32, GeomFingerprint)], id: u32) -> Option<usize> {
        groups.binary_search_by_key(&id, |(g, _)| *g).ok()
    }

    /// Fingerprints of `indices` (in that order).
    fn fingerprints(
        &self,
        body: BodyId,
        kind: TopoKind,
        indices: &[u32],
    ) -> Result<Vec<GeomFingerprint>, ScriptError> {
        match (self.geom(body)?, kind) {
            (BodyGeom::Mesh(_), TopoKind::FaceGroup) => {
                let groups = self.groups(body)?;
                indices
                    .iter()
                    .map(|&i| {
                        Self::group_pos(&groups, i)
                            .map(|p| groups[p].1.clone())
                            .ok_or_else(|| not_found("face group", i.to_string()))
                    })
                    .collect()
            }
            (BodyGeom::Solid(s), k) if k != TopoKind::FaceGroup => {
                let s = brep(s, body)?;
                let geo = self.cache.body(body);
                let sk = sub_kind(k);
                let count = s.count(sk) as usize;
                let bulk = indices.len() > BULK && indices.len() * 8 > count;
                if bulk || geo.all.get().is_some_and(Option::is_some) {
                    let all = geo.all.get_or_init(|| {
                        let raw = self.kernel.sub_geom_all(s).ok()?;
                        Some(Arc::new(raw.map(|v| {
                            v.iter()
                                .zip(0u32..)
                                .map(|(g, _)| GeomFingerprint::from_sub_geom(g, None))
                                .collect::<Vec<_>>()
                        })))
                    });
                    if let Some(all) = all {
                        let light = self.light(body, k)?;
                        return indices
                            .iter()
                            .map(|&i| {
                                let mut fp = all[slot(k)]
                                    .get(i as usize)
                                    .cloned()
                                    .ok_or_else(|| not_found("entity", i.to_string()))?;
                                fp.radius = light[i as usize].radius;
                                Ok(fp)
                            })
                            .collect();
                    }
                }
                let light = self.light(body, k)?;
                let mut some = geo.some.lock().unwrap_or_else(PoisonError::into_inner);
                indices
                    .iter()
                    .map(|&i| {
                        if let Some(fp) = some.get(&(k, i)) {
                            return Ok(fp.clone());
                        }
                        let g = self
                            .kernel
                            .sub_geom(s, SubShape { kind: sk, index: i })
                            .map_err(|e| not_found("geometry of entity", format!("{i}: {e}")))?;
                        let fp = GeomFingerprint::from_sub_geom(&g, light[i as usize].radius);
                        some.insert((k, i), fp.clone());
                        Ok(fp)
                    })
                    .collect()
            }
            (g, k) => Err(wrong_kind(g, k)),
        }
    }

    fn distance_unchecked(
        &self,
        body: BodyId,
        kind: TopoKind,
        index: u32,
        p: Point3,
    ) -> Result<f64, ScriptError> {
        match (self.geom(body)?, kind) {
            (BodyGeom::Mesh(m), TopoKind::FaceGroup) => Ok(m
                .groups
                .faces_of(amg_mesh::FaceGroupId(index))
                .map(|f| {
                    let [a, b, c] = m.triangle(f);
                    (point_triangle_closest(p, &Triangle3 { a, b, c }) - p).length()
                })
                .fold(f64::INFINITY, f64::min)),
            (BodyGeom::Solid(s), k) if k != TopoKind::FaceGroup => {
                let s = brep(s, body)?;
                let sub = s
                    .sub_shape(SubShape {
                        kind: sub_kind(k),
                        index,
                    })
                    .map_err(|e| not_found("entity", format!("{index}: {e}")))?;
                self.kernel
                    .closest_point(&sub, p)
                    .map(|d| d.distance)
                    .map_err(|e| not_found("distance to entity", format!("{index}: {e}")))
            }
            (g, k) => Err(wrong_kind(g, k)),
        }
    }

    /// Checks every handle of `s` (revision first, then existence of the body).
    fn check_all(&self, s: &Selection) -> Result<(), ScriptError> {
        for h in s {
            if h.revision != self.revision() {
                return Err(ScriptError::StaleEntity {
                    held: h.revision,
                    now: self.revision(),
                });
            }
        }
        for h in s {
            self.check(h)?;
        }
        Ok(())
    }

    /// Fingerprints of the handles of `s`, grouped per (body, kind), in `s` order.
    /// Bounding boxes of `indices` of `kind` of `body`: from fingerprints already computed,
    /// else from `Shape::bbox` of the sub-shape (no mass properties), every box of the kind at
    /// once (rayon) when `indices` is a large part of it.
    fn boxes(
        &self,
        body: BodyId,
        kind: TopoKind,
        indices: &[u32],
    ) -> Result<Vec<Aabb3>, ScriptError> {
        let (BodyGeom::Solid(s), k) = (self.geom(body)?, kind) else {
            return Ok(self
                .fingerprints(body, kind, indices)?
                .into_iter()
                .map(|fp| fp.bbox)
                .collect());
        };
        if k == TopoKind::FaceGroup {
            return Err(wrong_kind(self.geom(body)?, k));
        }
        let s = brep(s, body)?;
        let geo = self.cache.body(body);
        if let Some(Some(all)) = geo.all.get() {
            return indices
                .iter()
                .map(|&i| {
                    all[slot(k)]
                        .get(i as usize)
                        .map(|fp| fp.bbox)
                        .ok_or_else(|| not_found("entity", i.to_string()))
                })
                .collect();
        }
        let sk = sub_kind(k);
        let count = s.count(sk);
        let one = |i: u32| -> Result<Aabb3, ScriptError> {
            if i >= count {
                return Err(not_found("entity", i.to_string()));
            }
            if k == TopoKind::Vertex {
                let p = s.vertex_point(VertexId(i));
                return Ok(Aabb3 { min: p, max: p });
            }
            s.sub_shape(SubShape { kind: sk, index: i })
                .map(|sub| sub.bbox())
                .map_err(|e| not_found("geometry of entity", format!("{i}: {e}")))
        };
        let bulk = indices.len() > BULK && indices.len() * 8 > count as usize;
        if bulk || geo.boxes[slot(k)].get().is_some() {
            if geo.boxes[slot(k)].get().is_none() {
                use rayon::prelude::*;
                let all = (0..count)
                    .into_par_iter()
                    .with_min_len(16)
                    .map(one)
                    .collect::<Result<Vec<_>, _>>()?;
                let _ = geo.boxes[slot(k)].set(Arc::new(all));
            }
            if let Some(all) = geo.boxes[slot(k)].get() {
                return indices
                    .iter()
                    .map(|&i| {
                        all.get(i as usize)
                            .copied()
                            .ok_or_else(|| not_found("entity", i.to_string()))
                    })
                    .collect();
            }
        }
        let some = geo.some.lock().unwrap_or_else(PoisonError::into_inner);
        indices
            .iter()
            .map(|&i| match some.get(&(k, i)) {
                Some(fp) => Ok(fp.bbox),
                None => one(i),
            })
            .collect()
    }

    /// [`SelectView::boxes`] of every handle of `s`, in `s` order.
    fn boxes_of(&self, s: &Selection) -> Result<Vec<Aabb3>, ScriptError> {
        let mut groups: HashMap<(BodyId, TopoKind), Vec<usize>> = HashMap::new();
        for (i, h) in s.iter().enumerate() {
            groups.entry((h.body, h.kind)).or_default().push(i);
        }
        let mut out = vec![Aabb3::EMPTY; s.len()];
        for ((body, kind), at) in groups {
            let idx: Vec<u32> = at.iter().map(|&i| s.0[i].index).collect();
            for (i, b) in at.into_iter().zip(self.boxes(body, kind, &idx)?) {
                out[i] = b;
            }
        }
        Ok(out)
    }

    fn fingerprints_of(&self, s: &Selection) -> Result<Vec<GeomFingerprint>, ScriptError> {
        let mut groups: HashMap<(BodyId, TopoKind), Vec<usize>> = HashMap::new();
        for (i, h) in s.iter().enumerate() {
            groups.entry((h.body, h.kind)).or_default().push(i);
        }
        let mut out: Vec<Option<GeomFingerprint>> = vec![None; s.len()];
        for ((body, kind), at) in groups {
            let idx: Vec<u32> = at.iter().map(|&i| s.0[i].index).collect();
            for (i, fp) in at.into_iter().zip(self.fingerprints(body, kind, &idx)?) {
                out[i] = Some(fp);
            }
        }
        Ok(out.into_iter().flatten().collect())
    }

    /// Light geometry of one handle.
    fn light_of(&self, h: &Handle) -> Result<Light, ScriptError> {
        let light = self.light(h.body, h.kind)?;
        let pos = match self.geom(h.body)? {
            BodyGeom::Mesh(_) => Self::group_pos(&self.groups(h.body)?, h.index),
            _ => Some(h.index as usize),
        };
        pos.and_then(|p| light.get(p).copied())
            .ok_or_else(|| not_found("entity", format!("{:?} {}", h.kind, h.index)))
    }
}

// ---- helpers -----------------------------------------------------------------------------------

fn not_found(what: &'static str, name: String) -> ScriptError {
    ScriptError::NotFound { what, name }
}

fn body_not_found(b: BodyId) -> ScriptError {
    not_found("body", format!("{}.{}", b.origin.0, b.slot))
}

fn wrong_kind(g: &BodyGeom, k: TopoKind) -> ScriptError {
    let body = match g {
        BodyGeom::Solid(_) => "a solid body",
        BodyGeom::Mesh(_) => "a mesh body",
        BodyGeom::Implicit(_) => "an implicit body",
        BodyGeom::Form(_) => "a form body",
    };
    let has = match g {
        BodyGeom::Solid(_) => "faces, edges and vertices",
        BodyGeom::Mesh(_) => "face groups only",
        BodyGeom::Implicit(_) | BodyGeom::Form(_) => "no selectable sub-entities",
    };
    ScriptError::Field {
        field: "kind".to_owned(),
        msg: format!("{body} has {has}, not {k:?}"),
    }
}

fn brep(s: &amg_doc::stub::Shape, body: BodyId) -> Result<&amg_brep::Shape, ScriptError> {
    s.brep().ok_or_else(|| {
        not_found(
            "B-rep of body (placeholder solid)",
            format!("{}.{}", body.origin.0, body.slot),
        )
    })
}

fn sub_kind(k: TopoKind) -> SubKind {
    match k {
        TopoKind::Edge => SubKind::Edge,
        TopoKind::Vertex => SubKind::Vertex,
        TopoKind::Face | TopoKind::FaceGroup => SubKind::Face,
    }
}

fn slot(k: TopoKind) -> usize {
    match k {
        TopoKind::Face | TopoKind::FaceGroup => 0,
        TopoKind::Edge => 1,
        TopoKind::Vertex => 2,
    }
}

/// Class, axis and radius of every sub-shape of kind `k`, from surfaces and curves.
fn light_of(s: &amg_brep::Shape, k: SubKind) -> Vec<Light> {
    let n = s.count(k);
    match k {
        SubKind::Face => (0..n)
            .map(|i| {
                let f = FaceId(i);
                let surface = s.surface(f);
                let class = surface.class().into();
                let (axis, radius) = match surface {
                    Surface::Plane(p) => {
                        let n = p.normal.get();
                        (Some(if s.face_reversed(f) { -n } else { n }), None)
                    }
                    Surface::Cylinder { frame, radius } => (Some(frame.normal.get()), Some(radius)),
                    Surface::Cone {
                        frame, ref_radius, ..
                    } => (Some(frame.normal.get()), Some(ref_radius)),
                    Surface::Sphere { radius, .. } => (None, Some(radius)),
                    Surface::Torus { frame, minor, .. } => (Some(frame.normal.get()), Some(minor)),
                    _ => (None, None),
                };
                Light {
                    class,
                    axis,
                    radius,
                }
            })
            .collect(),
        SubKind::Edge => (0..n)
            .map(|i| match s.curve(EdgeId(i)) {
                Some((Curve3::Line { dir, .. }, _, _)) => Light {
                    class: GeomClass::Line,
                    axis: Some(dir.get()),
                    radius: None,
                },
                Some((Curve3::Circle { frame, radius }, _, _)) => Light {
                    class: GeomClass::Circle,
                    axis: Some(frame.normal.get()),
                    radius: Some(radius),
                },
                Some((Curve3::Ellipse { frame, .. }, _, _)) => Light {
                    class: GeomClass::Ellipse,
                    axis: Some(frame.normal.get()),
                    radius: None,
                },
                _ => Light {
                    class: GeomClass::Curve,
                    axis: None,
                    radius: None,
                },
            })
            .collect(),
        SubKind::Vertex => vec![
            Light {
                class: GeomClass::Point,
                axis: None,
                radius: None,
            };
            n as usize
        ],
    }
}

/// `round(x / 1e-6)`, the quantisation of naming sort keys (note §4.3).
fn q(x: f64) -> i64 {
    #[allow(
        clippy::cast_possible_truncation,
        reason = "saturating float-to-int cast of a quantised key"
    )]
    let i = (x / GeomFingerprint::QUANTUM).round() as i64;
    i
}

/// Angle between two directions (0..π), or `None` for a zero vector.
fn angle(a: Vec3, b: Vec3) -> Option<f64> {
    let (a, b) = (a.try_normalize()?, b.try_normalize()?);
    Some(a.dot(b).clamp(-1.0, 1.0).acos())
}

/// Lower bound of the distance from `p` to the box.
/// Distance from `p` to box `b`: a lower bound of the distance to what it bounds. 0 for an
/// empty or non-finite box (no pruning).
fn box_distance(b: &Aabb3, p: Point3) -> f64 {
    if !(b.min.cmple(b.max).all() && b.min.is_finite() && b.max.is_finite()) {
        return 0.0;
    }
    let c = p.clamp(b.min, b.max);
    (c - p).length()
}

/// True if `name` is created by `feature` (see [`Filter::CreatedBy`]).
fn created_by(name: &TopoName, feature: FeatureId, role: Option<&str>) -> bool {
    let copy = name
        .segments()
        .iter()
        .any(|s| matches!(s, NameSeg::Inst { feature: f, .. } if *f == feature));
    match name.segments().first() {
        Some(NameSeg::Gen {
            feature: f,
            role: r,
            ..
        }) => (*f == feature || copy) && role.is_none_or(|t| r.tag == t),
        Some(NameSeg::Bound { faces, .. }) => {
            !faces.is_empty() && faces.iter().all(|n| created_by(n, feature, role))
        }
        _ => false,
    }
}

// ---- topology ----------------------------------------------------------------------------------

/// Entities of kind `to` incident to entity `(from, index)` of a solid (deduplicated, sorted).
fn incident(s: &amg_brep::Shape, from: TopoKind, index: u32, to: TopoKind) -> BTreeSet<u32> {
    let mut out = BTreeSet::new();
    let edges_of = |from: TopoKind, i: u32| -> Vec<u32> {
        match from {
            TopoKind::Face | TopoKind::FaceGroup => {
                s.face_edges(FaceId(i)).iter().map(|e| e.0).collect()
            }
            TopoKind::Edge => vec![i],
            TopoKind::Vertex => s.vertex_edges(VertexId(i)).iter().map(|e| e.0).collect(),
        }
    };
    match (from, to) {
        (f, t) if slot(f) == slot(t) => {
            out.insert(index);
        }
        (_, TopoKind::Edge) => out.extend(edges_of(from, index)),
        (_, TopoKind::Vertex) => {
            for e in edges_of(from, index) {
                out.extend(s.edge_vertices(EdgeId(e)).iter().map(|v| v.0));
            }
        }
        (_, TopoKind::Face | TopoKind::FaceGroup) => {
            for e in edges_of(from, index) {
                out.extend(s.edge_faces(EdgeId(e)).iter().map(|f| f.0));
            }
        }
    }
    out
}

/// Entities of kind `to` adjacent to `(from, index)`: incident ones across kinds; within a kind,
/// those sharing an edge (faces), a vertex (edges) or an edge (vertices), without the entity.
fn adjacent(s: &amg_brep::Shape, from: TopoKind, index: u32, to: TopoKind) -> BTreeSet<u32> {
    if slot(from) != slot(to) {
        return incident(s, from, index, to);
    }
    let via = match from {
        TopoKind::Face | TopoKind::FaceGroup => TopoKind::Edge,
        TopoKind::Edge | TopoKind::Vertex => {
            if from == TopoKind::Edge {
                TopoKind::Vertex
            } else {
                TopoKind::Edge
            }
        }
    };
    let mut out = BTreeSet::new();
    for m in incident(s, from, index, via) {
        out.extend(incident(s, via, m, to));
    }
    out.remove(&index);
    out
}

// ---- selectors ---------------------------------------------------------------------------------

/// Every entity of `kind` of `body`, in index order. Solids have faces, edges and vertices;
/// meshes have face groups (`TopoKind::FaceGroup`).
///
/// # Errors
/// [`ScriptError::NotFound`] for a missing body or a placeholder solid; [`ScriptError::Field`]
/// for a kind the body does not have.
pub fn entities(
    view: &SelectView<'_>,
    body: BodyId,
    kind: TopoKind,
) -> Result<Selection, ScriptError> {
    let revision = view.revision();
    let handle = |index| Handle {
        body,
        kind,
        index,
        revision,
    };
    match (view.geom(body)?, kind) {
        (BodyGeom::Mesh(m), TopoKind::FaceGroup) => {
            // Groups with at least one face (`FaceGroups::new` allocates a default group that
            // segmentation may leave empty).
            let used: BTreeSet<u32> = (0..m.tris.len())
                .map(|f| m.groups.group_of(amg_mesh::FaceId(f as u32)).0)
                .collect();
            Ok(Selection(
                m.groups
                    .ids()
                    .filter(|g| used.contains(&g.0))
                    .map(|g| handle(g.0))
                    .collect(),
            ))
        }
        (BodyGeom::Solid(s), k) if k != TopoKind::FaceGroup => {
            let s = brep(s, body)?;
            Ok(Selection((0..s.count(sub_kind(k))).map(handle).collect()))
        }
        (g, k) => Err(wrong_kind(g, k)),
    }
}

/// The handles of `s` that pass `f`, in `s` order.
///
/// # Errors
/// [`ScriptError::StaleEntity`] for a handle (or `Adjacent` handle) of another revision;
/// [`ScriptError::Field`] for a zero direction or a negative tolerance; kernel failures.
pub fn filter(view: &SelectView<'_>, s: &Selection, f: &Filter) -> Result<Selection, ScriptError> {
    view.check_all(s)?;
    let bad = |field: &str, msg: &str| ScriptError::Field {
        field: field.to_owned(),
        msg: msg.to_owned(),
    };
    let keep: Vec<bool> = match f {
        Filter::Class(c) => s
            .iter()
            .map(|h| Ok(view.light_of(h)?.class == *c))
            .collect::<Result<_, ScriptError>>()?,
        Filter::Normal { dir, tol_rad }
        | Filter::Parallel { dir, tol_rad }
        | Filter::Perpendicular { dir, tol_rad } => {
            if dir.try_normalize().is_none() {
                return Err(bad("dir", "the direction is zero or not finite"));
            }
            if tol_rad.is_nan() || *tol_rad < 0.0 {
                return Err(bad("tol", "the tolerance must be >= 0"));
            }
            s.iter()
                .map(|h| {
                    let l = view.light_of(h)?;
                    // An edge's direction is a line's; a circle's normal is not one.
                    if h.kind == TopoKind::Edge && l.class != GeomClass::Line {
                        return Ok(false);
                    }
                    let Some(axis) = l.axis else {
                        return Ok(false);
                    };
                    let Some(a) = angle(axis, *dir) else {
                        return Ok(false);
                    };
                    Ok(match f {
                        Filter::Normal { .. } => {
                            matches!(h.kind, TopoKind::Face | TopoKind::FaceGroup)
                                && l.class == GeomClass::Plane
                                && a <= *tol_rad
                        }
                        Filter::Parallel { .. } => a.min(std::f64::consts::PI - a) <= *tol_rad,
                        _ => (a - std::f64::consts::FRAC_PI_2).abs() <= *tol_rad,
                    })
                })
                .collect::<Result<_, ScriptError>>()?
        }
        Filter::Radius { r, tol } => {
            if tol.is_nan() || *tol < 0.0 {
                return Err(bad("tol", "the tolerance must be >= 0"));
            }
            s.iter()
                .map(|h| {
                    Ok(view
                        .light_of(h)?
                        .radius
                        .is_some_and(|x| (x - r).abs() <= *tol))
                })
                .collect::<Result<_, ScriptError>>()?
        }
        Filter::At { p, tol } => {
            if tol.is_nan() || *tol < 0.0 {
                return Err(bad("tol", "the tolerance must be >= 0"));
            }
            let boxes = view.boxes_of(s)?;
            s.iter()
                .zip(&boxes)
                .map(|(h, b)| {
                    if box_distance(b, *p) > *tol + 1e-9 {
                        return Ok(false);
                    }
                    Ok(view.distance_unchecked(h.body, h.kind, h.index, *p)? <= *tol)
                })
                .collect::<Result<_, ScriptError>>()?
        }
        Filter::CreatedBy { feature, role } => s
            .iter()
            .map(|h| {
                view.name(h)
                    .is_some_and(|n| created_by(n, *feature, role.as_deref()))
            })
            .collect(),
        Filter::Adjacent(of) => {
            view.check(of)?;
            let mut sets: HashMap<TopoKind, BTreeSet<u32>> = HashMap::new();
            if let BodyGeom::Solid(sh) = view.geom(of.body)? {
                let sh = brep(sh, of.body)?;
                for h in s.iter().filter(|h| h.body == of.body) {
                    sets.entry(h.kind)
                        .or_insert_with(|| adjacent(sh, of.kind, of.index, h.kind));
                }
            }
            s.iter()
                .map(|h| {
                    h.body == of.body && sets.get(&h.kind).is_some_and(|set| set.contains(&h.index))
                })
                .collect()
        }
    };
    Ok(Selection(
        s.iter()
            .zip(keep)
            .filter_map(|(h, k)| k.then_some(*h))
            .collect(),
    ))
}

/// `s` sorted by `o`; ties broken by `(body, index)`.
///
/// # Errors
/// Stale handles; [`ScriptError::Field`] for an axis outside `0..3` or a non-finite point;
/// kernel failures.
pub fn order(view: &SelectView<'_>, s: &Selection, o: Order) -> Result<Selection, ScriptError> {
    view.check_all(s)?;
    let keys: Vec<i64> = match o {
        Order::Nearest(p) => {
            if !p.is_finite() {
                return Err(ScriptError::Field {
                    field: "point".to_owned(),
                    msg: "the point is not finite".to_owned(),
                });
            }
            s.iter()
                .map(|h| Ok(q(view.distance_unchecked(h.body, h.kind, h.index, p)?)))
                .collect::<Result<_, ScriptError>>()?
        }
        Order::Axis(i) if i >= 3 => {
            return Err(ScriptError::Field {
                field: "axis".to_owned(),
                msg: format!("axis {i} is not 0 (x), 1 (y) or 2 (z)"),
            });
        }
        Order::Axis(i) => view
            .fingerprints_of(s)?
            .iter()
            .map(|fp| q(fp.centroid[i]))
            .collect(),
        Order::Largest => view
            .fingerprints_of(s)?
            .iter()
            .map(|fp| -q(fp.measure))
            .collect(),
        Order::Smallest | Order::Size => view
            .fingerprints_of(s)?
            .iter()
            .map(|fp| q(fp.measure))
            .collect(),
    };
    let mut v: Vec<(i64, Handle)> = keys.into_iter().zip(s.iter().copied()).collect();
    v.sort_unstable_by_key(|(k, h)| (*k, h.body, h.kind as u8, h.index));
    Ok(Selection(v.into_iter().map(|(_, h)| h).collect()))
}

/// The entity of `s` nearest to `p` (ties: lowest `(body, index)`), the first of
/// `order(Nearest(p))`, computed with box pruning: exact distances only for entities whose box
/// is not farther than the best distance so far.
///
/// # Errors
/// As [`order`].
pub fn nearest(
    view: &SelectView<'_>,
    s: &Selection,
    p: Point3,
) -> Result<Option<Handle>, ScriptError> {
    view.check_all(s)?;
    if !p.is_finite() {
        return Err(ScriptError::Field {
            field: "point".to_owned(),
            msg: "the point is not finite".to_owned(),
        });
    }
    // Boxes only (no mass properties): a lower bound of each distance.
    let boxes = view.boxes_of(s)?;
    let mut cand: Vec<(f64, Handle)> = boxes
        .iter()
        .zip(s.iter())
        .map(|(b, h)| (box_distance(b, p), *h))
        .collect();
    cand.sort_by(|a, b| a.0.total_cmp(&b.0));
    let mut best: Option<((i64, BodyId, u8, u32), Handle)> = None;
    for (lower, h) in cand {
        // Keys are quantised: a box farther than the best distance by more than one quantum
        // cannot hold an entity with a smaller or equal key.
        if let Some(((k, ..), _)) = best
            && q(lower) > k + 1
        {
            break;
        }
        let d = view.distance_unchecked(h.body, h.kind, h.index, p)?;
        let key = (q(d), h.body, h.kind as u8, h.index);
        if best.is_none_or(|(b, _)| key < b) {
            best = Some((key, h));
        }
    }
    Ok(best.map(|(_, h)| h))
}

/// Entities of kind `kind` incident to the handles of `s` (faces → edges, edges → vertices,
/// edges → faces, ...), deduplicated, in `(body, index)` order. Face groups have no children.
///
/// # Errors
/// Stale handles; [`ScriptError::Field`] for face groups or a kind the body does not have.
pub fn children(
    view: &SelectView<'_>,
    s: &Selection,
    kind: TopoKind,
) -> Result<Selection, ScriptError> {
    view.check_all(s)?;
    let revision = view.revision();
    let mut out: BTreeSet<(BodyId, u32)> = BTreeSet::new();
    for h in s {
        match view.geom(h.body)? {
            BodyGeom::Solid(sh) if h.kind != TopoKind::FaceGroup && kind != TopoKind::FaceGroup => {
                let sh = brep(sh, h.body)?;
                out.extend(
                    incident(sh, h.kind, h.index, kind)
                        .into_iter()
                        .map(|i| (h.body, i)),
                );
            }
            BodyGeom::Mesh(_) if h.kind == TopoKind::FaceGroup && kind == TopoKind::FaceGroup => {
                out.insert((h.body, h.index));
            }
            g => return Err(wrong_kind(g, kind)),
        }
    }
    Ok(Selection(
        out.into_iter()
            .map(|(body, index)| Handle {
                body,
                kind,
                index,
                revision,
            })
            .collect(),
    ))
}

/// The persistent reference to `h` for a feature field: its name and fingerprint at this
/// revision (`topo_ref_at`, `key` 0: the feature allocates keys, naming note §5.1).
///
/// # Errors
/// [`ScriptError::StaleEntity`]; [`ScriptError::NotFound`] if the body has no naming (or the
/// entity no name).
pub fn to_entity_ref(view: &SelectView<'_>, h: &Handle) -> Result<EntityRef, ScriptError> {
    view.check(h)?;
    amg_doc::topo_ref_at(view.eval, view.kernel, h.body, h.kind, h.index)
        .map(EntityRef::Topo)
        .ok_or_else(|| not_found("persistent name of", format!("{:?} {}", h.kind, h.index)))
}

#[cfg(test)]
mod tests {
    use super::*;
    use amg_doc::Role;

    fn gen_name(f: u64, tag: &'static str) -> TopoName {
        TopoName::new(vec![NameSeg::Gen {
            feature: FeatureId(f),
            role: Role::new(tag, 0),
            from: None,
        }])
    }

    #[test]
    fn created_by_follows_origins_and_copies() {
        let blend = gen_name(6, "Blend");
        assert!(created_by(&blend, FeatureId(6), None));
        assert!(created_by(&blend, FeatureId(6), Some("Blend")));
        assert!(!created_by(&blend, FeatureId(6), Some("Corner")));
        assert!(!created_by(&blend, FeatureId(5), None));
        let copy = blend.with(NameSeg::Inst {
            feature: FeatureId(9),
            instance: 2,
        });
        assert!(created_by(&copy, FeatureId(9), None));
        assert!(created_by(&copy, FeatureId(6), None));
        let between = TopoName::new(vec![NameSeg::Bound {
            faces: vec![blend.clone(), gen_name(6, "Blend")],
            index: 0,
            count: 1,
        }]);
        assert!(created_by(&between, FeatureId(6), None));
        let boundary = TopoName::new(vec![NameSeg::Bound {
            faces: vec![blend, gen_name(3, "Lateral")],
            index: 0,
            count: 1,
        }]);
        assert!(!created_by(&boundary, FeatureId(6), None));
    }

    #[test]
    fn quantised_keys_and_box_distance() {
        assert_eq!(q(1.0), 1_000_000);
        assert_eq!(q(1.0 + 1e-9), q(1.0));
        assert_eq!(q(-2.5e-6), -3);
        let b = Aabb3::new(Point3::ZERO, Point3::ONE);
        assert!(box_distance(&b, Point3::splat(0.5)).abs() < 1e-15);
        assert!((box_distance(&b, Point3::new(2.0, 0.5, 0.5)) - 1.0).abs() < 1e-15);
        assert!(angle(Vec3::ZERO, Vec3::X).is_none());
    }
}
