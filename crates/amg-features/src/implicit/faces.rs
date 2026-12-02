//! Mesh and solid bodies as prepared meshes for implicit features that read faces (IMP-15):
//! the Volumetric Lattice (open faces, solid regions, the baked body field) and the
//! distance-to-faces field.
//!
//! - A solid is tessellated (BREP-08, export quality, welded) with one face group per B-rep
//!   face: B-rep face `i` is `FaceGroupId(i)`, so a picked face resolves straight to its group.
//!   A mesh body keeps its own face groups (picks are face groups).
//! - An inside-out mesh is flipped (and noted); an open one is kept and noted, as in
//!   [`operand_graph`](super::operand_graph).
//! - The spatial index (BVH + winding numbers) is the slow step (about a second per million
//!   triangles): [`prepare`] keeps the last few prepared bodies in a small process-wide cache
//!   keyed by the body's geometry allocation (a mesh `Arc` or a B-rep shape, both immutable),
//!   so the dialog's live preview and the commit reuse them. Baked grids of a prepared body
//!   are kept with it ([`PreparedBody::grid`]).

use std::sync::{Arc, Mutex, MutexGuard, OnceLock, PoisonError};

use amg_core::Aabb3;
use amg_doc::{BodyGeom, BodyId, FeatureError, RecomputeCtx, SetPolicy, TopoKind, TopoRef};
use amg_implicit::{MeshSdf, SampledGrid};
use amg_mesh::{
    BvhOpts, FaceGroupId, FaceGroupInfo, FaceGroups, GroupOrigin, IndexedMesh, MeshSpatial,
};

use super::ImplicitFeatureError;
use super::operand::OperandSource;

/// Prepared bodies kept by [`prepare`] (most recently used first out beyond it).
const CACHED_BODIES: usize = 3;

/// A bake: the bits of its cell size and of its band.
type GridKey = (u64, u64);

/// Baked grids kept per prepared body.
const CACHED_GRIDS: usize = 2;

/// What identifies a body's geometry. A solid: its shape handle (immutable; the recompute engine
/// hands an unchanged body the same one). A mesh: the allocation or, failing that, the content
/// hash ([`IndexedMesh::content_hash`], linear and cheap next to preparing): the dialog's
/// preview document and the committed one can hold equal meshes in different allocations
/// (measured: a missed cache doubled a lattice commit). The entry holds the geometry, so a
/// pointer identity cannot be reused while the entry lives.
#[derive(Clone)]
enum Key {
    Mesh(Arc<IndexedMesh>, u64),
    Solid(amg_brep::Shape),
}

impl Key {
    fn of(geom: &BodyGeom) -> Option<Key> {
        match geom {
            BodyGeom::Mesh(m) => Some(Key::Mesh(Arc::clone(m), m.content_hash())),
            BodyGeom::Solid(s) => s.brep().map(|b| Key::Solid(b.clone())),
            _ => None,
        }
    }

    fn same(&self, other: &Key) -> bool {
        match (self, other) {
            (Key::Mesh(a, ha), Key::Mesh(b, hb)) => {
                Arc::ptr_eq(a, b) || (ha == hb && a.face_count() == b.face_count())
            }
            (Key::Solid(a), Key::Solid(b)) => a.ptr_eq(b),
            _ => false,
        }
    }
}

/// A mesh or solid body ready for distance queries.
pub struct PreparedBody {
    key: Key,
    /// What the body is.
    pub source: OperandSource,
    /// The mesh (tessellation with one group per B-rep face for a solid; flipped if it was
    /// inside out).
    pub mesh: Arc<IndexedMesh>,
    /// BVH and winding numbers of [`PreparedBody::mesh`].
    pub spatial: Arc<MeshSpatial>,
    /// Problems worth a warning (open or inside-out mesh).
    pub notes: Vec<String>,
    /// Seconds spent preparing (tessellation, BVH, winding numbers).
    pub seconds: f64,
    grids: Mutex<Vec<(GridKey, Arc<SampledGrid>)>>,
}

impl std::fmt::Debug for PreparedBody {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("PreparedBody")
            .field("source", &self.source)
            .field("triangles", &self.mesh.face_count())
            .field("notes", &self.notes)
            .finish_non_exhaustive()
    }
}

fn lock<T>(m: &Mutex<T>) -> MutexGuard<'_, T> {
    m.lock().unwrap_or_else(PoisonError::into_inner)
}

impl PreparedBody {
    /// The exact signed distance with distance band `band` (cheap: the spatial index is
    /// shared).
    pub fn sdf(&self, band: f64) -> MeshSdf {
        MeshSdf::new(Arc::clone(&self.spatial), band)
    }

    /// The bounding box of the mesh.
    pub fn bounds(&self) -> Aabb3 {
        self.mesh.aabb()
    }

    /// The distance field baked at `cell` mm with distance band `band` (IMP-12
    /// `SampledGrid::bake_mesh` over the mesh box grown by the band and a cell), kept with the
    /// body so a parameter edit that keeps both values does not bake again. Returns the grid
    /// and the seconds the bake took (0 from the cache).
    ///
    /// # Errors
    /// Bake errors, cancellation.
    pub fn grid(
        &self,
        cell: f64,
        band: f64,
        job: &amg_jobs::JobCtx,
    ) -> Result<(Arc<SampledGrid>, f64), ImplicitFeatureError> {
        let key = (cell.to_bits(), band.to_bits());
        if let Some((_, g)) = lock(&self.grids).iter().find(|(k, _)| *k == key) {
            return Ok((Arc::clone(g), 0.0));
        }
        let t0 = std::time::Instant::now();
        let sdf = self.sdf(band);
        let bounds = self.bounds().expanded(band + cell);
        let g = Arc::new(SampledGrid::bake_mesh(&sdf, bounds, cell, band, job)?);
        let mut grids = lock(&self.grids);
        grids.retain(|(k, _)| *k != key);
        grids.insert(0, (key, Arc::clone(&g)));
        grids.truncate(CACHED_GRIDS);
        Ok((g, t0.elapsed().as_secs_f64()))
    }

    /// Whether face group `g` has faces.
    pub fn has_group(&self, g: FaceGroupId) -> bool {
        self.mesh.groups.per_face().contains(&g)
    }
}

fn cache() -> &'static Mutex<Vec<Arc<PreparedBody>>> {
    static C: OnceLock<Mutex<Vec<Arc<PreparedBody>>>> = OnceLock::new();
    C.get_or_init(|| Mutex::new(Vec::new()))
}

/// Forgets every prepared body (tests and memory pressure).
pub fn clear_prepared_bodies() {
    lock(cache()).clear();
}

fn with_job<T>(ctx: &RecomputeCtx<'_>, f: impl FnOnce(&amg_jobs::JobCtx) -> T) -> T {
    match ctx.job() {
        Some(job) => f(job),
        None => f(&amg_jobs::JobCtx::detached()),
    }
}

/// The process-wide B-rep kernel used to tessellate solids.
fn kernel() -> &'static amg_brep::OcctKernel {
    static KERNEL: OnceLock<amg_brep::OcctKernel> = OnceLock::new();
    KERNEL.get_or_init(|| amg_brep::OcctKernel::new(amg_brep::KernelConfig::default()))
}

/// The welded tessellation of a solid (BREP-08, export quality) with one face group per B-rep
/// face: B-rep face `i` is group `FaceGroupId(i)`.
///
/// # Errors
/// Kernel errors (`Tessellation`), cancellation.
pub fn tessellate_grouped(
    shape: &amg_brep::Shape,
    job: &amg_jobs::JobCtx,
) -> Result<IndexedMesh, FeatureError> {
    use amg_brep::BrepKernel;
    let tess = kernel()
        .tessellate(shape, &amg_brep::TessQuality::export(), job)
        .map_err(|e| match e {
            amg_brep::KernelError::Cancelled => FeatureError::Cancelled,
            other => ImplicitFeatureError::Tessellation(other.to_string()).into(),
        })?;
    let (positions, tris, faces) = tess.to_indexed_parts();
    let mut mesh = IndexedMesh::new(positions, tris)
        .map_err(|e| ImplicitFeatureError::Implicit(amg_implicit::ImplicitError::Mesh(e)))?;
    mesh.groups = face_groups(&faces);
    Ok(mesh)
}

/// Face groups with group id = B-rep face index (`faces[t]` is the face of triangle `t`).
fn face_groups(faces: &[u32]) -> FaceGroups {
    let mut groups = FaceGroups::new(faces.len());
    let n = faces.iter().copied().max().map_or(0, |m| m + 1);
    // Group 0 exists (the default group); allocate 1 .. n so that id = face index.
    for _ in 1..n {
        groups.alloc(FaceGroupInfo::new(GroupOrigin::User));
    }
    for (t, &f) in faces.iter().enumerate() {
        groups.set(
            amg_mesh::FaceId(u32::try_from(t).unwrap_or(u32::MAX)),
            FaceGroupId(f),
        );
    }
    groups
}

/// `body` (just before the feature) as a [`PreparedBody`], from the cache when its geometry
/// allocation was prepared before.
///
/// # Errors
/// `MissingInput`; [`ImplicitFeatureError::UnsupportedInput`] for implicit and Form bodies and
/// empty meshes; tessellation errors; cancellation.
pub fn prepare(ctx: &RecomputeCtx<'_>, body: BodyId) -> Result<Arc<PreparedBody>, FeatureError> {
    let geom = ctx.body(body)?;
    let key = Key::of(geom).ok_or(ImplicitFeatureError::UnsupportedInput)?;
    {
        let mut c = lock(cache());
        if let Some(i) = c.iter().position(|p| p.key.same(&key)) {
            let p = c.remove(i);
            c.insert(0, Arc::clone(&p));
            return Ok(p);
        }
    }
    let t0 = std::time::Instant::now();
    let (mesh, source) = match geom {
        BodyGeom::Mesh(m) => (Arc::clone(m), OperandSource::Mesh),
        BodyGeom::Solid(s) => {
            let shape = s.brep().ok_or(ImplicitFeatureError::UnsupportedInput)?;
            ctx.progress(0.0, "tessellate solid");
            let m = with_job(ctx, |job| tessellate_grouped(shape, &job.sub(0.0, 0.3)))?;
            (Arc::new(m), OperandSource::Solid)
        }
        _ => return Err(ImplicitFeatureError::UnsupportedInput.into()),
    };
    if mesh.face_count() == 0 {
        return Err(ImplicitFeatureError::UnsupportedInput.into());
    }
    ctx.check_cancelled()?;
    let mut notes = Vec::new();
    let mesh = if mesh.signed_volume() < 0.0 {
        notes.push("the mesh was inside out; its normals were reversed".to_owned());
        Arc::new(crate::mesh::reverse_normals(&mesh, None))
    } else {
        mesh
    };
    ctx.progress(0.3, "build distance field");
    let spatial = with_job(ctx, |job| {
        let s = MeshSpatial::build(Arc::clone(&mesh), &BvhOpts::default(), &job.sub(0.3, 0.6))?;
        s.prepare_winding(&job.sub(0.6, 1.0))?;
        Ok::<_, amg_mesh::MeshError>(s)
    })
    .map_err(|e| ImplicitFeatureError::Implicit(amg_implicit::ImplicitError::Mesh(e)))?;
    let spatial = Arc::new(spatial);
    if !MeshSdf::new(Arc::clone(&spatial), 0.0).is_closed() {
        notes
            .push("the mesh is not closed; its inside is decided by the winding number".to_owned());
    }
    let p = Arc::new(PreparedBody {
        key,
        source,
        mesh,
        spatial,
        notes,
        seconds: t0.elapsed().as_secs_f64(),
        grids: Mutex::new(Vec::new()),
    });
    let mut c = lock(cache());
    c.retain(|e| !e.key.same(&p.key));
    c.insert(0, Arc::clone(&p));
    c.truncate(CACHED_BODIES);
    Ok(p)
}

/// One resolved face pick: its body and its face group in the [`PreparedBody`] mesh.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct FacePick {
    /// The body (after body lineage).
    pub body: BodyId,
    /// B-rep face index of a solid, face group of a mesh.
    pub group: FaceGroupId,
}

/// Resolves face picks (B-rep faces of solids, face groups of meshes) against the state just
/// before the feature. `field` names the selection in errors.
///
/// # Errors
/// Resolution errors; a pick that is not a face (`InvalidValue` on `field`).
pub fn resolve_faces(
    ctx: &RecomputeCtx<'_>,
    refs: &[TopoRef],
    field: &'static str,
) -> Result<Vec<FacePick>, FeatureError> {
    if refs.is_empty() {
        return Ok(Vec::new());
    }
    let resolved = ctx.resolve_all(refs, SetPolicy::AllOrError)?;
    let mut out = Vec::with_capacity(resolved.len());
    for r in resolved {
        if !matches!(r.kind, TopoKind::Face | TopoKind::FaceGroup) {
            return Err(FeatureError::InvalidValue {
                field,
                msg: "select faces".to_owned(),
            });
        }
        let p = FacePick {
            body: r.body,
            group: FaceGroupId(r.index),
        };
        if !out.contains(&p) {
            out.push(p);
        }
    }
    Ok(out)
}

/// The triangles of `groups` of `mesh` as their own (open) mesh, vertices compacted.
///
/// # Errors
/// `None` faces (`UnresolvedFace`).
pub fn sub_mesh(
    mesh: &IndexedMesh,
    groups: &[FaceGroupId],
) -> Result<IndexedMesh, ImplicitFeatureError> {
    let per_face = mesh.groups.per_face();
    let mut remap = vec![u32::MAX; mesh.vertex_count()];
    let mut positions = Vec::new();
    let mut tris = Vec::new();
    for (t, tri) in mesh.tris.iter().enumerate() {
        if !groups.contains(&per_face[t]) {
            continue;
        }
        let mut out = [0u32; 3];
        for (k, &v) in tri.iter().enumerate() {
            let slot = &mut remap[v as usize];
            if *slot == u32::MAX {
                *slot = u32::try_from(positions.len()).unwrap_or(u32::MAX);
                positions.push(mesh.positions[v as usize]);
            }
            out[k] = *slot;
        }
        tris.push(out);
    }
    if tris.is_empty() {
        return Err(ImplicitFeatureError::UnresolvedFace);
    }
    IndexedMesh::new(positions, tris)
        .map_err(|e| ImplicitFeatureError::Implicit(amg_implicit::ImplicitError::Mesh(e)))
}

/// The faces `refs` (of any mesh or solid bodies) as one open mesh, for a distance-to-faces
/// field.
///
/// # Errors
/// Resolution errors; a picked body that is not a mesh or solid; faces without triangles.
pub fn faces_mesh(ctx: &RecomputeCtx<'_>, refs: &[TopoRef]) -> Result<IndexedMesh, FeatureError> {
    let picks = resolve_faces(ctx, refs, "field_faces")?;
    if picks.is_empty() {
        return Err(FeatureError::InvalidValue {
            field: "field_faces",
            msg: "select the faces the distance is measured from".to_owned(),
        });
    }
    let mut bodies: Vec<BodyId> = Vec::new();
    for p in &picks {
        if !bodies.contains(&p.body) {
            bodies.push(p.body);
        }
    }
    let mut out: Option<IndexedMesh> = None;
    for b in bodies {
        let prepared = prepare(ctx, b)?;
        let groups: Vec<FaceGroupId> = picks
            .iter()
            .filter(|p| p.body == b)
            .map(|p| p.group)
            .collect();
        let m = sub_mesh(&prepared.mesh, &groups)?;
        match &mut out {
            None => out = Some(m),
            Some(acc) => acc.append(&m).map_err(|e| {
                ImplicitFeatureError::Implicit(amg_implicit::ImplicitError::Mesh(e))
            })?,
        }
    }
    out.ok_or_else(|| ImplicitFeatureError::UnresolvedFace.into())
}
