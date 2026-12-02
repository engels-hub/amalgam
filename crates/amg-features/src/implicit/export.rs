//! IMP-13: meshes of implicit bodies for export and display, cached by (graph hash, cell size).
//!
//! Everything that needs triangles of an implicit body (mesh export, the AM workspace, mesh-only
//! features, the viewport) asks here. The mesh is the IMP-04 dual-contouring mesh
//! ([`amg_implicit::to_mesh`], CPU sampling): closed, oriented and manifold.
//!
//! - [`mesh_for_export`]: the export mesh at an [`ExportQuality`] (cell 0.4 / 0.2 / 0.1 mm),
//!   decimated to half a cell (the IMP-04 default); lattices are meshed raw (IMP-15, until
//!   IMP-17 makes decimation usable on lattice meshes).
//! - [`cached_mesh`]: any cell size and [`MeshPurpose`]; the display uses the raw mesh (no
//!   decimation, which is ~10× the extraction, IMP-04 log).
//!
//! Results are kept in a process-wide [`MeshCache`] keyed by (graph hash, cell size, purpose),
//! least recently used first out beyond a byte budget, so a second request for the same graph
//! and quality returns the same `Arc` without meshing. A cancelled or failed run stores
//! nothing.

use std::collections::HashMap;
use std::sync::{Arc, Mutex, MutexGuard, OnceLock};

use amg_implicit::{GraphHash, MeshOpts, SdfGraph, to_mesh};
use amg_jobs::JobCtx;
use amg_mesh::IndexedMesh;

use super::ImplicitFeatureError;

/// Export quality of an implicit body: the cell size of its mesh (S08 Interfaces).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Default)]
pub enum ExportQuality {
    /// 0.4 mm cells.
    Draft,
    /// 0.2 mm cells.
    #[default]
    Normal,
    /// 0.1 mm cells.
    Fine,
}

impl ExportQuality {
    /// Cell edge in mm: Draft 0.4, Normal 0.2, Fine 0.1.
    pub const fn cell_size(self) -> f64 {
        match self {
            ExportQuality::Draft => 0.4,
            ExportQuality::Normal => 0.2,
            ExportQuality::Fine => 0.1,
        }
    }

    /// The quality matching a solid-body surface deviation (S12 export refinement): ≥ 0.1 mm
    /// (Low) → Draft, ≥ 0.025 mm (Medium) → Normal, finer → Fine.
    pub fn from_surface_deviation(mm: f64) -> ExportQuality {
        if mm >= 0.1 {
            ExportQuality::Draft
        } else if mm >= 0.025 {
            ExportQuality::Normal
        } else {
            ExportQuality::Fine
        }
    }
}

/// What a cached mesh is for; part of the cache key.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum MeshPurpose {
    /// Export: [`MeshOpts::new`] (sharp features, decimated to half a cell).
    Export,
    /// Display: sharp features, no decimation (fast; the viewport does not need few
    /// triangles as much as it needs them soon).
    Display,
}

impl MeshPurpose {
    /// The mesher options of this purpose at `cell` mm.
    pub fn opts(self, cell: f64) -> MeshOpts {
        let mut o = MeshOpts::new(cell);
        if self == MeshPurpose::Display {
            o.decimate_tolerance = None;
        }
        o
    }

    /// The mesher options of this purpose for `g` at `cell` mm: [`MeshPurpose::opts`], except
    /// that graphs with a lattice are meshed raw for export too (IMP-15): MESH-07 decimation
    /// costs ~13× the extraction on lattice meshes and its acceptance test rejects the result
    /// (IMP-06 log), until IMP-17 makes it usable on lattices.
    pub fn opts_for(self, g: &SdfGraph, cell: f64) -> MeshOpts {
        let mut o = self.opts(cell);
        if has_lattice(g) {
            o.decimate_tolerance = None;
        }
        o
    }
}

/// Whether `g` holds a lattice node (meshed without decimation, see
/// [`MeshPurpose::opts_for`]).
pub fn has_lattice(g: &SdfGraph) -> bool {
    g.nodes()
        .iter()
        .any(|n| matches!(n, amg_implicit::Node::Lattice(_)))
}

/// The mesh other crates use for an implicit body (export, AM, mesh-only features), at the
/// cell size of `q`. Cached by (graph hash, cell size): a second call for the same graph and
/// quality returns the same `Arc`.
///
/// Blocks until done: call it from a job.
///
/// # Errors
/// Mesher errors ([`ImplicitFeatureError::Implicit`]), including cancellation.
pub fn mesh_for_export(
    g: &Arc<SdfGraph>,
    q: ExportQuality,
    ctx: &JobCtx,
) -> Result<Arc<IndexedMesh>, ImplicitFeatureError> {
    cached_mesh(g, q.cell_size(), MeshPurpose::Export, ctx)
}

/// The mesh of `g` at `cell` mm for `purpose`, from [`MeshCache::shared`] or meshed now (and
/// then stored). An empty solid gives an empty mesh.
///
/// # Errors
/// As [`mesh_for_export`]; a cell size that is not finite and positive is
/// [`ImplicitError::InvalidValue`](amg_implicit::ImplicitError::InvalidValue).
pub fn cached_mesh(
    g: &Arc<SdfGraph>,
    cell: f64,
    purpose: MeshPurpose,
    ctx: &JobCtx,
) -> Result<Arc<IndexedMesh>, ImplicitFeatureError> {
    MeshCache::shared().get_or_mesh(g, cell, purpose, ctx)
}

/// Cache key: graph hash, cell size bits, purpose.
type Key = (GraphHash, u64, MeshPurpose);

struct Entry {
    mesh: Arc<IndexedMesh>,
    bytes: usize,
    used: u64,
}

#[derive(Default)]
struct Inner {
    map: HashMap<Key, Entry>,
    bytes: usize,
    tick: u64,
    hits: u64,
    misses: u64,
}

/// Counters of a [`MeshCache`].
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct MeshCacheStats {
    /// Requests answered from the cache.
    pub hits: u64,
    /// Requests that meshed.
    pub misses: u64,
    /// Meshes held.
    pub entries: usize,
    /// Approximate bytes held.
    pub bytes: usize,
}

/// Meshes of implicit graphs by (graph hash, cell size, purpose), least recently used out
/// beyond the byte budget. A mesh larger than the whole budget is returned but not kept.
pub struct MeshCache {
    inner: Mutex<Inner>,
    budget: usize,
}

impl std::fmt::Debug for MeshCache {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("MeshCache")
            .field("budget", &self.budget)
            .field("stats", &self.stats())
            .finish()
    }
}

/// Byte budget of [`MeshCache::shared`].
pub const SHARED_BUDGET: usize = 512 << 20;

impl MeshCache {
    /// An empty cache holding at most about `budget` bytes.
    pub fn new(budget: usize) -> MeshCache {
        MeshCache {
            inner: Mutex::new(Inner::default()),
            budget,
        }
    }

    /// The process-wide cache ([`SHARED_BUDGET`]).
    pub fn shared() -> &'static MeshCache {
        static SHARED: OnceLock<MeshCache> = OnceLock::new();
        SHARED.get_or_init(|| MeshCache::new(SHARED_BUDGET))
    }

    fn lock(&self) -> MutexGuard<'_, Inner> {
        // A panic while holding the lock leaves the map consistent (every update is a single
        // insert or remove), so a poisoned lock is still usable.
        self.inner
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
    }

    /// Counters and contents.
    pub fn stats(&self) -> MeshCacheStats {
        let i = self.lock();
        MeshCacheStats {
            hits: i.hits,
            misses: i.misses,
            entries: i.map.len(),
            bytes: i.bytes,
        }
    }

    /// Drops every mesh (counters stay).
    pub fn clear(&self) {
        let mut i = self.lock();
        i.map.clear();
        i.bytes = 0;
    }

    /// The cached mesh of `g` at `cell` for `purpose`, if any (counts as a hit).
    pub fn get(&self, g: &SdfGraph, cell: f64, purpose: MeshPurpose) -> Option<Arc<IndexedMesh>> {
        let key = (g.hash(), cell.to_bits(), purpose);
        let mut i = self.lock();
        i.tick += 1;
        let tick = i.tick;
        let found = i.map.get_mut(&key).map(|e| {
            e.used = tick;
            Arc::clone(&e.mesh)
        });
        if found.is_some() {
            i.hits += 1;
        }
        found
    }

    /// [`MeshCache::get`], or meshes `g` now (outside the lock) and stores the result.
    ///
    /// # Errors
    /// As [`cached_mesh`].
    pub fn get_or_mesh(
        &self,
        g: &Arc<SdfGraph>,
        cell: f64,
        purpose: MeshPurpose,
        ctx: &JobCtx,
    ) -> Result<Arc<IndexedMesh>, ImplicitFeatureError> {
        if !(cell.is_finite() && cell > 0.0) {
            return Err(amg_implicit::ImplicitError::InvalidValue {
                field: "cell_size",
                msg: "must be finite and positive".into(),
            }
            .into());
        }
        if let Some(m) = self.get(g, cell, purpose) {
            return Ok(m);
        }
        ctx.checkpoint()
            .map_err(amg_implicit::ImplicitError::from)?;
        let mesh = if g.bounds().is_empty() {
            IndexedMesh::default()
        } else {
            to_mesh(g, &purpose.opts_for(g, cell), None, ctx)?.0
        };
        let mesh = Arc::new(mesh);
        self.insert((g.hash(), cell.to_bits(), purpose), &mesh);
        Ok(mesh)
    }

    fn insert(&self, key: Key, mesh: &Arc<IndexedMesh>) {
        let bytes = mesh_bytes(mesh);
        let mut i = self.lock();
        i.misses += 1;
        if bytes > self.budget {
            return;
        }
        i.tick += 1;
        let used = i.tick;
        if let Some(old) = i.map.insert(
            key,
            Entry {
                mesh: Arc::clone(mesh),
                bytes,
                used,
            },
        ) {
            // A concurrent request meshed the same key first; keep the newer copy.
            i.bytes -= old.bytes;
        }
        i.bytes += bytes;
        while i.bytes > self.budget {
            let Some(oldest) = i.map.iter().min_by_key(|(_, e)| e.used).map(|(k, _)| *k) else {
                break;
            };
            if let Some(e) = i.map.remove(&oldest) {
                i.bytes -= e.bytes;
            }
        }
    }
}

/// Approximate heap bytes of a mesh (positions and triangles).
fn mesh_bytes(m: &IndexedMesh) -> usize {
    m.positions.len() * size_of::<amg_core::Point3>() + m.tris.len() * size_of::<[u32; 3]>() + 64
}
