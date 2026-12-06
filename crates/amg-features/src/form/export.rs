//! Meshes of Form bodies for conversion and export, cached by (cage hash, chordal tolerance).
//!
//! Everything that needs triangles of a Form body at export quality (`form.convert`, S12 mesh
//! export, S16 build items) asks here. The mesh is [`SubdMesh::to_mesh_tol`]: closed, oriented
//! and manifold for a closed cage, one face group per root cage face.
//!
//! Results are kept in a process-wide cache keyed by (cage hash, tolerance bits), least
//! recently used first out beyond [`FORM_MESH_CACHE_BUDGET`] bytes, so a second request for the
//! same cage and tolerance returns the same `Arc` without meshing. A cancelled run stores
//! nothing.

use std::collections::HashMap;
use std::sync::{Arc, Mutex, MutexGuard, OnceLock};

use amg_core::Cancelled;
use amg_jobs::JobCtx;
use amg_mesh::IndexedMesh;
use amg_subd::SubdMesh;

/// Byte budget of the process-wide Form mesh cache.
pub const FORM_MESH_CACHE_BUDGET: usize = 512 << 20;

/// A Form body as a watertight mesh at export quality: [`SubdMesh::to_mesh_tol`] at
/// `chord_tol` mm. Cached by (cage hash, `chord_tol`): a second call with the same inputs
/// returns the same `Arc`.
///
/// Blocks until done: call it from a job (progress and cancellation come from `ctx`).
///
/// # Errors
/// [`Cancelled`] when `ctx` is cancelled.
pub fn mesh_for_export(
    m: &SubdMesh,
    chord_tol: f64,
    ctx: &JobCtx,
) -> Result<Arc<IndexedMesh>, Cancelled> {
    let key = (m.content_hash(), chord_tol.to_bits());
    let cache = Cache::shared();
    if let Some(hit) = cache.get(&key) {
        return Ok(hit);
    }
    let mesh = Arc::new(m.to_mesh_tol(chord_tol, ctx)?);
    cache.insert(key, &mesh);
    Ok(mesh)
}

/// Cache key: cage hash, tolerance bits.
type Key = ([u8; 32], u64);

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
}

struct Cache {
    inner: Mutex<Inner>,
    budget: usize,
}

impl Cache {
    fn shared() -> &'static Cache {
        static SHARED: OnceLock<Cache> = OnceLock::new();
        SHARED.get_or_init(|| Cache {
            inner: Mutex::new(Inner::default()),
            budget: FORM_MESH_CACHE_BUDGET,
        })
    }

    fn lock(&self) -> MutexGuard<'_, Inner> {
        // Every update is a single insert or remove, so a poisoned map is still consistent.
        self.inner
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
    }

    fn get(&self, key: &Key) -> Option<Arc<IndexedMesh>> {
        let mut i = self.lock();
        i.tick += 1;
        let tick = i.tick;
        i.map.get_mut(key).map(|e| {
            e.used = tick;
            Arc::clone(&e.mesh)
        })
    }

    fn insert(&self, key: Key, mesh: &Arc<IndexedMesh>) {
        let bytes = mesh_bytes(mesh);
        if bytes > self.budget {
            return;
        }
        let mut i = self.lock();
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

/// Approximate heap bytes of a mesh (positions, normals, triangles, groups).
fn mesh_bytes(m: &IndexedMesh) -> usize {
    let normals = m.attrs.vertex_normals.as_ref().map_or(0, Vec::len);
    (m.positions.len() + normals) * size_of::<amg_core::Point3>()
        + m.tris.len() * (size_of::<[u32; 3]>() + size_of::<u32>())
        + 64
}
