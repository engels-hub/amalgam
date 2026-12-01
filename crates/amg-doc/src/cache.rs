//! The geometry cache (S01 §3): `CacheKey → Arc<FeatureOutput>`, LRU by estimated bytes.
//!
//! Shared by the UI thread and recompute jobs. Entries are immutable `Arc`s, so the lock is
//! held only for map bookkeeping, never while a feature computes or while a reader uses an
//! output. Preview-mode outputs use keys of their own (the compute mode is part of the key).

use std::collections::{BTreeMap, HashMap};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex, MutexGuard, PoisonError};

use crate::eval::{BodyGeom, CacheKey};
use crate::feature::{BodyChangeKind, FeatureOutput};
use crate::naming::ResolutionRecord;

/// Default cache budget, bytes (S01 §3: 2 GiB, a preference).
pub const DEFAULT_BUDGET_BYTES: u64 = 2 << 30;

impl CacheKey {
    /// Lowercase hex of the 32 bytes (file names in `cache/`, diagnostics).
    pub fn to_hex(&self) -> String {
        use std::fmt::Write as _;
        self.0.iter().fold(String::with_capacity(64), |mut s, b| {
            let _ = write!(s, "{b:02x}");
            s
        })
    }
}

/// Estimated heap size of an output, for the LRU budget.
///
/// TODO(BREP-02/MESH-02): add `Shape::estimated_bytes()` / mesh sizes (S02 refinement); until
/// then geometry payloads are placeholders and only the fixed per-body overhead counts.
pub fn estimate_bytes(out: &FeatureOutput) -> u64 {
    const BASE: usize = 256;
    const PER_BODY: usize = 192;
    const PER_WARNING: usize = 160;
    let mut n = BASE + out.bodies.len() * PER_BODY + out.warnings.len() * PER_WARNING;
    for b in &out.bodies {
        if let BodyChangeKind::Created { geom, .. }
        | BodyChangeKind::CreatedFrom { geom, .. }
        | BodyChangeKind::Modified { geom, .. }
        | BodyChangeKind::Moved { geom, .. } = &b.change
            && let BodyGeom::Mesh(m) = geom
        {
            n += mesh_bytes(m);
        }
    }
    u64::try_from(n).unwrap_or(u64::MAX)
}

/// Heap size of a mesh body's main arrays (positions, triangles, per-face group ids).
fn mesh_bytes(m: &amg_mesh::IndexedMesh) -> usize {
    m.positions.len() * 24 + m.tris.len() * 16
}

struct Entry {
    value: Arc<FeatureOutput>,
    /// The resolutions the feature recorded (DOC-06), served with the output.
    resolutions: Arc<[ResolutionRecord]>,
    bytes: u64,
    tick: u64,
}

#[derive(Default)]
struct Inner {
    map: HashMap<CacheKey, Entry>,
    /// tick → key, oldest first.
    order: BTreeMap<u64, CacheKey>,
    tick: u64,
    used: u64,
    budget: u64,
}

impl Inner {
    fn next_tick(&mut self) -> u64 {
        self.tick += 1;
        self.tick
    }

    fn evict_to(&mut self, limit: u64) {
        while self.used > limit {
            let Some((_, key)) = self.order.pop_first() else {
                break;
            };
            if let Some(e) = self.map.remove(&key) {
                self.used = self.used.saturating_sub(e.bytes);
            }
        }
    }
}

/// Hit/miss/size counters of a [`GeomCache`].
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct CacheStats {
    /// Successful `get`s.
    pub hits: u64,
    /// Failed `get`s.
    pub misses: u64,
    /// Entries now.
    pub entries: usize,
    /// Estimated bytes now.
    pub bytes: u64,
}

/// A second-level store the cache asks on a miss (the lazily read entries of an opened `.amg`
/// file, DOC-14). Must be cheap to ask for an unknown key, and may be called from any thread.
pub trait CacheBacking: Send + Sync {
    /// The stored output for `key`, or `None` if there is none or it cannot be read (a damaged
    /// entry is a miss: the feature just recomputes).
    fn load(&self, key: &CacheKey) -> Option<Arc<FeatureOutput>>;
}

/// In-memory feature-output cache, LRU by estimated bytes.
pub struct GeomCache {
    inner: Mutex<Inner>,
    hits: AtomicU64,
    misses: AtomicU64,
    backing: Mutex<Option<Arc<dyn CacheBacking>>>,
    /// The last few assembly-stage solutions by stage key (S06 ASM-04, note §7), newest last.
    asm: Mutex<Vec<(CacheKey, Arc<crate::joints::AsmSolution>)>>,
}

/// Assembly-stage solutions kept (undo/redo toggles between a few states).
const ASM_KEEP: usize = 4;

impl std::fmt::Debug for GeomCache {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let s = self.stats();
        f.debug_struct("GeomCache")
            .field("entries", &s.entries)
            .field("bytes", &s.bytes)
            .field("budget", &self.budget())
            .finish()
    }
}

impl GeomCache {
    /// A cache holding at most `budget_bytes` of estimated output size.
    pub fn new(budget_bytes: u64) -> Arc<GeomCache> {
        Arc::new(GeomCache {
            inner: Mutex::new(Inner {
                budget: budget_bytes,
                ..Inner::default()
            }),
            hits: AtomicU64::new(0),
            misses: AtomicU64::new(0),
            backing: Mutex::new(None),
            asm: Mutex::new(Vec::new()),
        })
    }

    /// The assembly-stage solution kept for `key` (ASM-04).
    pub(crate) fn asm_get(&self, key: &CacheKey) -> Option<Arc<crate::joints::AsmSolution>> {
        let g = self.asm.lock().unwrap_or_else(PoisonError::into_inner);
        g.iter().find(|(k, _)| k == key).map(|(_, s)| Arc::clone(s))
    }

    /// Keeps an assembly-stage solution (the oldest of more than a few is dropped).
    pub(crate) fn asm_put(&self, key: CacheKey, solution: Arc<crate::joints::AsmSolution>) {
        let mut g = self.asm.lock().unwrap_or_else(PoisonError::into_inner);
        g.retain(|(k, _)| *k != key);
        g.push((key, solution));
        if g.len() > ASM_KEEP {
            g.remove(0);
        }
    }

    /// Sets (or clears) the store asked on a miss. A value it returns is inserted like any
    /// other and counts as a hit.
    pub fn set_backing(&self, backing: Option<Arc<dyn CacheBacking>>) {
        *self.backing.lock().unwrap_or_else(PoisonError::into_inner) = backing;
    }

    fn backing(&self) -> Option<Arc<dyn CacheBacking>> {
        self.backing
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .clone()
    }

    fn lock(&self) -> MutexGuard<'_, Inner> {
        // The map stays consistent under a panic elsewhere (every mutation is a short,
        // non-panicking sequence), so a poisoned lock is still usable.
        self.inner.lock().unwrap_or_else(PoisonError::into_inner)
    }

    /// The cached output for `key`, marking it most recently used.
    pub fn get(&self, key: &CacheKey) -> Option<Arc<FeatureOutput>> {
        self.get_with(key).map(|(v, _)| v)
    }

    /// [`GeomCache::get`] plus the resolutions stored with the output (empty for outputs read
    /// from a backing store).
    pub fn get_with(
        &self,
        key: &CacheKey,
    ) -> Option<(Arc<FeatureOutput>, Arc<[ResolutionRecord]>)> {
        let mut g = self.lock();
        let tick = g.next_tick();
        let found = match g.map.get_mut(key) {
            Some(e) => {
                let old = std::mem::replace(&mut e.tick, tick);
                Some((Arc::clone(&e.value), Arc::clone(&e.resolutions), old))
            }
            None => None,
        };
        match found {
            Some((value, res, old)) => {
                g.order.remove(&old);
                g.order.insert(tick, *key);
                self.hits.fetch_add(1, Ordering::Relaxed);
                Some((value, res))
            }
            None => {
                drop(g);
                // Read the backing store without holding the map lock.
                if let Some(value) = self.backing().and_then(|b| b.load(key)) {
                    self.insert(*key, Arc::clone(&value));
                    self.hits.fetch_add(1, Ordering::Relaxed);
                    return Some((value, Arc::new([])));
                }
                self.misses.fetch_add(1, Ordering::Relaxed);
                None
            }
        }
    }

    /// The output for `key` from memory or the backing store, without touching recency,
    /// counters or what is resident (used when saving).
    pub fn peek(&self, key: &CacheKey) -> Option<Arc<FeatureOutput>> {
        let mem = self.lock().map.get(key).map(|e| Arc::clone(&e.value));
        mem.or_else(|| self.backing().and_then(|b| b.load(key)))
    }

    /// True if `key` is cached (does not touch recency or counters).
    pub fn contains(&self, key: &CacheKey) -> bool {
        self.lock().map.contains_key(key)
    }

    /// Stores an output, evicting least recently used entries over budget. An output larger
    /// than the whole budget is not stored.
    pub fn insert(&self, key: CacheKey, value: Arc<FeatureOutput>) {
        self.insert_with(key, value, Arc::new([]));
    }

    /// [`GeomCache::insert`] with the resolutions the feature recorded.
    pub fn insert_with(
        &self,
        key: CacheKey,
        value: Arc<FeatureOutput>,
        resolutions: Arc<[ResolutionRecord]>,
    ) {
        let bytes = estimate_bytes(&value);
        let mut g = self.lock();
        if let Some(old) = g.map.remove(&key) {
            g.order.remove(&old.tick);
            g.used = g.used.saturating_sub(old.bytes);
        }
        if bytes > g.budget {
            return;
        }
        let tick = g.next_tick();
        g.order.insert(tick, key);
        g.used += bytes;
        g.map.insert(
            key,
            Entry {
                value,
                resolutions,
                bytes,
                tick,
            },
        );
        let budget = g.budget;
        g.evict_to(budget);
    }

    /// Changes the budget (a preference), evicting as needed.
    pub fn set_budget(&self, budget_bytes: u64) {
        let mut g = self.lock();
        g.budget = budget_bytes;
        g.evict_to(budget_bytes);
    }

    /// Current budget, bytes.
    pub fn budget(&self) -> u64 {
        self.lock().budget
    }

    /// Drops every entry.
    pub fn clear(&self) {
        let mut g = self.lock();
        g.map.clear();
        g.order.clear();
        g.used = 0;
        drop(g);
        self.asm
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .clear();
    }

    /// Counters and sizes.
    pub fn stats(&self) -> CacheStats {
        let g = self.lock();
        CacheStats {
            hits: self.hits.load(Ordering::Relaxed),
            misses: self.misses.load(Ordering::Relaxed),
            entries: g.map.len(),
            bytes: g.used,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::feature::{BodyChange, BodyChangeKind};
    use crate::id::{BodyId, FeatureId};

    fn key(n: u8) -> CacheKey {
        CacheKey([n; 32])
    }

    fn out(bodies: usize) -> Arc<FeatureOutput> {
        Arc::new(FeatureOutput {
            bodies: (0..bodies)
                .map(|i| BodyChange {
                    id: BodyId {
                        origin: FeatureId(1),
                        slot: u32::try_from(i).unwrap(),
                    },
                    change: BodyChangeKind::Deleted,
                })
                .collect(),
            ..FeatureOutput::default()
        })
    }

    #[test]
    fn lru_evicts_least_recently_used_by_bytes() {
        let one = estimate_bytes(&out(0));
        let cache = GeomCache::new(one * 3);
        cache.insert(key(1), out(0));
        cache.insert(key(2), out(0));
        cache.insert(key(3), out(0));
        // Touch 1 so 2 is the oldest.
        assert!(cache.get(&key(1)).is_some());
        cache.insert(key(4), out(0));
        assert!(cache.contains(&key(1)));
        assert!(!cache.contains(&key(2)));
        assert!(cache.contains(&key(3)));
        assert!(cache.contains(&key(4)));
        let s = cache.stats();
        assert_eq!((s.entries, s.hits, s.misses), (3, 1, 0));
        assert_eq!(s.bytes, one * 3);
    }

    #[test]
    fn oversized_entry_is_not_stored_and_replace_keeps_accounting() {
        let one = estimate_bytes(&out(0));
        let cache = GeomCache::new(one + 10);
        cache.insert(key(1), out(5));
        assert_eq!(cache.stats().entries, 0);
        cache.insert(key(2), out(0));
        cache.insert(key(2), out(0));
        let s = cache.stats();
        assert_eq!((s.entries, s.bytes), (1, one));
        assert!(cache.get(&key(9)).is_none());
        assert_eq!(cache.stats().misses, 1);
    }

    #[test]
    fn shrinking_the_budget_evicts_and_clear_empties() {
        let one = estimate_bytes(&out(0));
        let cache = GeomCache::new(one * 4);
        for i in 0..4 {
            cache.insert(key(i), out(0));
        }
        cache.set_budget(one * 2);
        assert_eq!(cache.stats().entries, 2);
        assert!(cache.contains(&key(3)));
        cache.clear();
        assert_eq!(cache.stats().bytes, 0);
    }

    #[test]
    fn hex_is_64_lowercase_chars() {
        let h = CacheKey([0xab; 32]).to_hex();
        assert_eq!(h.len(), 64);
        assert!(h.starts_with("abab"));
    }
}
