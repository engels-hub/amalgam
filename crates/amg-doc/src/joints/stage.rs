//! The assembly stage of recompute (S06 note §7): collect the assembly items, key them with the
//! seeds, reuse the previous solution for an unchanged key, else solve.

use std::sync::Arc;

use amg_core::Transform;

use super::solve::{AsmSolution, SolveOptions, solve_with};
use super::{AsmItem, JointEval, JointState};
use crate::assembly::Placements;
use crate::cache::GeomCache;
use crate::eval::CacheKey;
use crate::id::{ComponentId, FeatureId};
use crate::model::Design;
use crate::positions::PositionTable;

/// Result of the assembly stage: the solution and its placements (shared with `Evaluated`).
#[derive(Clone, Debug)]
pub struct StageOutput {
    /// The stage key (items, seeds, grounded flags, joint states, options).
    pub key: CacheKey,
    /// The solve.
    pub solution: Arc<AsmSolution>,
    /// `solution.placements`, shared.
    pub placements: Arc<Placements>,
    /// True if the previous solution for the same key was reused.
    pub reused: bool,
}

struct H(blake3::Hasher);

impl H {
    fn u64(&mut self, v: u64) {
        self.0.update(&v.to_le_bytes());
    }
    fn f64(&mut self, v: f64) {
        self.u64((v + 0.0).to_bits());
    }
    fn tag(&mut self, t: u8) {
        self.0.update(&[t]);
    }
    fn t(&mut self, t: &Transform) {
        for v in t.to_cols_array() {
            self.f64(v);
        }
    }
    fn len(&mut self, n: usize) {
        self.u64(u64::try_from(n).unwrap_or(u64::MAX));
    }
    fn path(&mut self, p: &[crate::id::OccurrenceId]) {
        self.len(p.len());
        for o in p {
            self.u64(o.0);
        }
    }
    fn opt(&mut self, v: Option<f64>) {
        match v {
            Some(x) => {
                self.tag(1);
                self.f64(x);
            }
            None => self.tag(0),
        }
    }
    fn joint(&mut self, j: &JointEval) {
        self.tag(j.kind as u8);
        self.tag(j.motion_axis as u8);
        self.tag(j.slide_axis.map_or(9, |a| a as u8));
        self.path(&j.a_path);
        self.t(&j.a);
        self.path(&j.b_path);
        self.t(&j.b);
        self.len(j.limits.len());
        for (s, l) in &j.limits {
            self.tag(*s as u8);
            self.opt(l.min);
            self.opt(l.max);
            self.opt(l.rest);
        }
    }
    fn state(&mut self, s: Option<&JointState>) {
        match s {
            None => self.tag(0),
            Some(s) => {
                self.tag(1);
                self.len(s.values.len());
                for (v, x) in &s.values {
                    self.tag(*v as u8);
                    self.f64(*x);
                }
            }
        }
    }
}

/// The stage key (note §7 step 2).
fn stage_key(
    design: &Design,
    items: &[(FeatureId, ComponentId, AsmItem)],
    seed: &Placements,
    states: &[Option<JointState>],
    opts: &SolveOptions,
) -> CacheKey {
    let mut h = H(blake3::Hasher::new());
    h.0.update(b"amg-doc/asm-stage/v1");
    h.f64(opts.tol);
    h.u64(u64::from(opts.max_iter));
    h.u64(u64::from(opts.limit_rounds));
    h.u64(seed.root().0);
    h.len(items.len());
    for ((f, c, item), st) in items.iter().zip(states) {
        h.u64(f.0);
        h.u64(c.0);
        match item {
            AsmItem::Joint(j) => {
                h.tag(1);
                h.joint(j);
            }
            AsmItem::RigidGroup(g) => {
                h.tag(2);
                h.len(g.members.len());
                for m in &g.members {
                    h.path(m);
                }
                h.len(g.relative.len());
                for r in &g.relative {
                    h.t(r);
                }
            }
            AsmItem::MotionLink(l) => {
                h.tag(3);
                h.u64(l.a.0.0);
                h.tag(l.a.1 as u8);
                h.u64(l.b.0.0);
                h.tag(l.b.1 as u8);
                h.f64(l.k);
                h.f64(l.c);
            }
        }
        h.state(st.as_ref());
    }
    h.len(seed.len());
    for (o, parent, comp, local) in seed.entries() {
        h.u64(o.0);
        h.u64(parent.0);
        h.u64(comp.0);
        h.t(&local);
        h.tag(u8::from(design.occurrence(o).is_some_and(|x| x.grounded)));
    }
    CacheKey(*h.0.finalize().as_bytes())
}

/// Runs the stage for `design` with the capture table at the marker (`table`), reusing the
/// solution kept in `cache` when the key is unchanged.
pub(crate) fn run_stage(
    design: &Design,
    table: &PositionTable,
    items: &[(FeatureId, ComponentId, AsmItem)],
    cache: &GeomCache,
) -> StageOutput {
    let seed = Placements::seeded(design, table);
    let opts = SolveOptions::default();
    let joint_seed = |f: FeatureId| -> Option<JointState> {
        design
            .pending_positions()
            .joint_state(f)
            .or_else(|| table.joint_state(f))
            .or_else(|| design.base_joint_state(f))
            .cloned()
    };
    let states: Vec<Option<JointState>> = items.iter().map(|(f, _, _)| joint_seed(*f)).collect();
    let key = stage_key(design, items, &seed, &states, &opts);
    if let Some(solution) = cache.asm_get(&key) {
        let placements = Arc::new(solution.placements.clone());
        return StageOutput {
            key,
            solution,
            placements,
            reused: true,
        };
    }
    let solution = if items.is_empty() {
        AsmSolution {
            placements: seed,
            states: Vec::new(),
            diagnostics: Vec::new(),
            dof: Vec::new(),
            stats: super::AsmStats::default(),
        }
    } else {
        solve_with(design, items, &seed, &opts, &joint_seed)
    };
    let solution = Arc::new(solution);
    cache.asm_put(key, Arc::clone(&solution));
    StageOutput {
        key,
        placements: Arc::new(solution.placements.clone()),
        solution,
        reused: false,
    }
}

/// The assembly stage for the current state of `design` (capture table at the marker),
/// public for benches and tools; recompute runs the same code. `items` come from
/// [`items_in_order`](super::items_in_order).
pub fn assembly_stage(
    design: &Design,
    items: &[(FeatureId, ComponentId, AsmItem)],
    cache: &GeomCache,
) -> StageOutput {
    let table = design.capture_table(design.timeline().marker());
    run_stage(design, &table, items, cache)
}
