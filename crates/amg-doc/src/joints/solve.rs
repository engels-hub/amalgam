//! The joint solver (ASM-04, S06 note §6): decomposition into contexts, rigid clusters and
//! connected components; damped minimum-norm Levenberg–Marquardt over SE(3) increments with
//! retraction, built on [`amg_sketch::solve::EquationSystem`]; limits by active set; DOF by
//! [`amg_sketch::solve::numeric_rank`]; per-joint diagnostics.

use std::collections::BTreeMap;

use amg_core::{Transform, Vec3};
use amg_sketch::solve::{EquationOwner, EquationSystem, numeric_rank};
use amg_sketch::{ConstraintId, ParamId};

use super::linalg;
use super::rows::{self, Block, Rows, Side};
use super::{AsmItem, JointEval, JointKind, JointState, ValueSel, joint_values};
use crate::assembly::{OccPath, Placements};
use crate::id::{ComponentId, FeatureId, OccurrenceId};
use crate::model::Design;

/// One solver finding about an assembly feature (note §6.3). Everything except
/// [`AsmIssue::Redundant`] becomes a `Health::Warning` on the feature's node.
#[derive(Clone, Debug, PartialEq)]
pub struct AsmDiagnostic {
    /// The joint, rigid group or motion link.
    pub feature: FeatureId,
    /// What is wrong.
    pub issue: AsmIssue,
}

/// Solver findings.
#[derive(Clone, Debug, PartialEq)]
pub enum AsmIssue {
    /// The system did not reach the tolerance; `residual` is the largest row of this feature
    /// (mm).
    NotConverged {
        /// Largest row, mm.
        residual: f64,
    },
    /// The feature conflicts with earlier ones; it is left unsatisfied and the earlier result
    /// stays (`residual`: its largest row, mm).
    Overconstrained {
        /// Largest row, mm.
        residual: f64,
    },
    /// Some rows repeat what earlier joints already fix (informational, no warning).
    Redundant,
    /// The joint holds with its z axes antiparallel.
    Flipped,
    /// A limit could not be met; `at` is the value reached.
    LimitViolated {
        /// The value.
        value: ValueSel,
        /// Where it ended.
        at: f64,
    },
    /// An occurrence path does not walk the tree from the feature's context (or both sides
    /// start with the same occurrence, or a link names a missing joint value).
    BadPath,
}

impl AsmIssue {
    /// The user-facing message.
    pub fn message(&self) -> String {
        match self {
            AsmIssue::NotConverged { residual } => {
                format!("joint not solved (residual {residual:.3e} mm)")
            }
            AsmIssue::Overconstrained { residual } => format!(
                "over-constrained: conflicts with earlier joints (off by {residual:.3e} mm)"
            ),
            AsmIssue::Redundant => "redundant with earlier joints".to_owned(),
            AsmIssue::Flipped => "joint holds with flipped axes".to_owned(),
            AsmIssue::LimitViolated { value, at } => {
                format!("limit of {value:?} not met (at {at})")
            }
            AsmIssue::BadPath => {
                "occurrence path is not valid in this joint's component".to_owned()
            }
        }
    }

    /// True for issues that turn the node's health into a warning.
    pub fn is_warning(&self) -> bool {
        !matches!(self, AsmIssue::Redundant)
    }
}

/// Solver settings (note §6.3).
#[derive(Clone, Debug)]
pub struct SolveOptions {
    /// Convergence: largest row ≤ `tol` (mm).
    pub tol: f64,
    /// Iteration cap per solve.
    pub max_iter: u32,
    /// Active-set rounds for limits.
    pub limit_rounds: u32,
}

impl Default for SolveOptions {
    fn default() -> SolveOptions {
        SolveOptions {
            tol: 1e-9,
            max_iter: 50,
            limit_rounds: 8,
        }
    }
}

/// Counters of one solve.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct AsmStats {
    /// Independent systems solved.
    pub systems: u32,
    /// Unknowns (6 per moving cluster).
    pub unknowns: u32,
    /// Rigid clusters of two or more occurrences (substituted, note §6.2).
    pub clusters: u32,
    /// LM iterations, all systems.
    pub iterations: u32,
}

/// Result of [`solve_assembly`].
#[derive(Clone, Debug)]
pub struct AsmSolution {
    /// Solved placements.
    pub placements: Placements,
    /// Unwrapped values of every joint that was evaluated, by feature id.
    pub states: Vec<(FeatureId, JointState)>,
    /// Findings, in item order.
    pub diagnostics: Vec<AsmDiagnostic>,
    /// Remaining DOF of the jointed occurrences of each context (sum over its systems),
    /// by component id.
    pub dof: Vec<(ComponentId, u32)>,
    /// Counters.
    pub stats: AsmStats,
}

/// Rows above this are a conflict, not a convergence issue (note §6.3).
pub(crate) const CONFLICT: f64 = 1e-6;

/// The assembly stage solve (note §6, §7): `items` in timeline order with each feature's
/// context; `seed` the placements to start from ([`Placements::from_design`] gives the
/// seeds of `design`). Joint states seed from [`Design::joint_state`].
pub fn solve_assembly(
    design: &Design,
    items: &[(FeatureId, ComponentId, AsmItem)],
    seed: &Placements,
    opts: &SolveOptions,
) -> AsmSolution {
    solve_with(design, items, seed, opts, &|f| {
        design.joint_state(f).cloned()
    })
}

/// [`solve_assembly`] with an explicit joint-state seed lookup.
pub(crate) fn solve_with(
    design: &Design,
    items: &[(FeatureId, ComponentId, AsmItem)],
    seed: &Placements,
    opts: &SolveOptions,
    joint_seed: &dyn Fn(FeatureId) -> Option<JointState>,
) -> AsmSolution {
    let mut out = AsmSolution {
        placements: seed.clone(),
        states: Vec::new(),
        diagnostics: Vec::new(),
        dof: Vec::new(),
        stats: AsmStats::default(),
    };
    for (ctx, ctx_items) in contexts(design, items, seed, &mut out.diagnostics) {
        let model = ContextModel::build(design, ctx, &ctx_items, &out.placements, joint_seed);
        let mut diags = model.diags.clone();
        out.stats.clusters += model.clusters;
        let mut dof = 0;
        let mut solved: BTreeMap<usize, Transform> = BTreeMap::new();
        for sys in &model.systems {
            let mut s = SystemSolve::new(&model, sys);
            out.stats.systems += 1;
            out.stats.unknowns += u32::try_from(6 * s.sys.slots.len()).unwrap_or(u32::MAX);
            s.solve(opts, &mut diags);
            out.stats.iterations += s.iterations;
            dof += s.dof();
            for (slot, root) in s.sys.slots.iter().enumerate() {
                solved.insert(*root, s.poses[slot]);
            }
        }
        model.write_back(&solved, &mut out.placements);
        out.states.extend(model.states(&solved, &mut diags));
        diags.sort_by_key(|d| model.item_order(d.feature));
        out.diagnostics.extend(diags);
        out.dof.push((ctx, dof));
    }
    out.states.sort_by_key(|(f, _)| *f);
    out.dof.sort_by_key(|(c, _)| *c);
    out
}

/// Groups `items` by context, deepest contexts first (then component id); items of contexts
/// that are not placed get `BadPath`.
#[allow(
    clippy::type_complexity,
    reason = "local grouping, read once by the caller"
)]
fn contexts<'i>(
    design: &Design,
    items: &'i [(FeatureId, ComponentId, AsmItem)],
    seed: &Placements,
    diags: &mut Vec<AsmDiagnostic>,
) -> Vec<(ComponentId, Vec<(FeatureId, &'i AsmItem)>)> {
    let mut by: BTreeMap<ComponentId, Vec<(FeatureId, &AsmItem)>> = BTreeMap::new();
    for (f, c, item) in items {
        by.entry(*c).or_default().push((*f, item));
    }
    let mut out: Vec<(usize, ComponentId, Vec<(FeatureId, &AsmItem)>)> = Vec::new();
    for (c, list) in by {
        let depth = if design.component(c).is_none() {
            None
        } else {
            seed.paths_of(c).iter().map(Vec::len).max()
        };
        match depth {
            Some(d) => out.push((d, c, list)),
            None => diags.extend(list.iter().map(|(f, _)| AsmDiagnostic {
                feature: *f,
                issue: AsmIssue::BadPath,
            })),
        }
    }
    out.sort_by(|a, b| b.0.cmp(&a.0).then(a.1.cmp(&b.1)));
    out.into_iter().map(|(_, c, l)| (c, l)).collect()
}

/// Node 0 of every context: the context component itself (fixed, identity pose).
pub(crate) const FIXED: usize = 0;

/// A joint side resolved in a context: node and the transform from the node's pose to the
/// (unturned) joint frame.
#[derive(Clone, Copy, Debug)]
pub(crate) struct NodeSide {
    pub node: usize,
    pub k: Transform,
}

/// A non-rigid joint of a context.
#[derive(Clone, Debug)]
pub(crate) struct PJoint {
    pub feature: FeatureId,
    pub j: JointEval,
    pub a: NodeSide,
    pub b: NodeSide,
    /// Unwrap reference (the seed state, else the wrapped values at the seed).
    pub reference: JointState,
}

impl PJoint {
    fn slide(&self) -> Vec3 {
        self.j.slide_dir()
    }
}

/// A motion link of a context.
#[derive(Clone, Debug)]
pub(crate) struct PLink {
    pub feature: FeatureId,
    pub a: (usize, ValueSel),
    pub b: (usize, ValueSel),
    pub k: f64,
    pub c: f64,
}

/// One connected component of moving clusters.
#[derive(Clone, Debug, Default)]
pub(crate) struct System {
    /// Cluster roots (nodes), ascending; slot `i` is `slots[i]`.
    pub slots: Vec<usize>,
    /// Indices into `ContextModel::joints`, item order.
    pub joints: Vec<usize>,
    /// Indices into `ContextModel::links`, item order.
    pub links: Vec<usize>,
}

/// The decomposed problem of one context (note §6.2).
#[derive(Clone, Debug)]
pub(crate) struct ContextModel {
    pub comp: ComponentId,
    /// `nodes[i]` is node `i + 1`.
    pub nodes: Vec<OccurrenceId>,
    /// Seed local transform per node (identity for node 0).
    pub seeds: Vec<Transform>,
    /// Cluster root of each node.
    pub root: Vec<usize>,
    /// Pose of each node in its root's pose: `P_n = P_root · rel[n]` (`P_FIXED = I`).
    pub rel: Vec<Transform>,
    pub joints: Vec<PJoint>,
    pub links: Vec<PLink>,
    pub systems: Vec<System>,
    pub diags: Vec<AsmDiagnostic>,
    /// Item feature ids in order (for sorting diagnostics).
    pub order: Vec<FeatureId>,
    /// Clusters of two or more nodes.
    pub clusters: u32,
    /// Length scale (mm).
    pub l: f64,
}

/// Largest difference between two transforms, the rotation part weighted by `l`.
fn transform_gap(a: &Transform, b: &Transform, l: f64) -> f64 {
    let dt = (a.translation - b.translation).abs().max_element();
    let dm = a
        .matrix3
        .to_cols_array()
        .iter()
        .zip(b.matrix3.to_cols_array())
        .map(|(x, y)| (x - y).abs())
        .fold(0.0, f64::max);
    dt.max(dm * l)
}

impl ContextModel {
    /// Prepares context `comp`: resolves paths against `p` (deeper contexts already solved),
    /// builds rigid clusters and connected components.
    pub fn build(
        design: &Design,
        comp: ComponentId,
        items: &[(FeatureId, &AsmItem)],
        p: &Placements,
        joint_seed: &dyn Fn(FeatureId) -> Option<JointState>,
    ) -> ContextModel {
        ContextModel::build_with(design, comp, items, p, joint_seed, &[])
    }

    /// [`build`](Self::build) with `extra` occurrences of `comp` as nodes even without joints
    /// (the drag's grabbed occurrence).
    #[allow(clippy::too_many_lines, reason = "one linear pass over the items")]
    pub fn build_with(
        design: &Design,
        comp: ComponentId,
        items: &[(FeatureId, &AsmItem)],
        p: &Placements,
        joint_seed: &dyn Fn(FeatureId) -> Option<JointState>,
        extra: &[OccurrenceId],
    ) -> ContextModel {
        let mut diags = Vec::new();
        let bad = |f: FeatureId, diags: &mut Vec<AsmDiagnostic>| {
            diags.push(AsmDiagnostic {
                feature: f,
                issue: AsmIssue::BadPath,
            });
        };
        let path_ok = |path: &OccPath| {
            design.is_valid_path(comp, path)
                && path.first().is_none_or(|o| p.parent_of(*o) == Some(comp))
        };
        // Nodes: first occurrences of every valid path.
        let mut occs: Vec<OccurrenceId> = Vec::new();
        let mut valid: Vec<bool> = Vec::new();
        for (_, item) in items {
            let paths: Vec<&OccPath> = match item {
                AsmItem::Joint(j) => vec![&j.a_path, &j.b_path],
                AsmItem::RigidGroup(g) => g.members.iter().collect(),
                AsmItem::MotionLink(_) => Vec::new(),
            };
            let ok = paths.iter().all(|q| path_ok(q));
            valid.push(ok);
            if ok {
                occs.extend(paths.iter().filter_map(|q| q.first().copied()));
            }
        }
        occs.extend(extra.iter().filter(|o| p.parent_of(**o) == Some(comp)));
        occs.sort_unstable();
        occs.dedup();
        let node_of = |o: OccurrenceId| occs.binary_search(&o).ok().map(|i| i + 1);
        let side = |path: &OccPath, frame: &Transform| -> Option<NodeSide> {
            match path.split_first() {
                None => Some(NodeSide {
                    node: FIXED,
                    k: *frame,
                }),
                Some((o, rest)) => {
                    let rest_t = p.relative(p.component_of(*o)?, rest)?;
                    Some(NodeSide {
                        node: node_of(*o)?,
                        k: rest_t * *frame,
                    })
                }
            }
        };
        let n = occs.len() + 1;
        let mut seeds = vec![Transform::IDENTITY; n];
        for (i, o) in occs.iter().enumerate() {
            seeds[i + 1] = p.local(*o).unwrap_or(Transform::IDENTITY);
        }
        // Length scale: extent of every frame origin at the seed (≥ 1 mm).
        let mut lo = Vec3::splat(f64::INFINITY);
        let mut hi = Vec3::splat(f64::NEG_INFINITY);
        let mut grow = |v: Vec3| {
            lo = lo.min(v);
            hi = hi.max(v);
        };
        for (it, (_, item)) in items.iter().enumerate() {
            if !valid[it] {
                continue;
            }
            if let AsmItem::Joint(j) = item {
                for s in [side(&j.a_path, &j.a), side(&j.b_path, &j.b)]
                    .into_iter()
                    .flatten()
                {
                    grow((seeds[s.node] * s.k).translation);
                }
            }
        }
        for s in &seeds[1..] {
            grow(s.translation);
        }
        let l = if lo.x.is_finite() {
            (hi - lo).length().max(1.0)
        } else {
            1.0
        };

        let mut m = ContextModel {
            comp,
            nodes: occs.clone(),
            seeds,
            root: (0..n).collect(),
            rel: vec![Transform::IDENTITY; n],
            joints: Vec::new(),
            links: Vec::new(),
            systems: Vec::new(),
            diags: Vec::new(),
            order: items.iter().map(|(f, _)| *f).collect(),
            clusters: 0,
            l,
        };
        let mut members: Vec<Vec<usize>> = (0..n).map(|i| vec![i]).collect();
        // Grounded occurrences join the fixed cluster at their seed.
        for (i, o) in occs.iter().enumerate() {
            if design.occurrence(*o).is_some_and(|x| x.grounded) {
                let rel = m.seeds[i + 1];
                let _ = m.merge(&mut members, FIXED, i + 1, rel);
            }
        }
        // Rigid joints and rigid groups (note §6.2 step 2), in item order.
        for (it, (f, item)) in items.iter().enumerate() {
            if !valid[it] {
                if !matches!(item, AsmItem::MotionLink(_)) {
                    bad(*f, &mut diags);
                }
                continue;
            }
            let edges: Option<Vec<(usize, usize, Transform)>> = match item {
                AsmItem::Joint(j) if j.kind == JointKind::Rigid => {
                    match (side(&j.a_path, &j.a), side(&j.b_path, &j.b)) {
                        (Some(a), Some(b)) => Some(vec![(a.node, b.node, a.k * b.k.inverse())]),
                        _ => None,
                    }
                }
                AsmItem::RigidGroup(g) => {
                    let s: Option<Vec<NodeSide>> = g
                        .members
                        .iter()
                        .map(|q| side(q, &Transform::IDENTITY))
                        .collect();
                    match s {
                        Some(s) if s.len() == g.relative.len() && !s.is_empty() => Some(
                            s.iter()
                                .zip(&g.relative)
                                .skip(1)
                                .map(|(si, r)| (s[0].node, si.node, s[0].k * *r * si.k.inverse()))
                                .collect(),
                        ),
                        _ => None,
                    }
                }
                _ => continue,
            };
            let Some(edges) = edges else {
                bad(*f, &mut diags);
                continue;
            };
            let mut worst = 0.0f64;
            for (a, b, rel) in edges {
                if let Err(gap) = m.merge(&mut members, a, b, rel) {
                    worst = worst.max(gap);
                }
            }
            if worst > CONFLICT {
                diags.push(AsmDiagnostic {
                    feature: *f,
                    issue: AsmIssue::Overconstrained { residual: worst },
                });
            }
        }
        m.clusters = u32::try_from(members.iter().filter(|v| v.len() > 1).count()).unwrap_or(0);
        m.follow_pending_members(design, &members);
        // Non-rigid joints and links.
        let mut joint_index: BTreeMap<FeatureId, usize> = BTreeMap::new();
        for (it, (f, item)) in items.iter().enumerate() {
            let AsmItem::Joint(j) = item else { continue };
            if !valid[it] || j.kind == JointKind::Rigid {
                continue;
            }
            let (Some(a), Some(b)) = (side(&j.a_path, &j.a), side(&j.b_path, &j.b)) else {
                bad(*f, &mut diags);
                continue;
            };
            if a.node == b.node && a.node != FIXED {
                bad(*f, &mut diags);
                continue;
            }
            let reference = joint_seed(*f).unwrap_or_else(|| {
                let pa = m.seeds[a.node] * a.k;
                let pb = m.seeds[b.node] * b.k;
                joint_values(j, &pa, &pb, None)
            });
            joint_index.insert(*f, m.joints.len());
            m.joints.push(PJoint {
                feature: *f,
                j: j.clone(),
                a,
                b,
                reference,
            });
        }
        for (f, item) in items {
            let AsmItem::MotionLink(link) = item else {
                continue;
            };
            let find = |(jf, sel): (FeatureId, ValueSel)| {
                let i = *joint_index.get(&jf)?;
                m.joints[i]
                    .j
                    .kind
                    .values()
                    .contains(&sel)
                    .then_some((i, sel))
            };
            match (find(link.a), find(link.b)) {
                (Some(a), Some(b)) if link.k.is_finite() && link.c.is_finite() => {
                    m.links.push(PLink {
                        feature: *f,
                        a,
                        b,
                        k: link.k,
                        c: link.c,
                    });
                }
                _ => bad(*f, &mut diags),
            }
        }
        // Joints inside one cluster: constant rows, checked once.
        let mut sys_root: Vec<usize> = (0..n).collect();
        fn find(r: &mut [usize], mut x: usize) -> usize {
            while r[x] != x {
                r[x] = r[r[x]];
                x = r[x];
            }
            x
        }
        let connect = |sys_root: &mut Vec<usize>, a: usize, b: usize| {
            let (ra, rb) = (find(sys_root, a), find(sys_root, b));
            if ra != rb {
                let (lo, hi) = (ra.min(rb), ra.max(rb));
                sys_root[hi] = lo;
            }
        };
        let mut in_system = vec![false; m.joints.len()];
        for (i, pj) in m.joints.iter().enumerate() {
            let (ra, rb) = (m.root[pj.a.node], m.root[pj.b.node]);
            if ra == rb {
                let r = m.rows_at(pj, &m.seeds_as_poses());
                let worst = r.iter().fold(0.0f64, |w, v| w.max(v.abs()));
                if worst > CONFLICT {
                    diags.push(AsmDiagnostic {
                        feature: pj.feature,
                        issue: AsmIssue::Overconstrained { residual: worst },
                    });
                }
                continue;
            }
            in_system[i] = true;
            if ra != FIXED && rb != FIXED {
                connect(&mut sys_root, ra, rb);
            }
        }
        let mut link_in = vec![false; m.links.len()];
        for (li, link) in m.links.iter().enumerate() {
            let (ja, jb) = (&m.joints[link.a.0], &m.joints[link.b.0]);
            let roots: Vec<usize> = [ja.a.node, ja.b.node, jb.a.node, jb.b.node]
                .iter()
                .map(|x| m.root[*x])
                .filter(|r| *r != FIXED)
                .collect();
            if roots.is_empty() {
                continue;
            }
            link_in[li] = true;
            for w in roots.windows(2) {
                connect(&mut sys_root, w[0], w[1]);
            }
        }
        // Systems: one per connected set of moving roots that has rows.
        let mut by_root: BTreeMap<usize, System> = BTreeMap::new();
        let moving = |x: usize| m.root[x] != FIXED;
        for (i, pj) in m.joints.iter().enumerate() {
            if !in_system[i] {
                continue;
            }
            let r = [pj.a.node, pj.b.node]
                .into_iter()
                .filter(|x| moving(*x))
                .map(|x| find(&mut sys_root, m.root[x]))
                .min();
            if let Some(r) = r {
                by_root.entry(r).or_default().joints.push(i);
            }
        }
        for (li, link) in m.links.iter().enumerate() {
            if !link_in[li] {
                continue;
            }
            let (ja, jb) = (&m.joints[link.a.0], &m.joints[link.b.0]);
            let r = [ja.a.node, ja.b.node, jb.a.node, jb.b.node]
                .into_iter()
                .filter(|x| moving(*x))
                .map(|x| find(&mut sys_root, m.root[x]))
                .min();
            if let Some(r) = r {
                by_root.entry(r).or_default().links.push(li);
            }
        }
        for x in 1..n {
            if m.root[x] == x {
                let r = find(&mut sys_root, x);
                if let Some(s) = by_root.get_mut(&r) {
                    s.slots.push(x);
                }
            }
        }
        m.systems = by_root
            .into_values()
            .filter(|s| !s.slots.is_empty())
            .collect();
        m.diags = diags;
        m
    }

    /// Merges the cluster of `b` into the one of `a` with `P_b = P_a · rel` (the cluster with
    /// the smaller root keeps it, so the fixed node stays a root). `Err(gap)` if they are
    /// already one cluster and `rel` disagrees.
    fn merge(
        &mut self,
        members: &mut [Vec<usize>],
        a: usize,
        b: usize,
        rel: Transform,
    ) -> Result<(), f64> {
        let (ra, rb) = (self.root[a], self.root[b]);
        let (ta, tb) = (self.rel[a], self.rel[b]);
        if ra == rb {
            let gap = transform_gap(&(ta * rel), &tb, self.l);
            return if gap > CONFLICT { Err(gap) } else { Ok(()) };
        }
        let (keep, gone, t) = if ra < rb {
            // P_rb = P_ra · ta · rel · tb⁻¹
            (ra, rb, ta * rel * tb.inverse())
        } else {
            // P_ra = P_rb · tb · rel⁻¹ · ta⁻¹
            (rb, ra, tb * rel.inverse() * ta.inverse())
        };
        let moved = std::mem::take(&mut members[gone]);
        for x in &moved {
            self.root[*x] = keep;
            self.rel[*x] = t * self.rel[*x];
        }
        members[keep].extend(moved);
        members[keep].sort_unstable();
        Ok(())
    }

    /// ASM-05: a moving cluster follows a member that was moved on its own. A cluster is one
    /// unknown seeded from its root (its lowest node). When the Move tool moved another member
    /// of a rigid group (or of rigidly joined occurrences), that member's pending seed
    /// disagrees with the cluster (beyond 1e-9 mm); the root's seed is then taken from it, so
    /// the whole cluster moves with it instead of snapping back. It applies when the root has
    /// no pending move (first move of a member), or when it is the only pending member that
    /// disagrees while at least two pending members (the root among them) still agree (a move
    /// after a drag that left every member pending). Otherwise the root's seed wins.
    fn follow_pending_members(&mut self, design: &Design, members: &[Vec<usize>]) {
        const GAP: f64 = 1e-9;
        let pending = design.pending_positions();
        for (r, group) in members.iter().enumerate() {
            if r == FIXED || group.len() < 2 || self.root[r] != r {
                continue;
            }
            let is_pending = |x: usize| pending.get(self.nodes[x - 1]).is_some();
            let mut agree = 0usize;
            let mut odd = Vec::new();
            for &x in group {
                if x == FIXED || !is_pending(x) {
                    continue;
                }
                let implied = self.seeds[r] * self.rel[x];
                if x == r || transform_gap(&implied, &self.seeds[x], self.l) <= GAP {
                    agree += 1;
                } else {
                    odd.push(x);
                }
            }
            let follow = match odd.as_slice() {
                [] => None,
                [x, ..] if !is_pending(r) => Some(*x),
                [x] if agree >= 2 => Some(*x),
                _ => None,
            };
            if let Some(x) = follow {
                self.seeds[r] = self.seeds[x] * self.rel[x].inverse();
            }
        }
    }

    /// Root poses at the seed: `P_root = seed(root)` (identity for the fixed node).
    pub fn seeds_as_poses(&self) -> Vec<Transform> {
        (0..self.root.len())
            .map(|x| {
                if x == FIXED {
                    Transform::IDENTITY
                } else {
                    self.seeds[x]
                }
            })
            .collect()
    }

    /// Pose of `node` for the root poses `root_pose` (indexed by node).
    fn pose_with(&self, node: usize, root_pose: &dyn Fn(usize) -> Transform) -> Transform {
        let r = self.root[node];
        if r == FIXED {
            self.rel[node]
        } else {
            root_pose(r) * self.rel[node]
        }
    }

    /// The note §5.2 rows of `pj` for root poses indexed by node.
    fn rows_at(&self, pj: &PJoint, poses: &[Transform]) -> Vec<f64> {
        let f = |x: usize| poses[x];
        let a = self.pose_with(pj.a.node, &f) * pj.a.k;
        let b = self.pose_with(pj.b.node, &f) * pj.b.k;
        super::residuals(&pj.j, &a, &b, self.l)
    }

    /// Node of occurrence `o`.
    pub fn node_of(&self, o: OccurrenceId) -> Option<usize> {
        self.nodes.binary_search(&o).ok().map(|i| i + 1)
    }

    /// Position of `feature` in the item order.
    pub fn item_order(&self, feature: FeatureId) -> usize {
        self.order
            .iter()
            .position(|f| *f == feature)
            .unwrap_or(usize::MAX)
    }

    /// Root pose for node `r` from the solved systems, else the seed.
    fn solved_root(&self, solved: &BTreeMap<usize, Transform>, r: usize) -> Transform {
        solved.get(&r).copied().unwrap_or(self.seeds[r])
    }

    /// Writes every node's solved local transform into `p`, keeping the seed's bits where it
    /// already agrees (no churn for satisfied joints).
    pub fn write_back(&self, solved: &BTreeMap<usize, Transform>, p: &mut Placements) {
        for (i, o) in self.nodes.iter().enumerate() {
            let node = i + 1;
            let pose = self.pose_with(node, &|r| self.solved_root(solved, r));
            // The incoming placement (a cluster root's seed may have been moved to follow a
            // member, ASM-05).
            let seed = p.local(*o).unwrap_or(self.seeds[node]);
            let scale = 1.0 + seed.translation.abs().max_element();
            if transform_gap(&pose, &seed, 1.0) > 1e-13 * scale {
                p.set_local(*o, pose);
            }
        }
    }

    /// Unwrapped values of every non-rigid joint at the solution, and `Flipped` checks.
    pub fn states(
        &self,
        solved: &BTreeMap<usize, Transform>,
        diags: &mut Vec<AsmDiagnostic>,
    ) -> Vec<(FeatureId, JointState)> {
        let f = |r: usize| self.solved_root(solved, r);
        self.joints
            .iter()
            .map(|pj| {
                let a = self.pose_with(pj.a.node, &f) * pj.a.k;
                let b = self.pose_with(pj.b.node, &f) * pj.b.k;
                if pj.j.kind != JointKind::Ball {
                    let q = pj.j.motion_axis.turn();
                    let (za, zb) = ((a * q).matrix3.z_axis, (b * q).matrix3.z_axis);
                    if za.dot(zb) < 0.0 {
                        diags.push(AsmDiagnostic {
                            feature: pj.feature,
                            issue: AsmIssue::Flipped,
                        });
                    }
                }
                (pj.feature, joint_values(&pj.j, &a, &b, Some(&pj.reference)))
            })
            .collect()
    }
}

/// An extra equality row: `value(sel)` of joint `joint` (index into `ContextModel::joints`)
/// held at `target` (limit bound, drive, rest).
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Hold {
    pub joint: usize,
    pub sel: ValueSel,
    pub target: f64,
}

/// What a row of the linearised system belongs to.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum RowOwner {
    Joint(usize),
    Link(usize),
    Hold(usize),
}

/// A linearised system: residuals `f`, Jacobian `j` (row-major, ω columns scaled by `1/L`)
/// and the owner of each block.
pub(crate) struct Linear {
    pub f: Vec<f64>,
    pub j: Vec<f64>,
    pub m: usize,
    pub n: usize,
    pub blocks: Vec<(RowOwner, std::ops::Range<usize>)>,
}

/// Working state of one system.
pub(crate) struct SystemSolve<'m> {
    pub model: &'m ContextModel,
    pub sys: System,
    /// Root pose per slot.
    pub poses: Vec<Transform>,
    /// Slot of each node root (`None`: fixed or not in this system).
    slot_of: BTreeMap<usize, usize>,
    /// Joints / links left out (leave-one-out).
    pub skip_joints: Vec<usize>,
    pub skip_links: Vec<usize>,
    /// Active holds (limits, drives).
    pub holds: Vec<Hold>,
    /// Slots held at their pose (columns dropped) in the first solve phase.
    pub frozen: Vec<bool>,
    pub iterations: u32,
}

impl<'m> SystemSolve<'m> {
    pub fn new(model: &'m ContextModel, sys: &System) -> SystemSolve<'m> {
        let poses = sys.slots.iter().map(|r| model.seeds[*r]).collect();
        let slot_of = sys.slots.iter().enumerate().map(|(i, r)| (*r, i)).collect();
        SystemSolve {
            model,
            frozen: vec![false; sys.slots.len()],
            sys: sys.clone(),
            poses,
            slot_of,
            skip_joints: Vec::new(),
            skip_links: Vec::new(),
            holds: Vec::new(),
            iterations: 0,
        }
    }

    /// Pose of a node for the current slot poses.
    pub fn node_pose(&self, node: usize) -> Transform {
        let r = self.model.root[node];
        match self.slot_of.get(&r) {
            Some(s) => self.poses[*s] * self.model.rel[node],
            None if r == FIXED => self.model.rel[node],
            None => self.model.seeds[r] * self.model.rel[node],
        }
    }

    /// The slot moving `node`, if any.
    pub fn slot(&self, node: usize) -> Option<usize> {
        self.slot_of.get(&self.model.root[node]).copied()
    }

    /// Side of a joint: its turned frame and slot.
    fn side(&self, ns: &NodeSide, j: &JointEval) -> Side {
        Side {
            slot: self.slot(ns.node),
            frame: self.node_pose(ns.node) * ns.k * j.motion_axis.turn(),
        }
    }

    /// Frames (unturned, context space) of joint `i`.
    pub fn joint_frames(&self, i: usize) -> (Transform, Transform) {
        let pj = &self.model.joints[i];
        (
            self.node_pose(pj.a.node) * pj.a.k,
            self.node_pose(pj.b.node) * pj.b.k,
        )
    }

    /// Current unwrapped value of joint `i`.
    pub fn value(&self, i: usize, sel: ValueSel) -> f64 {
        let pj = &self.model.joints[i];
        let (a, b) = self.joint_frames(i);
        let s = joint_values(&pj.j, &a, &b, Some(&pj.reference));
        s.values
            .iter()
            .find(|(v, _)| *v == sel)
            .map_or(0.0, |(_, x)| *x)
    }

    /// Builds the residual block of `rows` over `sides`.
    fn block(&self, rows: Rows, sides: Vec<Side>) -> Block {
        // Local slots: distinct global slots in first-seen order.
        let mut local: Vec<usize> = Vec::new();
        let sides: Vec<Side> = sides
            .into_iter()
            .map(|s| Side {
                slot: s.slot.map(|g| {
                    local.iter().position(|x| *x == g).unwrap_or_else(|| {
                        local.push(g);
                        local.len() - 1
                    })
                }),
                frame: s.frame,
            })
            .collect();
        let params = local
            .iter()
            .flat_map(|g| (0..6).map(move |i| ParamId(u32::try_from(6 * g + i).unwrap_or(0))))
            .collect();
        let centres = local.iter().map(|g| self.poses[*g].translation).collect();
        Block {
            rows,
            sides,
            params,
            centres,
            l: self.model.l,
        }
    }

    /// The equation system at the current poses (joints, links, holds; skipped ones left out).
    pub fn system(&self, with_holds: bool) -> (EquationSystem, Vec<RowOwner>) {
        let mut sys = EquationSystem::new();
        let mut owners = Vec::new();
        let mut push = |owner: RowOwner, b: Block| {
            let id = ConstraintId(u32::try_from(owners.len()).unwrap_or(u32::MAX));
            owners.push(owner);
            sys.push(EquationOwner::Constraint(id), Box::new(b));
        };
        for &i in &self.sys.joints {
            if self.skip_joints.contains(&i) {
                continue;
            }
            let pj = &self.model.joints[i];
            let b = self.block(
                Rows::Joint {
                    kind: pj.j.kind,
                    slide: pj.slide(),
                },
                vec![self.side(&pj.a, &pj.j), self.side(&pj.b, &pj.j)],
            );
            push(RowOwner::Joint(i), b);
        }
        for &li in &self.sys.links {
            if self.skip_links.contains(&li) {
                continue;
            }
            let link = &self.model.links[li];
            let (ja, jb) = (&self.model.joints[link.a.0], &self.model.joints[link.b.0]);
            let b = self.block(
                Rows::Link {
                    a: (link.a.1, ja.slide(), self.value(link.a.0, link.a.1)),
                    b: (link.b.1, jb.slide(), self.value(link.b.0, link.b.1)),
                    k: link.k,
                    c: link.c,
                },
                vec![
                    self.side(&ja.a, &ja.j),
                    self.side(&ja.b, &ja.j),
                    self.side(&jb.a, &jb.j),
                    self.side(&jb.b, &jb.j),
                ],
            );
            push(RowOwner::Link(li), b);
        }
        if with_holds {
            for (hi, h) in self.holds.iter().enumerate() {
                let pj = &self.model.joints[h.joint];
                if !self.sys.joints.contains(&h.joint) {
                    continue;
                }
                let b = self.block(
                    Rows::Value {
                        sel: h.sel,
                        slide: pj.slide(),
                        target: h.target,
                    },
                    vec![self.side(&pj.a, &pj.j), self.side(&pj.b, &pj.j)],
                );
                push(RowOwner::Hold(hi), b);
            }
        }
        (sys, owners)
    }

    /// Residuals and Jacobian at the current poses (ω columns scaled by `1/L`).
    pub fn linearize(&self, with_holds: bool) -> Linear {
        let (sys, owners) = self.system(with_holds);
        let n = 6 * self.sys.slots.len();
        let m = sys.rows();
        let x = vec![0.0; n];
        let mut f = vec![0.0; m];
        sys.eval(&x, &mut f);
        let mut j = vec![0.0; m * n];
        sys.jacobian_dense(&x, &mut j);
        let inv_l = 1.0 / self.model.l;
        for r in 0..m {
            for s in 0..self.sys.slots.len() {
                if self.frozen[s] {
                    j[r * n + 6 * s..r * n + 6 * s + 6].fill(0.0);
                    continue;
                }
                for c in 3..6 {
                    j[r * n + 6 * s + c] *= inv_l;
                }
            }
        }
        let blocks = owners
            .into_iter()
            .enumerate()
            .map(|(i, o)| (o, sys.row_range(i)))
            .collect();
        Linear { f, j, m, n, blocks }
    }

    /// Residuals only.
    pub fn residual(&self, with_holds: bool) -> Vec<f64> {
        let (sys, _) = self.system(with_holds);
        let x = vec![0.0; 6 * self.sys.slots.len()];
        let mut f = vec![0.0; sys.rows()];
        sys.eval(&x, &mut f);
        f
    }

    /// Applies a step in scaled coordinates (`δ`, `L·ω`) to the poses (retraction).
    pub fn retract(&mut self, step: &[f64]) {
        let inv_l = 1.0 / self.model.l;
        for (s, pose) in self.poses.iter_mut().enumerate() {
            let v = &step[6 * s..6 * s + 6];
            let d = Vec3::new(v[0], v[1], v[2]);
            let w = Vec3::new(v[3], v[4], v[5]) * inv_l;
            *pose = rows::apply_increment(pose, pose.translation, d, w);
        }
    }

    /// Damped minimum-norm Levenberg–Marquardt to `tol`. Returns the largest final row.
    pub fn lm(&mut self, opts: &SolveOptions, with_holds: bool) -> f64 {
        let norm2 = |f: &[f64]| f.iter().map(|v| v * v).sum::<f64>();
        let max_abs = |f: &[f64]| f.iter().fold(0.0f64, |m, v| m.max(v.abs()));
        let mut lambda_rel = 1e-12;
        let mut iter = 0;
        let mut lin = self.linearize(with_holds);
        let mut polished = false;
        loop {
            let r = max_abs(&lin.f);
            // After iterating, one more step polishes a just-converged result well below the
            // tolerance (quadratic convergence); a satisfied seed is left untouched.
            let polish = iter > 0 && !polished && r > 1e-3 * opts.tol;
            if (r <= opts.tol && !polish) || iter >= opts.max_iter {
                return r;
            }
            if r <= opts.tol {
                polished = true;
            }
            iter += 1;
            self.iterations += 1;
            let lambda = lambda_rel * linalg::max_row_norm2(&lin.j, lin.m, lin.n);
            let rhs: Vec<f64> = lin.f.iter().map(|v| -v).collect();
            let Some(step) = linalg::min_norm(&lin.j, lin.m, lin.n, &rhs, lambda) else {
                lambda_rel *= 100.0;
                continue;
            };
            let before = self.poses.clone();
            self.retract(&step);
            let f_new = self.residual(with_holds);
            if norm2(&f_new) < norm2(&lin.f) {
                lambda_rel = (lambda_rel * 0.1).max(1e-15);
                lin = self.linearize(with_holds);
            } else {
                self.poses = before;
                lambda_rel *= 100.0;
                if lambda_rel > 1e8 {
                    return r;
                }
            }
        }
    }

    /// Joint values outside their limits (not already held): `(joint, sel, value, bound)`.
    pub fn violations(&self) -> Vec<(usize, ValueSel, f64, f64)> {
        let mut out = Vec::new();
        for &i in &self.sys.joints {
            if self.skip_joints.contains(&i) {
                continue;
            }
            let pj = &self.model.joints[i];
            for (sel, lim) in &pj.j.limits {
                if self.holds.iter().any(|h| h.joint == i && h.sel == *sel) {
                    continue;
                }
                let v = self.value(i, *sel);
                let eps = 1e-9;
                if let Some(lo) = lim.min
                    && v < lo - eps
                {
                    out.push((i, *sel, v, lo));
                } else if let Some(hi) = lim.max
                    && v > hi + eps
                {
                    out.push((i, *sel, v, hi));
                }
            }
        }
        out
    }

    /// Solve with the limit active set; returns the largest final row.
    pub fn solve_limited(&mut self, opts: &SolveOptions, diags: &mut Vec<AsmDiagnostic>) -> f64 {
        let mut r = self.lm(opts, true);
        for round in 0..=opts.limit_rounds {
            let v = self.violations();
            if v.is_empty() {
                break;
            }
            if round == opts.limit_rounds {
                for (i, sel, at, _) in v {
                    diags.push(AsmDiagnostic {
                        feature: self.model.joints[i].feature,
                        issue: AsmIssue::LimitViolated { value: sel, at },
                    });
                }
                break;
            }
            for (i, sel, _, bound) in v {
                self.holds.push(Hold {
                    joint: i,
                    sel,
                    target: bound,
                });
            }
            r = self.lm(opts, true);
        }
        r
    }

    /// Starts from aligned frames (note §5.2): a joint whose turned z axes are opposed at the
    /// seed (a joint added without the dialog's snap) turns its moving side 180° about that
    /// side's frame x axis through the frame origin, "from" side first. The rows alone are
    /// also satisfied by opposed axes, so without this the solve would keep them flipped.
    pub fn align_flipped(&mut self) {
        for k in 0..self.sys.joints.len() {
            let i = self.sys.joints[k];
            let pj = &self.model.joints[i];
            if pj.j.kind == JointKind::Ball {
                continue;
            }
            let q = pj.j.motion_axis.turn();
            let (a, b) = self.joint_frames(i);
            let (a, b) = (a * q, b * q);
            if a.matrix3.z_axis.dot(b.matrix3.z_axis) >= 0.0 {
                continue;
            }
            let (slot, f) = match (self.slot(pj.b.node), self.slot(pj.a.node)) {
                (Some(s), _) => (s, b),
                (None, Some(s)) => (s, a),
                (None, None) => continue,
            };
            let o = f.translation;
            let flip = Transform::from_translation(o)
                * Transform::from_axis_angle(f.matrix3.x_axis, std::f64::consts::PI)
                * Transform::from_translation(-o);
            self.poses[slot] = flip * self.poses[slot];
        }
    }

    /// Solves the system: LM, limits, leave-one-out for conflicts, per-joint findings.
    pub fn solve(&mut self, opts: &SolveOptions, diags: &mut Vec<AsmDiagnostic>) {
        self.align_flipped();
        let start = self.poses.clone();
        // Phase 1 (Fusion: a joint moves its "from" side): clusters that are never the "from"
        // side of a joint here stay at their seeds if the rest can satisfy the joints alone.
        let anchors: Vec<bool> = self
            .sys
            .slots
            .iter()
            .map(|root| {
                !self
                    .sys
                    .joints
                    .iter()
                    .any(|i| self.model.root[self.model.joints[*i].b.node] == *root)
            })
            .collect();
        if anchors.iter().any(|a| *a) && anchors.iter().any(|a| !*a) {
            self.frozen = anchors;
            let mut local = Vec::new();
            let r = self.solve_limited(opts, &mut local);
            self.frozen = vec![false; self.sys.slots.len()];
            if r <= opts.tol {
                diags.extend(local);
                self.report_redundant(diags);
                return;
            }
            self.poses.clone_from(&start);
            self.holds.clear();
        }
        let mut local = Vec::new();
        let r = self.solve_limited(opts, &mut local);
        if r > CONFLICT {
            // Leave one out, latest first (note §6.3): the first feature whose removal lets the
            // rest converge is the conflicting one.
            let mut owners: Vec<RowOwner> = self
                .sys
                .joints
                .iter()
                .map(|i| RowOwner::Joint(*i))
                .chain(self.sys.links.iter().map(|i| RowOwner::Link(*i)))
                .collect();
            owners.sort_by_key(|o| {
                std::cmp::Reverse(self.model.item_order(match o {
                    RowOwner::Joint(i) => self.model.joints[*i].feature,
                    RowOwner::Link(i) => self.model.links[*i].feature,
                    RowOwner::Hold(_) => FeatureId(0),
                }))
            });
            let full = self.poses.clone();
            for o in owners {
                let mut trial = SystemSolve::new(self.model, &self.sys);
                trial.poses.clone_from(&start);
                match o {
                    RowOwner::Joint(i) => trial.skip_joints.push(i),
                    RowOwner::Link(i) => trial.skip_links.push(i),
                    RowOwner::Hold(_) => continue,
                }
                let mut trial_diags = Vec::new();
                let tr = trial.solve_limited(opts, &mut trial_diags);
                self.iterations += trial.iterations;
                if tr <= opts.tol {
                    let feature = match o {
                        RowOwner::Joint(i) => self.model.joints[i].feature,
                        RowOwner::Link(i) => self.model.links[i].feature,
                        RowOwner::Hold(_) => continue,
                    };
                    // Its rows at the adopted solution.
                    self.poses = trial.poses.clone();
                    self.holds = trial.holds.clone();
                    let worst = self.owner_residual(o).max(r);
                    diags.push(AsmDiagnostic {
                        feature,
                        issue: AsmIssue::Overconstrained { residual: worst },
                    });
                    diags.extend(trial_diags);
                    self.skip_joints = trial.skip_joints;
                    self.skip_links = trial.skip_links;
                    self.report_redundant(diags);
                    return;
                }
            }
            self.poses = full;
        }
        diags.extend(local);
        if r > opts.tol {
            // Joints whose rows still miss.
            let lin = self.linearize(true);
            for (owner, range) in &lin.blocks {
                let worst = lin.f[range.clone()]
                    .iter()
                    .fold(0.0f64, |m, v| m.max(v.abs()));
                if worst > opts.tol {
                    let feature = match owner {
                        RowOwner::Joint(i) => self.model.joints[*i].feature,
                        RowOwner::Link(i) => self.model.links[*i].feature,
                        RowOwner::Hold(h) => self.model.joints[self.holds[*h].joint].feature,
                    };
                    diags.push(AsmDiagnostic {
                        feature,
                        issue: AsmIssue::NotConverged { residual: worst },
                    });
                }
            }
        }
        self.report_redundant(diags);
    }

    /// Largest row of one owner at the current poses (all its rows, including skipped).
    fn owner_residual(&self, o: RowOwner) -> f64 {
        let mut copy = SystemSolve::new(self.model, &self.sys);
        copy.poses.clone_from(&self.poses);
        let lin = copy.linearize(false);
        lin.blocks
            .iter()
            .filter(|(w, _)| *w == o)
            .flat_map(|(_, r)| lin.f[r.clone()].iter())
            .fold(0.0f64, |m, v| m.max(v.abs()))
    }

    /// `Redundant` for joints whose rows depend on earlier rows (informational).
    fn report_redundant(&self, diags: &mut Vec<AsmDiagnostic>) {
        let lin = self.linearize(false);
        if lin.m == 0 || numeric_rank(&lin.j, lin.m, lin.n) == lin.m {
            return;
        }
        let independent = linalg::incremental_rank(&lin.j, lin.m, lin.n);
        for (owner, range) in &lin.blocks {
            if independent[range.clone()].iter().all(|x| *x) {
                continue;
            }
            let feature = match owner {
                RowOwner::Joint(i) => self.model.joints[*i].feature,
                RowOwner::Link(i) => self.model.links[*i].feature,
                RowOwner::Hold(_) => continue,
            };
            diags.push(AsmDiagnostic {
                feature,
                issue: AsmIssue::Redundant,
            });
        }
    }

    /// Remaining DOF: unknowns minus the rank of the joint and link rows (note §6.3).
    pub fn dof(&self) -> u32 {
        let lin = self.linearize(false);
        let rank = numeric_rank(&lin.j, lin.m, lin.n);
        u32::try_from(lin.n.saturating_sub(rank)).unwrap_or(u32::MAX)
    }
}
