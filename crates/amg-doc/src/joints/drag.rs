//! Joint-aware drag (ASM-04, S06 note §6.4) and drive (ASM-06's `drive` uses the same
//! machinery): per frame, a weighted minimum-norm step moves the grab toward the target inside
//! the null space of the constraint Jacobian, Newton steps restore the joints, limits clamp by
//! the active set.

use std::sync::Arc;

use amg_core::{Point3, Transform, Vec3};

use super::linalg::{self, Chol};
use super::solve::{ContextModel, FIXED, Hold, SolveOptions, System, SystemSolve};
use super::{AsmError, JointState, ValueSel};
use crate::assembly::{OccPath, Placements};
use crate::command::Command;
use crate::eval::Evaluated;
use crate::id::{FeatureId, OccurrenceId};
use crate::model::{Design, DesignMode};

/// Implemented by `amg-features::assembly::contact` (ASM-07).
pub trait ContactCheck: Send + Sync {
    /// First penetrating pair under `p`, in deterministic order, or `None`.
    fn penetrating(&self, p: &Placements) -> Option<(OccPath, OccPath)>;
}

/// Where the drag pulls.
#[derive(Copy, Clone, Debug)]
pub enum DragTarget {
    /// The grab point (world) toward this world point.
    Point(Point3),
    /// The grabbed occurrence path's world transform toward this one (triad gizmo).
    Pose(Transform),
}

/// Why a drag frame stopped short of the target.
#[derive(Clone, Debug, PartialEq)]
pub enum Stop {
    /// A joint value reached its limit.
    Limit(FeatureId, ValueSel),
    /// Two occurrences touched (ASM-07).
    Contact(OccPath, OccPath),
}

/// One drag frame: placements to display (overlay, no recompute).
#[derive(Clone, Debug)]
pub struct DragFrame {
    /// All placements, the dragged system moved.
    pub placements: Arc<Placements>,
    /// Set when a limit (or contact) stopped the motion.
    pub stopped: Option<Stop>,
    /// Remaining DOF of the dragged system.
    pub dof: u32,
}

/// A drag session over the system of the grabbed occurrence's connected component.
pub struct AsmDrag {
    model: ContextModel,
    sys: System,
    poses: Vec<Transform>,
    /// Drive holds (ASM-06) kept across frames.
    drives: Vec<Hold>,
    /// Slot of the grabbed cluster.
    grab_slot: usize,
    /// Grab point in the grabbed cluster root's coordinates.
    grab_local: Vec3,
    /// `world(grabbed) = ctx_world · P_root · rel_tail`.
    ctx_world: Transform,
    rel_tail: Transform,
    base: Arc<Placements>,
    mode: DesignMode,
    opts: SolveOptions,
    contact: Option<Arc<dyn ContactCheck>>,
    dof: u32,
}

impl std::fmt::Debug for AsmDrag {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("AsmDrag")
            .field("context", &self.model.comp)
            .field("slots", &self.sys.slots.len())
            .field("dof", &self.dof)
            .finish_non_exhaustive()
    }
}

/// Assembly items of the healthy nodes before the marker, in timeline order, with each node's
/// context: the input of the assembly stage and of [`AsmDrag`].
pub fn items_in_order(
    design: &Design,
    eval: &Evaluated,
) -> Vec<(FeatureId, crate::id::ComponentId, super::AsmItem)> {
    let tl = design.timeline();
    tl.nodes()
        .take(tl.marker())
        .filter_map(|n| eval.asm_item(n.id).map(|i| (n.id, n.context, i.clone())))
        .collect()
}

impl AsmDrag {
    /// Starts a drag of the occurrence path `grabbed` (from the root) picked at the world point
    /// `grab`. The dragged system is that of the deepest occurrence on the path that moves
    /// with joints in its parent component; an occurrence without joints moves freely (the
    /// top-level one of the path).
    ///
    /// # Errors
    /// [`AsmError::BadPath`] for an invalid path, [`AsmError::Grounded`] if the occurrence to
    /// move is grounded, [`AsmError::NoFreedom`] if it is fixed by joints.
    pub fn start(
        design: &Design,
        eval: &Evaluated,
        grabbed: &[OccurrenceId],
        grab: Point3,
    ) -> Result<AsmDrag, AsmError> {
        let base = Arc::clone(eval.placements());
        if grabbed.is_empty() || base.world(grabbed).is_none() {
            return Err(AsmError::BadPath);
        }
        let items = items_in_order(design, eval);
        let seed = |f: FeatureId| {
            eval.joint_state(f)
                .cloned()
                .or_else(|| design.joint_state(f).cloned())
        };
        let mut chosen = None;
        for k in (0..grabbed.len()).rev() {
            let o = grabbed[k];
            let ctx = base.parent_of(o).ok_or(AsmError::BadPath)?;
            let ctx_items: Vec<(FeatureId, &super::AsmItem)> = items
                .iter()
                .filter(|(_, c, _)| *c == ctx)
                .map(|(f, _, i)| (*f, i))
                .collect();
            let model = ContextModel::build_with(design, ctx, &ctx_items, &base, &seed, &[o]);
            let node = model.node_of(o).ok_or(AsmError::BadPath)?;
            let root = model.root[node];
            let sys = model
                .systems
                .iter()
                .find(|s| s.slots.contains(&root))
                .cloned();
            if k == 0 || sys.is_some() {
                if root == FIXED {
                    return Err(if design.occurrence(o).is_some_and(|x| x.grounded) {
                        AsmError::Grounded(o)
                    } else {
                        AsmError::NoFreedom
                    });
                }
                let sys = sys.unwrap_or_else(|| System {
                    slots: vec![root],
                    joints: Vec::new(),
                    links: Vec::new(),
                });
                chosen = Some((k, model, sys, node));
                break;
            }
        }
        let Some((k, model, sys, node)) = chosen else {
            return Err(AsmError::NoFreedom);
        };
        let o = grabbed[k];
        let ctx_world = base.world(&grabbed[..k]).ok_or(AsmError::BadPath)?;
        let comp = base.component_of(o).ok_or(AsmError::BadPath)?;
        let tail = base
            .relative(comp, &grabbed[k + 1..])
            .ok_or(AsmError::BadPath)?;
        let grab_slot = sys
            .slots
            .iter()
            .position(|r| *r == model.root[node])
            .ok_or(AsmError::BadPath)?;
        let s = SystemSolve::new(&model, &sys);
        let poses = s.poses.clone();
        let dof = s.dof();
        let grab_local = (ctx_world * poses[grab_slot])
            .inverse()
            .transform_point3(grab);
        let rel_tail = model.rel[node] * tail;
        Ok(AsmDrag {
            model,
            sys,
            poses,
            drives: Vec::new(),
            grab_slot,
            grab_local,
            ctx_world,
            rel_tail,
            base,
            mode: design.meta().mode,
            opts: SolveOptions::default(),
            contact: None,
            dof,
        })
    }

    /// Remaining DOF of the dragged system.
    pub fn dof(&self) -> u32 {
        self.dof
    }

    /// Occurrences the drag can move (every member of the dragged clusters), ascending.
    pub fn moving(&self) -> Vec<OccurrenceId> {
        let mut out: Vec<OccurrenceId> = self
            .model
            .nodes
            .iter()
            .enumerate()
            .filter(|(i, _)| self.sys.slots.contains(&self.model.root[i + 1]))
            .map(|(_, o)| *o)
            .collect();
        out.sort_unstable();
        out
    }

    fn solver(&self) -> SystemSolve<'_> {
        let mut s = SystemSolve::new(&self.model, &self.sys);
        s.poses.clone_from(&self.poses);
        s.holds.clone_from(&self.drives);
        s
    }

    /// Moves toward `target`; returns the frame to display.
    pub fn update(&mut self, target: DragTarget) -> DragFrame {
        self.step(Some(target))
    }

    /// ASM-06: drives one joint value to `to` (rad or mm) and keeps it there for later frames.
    pub fn drive(&mut self, joint: FeatureId, value: ValueSel, to: f64) -> DragFrame {
        if let Some(i) = self
            .model
            .joints
            .iter()
            .position(|j| j.feature == joint)
            .filter(|i| self.sys.joints.contains(i))
        {
            self.drives.retain(|h| !(h.joint == i && h.sel == value));
            self.drives.push(Hold {
                joint: i,
                sel: value,
                target: to,
            });
        }
        self.step(None)
    }

    /// ASM-07: stop at contact (`None`: off).
    pub fn set_contact(&mut self, check: Option<Arc<dyn ContactCheck>>) {
        self.contact = check;
    }

    /// Target rows (in scaled columns) for the grabbed slot: `(residuals, rows × n)`.
    fn target_rows(&self, s: &SystemSolve<'_>, target: DragTarget) -> (Vec<f64>, Vec<f64>) {
        let n = 6 * self.sys.slots.len();
        let l = self.model.l;
        let p = s.poses[self.grab_slot];
        let c = p.translation;
        let col = 6 * self.grab_slot;
        let mut f = Vec::new();
        let mut g = Vec::new();
        let mut row = |val: f64, gd: Vec3, gw: Vec3| {
            f.push(val);
            let mut r = vec![0.0; n];
            r[col..col + 3].copy_from_slice(&gd.to_array());
            r[col + 3..col + 6].copy_from_slice(&(gw / l).to_array());
            g.extend(r);
        };
        let axes = [Vec3::X, Vec3::Y, Vec3::Z];
        match target {
            DragTarget::Point(pt) => {
                let pc = self.ctx_world.inverse().transform_point3(pt);
                let q = p.transform_point3(self.grab_local);
                for e in axes {
                    row(e.dot(q - pc), e, (q - c).cross(e));
                }
            }
            DragTarget::Pose(t) => {
                let goal = self.ctx_world.inverse() * t * self.rel_tail.inverse();
                for e in axes {
                    row(e.dot(c - goal.translation), e, Vec3::ZERO);
                }
                let cur = [p.matrix3.x_axis, p.matrix3.y_axis, p.matrix3.z_axis];
                let tgt = [
                    goal.matrix3.x_axis,
                    goal.matrix3.y_axis,
                    goal.matrix3.z_axis,
                ];
                for e in axes {
                    let val: f64 = cur.iter().zip(&tgt).map(|(a, b)| a.cross(*b).dot(e)).sum();
                    let gw: Vec3 = cur.iter().zip(&tgt).map(|(a, b)| a.cross(b.cross(e))).sum();
                    row(0.5 * l * val, Vec3::ZERO, 0.5 * l * gw);
                }
            }
        }
        (f, g)
    }

    /// Merit of the current poses: squared target rows plus weighted squared joint rows.
    fn merit(&self, s: &SystemSolve<'_>, target: Option<DragTarget>) -> f64 {
        let fc: f64 = s.residual(true).iter().map(|v| v * v).sum();
        let ft: f64 = target.map_or(0.0, |t| {
            self.target_rows(s, t).0.iter().map(|v| v * v).sum()
        });
        ft + 100.0 * fc
    }

    /// Prioritised Levenberg–Marquardt steps: joints (and holds) by a minimum-norm Newton step,
    /// the target by a damped step in their null space; a step is kept only if it lowers the
    /// merit, so an unreachable target converges to the nearest reachable pose.
    fn converge(&self, s: &mut SystemSolve<'_>, target: Option<DragTarget>) {
        let max_abs = |f: &[f64]| f.iter().fold(0.0f64, |m, v| m.max(v.abs()));
        let l = self.model.l;
        let mut mu_rel = 1e-9;
        let mut merit = self.merit(s, target);
        for _ in 0..60 {
            let lin = s.linearize(true);
            let (n, m) = (lin.n, lin.m);
            let lambda = 1e-13 * linalg::max_row_norm2(&lin.j, m, n);
            let chol = if m > 0 {
                Chol::new(linalg::gram(&lin.j, m, n, lambda), m)
            } else {
                None
            };
            // Constraint step Δc = Jᵀ M⁻¹ (−F).
            let mut base = vec![0.0; n];
            if let Some(ch) = &chol {
                let mut y: Vec<f64> = lin.f.iter().map(|v| -v).collect();
                ch.solve(&mut y);
                base = linalg::jt_mul(&lin.j, m, n, &y);
            }
            let fc = max_abs(&lin.f);
            // H = G (I − Jᵀ M⁻¹ J) and the target's right-hand side.
            let projected = target.map(|t| {
                let (ft, g) = self.target_rows(s, t);
                let p = ft.len();
                let mut h = g.clone();
                if let Some(ch) = &chol {
                    for r in 0..p {
                        let gr = &g[r * n..(r + 1) * n];
                        let mut y = linalg::j_mul(&lin.j, m, n, gr);
                        ch.solve(&mut y);
                        let back = linalg::jt_mul(&lin.j, m, n, &y);
                        for (hv, b) in h[r * n..(r + 1) * n].iter_mut().zip(back) {
                            *hv -= b;
                        }
                    }
                }
                let gd = linalg::j_mul(&g, p, n, &base);
                let rhs: Vec<f64> = ft.iter().zip(&gd).map(|(f, d)| -f - d).collect();
                (h, rhs, p)
            });
            let mut accepted = false;
            let mut last = 0.0f64;
            while mu_rel <= 1e6 {
                let mut step = base.clone();
                if let Some((h, rhs, p)) = &projected {
                    let mu = mu_rel * linalg::max_row_norm2(h, *p, n);
                    if let Some(extra) = linalg::min_norm(h, *p, n, rhs, mu) {
                        for (s, e) in step.iter_mut().zip(extra) {
                            *s += e;
                        }
                    }
                }
                // Keep each iteration local (no branch jumps on a fast mouse); a part without
                // joints has no branches and moves in one step.
                let big = step.iter().fold(0.0f64, |m, v| m.max(v.abs()));
                let cap = 0.2 * l;
                if m > 0 && big > cap {
                    for v in &mut step {
                        *v *= cap / big;
                    }
                }
                last = if m > 0 { big.min(cap) } else { big };
                let before = s.poses.clone();
                s.retract(&step);
                let new = self.merit(s, target);
                if new <= merit || big <= 1e-12 * l {
                    merit = new;
                    mu_rel = (mu_rel * 0.1).max(1e-12);
                    accepted = true;
                    break;
                }
                s.poses = before;
                mu_rel *= 10.0;
            }
            // Converged: the joints hold and the step just taken was tiny (what is left is of
            // its square for a reachable target, or the least-squares optimum).
            if !accepted || (fc <= self.opts.tol && last <= 1e-9 * l) {
                break;
            }
        }
        // Final Newton projection onto the joints.
        s.lm(&self.opts, true);
    }

    fn step(&mut self, target: Option<DragTarget>) -> DragFrame {
        let previous = self.poses.clone();
        let mut s = self.solver();
        self.converge(&mut s, target);
        let mut stopped = None;
        for _ in 0..self.opts.limit_rounds {
            let v = s.violations();
            if v.is_empty() {
                break;
            }
            for (i, sel, _, bound) in v {
                if stopped.is_none() {
                    stopped = Some(Stop::Limit(self.model.joints[i].feature, sel));
                }
                s.holds.push(Hold {
                    joint: i,
                    sel,
                    target: bound,
                });
            }
            self.converge(&mut s, target);
        }
        let poses = s.poses.clone();
        // Keep the angles continuous: the next frame unwraps near this one.
        let refs: Vec<(usize, JointState)> = self
            .sys
            .joints
            .iter()
            .map(|&i| {
                let (a, b) = s.joint_frames(i);
                let pj = &self.model.joints[i];
                (i, super::joint_values(&pj.j, &a, &b, Some(&pj.reference)))
            })
            .collect();
        drop(s);
        self.poses = poses;
        for (i, st) in refs {
            self.model.joints[i].reference = st;
        }
        let mut placements = self.placements();
        if let Some(check) = &self.contact
            && let Some((x, y)) = check.penetrating(&placements)
        {
            self.poses = previous;
            placements = self.placements();
            stopped = Some(Stop::Contact(x, y));
        }
        DragFrame {
            placements: Arc::new(placements),
            stopped,
            dof: self.dof,
        }
    }

    /// Base placements with the dragged clusters at the current poses.
    fn placements(&self) -> Placements {
        let mut p = (*self.base).clone();
        for (o, t) in self.locals() {
            p.set_local(o, t);
        }
        p
    }

    /// Local transforms of every occurrence of the dragged clusters.
    fn locals(&self) -> Vec<(OccurrenceId, Transform)> {
        self.model
            .nodes
            .iter()
            .enumerate()
            .filter_map(|(i, o)| {
                let r = self.model.root[i + 1];
                let slot = self.sys.slots.iter().position(|x| *x == r)?;
                Some((*o, self.poses[slot] * self.model.rel[i + 1]))
            })
            .collect()
    }

    /// Ends the drag: applies rest values, then returns the commit — `SetPendingPositions` in
    /// history mode, `PlaceOccurrences` (a placement with joint states) in direct mode — with
    /// every occurrence that moved and the states of the dragged joints.
    pub fn finish(mut self) -> Command {
        let rests: Vec<Hold> = self
            .sys
            .joints
            .iter()
            .flat_map(|&i| {
                self.model.joints[i]
                    .j
                    .limits
                    .iter()
                    .filter_map(move |(sel, l)| {
                        l.rest.map(|r| Hold {
                            joint: i,
                            sel: *sel,
                            target: r,
                        })
                    })
            })
            .collect();
        if !rests.is_empty() {
            for h in rests {
                self.drives
                    .retain(|d| !(d.joint == h.joint && d.sel == h.sel));
                self.drives.push(h);
            }
            self.step(None);
        }
        let moves: Vec<(OccurrenceId, Transform)> = self
            .locals()
            .into_iter()
            .filter(|(o, t)| self.base.local(*o) != Some(*t))
            .collect();
        let s = self.solver();
        let mut joint_states: Vec<(FeatureId, JointState)> = self
            .sys
            .joints
            .iter()
            .map(|&i| {
                let (a, b) = s.joint_frames(i);
                let pj = &self.model.joints[i];
                (
                    pj.feature,
                    super::joint_values(&pj.j, &a, &b, Some(&pj.reference)),
                )
            })
            .collect();
        joint_states.sort_by_key(|(f, _)| *f);
        match self.mode {
            DesignMode::Direct => Command::PlaceOccurrences {
                moves,
                joint_states,
            },
            DesignMode::History => Command::SetPendingPositions {
                moves,
                joint_states,
            },
        }
    }
}
