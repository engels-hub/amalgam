//! Fusion-style precheck of a generative study (GEN-01): what is missing or out of range
//! before Generate, as diagnostics with stable [`codes`] names. Pure and cheap (stored boxes
//! only, no tessellation), so the UI can run it on every edit.

use std::collections::BTreeSet;

use amg_doc::{BodyGeom, BodyId, Design, Evaluated};
use amg_fem::model::{Constraint, Load};
use amg_fem::{FemDiagnostic, Severity};
use amg_topopt::fe::{dof_vector_bytes, estimate_bytes};
use amg_topopt::grid::MAX_VOXELS;
use amg_topopt::opt::{MAX_OVERHANG_DEG, MIN_OVERHANG_DEG, Manufacturing, Objective};

use super::{GenKind, GenStudy, MAX_SYMMETRY_PLANES, SymmetryIssue, codes};
use crate::sim::{SimRef, body_label};

/// What the voxel model may use: the precheck refuses a study whose memory estimate
/// (`amg_topopt::fe::estimate_bytes`, note §5.6) exceeds `total`, or whose largest buffer
/// exceeds `max_buffer`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct MemoryBudget {
    /// Bytes the model may use in total; `None` = unknown (no total check).
    pub total: Option<u64>,
    /// Largest single buffer, bytes; `None` = no limit.
    pub max_buffer: Option<u64>,
    /// Bytes per real of the solver vectors: 4 (f32) or 8 (f64).
    pub real_bytes: u32,
}

impl MemoryBudget {
    /// Share of device (or host) memory the model may take, percent (note §5.6).
    pub const SHARE_PERCENT: u64 = 70;

    /// The CPU reference backend (f64): no buffer limit, host memory unknown.
    pub fn cpu() -> MemoryBudget {
        MemoryBudget {
            total: None,
            max_buffer: None,
            real_bytes: 8,
        }
    }

    /// A GPU backend: the device's buffer limits and precision (f64 where the device has
    /// `SHADER_F64`, ADR-004 note). wgpu does not report the device's memory size, so `total`
    /// is `None`; set it with [`with_memory`](Self::with_memory) when it is known (GEN-03).
    pub fn of_gpu(g: &amg_jobs::gpu::Gpu) -> MemoryBudget {
        let limits = g.device().limits();
        MemoryBudget {
            total: None,
            max_buffer: Some(
                limits
                    .max_buffer_size
                    .min(limits.max_storage_buffer_binding_size),
            ),
            real_bytes: if g.has(amg_jobs::gpu::wgpu::Features::SHADER_F64) {
                8
            } else {
                4
            },
        }
    }

    /// The same budget with [`SHARE_PERCENT`](Self::SHARE_PERCENT) of `memory_bytes` as the
    /// total.
    #[must_use]
    pub fn with_memory(mut self, memory_bytes: u64) -> MemoryBudget {
        self.total = Some(memory_bytes / 100 * Self::SHARE_PERCENT);
        self
    }
}

fn diag(severity: Severity, code: &str, message: String) -> FemDiagnostic {
    FemDiagnostic::new(severity, code, message)
}

fn err(code: &str, message: String) -> FemDiagnostic {
    diag(Severity::Error, code, message)
}

fn positive(v: f64) -> bool {
    v.is_finite() && v > 0.0
}

impl GenStudy {
    /// Fusion's precheck for the backend that will run the study (`gpu`, else the CPU
    /// reference): see [`precheck_with`](Self::precheck_with).
    pub fn precheck(
        &self,
        d: &Design,
        e: &Evaluated,
        gpu: Option<&amg_jobs::gpu::Gpu>,
    ) -> Vec<FemDiagnostic> {
        let budget = gpu.map_or_else(MemoryBudget::cpu, MemoryBudget::of_gpu);
        self.precheck_with(d, e, &budget)
    }

    /// Fusion's precheck: design space (preserves present, bodies exist and are usable, no body
    /// both preserve and obstacle, offsets, bounds), load cases (targets on preserve bodies,
    /// loads and constraints present, nothing the voxel solver refuses), materials (in the
    /// design, elastic, with yield for MinMass), objective and limits, methods (overhang
    /// 30°..60°, minimum thickness), symmetry (axis-aligned, resolvable, one per axis, not
    /// across a build direction), resolution, voxel count and memory against `budget`.
    /// Empty or warnings only means "ready to generate".
    pub fn precheck_with(
        &self,
        d: &Design,
        e: &Evaluated,
        budget: &MemoryBudget,
    ) -> Vec<FemDiagnostic> {
        let mut out = Vec::new();
        self.precheck_space(d, e, &mut out);
        self.precheck_cases(d, &mut out);
        self.precheck_materials(d, &mut out);
        self.precheck_objective(&mut out);
        self.precheck_methods(&mut out);
        self.precheck_symmetry(e, &mut out);
        self.precheck_size(e, budget, &mut out);
        out
    }

    fn precheck_space(&self, d: &Design, e: &Evaluated, out: &mut Vec<FemDiagnostic>) {
        let label = |b: BodyId| body_label(d, b);
        if self.preserves.is_empty() {
            out.push(err(
                codes::NO_PRESERVE,
                "The study has no preserve geometry: mark the bodies that must stay (bolt \
                 bosses, mounting faces) as preserves"
                    .to_owned(),
            ));
        }
        let mut roles: Vec<(BodyId, &str)> = Vec::new();
        roles.extend(self.preserves.iter().map(|p| (p.body, "preserve")));
        roles.extend(self.obstacles.iter().map(|p| (p.body, "obstacle")));
        roles.extend(self.starting_shape.map(|b| (b, "starting shape")));
        if let GenKind::ShapeOptimization { body } = self.kind {
            roles.push((body, "shape optimisation body"));
        }
        for (b, role) in roles {
            match e.body(b).map(|eb| &eb.geom) {
                None => out.push(
                    err(
                        codes::MISSING_BODY,
                        format!("The {role} {} no longer exists", label(b)),
                    )
                    .with_target(label(b)),
                ),
                Some(BodyGeom::Form(_)) => out.push(
                    err(
                        codes::UNSUPPORTED_BODY,
                        format!(
                            "The {role} {} is a form body; convert it to a solid or mesh first",
                            label(b)
                        ),
                    )
                    .with_target(label(b)),
                ),
                Some(_) => {}
            }
        }
        for p in &self.preserves {
            if self.obstacles.iter().any(|o| o.body == p.body) {
                out.push(
                    err(
                        codes::CONFLICTING_ROLES,
                        format!("{} is both a preserve and an obstacle", label(p.body)),
                    )
                    .with_target(label(p.body)),
                );
            }
        }
        for (role, list) in [("preserve", &self.preserves), ("obstacle", &self.obstacles)] {
            for p in list
                .iter()
                .filter(|p| !(p.offset.is_finite() && p.offset >= 0.0))
            {
                out.push(
                    err(
                        codes::INVALID_OFFSET,
                        format!(
                            "The {role} offset of {} must be zero or positive",
                            label(p.body)
                        ),
                    )
                    .with_target(label(p.body)),
                );
            }
        }
        if let Some(b) = &self.bounds {
            let size = b.size();
            if b.is_empty() || !size.is_finite() || size.min_element() <= 0.0 {
                out.push(err(
                    codes::INVALID_BOUNDS,
                    "The design bounds are empty".to_owned(),
                ));
            }
        }
    }

    fn precheck_cases(&self, d: &Design, out: &mut Vec<FemDiagnostic>) {
        if self.cases.is_empty() {
            out.push(err(
                codes::NO_LOAD_CASE,
                "The study has no load case".to_owned(),
            ));
        }
        let preserves: BTreeSet<BodyId> = self.preserves.iter().map(|p| p.body).collect();
        for case in &self.cases {
            let item_label = |name: &str| format!("{} / {}", case.name, name);
            let check_targets = |name: &str, targets: &[SimRef], out: &mut Vec<FemDiagnostic>| {
                if targets.is_empty() {
                    out.push(
                        err(
                            codes::EMPTY_TARGET,
                            format!("`{}` has nothing selected", item_label(name)),
                        )
                        .with_target(item_label(name)),
                    );
                    return;
                }
                let off: Vec<String> = targets
                    .iter()
                    .filter(|t| !t.body().is_some_and(|b| preserves.contains(&b)))
                    .map(|t| match t.body() {
                        Some(b) => body_label(d, b),
                        None => "a point or construction entity".to_owned(),
                    })
                    .collect();
                if !off.is_empty() {
                    out.push(
                        err(
                            codes::TARGET_NOT_PRESERVE,
                            format!(
                                "`{}` acts on {}, which is not preserve geometry: loads and \
                                 constraints must sit on preserves",
                                item_label(name),
                                off.join(", ")
                            ),
                        )
                        .with_target(item_label(name)),
                    );
                }
            };
            let mut constraints = 0usize;
            for bc in case.constraints.iter().filter(|bc| !bc.suppressed) {
                constraints += 1;
                check_targets(&bc.name, &bc.targets, out);
                if let Constraint::Prescribed { value, .. } = &bc.item
                    && value.iter().flatten().any(|v| *v != 0.0)
                {
                    out.push(
                        err(
                            codes::PRESCRIBED_DISPLACEMENT,
                            format!(
                                "`{}` prescribes a non-zero displacement, which generative \
                                 studies do not support",
                                item_label(&bc.name)
                            ),
                        )
                        .with_target(item_label(&bc.name)),
                    );
                }
            }
            let mut loads = 0usize;
            for bc in case.loads.iter().filter(|bc| !bc.suppressed) {
                loads += 1;
                if bc.item.needs_target() {
                    check_targets(&bc.name, &bc.targets, out);
                }
                if matches!(
                    bc.item,
                    Load::LinearAccel { .. } | Load::Rotation { .. } | Load::Temperature { .. }
                ) {
                    out.push(
                        err(
                            codes::UNSUPPORTED_LOAD,
                            format!(
                                "`{}` is a load generative studies do not support (use \
                                 forces, pressures, bearing loads, moments, remote forces or \
                                 gravity)",
                                item_label(&bc.name)
                            ),
                        )
                        .with_target(item_label(&bc.name)),
                    );
                }
            }
            if constraints == 0 {
                out.push(
                    err(
                        codes::NO_CONSTRAINTS,
                        format!(
                            "Load case `{}` has no constraint: fix or pin a preserve",
                            case.name
                        ),
                    )
                    .with_target(case.name.clone()),
                );
            }
            if loads == 0 {
                out.push(
                    err(
                        codes::NO_LOADS,
                        format!("Load case `{}` has no loads", case.name),
                    )
                    .with_target(case.name.clone()),
                );
            }
        }
    }

    fn precheck_materials(&self, d: &Design, out: &mut Vec<FemDiagnostic>) {
        if self.materials.is_empty() {
            out.push(err(
                codes::NO_MATERIAL,
                "The study has no material: pick at least one".to_owned(),
            ));
        }
        let needs_yield = self.objective == Objective::MinMass;
        for id in &self.materials {
            let Some(m) = d.material(id) else {
                out.push(
                    err(
                        codes::UNKNOWN_MATERIAL,
                        format!("Study material `{}` is not in the design", id.as_str()),
                    )
                    .with_target(id.as_str().to_owned()),
                );
                continue;
            };
            let Some(mech) = &m.mechanical else {
                out.push(
                    err(
                        codes::MATERIAL_NO_ELASTIC,
                        format!("Material `{}` has no elastic properties", m.name),
                    )
                    .with_target(id.as_str().to_owned()),
                );
                continue;
            };
            if needs_yield && mech.strength.yield_tensile.is_none() {
                out.push(
                    err(
                        codes::MATERIAL_NO_YIELD,
                        format!(
                            "Material `{}` has no yield strength, which minimising mass with a \
                             safety factor needs",
                            m.name
                        ),
                    )
                    .with_target(id.as_str().to_owned()),
                );
            }
        }
    }

    fn precheck_objective(&self, out: &mut Vec<FemDiagnostic>) {
        match &self.objective {
            Objective::MinMass if self.limits.safety_factor.is_none() => out.push(err(
                codes::NO_SAFETY_FACTOR,
                "Minimising mass needs a safety factor".to_owned(),
            )),
            Objective::MaxStiffness { mass_target } if !mass_target.is_valid() => {
                out.push(err(
                    codes::INVALID_MASS_TARGET,
                    format!(
                        "Mass target {mass_target:?} must be a positive mass or a fraction in \
                         (0, 1]"
                    ),
                ));
            }
            _ => {}
        }
        let limits = [
            ("safety factor", self.limits.safety_factor),
            ("displacement limit", self.limits.max_displacement),
            ("frequency limit", self.limits.min_frequency_hz),
        ];
        for (what, v) in limits {
            if let Some(v) = v.filter(|v| !positive(*v)) {
                out.push(err(
                    codes::INVALID_LIMIT,
                    format!("The {what} ({v}) must be positive"),
                ));
            }
        }
    }

    fn precheck_methods(&self, out: &mut Vec<FemDiagnostic>) {
        if self.methods.is_empty() {
            out.push(err(
                codes::NO_METHOD,
                "The study has no manufacturing method".to_owned(),
            ));
        }
        for m in &self.methods {
            if let Manufacturing::Additive { overhang, .. } = m {
                let deg = overhang.to_degrees();
                // 1e-9° slack: 30° and 60° themselves, converted through radians, pass.
                if !(MIN_OVERHANG_DEG - 1e-9..=MAX_OVERHANG_DEG + 1e-9).contains(&deg) {
                    out.push(
                        err(
                            codes::OVERHANG_ANGLE,
                            format!(
                                "{}: {}",
                                m.label(),
                                amg_topopt::TopoptError::AngleRange(deg)
                            ),
                        )
                        .with_target(m.label()),
                    );
                }
            }
            if let Some(t) = m.min_thickness().filter(|t| !positive(*t)) {
                out.push(
                    err(
                        codes::INVALID_MIN_THICKNESS,
                        format!("{}: minimum thickness {t} mm must be positive", m.label()),
                    )
                    .with_target(m.label()),
                );
            }
        }
    }

    fn precheck_symmetry(&self, e: &Evaluated, out: &mut Vec<FemDiagnostic>) {
        let label = |i: usize| format!("Symmetry {} ({})", i + 1, self.symmetry[i].axis.name());
        let mut axes = BTreeSet::new();
        for (i, s) in self.symmetry.iter().enumerate() {
            if !axes.insert(s.axis) || i >= MAX_SYMMETRY_PLANES {
                out.push(
                    err(
                        codes::DUPLICATE_SYMMETRY,
                        format!(
                            "{}: there is already a symmetry plane normal to {}",
                            label(i),
                            s.axis.name()
                        ),
                    )
                    .with_target(label(i)),
                );
            }
            match s.resolve(e) {
                Ok(at) if at.is_finite() => {}
                Ok(at) => out.push(
                    err(
                        codes::UNRESOLVED_SYMMETRY,
                        format!("{}: position {at} is not a number", label(i)),
                    )
                    .with_target(label(i)),
                ),
                Err(SymmetryIssue::Tilted) => out.push(
                    err(
                        codes::TILTED_SYMMETRY,
                        format!(
                            "{}: the plane is not parallel to an origin plane (only \
                             axis-aligned symmetry is supported)",
                            label(i)
                        ),
                    )
                    .with_target(label(i)),
                ),
                Err(SymmetryIssue::Unresolved(why)) => out.push(
                    err(codes::UNRESOLVED_SYMMETRY, format!("{}: {why}", label(i)))
                        .with_target(label(i)),
                ),
            }
            for m in &self.methods {
                if let Some((build, _)) = m.build().filter(|(b, _)| b.axis == s.axis) {
                    out.push(
                        err(
                            codes::SYMMETRY_ACROSS_BUILD,
                            format!(
                                "{} is perpendicular to the build direction {} of `{}`: a \
                                 mirrored part cannot be self-supporting both ways",
                                label(i),
                                build.label(),
                                m.label()
                            ),
                        )
                        .with_target(label(i)),
                    );
                }
            }
        }
    }

    fn precheck_size(&self, e: &Evaluated, budget: &MemoryBudget, out: &mut Vec<FemDiagnostic>) {
        if !self.resolution.is_valid() {
            out.push(err(
                codes::INVALID_RESOLUTION,
                format!("Resolution {:?} must be positive", self.resolution),
            ));
            return;
        }
        // The largest grid over the methods (the additive aspect changes the count a little).
        let unrestricted = Manufacturing::Unrestricted {
            min_thickness: None,
        };
        let methods: Vec<&Manufacturing> = if self.methods.is_empty() {
            vec![&unrestricted]
        } else {
            self.methods.iter().collect()
        };
        let Some(frame) = methods
            .iter()
            .filter_map(|m| self.estimate_frame(m, e))
            .max_by_key(|f| f.elem_count_u64())
        else {
            return;
        };
        let elems = frame.elem_count_u64();
        if elems > MAX_VOXELS {
            out.push(err(
                codes::TOO_MANY_VOXELS,
                format!(
                    "The grid would have about {} voxels; the limit is {}: use a coarser \
                     resolution",
                    elems, MAX_VOXELS
                ),
            ));
            return;
        }
        let need = estimate_bytes(&frame, self.cases.len().max(1), budget.real_bytes);
        if let Some(have) = budget.total.filter(|have| need > *have) {
            out.push(err(
                codes::MEMORY,
                format!(
                    "The model needs about {} MB, {} MB are available: use a coarser resolution",
                    need / 1_000_000,
                    have / 1_000_000
                ),
            ));
            return;
        }
        let largest = dof_vector_bytes(&frame, budget.real_bytes);
        if let Some(max) = budget.max_buffer.filter(|max| largest > *max) {
            out.push(err(
                codes::MEMORY,
                format!(
                    "The model needs {} MB buffers, the device allows {} MB: use a coarser \
                     resolution",
                    largest / 1_000_000,
                    max / 1_000_000
                ),
            ));
        }
    }
}
