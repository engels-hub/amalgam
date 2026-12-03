//! The Interference dialog (S05 §5, INS-04; Fusion's Inspect ▸ Interference).
//!
//! - **Objects:** bodies and components (occurrences) picked in the view or the browser, or
//!   preselected; with none, every mesh and solid body instance of the design.
//! - **Check:** `amg_features::inspect::interfere::interference_report` runs as one cancellable
//!   background job ([`INTERFERENCE_JOB`]) whenever the objects, their geometry or placements,
//!   or the options change (a newer run supersedes the older one). The dialog shows a spinner,
//!   the job's progress bar and a Cancel button while it runs.
//! - **Results:** a table of the pairs (body A, body B, interfering / touching, shared volume;
//!   "≈" when a solid was tessellated). Clicking a row highlights that pair: the shared volume
//!   in red (always on top), the two bodies' bounds, and a label; the other pairs stay dimly
//!   shown. **Include coincident faces** also lists touching pairs (marked in orange).
//! - **Create bodies:** for the checked rows, OK adds the shared volume as new bodies, all in
//!   one undo step ([`CREATE_BODIES_LABEL`]): a mesh pair (or a mesh with a solid) gets a
//!   `mesh.combine` (intersect, keep tools, new body); a solid pair gets a `solid.move` copy of
//!   the first body intersected with the second by a `solid.combine` (keep tools). Both bodies
//!   must be in the same component and occurrence. Without checked rows OK only closes.

use std::borrow::Cow;
use std::collections::BTreeSet;
use std::sync::Arc;

use amg_core::{Aabb3, Point3, Transform};
use amg_doc::{
    BodyGeom, BodyId, Command as DocCommand, ComponentId, CreatedId, Design, Document, FeatureBox,
    OccPath,
};
use amg_features::inspect::InspectError;
use amg_features::inspect::doc::assembly::{PropsPick, is_measurable, selected_instances};
use amg_features::inspect::interfere::{
    Contact, FailedPair, InterferenceBody, InterferenceOpts, InterferencePair, interference_report,
};
use amg_features::inspect::measure::Exactness;
use amg_features::mesh::{MeshCombineFeature, OutputMode};
use amg_features::solid::moves::IDENTITY_MATRIX;
use amg_features::solid::{BodyOp, Combine, Move, MoveSpec};
use amg_jobs::{JobCtx, JobError, JobHandle, SpawnOptions};
use amg_mesh::{BoolOp, MeshBody};
use amg_render::{DepthMode, LabelStyle, LineStyle, OverlayList, PointStyle};

use super::props::{instance_label, sig};
use crate::app::{CmdEnv, CommitBatch};
use crate::command::{CmdId, Enablement};
use crate::input::ViewportEvent;
use crate::pick::PickTarget;
use crate::select::{EntityFilter, SelItem, SelectTool};
use crate::tool::{FinishReason, InputResult, Tool, ToolCx, ToolInit};
use crate::widgets::{DialogAction, DialogFrame, SelectionField, toggle};

/// Starts the Interference tool.
pub const INTERFERENCE_CMD: CmdId = CmdId("inspect.interference");
/// Label of the background job.
pub const INTERFERENCE_JOB: &str = "Interference";
/// Undo label of "Create bodies".
pub const CREATE_BODIES_LABEL: &str = "Interference: create bodies";
/// Label of the "Include coincident faces" option.
pub const INCLUDE_COINCIDENT: &str = "Include coincident faces";

/// Shared volumes drawn in total, triangles (the rest are listed but not drawn).
const MAX_OVERLAY_TRIS: usize = 400_000;
/// Fill of the highlighted shared volume (linear RGBA).
const RED_SELECTED: [f32; 4] = [0.95, 0.08, 0.05, 0.6];
/// Fill of the other shared volumes.
const RED_OTHER: [f32; 4] = [0.9, 0.1, 0.05, 0.28];
/// Touching contacts.
const ORANGE: [f32; 4] = [1.0, 0.55, 0.05, 1.0];

/// One body instance in the check.
#[derive(Clone, Debug)]
struct Instance {
    body: BodyId,
    path: OccPath,
    world: Transform,
    geom: BodyGeom,
    component: Option<ComponentId>,
}

impl Instance {
    fn same(&self, o: &Instance) -> bool {
        let bits = |t: &Transform| t.to_cols_array().map(f64::to_bits);
        self.body == o.body
            && self.path == o.path
            && self.geom.same_as(&o.geom)
            && bits(&self.world) == bits(&o.world)
    }

    fn mesh(&self) -> bool {
        matches!(self.geom, BodyGeom::Mesh(_))
    }

    /// The body for the check; `None` for a solid without B-rep geometry.
    fn checked(&self) -> Option<InterferenceBody> {
        match &self.geom {
            BodyGeom::Mesh(m) => Some(InterferenceBody::Mesh(
                MeshBody::from_arc(Arc::clone(m)),
                self.world,
            )),
            BodyGeom::Solid(s) => s
                .brep()
                .map(|b| InterferenceBody::Brep(b.clone(), self.world)),
            BodyGeom::Implicit(_) | BodyGeom::Form(_) => None,
        }
    }
}

/// What a run was asked for.
#[derive(Clone, Debug)]
struct Inputs {
    instances: Vec<Instance>,
    include_coincident: bool,
}

impl Inputs {
    fn same(&self, o: &Inputs) -> bool {
        self.include_coincident == o.include_coincident
            && self.instances.len() == o.instances.len()
            && self
                .instances
                .iter()
                .zip(&o.instances)
                .all(|(a, b)| a.same(b))
    }
}

/// A body instance as the results name it.
#[derive(Clone, Debug, PartialEq)]
pub struct CheckedBody {
    /// The body.
    pub body: BodyId,
    /// Its occurrence path.
    pub path: OccPath,
    /// World bounds (for the highlight).
    pub bounds: Aabb3,
    /// "Body 3.0", with the occurrence path.
    pub label: String,
}

/// The result of one run.
#[derive(Clone, Debug, PartialEq)]
pub struct InterferenceResult {
    /// The checked body instances (pair indices refer to them).
    pub bodies: Vec<CheckedBody>,
    /// The pairs in contact, sorted.
    pub pairs: Vec<InterferencePair>,
    /// Pairs that could not be checked.
    pub failed: Vec<FailedPair>,
    /// Instances left out (solids without B-rep geometry in this build), by label.
    pub skipped: Vec<String>,
    /// Pairs whose bounds met / all pairs.
    pub candidates: usize,
    /// All pairs.
    pub total_pairs: usize,
}

/// One table row as shown.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct RowText {
    /// First body.
    pub a: String,
    /// Second body.
    pub b: String,
    /// "Interference" or "Touching".
    pub kind: String,
    /// The shared volume ("200 mm³", "≈ 1.5 mm³", "–").
    pub volume: String,
}

/// The volume column of a pair.
pub fn volume_text(c: &Contact) -> String {
    match c {
        Contact::Touching => "0 mm³".into(),
        Contact::Interfering {
            volume: Some(v),
            exactness,
        } => {
            let approx = if matches!(exactness, Exactness::Tessellated { .. }) {
                amg_features::inspect::measure::APPROXIMATE
            } else {
                ""
            };
            format!("{approx}{} mm³", sig(v.get(), 6))
        }
        Contact::Interfering { volume: None, .. } => "–".into(),
    }
}

/// The kind column of a pair.
pub fn kind_text(c: &Contact) -> &'static str {
    match c {
        Contact::Touching => "Touching",
        Contact::Interfering { .. } => "Interference",
    }
}

/// How "Create bodies" makes the shared volume of one pair.
#[derive(Clone, Debug, PartialEq)]
enum Plan {
    /// `mesh.combine` intersect into a new body, keeping both.
    Mesh {
        target: BodyId,
        tool: BodyId,
        context: ComponentId,
    },
    /// `solid.move` copy of `a`, then `solid.combine` intersect with `b`, keeping `b`.
    Solid {
        a: BodyId,
        b: BodyId,
        context: ComponentId,
    },
}

/// The plan for pair `(a, b)` of the instances, or why there is none.
fn plan(a: &Instance, b: &Instance, contact: &Contact) -> Result<Plan, &'static str> {
    if !contact.is_interfering() {
        return Err("touching bodies share no volume");
    }
    if a.path != b.path {
        return Err("the bodies are placed in different occurrences");
    }
    let (Some(ca), Some(cb)) = (a.component, b.component) else {
        return Err("a body is gone");
    };
    if ca != cb {
        return Err("the bodies are in different components");
    }
    if a.body == b.body {
        return Err("both are the same body");
    }
    Ok(match (a.mesh(), b.mesh()) {
        (true, _) => Plan::Mesh {
            target: a.body,
            tool: b.body,
            context: ca,
        },
        (false, true) => Plan::Mesh {
            target: b.body,
            tool: a.body,
            context: ca,
        },
        (false, false) => Plan::Solid {
            a: a.body,
            b: b.body,
            context: ca,
        },
    })
}

/// Adds the features of `plans` to `doc` as one undo entry.
fn create_bodies(doc: &mut Document, plans: &[(usize, Plan)]) -> Result<(), amg_doc::CommandError> {
    let mut tx = doc.transaction(CREATE_BODIES_LABEL);
    for (row, plan) in plans {
        let name = Some(format!("Interference {}", row + 1));
        match plan {
            Plan::Mesh {
                target,
                tool,
                context,
            } => {
                tx.apply(DocCommand::AddFeature {
                    at: None,
                    feature: FeatureBox::new(MeshCombineFeature {
                        target: *target,
                        tools: vec![*tool],
                        op: BoolOp::Intersection,
                        keep_tools: true,
                        output: OutputMode::NewBody,
                    }),
                    context: *context,
                    name,
                })?;
            }
            Plan::Solid { a, b, context } => {
                let copy = tx.apply(DocCommand::AddFeature {
                    at: None,
                    feature: FeatureBox::new(Move {
                        bodies: vec![*a],
                        spec: MoveSpec::Free {
                            matrix: IDENTITY_MATRIX,
                        },
                        copy: true,
                    }),
                    context: *context,
                    name: Some(format!("Interference {} copy", row + 1)),
                })?;
                let Some(&CreatedId::Feature(f)) = copy.created.first() else {
                    continue;
                };
                tx.apply(DocCommand::AddFeature {
                    at: None,
                    feature: FeatureBox::new(Combine {
                        target: Some(BodyId { origin: f, slot: 0 }),
                        tools: vec![*b],
                        op: BodyOp::Intersect,
                        keep_tools: true,
                    }),
                    context: *context,
                    name,
                })?;
            }
        }
    }
    tx.commit();
    Ok(())
}

type Job = JobHandle<Arc<InterferenceResult>, InspectError>;

fn compute(
    inputs: &Inputs,
    labels: Vec<String>,
    ctx: &JobCtx,
) -> Result<Arc<InterferenceResult>, InspectError> {
    let mut bodies = Vec::new();
    let mut checked = Vec::new();
    let mut skipped = Vec::new();
    for (inst, label) in inputs.instances.iter().zip(labels) {
        match inst.checked() {
            Some(c) => {
                bodies.push(CheckedBody {
                    body: inst.body,
                    path: inst.path.clone(),
                    bounds: c.world_bounds(),
                    label,
                });
                checked.push(c);
            }
            None => skipped.push(label),
        }
    }
    let opts = InterferenceOpts {
        include_coincident: inputs.include_coincident,
        ..InterferenceOpts::default()
    };
    let r = interference_report(&checked, &opts, ctx)?;
    Ok(Arc::new(InterferenceResult {
        bodies,
        pairs: r.pairs,
        failed: r.failed,
        skipped,
        candidates: r.candidates,
        total_pairs: r.total_pairs,
    }))
}

/// What the objects stand for (an empty list: the whole design).
fn picks(env: &CmdEnv<'_>, objects: &[SelItem]) -> Vec<PropsPick> {
    objects
        .iter()
        .filter_map(|i| match i.target {
            PickTarget::Body { body, instance, .. } => Some(PropsPick::Body {
                body,
                path: env.instance_paths.get(instance as usize).cloned(),
            }),
            PickTarget::Occurrence(o) => Some(PropsPick::Occurrence(o)),
            _ => None,
        })
        .collect()
}

fn gather(env: &CmdEnv<'_>, objects: &[SelItem]) -> Vec<Instance> {
    selected_instances(env.evaluated, &picks(env, objects))
        .into_iter()
        .filter_map(|p| {
            let eb = env.evaluated.body(p.body)?;
            Some(Instance {
                body: p.body,
                path: p.path,
                world: p.world,
                geom: eb.geom.clone(),
                component: Some(eb.component),
            })
        })
        .collect()
}

/// The Interference dialog tool.
pub struct InterferenceTool {
    picker: SelectTool,
    objects: Vec<SelItem>,
    objects_active: bool,
    include_coincident: bool,
    inputs: Option<Inputs>,
    job: Option<Job>,
    /// The inputs of the shown result (row plans need the instances).
    shown: Option<Inputs>,
    result: Option<Arc<InterferenceResult>>,
    error: Option<String>,
    /// The highlighted row.
    selected: Option<usize>,
    /// Rows checked for "Create bodies".
    create: BTreeSet<usize>,
}

impl std::fmt::Debug for InterferenceTool {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("InterferenceTool")
            .field("objects", &self.objects.len())
            .field("running", &self.job.is_some())
            .field("pairs", &self.result.as_ref().map(|r| r.pairs.len()))
            .finish_non_exhaustive()
    }
}

impl InterferenceTool {
    /// The tool, taking the preselected bodies and occurrences as its objects.
    pub fn new(init: &ToolInit<'_>) -> InterferenceTool {
        let filter = Self::filter();
        let objects: Vec<SelItem> = init
            .preselection
            .iter()
            .filter(|i| {
                filter.admits(&i.target)
                    && !matches!(i.target, PickTarget::Body { sub: Some(_), .. })
            })
            .cloned()
            .collect();
        InterferenceTool {
            picker: SelectTool::default(),
            objects_active: true,
            objects,
            include_coincident: false,
            inputs: None,
            job: None,
            shown: None,
            result: None,
            error: None,
            selected: None,
            create: BTreeSet::new(),
        }
    }

    fn filter() -> EntityFilter {
        EntityFilter::BODY.union(EntityFilter::OCCURRENCE)
    }

    /// The latest result (tests).
    pub fn result(&self) -> Option<&Arc<InterferenceResult>> {
        self.result.as_ref()
    }

    /// A check is running (tests).
    pub fn running(&self) -> bool {
        self.job.is_some()
    }

    /// The error of the last run (tests).
    pub fn error(&self) -> Option<&str> {
        self.error.as_deref()
    }

    /// The table as shown (tests).
    pub fn rows(&self) -> Vec<RowText> {
        let Some(r) = &self.result else {
            return Vec::new();
        };
        r.pairs
            .iter()
            .map(|p| RowText {
                a: r.bodies[p.a].label.clone(),
                b: r.bodies[p.b].label.clone(),
                kind: kind_text(&p.contact).into(),
                volume: volume_text(&p.contact),
            })
            .collect()
    }

    /// The highlighted row (tests).
    pub fn selected_row(&self) -> Option<usize> {
        self.selected
    }

    /// Highlights row `i` (tests and scripting).
    pub fn select_row(&mut self, i: Option<usize>) {
        self.selected = i;
    }

    /// Rows checked for "Create bodies".
    pub fn create_rows(&self) -> &BTreeSet<usize> {
        &self.create
    }

    /// Sets the "Include coincident faces" option (tests and scripting).
    pub fn set_include_coincident(&mut self, on: bool) {
        self.include_coincident = on;
    }

    /// Why row `i` cannot become a body, if so.
    fn row_plan(&self, i: usize) -> Result<Plan, &'static str> {
        let (Some(r), Some(inputs)) = (&self.result, &self.shown) else {
            return Err("no result");
        };
        let p = r.pairs.get(i).ok_or("no such row")?;
        // Pair indices refer to the checked instances (skipped ones are left out).
        let checked: Vec<&Instance> = inputs
            .instances
            .iter()
            .filter(|inst| inst.checked().is_some())
            .collect();
        let (Some(a), Some(b)) = (checked.get(p.a), checked.get(p.b)) else {
            return Err("no such body");
        };
        plan(a, b, &p.contact)
    }

    /// Restarts the job when the inputs changed; collects a finished one.
    fn sync(&mut self, cx: &mut ToolCx<'_>) {
        let (inputs, labels) = {
            let env = cx.env();
            let instances = gather(&env, &self.objects);
            let labels: Vec<String> = instances
                .iter()
                .map(|i| instance_label(env.design, i.body, &i.path))
                .collect();
            (
                Inputs {
                    instances,
                    include_coincident: self.include_coincident,
                },
                labels,
            )
        };
        let unchanged = self.inputs.as_ref().is_some_and(|old| old.same(&inputs));
        if !unchanged {
            if let Some(j) = self.job.take() {
                j.cancel();
            }
            self.inputs = Some(inputs.clone());
            self.error = None;
            if inputs.instances.len() >= 2 {
                self.job = Some(cx.app().jobs().spawn_fn(
                    INTERFERENCE_JOB,
                    SpawnOptions::default(),
                    move |ctx: &JobCtx| compute(&inputs, labels, ctx),
                ));
            } else {
                self.result = None;
                self.shown = None;
                self.create.clear();
                self.selected = None;
            }
        }
        if let Some(j) = &mut self.job
            && let Some(r) = j.try_take()
        {
            self.job = None;
            match r {
                Ok(res) => {
                    // Keep the highlight and the checks when the rows are the same pairs.
                    let same_rows = self.result.as_ref().is_some_and(|old| {
                        old.pairs.len() == res.pairs.len()
                            && old.pairs.iter().zip(&res.pairs).all(|(x, y)| {
                                old.bodies[x.a].body == res.bodies[y.a].body
                                    && old.bodies[x.b].body == res.bodies[y.b].body
                            })
                    });
                    if !same_rows {
                        self.selected = None;
                        self.create.clear();
                    }
                    self.result = Some(res);
                    self.shown = self.inputs.clone();
                }
                Err(JobError::Cancelled) => {}
                Err(e) => self.error = Some(e.to_string()),
            }
        }
        if self.job.is_some() {
            cx.app()
                .request_repaint_after(std::time::Duration::from_millis(50));
        }
    }

    fn progress(&self) -> f32 {
        self.job.as_ref().map_or(0.0, |j| j.progress().fraction)
    }

    fn results_ui(&mut self, ui: &mut egui::Ui) {
        let Some(r) = self.result.clone() else {
            return;
        };
        let interfering = r
            .pairs
            .iter()
            .filter(|p| p.contact.is_interfering())
            .count();
        let touching = r.pairs.len() - interfering;
        let mut summary = format!(
            "{} bodies, {} pairs checked: {interfering} interfering",
            r.bodies.len(),
            r.total_pairs,
        );
        if self.include_coincident {
            summary.push_str(&format!(", {touching} touching"));
        }
        ui.label(summary);
        for s in &r.skipped {
            ui.colored_label(
                ui.visuals().warn_fg_color,
                format!("{s}: not checked (no B-rep geometry in this build)"),
            );
        }
        for f in &r.failed {
            ui.colored_label(
                ui.visuals().warn_fg_color,
                format!(
                    "{} / {}: could not be checked: {}",
                    r.bodies[f.a].label, r.bodies[f.b].label, f.error
                ),
            );
        }
        if r.pairs.is_empty() {
            ui.label(if self.include_coincident {
                "No interference or contact found."
            } else {
                "No interference found."
            });
            return;
        }
        let creatable: Vec<bool> = (0..r.pairs.len())
            .map(|i| self.row_plan(i).is_ok())
            .collect();
        let any = creatable.iter().any(|c| *c);
        if any {
            let mut all = creatable
                .iter()
                .enumerate()
                .filter(|(_, c)| **c)
                .all(|(i, _)| self.create.contains(&i));
            if ui.checkbox(&mut all, "Create bodies").changed() {
                for (i, c) in creatable.iter().enumerate() {
                    if *c && all {
                        self.create.insert(i);
                    } else {
                        self.create.remove(&i);
                    }
                }
            }
        }
        egui::ScrollArea::vertical()
            .max_height(260.0)
            .id_salt("interference_rows")
            .show(ui, |ui| {
                egui::Grid::new("interference_table")
                    .num_columns(5)
                    .striped(true)
                    .show(ui, |ui| {
                        ui.strong("#");
                        ui.strong("Body A");
                        ui.strong("Body B");
                        ui.strong("Volume");
                        ui.strong("Create");
                        ui.end_row();
                        for (i, p) in r.pairs.iter().enumerate() {
                            let on = self.selected == Some(i);
                            let tag = format!("{}", i + 1);
                            if ui
                                .selectable_label(on, tag)
                                .on_hover_text("Highlight this pair")
                                .clicked()
                            {
                                self.selected = if on { None } else { Some(i) };
                            }
                            for label in [&r.bodies[p.a].label, &r.bodies[p.b].label] {
                                if ui.selectable_label(on, label.as_str()).clicked() {
                                    self.selected = Some(i);
                                }
                            }
                            let vol = ui.label(match p.contact {
                                Contact::Touching => "Touching".to_owned(),
                                _ => volume_text(&p.contact),
                            });
                            if let Some(why) = &p.no_volume {
                                vol.on_hover_text(format!("No volume: {why}"));
                            } else if let Contact::Interfering {
                                exactness: Exactness::Tessellated { deflection },
                                ..
                            } = p.contact
                            {
                                vol.on_hover_text(format!(
                                    "Computed on the tessellation (deflection {} mm)",
                                    sig(deflection, 3)
                                ));
                            }
                            match self.row_plan(i) {
                                Ok(_) => {
                                    let mut c = self.create.contains(&i);
                                    if ui
                                        .checkbox(&mut c, "")
                                        .on_hover_text("Create a body from this interference")
                                        .changed()
                                    {
                                        if c {
                                            self.create.insert(i);
                                        } else {
                                            self.create.remove(&i);
                                        }
                                    }
                                }
                                Err(why) => {
                                    ui.weak("–").on_hover_text(why);
                                }
                            }
                            ui.end_row();
                        }
                    });
            });
    }
}

/// The 12 edges of `b` as polylines.
fn box_edges(out: &mut OverlayList, b: &Aabb3, style: LineStyle) {
    let c = |i: usize| {
        Point3::new(
            if i & 1 == 0 { b.min.x } else { b.max.x },
            if i & 2 == 0 { b.min.y } else { b.max.y },
            if i & 4 == 0 { b.min.z } else { b.max.z },
        )
    };
    for (i, j) in [
        (0, 1),
        (2, 3),
        (4, 5),
        (6, 7),
        (0, 2),
        (1, 3),
        (4, 6),
        (5, 7),
        (0, 4),
        (1, 5),
        (2, 6),
        (3, 7),
    ] {
        out.polyline(&[c(i), c(j)], style, None);
    }
}

impl Tool for InterferenceTool {
    fn id(&self) -> CmdId {
        INTERFERENCE_CMD
    }

    fn label(&self) -> Cow<'static, str> {
        "Interference".into()
    }

    fn input(&mut self, ev: &ViewportEvent, cx: &mut ToolCx<'_>) -> InputResult {
        self.picker.input(ev, cx)
    }

    fn update(&mut self, cx: &mut ToolCx<'_>) {
        self.sync(cx);
    }

    fn dialog_ui(&mut self, ui: &mut egui::Ui, cx: &mut ToolCx<'_>) -> bool {
        let ok = if self.create.is_empty() {
            Enablement::Enabled
        } else if self.job.is_some() {
            Enablement::disabled("Wait for the check to finish")
        } else {
            Enablement::Enabled
        };
        let running = self.job.is_some();
        let progress = self.progress();
        let mut cancel = false;
        let action = DialogFrame::new("Interference")
            .ok_enabled(ok)
            .busy(running)
            .show_inside(ui, |ui| {
                SelectionField::new(
                    "Objects",
                    &mut self.objects,
                    Self::filter(),
                    &mut self.objects_active,
                )
                .limits(0, None)
                .mirror(cx.selection_mut())
                .show(ui);
                if self.objects.is_empty() {
                    ui.weak("Nothing selected: every body of the design is checked.");
                }
                toggle(ui, INCLUDE_COINCIDENT, &mut self.include_coincident);
                ui.separator();
                if running {
                    ui.horizontal(|ui| {
                        crate::busy::spinner(ui);
                        ui.add(
                            egui::ProgressBar::new(progress.clamp(0.0, 1.0))
                                .desired_width(140.0)
                                .show_percentage()
                                .text(format!("Checking… {:.0} %", progress * 100.0)),
                        );
                        if ui.button("Cancel check").clicked() {
                            cancel = true;
                        }
                    });
                }
                if let Some(e) = &self.error {
                    ui.colored_label(ui.visuals().error_fg_color, e);
                }
                if self.result.is_none() && !running && self.error.is_none() {
                    ui.label("Select at least two bodies or components.");
                }
                self.results_ui(ui);
            });
        if cancel && let Some(j) = self.job.take() {
            j.cancel();
            self.error = Some("Check cancelled.".into());
        }
        match action {
            DialogAction::Ok => cx.request_finish(FinishReason::Commit),
            DialogAction::Cancel => cx.request_finish(FinishReason::Cancel),
            DialogAction::None => {}
        }
        true
    }

    fn pick_filter(&self) -> EntityFilter {
        Self::filter()
    }

    fn status_hint(&self) -> Option<Cow<'static, str>> {
        Some(
            "Interference: pick bodies or components (none = all), click a row to highlight it"
                .into(),
        )
    }

    fn overlay(&mut self, out: &mut OverlayList, _cx: &ToolCx<'_>) {
        let Some(r) = &self.result else {
            return;
        };
        let mut budget = MAX_OVERLAY_TRIS;
        let label = |selected: bool| LabelStyle {
            size_pt: if selected { 13.0 } else { 11.0 },
            color: [1.0, 1.0, 1.0, 1.0],
            offset_px: [12.0, -12.0],
            background: Some([0.35, 0.02, 0.02, if selected { 0.9 } else { 0.6 }]),
        };
        // The highlighted row last, so it is drawn over the others.
        let order: Vec<usize> = (0..r.pairs.len())
            .filter(|&i| Some(i) != self.selected)
            .chain(self.selected.filter(|&i| i < r.pairs.len()))
            .collect();
        for i in order {
            let p = &r.pairs[i];
            let selected = Some(i) == self.selected;
            if let Some(m) = &p.region
                && m.face_count() <= budget
            {
                budget -= m.face_count();
                out.polygon(
                    &m.positions,
                    &m.tris,
                    if selected { RED_SELECTED } else { RED_OTHER },
                    DepthMode::AlwaysOnTop,
                    None,
                );
            }
            if let Some(at) = p.at {
                if matches!(p.contact, Contact::Touching) {
                    out.points(
                        &[at],
                        PointStyle {
                            size_px: if selected { 9.0 } else { 6.0 },
                            color: ORANGE,
                            depth: DepthMode::AlwaysOnTop,
                        },
                        None,
                    );
                }
                let text = if selected {
                    format!("{}: {}", i + 1, volume_text(&p.contact))
                } else {
                    format!("{}", i + 1)
                };
                out.label(at, text, label(selected));
            }
            if selected {
                let style = LineStyle {
                    width_px: 1.5,
                    color: [1.0, 0.35, 0.2, 0.9],
                    dash: None,
                    depth: DepthMode::AlwaysOnTop,
                };
                box_edges(out, &r.bodies[p.a].bounds, style);
                box_edges(out, &r.bodies[p.b].bounds, style);
            }
        }
    }

    fn as_any_mut(&mut self) -> Option<&mut dyn std::any::Any> {
        Some(self)
    }

    fn finish(&mut self, reason: FinishReason, cx: &mut ToolCx<'_>) -> Option<CommitBatch> {
        if let Some(j) = self.job.take() {
            j.cancel();
        }
        if reason != FinishReason::Commit {
            return None;
        }
        let plans: Vec<(usize, Plan)> = self
            .create
            .iter()
            .filter_map(|&i| self.row_plan(i).ok().map(|p| (i, p)))
            .collect();
        if !plans.is_empty() {
            cx.app()
                .apply_document(CREATE_BODIES_LABEL, move |doc| create_bodies(doc, &plans));
        }
        None
    }
}

/// Whether the design has two body instances to check (the command's enabler).
pub(crate) fn enabled(env: &CmdEnv<'_>) -> Enablement {
    let n: usize = env
        .evaluated
        .bodies()
        .filter(|(id, _)| is_measurable(env.evaluated, *id))
        .map(|(id, _)| env.evaluated.instances(id).len())
        .sum();
    if n >= 2 {
        Enablement::Enabled
    } else {
        Enablement::disabled("Interference needs at least two mesh or solid bodies")
    }
}

/// `"Body 3.0"` for a body of `design` (re-exported for tests).
pub fn body_label(design: &Design, body: BodyId, path: &OccPath) -> String {
    instance_label(design, body, path)
}

#[cfg(test)]
mod tests {
    use super::*;
    use amg_core::Volume;

    #[test]
    fn volume_and_kind_texts() {
        let exact = Contact::Interfering {
            volume: Some(Volume::mm3(200.0)),
            exactness: Exactness::Exact,
        };
        assert_eq!(volume_text(&exact), "200 mm³");
        assert_eq!(kind_text(&exact), "Interference");
        let approx = Contact::Interfering {
            volume: Some(Volume::mm3(1.234_567_8)),
            exactness: Exactness::Tessellated { deflection: 0.01 },
        };
        assert_eq!(volume_text(&approx), "≈ 1.23457 mm³");
        let none = Contact::Interfering {
            volume: None,
            exactness: Exactness::Exact,
        };
        assert_eq!(volume_text(&none), "–");
        assert_eq!(kind_text(&Contact::Touching), "Touching");
    }
}
