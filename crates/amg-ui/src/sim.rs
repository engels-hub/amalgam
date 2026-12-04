//! Simulation UI (lane F, S13): the Simulation workspace.
//!
//! FEM-05 (the study setup workspace, Fusion-style):
//! - **Workspace and toolbar.** *Simulation* with the SETUP tab: groups *Study* (New Study),
//!   *Materials* (Study Materials), *Constraints* (Fixed, Pin, Frictionless, Symmetry), *Loads*
//!   (Force, Pressure, Bearing Load, Gravity) and *Load Case* (New Load Case). Every command is
//!   in S-key search. Every edit of a study is one `Command::SetExt` (or `AddExt` for a new
//!   study) in one [`CommitBatch`], so it is one undo entry.
//! - **Study browser** ([`browser::StudyBrowser`]): Studies → study (type, status badge) →
//!   Model (bodies), Study Materials, the load cases (the active one marked) → Constraints /
//!   Loads → items, then Contacts, Mesh and Results. Items are edited by double-click, and
//!   suppressed, renamed or deleted from their context menu; a load case is made active by
//!   double-click. A study whose results no longer match the model shows an "Out of date"
//!   mark (FEM-01 [`Study::status`]).
//! - **Study panel** ([`panel::StudyPanel`]): the study and load-case switchers, status, the
//!   FEM-01 pre-check findings and the glyph job's spinner.
//! - **Dialogs**: [`dialogs::NewStudyDialog`] (type, name, bodies),
//!   [`dialogs::StudyMaterialsDialog`] (per-body override, "Same as Model") and the
//!   constraint / load dialogs ([`bc::BcTool`]): a selection field with the kind's target rule
//!   (faces / planar faces / cylindrical faces / faces, edges and vertices), unit expressions
//!   for every value (`10 N`, `2 MPa`, `9.81 m/s^2`) and the kind's options.
//! - **Glyphs** ([`layer::SimLayer`], [`glyphs`]): while the Simulation workspace is active,
//!   the active load case's constraints and loads are drawn as RND-07 overlays on their target
//!   faces (hatching for fixed, rings for pins, rollers for frictionless, mirror ticks for
//!   symmetry, arrows for loads). The analysis surface (FEM-13 `study_geometry`, which
//!   tessellates solids), target resolution and glyph placement run as a latest-wins job, so
//!   glyphs follow the faces after an upstream edit without UI-thread work.

pub mod bc;
pub mod browser;
pub mod dialogs;
pub mod glyphs;
pub mod layer;
pub mod panel;

use std::borrow::Cow;
use std::marker::PhantomData;

use amg_doc::{BodyId, Design, ExtKey};
use amg_features::sim::{BcDef, LoadCaseDef, SimError, Study, StudyType, studies};
use amg_jobs::{Job, JobCtx};

use crate::app::{AppCx, CmdEnv, CommitBatch};
use crate::command::{CmdAction, CmdId, CommandDef, Enablement, Enabler, Placement};
use crate::module::{GroupDef, GroupId, IconId, PanelId, Registrar, UiModule};
use crate::module::{TabDef, TabId, WorkspaceDef, WorkspaceId};
use crate::notify::Notification;
use crate::panel::{DockSlot, PanelDef};
use crate::tool::{Tool, ToolInit};

pub use bc::{BcForm, BcKind, BcTool, DirChoice, TargetRule};
pub use browser::StudyBrowser;
pub use dialogs::{NewStudyDialog, StudyMaterialsDialog};
pub use glyphs::{GlyphKind, SimGlyph};
pub use layer::SimLayer;
pub use panel::StudyPanel;

inventory::submit! { UiModule { id: "sim", register } }

/// The Simulation workspace.
pub const SIM: WorkspaceId = WorkspaceId("sim");
/// The SETUP toolbar tab.
pub const SETUP_TAB: TabId = TabId("sim.setup");
/// The Study panel (study and load-case switchers, status, pre-check).
pub const STUDY_PANEL: PanelId = PanelId("sim.study");

/// Toolbar group *Study*.
pub const GROUP_STUDY: GroupId = GroupId("sim.setup.study");
/// Toolbar group *Materials*.
pub const GROUP_MATERIALS: GroupId = GroupId("sim.setup.materials");
/// Toolbar group *Constraints*.
pub const GROUP_CONSTRAINTS: GroupId = GroupId("sim.setup.constraints");
/// Toolbar group *Loads*.
pub const GROUP_LOADS: GroupId = GroupId("sim.setup.loads");
/// Toolbar group *Load Case*.
pub const GROUP_CASES: GroupId = GroupId("sim.setup.cases");

/// New Study dialog.
pub const NEW_STUDY: CmdId = CmdId("sim.new_study");
/// Study Materials dialog.
pub const STUDY_MATERIALS: CmdId = CmdId("sim.study_materials");
/// Fixed constraint.
pub const FIXED: CmdId = CmdId("sim.fixed");
/// Pin constraint.
pub const PIN: CmdId = CmdId("sim.pin");
/// Frictionless constraint.
pub const FRICTIONLESS: CmdId = CmdId("sim.frictionless");
/// Symmetry constraint.
pub const SYMMETRY: CmdId = CmdId("sim.symmetry");
/// Force load.
pub const FORCE: CmdId = CmdId("sim.force");
/// Pressure load.
pub const PRESSURE: CmdId = CmdId("sim.pressure");
/// Bearing load.
pub const BEARING: CmdId = CmdId("sim.bearing");
/// Gravity.
pub const GRAVITY: CmdId = CmdId("sim.gravity");
/// New load case (a copy of the active one, or empty).
pub const NEW_LOAD_CASE: CmdId = CmdId("sim.new_load_case");

/// Every command this module registers, in toolbar order.
pub fn command_ids() -> Vec<CmdId> {
    commands().iter().map(|c| c.id).collect()
}

// ---- shared helpers --------------------------------------------------------------------------

/// Fusion's label of a study type ("Static Stress").
pub fn type_label(t: StudyType) -> &'static str {
    match t {
        StudyType::Static => "Static Stress",
        StudyType::Modal => "Modal Frequencies",
        StudyType::Thermal => "Thermal",
        StudyType::ThermalStress => "Thermal Stress",
        StudyType::Buckling => "Structural Buckling",
        StudyType::NonlinearStatic => "Nonlinear Static Stress",
        StudyType::Event => "Event Simulation",
    }
}

/// The study the workspace works on: `chosen` if it still exists and decodes, else the newest
/// study that decodes.
pub fn active_study(design: &Design, chosen: Option<&ExtKey>) -> Option<(ExtKey, Study)> {
    let all = studies(design);
    if let Some(c) = chosen
        && let Some((k, Ok(s))) = all.iter().find(|(k, _)| k == c)
    {
        return Some((k.clone(), s.clone()));
    }
    all.into_iter()
        .rev()
        .find_map(|(k, s)| s.ok().map(|s| (k, s)))
}

/// Study `key` of `design`, if it exists and decodes.
pub fn study_by_key(design: &Design, key: &ExtKey) -> Option<(ExtKey, Study)> {
    studies(design)
        .into_iter()
        .find(|(k, _)| k == key)
        .and_then(|(k, s)| s.ok().map(|s| (k, s)))
}

/// The active study of the document behind `cx` (the layer's choice, else the newest).
pub(crate) fn current_study(cx: &mut AppCx<'_>) -> Option<(ExtKey, Study)> {
    let chosen = cx.doc_layer::<SimLayer>().and_then(|l| l.active.clone());
    active_study(cx.env().design, chosen.as_ref())
}

/// The active study as [`CmdEnv`] sees it (enablement, browser).
pub(crate) fn env_study(env: &CmdEnv<'_>) -> Option<(ExtKey, Study)> {
    let chosen = env.doc_layer::<SimLayer>().and_then(|l| l.active.clone());
    active_study(env.design, chosen.as_ref())
}

/// The active load case of study `key` (the layer's choice, clamped to the study's cases).
pub(crate) fn case_index(layer: Option<&SimLayer>, key: &ExtKey, s: &Study) -> usize {
    let n = s.cases.len();
    layer.map_or(0, |l| l.case_of(key)).min(n.saturating_sub(1))
}

/// Submits `s` as the new record under `key` (one undo entry labelled `label`).
pub(crate) fn submit_study(cx: &mut AppCx<'_>, label: &str, key: ExtKey, s: &Study) {
    cx.submit(CommitBatch {
        label: label.to_owned(),
        commands: vec![s.command(key)],
    });
}

/// The display name of a body.
pub fn body_name(design: &Design, b: BodyId) -> String {
    design.body_props(b).name.clone().unwrap_or_else(|| {
        if b.slot == 0 {
            format!("Body {}", b.origin.0)
        } else {
            format!("Body {}.{}", b.origin.0, b.slot)
        }
    })
}

/// A name `"<base> <n>"` not used by any item of `case` (Fusion numbers per kind: "Fixed 1").
pub fn next_item_name(case: &LoadCaseDef, base: &str) -> String {
    let used = |n: &str| {
        case.constraints.iter().any(|c| c.name == n) || case.loads.iter().any(|l| l.name == n)
    };
    (1..)
        .map(|i| format!("{base} {i}"))
        .find(|n| !used(n))
        .unwrap_or_else(|| base.to_owned())
}

/// A load-case name not used in `s` (`"Load Case <n>"`).
pub fn next_case_name(s: &Study) -> String {
    (1..)
        .map(|i| format!("Load Case {i}"))
        .find(|n| !s.cases.iter().any(|c| c.name == *n))
        .unwrap_or_else(|| "Load Case".to_owned())
}

/// Which list of a load case an item is in, and where.
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum ItemRef {
    /// `constraints[i]`.
    Constraint(usize),
    /// `loads[i]`.
    Load(usize),
}

impl ItemRef {
    /// The item's display name in `case`.
    pub fn name(self, case: &LoadCaseDef) -> Option<&str> {
        match self {
            ItemRef::Constraint(i) => case.constraints.get(i).map(|c| c.name.as_str()),
            ItemRef::Load(i) => case.loads.get(i).map(|l| l.name.as_str()),
        }
    }

    /// Whether the item exists in `case`.
    pub fn exists(self, case: &LoadCaseDef) -> bool {
        self.name(case).is_some()
    }

    /// Sets `suppressed` of the item; false if there is no such item.
    pub fn set_suppressed(self, case: &mut LoadCaseDef, on: bool) -> bool {
        match self {
            ItemRef::Constraint(i) => case.constraints.get_mut(i).map(|c| c.suppressed = on),
            ItemRef::Load(i) => case.loads.get_mut(i).map(|l| l.suppressed = on),
        }
        .is_some()
    }

    /// Whether the item is suppressed.
    pub fn suppressed(self, case: &LoadCaseDef) -> bool {
        match self {
            ItemRef::Constraint(i) => case.constraints.get(i).is_some_and(|c| c.suppressed),
            ItemRef::Load(i) => case.loads.get(i).is_some_and(|l| l.suppressed),
        }
    }

    /// Renames the item; false if there is no such item.
    pub fn rename(self, case: &mut LoadCaseDef, name: &str) -> bool {
        match self {
            ItemRef::Constraint(i) => case
                .constraints
                .get_mut(i)
                .map(|c| c.name = name.to_owned()),
            ItemRef::Load(i) => case.loads.get_mut(i).map(|l| l.name = name.to_owned()),
        }
        .is_some()
    }

    /// Removes the item; false if there is no such item.
    pub fn remove(self, case: &mut LoadCaseDef) -> bool {
        match self {
            ItemRef::Constraint(i) if i < case.constraints.len() => {
                case.constraints.remove(i);
                true
            }
            ItemRef::Load(i) if i < case.loads.len() => {
                case.loads.remove(i);
                true
            }
            _ => false,
        }
    }

    /// The constraint or load kind of the item (`None` for kinds without a FEM-05 dialog).
    pub fn kind(self, case: &LoadCaseDef) -> Option<BcKind> {
        match self {
            ItemRef::Constraint(i) => case
                .constraints
                .get(i)
                .and_then(|c| BcKind::of_constraint(&c.item)),
            ItemRef::Load(i) => case.loads.get(i).and_then(|l| BcKind::of_load(&l.item)),
        }
    }
}

/// The document targets of an item.
pub(crate) fn item_targets(
    case: &LoadCaseDef,
    item: ItemRef,
) -> Option<&[amg_features::sim::SimRef]> {
    match item {
        ItemRef::Constraint(i) => case.constraints.get(i).map(|c| c.targets.as_slice()),
        ItemRef::Load(i) => case.loads.get(i).map(|l| l.targets.as_slice()),
    }
}

/// Edits item `item` of load case `case` of the active study (one undo entry).
pub(crate) fn edit_item(
    cx: &mut AppCx<'_>,
    key: &ExtKey,
    case: usize,
    label: &str,
    f: impl FnOnce(&mut LoadCaseDef) -> bool,
) {
    let Some((k, mut s)) = study_by_key(cx.env().design, key) else {
        return;
    };
    let Some(c) = s.cases.get_mut(case) else {
        return;
    };
    if f(c) {
        submit_study(cx, label, k, &s);
    }
}

/// The error of the module's jobs: a [`SimError`] or a cancel.
#[derive(Debug, thiserror::Error)]
pub enum SimJobError {
    /// The simulation glue failed.
    #[error(transparent)]
    Sim(#[from] SimError),
    /// The job was cancelled.
    #[error("cancelled")]
    Cancelled,
}

impl From<amg_core::Cancelled> for SimJobError {
    fn from(_: amg_core::Cancelled) -> SimJobError {
        SimJobError::Cancelled
    }
}

impl amg_core::Diagnostic for SimJobError {
    fn is_cancelled(&self) -> bool {
        matches!(
            self,
            SimJobError::Cancelled | SimJobError::Sim(SimError::Cancelled)
        )
    }

    fn severity(&self) -> amg_core::Severity {
        if self.is_cancelled() {
            amg_core::Severity::Info
        } else {
            amg_core::Severity::Error
        }
    }
}

/// A job from a closure, for [`AppCx::spawn_tracked`] (which needs a [`Job`] type).
pub(crate) struct FnJob<T, F> {
    label: Cow<'static, str>,
    f: F,
    _out: PhantomData<fn() -> T>,
}

impl<T, F> FnJob<T, F> {
    pub(crate) fn new(label: impl Into<Cow<'static, str>>, f: F) -> Self {
        FnJob {
            label: label.into(),
            f,
            _out: PhantomData,
        }
    }
}

impl<T, F> Job for FnJob<T, F>
where
    T: Send + 'static,
    F: FnOnce(&JobCtx) -> Result<T, SimJobError> + Send + 'static,
{
    type Output = T;
    type Error = SimJobError;

    fn label(&self) -> Cow<'static, str> {
        self.label.clone()
    }

    fn run(self, ctx: &JobCtx) -> Result<T, SimJobError> {
        (self.f)(ctx)
    }
}

/// The constraint and load lists of a load case as one sequence of (item, name, suppressed).
pub fn case_items(case: &LoadCaseDef) -> Vec<(ItemRef, &str, bool)> {
    let c = case
        .constraints
        .iter()
        .enumerate()
        .map(|(i, b): (usize, &BcDef<_>)| (ItemRef::Constraint(i), b.name.as_str(), b.suppressed));
    let l = case
        .loads
        .iter()
        .enumerate()
        .map(|(i, b): (usize, &BcDef<_>)| (ItemRef::Load(i), b.name.as_str(), b.suppressed));
    c.chain(l).collect()
}

// ---- command actions -------------------------------------------------------------------------

fn has_study(env: &CmdEnv<'_>) -> Enablement {
    if env_study(env).is_some() {
        Enablement::Enabled
    } else {
        Enablement::disabled("Create a study first (New Study)")
    }
}

fn has_structural_study(env: &CmdEnv<'_>) -> Enablement {
    match env_study(env) {
        None => Enablement::disabled("Create a study first (New Study)"),
        Some((_, s)) if !s.kind.is_structural() => {
            Enablement::disabled("The study has no structural load cases")
        }
        Some(_) => Enablement::Enabled,
    }
}

fn run_new_study(cx: &mut AppCx<'_>) {
    let d = NewStudyDialog::new(cx);
    cx.open_dialog(Box::new(d));
}

fn run_study_materials(cx: &mut AppCx<'_>) {
    match StudyMaterialsDialog::new(cx) {
        Ok(d) => cx.open_dialog(Box::new(d)),
        Err(why) => cx.notify(Notification::info("Study Materials", why)),
    }
}

fn run_new_load_case(cx: &mut AppCx<'_>) {
    let Some((key, mut s)) = current_study(cx) else {
        cx.notify(Notification::info(
            "New Load Case",
            "Create a study first (New Study).",
        ));
        return;
    };
    let layer = cx.doc_layer::<SimLayer>().map(|l| &*l);
    let active = case_index(layer, &key, &s);
    let mut case = s
        .cases
        .get(active)
        .cloned()
        .unwrap_or_else(|| LoadCaseDef::new(""));
    case.name = next_case_name(&s);
    s.cases.push(case);
    let new = s.cases.len() - 1;
    submit_study(cx, "New Load Case", key.clone(), &s);
    if let Some(l) = cx.doc_layer::<SimLayer>() {
        l.set_case(&key, new);
    }
}

fn start_bc(init: &ToolInit<'_>) -> Box<dyn Tool> {
    // A browser double-click (Edit) parked the item to edit in the layer.
    if let Some((key, case, item)) = init
        .env
        .doc_layer::<SimLayer>()
        .and_then(SimLayer::take_edit)
        && let Some((k, s)) = study_by_key(init.env.design, &key)
        && let Some(tool) = BcTool::editing(&init.env, k, &s, case, item)
        && tool.kind().command() == init.command
    {
        return Box::new(tool);
    }
    let kind = BcKind::ALL
        .into_iter()
        .find(|k| k.command() == init.command)
        .unwrap_or(BcKind::Fixed);
    Box::new(BcTool::new(init, kind))
}

fn open_panel(cx: &mut AppCx<'_>) {
    cx.open_panel(STUDY_PANEL);
}

/// One command of the module.
struct Cmd {
    id: CmdId,
    icon: IconId,
    label: &'static str,
    tooltip: &'static str,
    keywords: &'static [&'static str],
    group: GroupId,
    pinned: bool,
    action: CmdAction,
    enabler: Enabler,
}

fn bc_cmd(kind: BcKind) -> Cmd {
    Cmd {
        id: kind.command(),
        icon: kind.icon(),
        label: kind.menu_label(),
        tooltip: kind.tooltip(),
        keywords: kind.keywords(),
        group: if kind.is_load() {
            GROUP_LOADS
        } else {
            GROUP_CONSTRAINTS
        },
        pinned: matches!(
            kind,
            BcKind::Fixed | BcKind::Pin | BcKind::Force | BcKind::Pressure
        ),
        action: CmdAction::StartTool(start_bc),
        enabler: Enabler::When(has_structural_study),
    }
}

fn commands() -> Vec<Cmd> {
    let mut out = vec![
        Cmd {
            id: NEW_STUDY,
            icon: crate::icons::cmd::SIM_NEW_STUDY,
            label: "New Study…",
            tooltip: "Create a simulation study: static stress or modal frequencies on the visible or selected bodies",
            keywords: &[
                "simulation",
                "study",
                "fea",
                "fem",
                "static stress",
                "modal",
                "analysis",
            ],
            group: GROUP_STUDY,
            pinned: true,
            action: CmdAction::Run(run_new_study),
            enabler: Enabler::Always,
        },
        Cmd {
            id: STUDY_MATERIALS,
            icon: crate::icons::cmd::SIM_STUDY_MATERIALS,
            label: "Study Materials…",
            tooltip: "Choose the material each body uses in the study (default: same as the model)",
            keywords: &["material", "override", "study material", "same as model"],
            group: GROUP_MATERIALS,
            pinned: true,
            action: CmdAction::Run(run_study_materials),
            enabler: Enabler::When(has_study),
        },
    ];
    out.extend(BcKind::ALL.into_iter().map(bc_cmd));
    out.push(Cmd {
        id: NEW_LOAD_CASE,
        icon: crate::icons::cmd::SIM_NEW_LOAD_CASE,
        label: "New Load Case",
        tooltip: "Add a load case to the study: a copy of the active one, which then becomes active",
        keywords: &["load case", "clone", "duplicate", "case"],
        group: GROUP_CASES,
        pinned: true,
        action: CmdAction::Run(run_new_load_case),
        enabler: Enabler::When(has_structural_study),
    });
    out
}

/// Registers the module's workspace, tab, groups, commands, browser provider, layer and panel.
pub fn register(r: &mut Registrar<'_>) {
    crate::icons::register_set(r, crate::icons::cmd::SIM_SET);
    let mut ws = WorkspaceDef::new("sim", "Simulation", 10);
    ws.default_panels = vec![STUDY_PANEL];
    ws.on_enter = Some(open_panel);
    r.workspace(ws);
    r.toolbar_tab(TabDef {
        id: SETUP_TAB,
        workspace: SIM,
        label: "Setup",
        order: 0,
        contextual: None,
    });
    for (order, (id, label)) in [
        (GROUP_STUDY, "Study"),
        (GROUP_MATERIALS, "Materials"),
        (GROUP_CONSTRAINTS, "Constraints"),
        (GROUP_LOADS, "Loads"),
        (GROUP_CASES, "Load Case"),
    ]
    .into_iter()
    .enumerate()
    {
        r.toolbar_group(GroupDef {
            id,
            tab: SETUP_TAB,
            label,
            order: i32::try_from(order).unwrap_or(0) * 10,
        });
    }
    for (order, c) in (0i32..).zip(commands()) {
        r.command(
            CommandDef::new(c.id.0, c.label, c.action)
                .with_icon(c.icon)
                .with_tooltip(c.tooltip)
                .with_keywords(c.keywords)
                .with_enabler(c.enabler)
                .placed(Placement::Toolbar {
                    group: c.group,
                    pinned: c.pinned,
                    order: order * 10,
                }),
        );
    }
    r.browser_provider(Box::new(StudyBrowser));
    r.doc_layer(crate::layer::DocLayerDef {
        id: "sim.glyphs",
        create: layer::create,
    });
    r.panel(PanelDef {
        id: STUDY_PANEL,
        title: "Study",
        icon: IconId::NONE,
        slot: DockSlot::Right,
        workspaces: Some(vec![SIM]),
        create: panel::create,
    });
}
