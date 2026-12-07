//! Assembly UI (lane E, S06 §7, ASM-10).
//!
//! - **Browser.** Every component row has an activate radio button while the design has
//!   occurrences, and the active component is emphasised. Grounded occurrences show a pin,
//!   occurrences with an uncaptured move a pending marker. The root shows "Positions out of
//!   date" while [`amg_doc::joints::out_of_date`] is non-empty; clicking it captures the
//!   positions.
//! - **Row menus.** Component rows: New Component, Activate, Paste; occurrences also Ground /
//!   Unground, Copy, Move to Component and Delete. Bodies and Bodies folders: Create
//!   Components from Bodies; bodies also Move to Component. A menu opened on a selected row
//!   acts on the whole selection of that kind.
//! - **Commands** ([`cmd`]) do the same for the selection, from S-key search and the marking
//!   menu's overflow list.
//! - **Active component.** [`Document::set_active_component`]; tools read it from
//!   [`CmdEnv::active_component`] as the context of new features.
//! - **Timeline.** Icons and names of the assembly feature kinds.
//! - **Move / Copy** ([`moving`], ASM-02): triad, point to point and numeric fields; one
//!   `SetPendingPositions` per move (`SetOccurrenceTransforms` in Direct mode).
//! - **Position panel and prompt** ([`position`], ASM-02): Capture Position / Revert while
//!   moves are pending, and the Capture / Revert / Cancel prompt registered as the S11
//!   position guard ([`crate::guard`]).
//! - **Joint and Joint Origin** ([`joint`], ASM-11): Fusion's Joint dialog (snap picks with
//!   keypoint hover snapping, alignment, type, limits, animate) and the Joint Origin dialog;
//!   both also edit their timeline nodes. Every evaluated joint shows a glyph of its type at
//!   its origin ([`glyphs`]).
//! - **Joint-aware drag** ([`drag`], ASM-12): dragging a component in the viewport moves the
//!   mechanism through its joints live (joint solver, no recompute), stops at limits and says
//!   why in the status bar, shows DOF arrows on the dragged joints' glyphs, and the release
//!   leaves one pending move (rest values applied).
//! - **As-built Joint and Rigid Group** ([`as_built`], ASM-05): Fusion's dialogs for a joint
//!   between components where they already are (nothing moves) and for components that move
//!   as one; both also edit their timeline nodes.
//! - **Motion Link, Drive Joints and Motion Study** ([`motion`], [`study`], ASM-06): Fusion's
//!   dialogs for joints that move together, for setting joint values (one pending move) and
//!   for keyed motions over steps; studies are listed in the browser folder "Motion Studies".
//!
//! [`Document::set_active_component`]: amg_doc::Document::set_active_component

mod actions;
pub mod as_built;
mod browser;
pub mod drag;
pub mod glyphs;
pub mod joint;
pub mod motion;
pub mod moving;
pub mod position;
pub mod snap;
mod state;
pub mod study;

use amg_doc::DesignMode;

pub use actions::{selected_bodies, selected_occurrences};
pub use as_built::{
    AS_BUILT_JOINT_CMD, AsBuiltJointTool, AsBuiltSel, RIGID_GROUP_CMD, RigidGroupTool,
};
pub use drag::{DRAG_CMD, DRAG_LABEL, DragTool};
pub use glyphs::JointGlyph;
pub use joint::{JOINT_CMD, JOINT_ORIGIN_CMD, JointOriginTool, JointTab, JointTool};
pub use motion::{
    DRIVE_CMD, DRIVE_LABEL, DriveJointsTool, JointEntry, JointList, MOTION_LINK_CMD, MotionLinkTool,
};
pub use moving::{MOVE_CMD, MoveMode, MoveTool};
pub use position::{PositionPanel, PositionPrompt, guard_tool_start, position_labels};
pub use snap::{Snap, SnapPicker};
pub use state::{AssemblyLayer, Clip, LAYER_ID, OutOfDateFn};
pub use study::{LoopMode, MOTION_STUDY_CMD, MotionStudyTool, USE_FRAME_LABEL};

use crate::app::{AppCx, CmdEnv};
use crate::command::{CmdAction, CmdId, CommandDef, Enablement, Enabler};
use crate::layer::DocLayerDef;
use crate::marking::{ContextMenuProvider, ContextTarget};
use crate::module::{GroupId, IconId, Registrar, UiModule};
use crate::timeline::{EditAction, FeatureUiInfo};

inventory::submit! { UiModule { id: "assembly", register } }

/// Command ids.
pub mod cmd {
    use crate::command::CmdId;
    /// New Component in the active component.
    pub const NEW_COMPONENT: CmdId = CmdId("assembly.new_component");
    /// Activate the selected occurrence's component.
    pub const ACTIVATE: CmdId = CmdId("assembly.activate");
    /// Ground the selected occurrences.
    pub const GROUND: CmdId = CmdId("assembly.ground");
    /// Unground the selected occurrences.
    pub const UNGROUND: CmdId = CmdId("assembly.unground");
    /// Create Components from the selected bodies.
    pub const FROM_BODIES: CmdId = CmdId("assembly.components_from_bodies");
    /// Copy the selected occurrences.
    pub const COPY: CmdId = CmdId("assembly.copy");
    /// Paste into the active component.
    pub const PASTE: CmdId = CmdId("assembly.paste");
    /// Delete the selected occurrences.
    pub const DELETE: CmdId = CmdId("assembly.delete");
    /// Capture Position.
    pub const CAPTURE: CmdId = CmdId("assembly.capture_position");
    /// Revert the pending moves (ASM-02).
    pub const REVERT: CmdId = CmdId("assembly.revert_position");
    /// Move / Copy occurrences (ASM-02).
    pub const MOVE: CmdId = super::moving::MOVE_CMD;
    /// Joint (ASM-11).
    pub const JOINT: CmdId = super::joint::JOINT_CMD;
    /// Joint Origin (ASM-11).
    pub const JOINT_ORIGIN: CmdId = super::joint::JOINT_ORIGIN_CMD;
    /// As-built Joint (ASM-05).
    pub const AS_BUILT_JOINT: CmdId = super::as_built::AS_BUILT_JOINT_CMD;
    /// Rigid Group (ASM-05).
    pub const RIGID_GROUP: CmdId = super::as_built::RIGID_GROUP_CMD;
    /// Motion Link (ASM-06).
    pub const MOTION_LINK: CmdId = super::motion::MOTION_LINK_CMD;
    /// Drive Joints (ASM-06).
    pub const DRIVE_JOINTS: CmdId = super::motion::DRIVE_CMD;
    /// Motion Study (ASM-06).
    pub const MOTION_STUDY: CmdId = super::study::MOTION_STUDY_CMD;

    /// The selection and browser commands of ASM-10 (Move and Revert are separate).
    pub const ALL: [CmdId; 9] = [
        NEW_COMPONENT,
        ACTIVATE,
        GROUND,
        UNGROUND,
        FROM_BODIES,
        COPY,
        PASTE,
        DELETE,
        CAPTURE,
    ];
}

/// Menu entries and accessible names of the row items (followed by the row's label where
/// they belong to one component or occurrence).
pub mod labels {
    /// Menu: New Component.
    pub const NEW_COMPONENT: &str = "New Component";
    /// Menu: Activate; radio: "Activate <row>".
    pub const ACTIVATE: &str = "Activate";
    /// Menu: Ground.
    pub const GROUND: &str = "Ground";
    /// Menu: Unground.
    pub const UNGROUND: &str = "Unground";
    /// Menu: Create Components from Bodies.
    pub const FROM_BODIES: &str = "Create Components from Bodies";
    /// Menu: Copy.
    pub const COPY: &str = "Copy";
    /// Menu: Paste.
    pub const PASTE: &str = "Paste";
    /// Menu: Delete.
    pub const DELETE: &str = "Delete";
    /// Submenu: Move to Component.
    pub const MOVE_TO: &str = "Move to Component";
    /// Marker: "Grounded <row>".
    pub const GROUNDED: &str = "Grounded";
    /// Marker: "Position not captured <row>".
    pub const PENDING: &str = "Position not captured";
    /// The root badge; its action is Capture Position.
    pub const OUT_OF_DATE: &str = "Positions out of date: Capture Position";
}

/// The icons this module adds to the UI-23 registry (Tabler file stems).
pub mod icon_ids {
    use crate::module::IconId;
    /// Grounded marker and Ground.
    pub const GROUNDED: IconId = IconId("pin");
    /// Unground.
    pub const UNGROUND: IconId = IconId("pinned-off");
    /// The chosen radio button and Activate.
    pub const ACTIVE: IconId = crate::icons::ids::CIRCLE_CENTER;
    /// An unchosen radio button.
    pub const INACTIVE: IconId = IconId("circle");
    /// Pending-position marker.
    pub const PENDING: IconId = IconId("arrows-move");
    /// "Positions out of date" badge.
    pub const OUT_OF_DATE: IconId = IconId("alert-triangle");
    /// Capture Position.
    pub const CAPTURE: IconId = IconId("map-pin-check");
    /// Move / Copy.
    pub const MOVE: IconId = IconId("arrows-move");
    /// Revert.
    pub const REVERT: IconId = crate::icons::ids::UNDO;
    /// Copy.
    pub const COPY: IconId = IconId("copy");
    /// Paste.
    pub const PASTE: IconId = IconId("clipboard");
    /// Create Components from Bodies.
    pub const FROM_BODIES: IconId = IconId("box-multiple");
}

macro_rules! svg {
    ($name:literal) => {
        include_bytes!(concat!("../../assets/icons/", $name, ".svg"))
    };
}

const ICONS: &[(IconId, &[u8])] = &[
    (icon_ids::GROUNDED, svg!("pin")),
    (icon_ids::UNGROUND, svg!("pinned-off")),
    (icon_ids::INACTIVE, svg!("circle")),
    (icon_ids::PENDING, svg!("arrows-move")),
    (icon_ids::OUT_OF_DATE, svg!("alert-triangle")),
    (icon_ids::CAPTURE, svg!("map-pin-check")),
    (icon_ids::COPY, svg!("copy")),
    (icon_ids::PASTE, svg!("clipboard")),
    (icon_ids::FROM_BODIES, svg!("box-multiple")),
    (IconId("joint-rigid"), svg!("joint-rigid")),
    (IconId("joint-revolute"), svg!("joint-revolute")),
    (IconId("joint-slider"), svg!("joint-slider")),
    (IconId("joint-cylindrical"), svg!("joint-cylindrical")),
    (IconId("joint-pin-slot"), svg!("joint-pin-slot")),
    (IconId("joint-planar"), svg!("joint-planar")),
    (IconId("joint-ball"), svg!("joint-ball")),
];

fn need(ok: bool, reason: &'static str) -> Enablement {
    if ok {
        Enablement::Enabled
    } else {
        Enablement::disabled(reason)
    }
}

/// The component of the one selected occurrence.
fn selected_component(env: &CmdEnv<'_>) -> Option<amg_doc::ComponentId> {
    match selected_occurrences(env).as_slice() {
        [o] => env.design.occurrence(*o).map(|o| o.component),
        _ => None,
    }
}

fn any_selected_grounded(env: &CmdEnv<'_>, grounded: bool) -> bool {
    selected_occurrences(env).iter().any(|o| {
        env.design
            .occurrence(*o)
            .is_some_and(|d| d.grounded == grounded)
    })
}

fn can_activate(env: &CmdEnv<'_>) -> Enablement {
    need(
        selected_component(env).is_some_and(|c| c != env.active_component),
        "Select one occurrence of a component that is not active",
    )
}

fn can_ground(env: &CmdEnv<'_>) -> Enablement {
    need(
        any_selected_grounded(env, false),
        "Select an occurrence that is not grounded",
    )
}

fn can_unground(env: &CmdEnv<'_>) -> Enablement {
    need(
        any_selected_grounded(env, true),
        "Select a grounded occurrence",
    )
}

fn has_occurrence(env: &CmdEnv<'_>) -> Enablement {
    need(
        !selected_occurrences(env).is_empty(),
        "Select an occurrence",
    )
}

fn can_paste(env: &CmdEnv<'_>) -> Enablement {
    need(
        !actions::pastable(env, env.active_component).is_empty(),
        "Copy an occurrence that can be placed in the active component",
    )
}

fn can_create(env: &CmdEnv<'_>) -> Enablement {
    if let Some(reason) = actions::bodies_blocked(env) {
        return Enablement::disabled(reason);
    }
    need(!selected_bodies(env).is_empty(), "Select bodies")
}

fn can_capture(env: &CmdEnv<'_>) -> Enablement {
    let stale = env
        .doc_layer::<AssemblyLayer>()
        .is_some_and(|l| !l.out_of_date().is_empty());
    need(
        env.design.meta().mode == DesignMode::History
            && (env.design.has_pending_positions() || stale),
        "There is no position to capture",
    )
}

fn can_revert(env: &CmdEnv<'_>) -> Enablement {
    need(
        env.design.meta().mode == DesignMode::History && env.design.has_pending_positions(),
        "No component was moved",
    )
}

fn run_new_component(cx: &mut AppCx<'_>) {
    let parent = cx.env().active_component;
    actions::new_component(cx, parent);
}

fn run_activate(cx: &mut AppCx<'_>) {
    let component = selected_component(&cx.env());
    if let Some(c) = component {
        actions::activate(cx, c);
    }
}

fn run_ground(cx: &mut AppCx<'_>) {
    let occs = selected_occurrences(&cx.env());
    actions::set_grounded(cx, &occs, true);
}

fn run_unground(cx: &mut AppCx<'_>) {
    let occs = selected_occurrences(&cx.env());
    actions::set_grounded(cx, &occs, false);
}

fn run_from_bodies(cx: &mut AppCx<'_>) {
    let bodies = selected_bodies(&cx.env());
    actions::create_components(cx, &bodies);
}

fn run_copy(cx: &mut AppCx<'_>) {
    let occs = selected_occurrences(&cx.env());
    actions::copy(cx, &occs);
}

fn run_paste(cx: &mut AppCx<'_>) {
    let target = cx.env().active_component;
    actions::paste(cx, target);
}

fn run_delete(cx: &mut AppCx<'_>) {
    let occs = selected_occurrences(&cx.env());
    actions::delete(cx, occs);
}

/// Adds the commands for the selection to the marking menu's overflow list. The browser rows
/// have their own entries.
struct ViewportEntries;

impl ContextMenuProvider for ViewportEntries {
    fn fill(&self, env: &CmdEnv<'_>, target: &ContextTarget<'_>, out: &mut Vec<CmdId>) {
        if !matches!(target, ContextTarget::Viewport(_)) {
            return;
        }
        if !selected_occurrences(env).is_empty() {
            if can_activate(env).is_enabled() {
                out.push(cmd::ACTIVATE);
            }
            if can_ground(env).is_enabled() {
                out.push(cmd::GROUND);
            }
            if can_unground(env).is_enabled() {
                out.push(cmd::UNGROUND);
            }
            out.extend([cmd::COPY, cmd::DELETE]);
        }
        if can_paste(env).is_enabled() {
            out.push(cmd::PASTE);
        }
        if can_create(env).is_enabled() {
            out.push(cmd::FROM_BODIES);
        }
        if can_capture(env).is_enabled() {
            out.push(cmd::CAPTURE);
        }
        if can_revert(env).is_enabled() {
            out.push(cmd::REVERT);
        }
        if !selected_occurrences(env).is_empty() {
            out.push(cmd::MOVE);
        }
    }
}

/// One command: id, label, icon, enablement, action.
type Row = (CmdId, &'static str, IconId, Enabler, fn(&mut AppCx<'_>));

/// Registers the module's icons, commands, browser rows, document layer and timeline info.
pub fn register(r: &mut Registrar<'_>) {
    crate::icons::register_set(r, crate::icons::cmd::ASSEMBLY_SET);
    amg_features::assembly::link();
    for (id, bytes) in ICONS {
        r.icon(*id, bytes);
    }
    r.doc_layer(DocLayerDef {
        id: LAYER_ID,
        create: || Box::new(AssemblyLayer::default()),
    });
    r.browser_provider(Box::new(browser::AssemblyRows));
    r.context_menu(Box::new(ViewportEntries));
    r.position_guard(position::guard);
    r.viewport_grab(drag::grab);
    let commands: [Row; 10] = [
        (
            cmd::NEW_COMPONENT,
            labels::NEW_COMPONENT,
            crate::icons::cmd::ASSEMBLY_NEW_COMPONENT,
            Enabler::Always,
            run_new_component,
        ),
        (
            cmd::ACTIVATE,
            "Activate Component",
            crate::icons::cmd::ASSEMBLY_ACTIVATE,
            Enabler::When(can_activate),
            run_activate,
        ),
        (
            cmd::GROUND,
            labels::GROUND,
            crate::icons::cmd::ASSEMBLY_GROUND,
            Enabler::When(can_ground),
            run_ground,
        ),
        (
            cmd::UNGROUND,
            labels::UNGROUND,
            crate::icons::cmd::ASSEMBLY_UNGROUND,
            Enabler::When(can_unground),
            run_unground,
        ),
        (
            cmd::FROM_BODIES,
            labels::FROM_BODIES,
            crate::icons::cmd::ASSEMBLY_COMPONENTS_FROM_BODIES,
            Enabler::When(can_create),
            run_from_bodies,
        ),
        (
            cmd::COPY,
            "Copy Occurrence",
            crate::icons::cmd::ASSEMBLY_COPY,
            Enabler::When(has_occurrence),
            run_copy,
        ),
        (
            cmd::PASTE,
            "Paste Occurrence",
            crate::icons::cmd::ASSEMBLY_PASTE,
            Enabler::When(can_paste),
            run_paste,
        ),
        (
            cmd::DELETE,
            "Delete Occurrence",
            crate::icons::cmd::ASSEMBLY_DELETE,
            Enabler::When(has_occurrence),
            run_delete,
        ),
        (
            cmd::CAPTURE,
            "Capture Position",
            crate::icons::cmd::ASSEMBLY_CAPTURE_POSITION,
            Enabler::When(can_capture),
            actions::capture,
        ),
        (
            cmd::REVERT,
            "Revert Position",
            crate::icons::cmd::ASSEMBLY_REVERT_POSITION,
            Enabler::When(can_revert),
            position::revert,
        ),
    ];
    for (id, label, icon, enabled, run) in commands {
        r.command(
            CommandDef::new(id.0, label, CmdAction::Run(run))
                .with_icon(icon)
                .with_enabler(enabled)
                .with_keywords(&["assembly", "component"]),
        );
    }
    r.command(
        CommandDef::new(MOVE_CMD.0, "Move/Copy", CmdAction::StartTool(moving::start))
            .with_icon(crate::icons::cmd::ASSEMBLY_MOVE)
            .with_enabler(Enabler::When(moving::can_move))
            .with_tooltip("Move or copy components: triad, point to point or values")
            .with_keywords(&[
                "assembly",
                "component",
                "move",
                "copy",
                "rotate",
                "translate",
            ])
            .in_group(GroupId("design.solid.assemble"), 10),
    );
    r.command(
        CommandDef::new(
            JOINT_CMD.0,
            "Joint",
            CmdAction::StartTool(joint::start_joint),
        )
        .with_icon(crate::icons::cmd::ASSEMBLY_JOINT)
        .with_enabler(Enabler::When(joint::can_joint))
        .with_tooltip("Join two components at snap points: type, alignment, limits, animate")
        .with_keywords(&[
            "assembly",
            "component",
            "joint",
            "revolute",
            "slider",
            "rigid",
            "mate",
        ])
        .in_group(GroupId("design.solid.assemble"), 20),
    );
    r.command(
        CommandDef::new(
            JOINT_ORIGIN_CMD.0,
            "Joint Origin",
            CmdAction::StartTool(joint::start_joint_origin),
        )
        .with_icon(crate::icons::cmd::ASSEMBLY_JOINT_ORIGIN)
        .with_tooltip("A joint origin on geometry, for later joints")
        .with_keywords(&["assembly", "component", "joint", "origin", "frame"])
        .in_group(GroupId("design.solid.assemble"), 30),
    );
    r.command(
        CommandDef::new(
            AS_BUILT_JOINT_CMD.0,
            "As-built Joint",
            CmdAction::StartTool(as_built::start_as_built),
        )
        .with_icon(crate::icons::cmd::ASSEMBLY_AS_BUILT_JOINT)
        .with_enabler(Enabler::When(as_built::can_as_built))
        .with_tooltip("Join two components where they are now: nothing moves")
        .with_keywords(&[
            "assembly",
            "component",
            "joint",
            "as-built",
            "as built",
            "revolute",
            "slider",
        ])
        .in_group(GroupId("design.solid.assemble"), 25),
    );
    r.command(
        CommandDef::new(
            RIGID_GROUP_CMD.0,
            "Rigid Group",
            CmdAction::StartTool(as_built::start_rigid_group),
        )
        .with_icon(crate::icons::cmd::ASSEMBLY_RIGID_GROUP)
        .with_enabler(Enabler::When(as_built::can_rigid_group))
        .with_tooltip("Lock components together so they move as one")
        .with_keywords(&["assembly", "component", "rigid", "group", "lock"])
        .in_group(GroupId("design.solid.assemble"), 40),
    );
    r.command(
        CommandDef::new(
            MOTION_LINK_CMD.0,
            "Motion Link",
            CmdAction::StartTool(motion::start_motion_link),
        )
        .with_icon(crate::icons::cmd::ASSEMBLY_MOTION_LINK)
        .with_enabler(Enabler::When(motion::can_move_joints))
        .with_tooltip("Link the motion of two joints: gears, rack and pinion, screw")
        .with_keywords(&[
            "assembly", "joint", "motion", "link", "gear", "ratio", "rack", "screw",
        ])
        .in_group(GroupId("design.solid.assemble"), 50),
    );
    r.command(
        CommandDef::new(
            DRIVE_CMD.0,
            DRIVE_LABEL,
            CmdAction::StartTool(motion::start_drive),
        )
        .with_icon(crate::icons::cmd::ASSEMBLY_DRIVE_JOINTS)
        .with_enabler(Enabler::When(motion::can_move_joints))
        .with_tooltip("Set a joint to an angle or a distance; the mechanism follows")
        .with_keywords(&["assembly", "joint", "motion", "drive", "angle", "position"])
        .in_group(GroupId("design.solid.assemble"), 60),
    );
    r.command(
        CommandDef::new(
            MOTION_STUDY_CMD.0,
            "Motion Study",
            CmdAction::StartTool(study::start_motion_study),
        )
        .with_icon(crate::icons::cmd::ASSEMBLY_MOTION_STUDY)
        .with_enabler(Enabler::When(motion::can_move_joints))
        .with_tooltip("Move joints through values over steps and play the mechanism")
        .with_keywords(&["assembly", "joint", "motion", "study", "animate", "play"])
        .in_group(GroupId("design.solid.assemble"), 70),
    );
    for (kind, display_name, icon, start) in [
        (
            amg_features::assembly::AS_BUILT_JOINT_KIND,
            "As-built Joint",
            crate::icons::cmd::ASSEMBLY_AS_BUILT_JOINT,
            as_built::start_as_built
                as fn(&crate::tool::ToolInit<'_>) -> Box<dyn crate::tool::Tool>,
        ),
        (
            amg_features::assembly::RIGID_GROUP_KIND,
            "Rigid Group",
            crate::icons::cmd::ASSEMBLY_RIGID_GROUP,
            as_built::start_rigid_group,
        ),
        (
            amg_features::assembly::MOTION_LINK_KIND,
            "Motion Link",
            crate::icons::cmd::ASSEMBLY_MOTION_LINK,
            motion::start_motion_link,
        ),
        (
            amg_features::assembly::JOINT_KIND,
            "Joint",
            crate::icons::cmd::ASSEMBLY_JOINT,
            joint::start_joint,
        ),
        (
            amg_features::assembly::JOINT_ORIGIN_KIND,
            "Joint Origin",
            crate::icons::cmd::ASSEMBLY_JOINT_ORIGIN,
            joint::start_joint_origin,
        ),
    ] {
        r.feature_ui(FeatureUiInfo {
            kind,
            display_name,
            icon,
            edit: EditAction::StartTool(start),
        });
    }
    for (kind, display_name, icon) in [
        (
            amg_doc::positions::CAPTURE_POSITION_KIND,
            "Capture Position",
            crate::icons::cmd::ASSEMBLY_CAPTURE_POSITION,
        ),
        (
            amg_features::assembly::BODIES_TO_COMPONENTS_KIND,
            "Move Bodies",
            crate::icons::cmd::ASSEMBLY_COMPONENTS_FROM_BODIES,
        ),
    ] {
        r.feature_ui(FeatureUiInfo {
            kind,
            display_name,
            icon,
            edit: EditAction::NotEditable,
        });
    }
}
