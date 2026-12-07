//! The Form (SubD) environment (lane C, S09 FRM-17), after Fusion's contextual Form environment.
//!
//! - **Create Form** ([`CREATE_FORM_CMD`], SOLID ▸ Create) adds a `form.create` node and opens
//!   it; Edit Feature on such a node opens it again, with the timeline rolled back to it.
//! - While a form is open ([`FORM_CONTEXT`]) the **FORM** tab is shown: Create, Modify,
//!   Symmetry, Utilities and Finish. The first three are filled by the Form tools (FRM-02 ff.).
//! - **Finish Form** ([`FINISH_FORM_CMD`]) leaves, and converts the body to a B-rep unless the
//!   [`FinishOutput`] preference keeps it as a Form body. Esc leaves a form nothing was changed in.
//! - **Display modes** ([`FormDisplay`], Ctrl+1 / 2 / 3) apply to the open form. Outside the
//!   environment Form bodies are drawn smooth.
//!
//! [`session`] holds the per-document state, [`display`] the tessellators and overlays, [`prefs`]
//! the preferences page and [`tool`] the base tool. Refinement and conversion run in jobs
//! ("Display body" and the recompute), which the status bar shows.

pub mod display;
pub mod prefs;
pub mod session;
pub mod tool;

use serde::{Deserialize, Serialize};

use crate::app::{AppCx, CmdEnv};
use crate::command::{CmdAction, CmdId, CommandDef, Enablement, Enabler, Placement};
use crate::design::{DESIGN, SKETCH_CONTEXT};
use crate::icons::cmd;
use crate::module::{ContextId, GroupDef, GroupId, Registrar, TabDef, TabId, UiModule};
use crate::timeline::{EditAction, FeatureUiInfo};
use crate::tool::{Tool, ToolInit};

pub use display::{CageTessellator, FormTessellator};
pub use session::{FORM_LAYER, FormLayer, FormSession, starter_cage};
pub use tool::FormTool;

inventory::submit! { UiModule { id: "form", register } }

/// The context of an open form (contextual FORM tab).
pub const FORM_CONTEXT: ContextId = ContextId("form.edit");
/// The FORM tab.
pub const FORM_TAB: TabId = TabId("form");

/// Create Form.
pub const CREATE_FORM_CMD: CmdId = CmdId("form.create_form");
/// Finish Form.
pub const FINISH_FORM_CMD: CmdId = CmdId("form.finish");
/// The base tool, started by the session whenever no other tool is active.
pub const FORM_SELECT_CMD: CmdId = CmdId("form.select");
/// Box display.
pub const DISPLAY_BOX_CMD: CmdId = CmdId("form.display_box");
/// Control-frame display.
pub const DISPLAY_FRAME_CMD: CmdId = CmdId("form.display_control_frame");
/// Smooth display.
pub const DISPLAY_SMOOTH_CMD: CmdId = CmdId("form.display_smooth");

/// The groups of the FORM tab.
pub mod groups {
    use crate::module::GroupId;
    /// CREATE.
    pub const CREATE: GroupId = GroupId("design.form.create");
    /// MODIFY.
    pub const MODIFY: GroupId = GroupId("design.form.modify");
    /// SYMMETRY.
    pub const SYMMETRY: GroupId = GroupId("design.form.symmetry");
    /// UTILITIES.
    pub const UTILITIES: GroupId = GroupId("design.form.utilities");
    /// FINISH FORM.
    pub const FINISH: GroupId = GroupId("design.form.finish");
}

/// How the open form is displayed.
#[derive(Copy, Clone, Debug, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum FormDisplay {
    /// The flat polygons of the control cage.
    Box,
    /// The smooth surface with the control cage over it.
    ControlFrame,
    /// The smooth surface.
    #[default]
    Smooth,
}

impl FormDisplay {
    /// The name shown in the UI.
    pub fn label(self) -> &'static str {
        match self {
            FormDisplay::Box => "Box",
            FormDisplay::ControlFrame => "Control Frame",
            FormDisplay::Smooth => "Smooth",
        }
    }
}

/// What Finish Form leaves (a preference, QUESTIONS #101; see [`prefs`]).
#[derive(Copy, Clone, Debug, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum FinishOutput {
    /// A B-rep body, through a `form.convert` node after the form.
    #[default]
    Brep,
    /// The Form body itself.
    Subd,
}

fn in_form(env: &CmdEnv<'_>) -> Enablement {
    if env.contexts.contains(&FORM_CONTEXT) {
        Enablement::Enabled
    } else {
        Enablement::Disabled("Only while a form is open".into())
    }
}

fn can_finish(env: &CmdEnv<'_>) -> Enablement {
    if env.contexts.contains(&SKETCH_CONTEXT) {
        Enablement::Disabled("Finish the open sketch first".into())
    } else {
        in_form(env)
    }
}

fn can_create(env: &CmdEnv<'_>) -> Enablement {
    if env.contexts.contains(&SKETCH_CONTEXT) {
        Enablement::Disabled("Finish the open sketch first".into())
    } else if env.contexts.contains(&FORM_CONTEXT) {
        Enablement::Disabled("Finish the open form first".into())
    } else if env.design.meta().mode == amg_doc::DesignMode::Direct {
        Enablement::Disabled("Forms need the timeline (parametric modeling)".into())
    } else {
        Enablement::Enabled
    }
}

fn start_tool(init: &ToolInit<'_>) -> Box<dyn Tool> {
    Box::new(FormTool::new(init))
}

fn shows(env: &CmdEnv<'_>, d: FormDisplay) -> bool {
    env.doc_layer::<FormLayer>()
        .is_some_and(|l| l.session().is_some() && l.display() == d)
}

/// Choosing the active mode again keeps it, like a radio button.
fn show(cx: &mut AppCx<'_>, d: FormDisplay) {
    if let Some(l) = cx.doc_layer::<FormLayer>() {
        l.set_display(d);
    }
    cx.request_repaint();
}

/// Registers the FORM tab, its commands, the session layer and the Form display.
pub fn register(r: &mut Registrar<'_>) {
    amg_features::form::link();
    crate::icons::register_set(r, cmd::FORM_SET);
    r.toolbar_tab(TabDef {
        id: FORM_TAB,
        workspace: DESIGN,
        label: "Form",
        order: -5,
        contextual: Some(FORM_CONTEXT),
    });
    for (order, (id, label)) in (0..).zip([
        (groups::CREATE, "Create"),
        (groups::MODIFY, "Modify"),
        (groups::SYMMETRY, "Symmetry"),
        (groups::UTILITIES, "Utilities"),
        (groups::FINISH, "Finish Form"),
    ]) {
        r.toolbar_group(GroupDef {
            id,
            tab: FORM_TAB,
            label,
            order: order * 10,
        });
    }
    r.doc_layer(FORM_LAYER);
    r.tessellator(FormTessellator);
    r.prefs_page(prefs::PAGE);
    // `form.convert` gets its info from its generic dialog.
    r.feature_ui(FeatureUiInfo {
        kind: "form.create",
        display_name: "Form",
        icon: cmd::FORM_CREATE_FORM,
        edit: EditAction::StartTool(start_tool),
    });
    r.command(
        CommandDef::new(
            CREATE_FORM_CMD.0,
            "Create Form",
            CmdAction::Run(session::create_form),
        )
        .with_icon(cmd::FORM_CREATE_FORM)
        .with_tooltip("Create a freeform (subdivision) body and open the Form environment")
        .with_keywords(&["form", "subd", "subdivision", "sculpt", "freeform", "t-spline"])
        .with_enabler(Enabler::When(can_create))
        // Not pinned, like Create Sketch: the SOLID tab's buttons are the owner's choice.
        .in_group(GroupId("design.solid.create"), 1),
    );
    r.command(
        CommandDef::new(
            FINISH_FORM_CMD.0,
            "Finish Form",
            CmdAction::Run(|cx| {
                if let Some(l) = cx.doc_layer::<FormLayer>() {
                    l.request_finish();
                }
                cx.request_repaint();
            }),
        )
        .with_icon(cmd::FORM_FINISH)
        .with_tooltip("Leave the Form environment and create the body")
        .with_keywords(&["form", "finish", "stop", "exit", "done"])
        .with_enabler(Enabler::When(can_finish))
        .placed(Placement::Toolbar {
            group: groups::FINISH,
            pinned: true,
            order: 0,
        }),
    );
    r.command(
        CommandDef::new(
            FORM_SELECT_CMD.0,
            "Select in Form",
            CmdAction::StartTool(start_tool),
        )
        .with_icon(cmd::FORM_SELECT)
        .with_tooltip("The Form environment's default tool")
        .with_keywords(&["form", "select"])
        .with_enabler(Enabler::When(in_form)),
    );
    type Get = fn(&CmdEnv<'_>) -> bool;
    type Set = fn(&mut AppCx<'_>, bool);
    let modes: [(CmdId, &str, _, &str, &str, Get, Set); 3] = [
        (
            DISPLAY_BOX_CMD,
            "Box Display",
            cmd::FORM_DISPLAY_BOX,
            "Ctrl+1",
            "Show the flat control cage",
            |env| shows(env, FormDisplay::Box),
            |cx, _| show(cx, FormDisplay::Box),
        ),
        (
            DISPLAY_FRAME_CMD,
            "Control Frame Display",
            cmd::FORM_DISPLAY_CONTROL_FRAME,
            "Ctrl+2",
            "Show the smooth body with its control cage",
            |env| shows(env, FormDisplay::ControlFrame),
            |cx, _| show(cx, FormDisplay::ControlFrame),
        ),
        (
            DISPLAY_SMOOTH_CMD,
            "Smooth Display",
            cmd::FORM_DISPLAY_SMOOTH,
            "Ctrl+3",
            "Show the smooth body",
            |env| shows(env, FormDisplay::Smooth),
            |cx, _| show(cx, FormDisplay::Smooth),
        ),
    ];
    for (order, (id, label, icon, shortcut, tooltip, get, set)) in (0..).zip(modes) {
        r.command(
            CommandDef::new(id.0, label, CmdAction::Toggle { get, set })
                .with_icon(icon)
                .with_tooltip(tooltip)
                .with_keywords(&["form", "display", "mode", "cage", "smooth"])
                .with_shortcut(shortcut)
                .with_enabler(Enabler::When(in_form))
                .placed(Placement::Toolbar {
                    group: groups::UTILITIES,
                    pinned: true,
                    order,
                }),
        );
    }
}
