//! Mesh tools UI (lane C, S07): the MESH tab of the Design workspace (QUESTIONS #25).
//!
//! MESH-23 (Phase 1 workspace):
//! - **Toolbar and search.** One command per op ([`MeshOp`]: Repair, Remesh, Reduce, Smooth,
//!   Plane Cut, Shell, Combine (MESH-27), Separate, Reverse Normal, Erase and Fill, Wrap in
//!   *Modify*; Generate Face Groups and Convert Mesh (MESH-13) in *Prepare*) plus [`ANALYSIS_CMD`] in *Inspect*. Every command is in a MESH
//!   toolbar group and in S-key search (labels end in `…` for commands that open a dialog).
//!   *Create* holds Insert Mesh (MESH-32): IO-15's [`crate::io::INSERT_MESH_CMD`], placed there
//!   by the `io` module, so it is the same command as File ▸ Import ▸ Insert Mesh….
//! - **Dialogs** ([`tool::MeshOpTool`]; Combine: [`combine::CombineTool`]) are hand-built on the framework API (UI-03 tools and
//!   previews, UI-04 selection, UI-15 widgets) and migrate to the UI-05 generic renderer in
//!   Phase 2. Each one creates the op's MESH-16/26/18/12 timeline feature (Combine: MESH-27's `mesh.combine`).
//! - **Previews** go through `Document::preview` as cancellable, latest-wins jobs; inputs above
//!   `amg_features::mesh::PREVIEW_PROXY_FACES` (2 M) are previewed on a decimated proxy. The
//!   full compute after OK is the document's recompute job (progress and Cancel in the jobs
//!   panel, UI-10).
//! - **Mesh Analysis panel** ([`analysis::AnalysisPanel`]): the MESH-02/19 report of the
//!   selected mesh body as a background job, with the defective faces on the `Error`
//!   highlight layer (RND-04) through `AppCx::set_highlight`.
//!
//! MESH-11: **Wall Thickness** ([`THICKNESS_CMD`], *Inspect*) opens [`thickness::ThicknessPanel`];
//! [`thickness::ThicknessLayer`] computes the per-vertex thickness as a cancellable job (GPU
//! when the renderer has one, else CPU) and shows it as an RND-08 field overlay with a legend.
//!
//! MESH-15: **Soft Move** ([`SOFT_MOVE_CMD`], *Modify*) opens [`soft_move::SoftMoveTool`]: move
//! face groups with the UI-06 triad, the surface around them following with a radial or
//! geodesic falloff; the drag previews a proxy of the moving region as a tool overlay.

pub mod analysis;
pub mod combine;
pub mod convert;
pub mod ops;
pub mod soft_move;
pub mod thickness;
pub mod tool;

use crate::app::CmdEnv;
use crate::command::{CmdAction, CmdId, CommandDef, Enablement, Enabler, Placement};
use crate::design::DESIGN;
use crate::module::{GroupDef, GroupId, TabDef, TabId};
use crate::module::{Registrar, UiModule};
use crate::panel::{DockSlot, PanelDef};
use crate::tool::{Tool, ToolInit};

pub use analysis::{ANALYSIS_PANEL, AnalysisPanel, DefectFaces, MeshAnalysis, analyse};
pub use combine::CombineTool;
pub use convert::{ConvertMenu, ConvertTool};
pub use ops::{MeshOp, OpParams};
pub use soft_move::{SOFT_MOVE_CMD, SoftMoveTool};
pub use thickness::{
    THICKNESS_CMD, THICKNESS_LAYER, THICKNESS_PANEL, ThicknessLayer, ThicknessPanel,
    ThicknessResult, ThicknessSettings,
};
pub use tool::MeshOpTool;

inventory::submit! { UiModule { id: "mesh", register } }

/// The MESH toolbar tab.
pub const MESH_TAB: TabId = TabId("mesh");
/// Opens the Mesh Analysis panel.
pub const ANALYSIS_CMD: CmdId = CmdId("mesh.analysis");

/// Every command this module registers: the ops, then the analysis.
pub fn command_ids() -> Vec<CmdId> {
    MeshOp::ALL
        .iter()
        .map(|o| o.cmd())
        .chain([ANALYSIS_CMD])
        .collect()
}

/// Enabled while the design has a mesh body.
fn has_mesh_body(env: &CmdEnv<'_>) -> Enablement {
    if analysis::mesh_bodies(env.evaluated).next().is_some() {
        Enablement::Enabled
    } else {
        Enablement::disabled("The design has no mesh body")
    }
}

macro_rules! starters {
    ($($name:ident => $op:path),* $(,)?) => {
        $(fn $name(init: &ToolInit<'_>) -> Box<dyn Tool> {
            Box::new(MeshOpTool::new($op, init))
        })*
        /// The `StartTool` factory of `op`.
        fn starter(op: MeshOp) -> fn(&ToolInit<'_>) -> Box<dyn Tool> {
            match op {
                $($op => $name,)*
                MeshOp::Combine => start_combine,
                MeshOp::Convert => start_convert,
            }
        }
    };
}

/// The Combine dialog has its own tool (two body fields).
fn start_combine(init: &ToolInit<'_>) -> Box<dyn Tool> {
    Box::new(CombineTool::new(init))
}

/// The Convert Mesh dialog has its own tool (method, hide source).
fn start_convert(init: &ToolInit<'_>) -> Box<dyn Tool> {
    Box::new(ConvertTool::new(init))
}

starters! {
    start_repair => MeshOp::Repair,
    start_remesh => MeshOp::Remesh,
    start_reduce => MeshOp::Reduce,
    start_smooth => MeshOp::Smooth,
    start_plane_cut => MeshOp::PlaneCut,
    start_shell => MeshOp::Shell,
    start_separate => MeshOp::Separate,
    start_reverse_normal => MeshOp::ReverseNormal,
    start_erase_fill => MeshOp::EraseFill,
    start_wrap => MeshOp::Wrap,
    start_face_groups => MeshOp::FaceGroups,
}

/// The Soft Move tool (MESH-15).
fn start_soft_move(init: &ToolInit<'_>) -> Box<dyn Tool> {
    Box::new(SoftMoveTool::new(init))
}

/// Registers the module's workspaces, tabs, groups and panels.
pub fn register(r: &mut Registrar<'_>) {
    crate::icons::register_set(r, crate::icons::cmd::MESH_SET);
    r.toolbar_tab(TabDef {
        id: MESH_TAB,
        workspace: DESIGN,
        label: "Mesh",
        order: 20,
        contextual: None,
    });
    for (order, (id, label)) in [
        (ops::GROUP_CREATE.0, "Create"),
        (ops::GROUP_PREPARE.0, "Prepare"),
        (ops::GROUP_MODIFY.0, "Modify"),
        (ops::GROUP_INSPECT.0, "Inspect"),
    ]
    .into_iter()
    .enumerate()
    {
        r.toolbar_group(GroupDef {
            id: GroupId(id),
            tab: MESH_TAB,
            label,
            order: order as i32 * 10,
        });
    }
    for (order, op) in (0i32..).zip(MeshOp::ALL) {
        r.command(
            CommandDef::new(op.cmd().0, op.label(), CmdAction::StartTool(starter(op)))
                .with_icon(op.icon())
                .with_tooltip(op.tooltip())
                .with_keywords(op.keywords())
                .with_enabler(Enabler::When(has_mesh_body))
                .placed(Placement::Toolbar {
                    group: op.group(),
                    pinned: op.pinned(),
                    order: order * 10,
                }),
        );
    }
    r.command(
        CommandDef::new(
            SOFT_MOVE_CMD.0,
            "Soft Move…",
            CmdAction::StartTool(start_soft_move),
        )
        .with_icon(crate::icons::cmd::MESH_SOFT_MOVE)
        .with_tooltip("Move face groups; the surface around them follows with a smooth falloff")
        .with_keywords(&[
            "direct edit",
            "push",
            "pull",
            "deform",
            "falloff",
            "sculpt",
            "move",
        ])
        .with_enabler(Enabler::When(has_mesh_body))
        .placed(Placement::Toolbar {
            group: ops::GROUP_MODIFY,
            pinned: false,
            order: 1000,
        }),
    );
    r.command(
        CommandDef::new(
            ANALYSIS_CMD.0,
            "Mesh Analysis",
            CmdAction::Run(|cx| cx.open_panel(ANALYSIS_PANEL)),
        )
        .with_icon(crate::icons::cmd::MESH_ANALYSIS)
        .with_tooltip("Report and highlight holes, non-manifold, flipped and intersecting faces")
        .with_keywords(&["inspect", "defects", "check", "watertight", "manifold"])
        .placed(Placement::Toolbar {
            group: ops::GROUP_INSPECT,
            pinned: true,
            order: 0,
        }),
    );
    r.panel(PanelDef {
        id: ANALYSIS_PANEL,
        title: "Mesh Analysis",
        icon: crate::module::IconId::NONE,
        slot: DockSlot::Right,
        workspaces: Some(vec![DESIGN]),
        create: analysis::create_panel,
    });
    r.command(
        CommandDef::new(
            THICKNESS_CMD.0,
            "Wall Thickness",
            CmdAction::Run(|cx| cx.open_panel(THICKNESS_PANEL)),
        )
        .with_icon(crate::icons::cmd::MESH_WALL_THICKNESS)
        .with_tooltip("Colour the mesh by its wall thickness and mark walls below a minimum")
        .with_keywords(&["inspect", "thin", "wall", "thickness", "printability"])
        .with_enabler(Enabler::When(has_mesh_body))
        .placed(Placement::Toolbar {
            group: ops::GROUP_INSPECT,
            pinned: false,
            order: 10,
        }),
    );
    r.panel(PanelDef {
        id: THICKNESS_PANEL,
        title: "Wall Thickness",
        icon: crate::module::IconId::NONE,
        slot: DockSlot::Right,
        workspaces: Some(vec![DESIGN]),
        create: thickness::create_panel,
    });
    r.doc_layer(crate::layer::DocLayerDef {
        id: THICKNESS_LAYER,
        create: thickness::create_layer,
    });
    r.context_menu(Box::new(ConvertMenu));
}
