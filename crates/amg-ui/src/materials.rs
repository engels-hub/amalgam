//! Physical materials in the UI (lane G, S17 MAT-03): Fusion's Physical Material dialog as a
//! dockable panel.
//!
//! - **Material browser** ([`MATERIALS_PANEL`], [`panel::MaterialBrowser`]): sections "In this
//!   design" (the design's own copies, with a drift badge and "Update from library"),
//!   "Built-in" and one per user library; search and category / process / family filters (the
//!   lists are rebuilt only when the input, the libraries or the design change); a property
//!   sheet in the design's display units with a provenance tooltip on every value and a
//!   warning glyph on `estimate` values.
//! - **Assignment**, always one [`CommitBatch`] (one undo step) built by
//!   [`amg_doc::assign_material_in`]: "Assign to selection", dragging a material onto a body
//!   row of the browser tree ([`drop::MaterialDropProvider`], the UI-07 drop hook) or onto a
//!   body in the viewport (the router's hover pick under the pointer). Mesh and solid bodies
//!   alike: everything works on `BodyId`s.
//! - **Libraries**: the built-in library at once; the user libraries (`*.toml` in
//!   [`libs::user_library_dir`]) load as a Background job with a spinner, again on "Reload
//!   libraries" and whenever the app window regains focus (so an edited library file shows its
//!   drift when the user comes back).
//! - **Appearance colours** ([`tint`]): bodies are drawn in the base colour of their
//!   appearance (the material's default appearance unless the body has its own), so an
//!   assignment is visible in the viewport. View state only.
//! - **Render adapter** ([`render`], MAT-02): an S17 appearance as plain linear floats
//!   (`RenderAppearance`, for RND-10) and as the RND-02 `amg_render::Material` the viewport
//!   draws; the browser's swatches and its "Appearance" sheet group use it.
//! - **Physical Material** command ([`PHYSICAL_MATERIAL_CMD`]) in SOLID ▸ Modify and
//!   MESH ▸ Modify, S-key search, and the context menu of bodies (viewport and browser).

pub mod drop;
pub mod libs;
pub mod panel;
pub mod render;
pub mod sheet;
pub mod tint;

use std::sync::Arc;

use amg_doc::{BodyId, Design};
use amg_materials::{LibrarySet, Material};

use crate::app::CommitBatch;
use crate::command::{CmdAction, CmdId, CommandDef, Placement};
use crate::marking::{ContextMenuProvider, ContextTarget};
use crate::module::{GroupId, PanelId, Registrar, UiModule};
use crate::panel::{DockSlot, PanelDef};

inventory::submit! { UiModule { id: "materials", register } }

/// The material browser panel.
pub const MATERIALS_PANEL: PanelId = PanelId("materials.browser");
/// "Physical Material": opens the material browser.
pub const PHYSICAL_MATERIAL_CMD: CmdId = CmdId("materials.physical_material");

/// The undo label of an assignment.
pub fn assign_label(m: &Material) -> String {
    format!("Physical Material: {}", m.name)
}

/// The commit assigning `m` to `bodies` (one undo step): the design copy if it is absent or
/// different, the default appearance where the bodies have none, and the body properties.
/// `None` if nothing would change (every body already has this material).
pub fn assign_batch(
    design: &Design,
    libs: &LibrarySet,
    bodies: &[BodyId],
    m: &Arc<Material>,
) -> Option<CommitBatch> {
    if bodies.is_empty() {
        return None;
    }
    let commands = amg_doc::assign_material_in(design, libs, bodies, m);
    (!commands.is_empty()).then(|| CommitBatch {
        label: assign_label(m),
        commands,
    })
}

/// The bodies of the selection (bodies, and the bodies of selected faces, edges and vertices),
/// once each, in selection order.
pub fn selected_bodies(sel: &crate::select::Selection) -> Vec<BodyId> {
    let mut out: Vec<BodyId> = Vec::new();
    for item in sel.items() {
        if let Some(b) = item.target.body()
            && !out.contains(&b)
        {
            out.push(b);
        }
    }
    out
}

/// "Physical Material" in the context menu of a body (viewport and browser rows).
#[derive(Debug)]
struct PhysicalMaterialMenu;

impl ContextMenuProvider for PhysicalMaterialMenu {
    fn fill(
        &self,
        _env: &crate::app::CmdEnv<'_>,
        target: &ContextTarget<'_>,
        out: &mut Vec<CmdId>,
    ) {
        let body = match target {
            ContextTarget::Viewport(Some(item)) => item.target.body().is_some(),
            // Framework body rows (UI-07 keys `body/<origin>:<slot>[@occurrence path]`).
            ContextTarget::Browser(key) => key.as_str().starts_with("body/"),
            _ => false,
        };
        if body {
            out.push(PHYSICAL_MATERIAL_CMD);
        }
    }
}

/// Registers the panel, the command, the drop target, the context-menu entry and the
/// appearance colours.
pub fn register(r: &mut Registrar<'_>) {
    crate::icons::register_set(r, crate::icons::cmd::MATERIALS_SET);
    r.panel(PanelDef {
        id: MATERIALS_PANEL,
        title: "Physical Material",
        icon: crate::icons::cmd::MATERIALS_PHYSICAL,
        slot: DockSlot::Right,
        workspaces: None,
        create: panel::create_panel,
    });
    r.command(
        CommandDef::new(
            PHYSICAL_MATERIAL_CMD.0,
            "Physical Material",
            CmdAction::Run(|cx| cx.open_panel(MATERIALS_PANEL)),
        )
        .with_tooltip(
            "Browse the material libraries and assign a physical material to bodies \
             (Assign to selection, or drag a material onto a body)",
        )
        .with_icon(crate::icons::cmd::MATERIALS_PHYSICAL)
        .with_keywords(&[
            "material", "physical", "density", "library", "assign", "PLA", "PETG", "resin",
            "titanium", "steel",
        ])
        .placed(Placement::Toolbar {
            group: GroupId("design.solid.modify"),
            pinned: false,
            order: 900,
        })
        .placed(Placement::Toolbar {
            group: GroupId("mesh.modify"),
            pinned: false,
            order: 900,
        }),
    );
    r.browser_provider(Box::new(drop::MaterialDropProvider));
    r.context_menu(Box::new(PhysicalMaterialMenu));
    r.doc_layer(crate::layer::DocLayerDef {
        id: tint::TINT_LAYER,
        create: tint::create_layer,
    });
}
