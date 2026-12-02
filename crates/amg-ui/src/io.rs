//! Import/export UI (lane G, S12 IO-15): File ▸ Import ▸ Insert Mesh… (also the MESH tab's
//! *Create* group, MESH-32), File ▸ Export ▸ Export…, drag and drop onto the window, the import
//! and export dialogs.
//!
//! - **Insert Mesh / Import** ([`ImportDialog`]). The file is read once on a job (progress and
//!   Cancel in the dialog and in the jobs panel, UI-10) with the raw options of
//!   [`amg_features::io::raw_options`]; the dialog shows format, a unit dropdown (declared /
//!   assumed), the extents in mm and inches under the chosen unit and up axis, the build-volume
//!   fit (the design's print setup, else the remembered default bed), merge or separate, and
//!   the reader's warnings. A unit change recomputes the shown extents from the raw bounding
//!   box: the file is not read again. OK builds the "Insert <file>" transaction on a second
//!   job and applies it as one undo entry ([`amg_features::io::ImportPlan`]).
//! - **Drag and drop.** Every dropped file that is not an `.amg` design opens the import dialog
//!   (a registered [`crate::dialog::DropHandler`]); the reader sniffs the format, and a file it
//!   cannot read ends in the `IoError` toast with its hint. A STEP file (`.step`, `.stp`, or
//!   STEP content under another extension) opens the STEP dialog instead (IO-21).
//! - **STEP import** (IO-21, [`BrepImportDialog`]): File ▸ Import ▸ Import… (all formats,
//!   [`brep_import::ImportPicker`]) and drag and drop. The file is read, healed and checked once
//!   on a job (progress, spinner, Cancel); the dialog shows the plan: product tree with names
//!   and colours, body / part / assembly counts, the declared unit and the size, components or
//!   bodies, the health report. OK builds the plan on a job and applies it as one undo entry
//!   (`io.import_brep` features, ASM-01 components and occurrences).
//! - **Export** ([`ExportDialog`]): format, selection (all visible / selected bodies), unit,
//!   3MF flavour (Generic, Orca/Bambu), the refinement preset when a solid body exists
//!   (IO-09: Low, Medium, High, Custom), the validity report with "Repair first" (adds MESH-04
//!   `mesh.repair` features, then exports) and "Export anyway", progress and Cancel. STEP
//!   (IO-21): the solid bodies of the design or of the selection with their components, names
//!   and colours, AP242 / AP214 / AP203, in mm.
//! - **Remembered choices** per format in `io-prefs.json` ([`prefs`]).
//!
//! - **Canvas** (IO-10, [`canvas`], [`canvas_tool`]): Insert ▸ Canvas… places a PNG or JPEG
//!   picture on a plane (opacity, position, rotation, flip), Calibrate scales it from two
//!   picture points and their real distance; canvases are `io.canvas` extension records listed
//!   in the browser's "Canvases" folder.
//!
//! The dialogs are [`crate::dialog::AppDialog`]s (import, export) and tools (canvas); no file
//! is read or written on the UI thread.

pub mod brep_import;
pub mod canvas;
pub mod canvas_tool;
pub mod export;
pub mod import;
pub mod prefs;

use crate::command::{CmdAction, CmdId, CommandDef, Enablement, Enabler, Placement};
use crate::module::{GroupId, Registrar, UiModule};
use crate::tool::{Tool, ToolInit};

pub use brep_import::{
    BREP_IMPORT_TITLE, BrepImportDialog, BrepLoaded, BrepSummary, IGES_IMPORT_TITLE, ImportPicker,
    brep_format, brep_import_title, import_filters,
};
pub use canvas::{CALIBRATE_CMD, CANVAS_CMD, CanvasLayer, PictureState, Preview, ShownCanvas};
pub use canvas_tool::{CalibrateTool, CanvasTool, PlaneChoice};
pub use export::{
    ExportDialog, Outcome, brep_available, dialog_formats, export_formats, is_brep_format,
    step_available,
};
pub use import::{
    BACKGROUND_THRESHOLD, ImportDialog, IoJobError, Loaded, UnitSel, bed_fit, fmt_size,
    up_axis_extents,
};
pub use prefs::{ExportPref, ImportPref, IoPrefs, StepSchemaPref, set_prefs_path};

inventory::submit! { UiModule { id: "io", register } }

/// File ▸ Import ▸ Insert Mesh…
pub const INSERT_MESH_CMD: CmdId = CmdId("io.insert_mesh");
/// File ▸ Import ▸ Import… (every format: STEP and meshes; IO-21).
pub const IMPORT_CMD: CmdId = CmdId("io.import");
/// File ▸ Export ▸ Export…
pub const EXPORT_CMD: CmdId = CmdId("io.export");

fn has_body(env: &crate::app::CmdEnv<'_>) -> Enablement {
    if env.evaluated.bodies().next().is_some() {
        Enablement::Enabled
    } else {
        Enablement::disabled("The design has no body to export")
    }
}

fn start_canvas(init: &ToolInit<'_>) -> Box<dyn Tool> {
    Box::new(CanvasTool::new(init))
}

fn start_calibrate(init: &ToolInit<'_>) -> Box<dyn Tool> {
    Box::new(CalibrateTool::new(init))
}

/// The SOLID tab's INSERT group (Fusion: Insert ▸ Canvas).
const INSERT_GROUP: GroupId = GroupId("design.solid.insert");

/// Registers the module's commands and the file-drop handler.
pub fn register(r: &mut Registrar<'_>) {
    crate::icons::register_set(r, crate::icons::cmd::IO_SET);
    r.command(
        CommandDef::new(
            IMPORT_CMD.0,
            "Import…",
            CmdAction::Run(|cx| {
                let dialog = ImportPicker::new(cx);
                cx.open_dialog(Box::new(dialog));
            }),
        )
        .with_icon(crate::icons::cmd::IO_IMPORT)
        .with_tooltip(
            "Import a STEP file (assembly tree, names, colours) or a mesh file (STL, 3MF, OBJ,              PLY) into the design",
        )
        .with_keywords(&[
            "import", "insert", "open", "step", "stp", "cad", "assembly", "stl", "3mf", "load",
        ])
        .in_menu("File/Import", -10)
        .placed(Placement::Toolbar {
            group: INSERT_GROUP,
            pinned: false,
            order: 0,
        }),
    );
    r.command(
        CommandDef::new(
            INSERT_MESH_CMD.0,
            "Insert Mesh…",
            CmdAction::Run(|cx| {
                let dialog = ImportDialog::pick(cx);
                cx.open_dialog(Box::new(dialog));
            }),
        )
        .with_icon(crate::icons::cmd::IO_INSERT_MESH)
        .with_tooltip("Insert an STL, 3MF, OBJ or PLY file as a mesh body")
        .with_keywords(&["import", "stl", "3mf", "obj", "ply", "open mesh", "load"])
        .in_menu("File/Import", 0)
        // MESH-32: also the first button of the MESH tab.
        .placed(Placement::Toolbar {
            group: crate::mesh::ops::GROUP_CREATE,
            pinned: true,
            order: 0,
        }),
    );
    r.command(
        CommandDef::new(
            EXPORT_CMD.0,
            "Export…",
            CmdAction::Run(|cx| {
                let dialog = ExportDialog::new(cx);
                cx.open_dialog(Box::new(dialog));
            }),
        )
        .with_icon(crate::icons::cmd::IO_EXPORT)
        .with_tooltip("Export the bodies as STEP, STL, 3MF, OBJ or PLY")
        .with_keywords(&[
            "save", "step", "stp", "stl", "3mf", "obj", "ply", "slicer", "orca", "print",
        ])
        .with_enabler(Enabler::When(has_body))
        .in_menu("File/Export", 0),
    );
    r.file_drop(import::on_drop);
    r.command(
        CommandDef::new(CANVAS_CMD.0, "Canvas…", CmdAction::StartTool(start_canvas))
            .with_icon(crate::icons::cmd::IO_CANVAS)
            .with_tooltip(
                "Place a PNG or JPEG picture on a plane as a reference (opacity, position, \
                 calibration from two points)",
            )
            .with_keywords(&[
                "insert",
                "image",
                "picture",
                "photo",
                "png",
                "jpeg",
                "jpg",
                "reference",
                "trace",
                "canvas",
            ])
            .in_menu("File/Import", 10)
            .placed(Placement::Toolbar {
                group: INSERT_GROUP,
                pinned: false,
                order: 10,
            }),
    );
    r.command(
        CommandDef::new(
            CALIBRATE_CMD.0,
            "Calibrate Canvas",
            CmdAction::StartTool(start_calibrate),
        )
        .with_icon(crate::icons::cmd::IO_CANVAS_CALIBRATE)
        .with_tooltip("Scale a canvas: click two points on its picture and enter their distance")
        .with_keywords(&[
            "canvas",
            "calibrate",
            "scale",
            "image",
            "picture",
            "distance",
        ])
        .with_enabler(Enabler::When(canvas::has_canvas))
        .placed(Placement::Toolbar {
            group: INSERT_GROUP,
            pinned: false,
            order: 11,
        }),
    );
    canvas::register(r);
}
