//! Inspection UI (lane A, S05): the Measure tool (INS-08), the Properties panel (INS-03) and
//! Section Analysis (INS-09). The INSPECT tab itself is registered by the framework (`design`).
//!
//! - [`MEASURE_CMD`] ("Measure", shortcut `I`) is in the INSPECT tab's *Inspect* group and in
//!   SOLID ▸ Inspect, and in S-key search. It starts [`measure::MeasureTool`].
//! - [`snap`]: pick → snapped, classified pick → INS-01 operand (smart regions and chains).
//! - [`targets`]: picks on solids, construction, origin and sketch geometry (INS-07).
//! - [`props`]: the Properties panel ([`PROPERTIES_CMD`], mass properties of mesh and solid
//!   bodies, occurrences and components, with the centre-of-mass glyph).
//! - [`colors`]: "Display Component Colours" ([`COMPONENT_COLORS_CMD`], INS-10).
//! - [`SECTION_CMD`] ("Section Analysis") starts [`section_tool::SectionTool`]; [`section`] holds
//!   the per-document layer (records → RND-06 planes, caps job, outlines), the browser
//!   "Analysis" folder and the Section Statistics panel ([`SECTION_STATS_CMD`]).
//! - [`overlay`]: the RND-07 overlay (witness line, Δ, angle arc, circles), drawn through the
//!   additive `Tool::overlay` hook.
//! - [`INTERFERENCE_CMD`] ("Interference") starts [`interference::InterferenceTool`] (INS-04):
//!   interfering and touching pairs of the picked bodies and components, their shared volume,
//!   highlighting and "Create bodies".
//! - [`DRAFT_CMD`], [`CURVATURE_CMD`] and [`ACCESSIBILITY_CMD`] (INS-05: "Draft Analysis",
//!   "Curvature Map Analysis", "Accessibility Analysis") start [`analysis_tool::AnalysisTool`];
//!   [`analysis`] holds the per-document [`FieldLayer`] (the analyses, their jobs and RND-08
//!   overlays), the "Analysis Legend" panel and the browser actions of their rows.

pub mod analysis;
pub mod analysis_tool;
pub mod colors;
pub mod interference;
pub mod measure;
pub mod overlay;
pub mod props;
pub mod section;
pub mod section_tool;
pub mod snap;
pub mod targets;

use crate::command::{CmdAction, CmdId, CommandDef, Enabler, Placement};
use crate::module::{GroupId, Registrar, UiModule};
use crate::tool::{Tool, ToolInit};

pub use analysis::{
    ACCESSIBILITY_CMD, AnalysisKind, CURVATURE_CMD, DRAFT_CMD, FIELD_JOB, FieldAnalysis,
    FieldLayer, LEGEND_PANEL,
};
pub use analysis_tool::AnalysisTool;
pub use colors::{COMPONENT_COLORS_CMD, COMPONENT_COLORS_FLAG};
pub use interference::{INTERFERENCE_CMD, INTERFERENCE_JOB, InterferenceTool};
pub use measure::{MEASURE_JOB, MeasureSnapshot, MeasureTool, measure_snapshot};
pub use props::{PROPERTIES_CMD, PROPERTIES_JOB, PROPERTIES_PANEL};
pub use section::{
    SECTION_CMD, SECTION_JOB, SECTION_PANEL, SECTION_REF_JOB, SECTION_STATS_CMD, SECTION_TESS_JOB,
    SectionLayer,
};
pub use section_tool::{SectionTool, section_tool_snapshot};
pub use snap::{EDGE_SNAP_PX, MeasureFilter, VERTEX_SNAP_PX};
pub use targets::ORIGIN_ENTITIES;

inventory::submit! { UiModule { id: "inspect", register } }

/// Starts the Measure tool.
pub const MEASURE_CMD: CmdId = CmdId("inspect.measure");

fn start_measure(init: &ToolInit<'_>) -> Box<dyn Tool> {
    Box::new(MeasureTool::new(init))
}

fn start_section(init: &ToolInit<'_>) -> Box<dyn Tool> {
    Box::new(SectionTool::new(init))
}

fn start_interference(init: &ToolInit<'_>) -> Box<dyn Tool> {
    Box::new(InterferenceTool::new(init))
}

fn start_draft(init: &ToolInit<'_>) -> Box<dyn Tool> {
    Box::new(AnalysisTool::new(AnalysisKind::Draft, init))
}

fn start_curvature(init: &ToolInit<'_>) -> Box<dyn Tool> {
    Box::new(AnalysisTool::new(AnalysisKind::Curvature, init))
}

fn start_accessibility(init: &ToolInit<'_>) -> Box<dyn Tool> {
    Box::new(AnalysisTool::new(AnalysisKind::Accessibility, init))
}

/// Registers the three surface analysis commands (INS-05).
fn register_analyses(r: &mut Registrar<'_>) {
    type Def = (
        AnalysisKind,
        fn(&ToolInit<'_>) -> Box<dyn Tool>,
        &'static str,
        &'static [&'static str],
        i32,
    );
    let defs: [Def; 3] = [
        (
            AnalysisKind::Draft,
            start_draft,
            "Colour faces by their draft angle to a pull direction: enough draft, too little \
             (walls) and undercuts, for moulding, casting and printing",
            &[
                "inspect",
                "draft",
                "taper",
                "mold",
                "mould",
                "undercut",
                "pull direction",
            ],
            20,
        ),
        (
            AnalysisKind::Curvature,
            start_curvature,
            "Colour the surface by its curvature (mean, Gaussian, minimum or maximum) with a \
             legend; works on meshes and solids",
            &[
                "inspect",
                "curvature",
                "gaussian",
                "mean",
                "smoothness",
                "radius",
            ],
            21,
        ),
        (
            AnalysisKind::Accessibility,
            start_accessibility,
            "Show which faces can be reached along a straight line from a direction (tool \
             access, line of sight); blocked and back faces in red",
            &[
                "inspect",
                "accessibility",
                "reach",
                "tool access",
                "line of sight",
                "occlusion",
            ],
            22,
        ),
    ];
    for (kind, start, tip, keywords, order) in defs {
        r.command(
            CommandDef::new(kind.cmd().0, kind.title(), CmdAction::StartTool(start))
                .with_icon(kind.icon())
                .with_tooltip(tip)
                .with_keywords(keywords)
                .with_enabler(Enabler::When(analysis::enabled))
                .placed(Placement::Toolbar {
                    group: GroupId("design.inspect.inspect"),
                    pinned: false,
                    order,
                })
                .placed(Placement::Toolbar {
                    group: GroupId("design.solid.inspect"),
                    pinned: false,
                    order,
                }),
        );
    }
}

/// Registers the module's commands.
pub fn register(r: &mut Registrar<'_>) {
    crate::icons::register_set(r, crate::icons::cmd::INSPECT_SET);
    r.command(
        CommandDef::new(
            MEASURE_CMD.0,
            "Measure",
            CmdAction::StartTool(start_measure),
        )
        .with_icon(crate::icons::cmd::INSPECT_MEASURE)
        .with_tooltip(
            "Measure distances, angles, lengths, areas, volumes and hole diameters (smart \
                 selection, snapping, 3-point circle)",
        )
        .with_keywords(&[
            "inspect",
            "distance",
            "angle",
            "diameter",
            "radius",
            "area",
            "volume",
            "length",
            "dimension",
            "hole",
        ])
        .with_shortcut("I")
        .with_enabler(Enabler::When(measure::enabled))
        .placed(Placement::Toolbar {
            group: GroupId("design.inspect.inspect"),
            pinned: true,
            order: 0,
        })
        .placed(Placement::Toolbar {
            group: GroupId("design.solid.inspect"),
            pinned: false,
            order: 0,
        }),
    );
    r.command(
        CommandDef::new(
            PROPERTIES_CMD.0,
            "Properties",
            CmdAction::Run(|cx| cx.open_panel(PROPERTIES_PANEL)),
        )
        .with_icon(crate::icons::cmd::INSPECT_PROPERTIES)
        .with_tooltip(
            "Volume, area, mass, centre of mass and inertia of the selected bodies and \
             components, with the density of their material",
        )
        .with_keywords(&[
            "inspect",
            "mass",
            "weight",
            "volume",
            "density",
            "inertia",
            "centre of mass",
            "center of gravity",
            "physical properties",
        ])
        .with_enabler(Enabler::When(props::enabled))
        .placed(Placement::Toolbar {
            group: GroupId("design.inspect.inspect"),
            pinned: true,
            order: 10,
        })
        .placed(Placement::Toolbar {
            group: GroupId("design.solid.inspect"),
            pinned: false,
            order: 10,
        }),
    );
    r.command(
        CommandDef::new(
            SECTION_CMD.0,
            "Section Analysis",
            CmdAction::StartTool(start_section),
        )
        .with_icon(crate::icons::cmd::INSPECT_SECTION)
        .with_tooltip(
            "Cut the view with a plane (origin plane or picked face, offset, tilt, flip): caps,              hatching and the section area; saved with the design, listed under Analysis",
        )
        .with_keywords(&[
            "inspect",
            "section",
            "cut",
            "clip",
            "cross section",
            "slice",
            "area",
            "hatch",
        ])
        .with_enabler(Enabler::When(section::enabled))
        .placed(Placement::Toolbar {
            group: GroupId("design.inspect.inspect"),
            pinned: true,
            order: 5,
        })
        .placed(Placement::Toolbar {
            group: GroupId("design.solid.inspect"),
            pinned: false,
            order: 5,
        }),
    );
    r.command(
        CommandDef::new(
            SECTION_STATS_CMD.0,
            "Section Statistics",
            CmdAction::Run(|cx| cx.open_panel(SECTION_PANEL)),
        )
        .with_icon(crate::icons::cmd::INSPECT_SECTION_STATS)
        .with_tooltip("Section area, perimeter, loops and extent of the visible section analyses")
        .with_keywords(&["inspect", "section", "area", "perimeter", "cross section"])
        .placed(Placement::Toolbar {
            group: GroupId("design.inspect.inspect"),
            pinned: false,
            order: 6,
        }),
    );
    r.command(
        CommandDef::new(
            INTERFERENCE_CMD.0,
            "Interference",
            CmdAction::StartTool(start_interference),
        )
        .with_icon(crate::icons::cmd::INSPECT_INTERFERENCE)
        .with_tooltip(
            "Find bodies and components that overlap or touch, with the shared volume;              highlight them and create bodies from the interference",
        )
        .with_keywords(&[
            "inspect",
            "interference",
            "collision",
            "clash",
            "overlap",
            "intersect",
            "touching",
            "coincident",
        ])
        .with_enabler(Enabler::When(interference::enabled))
        .placed(Placement::Toolbar {
            group: GroupId("design.inspect.inspect"),
            pinned: true,
            order: 7,
        })
        .placed(Placement::Toolbar {
            group: GroupId("design.solid.inspect"),
            pinned: false,
            order: 7,
        }),
    );
    register_analyses(r);
    props::register(r);
    colors::register(r);
    section::register(r);
    analysis::register(r);
}
