//! UI-24 tests: every command has its own pictogram (no two commands share one, none reuses a
//! generic glyph), the pictograms are well-formed mono icons, and hover text keeps the command
//! name. `contact_sheet` renders all command icons at 16 / 24 / 32 px in both themes for the
//! owner's visual check (only with `AMG_ICON_SHEET_DIR` set and a software adapter).

#![allow(clippy::expect_used, clippy::unwrap_used, reason = "test code")]

use std::collections::{BTreeMap, BTreeSet};

use amg_jobs::gpu::{Gpu, GpuConfig};
use amg_ui::UiRegistry;
use amg_ui::command::{CmdAction, CommandDef, Placement};
use amg_ui::icons::{self, cmd};
use amg_ui::module::{GroupId, IconId, Registrar, UiModule};
use amg_ui::testing::AppHarness;
use amg_ui::testing::egui_kittest::{Harness, kittest::Queryable};
use amg_ui::theme::ThemeTokens;

/// Whether `id` is one of the UI-24 command pictograms.
fn is_pictogram(id: IconId) -> bool {
    cmd::ALL_SETS
        .iter()
        .flat_map(|s| s.iter())
        .any(|(i, _)| *i == id)
}

/// The Done-when 1 rule over a registry: every command (toolbar, menu, context menu and
/// search-only alike; `uitest.` commands of other test binaries excepted) has a registered
/// pictogram of its own, and no two commands share one. Returns the violations.
fn icon_problems(reg: &UiRegistry) -> Vec<String> {
    let mut problems = Vec::new();
    let mut users: BTreeMap<&str, Vec<&str>> = BTreeMap::new();
    for c in reg.commands().filter(|c| !c.id.0.starts_with("uitest.")) {
        if c.icon == IconId::NONE {
            problems.push(format!("{}: no icon", c.id.0));
            continue;
        }
        if !reg.has_icon(c.icon) {
            problems.push(format!("{}: icon {} is not registered", c.id.0, c.icon.0));
        }
        if !is_pictogram(c.icon) {
            problems.push(format!(
                "{}: {} is a generic glyph, not the command's own pictogram",
                c.id.0, c.icon.0
            ));
        }
        users.entry(c.icon.0).or_default().push(c.id.0);
    }
    for (icon, cmds) in users {
        if cmds.len() > 1 {
            problems.push(format!("{icon} is shared by {cmds:?}"));
        }
    }
    problems
}

// ---- Done-when 1 ---------------------------------------------------------------------------

#[test]
fn every_command_has_its_own_icon_and_none_is_shared() {
    let reg = UiRegistry::build();
    let n = reg
        .commands()
        .filter(|c| !c.id.0.starts_with("uitest."))
        .count();
    assert!(n >= 150, "the full app registers its commands ({n})");
    let problems = icon_problems(&reg);
    assert!(problems.is_empty(), "{}", problems.join("\n"));
}

#[test]
fn every_toolbar_group_and_menu_shows_distinct_icons() {
    let reg = UiRegistry::build();
    let mut surfaces: BTreeMap<String, Vec<(&str, &str)>> = BTreeMap::new();
    for c in reg.commands().filter(|c| !c.id.0.starts_with("uitest.")) {
        for p in &c.placements {
            let key = match p {
                Placement::Toolbar { group, .. } => format!("toolbar {}", group.0),
                Placement::Menu { path, .. } => format!("menu {path}"),
                Placement::SearchOnly => continue,
            };
            surfaces.entry(key).or_default().push((c.id.0, c.icon.0));
        }
    }
    assert!(surfaces.len() > 10);
    for (surface, cmds) in surfaces {
        let distinct: BTreeSet<&str> = cmds.iter().map(|(_, i)| *i).collect();
        assert_eq!(distinct.len(), cmds.len(), "{surface}: {cmds:?}");
    }
}

// A module (not submitted to the app's inventory) that breaks the rule three ways.
fn register_bad(r: &mut Registrar<'_>) {
    let place = Placement::Toolbar {
        group: GroupId("bad.group"),
        pinned: true,
        order: 0,
    };
    r.icon(cmd::SOLID_BOX, b"<svg/>");
    for (id, icon) in [
        ("bad.one", cmd::SOLID_BOX),
        ("bad.two", cmd::SOLID_BOX),
        ("bad.generic", icons::ids::PLUS),
        ("bad.none", IconId::NONE),
    ] {
        r.command(
            CommandDef::new(id, id, CmdAction::Run(|_| {}))
                .with_icon(icon)
                .placed(place.clone()),
        );
    }
}

static BAD: UiModule = UiModule {
    id: "bad_icons",
    register: register_bad,
};

#[test]
fn the_rule_fails_on_shared_generic_and_missing_icons() {
    let reg = UiRegistry::from_modules([&BAD]);
    let problems = icon_problems(&reg);
    let has = |s: &str| problems.iter().any(|p| p.contains(s));
    assert!(has("cmd-solid-box is shared by"), "{problems:?}");
    assert!(has("bad.generic: plus is a generic glyph"), "{problems:?}");
    assert!(
        has("bad.generic: icon plus is not registered"),
        "{problems:?}"
    );
    assert!(has("bad.none: no icon"), "{problems:?}");
}

#[test]
fn every_pictogram_is_used_by_a_command() {
    let reg = UiRegistry::build();
    let used: BTreeSet<&str> = reg.commands().map(|c| c.icon.0).collect();
    let orphans: Vec<&str> = cmd::ALL_SETS
        .iter()
        .flat_map(|s| s.iter())
        .map(|(i, _)| i.0)
        .filter(|i| !used.contains(i))
        .collect();
    assert!(
        orphans.is_empty(),
        "pictograms no command uses: {orphans:?}"
    );
}

#[test]
fn solid_features_and_timeline_nodes_use_their_pictogram() {
    let reg = UiRegistry::build();
    for (kind, icon) in [
        ("solid.extrude", cmd::SOLID_EXTRUDE),
        ("solid.fillet", cmd::SOLID_FILLET),
        ("solid.shell", cmd::SOLID_SHELL),
        ("solid.combine", cmd::SOLID_COMBINE),
        ("construct.plane", cmd::CONSTRUCT_PLANE),
    ] {
        assert_eq!(reg.feature_ui(kind).map(|f| f.icon), Some(icon), "{kind}");
        let c = reg.commands().find(|c| c.id.0 == format!("feature.{kind}"));
        assert_eq!(c.map(|c| c.icon), Some(icon), "feature.{kind}");
    }
}

// ---- Style: 24x24, currentColor only, small, parses with ink -------------------------------

#[test]
fn pictograms_are_small_mono_24px_svgs_that_rasterise() {
    let mut n = 0;
    for &(id, svg) in cmd::ALL_SETS.iter().flat_map(|s| s.iter()) {
        n += 1;
        let text = std::str::from_utf8(svg).unwrap();
        assert!(text.contains(r#"viewBox="0 0 24 24""#), "{}", id.0);
        assert!(text.contains(r#"stroke="currentColor""#), "{}", id.0);
        assert!(!text.contains('#'), "{}: hard-coded colour", id.0);
        assert!(svg.len() < 3072, "{}: {} bytes", id.0, svg.len());
        for px in [16, 24, 32] {
            let img = icons::rasterise(svg, px).unwrap_or_else(|e| panic!("{}: {e}", id.0));
            let ink = img.pixels.iter().filter(|p| p.a() > 64).count();
            assert!(
                ink >= (px * px) as usize / 50,
                "{} is nearly blank at {px}",
                id.0
            );
        }
    }
    assert!(n >= 150);
}

// ---- Done-when 3: hover text keeps the command name ----------------------------------------

#[test]
fn hover_text_starts_with_the_command_name() {
    let def = CommandDef::new("t.x", "Plane Cut…", CmdAction::Run(|_| {}));
    assert_eq!(def.hover_text(""), "Plane Cut");
    assert_eq!(def.hover_text("Plane Cut"), "Plane Cut");
    assert_eq!(
        def.hover_text("Needs a mesh body"),
        "Plane Cut\nNeeds a mesh body"
    );
}

// A disabled test command with an icon in the SOLID ▸ CREATE dropdown. egui shows an enabled
// widget's tooltip only for a real pointer hover (`Response::hovered`), which kittest's
// synthetic pointer does not give; a disabled widget's tooltip goes through the same
// `CommandDef::hover_text`, so the drawn text is checked on that one.
fn register_hover_test(r: &mut Registrar<'_>) {
    r.command(
        CommandDef::new(
            "uitest.hover_locked",
            "Hover Locked…",
            CmdAction::Run(|_| {}),
        )
        .with_icon(cmd::SOLID_BOX)
        .with_tooltip("A tooltip")
        .with_enabler(amg_ui::command::Enabler::When(|_| {
            amg_ui::command::Enablement::disabled("Needs a thing")
        }))
        .in_group(GroupId("design.solid.create"), 999),
    );
}

inventory::submit! { UiModule { id: "zz_command_icons_test", register: register_hover_test } }

#[test]
fn hovering_a_toolbar_icon_shows_the_command_name() {
    let mut h = AppHarness::new();
    h.kittest()
        .ctx
        .global_style_mut(|s| s.interaction.tooltip_delay = 0.0);
    for _ in 0..6 {
        h.kittest().step();
    }
    h.kittest().get_by_label("CREATE ⏷").click();
    for _ in 0..6 {
        h.kittest().step();
    }
    h.kittest().get_by_label("Hover Locked…").hover();
    for _ in 0..6 {
        h.kittest().step();
    }
    assert!(
        h.kittest()
            .query_by_label(
                "Hover Locked
Needs a thing"
            )
            .is_some(),
        "hover text is the command name, then the reason"
    );
}

// ---- Done-when 2: contact sheet for the owner's visual check -------------------------------

fn warp() -> Option<egui_wgpu::WgpuSetup> {
    if !amg_testkit::gpu_available() {
        return None;
    }
    let cfg = GpuConfig {
        force_fallback_adapter: true,
        ..GpuConfig::default()
    };
    let gpu = Gpu::new_blocking(&cfg).ok()?;
    Some(egui_wgpu::WgpuSetup::Existing(
        egui_wgpu::WgpuSetupExisting {
            instance: gpu.instance().clone(),
            adapter: gpu.adapter().clone(),
            device: gpu.device().clone(),
            queue: gpu.queue().clone(),
        },
    ))
}

/// Renders `AMG_ICON_SHEET_DIR/UI-24-icons-{dark,light}.png`: every command, sorted by id, with
/// its pictogram at 16, 24 and 32 px and its label.
#[test]
fn contact_sheet() {
    let Ok(dir) = std::env::var("AMG_ICON_SHEET_DIR") else {
        eprintln!("skipping: set AMG_ICON_SHEET_DIR to render the contact sheet");
        return;
    };
    let reg = UiRegistry::build();
    let mut rows: Vec<(IconId, String)> = reg
        .commands()
        .filter(|c| !c.id.0.starts_with("uitest."))
        .map(|c| (c.icon, format!("{}  ({})", c.label, c.id.0)))
        .collect();
    rows.sort_by(|a, b| a.1.rsplit('(').next().cmp(&b.1.rsplit('(').next()));
    const COLS: usize = 3;
    let per_col = rows.len().div_ceil(COLS);
    for (name, theme) in [("dark", egui::Theme::Dark), ("light", egui::Theme::Light)] {
        let Some(setup) = warp() else {
            eprintln!("skipping: no software adapter");
            return;
        };
        let tokens = ThemeTokens::for_theme(theme);
        let visuals = tokens.visuals(theme);
        let mut harness = Harness::builder()
            .with_size(egui::vec2(1500.0, 40.0 * per_col as f32 + 20.0))
            .with_pixels_per_point(1.0)
            .wgpu_setup(setup)
            .build_ui(|ui| {
                ui.ctx().set_visuals(visuals.clone());
                icons::install(ui.ctx(), &reg);
                ui.painter()
                    .rect_filled(ui.max_rect().expand(20.0), 0.0, ui.visuals().panel_fill);
                egui::Frame::new()
                    .fill(ui.visuals().panel_fill)
                    .inner_margin(10.0)
                    .show(ui, |ui| {
                        ui.columns(COLS, |cols| {
                            for (c, ui) in cols.iter_mut().enumerate() {
                                for (icon, label) in rows.iter().skip(c * per_col).take(per_col) {
                                    ui.horizontal(|ui| {
                                        ui.set_height(36.0);
                                        for s in [16.0, 24.0, 32.0] {
                                            match icons::image(ui, *icon, s, true) {
                                                Some(img) => ui.add(img),
                                                None => ui.label("?"),
                                            };
                                        }
                                        ui.label(label.as_str());
                                    });
                                }
                            }
                        });
                    });
            });
        harness.run();
        let img = harness.render().expect("render");
        std::fs::create_dir_all(&dir).unwrap();
        let path = std::path::Path::new(&dir).join(format!("UI-24-icons-{name}.png"));
        img.save(&path).unwrap();
        eprintln!("wrote {}", path.display());
    }
}
