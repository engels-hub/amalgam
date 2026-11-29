//! RND-16 tests: the nav bar's Orbit / Pan / Zoom buttons are drawn selected exactly while
//! their navigation mode is on, whether the nav bar, the mouse or Esc changed it, in both
//! themes.
//!
//! The real app runs in `AppHarness` (kittest). The viewport is a `NullViewport` with S10's
//! real nav bar on it, wired like `RenderViewport` (which needs a GPU).

#![allow(clippy::expect_used, clippy::unwrap_used, reason = "test code")]

use std::borrow::Cow;
use std::cell::Cell;

use amg_doc::OriginItem;
use amg_render::egui_glue::{self, CameraAction};
use amg_render::nav::NavMode;
use amg_render::{Camera, ViewStyle};
use amg_ui::CommitBatch;
use amg_ui::command::{CmdAction, CmdId, CommandDef};
use amg_ui::input::ViewportEvent;
use amg_ui::module::{Registrar, UiModule};
use amg_ui::nav::NavPreset;
use amg_ui::pick::PickTarget;
use amg_ui::select::SelItem;
use amg_ui::testing::AppHarness;
use amg_ui::theme::{Theme, ThemeTokens};
use amg_ui::tool::{FinishReason, InputResult, Tool, ToolCx, ToolInit};
use amg_ui::viewport::{NullViewport, ViewportBackend, ViewportFrame};
use egui::{Key, Modifiers, PointerButton};

const KEYS: CmdId = CmdId("navtest.keys");
const BUTTONS: [(&str, NavMode); 3] = [
    ("Orbit", NavMode::Orbit),
    ("Pan", NavMode::Pan),
    ("Zoom", NavMode::Zoom),
];

thread_local! {
    /// Esc presses the test tool received.
    static TOOL_ESCAPES: Cell<u32> = const { Cell::new(0) };
}

/// A tool that takes Esc for itself (as drawing tools do to end a chain) and ignores the
/// pointer; its second Esc ends it.
struct KeyTool;

impl Tool for KeyTool {
    fn id(&self) -> CmdId {
        KEYS
    }

    fn label(&self) -> Cow<'static, str> {
        "Keys".into()
    }

    fn input(&mut self, ev: &ViewportEvent, cx: &mut ToolCx<'_>) -> InputResult {
        if let ViewportEvent::Key {
            key: Key::Escape,
            pressed: true,
            ..
        } = ev
        {
            TOOL_ESCAPES.set(TOOL_ESCAPES.get() + 1);
            if TOOL_ESCAPES.get() == 2 {
                cx.request_finish(FinishReason::Cancel);
            }
            return InputResult::Consumed;
        }
        InputResult::Ignored
    }

    fn finish(&mut self, _reason: FinishReason, _cx: &mut ToolCx<'_>) -> Option<CommitBatch> {
        None
    }
}

fn start_key_tool(_: &ToolInit<'_>) -> Box<dyn Tool> {
    Box::new(KeyTool)
}

fn register(r: &mut Registrar<'_>) {
    r.command(CommandDef::new(
        KEYS.0,
        "Keys",
        CmdAction::StartTool(start_key_tool),
    ));
}

inventory::submit! { UiModule { id: "navtest", register } }

/// `NullViewport` plus the nav bar.
#[derive(Default)]
struct NavBarViewport {
    mode: Option<NavMode>,
    actions: Vec<CameraAction>,
    bar: Option<egui::Rect>,
}

impl ViewportBackend for NavBarViewport {
    fn show(&mut self, ui: &mut egui::Ui, frame: &ViewportFrame<'_>) -> egui::Response {
        let response = NullViewport.show(ui, frame);
        let bar = egui::Rect::from_center_size(
            egui::pos2(response.rect.center().x, response.rect.bottom() - 18.0),
            egui::vec2(360.0, 28.0),
        );
        let mut bar_ui = ui.new_child(egui::UiBuilder::new().max_rect(bar));
        let style = ViewStyle::default();
        self.actions.extend(egui_glue::nav_bar_with_mode(
            &mut bar_ui,
            &style,
            frame.camera,
            self.mode,
        ));
        self.bar = Some(bar.union(bar_ui.min_rect()));
        response
    }

    fn set_nav_mode(&mut self, mode: Option<NavMode>) {
        self.mode = mode;
    }

    fn take_camera_actions(&mut self) -> Vec<CameraAction> {
        std::mem::take(&mut self.actions)
    }

    fn input_exclusions(&self) -> Vec<egui::Rect> {
        self.bar.into_iter().collect()
    }
}

fn harness(theme: Theme) -> AppHarness {
    let mut h = AppHarness::builder()
        .theme(theme)
        .viewport(Box::<NavBarViewport>::default())
        .build();
    h.drive_until_idle();
    h
}

/// The centre of the nav-bar button `label` in the newest frame.
fn button_pos(h: &mut AppHarness, label: &str) -> egui::Pos2 {
    h.kittest()
        .output()
        .shapes
        .iter()
        .find_map(|c| match &c.shape {
            egui::Shape::Text(t) if t.galley.text() == label => {
                Some(t.visual_bounding_rect().center())
            }
            _ => None,
        })
        .unwrap_or_else(|| panic!("no {label:?} button"))
}

/// The modes whose button is drawn with the selection fill, after the UI settled.
fn selected(h: &mut AppHarness, theme: Theme) -> Vec<NavMode> {
    // Parked away from the bar: the state must show without hovering.
    h.drive_until_idle();
    let fill = ThemeTokens::for_theme(theme.resolve(None)).accent;
    BUTTONS
        .iter()
        .filter(|(label, _)| {
            let at = button_pos(h, label);
            h.kittest().output().shapes.iter().any(|c| {
                matches!(&c.shape, egui::Shape::Rect(r) if r.fill == fill && r.rect.contains(at))
            })
        })
        .map(|(_, m)| *m)
        .collect()
}

fn click_button(h: &mut AppHarness, label: &str) {
    let at = button_pos(h, label);
    h.click_at(at, PointerButton::Primary, Modifiers::NONE);
    h.drive_until_idle();
}

fn centre(h: &AppHarness) -> egui::Pos2 {
    h.camera_view().rect.center()
}

fn camera(h: &AppHarness) -> Camera {
    h.app().active_document().camera
}

/// Presses `button` at the viewport centre and moves past the drag threshold, still held.
fn start_drag(h: &mut AppHarness, button: PointerButton, mods: Modifiers) -> egui::Pos2 {
    let c = centre(h);
    h.hover_at(c);
    h.button(c, button, true, mods);
    let to = c + egui::vec2(40.0, 25.0);
    h.hover_at(to);
    to
}

fn end_drag(h: &mut AppHarness, at: egui::Pos2, button: PointerButton) {
    h.button(at, button, false, Modifiers::NONE);
}

#[test]
fn each_button_is_selected_exactly_while_its_mode_is_on_and_esc_turns_it_off() {
    for theme in [Theme::Light, Theme::Dark] {
        let mut h = harness(theme);
        assert_eq!(selected(&mut h, theme), [], "{theme:?}: plain at start");
        for (label, mode) in BUTTONS {
            // The button turns its mode on and off.
            click_button(&mut h, label);
            assert_eq!(selected(&mut h, theme), [mode], "{theme:?}: {label} on");
            click_button(&mut h, label);
            assert_eq!(selected(&mut h, theme), [], "{theme:?}: {label} off");
            // Esc turns it off.
            click_button(&mut h, label);
            h.key(Key::Escape);
            assert_eq!(selected(&mut h, theme), [], "{theme:?}: Esc, {label}");
            // The armed mode lasts through its primary drag, which moves the camera.
            click_button(&mut h, label);
            let before = camera(&h);
            let at = start_drag(&mut h, PointerButton::Primary, Modifiers::NONE);
            assert_eq!(selected(&mut h, theme), [mode], "{theme:?}: dragging");
            end_drag(&mut h, at, PointerButton::Primary);
            assert_ne!(camera(&h), before, "{label} moved the camera");
            assert_eq!(selected(&mut h, theme), [], "{theme:?}: drag done");
        }
        // Another button replaces the mode.
        click_button(&mut h, "Orbit");
        click_button(&mut h, "Zoom");
        assert_eq!(selected(&mut h, theme), [NavMode::Zoom]);
    }
}

#[test]
fn mouse_navigation_selects_its_button_while_the_drag_runs() {
    let theme = Theme::Dark;
    let mut h = harness(theme);
    // Blender binds all three to the middle button.
    h.app_mut().set_nav_preset(NavPreset::Blender);
    for (mods, mode) in [
        (Modifiers::NONE, NavMode::Orbit),
        (Modifiers::SHIFT, NavMode::Pan),
        (Modifiers::CTRL, NavMode::Zoom),
    ] {
        let at = start_drag(&mut h, PointerButton::Middle, mods);
        assert_eq!(selected(&mut h, theme), [mode]);
        end_drag(&mut h, at, PointerButton::Middle);
        assert_eq!(selected(&mut h, theme), [], "{mode:?} released");
    }
    // A mouse drag takes over from an armed mode, which comes back after it.
    click_button(&mut h, "Zoom");
    let at = start_drag(&mut h, PointerButton::Middle, Modifiers::SHIFT);
    assert_eq!(selected(&mut h, theme), [NavMode::Pan]);
    end_drag(&mut h, at, PointerButton::Middle);
    assert_eq!(selected(&mut h, theme), [NavMode::Zoom]);
}

#[test]
fn esc_during_a_drag_ends_navigation_and_the_next_esc_works_as_before() {
    let theme = Theme::Light;
    let mut h = harness(theme);
    let item = SelItem::from_target(PickTarget::Origin(OriginItem::XYPlane)).expect("an item");
    h.app_mut().active_document_mut().selection.set(vec![item]);
    let at = start_drag(&mut h, PointerButton::Middle, Modifiers::NONE);
    assert_eq!(selected(&mut h, theme), [NavMode::Pan]);
    h.key(Key::Escape);
    assert_eq!(selected(&mut h, theme), []);
    assert!(
        !h.app().active_document().selection.is_empty(),
        "that Esc only ended navigation"
    );
    // The rest of the held drag does nothing.
    let before = camera(&h);
    let further = at + egui::vec2(60.0, 0.0);
    h.hover_at(further);
    end_drag(&mut h, further, PointerButton::Middle);
    assert_eq!(camera(&h), before);
    assert!(!h.app().active_document().selection.is_empty());
    h.key(Key::Escape);
    assert!(h.app().active_document().selection.is_empty());
}

#[test]
fn esc_leaves_navigation_before_it_reaches_the_active_tool() {
    let theme = Theme::Dark;
    let mut h = harness(theme);
    h.run_command(KEYS);
    assert_eq!(h.app().active_tool(), Some(KEYS));
    click_button(&mut h, "Pan");
    assert_eq!(selected(&mut h, theme), [NavMode::Pan]);
    h.key(Key::Escape);
    assert_eq!(selected(&mut h, theme), []);
    assert_eq!(TOOL_ESCAPES.get(), 0, "navigation took that Esc");
    assert_eq!(h.app().active_tool(), Some(KEYS), "the tool stays");
    // With navigation off, the tool gets Esc as before.
    h.key(Key::Escape);
    assert_eq!(TOOL_ESCAPES.get(), 1);
    h.key(Key::Escape);
    h.drive_until_idle();
    assert_eq!(h.app().active_tool(), None);
}

#[test]
fn a_tool_started_during_a_drag_does_not_leave_the_button_selected() {
    let theme = Theme::Dark;
    let mut h = harness(theme);
    let at = start_drag(&mut h, PointerButton::Middle, Modifiers::NONE);
    assert_eq!(selected(&mut h, theme), [NavMode::Pan]);
    h.run_command(KEYS);
    assert_eq!(h.app().active_tool(), Some(KEYS));
    end_drag(&mut h, at, PointerButton::Middle);
    assert_eq!(selected(&mut h, theme), []);
}

/// The selected fill stands out from the viewport behind the bar, and the white label reads
/// on it (WCAG contrast of at least 3).
#[test]
fn the_selected_fill_is_visible_in_both_themes() {
    fn luminance(c: egui::Color32) -> f32 {
        let c = egui::Rgba::from(c);
        0.2126 * c.r() + 0.7152 * c.g() + 0.0722 * c.b()
    }
    fn contrast(a: egui::Color32, b: egui::Color32) -> f32 {
        let (a, b) = (luminance(a) + 0.05, luminance(b) + 0.05);
        a.max(b) / a.min(b)
    }
    for theme in [egui::Theme::Light, egui::Theme::Dark] {
        let t = ThemeTokens::for_theme(theme);
        let v = t.visuals(theme);
        assert_eq!(v.selection.bg_fill, t.accent);
        let text = contrast(v.selection.stroke.color, t.accent);
        assert!(text >= 3.0, "{theme:?}: label contrast {text}");
        // The bar sits at the bottom of the viewport.
        let bar = contrast(t.accent, t.background_bottom);
        println!("{theme:?}: label {text:.2}, fill against viewport {bar:.2}");
        assert!(bar >= 1.5, "{theme:?}: fill contrast {bar}");
    }
}
