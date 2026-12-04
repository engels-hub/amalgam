//! The material browser panel (MAT-03; Fusion's Physical Material dialog).
//!
//! Layout, top to bottom: search field; category / process / family filters; "Assign to
//! selection" with the selected-body count and "Reload libraries" (a spinner while the user
//! libraries load); the list ("In this design", "Built-in", one section per user library;
//! collapsible headers, virtualised rows); the property sheet of the selected material
//! (resizable).
//!
//! Cost per frame: the filtered lists are cached. The library sections are searched again
//! only when the query, the filters or the libraries change ([`BrowserStats::searches`]); the
//! "In this design" section (with drift and body counts) only when the document changed
//! (history revision) or the query or libraries changed. Rows are drawn with
//! `ScrollArea::show_rows`, so 5000 materials cost what the visible rows cost.

use std::collections::{BTreeSet, HashSet};
use std::path::PathBuf;
use std::sync::Arc;

use amg_core::Cancelled;
use amg_doc::{Command, Design, Revision};
use amg_jobs::{JobError, JobHandle, Priority, SpawnOptions};
use amg_materials::{
    AmProcess, Appearance, Category, Drift, LibrarySet, Material, MaterialFamily, MaterialId,
    MaterialQuery,
};

use super::drop::MaterialDrag;
use super::libs::{LoadedLibraries, load_libraries, user_library_dir};
use super::sheet::{
    SheetGroup, UnitSystem, appearance_group, category_label, family_label, process_label,
    process_short, sheet,
};
use super::{assign_batch, selected_bodies};
use crate::app::{AppCx, CmdEnv, CommitBatch, DocTabId};
use crate::notify::Notification;
use crate::panel::Panel;
use crate::theme::MIN_TARGET_PT;

/// The job label of a library load.
pub const LOAD_JOB: &str = "Loading material libraries";
/// Height of a list row, points (UI-25 hit target).
pub const ROW_HEIGHT: f32 = MIN_TARGET_PT;
/// Title of the design's own section.
pub const DESIGN_SECTION: &str = "In this design";
/// Title of the built-in section.
pub const BUILTIN_SECTION: &str = "Built-in";
/// Suffix of the accessible label of a row in "In this design" (library rows are labelled
/// with the material name alone).
pub const IN_DESIGN_SUFFIX: &str = " (in this design)";

const SWATCH_R: f32 = 6.0;
const STATS_ID: &str = "amg_material_browser_stats";

/// What tests and benchmarks read about the panel (kept in the egui context's temp data,
/// updated every frame the panel is drawn).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct BrowserStats {
    /// How often the library sections were searched (query, filter or library changes only).
    pub searches: u64,
    /// How often "In this design" was rebuilt (document, query or library changes only).
    pub design_rebuilds: u64,
    /// Finished library loads.
    pub loads: u64,
    /// A library load is running.
    pub loading: bool,
    /// Rows of the list (headers included).
    pub rows: usize,
    /// Materials listed (all sections).
    pub materials: usize,
    /// Load problems of the last load, one line per file.
    pub warnings: Vec<String>,
}

/// The stats of the material browser drawn last into `ctx`, if any.
pub fn stats(ctx: &egui::Context) -> Option<BrowserStats> {
    ctx.data(|d| d.get_temp::<BrowserStats>(egui::Id::new(STATS_ID)))
}

/// A list section.
#[derive(Clone, Debug, PartialEq, Eq, Hash)]
enum SectionKey {
    Design,
    Library(String),
}

/// One material of a section.
#[derive(Clone, Debug)]
struct Item {
    material: Arc<Material>,
    /// Drift of a design copy against the libraries (`None` for library rows).
    drift: Option<Drift>,
    /// Bodies using a design copy.
    users: usize,
    swatch: Option<egui::Color32>,
    /// Accessible label (`name`, or `name (in this design)`).
    label: String,
    /// Right-hand detail ("FFF", "2 bodies").
    detail: String,
}

#[derive(Clone, Debug)]
struct Section {
    key: SectionKey,
    title: String,
    items: Vec<Item>,
}

#[derive(Copy, Clone, Debug)]
enum Row {
    Header(usize),
    Item(usize, usize),
    Empty(usize),
}

/// The cached property sheet of the selected material.
#[derive(Debug)]
struct SheetCache {
    material: Arc<Material>,
    sys: UnitSystem,
    groups: Vec<SheetGroup>,
}

/// The document state "In this design" was built for.
type DesignKey = (DocTabId, Revision, Revision, usize);

/// What the user did this frame (applied after drawing).
#[derive(Debug)]
enum Action {
    Assign(Arc<Material>),
    Update(MaterialId),
    AskUpdate(MaterialId),
    Remove(MaterialId),
    RemoveUnused,
}

/// The material browser panel.
pub struct MaterialBrowser {
    libs: Arc<LibrarySet>,
    /// Libraries come from `user_library_dir()`; `false` for a fixed set (benchmarks).
    load_user: bool,
    load: Option<JobHandle<LoadedLibraries, Cancelled>>,
    reload_pending: bool,
    loads: u64,
    warnings: Vec<String>,
    /// Filter choices present in the libraries.
    categories: Vec<Category>,
    processes: Vec<AmProcess>,
    families: Vec<MaterialFamily>,

    text: String,
    category: Option<Category>,
    process: Option<AmProcess>,
    family: Option<MaterialFamily>,
    query_dirty: bool,
    searches: u64,

    lib_sections: Vec<Section>,
    design_section: Section,
    design_key: Option<DesignKey>,
    design_rebuilds: u64,
    collapsed: HashSet<SectionKey>,
    rows: Vec<Row>,
    rows_dirty: bool,

    selected: Option<(SectionKey, MaterialId)>,
    sheet: Option<SheetCache>,
    /// The design copy whose "Update from library" waits for confirmation (local edits).
    confirm_update: Option<MaterialId>,
    window_focused: bool,
}

impl std::fmt::Debug for MaterialBrowser {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("MaterialBrowser")
            .field("loading", &self.load.is_some())
            .field("searches", &self.searches)
            .field("rows", &self.rows.len())
            .finish_non_exhaustive()
    }
}

/// Creates the panel (`PanelDef::create`): the built-in library at once, the user libraries
/// in a job started by the first frame.
pub fn create_panel() -> Box<dyn Panel> {
    Box::new(MaterialBrowser::new())
}

impl Default for MaterialBrowser {
    fn default() -> Self {
        MaterialBrowser::new()
    }
}

impl MaterialBrowser {
    /// The panel with the built-in library; the user libraries load when it is first drawn.
    pub fn new() -> MaterialBrowser {
        let mut b = MaterialBrowser::with_libraries(LibrarySet::builtin_only());
        b.load_user = true;
        b.reload_pending = true;
        b
    }

    /// The panel over a fixed library set that is never reloaded (benchmarks, tests).
    pub fn with_libraries(libs: LibrarySet) -> MaterialBrowser {
        let mut b = MaterialBrowser {
            libs: Arc::new(LibrarySet::builtin_only()),
            load_user: false,
            load: None,
            reload_pending: false,
            loads: 0,
            warnings: Vec::new(),
            categories: Vec::new(),
            processes: Vec::new(),
            families: Vec::new(),
            text: String::new(),
            category: None,
            process: None,
            family: None,
            query_dirty: true,
            searches: 0,
            lib_sections: Vec::new(),
            design_section: Section {
                key: SectionKey::Design,
                title: DESIGN_SECTION.to_owned(),
                items: Vec::new(),
            },
            design_key: None,
            design_rebuilds: 0,
            collapsed: HashSet::new(),
            rows: Vec::new(),
            rows_dirty: true,
            selected: None,
            sheet: None,
            confirm_update: None,
            window_focused: true,
        };
        b.set_libraries(libs);
        b
    }

    /// How often the library sections were searched.
    pub fn searches(&self) -> u64 {
        self.searches
    }

    /// Rows of the list (headers included).
    pub fn row_count(&self) -> usize {
        self.rows.len()
    }

    /// Sets the search text as if typed (benches: the cost of a keystroke).
    pub fn set_search_text(&mut self, text: &str) {
        if self.text != text {
            text.clone_into(&mut self.text);
            self.query_dirty = true;
        }
    }

    /// Selects the material with `id` in the library sections (benchmarks: draw a sheet too).
    pub fn select_library_material(&mut self, id: &MaterialId) {
        let key = SectionKey::Library(id.library().to_owned());
        self.selected = Some((key, id.clone()));
    }

    fn set_libraries(&mut self, set: LibrarySet) {
        let mut cats = BTreeSet::new();
        let mut procs = Vec::new();
        let mut fams: Vec<MaterialFamily> = Vec::new();
        for lib in set.libraries() {
            for m in lib.materials() {
                cats.insert(Category::ALL.iter().position(|c| *c == m.category));
                if let Some(am) = &m.am
                    && !procs.contains(&am.process)
                {
                    procs.push(am.process);
                }
                if let Some(f) = &m.family
                    && !fams.contains(f)
                {
                    fams.push(f.clone());
                }
            }
        }
        self.categories = cats
            .into_iter()
            .flatten()
            .map(|i| Category::ALL[i])
            .collect();
        procs.sort_by_key(|p| AmProcess::ALL.iter().position(|x| x == p));
        self.processes = procs;
        fams.sort_by_key(family_label);
        self.families = fams;
        self.libs = Arc::new(set);
        self.query_dirty = true;
        self.design_key = None;
        self.sheet = None;
    }

    fn query(&self) -> MaterialQuery {
        let text = self.text.trim();
        MaterialQuery {
            text: (!text.is_empty()).then(|| text.to_owned()),
            category: self.category,
            process: self.process,
            family: self.family.clone(),
        }
    }

    // ---- libraries ---------------------------------------------------------------------

    /// Starts a load when one is due; takes a finished one.
    fn poll_load(&mut self, ctx: &egui::Context, cx: &mut AppCx<'_>) {
        if !self.load_user {
            return;
        }
        let focused = ctx.input(|i| i.focused);
        if focused && !self.window_focused {
            // Back from another window (an editor?): library files may have changed.
            self.reload_pending = true;
        }
        self.window_focused = focused;
        if self.reload_pending && self.load.is_none() {
            self.reload_pending = false;
            let dir: Option<PathBuf> = user_library_dir();
            self.load = Some(cx.jobs().spawn_fn(
                LOAD_JOB,
                SpawnOptions {
                    priority: Priority::Background,
                    hidden: false,
                },
                move |_ctx| Ok::<_, Cancelled>(load_libraries(dir.as_deref())),
            ));
        }
        if let Some(job) = &mut self.load
            && let Some(r) = job.try_take()
        {
            self.load = None;
            match r {
                Ok(loaded) => {
                    self.loads += 1;
                    if !loaded.warnings.is_empty() && loaded.warnings != self.warnings {
                        cx.notify(Notification::warning(
                            "Material libraries",
                            format!(
                                "{} library file(s) could not be loaded:\n{}",
                                loaded.warnings.len(),
                                loaded.warnings.join("\n")
                            ),
                        ));
                    }
                    self.warnings = loaded.warnings;
                    self.set_libraries(loaded.set);
                }
                Err(JobError::Cancelled) => {}
                Err(e) => {
                    cx.notify(Notification::error("Material libraries", e.to_string()));
                }
            }
            cx.request_repaint();
        }
    }

    // ---- caches ------------------------------------------------------------------------

    /// The material's default appearance: the design's copy, else the libraries' entry.
    fn appearance_of(&self, design: Option<&Design>, m: &Material) -> Option<Arc<Appearance>> {
        let id = m.appearance.as_ref()?;
        design
            .and_then(|d| d.appearance(id))
            .or_else(|| self.libs.appearance(id))
            .cloned()
    }

    /// The swatch colour (MAT-02 adapter: clear and translucent appearances look
    /// see-through).
    fn swatch(&self, design: Option<&Design>, m: &Material) -> Option<egui::Color32> {
        self.appearance_of(design, m)
            .map(|a| super::render::swatch_color(&a))
    }

    fn library_item(&self, m: &Arc<Material>) -> Item {
        Item {
            material: Arc::clone(m),
            drift: None,
            users: 0,
            swatch: self.swatch(None, m),
            label: m.name.clone(),
            detail: m
                .am
                .as_ref()
                .map(|a| process_short(a.process).to_owned())
                .unwrap_or_default(),
        }
    }

    /// Brings the cached sections up to date (searches only when something changed).
    fn refresh(&mut self, cx: &AppCx<'_>) {
        let env = cx.env();
        let doc = &cx.doc_tab().document;
        let key = (
            cx.doc_tab().id,
            doc.history().revision(),
            doc.design().revision(),
            Arc::as_ptr(doc.evaluated()).addr(),
        );
        let q = self.query();
        if self.query_dirty {
            self.searches += 1;
            let mut sections: Vec<Section> = Vec::new();
            for lib in self.libs.libraries() {
                let id = lib.meta().id.clone();
                let title = if id == amg_materials::BUILTIN_LIBRARY_ID {
                    BUILTIN_SECTION.to_owned()
                } else {
                    lib.meta().name.clone()
                };
                sections.push(Section {
                    key: SectionKey::Library(id),
                    title,
                    items: Vec::new(),
                });
            }
            for m in self.libs.search(&q) {
                let lib = m.id.library();
                if let Some(s) = sections
                    .iter_mut()
                    .find(|s| s.key == SectionKey::Library(lib.to_owned()))
                {
                    s.items.push(self.library_item(m));
                }
            }
            self.lib_sections = sections;
            self.design_key = None;
            self.rows_dirty = true;
        }
        if self.design_key != Some(key) || self.query_dirty {
            self.design_key = Some(key);
            self.design_rebuilds += 1;
            self.design_section.items = self.design_items(env.design, &q);
            self.rows_dirty = true;
        }
        self.query_dirty = false;
        if self.rows_dirty {
            self.rows_dirty = false;
            self.rows.clear();
            let all = std::iter::once(&self.design_section).chain(self.lib_sections.iter());
            for (si, s) in all.enumerate() {
                self.rows.push(Row::Header(si));
                if self.collapsed.contains(&s.key) {
                    continue;
                }
                if s.items.is_empty() {
                    self.rows.push(Row::Empty(si));
                }
                self.rows
                    .extend((0..s.items.len()).map(|i| Row::Item(si, i)));
            }
        }
    }

    fn design_items(&self, design: &Design, q: &MaterialQuery) -> Vec<Item> {
        let mut items: Vec<Item> = design
            .materials()
            .filter(|m| q.matches(m))
            .map(|m| {
                let users = design.material_users(&m.id).len();
                let detail = match users {
                    0 => "unused".to_owned(),
                    1 => "1 body".to_owned(),
                    n => format!("{n} bodies"),
                };
                Item {
                    material: Arc::clone(m),
                    drift: Some(self.libs.drift(m)),
                    users,
                    swatch: self.swatch(Some(design), m),
                    label: format!("{}{IN_DESIGN_SUFFIX}", m.name),
                    detail,
                }
            })
            .collect();
        items.sort_by(|a, b| {
            a.material
                .name
                .cmp(&b.material.name)
                .then_with(|| a.material.id.cmp(&b.material.id))
        });
        items
    }

    fn section(&self, si: usize) -> &Section {
        if si == 0 {
            &self.design_section
        } else {
            &self.lib_sections[si - 1]
        }
    }

    /// The selected material: the design copy for "In this design", else the library entry.
    fn selected_material(&self, design: &Design) -> Option<Arc<Material>> {
        let (key, id) = self.selected.as_ref()?;
        match key {
            SectionKey::Design => design.material(id).cloned(),
            SectionKey::Library(_) => self.libs.material(id).cloned(),
        }
    }

    // ---- drawing -----------------------------------------------------------------------

    fn filters_ui(&mut self, ui: &mut egui::Ui) {
        ui.horizontal(|ui| {
            let clear_w = if self.text.is_empty() {
                0.0
            } else {
                MIN_TARGET_PT + ui.spacing().item_spacing.x
            };
            let search = crate::theme::singleline(&mut self.text)
                .hint_text("Search materials")
                .desired_width((ui.available_width() - clear_w).max(40.0))
                .id_salt("amg_material_search")
                .show(ui)
                .response;
            search.widget_info(|| {
                egui::WidgetInfo::labeled(egui::WidgetType::TextEdit, true, "Search materials")
            });
            if search.changed() {
                self.query_dirty = true;
            }
            if !self.text.is_empty() {
                let clear = ui
                    .add(crate::theme::square_button("✕"))
                    .on_hover_text("Clear search");
                clear.widget_info(|| {
                    egui::WidgetInfo::labeled(egui::WidgetType::Button, true, "Clear search")
                });
                if clear.clicked() {
                    self.text.clear();
                    self.query_dirty = true;
                }
            }
        });
        let before = (self.category, self.process, self.family.clone());
        // Three equal combos across the panel (a fixed width would push the panel wider than
        // its dock slot and the row badges off-screen).
        let gap = ui.spacing().item_spacing.x;
        let combo_w = ((ui.available_width() - 2.0 * gap) / 3.0).floor().max(48.0);
        let cell = egui::vec2(combo_w, MIN_TARGET_PT);
        ui.horizontal(|ui| {
            let cat_text = self.category.map_or("All categories", category_label);
            ui.allocate_ui(cell, |ui| {
                egui::ComboBox::from_id_salt("amg_material_category")
                    .selected_text(cat_text)
                    .width(combo_w)
                    .wrap_mode(egui::TextWrapMode::Truncate)
                    .show_ui(ui, |ui| {
                        ui.selectable_value(&mut self.category, None, "All categories");
                        for &c in &self.categories {
                            ui.selectable_value(&mut self.category, Some(c), category_label(c));
                        }
                    });
            });
            let proc_text = self.process.map_or("All processes", process_short);
            ui.allocate_ui(cell, |ui| {
                egui::ComboBox::from_id_salt("amg_material_process")
                    .selected_text(proc_text)
                    .width(combo_w)
                    .wrap_mode(egui::TextWrapMode::Truncate)
                    .show_ui(ui, |ui| {
                        ui.selectable_value(&mut self.process, None, "All processes");
                        for &p in &self.processes {
                            ui.selectable_value(&mut self.process, Some(p), process_label(p));
                        }
                    });
            });
            let fam_text = self
                .family
                .as_ref()
                .map_or_else(|| "All families".to_owned(), family_label);
            ui.allocate_ui(cell, |ui| {
                egui::ComboBox::from_id_salt("amg_material_family")
                    .selected_text(fam_text)
                    .width(combo_w)
                    .wrap_mode(egui::TextWrapMode::Truncate)
                    .show_ui(ui, |ui| {
                        ui.selectable_value(&mut self.family, None, "All families");
                        for f in self.families.clone() {
                            let label = family_label(&f);
                            ui.selectable_value(&mut self.family, Some(f), label);
                        }
                    });
            });
        });
        if (self.category, self.process, self.family.clone()) != before {
            self.query_dirty = true;
        }
    }

    fn assign_bar_ui(
        &mut self,
        ui: &mut egui::Ui,
        env: &CmdEnv<'_>,
        material: Option<&Arc<Material>>,
        actions: &mut Vec<Action>,
    ) {
        let bodies = selected_bodies(env.selection);
        ui.horizontal_wrapped(|ui| {
            let reason = match (material, bodies.len()) {
                (None, _) => Some("Pick a material in the list"),
                (Some(_), 0) => Some("Select one or more bodies"),
                _ => None,
            };
            let r = ui.add_enabled(reason.is_none(), egui::Button::new("Assign to selection"));
            let r = match reason {
                Some(why) => r.on_disabled_hover_text(why),
                None => r.on_hover_text("Assign the material to the selected bodies"),
            };
            if r.clicked()
                && let Some(m) = material
            {
                actions.push(Action::Assign(Arc::clone(m)));
            }
            let n = bodies.len();
            ui.weak(match n {
                0 => "No bodies selected".to_owned(),
                1 => "1 body selected".to_owned(),
                n => format!("{n} bodies selected"),
            });
            if self.load.is_some() {
                crate::busy::spinner_labeled(ui, LOAD_JOB);
            } else if self.load_user
                && ui
                    .button("Reload libraries")
                    .on_hover_text("Load the user material libraries again")
                    .clicked()
            {
                self.reload_pending = true;
                ui.ctx().request_repaint();
            }
        });
    }

    fn header_ui(&mut self, ui: &mut egui::Ui, si: usize, actions: &mut Vec<Action>) {
        let s = self.section(si);
        let key = s.key.clone();
        let open = !self.collapsed.contains(&key);
        let title = format!("{} ({})", s.title, s.items.len());
        let label = s.title.clone();
        let (rect, resp) = ui.allocate_exact_size(
            egui::vec2(ui.available_width(), ROW_HEIGHT),
            egui::Sense::click(),
        );
        resp.widget_info(|| {
            egui::WidgetInfo::labeled(egui::WidgetType::CollapsingHeader, true, label.clone())
        });
        if resp.hovered() {
            ui.painter()
                .rect_filled(rect, 2.0, ui.visuals().widgets.hovered.weak_bg_fill);
        }
        let color = ui.visuals().strong_text_color();
        let arrow = if open { "⏷" } else { "⏵" };
        ui.painter().text(
            rect.left_center() + egui::vec2(4.0, 0.0),
            egui::Align2::LEFT_CENTER,
            format!("{arrow} {title}"),
            egui::TextStyle::Button.resolve(ui.style()),
            color,
        );
        if resp.clicked() {
            if open {
                self.collapsed.insert(key.clone());
            } else {
                self.collapsed.remove(&key);
            }
            self.rows_dirty = true;
        }
        if key == SectionKey::Design {
            resp.context_menu(|ui| {
                if ui.button("Remove unused materials").clicked() {
                    actions.push(Action::RemoveUnused);
                    ui.close();
                }
            });
        }
    }

    fn item_ui(
        &mut self,
        ui: &mut egui::Ui,
        si: usize,
        ii: usize,
        can_assign: bool,
        actions: &mut Vec<Action>,
    ) {
        let s = self.section(si);
        let key = s.key.clone();
        let Item {
            material: m,
            drift,
            users,
            swatch,
            label,
            detail,
        } = s.items[ii].clone();
        let is_sel = self
            .selected
            .as_ref()
            .is_some_and(|(k, id)| *k == key && *id == m.id);
        let (rect, resp) = ui.allocate_exact_size(
            egui::vec2(ui.available_width(), ROW_HEIGHT),
            egui::Sense::click_and_drag(),
        );
        // Screen readers get the detail ("FFF", "2 bodies") as the row's value.
        resp.widget_info(|| {
            let mut info = egui::WidgetInfo::selected(
                egui::WidgetType::SelectableLabel,
                true,
                is_sel,
                label.clone(),
            );
            info.current_text_value = Some(detail.clone());
            info
        });
        let visuals = ui.visuals();
        if is_sel {
            ui.painter()
                .rect_filled(rect, 2.0, visuals.selection.bg_fill);
        } else if resp.hovered() {
            ui.painter()
                .rect_filled(rect, 2.0, visuals.widgets.hovered.weak_bg_fill);
        }
        let text_color = if is_sel {
            visuals.selection.stroke.color
        } else {
            visuals.text_color()
        };
        let weak = visuals.weak_text_color();
        let warn = visuals.warn_fg_color;
        let c = rect.left_center() + egui::vec2(14.0, 0.0);
        match swatch {
            Some(col) => {
                ui.painter().circle_filled(c, SWATCH_R, col);
                ui.painter()
                    .circle_stroke(c, SWATCH_R, egui::Stroke::new(1.0, weak));
            }
            None => {
                ui.painter()
                    .circle_stroke(c, SWATCH_R, egui::Stroke::new(1.0, weak));
            }
        }
        let font = egui::TextStyle::Body.resolve(ui.style());
        let small = egui::TextStyle::Small.resolve(ui.style());
        // The drift badge (design rows whose copy differs from the library).
        let badge = match drift {
            Some(Drift::LibraryNewer { library_revision }) => Some((
                "Update",
                format!(
                    "The library has revision {library_revision} of this material (this \
                     design: {}). Click to update this design's copy.",
                    m.revision
                ),
                false,
            )),
            Some(Drift::LocallyModified) => Some((
                "Edited",
                "This design's copy differs from the library. Click to review.".to_owned(),
                true,
            )),
            _ => None,
        };
        let badge_w = if badge.is_some() { 58.0 } else { 0.0 };
        let detail_w = 64.0;
        let name_rect = egui::Rect::from_min_max(
            egui::pos2(rect.left() + 26.0, rect.top()),
            egui::pos2(rect.right() - detail_w - badge_w - 4.0, rect.bottom()),
        );
        ui.painter().with_clip_rect(name_rect).text(
            name_rect.left_center(),
            egui::Align2::LEFT_CENTER,
            &m.name,
            font,
            text_color,
        );
        ui.painter().text(
            egui::pos2(rect.right() - badge_w - 4.0, rect.center().y),
            egui::Align2::RIGHT_CENTER,
            &detail,
            small,
            weak,
        );
        if let Some((text, tip, local)) = badge {
            let r = egui::Rect::from_min_size(
                egui::pos2(rect.right() - badge_w, rect.top()),
                egui::vec2(badge_w, ROW_HEIGHT),
            );
            let b = ui
                .put(
                    r,
                    egui::Button::new(egui::RichText::new(format!("⚠ {text}")).color(warn))
                        .min_size(r.size()),
                )
                .on_hover_text(tip);
            let blabel = format!("Update from library: {}", m.name);
            b.widget_info(|| {
                egui::WidgetInfo::labeled(egui::WidgetType::Button, true, blabel.clone())
            });
            if b.clicked() {
                self.selected = Some((key.clone(), m.id.clone()));
                if local {
                    actions.push(Action::AskUpdate(m.id.clone()));
                } else {
                    actions.push(Action::Update(m.id.clone()));
                }
            }
        }
        if resp.clicked() {
            self.selected = Some((key.clone(), m.id.clone()));
            self.confirm_update = None;
        }
        if resp.drag_started() {
            egui::DragAndDrop::set_payload(
                ui.ctx(),
                MaterialDrag {
                    material: Arc::clone(&m),
                    libs: Arc::clone(&self.libs),
                },
            );
            self.selected = Some((key.clone(), m.id.clone()));
        }
        resp.on_hover_text(m.id.as_str()).context_menu(|ui| {
            let r = ui.add_enabled(can_assign, egui::Button::new("Assign to selection"));
            if r.clicked() {
                actions.push(Action::Assign(Arc::clone(&m)));
                ui.close();
            }
            if key == SectionKey::Design {
                if matches!(
                    drift,
                    Some(Drift::LibraryNewer { .. } | Drift::LocallyModified)
                ) && ui.button("Update from library").clicked()
                {
                    actions.push(if drift == Some(Drift::LocallyModified) {
                        Action::AskUpdate(m.id.clone())
                    } else {
                        Action::Update(m.id.clone())
                    });
                    ui.close();
                }
                let r = ui
                    .add_enabled(users == 0, egui::Button::new("Remove from design"))
                    .on_disabled_hover_text("Bodies use this material");
                if r.clicked() {
                    actions.push(Action::Remove(m.id.clone()));
                    ui.close();
                }
            }
        });
    }

    fn list_ui(&mut self, ui: &mut egui::Ui, can_assign: bool, actions: &mut Vec<Action>) {
        let n = self.rows.len();
        // A solid bar beside the rows, not floating over the badges at their right end.
        ui.spacing_mut().scroll = egui::style::ScrollStyle::solid();
        egui::ScrollArea::vertical()
            .id_salt("amg_material_list")
            .auto_shrink([false, false])
            .show_rows(ui, ROW_HEIGHT, n, |ui, range| {
                ui.spacing_mut().item_spacing.y = 0.0;
                for r in range {
                    let row = self.rows[r];
                    match row {
                        Row::Header(si) => self.header_ui(ui, si, actions),
                        Row::Item(si, ii) => self.item_ui(ui, si, ii, can_assign, actions),
                        Row::Empty(si) => {
                            let text = if si == 0 && self.query().is_empty() {
                                "No materials assigned yet"
                            } else {
                                "No matching materials"
                            };
                            ui.add_sized(
                                [ui.available_width(), ROW_HEIGHT],
                                egui::Label::new(egui::RichText::new(text).weak()),
                            );
                        }
                    }
                }
            });
    }

    fn sheet_ui(
        &mut self,
        ui: &mut egui::Ui,
        env: &CmdEnv<'_>,
        material: Option<&Arc<Material>>,
        actions: &mut Vec<Action>,
    ) {
        let Some(m) = material else {
            ui.weak("Pick a material to see its properties. Drag it onto a body to assign it.");
            return;
        };
        let sys = UnitSystem::of(&env.design.meta().default_units);
        let fresh = self
            .sheet
            .as_ref()
            .is_some_and(|s| Arc::ptr_eq(&s.material, m) && s.sys == sys);
        if !fresh {
            let mut groups = sheet(m, sys);
            if let Some(a) = self.appearance_of(Some(env.design), m) {
                groups.push(appearance_group(&a));
            }
            self.sheet = Some(SheetCache {
                material: Arc::clone(m),
                sys,
                groups,
            });
        }
        let in_design = matches!(self.selected, Some((SectionKey::Design, _)));
        // A solid bar beside the rows, not floating over the badges at their right end.
        ui.spacing_mut().scroll = egui::style::ScrollStyle::solid();
        egui::ScrollArea::vertical()
            .id_salt("amg_material_sheet")
            .auto_shrink([false, false])
            .show(ui, |ui| {
                ui.horizontal(|ui| {
                    if let Some(c) = self.swatch(Some(env.design), m) {
                        let (r, _) = ui.allocate_exact_size(
                            egui::vec2(2.0 * SWATCH_R + 4.0, ROW_HEIGHT),
                            egui::Sense::hover(),
                        );
                        ui.painter().circle_filled(r.center(), SWATCH_R, c);
                    }
                    ui.strong(&m.name);
                });
                if in_design {
                    let drift = self.libs.drift(m);
                    match drift {
                        Drift::UpToDate => {
                            ui.weak("Same as the library entry.");
                        }
                        Drift::NotInLibrary => {
                            ui.weak("Not in any loaded library.");
                        }
                        Drift::LibraryNewer { library_revision } => {
                            ui.colored_label(
                                ui.visuals().warn_fg_color,
                                format!(
                                    "⚠ The library has a newer revision ({library_revision}; \
                                     this design: {}).",
                                    m.revision
                                ),
                            );
                            if ui.button("Update from library").clicked() {
                                actions.push(Action::Update(m.id.clone()));
                            }
                        }
                        Drift::LocallyModified => {
                            ui.colored_label(
                                ui.visuals().warn_fg_color,
                                "⚠ This design's copy differs from the library.",
                            );
                            if self.confirm_update.as_ref() == Some(&m.id) {
                                ui.label("Updating discards this design's changes.");
                                ui.horizontal(|ui| {
                                    if ui.button("Discard changes and update").clicked() {
                                        actions.push(Action::Update(m.id.clone()));
                                        self.confirm_update = None;
                                    }
                                    if ui.button("Cancel").clicked() {
                                        self.confirm_update = None;
                                    }
                                });
                            } else if ui.button("Update from library").clicked() {
                                actions.push(Action::AskUpdate(m.id.clone()));
                            }
                        }
                    }
                }
                let Some(cache) = &self.sheet else {
                    return;
                };
                let warn = ui.visuals().warn_fg_color;
                for g in &cache.groups {
                    egui::CollapsingHeader::new(g.title)
                        .default_open(true)
                        .show(ui, |ui| {
                            egui::Grid::new(("amg_material_sheet_grid", g.title))
                                .num_columns(2)
                                .striped(true)
                                .show(ui, |ui| {
                                    for row in &g.rows {
                                        ui.weak(&row.label);
                                        ui.horizontal(|ui| {
                                            let v = ui.add(
                                                egui::Label::new(&row.value)
                                                    .selectable(false)
                                                    .wrap(),
                                            );
                                            let mut glyph = None;
                                            if row.estimate {
                                                let r = ui.add(
                                                    egui::Label::new(
                                                        egui::RichText::new("⚠").color(warn),
                                                    )
                                                    .selectable(false)
                                                    .sense(egui::Sense::hover()),
                                                );
                                                let l = format!("Estimate: {}", row.label);
                                                r.widget_info(|| {
                                                    egui::WidgetInfo::labeled(
                                                        egui::WidgetType::Label,
                                                        true,
                                                        l.clone(),
                                                    )
                                                });
                                                glyph = Some(r);
                                            }
                                            if let Some(lines) = &row.provenance {
                                                let tip = |ui: &mut egui::Ui| {
                                                    for l in lines {
                                                        ui.label(l);
                                                    }
                                                };
                                                v.on_hover_ui(tip);
                                                if let Some(g) = glyph {
                                                    g.on_hover_ui(tip);
                                                }
                                            }
                                        });
                                        ui.end_row();
                                    }
                                });
                        });
                }
            });
    }

    /// The chip that follows the pointer while a material is dragged.
    fn drag_chip(&self, ctx: &egui::Context, env: &CmdEnv<'_>, panel: egui::Rect) {
        let Some(drag) = egui::DragAndDrop::payload::<MaterialDrag>(ctx) else {
            return;
        };
        let Some(pos) = ctx.input(|i| i.pointer.latest_pos()) else {
            return;
        };
        let over_body = !panel.contains(pos) && super::drop::viewport_target(env).is_some();
        let painter = ctx.layer_painter(egui::LayerId::new(
            egui::Order::Tooltip,
            egui::Id::new("amg_material_drag_chip"),
        ));
        let visuals = ctx.global_style().visuals.clone();
        let font = egui::TextStyle::Body.resolve(&ctx.global_style());
        let hint = if over_body {
            "Drop to assign"
        } else {
            "Drop on a body"
        };
        let text = format!("{}\n{hint}", drag.material.name);
        let galley = painter.layout_no_wrap(text, font, visuals.text_color());
        let min = pos + egui::vec2(16.0, 16.0);
        let rect = egui::Rect::from_min_size(min, galley.size() + egui::vec2(30.0, 8.0));
        painter.rect(
            rect,
            4.0,
            visuals.window_fill,
            egui::Stroke::new(1.0, visuals.window_stroke.color),
            egui::StrokeKind::Inside,
        );
        if let Some(col) = self.swatch(Some(env.design), &drag.material) {
            painter.circle_filled(rect.left_top() + egui::vec2(12.0, 12.0), SWATCH_R, col);
        }
        painter.galley(
            rect.left_top() + egui::vec2(24.0, 4.0),
            galley,
            visuals.text_color(),
        );
        ctx.set_cursor_icon(if over_body {
            egui::CursorIcon::Copy
        } else {
            egui::CursorIcon::Grabbing
        });
    }

    fn apply(&mut self, actions: Vec<Action>, cx: &mut AppCx<'_>) {
        for a in actions {
            match a {
                Action::Assign(m) => {
                    let bodies = selected_bodies(cx.selection());
                    if let Some(b) = assign_batch(cx.env().design, &self.libs, &bodies, &m) {
                        cx.submit(b);
                    }
                }
                Action::AskUpdate(id) => {
                    self.confirm_update = Some(id.clone());
                    self.selected = Some((SectionKey::Design, id));
                }
                Action::Update(id) => {
                    let res = amg_doc::update_from_library(cx.env().design, &self.libs, &id);
                    match res {
                        Ok(commands) if !commands.is_empty() => {
                            let name = cx
                                .env()
                                .design
                                .material(&id)
                                .map_or_else(|| id.to_string(), |m| m.name.clone());
                            cx.submit(CommitBatch {
                                label: format!("Update from library: {name}"),
                                commands,
                            });
                        }
                        Ok(_) => {}
                        Err(e) => {
                            cx.notify(Notification::error("Update from library", e.to_string()))
                        }
                    }
                }
                Action::Remove(id) => cx.submit(CommitBatch {
                    label: "Remove material".to_owned(),
                    commands: vec![Command::RemoveMaterial { id }],
                }),
                Action::RemoveUnused => {
                    let commands = amg_doc::remove_unused_materials(cx.env().design);
                    if !commands.is_empty() {
                        cx.submit(CommitBatch {
                            label: "Remove unused materials".to_owned(),
                            commands,
                        });
                    }
                }
            }
        }
    }

    fn publish_stats(&self, ctx: &egui::Context) {
        let stats = BrowserStats {
            searches: self.searches,
            design_rebuilds: self.design_rebuilds,
            loads: self.loads,
            loading: self.load.is_some(),
            rows: self.rows.len(),
            materials: self.design_section.items.len()
                + self
                    .lib_sections
                    .iter()
                    .map(|s| s.items.len())
                    .sum::<usize>(),
            warnings: self.warnings.clone(),
        };
        ctx.data_mut(|d| d.insert_temp(egui::Id::new(STATS_ID), stats));
    }
}

impl Panel for MaterialBrowser {
    fn ui(&mut self, ui: &mut egui::Ui, cx: &mut AppCx<'_>) {
        let _span = tracing::debug_span!("amg_ui.materials.panel").entered();
        let ctx = ui.ctx().clone();
        let panel_rect = ui.clip_rect();
        self.poll_load(&ctx, cx);
        let mut actions = Vec::new();
        self.filters_ui(ui);
        self.refresh(cx);
        let material = self.selected_material(cx.env().design);
        if material.is_none() {
            self.selected = None;
        }
        {
            let env = cx.env();
            self.assign_bar_ui(ui, &env, material.as_ref(), &mut actions);
        }
        let can_assign = !selected_bodies(cx.selection()).is_empty();
        ui.separator();
        // The dock hosts panels in a scroll area, so the space below may reach past the
        // visible slot: lay the list and the sheet out in the visible part only, so the sheet
        // (and its buttons) end at the slot's bottom edge.
        let rest = ui.available_rect_before_wrap();
        let visible = rest.intersect(ui.clip_rect());
        let rest = if visible.height() >= 8.0 * ROW_HEIGHT {
            visible
        } else {
            rest
        };
        ui.scope_builder(egui::UiBuilder::new().max_rect(rest), |ui| {
            egui::Panel::bottom("amg_material_sheet_panel")
                .resizable(true)
                .default_size(ui.available_height() * 0.45)
                .min_size(4.0 * ROW_HEIGHT)
                .show(ui, |ui| {
                    let env = cx.env();
                    self.sheet_ui(ui, &env, material.as_ref(), &mut actions);
                });
            self.list_ui(ui, can_assign, &mut actions);
        });
        if self.rows_dirty {
            ctx.request_repaint();
        }
        {
            let env = cx.env();
            self.drag_chip(&ctx, &env, panel_rect);
        }
        super::drop::viewport_drop(&ctx, panel_rect, cx);
        self.apply(actions, cx);
        self.publish_stats(&ctx);
    }
}
