//! The UI-18 Text tool on S03 SK-10 text blocks (Fusion's SKETCH ▸ Create ▸ Text).
//!
//! Click where the text starts (the first baseline begins there), or, with *Along path*, click
//! the curve the text follows. The tool dialog holds the text (multi-line), the font family,
//! the height (cap height, an expression), the angle, Bold / Italic and for path text the
//! *Flip* option; the outline is previewed live. OK adds the block as one undo entry
//! ("Text") and closes the tool, Cancel or Esc leaves the sketch unchanged.
//!
//! **Fonts.** The families come from the platform font folders (Windows `%WINDIR%\Fonts` and the
//! per-user font folder, macOS and Linux font folders), scanned in a background job by file
//! name: `name-Bold.ttf`, `nameBd.ttf`, `nameZ.ttf` and similar files are the styles of `name`.
//! [`set_font_dirs`] replaces the folders (tests, scripts). The chosen family's faces are read
//! and parsed in a job as well, so no font file is read on the UI thread.
//!
//! **What is stored.** `SketchFeature` has no text-block record yet (S03 SK-10 leaves it to the
//! document layer), so the block is stored as its geometry: the locked glyph outlines
//! (`EntityOrigin::Imported`) and the anchor and direction points, which are locked as well, so
//! the text adds no degrees of freedom and cannot drift away from its outline. Editing the text
//! afterwards waits for that record (a request to S03 in the S11 Interface changes).

use std::borrow::Cow;
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};

use amg_core::{Dimension as Dim, Point2};
use amg_doc::UnitPrefs;
use amg_jobs::{Cancelled, JobCtx, JobError, JobHandle, Priority, SpawnOptions};
use amg_render::{DepthMode, LineStyle, OverlayList, PointStyle};
use amg_sketch::query::{self, PickFilter};
use amg_sketch::text::{
    Font, FontSet, PathPlacement, Placement as TextPlacement, TextBlock, TextError, TextSpec,
};
use amg_sketch::{EditResult, EntityId, EntityKind, ParamFlags, Sketch, SketchError};

use super::infer::{InferInput, SNAP_RADIUS_PT, infer};
use super::session::{Inferred, with_session};
use super::shapes::ToolDef;
use super::tools::{Cached, PICK_RADIUS_PT, cursor_on, eval_typed, mark_construction, mods_ctrl};
use super::view::{self, colors};
use crate::app::CommitBatch;
use crate::command::{CmdId, Enablement};
use crate::icons::cmd;
use crate::input::ViewportEvent;
use crate::select::EntityFilter;
use crate::tool::{FinishReason, InputResult, Tool, ToolCx, ToolInit};
use crate::widgets::{DialogAction, DialogFrame, ExprInput};

/// The Text command.
pub const TEXT_DEF: &ToolDef = &ToolDef {
    id: CmdId("sketch.text"),
    label: "Text",
    tooltip: "Add text as sketch outlines: click where it starts (or the path it follows), type \
              it in the dialog, choose font, height and style",
    icon: cmd::SKETCH_TEXT,
    keywords: &[
        "sketch", "text", "font", "letters", "engrave", "label", "type",
    ],
    shortcut: None,
    pinned: false,
};

// ---- fonts ---------------------------------------------------------------------------------

static FONT_DIRS: Mutex<Option<Vec<PathBuf>>> = Mutex::new(None);

/// Replaces the folders the Text tool looks for fonts in (`None`: the platform folders).
pub fn set_font_dirs(dirs: Option<Vec<PathBuf>>) {
    *FONT_DIRS
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner) = dirs;
}

/// The folders the Text tool looks for fonts in.
pub fn font_dirs() -> Vec<PathBuf> {
    if let Some(d) = FONT_DIRS
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner)
        .clone()
    {
        return d;
    }
    let mut out = Vec::new();
    let env = |k: &str| std::env::var_os(k).map(PathBuf::from);
    if cfg!(windows) {
        out.push(
            env("WINDIR")
                .unwrap_or_else(|| PathBuf::from(r"C:\Windows"))
                .join("Fonts"),
        );
        if let Some(l) = env("LOCALAPPDATA") {
            out.push(l.join(r"Microsoft\Windows\Fonts"));
        }
    } else if cfg!(target_os = "macos") {
        out.push(PathBuf::from("/System/Library/Fonts"));
        out.push(PathBuf::from("/Library/Fonts"));
        if let Some(h) = env("HOME") {
            out.push(h.join("Library/Fonts"));
        }
    } else {
        out.push(PathBuf::from("/usr/share/fonts"));
        out.push(PathBuf::from("/usr/local/share/fonts"));
        if let Some(h) = env("HOME") {
            out.push(h.join(".local/share/fonts"));
            out.push(h.join(".fonts"));
        }
    }
    out
}

/// One font family found on disk: the file of each style.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct FontFamily {
    /// Display name (the regular file's name without its style).
    pub name: String,
    /// Regular face (or the only face there is).
    pub regular: PathBuf,
    /// Bold face.
    pub bold: Option<PathBuf>,
    /// Italic face.
    pub italic: Option<PathBuf>,
    /// Bold italic face.
    pub bold_italic: Option<PathBuf>,
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
enum Style {
    Regular,
    Bold,
    Italic,
    BoldItalic,
}

/// The family key and style of a font file stem (`others`: every stem in the folder, lower
/// case, for the `arialbd` / `ariali` / `consolaz` naming).
fn classify(stem: &str, others: &std::collections::BTreeSet<String>) -> (String, Style) {
    let tokens: Vec<&str> = stem.split(['-', '_']).collect();
    for (i, t) in tokens.iter().enumerate() {
        let style = match t.to_ascii_lowercase().as_str() {
            "regular" | "book" | "roman" => Style::Regular,
            "bold" => Style::Bold,
            "italic" | "oblique" => Style::Italic,
            "bolditalic" | "boldoblique" => Style::BoldItalic,
            _ => continue,
        };
        if tokens.len() > 1 {
            let mut rest = tokens.clone();
            rest.remove(i);
            return (rest.join("-"), style);
        }
    }
    let lower = stem.to_ascii_lowercase();
    for (suffix, style) in [
        ("bi", Style::BoldItalic),
        ("z", Style::BoldItalic),
        ("bd", Style::Bold),
        ("b", Style::Bold),
        ("i", Style::Italic),
    ] {
        if let Some(base) = lower.strip_suffix(suffix)
            && !base.is_empty()
            && others.contains(base)
        {
            return (stem[..base.len()].to_owned(), style);
        }
    }
    (stem.to_owned(), Style::Regular)
}

fn font_files(dir: &Path, depth: u32, out: &mut Vec<PathBuf>) {
    let Ok(rd) = std::fs::read_dir(dir) else {
        return;
    };
    for e in rd.flatten() {
        let p = e.path();
        if p.is_dir() {
            if depth > 0 {
                font_files(&p, depth - 1, out);
            }
            continue;
        }
        let ext = p
            .extension()
            .and_then(|x| x.to_str())
            .map(str::to_ascii_lowercase);
        if matches!(ext.as_deref(), Some("ttf" | "otf")) {
            out.push(p);
        }
    }
}

/// The font families in `dirs` (and up to three folder levels below), sorted by name.
pub fn discover_fonts(dirs: &[PathBuf]) -> Vec<FontFamily> {
    use std::collections::{BTreeMap, BTreeSet};
    let mut families: BTreeMap<String, FontFamily> = BTreeMap::new();
    for dir in dirs {
        let mut files = Vec::new();
        font_files(dir, 3, &mut files);
        files.sort();
        let stems: BTreeSet<String> = files
            .iter()
            .filter_map(|p| p.file_stem()?.to_str().map(str::to_ascii_lowercase))
            .collect();
        for path in files {
            let Some(stem) = path.file_stem().and_then(|s| s.to_str()) else {
                continue;
            };
            let (name, style) = classify(stem, &stems);
            let f = families
                .entry(name.to_ascii_lowercase())
                .or_insert_with(|| FontFamily {
                    name: name.clone(),
                    regular: PathBuf::new(),
                    bold: None,
                    italic: None,
                    bold_italic: None,
                });
            let slot = match style {
                Style::Regular => {
                    if f.regular.as_os_str().is_empty() {
                        f.name = name;
                        f.regular = path;
                    }
                    continue;
                }
                Style::Bold => &mut f.bold,
                Style::Italic => &mut f.italic,
                Style::BoldItalic => &mut f.bold_italic,
            };
            slot.get_or_insert(path);
        }
    }
    let mut out: Vec<FontFamily> = families
        .into_values()
        .filter_map(|mut f| {
            if f.regular.as_os_str().is_empty() {
                // A family without a regular file: its first face stands in.
                f.regular = f
                    .bold
                    .clone()
                    .or_else(|| f.italic.clone())
                    .or_else(|| f.bold_italic.clone())?;
            }
            Some(f)
        })
        .collect();
    out.sort_by_key(|f| f.name.to_ascii_lowercase());
    out
}

/// Reads and parses the faces of `f`.
///
/// # Errors
/// The regular face cannot be read or parsed (other faces are skipped when they fail).
pub fn load_family(f: &FontFamily) -> Result<FontSet, String> {
    let read = |p: &Path| -> Result<Font, String> {
        let bytes = std::fs::read(p).map_err(|e| format!("{}: {e}", p.display()))?;
        Font::from_bytes(bytes).map_err(|e| format!("{}: {e}", p.display()))
    };
    let mut set = FontSet::new(read(&f.regular)?);
    let opt = |p: &Option<PathBuf>| p.as_deref().and_then(|p| read(p).ok());
    set.bold = opt(&f.bold);
    set.italic = opt(&f.italic);
    set.bold_italic = opt(&f.bold_italic);
    Ok(set)
}

#[derive(Debug, thiserror::Error)]
enum FontJobError {
    #[error("{0}")]
    Font(String),
    #[error("cancelled")]
    Cancelled(#[from] Cancelled),
}

// ---- the tool ------------------------------------------------------------------------------

/// The Text dialog's values.
#[derive(Clone, Debug, PartialEq)]
pub struct TextForm {
    /// The text; a line break starts a new line.
    pub text: String,
    /// The family name (one of the discovered families).
    pub font: String,
    /// Cap height, an expression (length).
    pub height: String,
    /// Baseline angle, an expression (angle); straight text only.
    pub angle: String,
    /// Bold face.
    pub bold: bool,
    /// Italic face (sheared regular when the family has none).
    pub italic: bool,
    /// The text follows a curve picked in the view.
    pub along_path: bool,
    /// Path text runs along the reversed curve (on the other side).
    pub flip: bool,
}

impl Default for TextForm {
    fn default() -> Self {
        TextForm {
            text: "Text".to_owned(),
            font: String::new(),
            height: "5 mm".to_owned(),
            angle: "0 deg".to_owned(),
            bold: false,
            italic: false,
            along_path: false,
            flip: false,
        }
    }
}

/// Where the text was placed.
#[derive(Copy, Clone, Debug, PartialEq)]
pub enum TextAt {
    /// Start of the first baseline.
    Point(Point2),
    /// The path curve.
    Curve(EntityId),
}

type Preview = (TextForm, TextAt, Result<(Sketch, Vec<EntityId>), String>);

/// The Text tool (see the [module docs](self)).
pub struct TextTool {
    cache: Cached,
    form: TextForm,
    at: Option<TextAt>,
    cursor: Option<Point2>,
    hovered_curve: Option<EntityId>,
    mmpp: f64,
    ctrl: bool,
    families: Option<Vec<FontFamily>>,
    discovering: Option<JobHandle<Vec<FontFamily>, FontJobError>>,
    fonts: Option<(String, Arc<FontSet>)>,
    loading: Option<(String, JobHandle<FontSet, FontJobError>)>,
    font_error: Option<String>,
    preview: Option<Preview>,
    problem: Option<String>,
    blocks: u32,
}

impl std::fmt::Debug for TextTool {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("TextTool")
            .field("form", &self.form)
            .field("at", &self.at)
            .field("families", &self.families.as_ref().map(Vec::len))
            .field("font", &self.fonts.as_ref().map(|f| &f.0))
            .finish_non_exhaustive()
    }
}

impl TextTool {
    /// A new Text tool.
    pub fn new(_init: &ToolInit<'_>) -> TextTool {
        TextTool {
            cache: Cached::default(),
            form: TextForm::default(),
            at: None,
            cursor: None,
            hovered_curve: None,
            mmpp: 1.0,
            ctrl: false,
            families: None,
            discovering: None,
            fonts: None,
            loading: None,
            font_error: None,
            preview: None,
            problem: None,
            blocks: 0,
        }
    }

    /// The dialog values (tests, scripts).
    pub fn form_mut(&mut self) -> &mut TextForm {
        &mut self.form
    }

    /// Where the text is placed, once clicked.
    pub fn placed(&self) -> Option<TextAt> {
        self.at
    }

    /// The families found (after the font scan).
    pub fn families(&self) -> Option<&[FontFamily]> {
        self.families.as_deref()
    }

    /// The loaded family's name.
    pub fn loaded_font(&self) -> Option<&str> {
        self.fonts.as_ref().map(|f| f.0.as_str())
    }

    /// Text blocks committed by this tool run.
    pub fn blocks(&self) -> u32 {
        self.blocks
    }

    /// Why OK is not available (or the last commit failed); `None` when it is.
    pub fn problem(&self) -> Option<String> {
        self.not_ready().or_else(|| self.problem.clone())
    }

    fn working(&self) -> bool {
        self.discovering.is_some() || self.loading.is_some()
    }

    /// Takes finished font jobs and starts the next one.
    fn poll_fonts(&mut self, cx: &mut ToolCx<'_>) {
        if let Some(h) = &mut self.discovering
            && let Some(r) = h.try_take()
        {
            self.discovering = None;
            let list = r.unwrap_or_default();
            if self.form.font.is_empty()
                || !list
                    .iter()
                    .any(|f| f.name.eq_ignore_ascii_case(&self.form.font))
            {
                // Fusion's default is Arial; otherwise the first family.
                let pick = list
                    .iter()
                    .find(|f| f.name.eq_ignore_ascii_case("arial"))
                    .or_else(|| list.first());
                self.form.font = pick.map(|f| f.name.clone()).unwrap_or_default();
            }
            self.families = Some(list);
        }
        if let Some((_, h)) = &mut self.loading
            && let Some(r) = h.try_take()
            && let Some((name, _)) = self.loading.take()
        {
            match r {
                Ok(set) => {
                    self.font_error = None;
                    self.fonts = Some((name, Arc::new(set)));
                }
                Err(JobError::Failed(FontJobError::Font(e))) => {
                    self.font_error = Some(e);
                }
                Err(e) => self.font_error = Some(e.to_string()),
            }
            self.preview = None;
        }
        let opts = || SpawnOptions {
            priority: Priority::Interactive,
            hidden: true,
        };
        if self.families.is_none() && self.discovering.is_none() {
            let dirs = font_dirs();
            self.discovering = Some(cx.app().jobs().spawn_fn(
                "Text: finding fonts",
                opts(),
                move |ctx: &JobCtx| -> Result<Vec<FontFamily>, FontJobError> {
                    ctx.checkpoint()?;
                    Ok(discover_fonts(&dirs))
                },
            ));
        }
        let wanted = self.form.font.clone();
        let have = self.fonts.as_ref().is_some_and(|f| f.0 == wanted)
            || self.loading.as_ref().is_some_and(|l| l.0 == wanted);
        if !have && !wanted.is_empty() && self.loading.is_none() {
            let family = self
                .families
                .as_ref()
                .and_then(|l| l.iter().find(|f| f.name == wanted).cloned());
            if let Some(family) = family {
                let h = cx.app().jobs().spawn_fn(
                    format!("Text: loading {}", family.name),
                    opts(),
                    move |ctx: &JobCtx| -> Result<FontSet, FontJobError> {
                        ctx.checkpoint()?;
                        load_family(&family).map_err(FontJobError::Font)
                    },
                );
                self.loading = Some((wanted, h));
            }
        }
        if self.working() {
            cx.app().request_repaint();
        }
    }

    /// The loaded font set of the chosen family.
    fn font_set(&self) -> Option<Arc<FontSet>> {
        self.fonts
            .as_ref()
            .filter(|f| f.0 == self.form.font)
            .map(|f| Arc::clone(&f.1))
    }

    /// The spec and placement of the dialog values; `Err` says what is wrong.
    fn spec(&self, cx: &ToolCx<'_>) -> Result<(TextSpec, TextPlacement), String> {
        let params = cx.env().design.params().clone();
        let prefs = UnitPrefs::default();
        let height = eval_typed(&params, &prefs, &self.form.height, Dim::LENGTH)
            .map(|v| v.0)
            .filter(|h| *h > 0.0)
            .ok_or_else(|| format!("Height {} is not a valid length", self.form.height))?;
        let spec = TextSpec {
            text: self.form.text.replace("\r\n", "\n"),
            height,
            bold: self.form.bold,
            italic: self.form.italic,
            font: self.form.font.clone(),
            line_spacing: 1.0,
        };
        let placement = match self.at.ok_or("click where the text goes")? {
            TextAt::Point(anchor) => {
                let angle = eval_typed(&params, &prefs, &self.form.angle, Dim::ANGLE)
                    .map(|v| v.0)
                    .ok_or_else(|| format!("Angle {} is not a valid angle", self.form.angle))?;
                TextPlacement::Free { anchor, angle }
            }
            TextAt::Curve(curve) => TextPlacement::AlongPath(PathPlacement {
                curve,
                offset: 0.0,
                reversed: self.form.flip,
            }),
        };
        Ok((spec, placement))
    }

    fn not_ready(&self) -> Option<String> {
        if self.at.is_none() {
            return Some(if self.form.along_path {
                "click the curve the text follows".to_owned()
            } else {
                "click where the text starts".to_owned()
            });
        }
        if self.form.text.trim().is_empty() {
            return Some("type the text".to_owned());
        }
        if let Some(e) = &self.font_error {
            return Some(e.clone());
        }
        if self.font_set().is_none() {
            return Some("loading the font…".to_owned());
        }
        match &self.preview {
            Some((_, _, Err(e))) => Some(e.clone()),
            _ => None,
        }
    }

    /// Lays the text out on a scratch copy of the sketch (cached while nothing changes).
    fn refresh_preview(&mut self, cx: &ToolCx<'_>) {
        let (Some(at), Some(fonts), Some(display)) =
            (self.at, self.font_set(), self.cache.sketch.clone())
        else {
            self.preview = None;
            return;
        };
        if self
            .preview
            .as_ref()
            .is_some_and(|p| p.0 == self.form && p.1 == at)
        {
            return;
        }
        let result = self.spec(cx).and_then(|(spec, placement)| {
            let mut scratch = (*display).clone();
            let block = TextBlock::create(&mut scratch, &fonts, spec, &placement)
                .map_err(|e| e.to_string())?;
            Ok((scratch, block.curves))
        });
        self.preview = Some((self.form.clone(), at, result));
    }

    /// Adds the text block (one undo entry). Returns whether it was added.
    fn commit(&mut self, cx: &mut ToolCx<'_>) -> bool {
        if let Some(why) = self.not_ready() {
            self.problem = Some(why);
            return false;
        }
        let (spec, placement) = match self.spec(cx) {
            Ok(v) => v,
            Err(e) => {
                self.problem = Some(e);
                return false;
            }
        };
        let Some(fonts) = self.font_set() else {
            return false;
        };
        let res = with_session(cx.app(), |s, app| {
            let construction = s.construction;
            s.commit_op(
                app,
                TEXT_DEF.label,
                |f| {
                    f.edit_sketch(|sk| {
                        let block =
                            TextBlock::create(sk, &fonts, spec, &placement).map_err(text_error)?;
                        // No text-block record yet: the anchor and direction are locked too.
                        for p in [block.anchor, block.direction] {
                            lock_point(sk, p);
                        }
                        if construction {
                            mark_construction(sk, &block.curves)?;
                        }
                        let mut created = vec![block.anchor, block.direction];
                        created.extend(&block.points);
                        created.extend(&block.curves);
                        Ok(EditResult {
                            created,
                            ..EditResult::default()
                        })
                    })
                },
                |_, _| Inferred::default(),
            )
        });
        match res {
            Some(Ok(_)) => {
                self.blocks += 1;
                self.problem = None;
                true
            }
            Some(Err(e)) => {
                self.problem = Some(e.to_string());
                false
            }
            None => false,
        }
    }

    fn update_cursor(&mut self, cx: &mut ToolCx<'_>, ray: &amg_core::Ray3) -> Option<Point2> {
        let (plane, sketch) = (self.cache.plane?, self.cache.sketch.clone()?);
        let (p, mmpp) = cursor_on(&plane, cx.camera(), ray)?;
        self.mmpp = mmpp;
        if self.form.along_path {
            self.hovered_curve = path_curve(&sketch, p, mmpp * PICK_RADIUS_PT);
            let hovered = self.hovered_curve;
            with_session(cx.app(), |s, _| s.hovered = hovered);
            self.cursor = Some(p);
        } else {
            let inference = infer(
                &sketch,
                p,
                &InferInput {
                    anchor: None,
                    radius: mmpp * SNAP_RADIUS_PT,
                    suppress: self.ctrl,
                    grid: None,
                    exclude: &[],
                },
            );
            self.cursor = Some(inference.point);
        }
        self.cursor
    }
}

/// The curve under `p` that text can follow.
fn path_curve(s: &Sketch, p: Point2, radius: f64) -> Option<EntityId> {
    query::pick(s, p, radius, PickFilter::ALL)
        .into_iter()
        .map(|h| h.entity)
        .find(|e| {
            s.entity(*e)
                .is_some_and(|x| !matches!(x.kind, EntityKind::Point { .. }))
        })
}

fn lock_point(sk: &mut Sketch, id: EntityId) {
    if let Some(EntityKind::Point { x, y }) = sk.entity(id).map(|e| e.kind.clone()) {
        for q in [x, y] {
            sk.params_mut().set_flags(q, ParamFlags { locked: true });
        }
    }
}

fn text_error(e: TextError) -> SketchError {
    match e {
        TextError::Sketch(e) => e,
        TextError::Empty => SketchError::NotApplicable("the text has no outlines"),
        TextError::MissingGlyph(_) => {
            SketchError::NotApplicable("the font has no glyph for a character")
        }
        TextError::StyleUnavailable(_) => {
            SketchError::NotApplicable("the font family has no face for this style")
        }
        TextError::PathTooShort { .. } => SketchError::NotApplicable("the path is too short"),
        TextError::BadPath(_) => SketchError::NotApplicable("text cannot follow that path"),
        TextError::BadFont(_) => SketchError::NotApplicable("the font cannot be used"),
    }
}

impl Tool for TextTool {
    fn id(&self) -> CmdId {
        TEXT_DEF.id
    }

    fn label(&self) -> Cow<'static, str> {
        TEXT_DEF.label.into()
    }

    fn pick_filter(&self) -> EntityFilter {
        EntityFilter::NONE
    }

    fn start(&mut self, cx: &mut ToolCx<'_>) {
        self.cache.refresh(cx);
        with_session(cx.app(), |s, _| {
            s.selected.clear();
            s.hovered = None;
        });
        self.poll_fonts(cx);
    }

    fn status_hint(&self) -> Option<Cow<'static, str>> {
        let step = self
            .not_ready()
            .or_else(|| self.problem.clone())
            .unwrap_or_else(|| "OK adds the text".to_owned());
        Some(format!("{} · Text: {step}", self.cache.dof_text()).into())
    }

    fn update(&mut self, cx: &mut ToolCx<'_>) {
        if !self.cache.refresh(cx) {
            cx.request_finish(FinishReason::Cancel);
            return;
        }
        self.poll_fonts(cx);
        self.refresh_preview(cx);
    }

    fn input(&mut self, ev: &ViewportEvent, cx: &mut ToolCx<'_>) -> InputResult {
        self.ctrl = mods_ctrl(cx.modifiers());
        match ev {
            ViewportEvent::Hover { ray, .. } => {
                self.update_cursor(cx, ray);
                InputResult::Consumed
            }
            ViewportEvent::Click {
                button: egui::PointerButton::Primary,
                ray,
                ..
            } => {
                let Some(p) = self.update_cursor(cx, ray) else {
                    return InputResult::Consumed;
                };
                if self.form.along_path {
                    match self.hovered_curve {
                        Some(c) => {
                            self.at = Some(TextAt::Curve(c));
                            self.problem = None;
                        }
                        None => self.problem = Some("click a sketch curve".to_owned()),
                    }
                } else {
                    self.at = Some(TextAt::Point(p));
                    self.problem = None;
                }
                self.preview = None;
                InputResult::Consumed
            }
            ViewportEvent::Key {
                key: egui::Key::Enter,
                pressed: true,
                ..
            } if self.at.is_some() => {
                if self.commit(cx) {
                    cx.request_finish(FinishReason::Commit);
                }
                InputResult::Consumed
            }
            _ => InputResult::Ignored,
        }
    }

    fn dialog_ui(&mut self, ui: &mut egui::Ui, cx: &mut ToolCx<'_>) -> bool {
        let params = cx.env().design.params().clone();
        let prefs = UnitPrefs::default();
        let ok = match self.not_ready() {
            None => Enablement::Enabled,
            Some(why) => Enablement::Disabled(why.into()),
        };
        let families: Vec<String> = self
            .families
            .as_ref()
            .map(|l| l.iter().map(|f| f.name.clone()).collect())
            .unwrap_or_default();
        let before_path = self.form.along_path;
        let form = &mut self.form;
        let action = DialogFrame::new(TEXT_DEF.label)
            .ok_enabled(ok)
            .show_inside(ui, |ui| {
                ui.horizontal(|ui| {
                    ui.radio_value(&mut form.along_path, false, "Straight");
                    ui.radio_value(&mut form.along_path, true, "Along path");
                });
                let label = ui.label("Text");
                let edit = egui::TextEdit::multiline(&mut form.text)
                    .id_salt("amg_sketch_text_text")
                    .desired_rows(2)
                    .desired_width(200.0);
                ui.add(edit).labelled_by(label.id);
                ui.horizontal(|ui| {
                    ui.label("Font");
                    let shown = if form.font.is_empty() {
                        "searching…".to_owned()
                    } else {
                        form.font.clone()
                    };
                    egui::ComboBox::from_id_salt("amg_sketch_text_font")
                        .selected_text(shown)
                        .show_ui(ui, |ui| {
                            for name in &families {
                                ui.selectable_value(&mut form.font, name.clone(), name);
                            }
                        });
                });
                ui.horizontal(|ui| {
                    ui.label("Height:");
                    ExprInput::new(&mut form.height, Dim::LENGTH, &params, &prefs)
                        .id_salt(("amg_sketch_text", "height"))
                        .accessible_name("Height")
                        .desired_width(110.0)
                        .show(ui);
                });
                if form.along_path {
                    ui.checkbox(&mut form.flip, "Flip");
                } else {
                    ui.horizontal(|ui| {
                        ui.label("Angle:");
                        ExprInput::new(&mut form.angle, Dim::ANGLE, &params, &prefs)
                            .id_salt(("amg_sketch_text", "angle"))
                            .accessible_name("Angle")
                            .desired_width(110.0)
                            .show(ui);
                    });
                }
                ui.horizontal(|ui| {
                    ui.toggle_value(&mut form.bold, "Bold");
                    ui.toggle_value(&mut form.italic, "Italic");
                });
            });
        if self.form.along_path != before_path {
            self.at = None;
            self.preview = None;
        }
        match action {
            DialogAction::Ok => {
                if self.commit(cx) {
                    cx.request_finish(FinishReason::Commit);
                }
            }
            DialogAction::Cancel => cx.request_finish(FinishReason::Cancel),
            DialogAction::None => {}
        }
        true
    }

    fn overlay(&mut self, out: &mut OverlayList, _cx: &ToolCx<'_>) {
        let Some(plane) = self.cache.plane else {
            return;
        };
        let style = LineStyle {
            width_px: view::CURVE_PX,
            color: colors::PREVIEW,
            dash: self.cache.construction.then_some((6.0, 4.0)),
            depth: DepthMode::AlwaysOnTop,
        };
        if let Some((_, _, Ok((scratch, curves)))) = &self.preview {
            for c in curves {
                if let Some(c) = scratch.curve(*c) {
                    view::polyline(out, &plane, &view::sample(&c), style);
                }
            }
        }
        let marker = match self.at {
            Some(TextAt::Point(p)) => Some(p),
            _ => self.cursor.filter(|_| !self.form.along_path),
        };
        if let Some(p) = marker {
            out.points(
                &[plane.to_world(p)],
                PointStyle {
                    size_px: view::POINT_PX,
                    color: colors::PREVIEW,
                    depth: DepthMode::AlwaysOnTop,
                },
                None,
            );
        }
    }

    fn as_any_mut(&mut self) -> Option<&mut dyn std::any::Any> {
        Some(self)
    }

    fn finish(&mut self, _reason: FinishReason, cx: &mut ToolCx<'_>) -> Option<CommitBatch> {
        if let Some(h) = self.discovering.take() {
            h.cancel();
        }
        if let Some((_, h)) = self.loading.take() {
            h.cancel();
        }
        with_session(cx.app(), |s, _| s.hovered = None);
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn stems(list: &[&str]) -> std::collections::BTreeSet<String> {
        list.iter().map(|s| s.to_ascii_lowercase()).collect()
    }

    #[test]
    fn font_files_group_into_families() {
        let s = stems(&[
            "arial", "arialbd", "ariali", "arialbi", "consola", "consolaz", "symbol",
        ]);
        assert_eq!(classify("arial", &s), ("arial".to_owned(), Style::Regular));
        assert_eq!(classify("arialbd", &s), ("arial".to_owned(), Style::Bold));
        assert_eq!(classify("ariali", &s), ("arial".to_owned(), Style::Italic));
        assert_eq!(
            classify("arialbi", &s),
            ("arial".to_owned(), Style::BoldItalic)
        );
        assert_eq!(
            classify("consolaz", &s),
            ("consola".to_owned(), Style::BoldItalic)
        );
        // `symbol` does not end in a style of another file.
        assert_eq!(
            classify("symbol", &s),
            ("symbol".to_owned(), Style::Regular)
        );
        let n = stems(&[]);
        assert_eq!(
            classify("NotoSans-Bold-ascii", &n),
            ("NotoSans-ascii".to_owned(), Style::Bold)
        );
        assert_eq!(
            classify("Roboto-Regular", &n),
            ("Roboto".to_owned(), Style::Regular)
        );
        assert_eq!(
            classify("DejaVuSans-BoldOblique", &n),
            ("DejaVuSans".to_owned(), Style::BoldItalic)
        );
    }
}
