//! The Simulation document layer: the active study and load case, and the glyph overlays.
//!
//! Every frame the layer works out what the glyphs depend on — the active study record, its
//! active load case and the geometry of the study bodies (each body's geometry handle and first
//! placement) — and compares it with what the shown glyphs were made from. When they differ
//! and no glyph job runs, it spawns one: the job builds the analysis surface (FEM-13
//! `study_geometry`, reused while the bodies did not change), resolves the load case and places
//! the glyphs ([`super::glyphs::compute`]). Until it lands the previous glyphs stay (no
//! flicker); the Study panel shows a spinner meanwhile. Glyphs are computed and drawn only
//! while the Simulation workspace is active (Fusion).

use std::sync::Arc;

use amg_core::Transform;
use amg_doc::{BodyGeom, BodyId, Evaluated, ExtKey};
use amg_features::sim::{GeometryOptions, Study, StudyGeometry};
use amg_jobs::SpawnOptions;

use super::glyphs::{self, GlyphSet};
use super::{FnJob, SIM, active_study};
use crate::app::AppCx;
use crate::layer::{DocLayer, LayerOut};

/// What the analysis surface was built from: per study body its geometry handle and first
/// placement.
#[derive(Clone, Debug)]
struct GeomKey(Vec<(BodyId, Option<BodyGeom>, Option<Transform>)>);

impl GeomKey {
    fn of(bodies: &[BodyId], ev: &Evaluated) -> GeomKey {
        GeomKey(
            bodies
                .iter()
                .map(|b| {
                    (
                        *b,
                        ev.body(*b).map(|e| e.geom.clone()),
                        ev.instances(*b).first().map(|i| i.world),
                    )
                })
                .collect(),
        )
    }
}

impl PartialEq for GeomKey {
    fn eq(&self, other: &GeomKey) -> bool {
        self.0.len() == other.0.len()
            && self.0.iter().zip(&other.0).all(|(a, b)| {
                a.0 == b.0
                    && a.2 == b.2
                    && match (&a.1, &b.1) {
                        (Some(x), Some(y)) => x.same_as(y),
                        (None, None) => true,
                        _ => false,
                    }
            })
    }
}

/// What a glyph set is made from.
#[derive(Clone, Debug, PartialEq)]
struct GlyphInput {
    key: ExtKey,
    study: Study,
    case: usize,
    geom: GeomKey,
}

/// What the glyph job returns.
struct GlyphOutput {
    geom: GeomKey,
    geometry: Option<Arc<StudyGeometry>>,
    result: Result<GlyphSet, String>,
}

/// Simulation state of one document (see the module docs).
#[derive(Default)]
pub struct SimLayer {
    /// The study the workspace works on (`None`: the newest).
    pub active: Option<ExtKey>,
    cases: Vec<(ExtKey, usize)>,
    geometry: Option<(GeomKey, Arc<StudyGeometry>)>,
    glyphs: GlyphSet,
    shown: Option<GlyphInput>,
    running: Option<GlyphInput>,
    error: Option<String>,
    drawn: usize,
    /// An item the next constraint / load command opens for editing (browser double-click);
    /// taken by the tool factory, which only sees the layer by shared reference.
    edit: std::sync::Mutex<Option<(ExtKey, usize, super::ItemRef)>>,
}

impl std::fmt::Debug for SimLayer {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("SimLayer")
            .field("active", &self.active)
            .field("cases", &self.cases)
            .field("glyphs", &self.glyphs.glyphs.len())
            .field("busy", &self.running.is_some())
            .finish_non_exhaustive()
    }
}

pub(crate) fn create() -> Box<dyn DocLayer> {
    Box::new(SimLayer::default())
}

impl SimLayer {
    /// Makes `key` the active study (`None`: the newest).
    pub fn set_active(&mut self, key: Option<ExtKey>) {
        self.active = key;
    }

    /// The active load case of study `key` (0 until one is chosen; callers clamp it).
    pub fn case_of(&self, key: &ExtKey) -> usize {
        self.cases
            .iter()
            .find(|(k, _)| k == key)
            .map_or(0, |(_, c)| *c)
    }

    /// Makes load case `case` of study `key` the active one.
    pub fn set_case(&mut self, key: &ExtKey, case: usize) {
        match self.cases.iter_mut().find(|(k, _)| k == key) {
            Some(e) => e.1 = case,
            None => self.cases.push((key.clone(), case)),
        }
    }

    /// The glyphs shown (the newest finished glyph job's).
    pub fn glyphs(&self) -> &GlyphSet {
        &self.glyphs
    }

    /// The study and load case the shown glyphs belong to.
    pub fn glyphs_for(&self) -> Option<(&ExtKey, usize)> {
        self.shown.as_ref().map(|s| (&s.key, s.case))
    }

    /// A glyph job is running.
    pub fn busy(&self) -> bool {
        self.running.is_some()
    }

    /// Why the last glyph job found no analysis surface (implicit body, no B-rep, ...).
    pub fn error(&self) -> Option<&str> {
        self.error.as_deref()
    }

    /// Makes the next constraint / load command edit `item` of load case `case` of study
    /// `key` (the browser's double-click and Edit).
    pub fn request_edit(&mut self, key: ExtKey, case: usize, item: super::ItemRef) {
        *self
            .edit
            .get_mut()
            .unwrap_or_else(std::sync::PoisonError::into_inner) = Some((key, case, item));
    }

    /// Takes the pending edit request.
    pub fn take_edit(&self) -> Option<(ExtKey, usize, super::ItemRef)> {
        self.edit
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
            .take()
    }

    /// Overlay primitives drawn in the last frame.
    pub fn drawn(&self) -> usize {
        self.drawn
    }

    fn spawn(&mut self, cx: &mut AppCx<'_>, input: GlyphInput, bodies: Vec<BodyId>) {
        let design = cx.doc_tab().document.snapshot();
        let ev = Arc::clone(cx.env().evaluated);
        let cached = self
            .geometry
            .as_ref()
            .filter(|(k, _)| *k == input.geom)
            .map(|(_, g)| Arc::clone(g));
        let study = input.study.clone();
        let case = input.case;
        let geom = input.geom.clone();
        self.running = Some(input.clone());
        let job = FnJob::new("Simulation glyphs", move |ctx: &amg_jobs::JobCtx| {
            let geometry = match cached {
                Some(g) => Some(g),
                None if bodies.is_empty() => None,
                None => {
                    match StudyGeometry::build(&bodies, &ev, &GeometryOptions::default(), ctx) {
                        Ok(g) => Some(Arc::new(g)),
                        Err(amg_features::sim::SimError::Cancelled) => {
                            return Err(super::SimJobError::Cancelled);
                        }
                        Err(e) => {
                            return Ok(GlyphOutput {
                                geom,
                                geometry: None,
                                result: Err(e.to_string()),
                            });
                        }
                    }
                }
            };
            let result = match &geometry {
                Some(g) => Ok(glyphs::compute(&study, case, g, &design, &ev)),
                None => Ok(GlyphSet::default()),
            };
            Ok(GlyphOutput {
                geom,
                geometry,
                result,
            })
        });
        cx.spawn_tracked(job, SpawnOptions::default(), move |res, cx| {
            let Some(l) = cx.doc_layer::<SimLayer>() else {
                return;
            };
            l.running = None;
            match res {
                Ok(out) => {
                    if let Some(g) = out.geometry {
                        l.geometry = Some((out.geom, g));
                    }
                    match out.result {
                        Ok(set) => {
                            l.glyphs = set;
                            l.error = None;
                        }
                        Err(e) => {
                            l.glyphs = GlyphSet::default();
                            l.error = Some(e);
                        }
                    }
                    l.shown = Some(input);
                }
                Err(e) => {
                    // Cancelled (or failed, already shown as a toast): try again next frame
                    // only if the inputs changed.
                    l.error = Some(e.to_string());
                    l.shown = Some(input);
                }
            }
            cx.request_repaint();
        });
    }
}

impl DocLayer for SimLayer {
    fn update(&mut self, cx: &mut AppCx<'_>, out: &mut LayerOut<'_>) {
        self.drawn = 0;
        if cx.env().workspace != SIM {
            return;
        }
        let (input, bodies) = {
            let env = cx.env();
            let Some((key, study)) = active_study(env.design, self.active.as_ref()) else {
                self.glyphs = GlyphSet::default();
                self.shown = None;
                return;
            };
            let case = self.case_of(&key).min(study.cases.len().saturating_sub(1));
            let bodies = study.study_bodies(env.design, env.evaluated);
            let geom = GeomKey::of(&bodies, env.evaluated);
            (
                GlyphInput {
                    key,
                    study,
                    case,
                    geom,
                },
                bodies,
            )
        };
        if self.shown.as_ref() != Some(&input) && self.running.is_none() {
            self.spawn(cx, input, bodies);
        }
        let before = out.overlays.primitive_count();
        glyphs::draw(&self.glyphs, out.overlays);
        self.drawn = out.overlays.primitive_count() - before;
    }
}
