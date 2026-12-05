//! `implicit.connect`: Automated Modeling (IMP-10, Fusion-style "connect faces, avoid
//! bodies").
//!
//! Picks two or more faces (B-rep faces of solids, face groups of meshes) and any number of
//! obstacle bodies (implicit, mesh or solid). The feature routes tubes of the chosen diameter
//! from face to face around the obstacles' clearance zones (a Steiner tree through a free-space
//! grid), covers each face with a pad, joins everything with smooth unions and cuts the
//! obstacles grown by the clearance (approach per QUESTIONS #62: the implicit heuristic first;
//! the core is [`amg_implicit::connect`]). The result is a new implicit body that rests on the
//! faces without entering their bodies; nothing is meshed until display, `implicit.to_mesh`
//! or export.
//!
//! The slow steps (preparing the face bodies: tessellation, BVH, winding numbers; the
//! free-space grid and the routing) run in the recompute / dialog preview job with progress and
//! cancellation; prepared bodies are cached per body geometry ([`super::prepare`]).
//!
//! A small topology-optimisation mode (S14, connect faces as preserves, obstacles as
//! keep-outs) is a later option (S08 IMP-18).

use std::sync::Arc;

use amg_core::{Aabb3, Dimension};
use amg_doc::{
    BodyGeom, BodyId, Dependency, EntityRef, Expr, ExprSrc, Feature, FeatureError, FeatureOutput,
    RecomputeCtx, TopoRef,
};
use amg_implicit::{ConnectInput, ConnectParams, GraphBuilder, ImplicitError, Node, SdfGraph};
use amg_mesh::IndexedMesh;
use serde::{Deserialize, Serialize};

use super::ImplicitFeatureError;
use super::base::emit_created;
use super::faces::{prepare, resolve_faces, sub_mesh};
use super::from_body::warning;
use super::operand::{Band, auto_band, operand_graph};

/// Kind string of [`ImplicitConnectFeature`].
pub const CONNECT_KIND: &str = "implicit.connect";

/// Default clearance to obstacles.
pub const DEFAULT_CLEARANCE: &str = "2 mm";
/// Default tube diameter.
pub const DEFAULT_TUBE_DIAMETER: &str = "6 mm";
/// Default smoothness (blend radius).
pub const DEFAULT_SMOOTHNESS: &str = "3 mm";

fn yes() -> bool {
    true
}

fn inline(s: &str) -> Expr {
    Expr::Inline(ExprSrc(s.to_owned()))
}

/// Connects faces with generated tubes that avoid obstacle bodies (the S08 IMP-10 feature).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ImplicitConnectFeature {
    /// The faces to connect (B-rep faces of solids, face groups of meshes); at least two.
    pub faces: Vec<TopoRef>,
    /// Bodies to keep `clearance` away from (implicit, mesh or solid).
    #[serde(default)]
    pub obstacles: Vec<BodyId>,
    /// Smallest distance from the result to every obstacle, mm (≥ 0).
    pub clearance: Expr,
    /// Tube diameter, mm (> 0); the face pads are half as thick.
    pub tube_diameter: Expr,
    /// Smooth blend radius where tubes meet each other and the pads, mm (≥ 0).
    pub smoothness: Expr,
    /// Cover each connect face with a pad (otherwise the tube alone meets the face).
    #[serde(default = "yes")]
    pub cover_faces: bool,
}

impl ImplicitConnectFeature {
    /// `faces` connected around `obstacles` with the default sizes (clearance 2 mm, tube
    /// diameter 6 mm, smoothness 3 mm, pads on).
    pub fn new(faces: Vec<TopoRef>, obstacles: Vec<BodyId>) -> Self {
        ImplicitConnectFeature {
            faces,
            obstacles,
            clearance: inline(DEFAULT_CLEARANCE),
            tube_diameter: inline(DEFAULT_TUBE_DIAMETER),
            smoothness: inline(DEFAULT_SMOOTHNESS),
            cover_faces: true,
        }
    }

    /// The same with `clearance`, `tube_diameter` and `smoothness` (length expressions).
    pub fn with_sizes(mut self, clearance: &str, tube_diameter: &str, smoothness: &str) -> Self {
        self.clearance = inline(clearance);
        self.tube_diameter = inline(tube_diameter);
        self.smoothness = inline(smoothness);
        self
    }
}

/// Evaluated sizes of a connection, mm.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ConnectValues {
    /// Clearance to obstacles.
    pub clearance: f64,
    /// Tube diameter.
    pub tube_diameter: f64,
    /// Smoothness.
    pub smoothness: f64,
}

/// Evaluates and checks the sizes of `f` with `length` (an expression evaluator).
///
/// # Errors
/// Expression errors; `InvalidValue` on `clearance`, `tube_diameter` or `smoothness`.
pub fn connect_values(
    f: &ImplicitConnectFeature,
    length: &dyn Fn(&Expr) -> Result<f64, FeatureError>,
) -> Result<ConnectValues, FeatureError> {
    let clearance = length(&f.clearance)?;
    let tube_diameter = length(&f.tube_diameter)?;
    let smoothness = length(&f.smoothness)?;
    let bad = |field: &'static str, msg: String| FeatureError::InvalidValue { field, msg };
    if !(clearance.is_finite() && clearance >= 0.0) {
        return Err(bad(
            "clearance",
            format!("must be a length of at least zero, got {clearance} mm"),
        ));
    }
    if !(tube_diameter.is_finite() && tube_diameter > 0.0) {
        return Err(bad(
            "tube_diameter",
            format!("must be a length greater than zero, got {tube_diameter} mm"),
        ));
    }
    if !(smoothness.is_finite() && smoothness >= 0.0) {
        return Err(bad(
            "smoothness",
            format!("must be a length of at least zero, got {smoothness} mm"),
        ));
    }
    Ok(ConnectValues {
        clearance,
        tube_diameter,
        smoothness,
    })
}

/// The bounds of a body as the routing sees it (cheap: no tessellation).
fn body_bounds(geom: &BodyGeom) -> Option<Aabb3> {
    let b = match geom {
        BodyGeom::Implicit(g) => g.bounds(),
        BodyGeom::Mesh(m) => m.aabb(),
        BodyGeom::Solid(s) => s.brep()?.bbox(),
        BodyGeom::Form(_) => return None,
    };
    (!b.is_empty() && b.diagonal().is_finite()).then_some(b)
}

/// `amg-implicit` field names → this feature's dialog fields.
fn feature_error(e: ImplicitError) -> FeatureError {
    match e {
        ImplicitError::InvalidValue { field, msg } => FeatureError::InvalidValue {
            field: match field {
                "radius" => "tube_diameter",
                "blend" => "smoothness",
                "pad" => "tube_diameter",
                other => other,
            },
            msg,
        },
        other => ImplicitFeatureError::from(other).into(),
    }
}

impl Feature for ImplicitConnectFeature {
    fn inputs(&self) -> Vec<Dependency> {
        let mut d: Vec<Dependency> = Vec::new();
        for r in &self.faces {
            let b = Dependency::Body(r.body);
            if !d.contains(&b) {
                d.push(b);
            }
        }
        d.extend(
            self.faces
                .iter()
                .map(|r| Dependency::Entity(EntityRef::Topo(r.clone()))),
        );
        for &o in &self.obstacles {
            let b = Dependency::Body(o);
            if !d.contains(&b) {
                d.push(b);
            }
        }
        d
    }

    fn exprs(&self) -> Vec<&Expr> {
        vec![&self.clearance, &self.tube_diameter, &self.smoothness]
    }

    fn exprs_mut(&mut self) -> Vec<(&mut Expr, Dimension)> {
        vec![
            (&mut self.clearance, Dimension::LENGTH),
            (&mut self.tube_diameter, Dimension::LENGTH),
            (&mut self.smoothness, Dimension::LENGTH),
        ]
    }

    fn validate(&self) -> Result<(), FeatureError> {
        if self.faces.len() > amg_implicit::connect::MAX_CONNECT_FACES {
            return Err(FeatureError::InvalidValue {
                field: "faces",
                msg: format!(
                    "at most {} faces can be connected",
                    amg_implicit::connect::MAX_CONNECT_FACES
                ),
            });
        }
        let mut seen = std::collections::BTreeSet::new();
        if !self.obstacles.iter().all(|o| seen.insert(*o)) {
            return Err(FeatureError::InvalidValue {
                field: "obstacles",
                msg: "an obstacle body is listed twice".to_owned(),
            });
        }
        if self.faces.iter().any(|r| self.obstacles.contains(&r.body)) {
            return Err(FeatureError::InvalidValue {
                field: "obstacles",
                msg: "a body with a connect face cannot also be an obstacle".to_owned(),
            });
        }
        Ok(())
    }

    fn compute(&self, ctx: &mut RecomputeCtx<'_>) -> Result<FeatureOutput, FeatureError> {
        if self.faces.len() < 2 {
            return Err(FeatureError::InvalidValue {
                field: "faces",
                msg: "pick at least two faces to connect".to_owned(),
            });
        }
        self.validate()?;
        let v = connect_values(self, &|e| ctx.eval_length(e))?;
        let radius = 0.5 * v.tube_diameter;
        let params = ConnectParams {
            radius,
            clearance: v.clearance,
            blend: v.smoothness,
            pad: self.cover_faces.then_some(radius),
            route_cell: None,
        };
        let mut out = FeatureOutput::default();

        // Faces: one open patch per pick, from the prepared (tessellated, oriented) bodies.
        ctx.progress(0.0, "prepare faces");
        let picks = resolve_faces(ctx, &self.faces, "faces")?;
        if picks.len() < 2 {
            return Err(FeatureError::InvalidValue {
                field: "faces",
                msg: "pick at least two different faces to connect".to_owned(),
            });
        }
        let mut face_bodies: Vec<BodyId> = Vec::new();
        for p in &picks {
            if !face_bodies.contains(&p.body) {
                face_bodies.push(p.body);
            }
        }
        if face_bodies.iter().any(|b| self.obstacles.contains(b)) {
            return Err(FeatureError::InvalidValue {
                field: "obstacles",
                msg: "a body with a connect face cannot also be an obstacle".to_owned(),
            });
        }
        let mut prepared = Vec::with_capacity(face_bodies.len());
        for (i, &b) in face_bodies.iter().enumerate() {
            ctx.check_cancelled()?;
            ctx.progress(0.3 * i as f32 / face_bodies.len() as f32, "prepare faces");
            let p = prepare(ctx, b)?;
            for note in &p.notes {
                out.warnings.push(warning(format!("face body: {note}")));
            }
            prepared.push(p);
        }
        let mut faces: Vec<Arc<IndexedMesh>> = Vec::with_capacity(picks.len());
        for p in &picks {
            let i = face_bodies.iter().position(|b| *b == p.body).unwrap_or(0);
            faces.push(Arc::new(sub_mesh(&prepared[i].mesh, &[p.group])?));
        }

        // Mesh distance bands: wide enough for the routing grid and the clearance cut.
        let mut all = Aabb3::EMPTY;
        for p in &prepared {
            all = all.union(&p.bounds());
        }
        for &o in &self.obstacles {
            if let Some(b) = body_bounds(ctx.body(o)?) {
                all = all.union(&b);
            }
        }
        let est_cell = all.diagonal() / (0.5 * amg_implicit::connect::ROUTE_CELLS);
        let min_band = params.min_mesh_band(est_cell.max(0.0));
        let mut bodies: Vec<Arc<SdfGraph>> = Vec::with_capacity(prepared.len());
        for p in &prepared {
            let band = auto_band(&p.bounds()).max(min_band);
            let mut gb = GraphBuilder::new();
            let n = gb
                .add(Node::MeshSdf(Arc::new(p.sdf(band))))
                .map_err(ImplicitFeatureError::from)?;
            bodies.push(Arc::new(gb.finish(n).map_err(ImplicitFeatureError::from)?));
        }
        let mut obstacles: Vec<Arc<SdfGraph>> = Vec::with_capacity(self.obstacles.len());
        for (i, &o) in self.obstacles.iter().enumerate() {
            ctx.check_cancelled()?;
            ctx.progress(
                0.3 + 0.1 * i as f32 / self.obstacles.len() as f32,
                "prepare obstacles",
            );
            let op = operand_graph(ctx, o, Band::Auto { min: min_band })?;
            for note in op.notes {
                out.warnings
                    .push(warning(format!("obstacle {}: {note}", i + 1)));
            }
            obstacles.push(op.graph);
        }

        // Route and build.
        ctx.progress(0.4, "route tubes");
        let input = ConnectInput {
            faces: &faces,
            bodies: &bodies,
            obstacles: &obstacles,
            params,
        };
        let connection = match ctx.job() {
            Some(job) => amg_implicit::connect(&input, &job.sub(0.4, 1.0)),
            None => amg_implicit::connect(&input, &amg_jobs::JobCtx::detached()),
        }
        .map_err(feature_error)?;
        out.warnings
            .extend(connection.notes.iter().cloned().map(warning));
        emit_created(ctx, 0, connection.graph, &mut out);
        Ok(out)
    }
}

amg_doc::register_feature!(ImplicitConnectFeature, "implicit.connect", version = 1);
