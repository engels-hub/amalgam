//! Outcome → body (GEN-07, note §8.4): the `gen.outcome_body` feature and the
//! [`CreateOutcomeBody`] job.
//!
//! "Create body from outcome" converts an outcome's density with
//! [`amg_topopt::convert`] (exact preserves smooth-unioned in, offset obstacles cut out) into a
//! mesh body (default, owner decision QUESTIONS #90) or an implicit body (the S08 graph). The
//! result is stored as the baked payload (slot 0) of an [`OutcomeBodyFeature`], added together
//! with it as one undo entry ([`OutcomeBodyPlan::apply`] → `Document::add_feature_baked`).
//!
//! The feature records where the body came from (study, outcome id, the outcome blob hash, the
//! conversion options, the build direction of additive outcomes) but has no inputs: it does not
//! follow later study edits, because rerunning an optimisation is not a recompute. Re-converting
//! with other options runs the job again with [`CreateOutcomeBody::replace`] set; the plan then
//! edits the feature and replaces its payload in one undo entry
//! (`Document::edit_feature_baked`, an S01 interface change of this WP).
//!
//! The conversion is slow (about 9 s for a 1 M-voxel outcome), so it only runs as a job: the
//! UI (GEN-13) spawns [`CreateOutcomeBody`] and shows its progress; applying the finished plan
//! is a cheap document edit.
//!
//! Outcomes of an additive study (`Manufacturing::Additive`) convert with the study's build
//! direction and overhang angle ([`ConvertOpts::for_method`], GEN-21): the support carve keeps
//! the mesh's downward faces as steep as the filter made the voxels. The plan carries what the
//! carve did ([`OutcomeBodyPlan::carve`]); its [`CarveReport::warning`] is for the UI.

use std::borrow::Cow;
use std::sync::Arc;

use amg_doc::{
    BodyChange, BodyChangeKind, BodyGeom, BodyProps, Command, CreatedId, Dependency, Design,
    DesignSnapshot, Document, Evaluated, ExtKey, Feature, FeatureBox, FeatureError, FeatureId,
    FeatureOutput, RecomputeCtx,
};
use amg_implicit::MeshReport;
use amg_jobs::{Job, JobCtx};
use amg_mesh::IndexedMesh;
use amg_topopt::AxisDir;
use amg_topopt::convert::{CarveReport, ConvertOpts, outcome_mesh, outcome_sdf_with_report};
use amg_topopt::grid::SpaceBody;
use amg_topopt::opt::Outcome;
use serde::{Deserialize, Serialize};

use super::super::body_label;
use super::super::{GeometryOptions, SimError, StudyGeometry};
use super::{GenError, GenStudy, SpaceBodyDef};

/// Cancellation from the conversion or the geometry glue is reported as
/// [`GenError::Cancelled`], like a cancelled checkpoint.
fn gen_err(e: impl Into<GenError>) -> GenError {
    match e.into() {
        GenError::Topopt(amg_topopt::TopoptError::Cancelled)
        | GenError::Sim(SimError::Cancelled) => GenError::Cancelled,
        e => e,
    }
}

/// Feature kind of [`OutcomeBodyFeature`].
pub const OUTCOME_BODY_KIND: &str = "gen.outcome_body";

/// What kind of body a conversion makes.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum OutcomeBodyKind {
    /// A watertight triangle mesh (IMP-04): works with every mesh tool, 3MF export and S13
    /// validation at once. The default (QUESTIONS #90).
    #[default]
    Mesh,
    /// An implicit body holding the S08 graph (smooth; can be offset, shelled or latticed with
    /// S08 tools, meshed at export).
    Implicit,
}

/// Timeline feature `gen.outcome_body` v1: a generative outcome converted to a body. The body
/// is the baked payload in slot 0; the fields record its origin so it can be re-converted.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct OutcomeBodyFeature {
    /// The generative study.
    pub study: ExtKey,
    /// The outcome id within the study.
    pub outcome: u32,
    /// The outcome's blob hash at conversion time (`OutcomeHeader::blob_hash`).
    pub blob_hash: String,
    /// Conversion options.
    pub opts: ConvertOpts,
    /// Mesh or implicit body.
    pub output: OutcomeBodyKind,
    /// Build direction of an additive outcome (lets S16 pre-orient a print setup).
    pub build: Option<AxisDir>,
    /// Hash of the baked payload ([`payload_hash`]). The recompute cache keys a feature on its
    /// data, not on its baked payloads, so a re-conversion changes this field with the payload.
    pub payload: String,
}

impl Feature for OutcomeBodyFeature {
    fn inputs(&self) -> Vec<Dependency> {
        Vec::new()
    }

    fn validate(&self) -> Result<(), FeatureError> {
        self.opts
            .validate()
            .map_err(|e| FeatureError::InvalidValue {
                field: "opts",
                msg: e.to_string(),
            })?;
        if self.payload.is_empty() {
            return Err(FeatureError::InvalidValue {
                field: "payload",
                msg: "missing payload hash".to_owned(),
            });
        }
        Ok(())
    }

    fn compute(&self, ctx: &mut RecomputeCtx<'_>) -> Result<FeatureOutput, FeatureError> {
        let geom = ctx.baked(0)?;
        let ok = matches!(
            (self.output, geom),
            (OutcomeBodyKind::Mesh, BodyGeom::Mesh(_))
                | (OutcomeBodyKind::Implicit, BodyGeom::Implicit(_))
        );
        if !ok {
            return Err(FeatureError::InvalidValue {
                field: "output",
                msg: format!("the baked body is not a {:?} body", self.output),
            });
        }
        Ok(FeatureOutput {
            bodies: vec![BodyChange {
                id: ctx.new_body_id(0),
                change: BodyChangeKind::Created {
                    geom: geom.clone(),
                    naming: None,
                },
            }],
            ..FeatureOutput::default()
        })
    }
}

amg_doc::register_feature!(OutcomeBodyFeature, "gen.outcome_body", version = 1);

/// Lower-case hex blake3 of a body's geometry: positions and triangles of a mesh, the graph
/// hash of an implicit body; empty for other kinds.
pub fn payload_hash(g: &BodyGeom) -> String {
    match g {
        BodyGeom::Mesh(m) => {
            let mut h = blake3::Hasher::new();
            h.update(b"AMG-outcome-mesh");
            h.update(&(m.positions.len() as u64).to_le_bytes());
            for p in &m.positions {
                for v in [p.x, p.y, p.z] {
                    h.update(&v.to_bits().to_le_bytes());
                }
            }
            h.update(&(m.tris.len() as u64).to_le_bytes());
            for t in &m.tris {
                for v in t {
                    h.update(&v.to_le_bytes());
                }
            }
            h.finalize().to_hex().to_string()
        }
        BodyGeom::Implicit(g) => g.hash().to_hex(),
        _ => String::new(),
    }
}

/// The study's preserve and obstacle bodies as conversion inputs: each body's surface in the
/// world frame (FEM-13 `StudyGeometry`: solids tessellated, meshes as they are) behind a
/// `MeshSdf`, with its offset. GEN-15's `build_problem` makes the same bodies for the run.
///
/// # Errors
/// [`GenError::Sim`] for a body that is gone or cannot be tessellated; [`GenError::Topopt`]
/// if a surface cannot be indexed; [`GenError::Cancelled`].
pub fn space_bodies(
    s: &GenStudy,
    d: &Design,
    e: &Evaluated,
    ctx: &JobCtx,
) -> Result<(Vec<SpaceBody>, Vec<SpaceBody>), GenError> {
    let ids: Vec<_> = s
        .preserves
        .iter()
        .chain(&s.obstacles)
        .map(|b| b.body)
        .collect();
    if ids.is_empty() {
        return Ok((Vec::new(), Vec::new()));
    }
    let geo = StudyGeometry::build(&ids, e, &GeometryOptions::default(), &ctx.sub(0.0, 0.5))?;
    let n = ids.len().max(1);
    let mut done = 0usize;
    let mut make = |defs: &[SpaceBodyDef]| -> Result<Vec<SpaceBody>, GenError> {
        let mut out = Vec::with_capacity(defs.len());
        for def in defs {
            let surf = geo
                .ix_of(def.body)
                .and_then(|ix| geo.input.body(ix))
                .ok_or_else(|| {
                    GenError::Sim(SimError::Geometry(
                        def.body,
                        "no analysis surface".to_owned(),
                    ))
                })?;
            let mesh = IndexedMesh::new(surf.positions.clone(), surf.tris.clone())
                .map_err(|e| GenError::Sim(SimError::Geometry(def.body, e.to_string())))?;
            #[allow(clippy::cast_precision_loss, reason = "progress fraction")]
            let (a, b) = (
                0.5 + 0.5 * done as f32 / n as f32,
                0.5 + 0.5 * (done + 1) as f32 / n as f32,
            );
            out.push(SpaceBody::from_mesh(
                Arc::new(mesh),
                def.offset,
                body_label(d, def.body),
                &ctx.sub(a, b),
            )?);
            done += 1;
        }
        Ok(out)
    };
    let preserves = make(&s.preserves)?;
    let obstacles = make(&s.obstacles)?;
    Ok((preserves, obstacles))
}

/// Job: convert an outcome and prepare the `gen.outcome_body` feature with its baked body.
///
/// Until GEN-18 stores outcome blobs (`load_outcome`), the caller hands the outcome in
/// ([`CreateOutcomeBody::data`], e.g. the `RunOutcome` result it holds); the study record
/// supplies the header (blob hash, method), the preserve and obstacle bodies and their offsets.
#[derive(Debug)]
pub struct CreateOutcomeBody {
    /// The generative study.
    pub key: ExtKey,
    /// Outcome id within the study.
    pub outcome: u32,
    /// Conversion options. For an additive study the job sets [`ConvertOpts::overhang`] from
    /// the outcome's method (GEN-21); the feature stores the options it used.
    pub opts: ConvertOpts,
    /// Mesh (default) or implicit body.
    pub output: OutcomeBodyKind,
    /// Document state the job reads.
    pub design: DesignSnapshot,
    /// Evaluated state matching `design` (preserve and obstacle geometry).
    pub eval: Arc<Evaluated>,
    /// The outcome's density field.
    pub data: Arc<Outcome>,
    /// Re-convert: the existing `gen.outcome_body` feature whose data and payload the plan
    /// replaces; `None` creates a new feature.
    pub replace: Option<FeatureId>,
}

/// The finished conversion: apply it to the document with [`OutcomeBodyPlan::apply`].
#[derive(Debug)]
pub struct OutcomeBodyPlan {
    /// Undo label.
    pub label: String,
    /// `AddFeature` (new body) or `EditFeature` (re-convert) of the [`OutcomeBodyFeature`].
    pub command: Command,
    /// The body (baked payload, slot 0).
    pub payload: BodyGeom,
    /// Body name ("<study> outcome <id>").
    pub name: String,
    /// The mesher's report (mesh bodies).
    pub mesh_report: Option<MeshReport>,
    /// GEN-21: what the support carve of an additive outcome did (`None` for other studies);
    /// show [`CarveReport::warning`] when it is `Some`.
    pub carve: Option<CarveReport>,
}

impl OutcomeBodyPlan {
    /// The feature the plan adds or writes.
    pub fn feature(&self) -> Option<&OutcomeBodyFeature> {
        match &self.command {
            Command::AddFeature { feature, .. } | Command::EditFeature { feature, .. } => {
                feature.downcast_ref()
            }
            _ => None,
        }
    }

    /// Applies the plan as one undo entry: the feature with its baked body (new), or the edited
    /// feature with its replaced body (re-convert). Returns the feature id.
    ///
    /// # Errors
    /// [`GenError::Command`] if the document refuses it (direct mode, the feature is gone).
    pub fn apply(self, doc: &mut Document) -> Result<FeatureId, GenError> {
        match self.command {
            Command::EditFeature { id, .. } => {
                doc.edit_feature_baked(&self.label, self.command, vec![(0, self.payload)])?;
                Ok(id)
            }
            cmd => {
                let props = BodyProps {
                    name: Some(self.name),
                    ..BodyProps::default()
                };
                let out = doc.add_feature_baked(
                    &self.label,
                    cmd,
                    vec![(0, self.payload)],
                    vec![(0, props)],
                )?;
                match out.created.first() {
                    Some(CreatedId::Feature(id)) => Ok(*id),
                    _ => Err(GenError::Command(amg_doc::CommandError::Invalid(
                        "no feature was created".to_owned(),
                    ))),
                }
            }
        }
    }
}

impl Job for CreateOutcomeBody {
    type Output = OutcomeBodyPlan;
    type Error = GenError;

    fn label(&self) -> Cow<'static, str> {
        Cow::Owned(format!("Create body from outcome {}", self.outcome))
    }

    fn run(self, ctx: &JobCtx) -> Result<OutcomeBodyPlan, GenError> {
        ctx.progress_msg(0.0, "reading the study");
        let d = &self.design;
        let record = d
            .ext(&self.key)
            .ok_or_else(|| GenError::Decode(format!("no study record {:?}", self.key)))?;
        let study = GenStudy::from_record(record)?;
        let header = study
            .outcome(self.outcome)
            .ok_or(GenError::NoOutcome(self.outcome))?;
        if let Some(fid) = self.replace {
            let ok = d
                .timeline()
                .node(fid)
                .is_some_and(|(_, n)| n.feature.downcast_ref::<OutcomeBodyFeature>().is_some());
            if !ok {
                return Err(GenError::Command(amg_doc::CommandError::Invalid(format!(
                    "feature {} is not a generative outcome body",
                    fid.0
                ))));
            }
        }
        let method = study.methods.get(header.method as usize);
        let opts = match method {
            Some(m) => self.opts.clone().for_method(m),
            None => self.opts.clone(),
        };
        opts.validate()?;
        ctx.checkpoint()?;
        let (preserves, obstacles) =
            space_bodies(&study, d, &self.eval, &ctx.sub(0.0, 0.1)).map_err(gen_err)?;
        ctx.progress_msg(0.1, "density to signed distance");
        let mesh_share = match self.output {
            OutcomeBodyKind::Mesh => 0.75,
            OutcomeBodyKind::Implicit => 0.0,
        };
        let (graph, carve) = outcome_sdf_with_report(
            &self.data,
            &preserves,
            &obstacles,
            &opts,
            &ctx.sub(0.1, 1.0 - mesh_share),
        )
        .map_err(gen_err)?;
        let (payload, mesh_report) = match self.output {
            OutcomeBodyKind::Mesh => {
                ctx.progress_msg(1.0 - mesh_share, "meshing");
                let (mesh, report) = outcome_mesh(
                    &graph,
                    &preserves,
                    &opts,
                    None,
                    &ctx.sub(1.0 - mesh_share, 1.0),
                )
                .map_err(gen_err)?;
                (BodyGeom::Mesh(Arc::new(mesh)), Some(report))
            }
            OutcomeBodyKind::Implicit => (BodyGeom::Implicit(Arc::new(graph)), None),
        };
        let build = method.and_then(|m| m.build()).map(|(dir, _)| dir);
        let feature = OutcomeBodyFeature {
            study: self.key.clone(),
            outcome: self.outcome,
            blob_hash: header.blob_hash.clone(),
            opts,
            output: self.output,
            build,
            payload: payload_hash(&payload),
        };
        let name = format!("{} outcome {}", study.name, self.outcome);
        let (label, command) = match self.replace {
            None => (
                format!("Create body from {name}"),
                Command::AddFeature {
                    at: None,
                    feature: FeatureBox::new(feature),
                    context: d.root(),
                    name: Some(name.clone()),
                },
            ),
            Some(id) => (
                format!("Re-convert {name}"),
                Command::EditFeature {
                    id,
                    feature: FeatureBox::new(feature),
                },
            ),
        };
        ctx.progress_msg(1.0, "body ready");
        Ok(OutcomeBodyPlan {
            label,
            command,
            payload,
            name,
            mesh_report,
            carve,
        })
    }
}
