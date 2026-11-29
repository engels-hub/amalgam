//! Protected regions of `mesh.remesh` and `mesh.reduce` (MESH-33).
//!
//! [`ProtectParams`] is a plain (`Expr`-free) parameter block: a toggle, picked face groups,
//! blocker bodies and the auto-protect check box. The protected faces are the union of the
//! picked groups' faces, the faces whose centroid lies inside a blocker body (mesh bodies as
//! they are, solid bodies tessellated) and, with auto-protect, the faces of the regions
//! MESH-12 / MESH-24 detect as planes or cylinders ([`amg_mesh::auto_protect_faces`]). The
//! kernels keep those faces and their border vertices bit-identical.

use std::sync::Arc;

use amg_doc::{BodyGeom, BodyId, Dependency, FeatureError, FeatureOutput, RecomputeCtx};
use amg_mesh::{AutoProtectOpts, IndexedMesh, auto_protect_faces, faces_inside, or_flags};
use serde::{Deserialize, Serialize};

use super::base::{group_faces, warning, with_job};
use super::{MeshEntityRef, MeshFeatureError};

/// Protected regions of a remesh or reduce. The default protects nothing; a feature saved
/// without this block loads with the default and computes as before.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct ProtectParams {
    /// The "Protect regions" toggle; off, the rest is kept but ignored.
    pub enabled: bool,
    /// Face groups to keep as they are.
    pub regions: Vec<MeshEntityRef>,
    /// Bodies (mesh or solid) whose inside is kept: faces with a centroid inside any of them.
    pub blockers: Vec<BodyId>,
    /// "Auto-protect flat and cylindrical": keep the regions detected as planes or cylinders.
    pub auto_planar_cylindrical: bool,
}

impl ProtectParams {
    /// True for the default (nothing set): such a block is not written to files.
    pub fn is_default(&self) -> bool {
        *self == ProtectParams::default()
    }

    /// The toggle is on and something is to be protected.
    pub fn is_active(&self) -> bool {
        self.enabled
            && (!self.regions.is_empty()
                || !self.blockers.is_empty()
                || self.auto_planar_cylindrical)
    }

    /// The blocker bodies the feature reads (only while the toggle is on).
    pub(super) fn inputs(&self) -> impl Iterator<Item = Dependency> + '_ {
        self.blockers
            .iter()
            .filter(|_| self.enabled)
            .map(|&b| Dependency::Body(b))
    }

    /// A blocker must not be the body itself nor be listed twice.
    pub(super) fn validate(&self, body: BodyId) -> Result<(), FeatureError> {
        if !self.enabled {
            return Ok(());
        }
        if self.blockers.contains(&body) {
            return Err(FeatureError::InvalidValue {
                field: "params.protect.blockers",
                msg: "the body itself cannot be a blocker".to_owned(),
            });
        }
        let mut seen = std::collections::BTreeSet::new();
        if !self.blockers.iter().all(|b| seen.insert(*b)) {
            return Err(FeatureError::InvalidValue {
                field: "params.protect.blockers",
                msg: "a blocker body is listed twice".to_owned(),
            });
        }
        Ok(())
    }

    /// The protected faces of `mesh` (one flag per face), `None` when nothing is protected.
    /// Runs in the feature's job (cancellable); warns when every face ends up protected.
    pub(super) fn faces(
        &self,
        ctx: &RecomputeCtx<'_>,
        mesh: &IndexedMesh,
        out: &mut FeatureOutput,
    ) -> Result<Option<Vec<bool>>, FeatureError> {
        if !self.is_active() {
            return Ok(None);
        }
        let nf = mesh.tris.len();
        let mut flags: Option<Vec<bool>> = None;
        if !self.regions.is_empty() {
            let mut v = vec![false; nf];
            for f in group_faces(ctx, mesh, &self.regions, out)? {
                v[f.0 as usize] = true;
            }
            flags = Some(v);
        }
        if !self.blockers.is_empty() {
            let mut solids = Vec::with_capacity(self.blockers.len());
            for (k, id) in self.blockers.iter().enumerate() {
                ctx.check_cancelled()?;
                let m = match ctx.body(*id)? {
                    BodyGeom::Mesh(m) => Arc::clone(m),
                    BodyGeom::Solid(shape) => {
                        ctx.progress(0.0, "tessellate blocker body");
                        Arc::new(super::combine::tessellate_solid(ctx, shape)?)
                    }
                    _ => {
                        return Err(FeatureError::InvalidValue {
                            field: "params.protect.blockers",
                            msg: format!("blocker {} is neither a mesh nor a solid", k + 1),
                        });
                    }
                };
                solids.push(m);
            }
            ctx.progress(0.0, "find faces inside the blocker bodies");
            let inside = with_job(ctx, |job| faces_inside(mesh, &solids, job))
                .map_err(MeshFeatureError::from)?;
            flags = or_flags(flags, Some(inside)).map_err(MeshFeatureError::from)?;
        }
        if self.auto_planar_cylindrical {
            ctx.progress(0.0, "detect flat and cylindrical regions");
            let auto = with_job(ctx, |job| {
                auto_protect_faces(mesh, &AutoProtectOpts::default(), job)
            })
            .map_err(MeshFeatureError::from)?;
            flags = or_flags(flags, Some(auto)).map_err(MeshFeatureError::from)?;
        }
        if let Some(f) = &flags
            && nf > 0
            && f.iter().all(|&x| x)
        {
            out.warnings.push(warning(
                "every face is protected, so the body is left as it is".to_owned(),
            ));
        }
        Ok(flags)
    }
}
