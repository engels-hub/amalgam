//! Form features (S09, lane C): subdivision-surface bodies in the timeline.
//!
//! A Form body is `BodyGeom::Form(Arc<SubdMesh>)` in `amg-doc` (S01). One `form.create` node
//! per form holds the authored cage, like Fusion's "Form1"; every edit inside the form is one
//! `EditFeature` that swaps the cage, so undo is per edit (note §5). `form.convert` turns a
//! Form body into a mesh (FRM-16) or a NURBS B-rep (FRM-06).
//!
//! - [`FormFeature`] (`form.create`): the authored cage, base64 `AMGS` in `design.json`.
//! - [`FormConvertFeature`] (`form.convert`) with [`ConvertTarget`]: `Mesh` at a chordal
//!   tolerance through [`mesh_for_export`]; `Brep` through `amg_subd::convert::to_brep`, faces
//!   named `FormFace#<face tag>` ([`FORM_FACE_ROLE`]) so references into the B-rep survive
//!   form edits elsewhere.
//! - The generic dialog of `form.convert` (Solid > Modify > Convert Form, FRM-17).
//! - [`mesh_for_export`]: a Form body as a watertight mesh, cached by (cage hash, tolerance),
//!   for `form.convert`, S12 export and S16 build items.
//! - [`input_form`] and [`FormFeatureError`]: what the Form features share.
//!
//! Form bodies are referenced at body level only (S01 §Persistent naming); their converted
//! B-rep carries names per cage face. The feature types
//! are plain serde structs registered with `register_feature!`; call [`link`] from a binary or
//! test so the registrations are linked in.

mod base;
mod convert;
mod create;
mod dialog;
mod export;
#[cfg(test)]
mod tests;

pub use base::{FormFeatureError, input_form};
pub use convert::{ConvertTarget, DEFAULT_CHORD_TOL, FORM_FACE_ROLE, FormConvertFeature};
pub use create::FormFeature;
pub use export::{FORM_MESH_CACHE_BUDGET, mesh_for_export};

/// Forces the registrations of this module to be linked (registry `link()` convention).
pub fn link() {}
