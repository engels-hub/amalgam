//! Assembly features and command builders (S06, lane E).
//!
//! ASM-09 lands the first part: moving bodies between components.
//!
//! - [`BodiesToComponentsFeature`] (`assembly.bodies_to_components` v1) is the timeline node
//!   that re-homes bodies. Each [`BodyMove`] stores the rigid (or mirrored) transform from the
//!   body's old component space to the new one, captured when the command was built, so the
//!   body keeps its world placement at that moment and afterwards moves with its new
//!   component. Moving an occurrence later therefore recomputes nothing (S06 §1).
//! - [`components_from_bodies`] and [`move_bodies`] build the commands of one transaction
//!   ("Create Components from Bodies", "Move to Component").
//!
//!
//! ASM-03 adds joints:
//!
//! - [`JointOrigin`] ([`OriginAt`], [`Align`]): a frame on geometry, resolved by
//!   [`origin_frame`] inside a recompute (component space, never positions) and by
//!   [`origin_frame_in`] / [`keypoints`] for tools (world space).
//! - [`JointFeature`] (`assembly.joint` v1): two origins, a [`JointKind`] and limits; its
//!   output is an [`AsmItem::Joint`](amg_doc::joints::AsmItem) in `FeatureOutput::assembly`.
//!   It lists only the inner targets of its origins as inputs, so moving an occurrence does
//!   not re-run it.
//! - [`JointOriginFeature`] (`assembly.joint_origin` v1): a joint origin as construction
//!   geometry (`ConstructionGeom::Frame`).
//!
//! ASM-05 adds as-built joints and rigid groups:
//!
//! - [`AsBuiltJointFeature`] (`assembly.as_built_joint` v1): a joint between two components
//!   in their current positions; one origin, the other side's frame captured, so creating it
//!   moves nothing. Built by [`as_built_joint`].
//! - [`RigidGroupFeature`] (`assembly.rigid_group` v1): occurrences that keep their captured
//!   relative transforms (one rigid cluster in the solver). Built by [`rigid_group`].
//!
//! ASM-06 adds motion:
//!
//! - [`MotionLinkFeature`] (`assembly.motion_link` v1): ties two joint values by a ratio
//!   (gears, rack and pinion, screws). Built by [`motion_link`].
//! - [`motion`]: motion studies (`assembly.motion_study` extension records) and the jobs that
//!   play them and drive joints.
//!
//! Call [`link`] from a binary or test so the registrations are linked in.

mod asbuilt;
mod bodies;
mod joint;
mod link;
pub mod motion;
mod origin;

pub use amg_doc::joints::{JointAxis, JointKind, ValueSel};
pub use asbuilt::{
    AS_BUILT_JOINT_KIND, AsBuiltJointFeature, RIGID_GROUP_KIND, RigidGroupFeature, as_built_joint,
    rigid_group,
};
pub use bodies::{
    AsmPrepError, BODIES_TO_COMPONENTS_KIND, BodiesToComponentsFeature, BodyMove,
    components_from_bodies, move_bodies,
};
pub use joint::{JOINT_KIND, JOINT_ORIGIN_KIND, JointFeature, JointOriginFeature, LimitSpec};
pub use link::{MOTION_LINK_KIND, MotionLinkFeature, motion_link};
pub use origin::{
    Align, AxisPos, Frame, JointOrigin, OriginAt, keypoints, origin_frame, origin_frame_in,
};

/// Forces this module's feature registrations to be linked (registry `link()` convention).
pub fn link() {}
