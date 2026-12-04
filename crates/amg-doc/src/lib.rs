//! Document model: design tree, timeline, parameters, persistent naming, undo/redo and the `.amg` format.
//!
//! Spec: S01. Lane: E.
//!
//! State is split (ADR-014):
//! - [`Design`] — authored state, persistent collections, snapshotted as [`DesignSnapshot`].
//! - [`Evaluated`] — recompute output (geometry, health), never undone.
//!
//! DOC-01 provides ids, the authored model, the evaluated skeleton, provisional naming types
//! and the [`stub`] placeholders for geometry types of other lanes. DOC-02 adds the [`Feature`]
//! trait, the [`registry`] (`register_feature!`) and the [`Timeline`].

#![warn(missing_docs)]

pub mod assembly;
pub mod cache;
pub mod command;
pub mod config;
pub mod direct;
pub mod document;
pub mod eval;
pub mod event;
pub mod expr;
pub mod feature;
pub mod history;
pub mod id;
pub mod io;
pub mod joints;
pub mod materials;
pub mod model;
pub mod naming;
pub mod param;
mod pcoll;
pub mod positions;
pub mod recompute;
pub mod recovery;
pub mod registry;
pub mod stub;
#[cfg(any(test, feature = "test-features"))]
pub mod testing;
pub mod timeline;

pub use assembly::{BodyInstance, OccPath, Placements, Removed};
pub use cache::{CacheStats, GeomCache};
pub use command::{Command, CommandError, CommandOutcome, CreatedId, apply_command};
pub use config::{Config, ConfigTable};
pub use direct::{
    BASE_FEATURE_KIND, BakedTransaction, BaseBody, BaseFeature, DirectBake, DirectError,
};
pub use document::{
    DEFAULT_CACHE_BUDGET, Document, RecomputeError, RecomputeJob, RecomputeStatus, RecomputeSummary,
};
pub use eval::{
    BodyGeom, CacheKey, ConstructionGeom, Diagnostic, ErrorCause, EvalBody, Evaluated, Health,
    NodeEval,
};
pub use event::DocEvent;
pub use expr::{Dim, ExprError};
pub use feature::{
    BodyChange, BodyChangeKind, ComputeMode, ContextBodies, Dependency, Feature, FeatureBox,
    FeatureDataError, FeatureError, FeatureMeta, FeatureOutput, MigrationError, RecomputeCtx,
    UnknownFeature,
};
pub use history::{DEFAULT_UNDO_DEPTH, GroupToken, History, Transaction, UndoEntry, UndoStack};
pub use id::{
    BodyId, BodyRef, ComponentId, ConfigId, ConstructionId, ExtKey, FeatureId, GroupId, JointId,
    OccurrenceId, ParamId, Revision, SketchId,
};
pub use io::{
    BodyCodec, FORMAT_VERSION, FormatError, LoadedDocument, SaveOptions, load, load_job, save,
    save_job,
};
pub use materials::{
    FaceAppearances, FaceOverrideProblem, FaceSelector, MassMaterial, assign_appearance,
    assign_face_appearance, assign_material, assign_material_by_id, assign_material_in,
    clear_face_appearances, remove_unused_materials, resolve_face_appearances, update_from_library,
};
pub use model::{
    BakedBody, BlobRef, BodyProps, Component, Design, DesignMeta, DesignMode, DesignSnapshot,
    ExtRecord, ID_LIMIT, ModelError, Occurrence, UnitPrefs,
};
pub use naming::{
    BodyNaming, EntityRef, GeomClass, GeomFingerprint, MAX_NAME_DEPTH, MatchQuality,
    NAMING_VERSION, NameSeg, NameSource, NamingBuilder, NamingError, NamingView, OperandNaming,
    OriginItem, ProfileFp, ResolutionRecord, ResolveError, ResolveWarning, Resolved, Role,
    SetPolicy, SplitOrder, TopoKind, TopoName, TopoRef, WidenCause, resolve, topo_ref_at,
};
pub use param::{Expr, ExprSrc, Param, ParamError, ParamKind, ParamTable, UnitSpec};
pub use positions::{
    CAPTURE_POSITION_KIND, CapturePositionFeature, PendingPositions, PositionTable,
};
pub use recompute::{ENGINE_FORMAT_VERSION, RecomputeResult, engine_salt, recompute};
pub use recovery::{
    Recovered, RecoveryCandidate, RecoveryConfig, RecoverySession, find_recoverable, recover,
    recover_with_report,
};
pub use registry::{
    ExtRegistration, FeatureRegistration, FeatureRegistry, RegistryError, ext_registration,
    ext_registrations, registry, try_registry,
};
pub use timeline::{FeatureNode, Group, Timeline};

/// Not public API: paths used by `register_feature!`.
#[doc(hidden)]
pub mod __private {
    pub use inventory;
    pub use serde_json;
}
