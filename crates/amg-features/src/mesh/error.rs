//! [`MeshFeatureError`].

use amg_doc::FeatureError;
use amg_mesh::FaceGroupId;

/// Why a mesh feature failed.
#[derive(Debug, thiserror::Error)]
#[non_exhaustive]
pub enum MeshFeatureError {
    /// A mesh library call failed.
    #[error(transparent)]
    Mesh(#[from] amg_mesh::MeshError),
    /// Signed distance field failure (from `amg_implicit`).
    #[error("signed distance field: {0}")]
    Sdf(String),
    /// B-rep conversion failure (from `amg_brep`).
    #[error("B-rep conversion: {0}")]
    Brep(String),
    /// The input body is not a mesh.
    #[error("input body is not a mesh")]
    NotAMesh,
    /// A referenced face group has neither its id nor a matching fingerprint any more.
    #[error("referenced face group {0:?} no longer resolves")]
    UnresolvedGroup(FaceGroupId),
    /// A combine operand is an implicit body: booleans with an implicit body stay implicit
    /// (QUESTIONS #63), so a mesh combine never meshes it. The payload names the operand.
    #[error(
        "{0} is an implicit body: a combine with an implicit body stays implicit, use Implicit Combine (S08 IMP-08)"
    )]
    ImplicitOperand(String),
    /// An option is out of range (MESH-13 conversion options).
    #[error("invalid option: {0}")]
    InvalidOption(String),
    /// Edges with more than two triangles, or two triangles running the same way (MESH-13).
    #[error(
        "the mesh has {0} non-manifold or inconsistently oriented edge(s); run Repair on the mesh first"
    )]
    NonManifold(usize),
    /// The mesh cannot be converted (MESH-13): empty, non-finite, or unusable triangles.
    #[error("the mesh cannot be converted: {0}")]
    NotConvertible(String),
}

impl amg_core::Diagnostic for MeshFeatureError {
    fn is_cancelled(&self) -> bool {
        matches!(self, MeshFeatureError::Mesh(e) if amg_core::Diagnostic::is_cancelled(e))
    }
}

impl From<MeshFeatureError> for FeatureError {
    fn from(e: MeshFeatureError) -> FeatureError {
        match e {
            MeshFeatureError::Mesh(m) if amg_core::Diagnostic::is_cancelled(&m) => {
                FeatureError::Cancelled
            }
            MeshFeatureError::NotAMesh => FeatureError::InvalidValue {
                field: "body",
                msg: e.to_string(),
            },
            MeshFeatureError::UnresolvedGroup(_) => FeatureError::InvalidValue {
                field: "groups",
                msg: e.to_string(),
            },
            MeshFeatureError::ImplicitOperand(_) => FeatureError::InvalidValue {
                field: "tools",
                msg: e.to_string(),
            },
            MeshFeatureError::InvalidOption(_) => FeatureError::InvalidValue {
                field: "opts",
                msg: e.to_string(),
            },
            MeshFeatureError::NonManifold(_) | MeshFeatureError::NotConvertible(_) => {
                FeatureError::InvalidValue {
                    field: "body",
                    msg: e.to_string(),
                }
            }
            other => FeatureError::Kernel(other.to_string()),
        }
    }
}
