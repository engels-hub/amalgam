//! Subdivision options, with OpenSubdiv `Sdc::Options` semantics.

/// How boundary vertices are interpolated (OpenSubdiv `VtxBoundaryInterpolation`).
///
/// Boundary edges are always infinitely sharp. With [`BoundaryInterp::EdgeAndCorner`] a
/// boundary vertex with a single face (a plane form's corner) is an infinitely sharp corner
/// too; with [`BoundaryInterp::EdgeOnly`] it is a smooth crease vertex.
#[derive(Copy, Clone, Debug, PartialEq, Eq, Default, serde::Serialize, serde::Deserialize)]
pub enum BoundaryInterp {
    /// `VTX_BOUNDARY_EDGE_ONLY`.
    EdgeOnly,
    /// `VTX_BOUNDARY_EDGE_AND_CORNER` (default).
    #[default]
    EdgeAndCorner,
}

/// How semi-sharp crease values decay per level (OpenSubdiv `CreasingMethod`).
#[derive(Copy, Clone, Debug, PartialEq, Eq, Default, serde::Serialize, serde::Deserialize)]
pub enum CreaseMethod {
    /// `CREASE_UNIFORM` (default): sharpness drops by 1 per level.
    #[default]
    Uniform,
    /// `CREASE_CHAIKIN`: a child edge's sharpness blends ¾ of its own with ¼ of the average
    /// of the other semi-sharp edges at its end vertex, then drops by 1.
    Chaikin,
}

/// Edge-point rule next to triangles (OpenSubdiv `TriangleSubdivision`).
#[derive(Copy, Clone, Debug, PartialEq, Eq, Default, serde::Serialize, serde::Deserialize)]
pub enum TriangleRule {
    /// `TRI_SUB_CATMARK` (default): plain Catmull–Clark.
    #[default]
    Catmark,
    /// `TRI_SUB_SMOOTH`: the modified edge weights for triangles (smoother shape).
    Smooth,
}

/// Options fixed per cage (OpenSubdiv `Sdc::Options`).
#[derive(Copy, Clone, Debug, PartialEq, Eq, Default, serde::Serialize, serde::Deserialize)]
pub struct SubdOptions {
    /// Boundary vertex interpolation.
    pub boundary: BoundaryInterp,
    /// Semi-sharp crease decay.
    pub crease: CreaseMethod,
    /// Triangle rule.
    pub triangles: TriangleRule,
}
