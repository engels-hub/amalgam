//! Element size field (note §4.3). FEM-02: global size only; FEM-14 adds per-patch,
//! curvature and small-feature refinement through a background grid.

use amg_core::{Aabb3, Point3};

use super::{MeshSettings, SizeMode, SurfaceInput};
use crate::FemError;

/// Evaluated element size, mm.
#[derive(Clone, Debug, PartialEq)]
pub struct SizeField {
    global: f64,
    min: f64,
    growth: f64,
    bbox: Aabb3,
}

impl SizeField {
    /// The size field of `input` under `s`: the global size is `percent` % of the largest
    /// bounding-box side of all bodies ([`SizeMode::ModelBased`], Fusion's slider) or the
    /// absolute size; the smallest size is `min_size_ratio` times it.
    ///
    /// # Errors
    /// [`FemError::InvalidInput`] for an empty input, non-finite positions or a size that is
    /// not positive and finite.
    pub fn build(input: &SurfaceInput, s: &MeshSettings) -> Result<SizeField, FemError> {
        let pts = input
            .bodies
            .iter()
            .flat_map(|b| b.positions.iter().copied());
        let mut bbox: Option<Aabb3> = None;
        for p in pts {
            if !p.is_finite() {
                return Err(FemError::InvalidInput(
                    "surface has a non-finite position".to_owned(),
                ));
            }
            match &mut bbox {
                Some(b) => b.include_point(p),
                None => bbox = Some(Aabb3::new(p, p)),
            }
        }
        let Some(bbox) = bbox.filter(|_| input.triangle_count() > 0) else {
            return Err(FemError::InvalidInput("no surface to mesh".to_owned()));
        };
        let side = bbox.size().max_element();
        let global = match s.size {
            SizeMode::ModelBased { percent } => {
                if !(percent > 0.0 && percent <= 100.0) {
                    return Err(FemError::InvalidInput(format!(
                        "model-based size {percent} % is outside (0, 100]"
                    )));
                }
                side * percent / 100.0
            }
            SizeMode::Absolute { mm } => mm,
        };
        if !(global.is_finite() && global > 0.0) {
            return Err(FemError::InvalidInput(format!(
                "element size {global} mm is not positive"
            )));
        }
        let ratio = if s.min_size_ratio > 0.0 && s.min_size_ratio <= 1.0 {
            s.min_size_ratio
        } else {
            0.2
        };
        Ok(SizeField {
            global,
            min: global * ratio,
            growth: if s.growth > 1.0 { s.growth } else { 1.5 },
            bbox,
        })
    }

    /// A uniform field of size `h` (tests, benches).
    ///
    /// # Panics
    /// If `h` is not positive and finite.
    pub fn uniform(h: f64) -> SizeField {
        assert!(h.is_finite() && h > 0.0, "size must be positive");
        SizeField {
            global: h,
            min: 0.2 * h,
            growth: 1.5,
            bbox: Aabb3::new(Point3::ZERO, Point3::ZERO),
        }
    }

    /// Target element size at `p`, mm (FEM-02: the global size everywhere).
    pub fn at(&self, _p: Point3) -> f64 {
        self.global
    }

    /// Global (average) element size, mm.
    pub fn global(&self) -> f64 {
        self.global
    }

    /// Smallest element size, mm.
    pub fn min_size(&self) -> f64 {
        self.min
    }

    /// Size ratio of adjacent elements.
    pub fn growth(&self) -> f64 {
        self.growth
    }

    /// Bounding box of the input the field was built for.
    pub fn bbox(&self) -> Aabb3 {
        self.bbox
    }
}

#[cfg(test)]
mod tests {
    use std::collections::BTreeMap;

    use super::*;
    use crate::mesh::SurfaceBody;
    use crate::{BodyIx, PatchId};

    fn input(size: [f64; 3]) -> SurfaceInput {
        SurfaceInput {
            bodies: vec![SurfaceBody {
                body: BodyIx(0),
                positions: vec![Point3::ZERO, Point3::from_array(size), Point3::X],
                tris: vec![[0, 1, 2]],
                patch: vec![PatchId(0)],
                patch_info: BTreeMap::new(),
            }],
        }
    }

    #[test]
    fn model_based_size_is_ten_percent_of_the_largest_side() {
        let f = SizeField::build(&input([100.0, 40.0, 20.0]), &MeshSettings::default()).unwrap();
        assert!((f.global() - 10.0).abs() < 1e-12);
        assert!((f.min_size() - 2.0).abs() < 1e-12);
        assert!((f.at(Point3::ONE) - 10.0).abs() < 1e-12);
        assert!((f.growth() - 1.5).abs() < 1e-12);
    }

    #[test]
    fn absolute_and_invalid_sizes() {
        let s = MeshSettings {
            size: SizeMode::Absolute { mm: 3.0 },
            ..MeshSettings::default()
        };
        assert!((SizeField::build(&input([1.0; 3]), &s).unwrap().global() - 3.0).abs() < 1e-12);
        for size in [
            SizeMode::Absolute { mm: 0.0 },
            SizeMode::Absolute { mm: f64::NAN },
            SizeMode::ModelBased { percent: 0.0 },
            SizeMode::ModelBased { percent: 101.0 },
        ] {
            let s = MeshSettings {
                size,
                ..MeshSettings::default()
            };
            assert!(SizeField::build(&input([1.0; 3]), &s).is_err());
        }
        assert!(SizeField::build(&SurfaceInput::default(), &MeshSettings::default()).is_err());
    }
}
