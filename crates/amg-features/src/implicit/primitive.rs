//! `implicit.primitive`: an exact primitive SDF as a new implicit body (IMP-11).
//!
//! Shapes in their local frame (the frame [`PlacementParams`] places):
//! - Sphere, box, cylinder and torus are centred at the local origin; the cylinder axis and
//!   the torus axis are local Z. Box `size` and cylinder `height` are full extents.
//! - Cone: base (radius `base_radius`) at z = 0, top (`top_radius`) at z = `height`.
//! - Capsule: the segment `a`–`b` (local coordinates) swept by a ball of `radius`.
//!
//! Placement: the shape is rotated about the world X, then Y, then Z axis by `rotation` and
//! then moved to `origin`. An identity placement adds no transform node, so the body's graph is
//! the bare primitive.

use amg_core::{Dimension, Point3, Quat, Transform, Vec3};
use amg_doc::{Dependency, Expr, ExprSrc, Feature, FeatureError, FeatureOutput, RecomputeCtx};
use amg_implicit::{GraphBuilder, Node, Primitive, SdfGraph, Similarity};
use serde::{Deserialize, Serialize};

use super::ImplicitFeatureError;
use super::base::emit_created;

fn inline(s: &str) -> Expr {
    Expr::Inline(ExprSrc(s.to_owned()))
}

/// The primitive shape; every value is a length expression.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case", deny_unknown_fields)]
pub enum PrimitiveParams {
    /// Sphere of `radius` (> 0).
    Sphere {
        /// Radius.
        radius: Expr,
    },
    /// Box of `size` (each > 0), centred; edges and corners rounded by `corner_radius`
    /// (`0 ≤ corner_radius ≤ min(size) / 2`).
    Box {
        /// Full extents along local X, Y, Z.
        size: [Expr; 3],
        /// Rounding radius.
        corner_radius: Expr,
    },
    /// Capped cylinder on local Z, centred.
    Cylinder {
        /// Radius (> 0).
        radius: Expr,
        /// Full height (> 0).
        height: Expr,
    },
    /// Segment `a`–`b` swept by a ball.
    Capsule {
        /// First end, local coordinates.
        a: [Expr; 3],
        /// Second end, local coordinates.
        b: [Expr; 3],
        /// Radius (> 0).
        radius: Expr,
    },
    /// Capped cone on local Z from z = 0 to z = `height`.
    Cone {
        /// Radius at z = 0 (≥ 0).
        base_radius: Expr,
        /// Radius at z = `height` (≥ 0; not both zero).
        top_radius: Expr,
        /// Height (> 0).
        height: Expr,
    },
    /// Torus in the local XY plane, centred.
    Torus {
        /// Distance from the centre to the tube centre (≥ 0).
        major: Expr,
        /// Tube radius (> 0).
        minor: Expr,
    },
}

impl PrimitiveParams {
    /// A sphere of `radius` (an expression such as `"10 mm"`).
    pub fn sphere(radius: &str) -> PrimitiveParams {
        PrimitiveParams::Sphere {
            radius: inline(radius),
        }
    }

    /// A sharp-edged box of `size`.
    pub fn cuboid(size: [&str; 3]) -> PrimitiveParams {
        PrimitiveParams::Box {
            size: size.map(inline),
            corner_radius: inline("0 mm"),
        }
    }

    /// A cylinder of `radius` and full `height`.
    pub fn cylinder(radius: &str, height: &str) -> PrimitiveParams {
        PrimitiveParams::Cylinder {
            radius: inline(radius),
            height: inline(height),
        }
    }

    /// A capsule from `a` to `b` of `radius`.
    pub fn capsule(a: [&str; 3], b: [&str; 3], radius: &str) -> PrimitiveParams {
        PrimitiveParams::Capsule {
            a: a.map(inline),
            b: b.map(inline),
            radius: inline(radius),
        }
    }

    /// A cone of `base_radius`, `top_radius` and `height`.
    pub fn cone(base_radius: &str, top_radius: &str, height: &str) -> PrimitiveParams {
        PrimitiveParams::Cone {
            base_radius: inline(base_radius),
            top_radius: inline(top_radius),
            height: inline(height),
        }
    }

    /// A torus of `major` and `minor` radius.
    pub fn torus(major: &str, minor: &str) -> PrimitiveParams {
        PrimitiveParams::Torus {
            major: inline(major),
            minor: inline(minor),
        }
    }

    fn exprs(&self) -> Vec<&Expr> {
        match self {
            PrimitiveParams::Sphere { radius } => vec![radius],
            PrimitiveParams::Box {
                size,
                corner_radius,
            } => size.iter().chain([corner_radius]).collect(),
            PrimitiveParams::Cylinder { radius, height } => vec![radius, height],
            PrimitiveParams::Capsule { a, b, radius } => {
                a.iter().chain(b.iter()).chain([radius]).collect()
            }
            PrimitiveParams::Cone {
                base_radius,
                top_radius,
                height,
            } => vec![base_radius, top_radius, height],
            PrimitiveParams::Torus { major, minor } => vec![major, minor],
        }
    }

    fn exprs_mut(&mut self) -> Vec<&mut Expr> {
        match self {
            PrimitiveParams::Sphere { radius } => vec![radius],
            PrimitiveParams::Box {
                size,
                corner_radius,
            } => size.iter_mut().chain([corner_radius]).collect(),
            PrimitiveParams::Cylinder { radius, height } => vec![radius, height],
            PrimitiveParams::Capsule { a, b, radius } => {
                a.iter_mut().chain(b.iter_mut()).chain([radius]).collect()
            }
            PrimitiveParams::Cone {
                base_radius,
                top_radius,
                height,
            } => vec![base_radius, top_radius, height],
            PrimitiveParams::Torus { major, minor } => vec![major, minor],
        }
    }

    /// The evaluated primitive.
    ///
    /// # Errors
    /// Expression errors; `InvalidValue` naming the field for a value out of its range.
    pub fn evaluate(&self, ctx: &RecomputeCtx<'_>) -> Result<Primitive, FeatureError> {
        let len = |field: &'static str, e: &Expr| -> Result<f64, FeatureError> {
            let v = ctx.eval_length(e)?;
            if v.is_finite() {
                Ok(v)
            } else {
                Err(invalid(field, format!("must be a finite length, got {v}")))
            }
        };
        let positive = |field: &'static str, e: &Expr| -> Result<f64, FeatureError> {
            let v = len(field, e)?;
            if v > 0.0 {
                Ok(v)
            } else {
                Err(invalid(
                    field,
                    format!("must be greater than zero, got {v} mm"),
                ))
            }
        };
        let non_negative = |field: &'static str, e: &Expr| -> Result<f64, FeatureError> {
            let v = len(field, e)?;
            if v >= 0.0 {
                Ok(v)
            } else {
                Err(invalid(field, format!("must not be negative, got {v} mm")))
            }
        };
        let point = |field: &'static str, p: &[Expr; 3]| -> Result<Point3, FeatureError> {
            Ok(Point3::new(
                len(field, &p[0])?,
                len(field, &p[1])?,
                len(field, &p[2])?,
            ))
        };
        Ok(match self {
            PrimitiveParams::Sphere { radius } => Primitive::Sphere {
                r: positive("radius", radius)?,
            },
            PrimitiveParams::Box {
                size,
                corner_radius,
            } => {
                let s = Vec3::new(
                    positive("size_x", &size[0])?,
                    positive("size_y", &size[1])?,
                    positive("size_z", &size[2])?,
                );
                let half = s * 0.5;
                let c = non_negative("corner_radius", corner_radius)?;
                if c > half.min_element() {
                    return Err(invalid(
                        "corner_radius",
                        format!(
                            "must be at most half the smallest size ({} mm), got {c} mm",
                            half.min_element()
                        ),
                    ));
                }
                Primitive::Box { half, corner_r: c }
            }
            PrimitiveParams::Cylinder { radius, height } => Primitive::Cylinder {
                r: positive("radius", radius)?,
                half_h: positive("height", height)? * 0.5,
            },
            PrimitiveParams::Capsule { a, b, radius } => Primitive::Capsule {
                a: point("a", a)?,
                b: point("b", b)?,
                r: positive("radius", radius)?,
            },
            PrimitiveParams::Cone {
                base_radius,
                top_radius,
                height,
            } => {
                let r0 = non_negative("base_radius", base_radius)?;
                let r1 = non_negative("top_radius", top_radius)?;
                if r0 == 0.0 && r1 == 0.0 {
                    return Err(invalid(
                        "top_radius",
                        "base and top radius cannot both be zero",
                    ));
                }
                Primitive::Cone {
                    r0,
                    r1,
                    h: positive("height", height)?,
                }
            }
            PrimitiveParams::Torus { major, minor } => Primitive::Torus {
                major: non_negative("major", major)?,
                minor: positive("minor", minor)?,
            },
        })
    }
}

/// Where the primitive's local frame sits: rotated about world X, then Y, then Z by
/// `rotation`, then moved to `origin`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PlacementParams {
    /// Position of the local origin, mm.
    pub origin: [Expr; 3],
    /// Rotation angles about world X, Y, Z (applied in that order).
    pub rotation: [Expr; 3],
}

impl Default for PlacementParams {
    fn default() -> Self {
        PlacementParams::at(["0 mm", "0 mm", "0 mm"])
    }
}

impl PlacementParams {
    /// At `origin`, not rotated.
    pub fn at(origin: [&str; 3]) -> PlacementParams {
        PlacementParams {
            origin: origin.map(inline),
            rotation: ["0 deg", "0 deg", "0 deg"].map(inline),
        }
    }

    /// The same origin, rotated by `rotation` (angle expressions about X, Y, Z).
    pub fn rotated(mut self, rotation: [&str; 3]) -> PlacementParams {
        self.rotation = rotation.map(inline);
        self
    }

    /// The evaluated rigid placement (local → world).
    ///
    /// # Errors
    /// Expression errors; a non-finite value.
    pub fn evaluate(&self, ctx: &RecomputeCtx<'_>) -> Result<Transform, FeatureError> {
        let mut o = [0.0; 3];
        for (v, e) in o.iter_mut().zip(&self.origin) {
            *v = finite("origin", ctx.eval_length(e)?)?;
        }
        let mut r = [0.0; 3];
        for (v, e) in r.iter_mut().zip(&self.rotation) {
            *v = finite("rotation", ctx.eval_angle(e)?)?;
        }
        Ok(placement(Vec3::from(o), r))
    }
}

/// `translate(origin) · Rz · Ry · Rx`.
fn placement(origin: Vec3, [rx, ry, rz]: [f64; 3]) -> Transform {
    let q = Quat::from_rotation_z(rz) * Quat::from_rotation_y(ry) * Quat::from_rotation_x(rx);
    Transform::from_rotation_translation(q, origin)
}

fn invalid(field: &'static str, msg: impl Into<String>) -> FeatureError {
    FeatureError::InvalidValue {
        field,
        msg: msg.into(),
    }
}

fn finite(field: &'static str, v: f64) -> Result<f64, FeatureError> {
    if v.is_finite() {
        Ok(v)
    } else {
        Err(invalid(field, "must be a finite number"))
    }
}

/// The graph of `prim` placed by `xf` (no transform node for the identity).
///
/// # Errors
/// The graph validation errors of `amg-implicit`.
pub fn primitive_graph(prim: Primitive, xf: &Transform) -> Result<SdfGraph, ImplicitFeatureError> {
    let mut b = GraphBuilder::new();
    let mut root = b.add(Node::Prim(prim))?;
    if *xf != Transform::IDENTITY {
        root = b.add(Node::Xform {
            child: root,
            xf: Similarity {
                rigid: *xf,
                scale: 1.0,
            },
        })?;
    }
    Ok(b.finish(root)?)
}

/// `implicit.primitive`: an exact primitive SDF ([`PrimitiveParams`]) placed by
/// [`PlacementParams`], as a new implicit body (slot 0).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ImplicitPrimitiveFeature {
    /// The shape.
    pub shape: PrimitiveParams,
    /// Its placement.
    #[serde(default)]
    pub placement: PlacementParams,
}

impl ImplicitPrimitiveFeature {
    /// `shape` at the world origin.
    pub fn new(shape: PrimitiveParams) -> ImplicitPrimitiveFeature {
        ImplicitPrimitiveFeature {
            shape,
            placement: PlacementParams::default(),
        }
    }

    /// `shape` placed by `placement`.
    pub fn placed(shape: PrimitiveParams, placement: PlacementParams) -> ImplicitPrimitiveFeature {
        ImplicitPrimitiveFeature { shape, placement }
    }
}

impl Feature for ImplicitPrimitiveFeature {
    fn inputs(&self) -> Vec<Dependency> {
        Vec::new()
    }

    fn exprs(&self) -> Vec<&Expr> {
        let mut v = self.shape.exprs();
        v.extend(&self.placement.origin);
        v.extend(&self.placement.rotation);
        v
    }

    fn exprs_mut(&mut self) -> Vec<(&mut Expr, Dimension)> {
        let mut v: Vec<_> = self
            .shape
            .exprs_mut()
            .into_iter()
            .map(|e| (e, Dimension::LENGTH))
            .collect();
        v.extend(
            self.placement
                .origin
                .iter_mut()
                .map(|e| (e, Dimension::LENGTH)),
        );
        v.extend(
            self.placement
                .rotation
                .iter_mut()
                .map(|e| (e, Dimension::ANGLE)),
        );
        v
    }

    fn compute(&self, ctx: &mut RecomputeCtx<'_>) -> Result<FeatureOutput, FeatureError> {
        let prim = self.shape.evaluate(ctx)?;
        let xf = self.placement.evaluate(ctx)?;
        ctx.check_cancelled()?;
        let graph = primitive_graph(prim, &xf)?;
        let mut out = FeatureOutput::default();
        emit_created(ctx, 0, graph, &mut out);
        Ok(out)
    }
}

amg_doc::register_feature!(ImplicitPrimitiveFeature, "implicit.primitive", version = 1);
