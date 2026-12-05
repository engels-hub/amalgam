//! SCR-09: a perforated plate as one evaluated body, for the 10 k-face selector budget and the
//! selector determinism tests. `n × n` round through holes alternate between radius
//! [`R_BIG`] and [`R_SMALL`]; the plate has `n² + 6` faces (`n = 100`: 10 006).

#![allow(dead_code, clippy::unwrap_used, reason = "shared test helper")]

use std::sync::Arc;

use amg_brep::geom::{Curve2d, Loop2, PlanarProfile, ProfileEdge2, Tag};
use amg_brep::{BrepKernel, JobCtx, PrismExtent, PrismOpts};
use amg_core::{Plane, Point2, Tolerance, Vec3};
use amg_doc::{
    BodyGeom, BodyId, BodyNaming, ComponentId, EvalBody, Evaluated, FeatureId, Revision,
};

/// Hole pitch, mm.
pub const PITCH: f64 = 4.0;
/// Radius of holes with an even `i + j`, mm.
pub const R_BIG: f64 = 1.2;
/// Radius of holes with an odd `i + j`, mm.
pub const R_SMALL: f64 = 0.8;
/// Slab thickness, mm.
pub const THICKNESS: f64 = 10.0;

fn edge(curve: Curve2d, tag: u64) -> ProfileEdge2 {
    ProfileEdge2 {
        curve,
        tag: Tag(tag),
    }
}

/// The plate: `[0, n·PITCH]²` × `[0, THICKNESS]` with `n × n` holes.
pub fn plate(k: &dyn BrepKernel, n: u32) -> amg_brep::Shape {
    let side = PITCH * f64::from(n);
    let corners =
        [(0.0, 0.0), (side, 0.0), (side, side), (0.0, side)].map(|(x, y)| Point2::new(x, y));
    let outer = Loop2 {
        edges: (0..4)
            .map(|i| {
                edge(
                    Curve2d::Line {
                        a: corners[i],
                        b: corners[(i + 1) % 4],
                    },
                    i as u64,
                )
            })
            .collect(),
    };
    let holes = (0..n)
        .flat_map(|i| (0..n).map(move |j| (i, j)))
        .map(|(i, j)| Loop2 {
            edges: vec![edge(
                Curve2d::Circle {
                    center: Point2::new(PITCH * (f64::from(i) + 0.5), PITCH * (f64::from(j) + 0.5)),
                    radius: if (i + j) % 2 == 0 { R_BIG } else { R_SMALL },
                },
                u64::from(4 + i * n + j),
            )],
        })
        .collect();
    let profile = PlanarProfile {
        plane: Plane::XY,
        outer,
        holes,
    };
    let face = k
        .make_planar_faces(&[profile], &Tolerance::DEFAULT)
        .unwrap()
        .remove(0)
        .face;
    k.prism(
        &face,
        &PrismExtent::Vector(Vec3::new(0.0, 0.0, THICKNESS)),
        &PrismOpts {
            taper: 0.0,
            merge_coplanar: false,
        },
        &JobCtx::detached(),
    )
    .unwrap()
    .shape
}

/// The body id of [`evaluated`]'s only body.
pub const BODY: BodyId = BodyId {
    origin: FeatureId(1),
    slot: 0,
};

/// An evaluated state at revision 1 holding `shape` as body [`BODY`], named like an import.
pub fn evaluated(shape: &amg_brep::Shape) -> Evaluated {
    let mut eval = Evaluated::new(Revision(1));
    eval.set_body(
        BODY,
        Arc::new(EvalBody {
            component: ComponentId(1),
            geom: BodyGeom::Solid(amg_doc::stub::Shape::from_brep(shape.clone())),
            naming: Some(Arc::new(
                BodyNaming::for_import(FeatureId(1), shape).unwrap(),
            )),
        }),
    );
    eval
}
