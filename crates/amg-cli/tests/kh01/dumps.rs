//! The KH-01 test dumps: one failing call per `KernelOp` variant, recorded by a
//! `RecordingKernel` (19 dumps). The calls are those of `amg-brep/tests/capture.rs`
//! (`fail_every_op`), which keeps them private; the fault injector is its `common/fault.rs`.

#[path = "../../../amg-brep/tests/common/fault.rs"]
mod fault;

use std::path::{Path, PathBuf};
use std::sync::Arc;

use amg_brep::capture::{CaptureConfig, FailureRecorder, RecordingKernel};
use amg_brep::geom::{
    Curve2d, Curve3, CurveSeg, FaceBounds, Loop2, PlanarProfile, ProfileEdge2, Surface, Tag,
};
use amg_brep::{
    BoolOp, BoolOpts, BrepKernel, Dir3, EdgeId, JobCtx, KernelConfig, Line3, OcctKernel, Plane,
    Point2, Point3, PrismExtent, PrismOpts, Shape, TessQuality, Tolerance, Validate, Vec3,
};
use fault::FaultKernel;

const TOL: Tolerance = Tolerance::DEFAULT;

pub fn occt() -> OcctKernel {
    OcctKernel::new(KernelConfig {
        validate: Validate::Always,
        ..KernelConfig::default()
    })
}

fn faulty() -> FaultKernel<OcctKernel> {
    FaultKernel {
        inner: occt(),
        abort: false,
        exact_boolean_fails: false,
        fillet_fault: None,
    }
}

fn ctx() -> JobCtx {
    JobCtx::detached()
}

fn at(x: f64, y: f64, z: f64) -> Plane {
    Plane {
        origin: Point3::new(x, y, z),
        ..Plane::XY
    }
}

fn block(k: &dyn BrepKernel, x: f64, size: f64) -> Shape {
    k.make_box(&at(x, 0.0, 0.0), Vec3::splat(size))
        .unwrap()
        .shape
}

fn square(k: &dyn BrepKernel, x0: f64, z: f64, s: f64) -> Shape {
    let pts = [
        Point3::new(x0, 0.0, z),
        Point3::new(x0 + s, 0.0, z),
        Point3::new(x0 + s, s, z),
        Point3::new(x0, s, z),
    ];
    k.make_planar_polygon(&pts, &[], &TOL).unwrap()
}

fn line(a: Point2, b: Point2) -> ProfileEdge2 {
    ProfileEdge2 {
        curve: Curve2d::Line { a, b },
        tag: Tag(1),
    }
}

fn bad_plane() -> Plane {
    // Both axes are unit vectors, so no debug assertion fires, but x is parallel to the
    // normal: the kernel's plane check rejects it.
    Plane {
        x: Dir3::Z,
        ..Plane::XY
    }
}

/// Makes one failing call per `KernelOp` variant through `k` (19 calls), returning the
/// variant names in call order. Every call must fail.
fn fail_every_op(k: &dyn BrepKernel) -> Vec<&'static str> {
    let base = occt();
    let solid = block(&base, 0.0, 10.0);
    let other = block(&base, 5.0, 10.0);
    let face = square(&base, 0.0, 20.0, 5.0);
    let frame = Plane::XY;
    let mut ops = Vec::new();
    let mut expect_err = |name: &'static str, failed: bool| {
        assert!(failed, "{name} did not fail");
        ops.push(name);
    };
    // An open loop (the last edge stops short).
    let open = PlanarProfile {
        plane: frame,
        outer: Loop2 {
            edges: vec![
                line(Point2::new(0.0, 0.0), Point2::new(4.0, 0.0)),
                line(Point2::new(4.0, 0.0), Point2::new(4.0, 4.0)),
                line(Point2::new(4.0, 4.0), Point2::new(0.0, 3.0)),
            ],
        },
        holes: Vec::new(),
    };
    expect_err(
        "make_planar_faces",
        k.make_planar_faces(&[open], &TOL).is_err(),
    );
    let skew = [
        Point3::ZERO,
        Point3::new(1.0, 0.0, 0.0),
        Point3::new(1.0, 1.0, 0.5),
        Point3::new(0.0, 1.0, 0.0),
    ];
    expect_err(
        "make_planar_polygon",
        k.make_planar_polygon(&skew, &[], &TOL).is_err(),
    );
    expect_err(
        "make_face",
        k.make_face(&Surface::Plane(frame), &FaceBounds::Natural, 1e-6)
            .is_err(),
    );
    let seg = |x0: f64, x1: f64| CurveSeg {
        curve: Curve3::Line {
            origin: Point3::ZERO,
            dir: Dir3::new_unchecked(Vec3::X),
        },
        t0: x0,
        t1: x1,
        tag: Tag(2),
    };
    expect_err(
        "make_wire",
        k.make_wire(&[seg(0.0, 1.0), seg(1.5, 2.0)], &TOL).is_err(),
    );
    expect_err(
        "make_box",
        k.make_box(&frame, Vec3::new(0.0, 1.0, 1.0)).is_err(),
    );
    expect_err(
        "make_cylinder",
        k.make_cylinder(&frame, -1.0, 2.0, std::f64::consts::TAU)
            .is_err(),
    );
    expect_err(
        "make_cone",
        k.make_cone(&frame, 2.0, 2.0, 3.0, std::f64::consts::TAU)
            .is_err(),
    );
    expect_err("make_sphere", k.make_sphere(&frame, 0.0).is_err());
    expect_err(
        "make_torus",
        k.make_torus(&frame, 1.0, 2.0, std::f64::consts::TAU)
            .is_err(),
    );
    expect_err(
        "prism",
        k.prism(
            &face,
            &PrismExtent::Vector(Vec3::ZERO),
            &PrismOpts {
                taper: 0.0,
                merge_coplanar: false,
            },
            &ctx(),
        )
        .is_err(),
    );
    // A full turn of a square crossing its axis: the result intersects itself.
    let crossing = square(&base, -2.0, 0.0, 4.0);
    let axis = Line3 {
        point: Point3::ZERO,
        dir: Dir3::new_unchecked(Vec3::Y),
    };
    expect_err(
        "revol",
        k.revol(&crossing, &axis, std::f64::consts::TAU, &ctx())
            .is_err(),
    );
    expect_err("mirrored", k.mirrored(&solid, &frame).is_err());
    // A fuse of a solid and a face: BOPAlgo_AlertBOPNotAllowed.
    expect_err(
        "boolean",
        k.boolean(
            BoolOp::Fuse,
            std::slice::from_ref(&solid),
            std::slice::from_ref(&face),
            &BoolOpts::default(),
            &ctx(),
        )
        .is_err(),
    );
    expect_err(
        "split",
        k.split(
            &[],
            std::slice::from_ref(&other),
            &BoolOpts::default(),
            &ctx(),
        )
        .is_err(),
    );
    expect_err("section", k.section(&solid, &other, &ctx()).is_err());
    expect_err(
        "interference",
        k.interference(&face, &solid, &ctx()).is_err(),
    );
    expect_err(
        "plane_section",
        k.plane_section(&solid, &bad_plane()).is_err(),
    );
    expect_err(
        "project_edges",
        k.project_edges(&solid, &[EdgeId(0), EdgeId(5), EdgeId(11)], &bad_plane())
            .is_err(),
    );
    let bad_quality = TessQuality {
        linear: -1.0,
        ..TessQuality::display()
    };
    expect_err(
        "tessellate",
        k.tessellate(&solid, &bad_quality, &ctx()).is_err(),
    );
    ops
}

/// Records the 19 failures into `dir` and returns the dump directories, sorted by name.
pub fn record_every_op(dir: &Path) -> Vec<PathBuf> {
    let recorder = Arc::new(FailureRecorder::new(CaptureConfig::in_dir(dir)).unwrap());
    let k = RecordingKernel::new(faulty(), recorder).with_tolerance(TOL);
    let ops = fail_every_op(&k);
    let dumps = k.recorder().dumps().unwrap();
    assert_eq!(dumps.len(), ops.len(), "{dumps:?}");
    dumps
}
