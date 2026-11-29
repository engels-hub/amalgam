//! MESH-33 tests: protected regions for Remesh and Reduce.

#![allow(clippy::unwrap_used, clippy::float_cmp)]

mod protect_common;

use amg_core::Point3;
use amg_jobs::{CancelToken, JobCtx};
use amg_mesh::{
    AutoProtectOpts, DecimateOpts, DecimateTarget, EdgeLength, IndexedMesh, MeshError, RemeshOpts,
    Sizing, auto_protect_faces, decimate, faces_inside, or_flags, remesh,
};
use protect_common::{
    THICK, box_mesh, merge, missing_faces, plate, plate_shape, sphere, watertight,
};
use std::sync::Arc;

fn job() -> JobCtx {
    JobCtx::detached()
}

fn reduce(m: &IndexedMesh, ratio: f64, protected: Option<Vec<bool>>) -> IndexedMesh {
    reduce_opts(m, ratio, protected, DecimateOpts::default())
}

fn reduce_opts(
    m: &IndexedMesh,
    ratio: f64,
    protected: Option<Vec<bool>>,
    base: DecimateOpts,
) -> IndexedMesh {
    let (out, rep) = decimate(
        m,
        &DecimateOpts {
            target: DecimateTarget::Ratio(ratio),
            protected_faces: protected,
            ..base
        },
        &job(),
    )
    .unwrap();
    assert_eq!(rep.faces_after, out.face_count());
    out.validate().unwrap();
    out
}

fn remesh_with(m: &IndexedMesh, protected: Option<Vec<bool>>) -> IndexedMesh {
    let out = remesh(
        m,
        &RemeshOpts {
            sizing: Sizing::Uniform(EdgeLength::Absolute(2.5)),
            iterations: 3,
            protected_faces: protected,
            ..RemeshOpts::default()
        },
        &job(),
    )
    .unwrap();
    out.validate().unwrap();
    out
}

/// Done-when 1 and 3: a CAD-style tessellated plate with four holes reduced to 20 %.
#[test]
fn auto_protect_keeps_plate_planar_and_holes_round() {
    let input = plate(24, 1, 1, true);
    assert!(watertight(&input));
    let base = plate_shape(&input, 96);
    assert!(
        base.plane_dev <= 1e-12 && base.radius_dev <= 1e-12,
        "{base:?}"
    );

    let t = std::time::Instant::now();
    let auto = auto_protect_faces(&input, &AutoProtectOpts::default(), &job()).unwrap();
    let auto_s = t.elapsed().as_secs_f64();
    assert!(
        auto.iter().all(|&x| x),
        "every plate face is planar or cylindrical"
    );

    // Without feature edges nothing else holds the hole rims (with the default 45 degree
    // feature edges QEM already refuses to collapse across them and stops early).
    let free = DecimateOpts {
        feature_angle: None,
        ..DecimateOpts::default()
    };
    let with = reduce_opts(&input, 0.2, Some(auto.clone()), free.clone());
    let without = reduce_opts(&input, 0.2, None, free);
    let (sw, so) = (plate_shape(&with, 96), plate_shape(&without, 96));
    let default = reduce(&input, 0.2, None);
    eprintln!(
        "plate {} faces, auto-protect {auto_s:.3} s; with: {} faces {sw:?}; without: {} faces          {so:?}; default opts without: {} faces {:?}",
        input.face_count(),
        with.face_count(),
        without.face_count(),
        default.face_count(),
        plate_shape(&default, 96),
    );
    assert!(sw.plane_dev <= 1e-9, "planar with auto-protect: {sw:?}");
    assert!(sw.radius_dev <= 1e-3, "round with auto-protect: {sw:?}");
    assert_eq!(missing_faces(&input, &auto, &with), 0);
    assert!(watertight(&with) && watertight(&without));
    assert!(
        so.plane_dev > 1e-9 || so.radius_dev > 1e-3,
        "without auto-protect the plate is changed: {so:?}"
    );
}

/// Auto-protect next to a freeform part: the plate stays bit-identical, the sphere is reduced.
#[test]
fn auto_protect_reduces_the_freeform_rest() {
    let plate = plate(12, 4, 3, false);
    let input = merge(&plate, &sphere(6));
    let t = std::time::Instant::now();
    let auto = auto_protect_faces(&input, &AutoProtectOpts::default(), &job()).unwrap();
    let auto_s = t.elapsed().as_secs_f64();
    let np = plate.face_count();
    assert!(
        auto[..np].iter().all(|&x| x),
        "every plate face is planar or cylindrical"
    );
    assert!(auto[np..].iter().all(|&x| !x), "the sphere is neither");
    let t = std::time::Instant::now();
    let with = reduce(&input, 0.2, Some(auto.clone()));
    let red_s = t.elapsed().as_secs_f64();
    let sw = plate_shape(&with, 48);
    eprintln!(
        "plate + sphere {} faces (plate {np}): auto-protect {auto_s:.2} s, reduce {red_s:.2} s          -> {} faces, plate {sw:?}",
        input.face_count(),
        with.face_count()
    );
    assert_eq!(missing_faces(&input, &auto, &with), 0);
    assert_eq!(sw.faces, np);
    assert!(sw.plane_dev <= 1e-9 && sw.radius_dev <= 1e-3);
    assert!(
        with.face_count() <= input.face_count() / 4,
        "the sphere was reduced"
    );
    assert!(watertight(&with));
}

/// Done-when 2 and 3: triangles inside a blocker box are bit-identical after Reduce and
/// Remesh.
#[test]
fn blocker_box_keeps_inside_triangles() {
    let input = plate(12, 4, 3, false);
    let blocker = Arc::new(box_mesh(
        Point3::new(-31.0, -31.0, -1.0),
        Point3::new(-9.0, 1.0, THICK + 1.0),
    ));
    let inside = faces_inside(&input, &[blocker], &job()).unwrap();
    let n_in = inside.iter().filter(|&&x| x).count();
    assert!(n_in > 500 && n_in < input.face_count() / 2, "{n_in}");

    let red = reduce(&input, 0.2, Some(inside.clone()));
    assert_eq!(missing_faces(&input, &inside, &red), 0);
    assert!(red.face_count() < input.face_count() * 7 / 10);
    assert!(watertight(&red));

    let rem = remesh_with(&input, Some(inside.clone()));
    assert_eq!(missing_faces(&input, &inside, &rem), 0);
    assert_ne!(rem.face_count(), input.face_count());
    assert!(watertight(&rem));
    // Unprotected, the box region does change.
    let free = remesh_with(&input, None);
    assert!(missing_faces(&input, &inside, &free) > n_in / 2);
    let free = reduce(&input, 0.2, None);
    assert!(missing_faces(&input, &inside, &free) > n_in / 2);
    eprintln!(
        "blocker: {n_in} of {} faces inside; reduce -> {}, remesh -> {}",
        input.face_count(),
        red.face_count(),
        rem.face_count()
    );
}

/// No flags, or all flags false, give the unprotected result bit for bit.
#[test]
fn empty_protection_changes_nothing() {
    let input = plate(6, 2, 1, false);
    let none = reduce(&input, 0.3, None);
    let empty = reduce(&input, 0.3, Some(vec![false; input.face_count()]));
    assert_eq!(none, empty);
    let none = remesh_with(&input, None);
    let empty = remesh_with(&input, Some(vec![false; input.face_count()]));
    assert_eq!(none, empty);
}

#[test]
fn wrong_flag_count_is_an_invalid_option() {
    let input = plate(6, 2, 1, false);
    let bad = Some(vec![true; 3]);
    let e = decimate(
        &input,
        &DecimateOpts {
            protected_faces: bad.clone(),
            ..DecimateOpts::default()
        },
        &job(),
    )
    .unwrap_err();
    assert!(matches!(
        e,
        MeshError::InvalidOption {
            name: "protected_faces",
            ..
        }
    ));
    let e = remesh(
        &input,
        &RemeshOpts {
            protected_faces: bad,
            ..RemeshOpts::default()
        },
        &job(),
    )
    .unwrap_err();
    assert!(matches!(
        e,
        MeshError::InvalidOption {
            name: "protected_faces",
            ..
        }
    ));
    assert!(or_flags(Some(vec![true]), Some(vec![false, true])).is_err());
    assert_eq!(
        or_flags(Some(vec![true, false]), Some(vec![false, false])).unwrap(),
        Some(vec![true, false])
    );
    assert_eq!(or_flags(None, None).unwrap(), None);
}

#[test]
fn helpers_honour_cancel() {
    let input = plate(6, 2, 1, false);
    let token = CancelToken::new();
    token.cancel();
    let ctx = JobCtx::with_token(token);
    assert!(matches!(
        auto_protect_faces(&input, &AutoProtectOpts::default(), &ctx),
        Err(MeshError::Cancelled)
    ));
    let b = Arc::new(box_mesh(Point3::splat(-50.0), Point3::splat(50.0)));
    assert!(matches!(
        faces_inside(&input, &[b], &ctx),
        Err(MeshError::Cancelled)
    ));
}
