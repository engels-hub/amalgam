//! FRM-01 Done-when 2 (AMGS round trip, hash stability, corruption) and 3 (`from_polygons`
//! rejection proptest), plus the reference cages' shape.

#![allow(clippy::float_cmp, clippy::unwrap_used, reason = "tests")]

mod common;

use std::collections::HashMap;

use amg_core::{Point3, Tolerance};
use amg_subd::{EdgeId, SubdCage, SubdError, SubdOptions, VertId};
use proptest::prelude::*;

const TOL: Tolerance = Tolerance::DEFAULT;

fn encode(c: &SubdCage) -> Vec<u8> {
    let mut b = Vec::new();
    c.write_binary(&mut b).unwrap();
    b
}

fn hex(h: &[u8; 32]) -> String {
    h.iter().map(|b| format!("{b:02x}")).collect()
}

/// C1 with a few non-default tags, so every encoded field is exercised.
fn tagged_c1() -> SubdCage {
    let c = common::c1();
    let e: Vec<EdgeId> = c.edges().skip(40).take(3).collect();
    c.with_edge_sharpness(&e, 1.7)
        .unwrap()
        .with_vertex_sharpness(&[VertId(5)], 0.3)
        .unwrap()
        .with_frozen(&[VertId(7), VertId(9)], true)
        .with_positions(&[(VertId(11), Point3::new(1.0 / 3.0, -0.1, 7.25e-3))])
        .unwrap()
}

#[test]
fn amgs_round_trip_is_bit_exact() {
    for c in [common::c1(), common::c2(), tagged_c1()] {
        let bytes = encode(&c);
        let back = SubdCage::read_binary(bytes.as_slice()).unwrap();
        assert_eq!(back, c);
        assert!(back.same_topology(&c));
        for v in c.vertices() {
            assert_eq!(
                back.position(v).to_array().map(f64::to_bits),
                c.position(v).to_array().map(f64::to_bits)
            );
            assert_eq!(back.is_frozen(v), c.is_frozen(v));
        }
        assert_eq!(encode(&back), bytes);
        assert_eq!(back.content_hash(), c.content_hash());
        assert_eq!(back.id_counters(), c.id_counters());
    }
}

/// The hash is a pure function of the encoding: pinned across runs (and machines), and the
/// same on 1, 4 and 16 threads.
#[test]
fn content_hash_is_stable_across_runs_and_threads() {
    let c = tagged_c1();
    let h = c.content_hash();
    assert_eq!(
        hex(&h),
        "7115720e797556b97805d19f3972cf3910f5fe3c7886d2dc16155b1b9b41bc7a",
        "C1 hash changed: the AMGS encoding or C1 changed (update the pin only if intended)"
    );
    assert_eq!(h, *blake3::hash(&encode(&c)).as_bytes());
    for threads in [1usize, 4, 16] {
        let hashes: Vec<[u8; 32]> = std::thread::scope(|s| {
            let handles: Vec<_> = (0..threads)
                .map(|_| {
                    let c = c.clone();
                    s.spawn(move || c.content_hash())
                })
                .collect();
            handles.into_iter().map(|j| j.join().unwrap()).collect()
        });
        assert!(hashes.iter().all(|x| *x == h), "{threads} threads");
    }
    // A position edit changes the hash; a no-op edit does not.
    let moved = c
        .with_positions(&[(VertId(0), Point3::new(0.0, 0.0, 1e-9))])
        .unwrap();
    assert_ne!(moved.content_hash(), h);
    assert_eq!(c.with_frozen(&[], true).content_hash(), h);
}

#[test]
fn any_corrupted_byte_fails_with_encoding() {
    let c = tagged_c1();
    let bytes = encode(&c);
    for i in 0..bytes.len() {
        for flip in [0x01u8, 0x80] {
            let mut bad = bytes.clone();
            bad[i] ^= flip;
            match SubdCage::read_binary(bad.as_slice()) {
                Err(SubdError::Encoding(_)) => {}
                other => panic!("byte {i} ^ {flip:#x}: expected Encoding, got {other:?}"),
            }
        }
    }
    // Truncation too.
    for n in [0, 4, 8, bytes.len() / 2, bytes.len() - 1] {
        assert!(matches!(
            SubdCage::read_binary(&bytes[..n]),
            Err(SubdError::Encoding(_))
        ));
    }
}

#[test]
fn reference_cages_have_their_stated_shape() {
    let c1 = common::c1();
    assert_eq!(c1.face_count(), 216);
    assert!(c1.is_closed());
    assert_eq!(
        c1.edges().filter(|&e| c1.edge_sharpness(e) > 0.0).count(),
        8
    );
    let c2 = common::c2();
    assert_eq!(c2.face_count(), 2000);
    assert!(c2.is_closed());
    assert_eq!(common::extraordinary_count(&c2), 24);
    let semi: Vec<f32> = c2
        .edges()
        .map(|e| c2.edge_sharpness(e))
        .filter(|&s| s > 0.0)
        .collect();
    assert_eq!(semi.len(), 8);
    assert!(semi.iter().all(|&s| s == 1.5 || s == 2.5));
}

// ---------------------------------------------------------------------------------------------
// FRM-01 Done-when 3: `from_polygons` rejects non-manifold and inconsistently oriented input
// and names the offending element.

/// Open `nx × ny` grid or closed `n × n × n` box (unit size).
fn base_mesh(closed: bool, nx: u32, ny: u32) -> (Vec<Point3>, Vec<Vec<u32>>) {
    if closed {
        let (lat, faces) = common::lattice_box(nx);
        let s = f64::from(nx);
        let p = lat
            .iter()
            .map(|c| {
                Point3::new(
                    f64::from(c[0]) / s,
                    f64::from(c[1]) / s,
                    f64::from(c[2]) / s,
                )
            })
            .collect();
        (p, faces)
    } else {
        let mut p = Vec::new();
        for j in 0..=ny {
            for i in 0..=nx {
                p.push(Point3::new(
                    f64::from(i),
                    f64::from(j),
                    0.1 * f64::from(i * j),
                ));
            }
        }
        let id = |i: u32, j: u32| j * (nx + 1) + i;
        let mut f = Vec::new();
        for j in 0..ny {
            for i in 0..nx {
                f.push(vec![id(i, j), id(i + 1, j), id(i + 1, j + 1), id(i, j + 1)]);
            }
        }
        (p, f)
    }
}

/// Edge numbering of `from_polygons`: unordered pairs in order of first appearance.
fn edge_pairs(faces: &[Vec<u32>]) -> HashMap<u32, (u32, u32)> {
    let mut seen: HashMap<(u32, u32), u32> = HashMap::new();
    let mut out = HashMap::new();
    for f in faces {
        for i in 0..f.len() {
            let (a, b) = (f[i], f[(i + 1) % f.len()]);
            let k = (a.min(b), a.max(b));
            let n = seen.len() as u32;
            let id = *seen.entry(k).or_insert(n);
            out.insert(id, k);
        }
    }
    out
}

fn sides(f: &[u32]) -> Vec<(u32, u32)> {
    (0..f.len())
        .map(|i| {
            let (a, b) = (f[i], f[(i + 1) % f.len()]);
            (a.min(b), a.max(b))
        })
        .collect()
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(512))]

    #[test]
    fn from_polygons_rejects_with_the_offending_element(
        closed in any::<bool>(),
        nx in 2u32..6,
        ny in 2u32..6,
        kind in 0u8..3,
        pick in any::<u32>(),
    ) {
        let (mut p, mut f) = base_mesh(closed, nx, ny);
        prop_assert!(SubdCage::from_polygons(&p, &f, SubdOptions::default(), &TOL).is_ok());
        match kind {
            0 => {
                // Flip one face: the error names one of its edges.
                let k = pick as usize % f.len();
                f[k].reverse();
                let res = SubdCage::from_polygons(&p, &f, SubdOptions::default(), &TOL);
                let Err(SubdError::Orientation(e)) = res else {
                    return Err(TestCaseError::fail(format!("expected Orientation, got {res:?}")));
                };
                let pair = edge_pairs(&f)[&e.0];
                prop_assert!(sides(&f[k]).contains(&pair), "edge {pair:?} is not on the flipped face");
            }
            1 => {
                // A fin on an edge that already has two faces.
                let counts = {
                    let mut m: HashMap<(u32, u32), u32> = HashMap::new();
                    for face in &f {
                        for s in sides(face) {
                            *m.entry(s).or_default() += 1;
                        }
                    }
                    m
                };
                let interior: Vec<(u32, u32)> = f
                    .iter()
                    .flat_map(|face| sides(face))
                    .filter(|s| counts[s] == 2)
                    .collect();
                let (a, b) = interior[pick as usize % interior.len()];
                let mid = (p[a as usize] + p[b as usize]) * 0.5 + Point3::new(0.0, 0.0, 3.0);
                p.push(mid);
                f.push(vec![a, b, (p.len() - 1) as u32]);
                let res = SubdCage::from_polygons(&p, &f, SubdOptions::default(), &TOL);
                let Err(SubdError::NonManifold(v)) = res else {
                    return Err(TestCaseError::fail(format!("expected NonManifold, got {res:?}")));
                };
                prop_assert!(v == VertId(a) || v == VertId(b), "{v:?} is not on the fin edge");
            }
            _ => {
                // Bowtie: a second copy touching the first at one corner vertex only.
                let n = p.len() as u32;
                let (shared, other_corner, offset) = if closed {
                    // Box corner (1,1,1) is lattice (nx,nx,nx); the copy's (0,0,0) lands on it.
                    let (lat, _) = common::lattice_box(nx);
                    let hi = lat.iter().position(|c| *c == [nx, nx, nx]).unwrap() as u32;
                    let lo = lat.iter().position(|c| *c == [0, 0, 0]).unwrap() as u32;
                    (hi, lo, p[hi as usize] - p[lo as usize])
                } else {
                    let hi = ny * (nx + 1) + nx;
                    (hi, 0, p[hi as usize] - p[0])
                };
                let orig = p.clone();
                let mut remap = vec![0u32; n as usize];
                for (v, q) in orig.iter().enumerate() {
                    remap[v] = if v as u32 == other_corner {
                        shared
                    } else {
                        p.push(*q + offset);
                        (p.len() - 1) as u32
                    };
                }
                let copy_faces: Vec<Vec<u32>> = f
                    .iter()
                    .map(|face| face.iter().map(|&v| remap[v as usize]).collect())
                    .collect();
                f.extend(copy_faces);
                let res = SubdCage::from_polygons(&p, &f, SubdOptions::default(), &TOL);
                let Err(SubdError::NonManifold(v)) = res else {
                    return Err(TestCaseError::fail(format!("expected NonManifold, got {res:?}")));
                };
                prop_assert_eq!(v, VertId(shared));
            }
        }
    }
}
