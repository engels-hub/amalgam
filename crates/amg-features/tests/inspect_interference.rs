//! INS-04: interference between placed mesh and solid bodies (S05 §5).
//!
//! - Done-when 1: two 10 mm cubes overlapping by 2 mm share 200 ± 1e-6 mm³ (mesh path with the
//!   `manifold` feature, solid path with `occt`, also under a common rigid placement).
//! - Done-when 2/3: face-touching cubes are `Touching` (omitted unless include-coincident);
//!   disjoint cubes are omitted.
//! - Done-when 4: a seeded 20-body random scene (boxes and geodesic spheres, rotated, with
//!   touching and nested pairs) matches the brute-force pair list: every triangle pair
//!   (O(n·m)), containment by the exact winding number, and the shared volume of the convex
//!   bodies by clipping one with the other's face planes.
//!
//! Mesh-only tests run everywhere; volumes need `--features manifold`, solids `--features occt`.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::cast_precision_loss,
    missing_docs,
    reason = "test code"
)]

use std::f64::consts::TAU;
use std::sync::Arc;

use amg_core::{Point3, Quat, Transform, Vec3};
use amg_features::inspect::interfere::{
    Contact, InterferenceBody, InterferenceOpts, InterferencePair, interference,
    interference_report,
};
use amg_features::inspect::measure::prims::tri_tri;
use amg_jobs::JobCtx;
use amg_mesh::corpus::bench::geodesic_sphere;
use amg_mesh::{IndexedMesh, MeshBody, MeshSpatial};

// ---------------------------------------------------------------- helpers

fn p(x: f64, y: f64, z: f64) -> Point3 {
    Point3::new(x, y, z)
}

/// Axis-aligned box mesh from `min` to `max`, outward counter-clockwise.
fn cuboid(min: Point3, max: Point3) -> IndexedMesh {
    let c = |i: usize| {
        p(
            if i & 1 == 0 { min.x } else { max.x },
            if i & 2 == 0 { min.y } else { max.y },
            if i & 4 == 0 { min.z } else { max.z },
        )
    };
    let tris = vec![
        [0, 2, 1],
        [1, 2, 3],
        [4, 5, 6],
        [5, 7, 6],
        [0, 1, 4],
        [1, 5, 4],
        [2, 6, 3],
        [3, 6, 7],
        [0, 4, 2],
        [2, 4, 6],
        [1, 3, 5],
        [3, 7, 5],
    ];
    IndexedMesh::new((0..8).map(c).collect(), tris).unwrap()
}

fn body(m: IndexedMesh) -> MeshBody {
    MeshBody::from_arc(Arc::new(m))
}

fn cube10(at: Point3) -> MeshBody {
    body(cuboid(at, at + Vec3::splat(10.0)))
}

/// A placement that keeps no axis aligned.
fn skew() -> Transform {
    Transform::from_rotation_translation(
        Quat::from_axis_angle(Vec3::new(1.0, -2.0, 3.0).normalize(), 1.1),
        Vec3::new(-30.0, 14.0, 9.0),
    )
}

fn with_coincident() -> InterferenceOpts {
    InterferenceOpts {
        include_coincident: true,
        ..InterferenceOpts::default()
    }
}

fn ctx() -> JobCtx {
    JobCtx::detached()
}

/// SplitMix64.
struct Rng(u64);
impl Rng {
    fn next_u64(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        z ^ (z >> 31)
    }
    fn unit(&mut self) -> f64 {
        (self.next_u64() >> 11) as f64 / (1u64 << 53) as f64
    }
    fn range(&mut self, lo: f64, hi: f64) -> f64 {
        lo + (hi - lo) * self.unit()
    }
    fn rotation(&mut self) -> Quat {
        let axis = Vec3::new(
            self.range(-1.0, 1.0),
            self.range(-1.0, 1.0),
            self.range(-1.0, 1.0),
        )
        .normalize();
        Quat::from_axis_angle(axis, self.range(0.0, TAU))
    }
}

// ---------------------------------------------------------------- Done-when 2 and 3

/// Face-, edge- and corner-touching cubes are `Touching` with include-coincident and omitted
/// without it; disjoint cubes are always omitted. With and without the volume, under a common
/// skewed placement too.
#[test]
fn touching_and_disjoint_cubes() {
    let touching = [p(10.0, 0.0, 0.0), p(10.0, 10.0, 0.0), p(10.0, 10.0, 10.0)];
    for t in [Transform::IDENTITY, skew()] {
        for compute_volume in [true, false] {
            for at in touching {
                let bodies = [
                    InterferenceBody::Mesh(cube10(Point3::ZERO), t),
                    InterferenceBody::Mesh(cube10(at), t),
                ];
                let on = InterferenceOpts {
                    compute_volume,
                    ..with_coincident()
                };
                let r = interference(&bodies, &on, &ctx()).unwrap();
                assert_eq!(r.len(), 1, "{at} {r:?}");
                assert_eq!((r[0].a, r[0].b), (0, 1));
                assert_eq!(r[0].contact, Contact::Touching, "{at}");
                let off = InterferenceOpts {
                    compute_volume,
                    ..InterferenceOpts::default()
                };
                assert!(interference(&bodies, &off, &ctx()).unwrap().is_empty());
            }
            for at in [
                p(10.001, 0.0, 0.0),
                p(30.0, 30.0, 30.0),
                p(10.0, 10.0, 10.5),
            ] {
                let bodies = [
                    InterferenceBody::Mesh(cube10(Point3::ZERO), t),
                    InterferenceBody::Mesh(cube10(at), t),
                ];
                let on = InterferenceOpts {
                    compute_volume,
                    ..with_coincident()
                };
                assert!(
                    interference(&bodies, &on, &ctx()).unwrap().is_empty(),
                    "{at}"
                );
            }
        }
    }
}

// ---------------------------------------------------------------- Done-when 1 (mesh)

/// Two 10 mm cubes overlapping by 2 mm: 2·10·10 = 200 ± 1e-6 mm³, aligned and under a skewed
/// common placement, and with the second cube placed by its own transform.
#[cfg(feature = "manifold")]
#[test]
fn mesh_cubes_overlapping_by_2_mm_share_200_mm3() {
    let cases = [
        (
            Transform::IDENTITY,
            cube10(p(8.0, 0.0, 0.0)),
            Transform::IDENTITY,
        ),
        (skew(), cube10(p(8.0, 0.0, 0.0)), skew()),
        (
            skew(),
            cube10(Point3::ZERO),
            skew() * Transform::from_translation(Vec3::new(8.0, 0.0, 0.0)),
        ),
    ];
    for (ta, b, tb) in cases {
        let bodies = [
            InterferenceBody::Mesh(cube10(Point3::ZERO), ta),
            InterferenceBody::Mesh(b, tb),
        ];
        let r = interference(&bodies, &InterferenceOpts::default(), &ctx()).unwrap();
        assert_eq!(r.len(), 1);
        let v = r[0].contact.volume().expect("volume");
        assert!((v - 200.0).abs() <= 1e-6, "volume {v}");
        println!("mesh overlap volume error {:e}", (v - 200.0).abs());
        assert!(matches!(
            r[0].contact,
            Contact::Interfering {
                exactness: amg_features::inspect::measure::Exactness::Exact,
                ..
            }
        ));
        let region = r[0].region.as_ref().expect("region");
        assert!((region.signed_volume() - v).abs() < 1e-9);
        assert!(r[0].no_volume.is_none());
    }
}

/// Goldens of the shared-volume regions (the geometry the dialog highlights and "Create
/// bodies" reproduces): the 2 mm cube overlap, and a sphere cap cut by a rotated box.
#[cfg(feature = "manifold")]
#[test]
fn golden_interference_regions() {
    use amg_testkit::{TriSoup, assert_golden};
    let cases = [
        (
            "interference_cubes_2mm",
            [
                InterferenceBody::Mesh(cube10(Point3::ZERO), Transform::IDENTITY),
                InterferenceBody::Mesh(cube10(p(8.0, 0.0, 0.0)), Transform::IDENTITY),
            ],
        ),
        (
            "interference_sphere_box_cap",
            [
                InterferenceBody::Mesh(
                    MeshBody::from_arc(Arc::new(geodesic_sphere(12, 10.0, None))),
                    Transform::IDENTITY,
                ),
                InterferenceBody::Mesh(
                    cube10(Point3::ZERO),
                    Transform::from_translation(Vec3::new(5.0, -4.0, -6.0))
                        * Transform::from_rotation_z(0.3),
                ),
            ],
        ),
    ];
    for (case, bodies) in cases {
        let r = interference(&bodies, &InterferenceOpts::default(), &ctx()).unwrap();
        assert_eq!(r.len(), 1, "{case}");
        let m = r[0].region.as_ref().expect("region");
        assert!((m.signed_volume() - r[0].contact.volume().unwrap()).abs() < 1e-9);
        assert_golden!(
            "inspect",
            case,
            TriSoup {
                positions: &m.positions,
                triangles: &m.tris,
            }
        );
    }
}

/// Without the Manifold backend the pair is still found, with the reason for the missing
/// volume.
#[cfg(not(feature = "manifold"))]
#[test]
fn mesh_overlap_without_manifold_has_no_volume() {
    let bodies = [
        InterferenceBody::Mesh(cube10(Point3::ZERO), Transform::IDENTITY),
        InterferenceBody::Mesh(cube10(p(8.0, 0.0, 0.0)), Transform::IDENTITY),
    ];
    let r = interference(&bodies, &InterferenceOpts::default(), &ctx()).unwrap();
    assert_eq!(r.len(), 1);
    assert!(r[0].contact.is_interfering());
    assert_eq!(r[0].contact.volume(), None);
    assert!(r[0].no_volume.as_deref().unwrap().contains("Manifold"));
}

// ---------------------------------------------------------------- Done-when 4

/// A convex polygon soup and the shared volume of convex bodies by plane clipping.
mod oracle {
    use super::*;

    type Poly = Vec<Point3>;

    fn clip(polys: Vec<Poly>, n: Vec3, d: f64) -> Vec<Poly> {
        let mut out = Vec::new();
        let mut cap: Vec<Point3> = Vec::new();
        for poly in polys {
            let mut kept = Vec::new();
            for i in 0..poly.len() {
                let (a, b) = (poly[i], poly[(i + 1) % poly.len()]);
                let (da, db) = (n.dot(a) - d, n.dot(b) - d);
                if da <= 0.0 {
                    kept.push(a);
                }
                if (da < 0.0 && db > 0.0) || (da > 0.0 && db < 0.0) {
                    let x = a + (b - a) * (da / (da - db));
                    kept.push(x);
                    cap.push(x);
                }
                if da == 0.0 {
                    cap.push(a);
                }
            }
            if kept.len() >= 3 {
                out.push(kept);
            }
        }
        if cap.len() >= 3 {
            let c = cap.iter().fold(Vec3::ZERO, |s, q| s + *q) / cap.len() as f64;
            let u = (cap.iter().map(|q| *q - c).fold(Vec3::ZERO, |best, v| {
                if v.length() > best.length() { v } else { best }
            }))
            .normalize_or_zero();
            if u != Vec3::ZERO {
                let w = n.cross(u);
                let mut pts: Vec<(f64, Point3)> = cap
                    .iter()
                    .map(|q| ((*q - c).dot(w).atan2((*q - c).dot(u)), *q))
                    .collect();
                pts.sort_by(|x, y| x.0.total_cmp(&y.0));
                out.push(pts.into_iter().map(|x| x.1).collect());
            }
        }
        out
    }

    fn volume(polys: &[Poly]) -> f64 {
        let o = polys
            .first()
            .and_then(|q| q.first())
            .copied()
            .unwrap_or(Point3::ZERO);
        let mut v = 0.0;
        for poly in polys {
            for i in 1..poly.len().saturating_sub(1) {
                v += (poly[0] - o).dot((poly[i] - o).cross(poly[i + 1] - o));
            }
        }
        v / 6.0
    }

    /// The shared volume of convex `a` and `b` (world triangles, outward).
    pub fn convex_common_volume(a: &[[Point3; 3]], b: &[[Point3; 3]]) -> f64 {
        let mut polys: Vec<Poly> = a.iter().map(|t| t.to_vec()).collect();
        // One clip per face plane: a second clip by a plane the cap already lies in would add
        // that cap again (a box face is two coplanar triangles).
        let mut planes: Vec<(Vec3, f64)> = Vec::new();
        for t in b {
            let n = (t[1] - t[0]).cross(t[2] - t[0]).normalize();
            let d = n.dot(t[0]);
            if planes
                .iter()
                .any(|(m, e)| m.dot(n) > 1.0 - 1e-12 && (e - d).abs() < 1e-9)
            {
                continue;
            }
            planes.push((n, d));
            polys = clip(polys, n, d);
            if polys.is_empty() {
                return 0.0;
            }
        }
        volume(&polys).max(0.0)
    }
}

struct Placed {
    mesh: IndexedMesh,
    to_world: Transform,
}

impl Placed {
    fn world(&self) -> Vec<[Point3; 3]> {
        self.mesh
            .tris
            .iter()
            .map(|t| {
                t.map(|v| {
                    self.to_world
                        .transform_point3(self.mesh.positions[v as usize])
                })
            })
            .collect()
    }
}

/// What the brute force finds for one pair.
#[derive(Debug, PartialEq)]
enum Brute {
    None,
    Touching,
    Interfering(f64),
}

fn brute(a: &Placed, b: &Placed, tol: f64, touch: f64) -> Brute {
    let (wa, wb) = (a.world(), b.world());
    let contact = wa
        .iter()
        .any(|s| wb.iter().any(|t| tri_tri(s, t).dist_sq <= tol * tol));
    if !contact {
        // Containment: a vertex of one inside the other (exact winding number).
        for (inner, outer) in [(a, b), (b, a)] {
            let spatial = MeshSpatial::build(
                Arc::new(outer.mesh.clone()),
                &amg_mesh::BvhOpts::default(),
                &ctx(),
            )
            .unwrap();
            let v = inner.to_world.transform_point3(inner.mesh.positions[0]);
            let q = outer.to_world.inverse().transform_point3(v);
            if spatial.winding_number_exact(q) > 0.5 {
                let vol = (inner.mesh.signed_volume() * inner.to_world.matrix3.determinant()).abs();
                return Brute::Interfering(vol);
            }
        }
        return Brute::None;
    }
    let v = oracle::convex_common_volume(&wa, &wb);
    if v > touch {
        Brute::Interfering(v)
    } else {
        Brute::Touching
    }
}

/// The 20-body scene: random boxes and spheres, plus a face-touching box pair, an edge
/// touching pair and a sphere nested in a box.
fn scene(seed: u64) -> Vec<Placed> {
    let mut rng = Rng(seed);
    let mut out = Vec::new();
    for i in 0..16 {
        let to_world = Transform::from_rotation_translation(
            rng.rotation(),
            Vec3::new(
                rng.range(0.0, 40.0),
                rng.range(0.0, 40.0),
                rng.range(0.0, 40.0),
            ),
        );
        let mesh = if i % 2 == 0 {
            let s = Vec3::new(
                rng.range(3.0, 12.0),
                rng.range(3.0, 12.0),
                rng.range(3.0, 12.0),
            );
            cuboid(-s * 0.5, s * 0.5)
        } else {
            let k = 2 + (rng.next_u64() % 3) as u32;
            geodesic_sphere(k, rng.range(2.0, 7.0), None)
        };
        out.push(Placed { mesh, to_world });
    }
    // Face-touching neighbour of body 0 (a box) under the same rotation.
    let r0 = out[0].to_world;
    let size0 = {
        let b = amg_core::Aabb3::from_points(out[0].mesh.positions.iter().copied());
        b.max - b.min
    };
    out.push(Placed {
        mesh: cuboid(-size0 * 0.5, size0 * 0.5),
        to_world: r0 * Transform::from_translation(Vec3::new(size0.x, 0.0, 0.0)),
    });
    // Edge-touching neighbour of body 2 (a box).
    let r2 = out[2].to_world;
    let size2 = {
        let b = amg_core::Aabb3::from_points(out[2].mesh.positions.iter().copied());
        b.max - b.min
    };
    out.push(Placed {
        mesh: cuboid(-size2 * 0.5, size2 * 0.5),
        to_world: r2 * Transform::from_translation(Vec3::new(size2.x, size2.y, 0.0)),
    });
    // A big box with a sphere nested inside it.
    let big = Transform::from_rotation_translation(rng.rotation(), Vec3::new(60.0, 60.0, 60.0));
    out.push(Placed {
        mesh: cuboid(Point3::splat(-8.0), Point3::splat(8.0)),
        to_world: big,
    });
    out.push(Placed {
        mesh: geodesic_sphere(3, 3.0, None),
        to_world: big * Transform::from_translation(Vec3::new(1.0, -2.0, 0.5)),
    });
    out
}

fn as_bodies(scene: &[Placed]) -> Vec<InterferenceBody> {
    scene
        .iter()
        .map(|s| InterferenceBody::Mesh(body(s.mesh.clone()), s.to_world))
        .collect()
}

/// Done-when 4: the pair list of seeded 20-body scenes equals the brute force (pairs, kinds,
/// and with Manifold the volumes within 1e-6 relative).
#[test]
fn random_scenes_match_the_brute_force_pair_list() {
    let opts = with_coincident();
    let mut seen = [0usize; 3];
    for seed in [1_u64, 2, 3, 20_261_203] {
        let scene = scene(seed);
        assert_eq!(scene.len(), 20);
        let got = interference(&as_bodies(&scene), &opts, &ctx()).unwrap();
        let mut want: Vec<(usize, usize, Brute)> = Vec::new();
        for i in 0..scene.len() {
            for j in i + 1..scene.len() {
                let b = brute(&scene[i], &scene[j], opts.tolerance, opts.touch_volume);
                if b != Brute::None {
                    want.push((i, j, b));
                }
            }
        }
        let pairs = |v: &[InterferencePair]| v.iter().map(|q| (q.a, q.b)).collect::<Vec<_>>();
        assert_eq!(
            pairs(&got),
            want.iter().map(|w| (w.0, w.1)).collect::<Vec<_>>(),
            "seed {seed}"
        );
        for (g, (i, j, w)) in got.iter().zip(&want) {
            match (w, &g.contact) {
                (Brute::Touching, Contact::Touching) => seen[0] += 1,
                (Brute::Interfering(v), Contact::Interfering { volume, .. }) => {
                    seen[1] += 1;
                    if cfg!(feature = "manifold") {
                        let got = volume.expect("volume").get();
                        assert!(
                            (got - v).abs() <= 1e-6 * v.max(1.0),
                            "seed {seed} pair ({i}, {j}): {got} vs {v}"
                        );
                    }
                }
                other => panic!("seed {seed} pair ({i}, {j}): {other:?}"),
            }
        }
        seen[2] += scene.len() * (scene.len() - 1) / 2 - got.len();
        // Without include-coincident only the interfering pairs remain.
        let strict =
            interference(&as_bodies(&scene), &InterferenceOpts::default(), &ctx()).unwrap();
        assert_eq!(
            pairs(&strict),
            got.iter()
                .filter(|g| g.contact.is_interfering())
                .map(|g| (g.a, g.b))
                .collect::<Vec<_>>()
        );
    }
    println!(
        "touching {}, interfering {}, disjoint {}",
        seen[0], seen[1], seen[2]
    );
    assert!(seen[0] >= 8 && seen[1] >= 8, "{seen:?}");
}

/// The result does not depend on the thread count.
#[test]
fn results_are_identical_on_1_and_8_threads() {
    let bodies = as_bodies(&scene(5));
    let run = |threads: usize| {
        rayon::ThreadPoolBuilder::new()
            .num_threads(threads)
            .build()
            .unwrap()
            .install(|| interference_report(&bodies, &with_coincident(), &ctx()).unwrap())
    };
    let one = run(1);
    let many = run(8);
    assert_eq!(one, many);
    let again = run(8);
    assert_eq!(many, again);
}

// ---------------------------------------------------------------- solids (OCCT)

#[cfg(feature = "occt")]
mod solid {
    use std::sync::OnceLock;

    use amg_brep::{BrepKernel, KernelConfig, OcctKernel, Shape};
    use amg_core::Plane;
    use amg_features::inspect::measure::Exactness;

    use super::*;

    fn kernel() -> &'static OcctKernel {
        static K: OnceLock<OcctKernel> = OnceLock::new();
        K.get_or_init(|| OcctKernel::new(KernelConfig::default()))
    }

    fn solid_box(size: f64) -> Shape {
        kernel()
            .make_box(&Plane::XY, Vec3::splat(size))
            .unwrap()
            .shape
    }

    fn at(t: Transform, v: Vec3) -> Transform {
        t * Transform::from_translation(v)
    }

    /// Done-when 1 on solids: 200 ± 1e-6 mm³, exact, also skewed.
    #[test]
    fn solid_cubes_overlapping_by_2_mm_share_200_mm3() {
        let b = solid_box(10.0);
        for t in [Transform::IDENTITY, skew()] {
            let bodies = [
                InterferenceBody::Brep(b.clone(), t),
                InterferenceBody::Brep(b.clone(), at(t, Vec3::new(8.0, 0.0, 0.0))),
            ];
            let r = interference(&bodies, &InterferenceOpts::default(), &ctx()).unwrap();
            assert_eq!(r.len(), 1);
            let v = r[0].contact.volume().expect("volume");
            println!("solid overlap volume error {:e}", (v - 200.0).abs());
            assert!((v - 200.0).abs() <= 1e-6, "{v}");
            assert!(matches!(
                r[0].contact,
                Contact::Interfering {
                    exactness: Exactness::Exact,
                    ..
                }
            ));
            assert!(r[0].region.is_some());
        }
    }

    /// Done-when 2/3 on solids, and a nested solid.
    #[test]
    fn solid_touching_disjoint_and_nested() {
        let b = solid_box(10.0);
        for t in [Transform::IDENTITY, skew()] {
            for v in [
                Vec3::new(10.0, 0.0, 0.0),
                Vec3::new(10.0, 10.0, 0.0),
                Vec3::new(10.0, 10.0, 10.0),
            ] {
                let bodies = [
                    InterferenceBody::Brep(b.clone(), t),
                    InterferenceBody::Brep(b.clone(), at(t, v)),
                ];
                let r = interference(&bodies, &with_coincident(), &ctx()).unwrap();
                assert_eq!(r.len(), 1, "{v}");
                assert_eq!(r[0].contact, Contact::Touching, "{v}");
                assert!(
                    interference(&bodies, &InterferenceOpts::default(), &ctx())
                        .unwrap()
                        .is_empty()
                );
            }
            let bodies = [
                InterferenceBody::Brep(b.clone(), t),
                InterferenceBody::Brep(b.clone(), at(t, Vec3::new(10.5, 0.0, 0.0))),
            ];
            assert!(
                interference(&bodies, &with_coincident(), &ctx())
                    .unwrap()
                    .is_empty()
            );
            let small = solid_box(2.0);
            let bodies = [
                InterferenceBody::Brep(b.clone(), t),
                InterferenceBody::Brep(small, at(t, Vec3::new(3.0, 4.0, 5.0))),
            ];
            let r = interference(&bodies, &InterferenceOpts::default(), &ctx()).unwrap();
            assert_eq!(r.len(), 1);
            assert!((r[0].contact.volume().unwrap() - 8.0).abs() <= 1e-6);
        }
    }

    /// A mesh cube and a solid box: the solid is tessellated, the result is marked
    /// tessellated, and a box's tessellation is exact so the volume is still 200.
    #[cfg(feature = "manifold")]
    #[test]
    fn mixed_mesh_and_solid() {
        let bodies = [
            InterferenceBody::Mesh(cube10(Point3::ZERO), skew()),
            InterferenceBody::Brep(solid_box(10.0), at(skew(), Vec3::new(8.0, 0.0, 0.0))),
        ];
        let r = interference(&bodies, &InterferenceOpts::default(), &ctx()).unwrap();
        assert_eq!(r.len(), 1);
        let v = r[0].contact.volume().expect("volume");
        assert!((v - 200.0).abs() <= 1e-6, "{v}");
        assert!(matches!(
            r[0].contact,
            Contact::Interfering {
                exactness: Exactness::Tessellated { .. },
                ..
            }
        ));
        // Touching mesh and solid.
        let bodies = [
            InterferenceBody::Mesh(cube10(Point3::ZERO), Transform::IDENTITY),
            InterferenceBody::Brep(
                solid_box(10.0),
                Transform::from_translation(Vec3::new(10.0, 0.0, 0.0)),
            ),
        ];
        let r = interference(&bodies, &with_coincident(), &ctx()).unwrap();
        assert_eq!(r.len(), 1);
        assert_eq!(r[0].contact, Contact::Touching);
    }
}
