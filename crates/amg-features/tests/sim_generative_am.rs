//! GEN-06 Done-when 2: additive outcomes checked with AM-02 on the converted mesh.
//!
//! A cantilever design space 48 × 12 × 24 mm (h = 1 mm in the build plane) with two exact box
//! preserves off the lattice: a clamped wall pad (x = 0 side, almost full height) and a tip pad
//! at the bottom of the free end, loaded down (−Z, Langelaar's setting). It is optimised for max
//! stiffness at 25 % mass (CPU, 80 iterations, β 1 → 16) three times: unrestricted, and
//! additive +Z at α = 45° and α = 55° (the grid gets `h_z = h tan α`, GEN-02). Each outcome is
//! converted with the GEN-07 defaults (`outcome_sdf` + `outcome_mesh`) and classified with
//! `amg_am::overhang::classify_faces` at the same α along +Z, with the contact layer = the
//! first voxel layer (`h_z`: the filter's plate-supported layer). Faces within half a
//! conversion cell of a preserve box surface are preserve faces.
//!
//! Done-when 2 as amended by the coordinator (2026-12-05, pending the owner; S14 refinement
//! log): the voxel designs are self-supporting (no solid design cell above the plate layer
//! without a solid or preserve cell in its plus stencil below), and on the mesh, outside the
//! preserve faces, their GEN-07 junction zone (bridge + blend = 2 mm) and the contact layer,
//! the additive overhang share of the downward area is ≤ 1/3 of the unrestricted share at the
//! same angle and ≤ 8 % (45°) / ≤ 12 % (55°); the unrestricted share is ≥ 10 %. The original
//! 2 % is not reachable: GEN-07's smoothing rounds the apex of every ∧-shaped gap between two
//! α-steep undersides (and 2-cell notches the plus stencil allows) into a short flat ceiling.
//! The largest connected overhang patch (horizontal extent) is measured and printed.
//!
//! With `AMG_GEN06_OWNER_CHECK_DIR` set, the 45° outcome mesh is also written there as
//! `gen06-cantilever-45deg.3mf` (Done-when 5, the owner's OrcaSlicer check).

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::float_cmp,
    clippy::print_stderr,
    clippy::cast_precision_loss,
    clippy::cast_possible_truncation,
    missing_docs,
    reason = "tests"
)]

use std::collections::BTreeSet;
use std::sync::{Arc, OnceLock};
use std::time::Instant;

use amg_am::overhang::{FaceClass, OverhangOpts, classify_faces};
use amg_core::{Aabb3, Point3, Transform};
use amg_io::{ExportOptions, Format, Scene, SceneNode, SceneObject, Sink};
use amg_jobs::JobCtx;
use amg_mesh::IndexedMesh;
use amg_topopt::AxisDir;
use amg_topopt::bc::{NodeConstraint, VoxelCase};
use amg_topopt::convert::{ConvertOpts, outcome_mesh, outcome_sdf};
use amg_topopt::fe::{Backend, VoxelMaterial};
use amg_topopt::grid::{Cell, DesignSpace, Resolution, SpaceBody, build_grid};
use amg_topopt::opt::{
    Limits, Manufacturing, MassTarget, Objective, OptSettings, Outcome, Problem, optimize,
};

fn ctx() -> JobCtx {
    JobCtx::detached()
}

/// Closed, outward-oriented box mesh (12 triangles).
fn box_mesh(min: Point3, max: Point3) -> IndexedMesh {
    let p = |x: bool, y: bool, z: bool| {
        Point3::new(
            if x { max.x } else { min.x },
            if y { max.y } else { min.y },
            if z { max.z } else { min.z },
        )
    };
    let positions = vec![
        p(false, false, false),
        p(true, false, false),
        p(true, true, false),
        p(false, true, false),
        p(false, false, true),
        p(true, false, true),
        p(true, true, true),
        p(false, true, true),
    ];
    let tris = vec![
        [0, 2, 1],
        [0, 3, 2],
        [4, 5, 6],
        [4, 6, 7],
        [0, 1, 5],
        [0, 5, 4],
        [3, 7, 6],
        [3, 6, 2],
        [0, 4, 7],
        [0, 7, 3],
        [1, 2, 6],
        [1, 6, 5],
    ];
    IndexedMesh::new(positions, tris).expect("box mesh")
}

/// Exact preserve boxes: wall pad (clamped), tip pad (loaded).
const BOXES: [(Point3, Point3); 2] = [
    (Point3::new(0.2, 1.3, 1.4), Point3::new(3.3, 10.7, 22.6)),
    (Point3::new(43.3, 3.6, 0.3), Point3::new(47.6, 8.4, 4.4)),
];
const BOUNDS: (Point3, Point3) = (Point3::ZERO, Point3::new(48.0, 12.0, 24.0));

/// Distance from `p` to the surface of the box `(a, b)`.
fn box_surface_distance(p: Point3, (a, b): &(Point3, Point3)) -> f64 {
    let q = (p - (*a + *b) * 0.5).abs() - (*b - *a) * 0.5;
    let outside = q.max(Point3::ZERO).length();
    let inside = q.x.max(q.y).max(q.z).min(0.0);
    (outside + inside).abs()
}

struct Run {
    outcome: Outcome,
    mesh: IndexedMesh,
    seconds: f64,
}

fn run(manufacturing: Manufacturing) -> Run {
    let t0 = Instant::now();
    let preserves: Vec<SpaceBody> = BOXES
        .iter()
        .zip(["Wall pad", "Tip pad"])
        .map(|((a, b), l)| {
            SpaceBody::from_mesh(Arc::new(box_mesh(*a, *b)), 0.0, l, &ctx()).expect("body")
        })
        .collect();
    let space = DesignSpace {
        preserves: preserves.clone(),
        bounds: Some(Aabb3::new(BOUNDS.0, BOUNDS.1)),
        resolution: Resolution::Size(1.0),
        build: manufacturing.build(),
        mg_levels: 3,
        ..DesignSpace::default()
    };
    let grid = build_grid(&space, 0.25, &ctx()).expect("grid");
    let f = grid.frame.clone();
    let nodes_of = |owner: u16| -> BTreeSet<u32> {
        let mut s = BTreeSet::new();
        for e in 0..f.elem_count() {
            if grid.cells[e] == Cell::Preserve && grid.owner[e] == owner {
                let [i, j, k] = f.elem_ijk(e);
                for c in 0..8u32 {
                    s.insert(f.node_index([i + (c & 1), j + ((c >> 1) & 1), k + (c >> 2)]) as u32);
                }
            }
        }
        s
    };
    let (fixed, loaded) = (nodes_of(0), nodes_of(1));
    assert!(!fixed.is_empty() && !loaded.is_empty());
    let per = -1.0 / loaded.len() as f64;
    let case = VoxelCase {
        name: "tip".into(),
        constraints: fixed
            .iter()
            .map(|&n| (n, NodeConstraint::Fixed { axes: 7 }))
            .collect(),
        loads: loaded.iter().map(|&n| (n, [0.0, 0.0, per])).collect(),
        gravity: None,
        weight: 1.0,
    };
    let problem = Problem {
        grid: Arc::new(grid),
        material: VoxelMaterial {
            e: 1.0,
            nu: 0.3,
            density: 1.0,
            yield_strength: Some(1.0),
        },
        cases: vec![case],
        objective: Objective::MaxStiffness {
            mass_target: MassTarget::Fraction(0.25),
        },
        limits: Limits::default(),
        manufacturing,
        settings: OptSettings {
            max_iter: 80,
            beta_every: 10,
            preview_every: 0,
            ..OptSettings::default()
        },
    };
    let outcome = optimize(&problem, Backend::Cpu, &mut |_| {}, &ctx()).expect("optimize");
    let opts = ConvertOpts::default();
    let g = outcome_sdf(&outcome, &preserves, &[], &opts, &ctx()).expect("sdf");
    let (mesh, _) = outcome_mesh(&g, &preserves, &opts, None, &ctx()).expect("mesh");
    Run {
        outcome,
        mesh,
        seconds: t0.elapsed().as_secs_f64(),
    }
}

fn unrestricted() -> &'static Run {
    static R: OnceLock<Run> = OnceLock::new();
    R.get_or_init(|| {
        run(Manufacturing::Unrestricted {
            min_thickness: None,
        })
    })
}

fn additive(deg: f64) -> Manufacturing {
    Manufacturing::Additive {
        build: AxisDir::PLUS_Z,
        overhang: deg.to_radians(),
        min_thickness: 2.0,
    }
}

/// GEN-07's junction radius around preserves: `BRIDGE_VOXELS`·h + default blend (h), h = 1 mm.
const JUNCTION: f64 = 2.0;

/// AM-02's classification at `deg` along +Z (contact layer `tol`), measured on the faces
/// outside the preserve faces (within half a conversion cell of a box), their junction zone
/// (within [`JUNCTION`]) and the contact layer.
#[derive(Debug)]
struct Areas {
    /// Overhang area of the counted faces.
    overhang: f64,
    /// Downward area (`n·d < 0`) of the counted faces.
    downward: f64,
    /// The same outside preserve faces and the contact layer only (junction zones counted).
    overhang_with_junctions: f64,
    downward_with_junctions: f64,
    /// Counted overhang area by how far the face is flatter than α: < 1°, 1–3°, 3–10°, ≥ 10°.
    by_excess: [f64; 4],
    /// Largest connected patch of counted overhang faces (sharing a vertex): its horizontal
    /// extent (longest side of its xy bounding box), mm, and its area, mm².
    largest_patch_extent: f64,
    largest_patch_area: f64,
}

impl Areas {
    fn share(&self) -> f64 {
        self.overhang / self.downward
    }
    fn share_with_junctions(&self) -> f64 {
        self.overhang_with_junctions / self.downward_with_junctions
    }
}

fn find(parent: &mut [usize], mut i: usize) -> usize {
    while parent[i] != i {
        parent[i] = parent[parent[i]];
        i = parent[i];
    }
    i
}

fn areas(mesh: &IndexedMesh, deg: f64, tol: f64) -> Areas {
    let opts = OverhangOpts {
        critical_angle: deg.to_radians(),
        contact_tolerance: tol,
        support: None,
    };
    let (class, psi) = classify_faces(mesh, &Transform::IDENTITY, &opts, &ctx()).expect("classify");
    let half_cell = 0.25; // conversion cell h_min / 2 = 0.5 mm
    let mut a = Areas {
        overhang: 0.0,
        downward: 0.0,
        overhang_with_junctions: 0.0,
        downward_with_junctions: 0.0,
        by_excess: [0.0; 4],
        largest_patch_extent: 0.0,
        largest_patch_area: 0.0,
    };
    let mut counted = Vec::new();
    for (f, ((t, c), psi)) in mesh.tris.iter().zip(&class).zip(&psi).enumerate() {
        let [p0, p1, p2] = t.map(|i| mesh.positions[i as usize]);
        let cr = (p1 - p0).cross(p2 - p0);
        let area = 0.5 * cr.length();
        if area <= 0.0 || *c == FaceClass::Contact {
            continue;
        }
        let centroid = (p0 + p1 + p2) / 3.0;
        let dist = BOXES
            .iter()
            .map(|b| box_surface_distance(centroid, b))
            .fold(f64::INFINITY, f64::min);
        if dist <= half_cell {
            continue;
        }
        let (down, over) = (cr.z < 0.0, *c == FaceClass::Overhang);
        if down {
            a.downward_with_junctions += area;
        }
        if over {
            a.overhang_with_junctions += area;
        }
        if dist <= JUNCTION {
            continue;
        }
        if down {
            a.downward += area;
        }
        if over {
            a.overhang += area;
            let excess = deg - psi.to_degrees();
            let bin = if excess < 1.0 {
                0
            } else if excess < 3.0 {
                1
            } else if excess < 10.0 {
                2
            } else {
                3
            };
            a.by_excess[bin] += area;
            counted.push((f, area));
        }
    }
    // Connected patches of counted overhang faces (union by shared vertices).
    let mut parent: Vec<usize> = (0..counted.len()).collect();
    let mut owner = std::collections::HashMap::new();
    for (ci, (f, _)) in counted.iter().enumerate() {
        for v in mesh.tris[*f] {
            match owner.entry(v) {
                std::collections::hash_map::Entry::Vacant(e) => {
                    e.insert(ci);
                }
                std::collections::hash_map::Entry::Occupied(e) => {
                    let (ra, rb) = (find(&mut parent, ci), find(&mut parent, *e.get()));
                    parent[ra] = rb;
                }
            }
        }
    }
    let mut patches: std::collections::HashMap<usize, (f64, [f64; 4])> =
        std::collections::HashMap::new();
    for (ci, (f, area)) in counted.iter().enumerate() {
        let r = find(&mut parent, ci);
        let e = patches.entry(r).or_insert((
            0.0,
            [
                f64::INFINITY,
                f64::NEG_INFINITY,
                f64::INFINITY,
                f64::NEG_INFINITY,
            ],
        ));
        e.0 += area;
        for v in mesh.tris[*f] {
            let p = mesh.positions[v as usize];
            e.1 = [
                e.1[0].min(p.x),
                e.1[1].max(p.x),
                e.1[2].min(p.y),
                e.1[3].max(p.y),
            ];
        }
    }
    for (area, b) in patches.values() {
        let extent = (b[1] - b[0]).max(b[3] - b[2]);
        if extent > a.largest_patch_extent {
            a.largest_patch_extent = extent;
            a.largest_patch_area = *area;
        }
    }
    a
}

/// Solid design cells (x̄ ≥ 0.5) above the plate layer with no solid or preserve cell in their
/// plus stencil below, as a share of the solid design cells (build +Z).
fn unsupported_share(o: &Outcome) -> f64 {
    let f = &o.frame;
    let solid = |e: usize| o.xbar[e] >= 0.5;
    let (mut total, mut bad) = (0usize, 0usize);
    for e in 0..f.elem_count() {
        if o.cells[e] != Cell::Design || !solid(e) {
            continue;
        }
        total += 1;
        let [i, j, k] = f.elem_ijk(e);
        if k == 0 {
            continue;
        }
        let mut supported = solid(f.elem_index([i, j, k - 1]));
        for (di, dj) in [(-1i64, 0i64), (1, 0), (0, -1), (0, 1)] {
            let (ii, jj) = (i64::from(i) + di, i64::from(j) + dj);
            if ii >= 0 && jj >= 0 && ii < i64::from(f.dims[0]) && jj < i64::from(f.dims[1]) {
                supported |= solid(f.elem_index([ii as u32, jj as u32, k - 1]));
            }
        }
        if !supported {
            bad += 1;
        }
    }
    bad as f64 / total.max(1) as f64
}

fn export_3mf(mesh: &IndexedMesh, dir: &std::path::Path, name: &str) {
    std::fs::create_dir_all(dir).expect("owner-check directory");
    let mut scene = Scene::default();
    scene.objects.push(SceneObject::new(Arc::new(mesh.clone())));
    scene.roots.push(SceneNode::mesh(0, Transform::IDENTITY));
    let path = dir.join(name);
    amg_io::export(
        &scene,
        Sink::Path(&path),
        Format::ThreeMf,
        &ExportOptions::default(),
        &ctx(),
    )
    .expect("3MF export");
    eprintln!("wrote {}", path.display());
}

/// Amended caps of the counted share (coordinator, 2026-12-05, pending the owner).
fn cap(deg: f64) -> f64 {
    if deg <= 45.0 { 0.08 } else { 0.12 }
}

fn check_additive(deg: f64) {
    let r = run(additive(deg));
    let free = unrestricted();
    let tol = r.outcome.frame.h[2];
    let a = areas(&r.mesh, deg, tol);
    let u = areas(&free.mesh, deg, tol);
    let voxel = unsupported_share(&r.outcome);
    let voxel_free = unsupported_share(&free.outcome);
    let hist = r.outcome.history.last().unwrap();
    let (ca, cu) = (
        r.outcome.metrics.compliance[0],
        free.outcome.metrics.compliance[0],
    );
    eprintln!(
        "additive +Z {deg}°: h {:?}, dims {:?}, {:.1} s, {} it., grey {:.4}, compliance {ca:.3} \
         ({:+.1} % vs unrestricted {cu:.3}); voxel-level unsupported {:.2} % (unrestricted \
         {:.2} %); mesh {} triangles",
        r.outcome.frame.h,
        r.outcome.frame.dims,
        r.seconds,
        r.outcome.history.len(),
        hist.grey,
        100.0 * (ca / cu - 1.0),
        100.0 * voxel,
        100.0 * voxel_free,
        r.mesh.tris.len(),
    );
    for (name, x) in [("additive", &a), ("unrestricted", &u)] {
        eprintln!(
            "  {name} at {deg}°: outside preserves, 2 mm junctions and contact: overhang {:.2} \
             of downward {:.2} mm² = {:.2} %; with junction zones {:.2} %; by degrees flatter \
             than α [<1, 1-3, 3-10, ≥10] {:.1?} mm²; largest patch {:.2} mm across, {:.2} mm²",
            x.overhang,
            x.downward,
            100.0 * x.share(),
            100.0 * x.share_with_junctions(),
            x.by_excess,
            x.largest_patch_extent,
            x.largest_patch_area,
        );
    }
    if deg == 45.0
        && let Some(dir) = std::env::var_os("AMG_GEN06_OWNER_CHECK_DIR")
    {
        export_3mf(
            &r.mesh,
            std::path::Path::new(&dir),
            "gen06-cantilever-45deg.3mf",
        );
        export_3mf(
            &free.mesh,
            std::path::Path::new(&dir),
            "gen06-cantilever-unrestricted.3mf",
        );
    }
    // Done-when 2 as amended by the coordinator (2026-12-05, pending the owner).
    assert_eq!(voxel, 0.0, "additive {deg}°: unsupported solid cells");
    assert!(
        a.share() <= u.share() / 3.0,
        "additive {deg}°: {:.2} % vs unrestricted {:.2} %",
        100.0 * a.share(),
        100.0 * u.share()
    );
    assert!(
        a.share() <= cap(deg),
        "additive {deg}°: {:.2} % overhang",
        100.0 * a.share()
    );
    assert!(
        u.share() >= 0.10,
        "unrestricted at {deg}°: {:.2} %",
        100.0 * u.share()
    );
}

#[test]
fn done_when_2_additive_45_deg_has_little_overhang_outside_preserves() {
    check_additive(45.0);
}

#[test]
fn done_when_2_additive_55_deg_has_little_overhang_outside_preserves() {
    check_additive(55.0);
}
