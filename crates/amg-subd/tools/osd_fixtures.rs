//! `osd-fixtures`: regenerates the OpenSubdiv fixtures under `testdata/subd/osd/` (S09
//! FRM-01, docs/notes/subd-modeling.md §2).
//!
//! ```text
//! cargo run -p amg-subd --features osd-oracle --bin osd-fixtures -- <osd_oracle.exe> [out dir]
//! ```
//!
//! Builds the fixture cages (crease zoo, boundaries, triangles, n-gons, valences, primitive
//! shapes), validates them with `amg_subd::CageBuilder`, runs the external C++ oracle
//! (`tools/osd-fixtures/`, OpenSubdiv v3.6.0, see its README) and writes one JSON file per
//! cage. Never built by default or in CI.

#![allow(clippy::print_stdout, reason = "command-line tool")]
#![allow(clippy::expect_used, clippy::unwrap_used, reason = "command-line tool")]

use std::collections::HashMap;
use std::f64::consts::PI;
use std::fmt::Write as _;
use std::path::{Path, PathBuf};

use amg_core::{Point3, Tolerance};
use amg_subd::{BoundaryInterp, CageBuilder, CreaseMethod, SubdOptions, TriangleRule, VertId};
use serde_json::{Value, json};

/// Refinement levels in every fixture.
const LEVELS: usize = 3;
/// Levels whose faces are stored (topology check).
const FACE_LEVELS: usize = 2;
/// Levels whose limit tangents are stored.
const TANGENT_LEVELS: usize = 1;

#[derive(Clone)]
struct Def {
    name: String,
    opts: SubdOptions,
    pos: Vec<[f64; 3]>,
    faces: Vec<Vec<u32>>,
    creases: Vec<(u32, u32, f32)>,
    corners: Vec<(u32, f32)>,
}

/// Rounds to a multiple of 2⁻²⁰ so the decimal text is exact on both sides.
fn q(x: f64) -> f64 {
    (x * 1_048_576.0).round() / 1_048_576.0
}

fn def(name: &str, pos: Vec<[f64; 3]>, faces: Vec<Vec<u32>>) -> Def {
    Def {
        name: name.into(),
        opts: SubdOptions::default(),
        pos: pos
            .into_iter()
            .map(|p| [q(p[0]), q(p[1]), q(p[2])])
            .collect(),
        faces,
        creases: Vec::new(),
        corners: Vec::new(),
    }
}

/// Box surface with `n × n` quads per side; vertices keyed by lattice coordinates.
fn lattice_box(n: u32) -> (Vec<[u32; 3]>, Vec<Vec<u32>>) {
    let mut index: HashMap<[u32; 3], u32> = HashMap::new();
    let mut lat = Vec::new();
    let mut faces = Vec::new();
    let mut vid = |p: [u32; 3], lat: &mut Vec<[u32; 3]>| {
        *index.entry(p).or_insert_with(|| {
            lat.push(p);
            (lat.len() - 1) as u32
        })
    };
    for a in 0..3 {
        for side in [0, n] {
            let (u, w) = if side == n {
                ((a + 1) % 3, (a + 2) % 3)
            } else {
                ((a + 2) % 3, (a + 1) % 3)
            };
            for p in 0..n {
                for r in 0..n {
                    let corner = |du: u32, dw: u32| {
                        let mut c = [0u32; 3];
                        c[a] = side;
                        c[u] = p + du;
                        c[w] = r + dw;
                        c
                    };
                    let quad = [corner(0, 0), corner(1, 0), corner(1, 1), corner(0, 1)];
                    faces.push(quad.iter().map(|&c| vid(c, &mut lat)).collect());
                }
            }
        }
    }
    (lat, faces)
}

fn cube(name: &str, n: u32) -> (Def, Vec<[u32; 3]>) {
    let (lat, faces) = lattice_box(n);
    let pos = lat
        .iter()
        .map(|c| {
            // A slightly uneven box so no two refined points coincide by symmetry.
            let x = f64::from(c[0]) / f64::from(n);
            let y = f64::from(c[1]) / f64::from(n);
            let z = f64::from(c[2]) / f64::from(n);
            [
                1.2 * x + 0.05 * y * z,
                0.9 * y + 0.03 * x,
                0.8 * z + 0.04 * x * y,
            ]
        })
        .collect();
    (def(name, pos, faces), lat)
}

fn quadball(name: &str, n: u32, r: f64) -> Def {
    let (lat, faces) = lattice_box(n);
    let pos = lat
        .iter()
        .map(|c| {
            let v = [0, 1, 2].map(|i| f64::from(c[i]) / f64::from(n) - 0.5);
            let len = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
            [r * v[0] / len, r * v[1] / len, r * v[2] / len]
        })
        .collect();
    def(name, pos, faces)
}

fn grid(name: &str, nx: u32, ny: u32) -> Def {
    let mut pos = Vec::new();
    for j in 0..=ny {
        for i in 0..=nx {
            let (x, y) = (f64::from(i), f64::from(j));
            pos.push([
                x,
                y,
                0.15 * (x * 1.3).sin() * (y * 0.9).cos() + 0.02 * x * y,
            ]);
        }
    }
    let id = |i: u32, j: u32| j * (nx + 1) + i;
    let mut faces = Vec::new();
    for j in 0..ny {
        for i in 0..nx {
            faces.push(vec![id(i, j), id(i + 1, j), id(i + 1, j + 1), id(i, j + 1)]);
        }
    }
    def(name, pos, faces)
}

/// Open disc of `k` quads around a centre vertex of valence `k`.
fn disc(name: &str, k: u32) -> Def {
    let mut pos = vec![[0.0, 0.0, 0.3]];
    for i in 0..2 * k {
        let a = PI * f64::from(i) / f64::from(k);
        let r = if i % 2 == 0 { 1.0 } else { 1.25 };
        pos.push([r * a.cos(), r * a.sin(), 0.1 * (2.0 * a).sin()]);
    }
    let ring = |i: u32| 1 + (i % (2 * k));
    let faces = (0..k)
        .map(|i| vec![0, ring(2 * i), ring(2 * i + 1), ring(2 * i + 2)])
        .collect();
    def(name, pos, faces)
}

fn cylinder(name: &str, k: u32, h: u32) -> Def {
    let mut pos = Vec::new();
    for j in 0..=h {
        for i in 0..k {
            let a = 2.0 * PI * f64::from(i) / f64::from(k);
            let r = 1.0 + 0.1 * f64::from(j);
            pos.push([r * a.cos(), r * a.sin(), f64::from(j) * 0.8]);
        }
    }
    let id = |i: u32, j: u32| j * k + (i % k);
    let mut faces = Vec::new();
    for j in 0..h {
        for i in 0..k {
            faces.push(vec![id(i, j), id(i + 1, j), id(i + 1, j + 1), id(i, j + 1)]);
        }
    }
    def(name, pos, faces)
}

fn torus(name: &str, k: u32, m: u32) -> Def {
    let (big, small) = (2.0, 0.6);
    let mut pos = Vec::new();
    for i in 0..k {
        for j in 0..m {
            let t = 2.0 * PI * f64::from(i) / f64::from(k);
            let p = 2.0 * PI * f64::from(j) / f64::from(m);
            let rr = big + small * p.cos();
            pos.push([rr * t.cos(), rr * t.sin(), small * p.sin()]);
        }
    }
    let id = |i: u32, j: u32| (i % k) * m + (j % m);
    let mut faces = Vec::new();
    for i in 0..k {
        for j in 0..m {
            faces.push(vec![id(i, j), id(i + 1, j), id(i + 1, j + 1), id(i, j + 1)]);
        }
    }
    def(name, pos, faces)
}

fn sphere_uv(name: &str, k: u32, m: u32) -> Def {
    // Rings 0..m-1 between the poles; south pole index k·m, north k·m + 1.
    let mut pos = Vec::new();
    for j in 0..m {
        let phi = -PI / 2.0 + PI * f64::from(j + 1) / f64::from(m + 1);
        for i in 0..k {
            let t = 2.0 * PI * f64::from(i) / f64::from(k);
            pos.push([phi.cos() * t.cos(), phi.cos() * t.sin(), phi.sin()]);
        }
    }
    let (s, n) = (k * m, k * m + 1);
    pos.push([0.0, 0.0, -1.0]);
    pos.push([0.0, 0.0, 1.0]);
    let id = |i: u32, j: u32| j * k + (i % k);
    let mut faces = Vec::new();
    for i in 0..k {
        faces.push(vec![s, id(i + 1, 0), id(i, 0)]);
    }
    for j in 0..m - 1 {
        for i in 0..k {
            faces.push(vec![id(i, j), id(i + 1, j), id(i + 1, j + 1), id(i, j + 1)]);
        }
    }
    for i in 0..k {
        faces.push(vec![id(i, m - 1), id(i + 1, m - 1), n]);
    }
    def(name, pos, faces)
}

fn pyramid(name: &str) -> Def {
    def(
        name,
        vec![
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [1.1, 1.0, 0.0],
            [0.0, 0.9, 0.0],
            [0.5, 0.45, 0.8],
        ],
        vec![
            vec![0, 3, 2, 1],
            vec![0, 1, 4],
            vec![1, 2, 4],
            vec![2, 3, 4],
            vec![3, 0, 4],
        ],
    )
}

fn octahedron(name: &str) -> Def {
    let (px, nx, py, ny, pz, nz) = (0, 1, 2, 3, 4, 5);
    def(
        name,
        vec![
            [1.0, 0.0, 0.0],
            [-1.1, 0.0, 0.0],
            [0.0, 0.9, 0.0],
            [0.0, -1.0, 0.0],
            [0.0, 0.0, 1.2],
            [0.0, 0.0, -1.0],
        ],
        vec![
            vec![px, py, pz],
            vec![py, nx, pz],
            vec![nx, ny, pz],
            vec![ny, px, pz],
            vec![py, px, nz],
            vec![nx, py, nz],
            vec![ny, nx, nz],
            vec![px, ny, nz],
        ],
    )
}

fn tri_fan(name: &str, k: u32) -> Def {
    let mut pos = vec![[0.0, 0.0, 0.25]];
    for i in 0..k {
        let a = 2.0 * PI * f64::from(i) / f64::from(k);
        pos.push([a.cos(), a.sin(), 0.1 * (3.0 * a).cos()]);
    }
    let faces = (0..k).map(|i| vec![0, 1 + i, 1 + (i + 1) % k]).collect();
    def(name, pos, faces)
}

fn pentagon_prism(name: &str) -> Def {
    let mut pos = Vec::new();
    for z in [0.0, 1.0] {
        for i in 0..5 {
            let a = 2.0 * PI * f64::from(i) / 5.0;
            let r = 1.0 + 0.2 * z;
            pos.push([r * a.cos(), r * a.sin(), z]);
        }
    }
    let mut faces = vec![vec![4, 3, 2, 1, 0], vec![5, 6, 7, 8, 9]];
    for i in 0..5 {
        let j = (i + 1) % 5;
        faces.push(vec![i, j, 5 + j, 5 + i]);
    }
    def(name, pos, faces)
}

fn ngon_disc(name: &str) -> Def {
    let mut pos = Vec::new();
    for (r, z) in [(1.0, 0.2), (2.0, 0.0)] {
        for i in 0..6 {
            let a = 2.0 * PI * f64::from(i) / 6.0 + if r > 1.5 { 0.1 } else { 0.0 };
            pos.push([r * a.cos(), r * a.sin(), z + 0.05 * f64::from(i % 2)]);
        }
    }
    let mut faces = vec![(0..6).collect::<Vec<u32>>()];
    for i in 0..6 {
        let j = (i + 1) % 6;
        faces.push(vec![i, 6 + i, 6 + j, j]);
    }
    def(name, pos, faces)
}

fn opts(boundary: BoundaryInterp, crease: CreaseMethod, triangles: TriangleRule) -> SubdOptions {
    SubdOptions {
        boundary,
        crease,
        triangles,
    }
}

/// The crease zoo on a 2×2×2 box: a crease loop (belt), a dart, a three-edge corner and a
/// vertex-sharpness corner, with per-edge sharpness from `belt`, `corner`, `dart`, `vertex`.
fn zoo(
    name: &str,
    method: CreaseMethod,
    belt: [f32; 8],
    corner: [f32; 3],
    dart: f32,
    vertex: f32,
) -> Def {
    let (mut d, lat) = cube(name, 2);
    d.opts = opts(BoundaryInterp::EdgeAndCorner, method, TriangleRule::Catmark);
    let at = |c: [u32; 3]| lat.iter().position(|&l| l == c).expect("lattice point") as u32;
    let loop_pts = [
        [0, 0, 1],
        [1, 0, 1],
        [2, 0, 1],
        [2, 1, 1],
        [2, 2, 1],
        [1, 2, 1],
        [0, 2, 1],
        [0, 1, 1],
    ];
    for i in 0..8 {
        d.creases
            .push((at(loop_pts[i]), at(loop_pts[(i + 1) % 8]), belt[i]));
    }
    let c = at([2, 2, 0]);
    for (k, n) in [[1, 2, 0], [2, 1, 0], [2, 2, 1]].into_iter().enumerate() {
        d.creases.push((c, at(n), corner[k]));
    }
    d.creases.push((at([1, 1, 2]), at([1, 0, 2]), dart));
    d.corners.push((at([0, 0, 0]), vertex));
    d
}

fn fixtures() -> Vec<Def> {
    use BoundaryInterp::{EdgeAndCorner, EdgeOnly};
    use CreaseMethod::{Chaikin, Uniform};
    use TriangleRule::{Catmark, Smooth};
    let mut out = Vec::new();
    for s in [0.5f32, 1.5, 2.5, 10.0] {
        let name = format!(
            "zoo_s{}_uniform",
            if s >= 10.0 {
                "inf".into()
            } else {
                s.to_string()
            }
        );
        out.push(zoo(&name, Uniform, [s; 8], [s; 3], s, s));
    }
    out.push(zoo(
        "zoo_s1.5_chaikin",
        Chaikin,
        [1.5; 8],
        [1.5; 3],
        1.5,
        1.5,
    ));
    let belt = [0.5, 1.5, 2.5, 1.0, 3.0, 0.25, 2.0, 1.25];
    out.push(zoo(
        "zoo_mixed_uniform",
        Uniform,
        belt,
        [0.5, 1.5, 2.5],
        2.5,
        1.5,
    ));
    out.push(zoo(
        "zoo_mixed_chaikin",
        Chaikin,
        belt,
        [0.5, 1.5, 2.5],
        2.5,
        1.5,
    ));
    let odd = [0.3, 1.7, 2.2, 0.9, 3.3, 0.7, 1.1, 2.9];
    out.push(zoo(
        "zoo_odd_chaikin",
        Chaikin,
        odd,
        [0.3, 1.7, 2.6],
        0.8,
        0.6,
    ));

    out.push(cube("cube_smooth", 1).0);
    out.push(quadball("quadball_2", 2, 10.0));

    let mut g = grid("grid3_edge_and_corner", 3, 3);
    g.opts = opts(EdgeAndCorner, Uniform, Catmark);
    out.push(g.clone());
    g.name = "grid3_edge_only".into();
    g.opts = opts(EdgeOnly, Uniform, Catmark);
    out.push(g.clone());
    // Semi-sharp interior crease ending on the boundary, a boundary corner with vertex
    // sharpness, Chaikin, edge-only boundary.
    g.name = "grid3_edge_only_creased_chaikin".into();
    g.opts = opts(EdgeOnly, Chaikin, Catmark);
    g.creases = vec![(1, 5, 1.5), (5, 9, 2.5), (9, 13, 0.5), (5, 6, 1.25)];
    g.corners = vec![(3, 2.0), (10, 0.75)];
    out.push(g);

    for (name, tri) in [("pyramid_catmark", Catmark), ("pyramid_smooth", Smooth)] {
        let mut d = pyramid(name);
        d.opts = opts(EdgeAndCorner, Uniform, tri);
        out.push(d);
    }
    let mut d = octahedron("octahedron_smooth");
    d.opts = opts(EdgeAndCorner, Uniform, Smooth);
    out.push(d);
    let mut d = tri_fan("tri_fan_smooth_edge_only", 6);
    d.opts = opts(EdgeOnly, Uniform, Smooth);
    out.push(d);
    let mut d = sphere_uv("sphere_uv_6x4_smooth", 6, 4);
    d.opts = opts(EdgeAndCorner, Uniform, Smooth);
    out.push(d);
    out.push(sphere_uv("sphere_uv_6x4_catmark", 6, 4));

    out.push(pentagon_prism("pentagon_prism"));
    let mut d = pentagon_prism("pentagon_prism_creased");
    d.creases = vec![
        (0, 1, 2.5),
        (1, 2, 1.5),
        (2, 3, 0.5),
        (5, 6, 10.0),
        (6, 7, 10.0),
    ];
    out.push(d);
    out.push(ngon_disc("hexagon_disc"));

    for k in [3, 5, 6, 8] {
        out.push(disc(&format!("valence{k}_disc"), k));
    }
    out.push(cylinder("cylinder_8x2", 8, 2));
    let mut d = cylinder("cylinder_8x2_edge_only_chaikin", 8, 2);
    d.opts = opts(EdgeOnly, Chaikin, Catmark);
    d.creases = (0..8)
        .map(|i| (8 + i, 8 + (i + 1) % 8, [0.5, 1.5, 2.5][i as usize % 3]))
        .collect();
    out.push(d);
    out.push(torus("torus_6x4", 6, 4));
    out
}

fn input_text(d: &Def) -> String {
    let mut s = String::new();
    let o = &d.opts;
    let _ = writeln!(s, "cage {}", d.name);
    let _ = writeln!(
        s,
        "options {} {} {}",
        u8::from(o.boundary == BoundaryInterp::EdgeAndCorner),
        u8::from(o.crease == CreaseMethod::Chaikin),
        u8::from(o.triangles == TriangleRule::Smooth)
    );
    let _ = writeln!(s, "levels {LEVELS}");
    let _ = writeln!(s, "verts {}", d.pos.len());
    for p in &d.pos {
        let _ = writeln!(s, "{:?} {:?} {:?}", p[0], p[1], p[2]);
    }
    let _ = writeln!(s, "faces {}", d.faces.len());
    for f in &d.faces {
        let _ = write!(s, "{}", f.len());
        for v in f {
            let _ = write!(s, " {v}");
        }
        s.push('\n');
    }
    let _ = writeln!(s, "creases {}", d.creases.len());
    for (a, b, w) in &d.creases {
        let _ = writeln!(s, "{a} {b} {w:?}");
    }
    let _ = writeln!(s, "corners {}", d.corners.len());
    for (v, w) in &d.corners {
        let _ = writeln!(s, "{v} {w:?}");
    }
    s.push_str("end\n");
    s
}

struct OsdLevel {
    points: Vec<f64>,
    faces: Vec<Vec<u32>>,
    limit: Vec<f64>,
}

fn parse_output(text: &str) -> HashMap<String, Vec<OsdLevel>> {
    let mut out = HashMap::new();
    let mut name = String::new();
    let mut levels: Vec<OsdLevel> = Vec::new();
    for line in text.lines() {
        let mut it = line.split_whitespace();
        let tag = it.next().unwrap_or("");
        let nums = || {
            line.split_whitespace()
                .skip(1)
                .map(|t| t.parse::<f64>().expect("number"))
        };
        match tag {
            "cage" => {
                name = it.next().expect("name").to_owned();
                levels.clear();
            }
            "level" => levels.push(OsdLevel {
                points: Vec::new(),
                faces: Vec::new(),
                limit: Vec::new(),
            }),
            "p" => levels.last_mut().expect("level").points.extend(nums()),
            "l" => levels.last_mut().expect("level").limit.extend(nums()),
            "f" => {
                let v: Vec<u32> = it.skip(1).map(|t| t.parse().expect("index")).collect();
                levels.last_mut().expect("level").faces.push(v);
            }
            "end" => {
                out.insert(std::mem::take(&mut name), std::mem::take(&mut levels));
            }
            _ => panic!("unexpected oracle line: {line}"),
        }
    }
    out
}

fn validate(d: &Def) {
    let mut b = CageBuilder::new(d.opts);
    for p in &d.pos {
        b.vertex(Point3::new(p[0], p[1], p[2]));
    }
    for f in &d.faces {
        let ids: Vec<VertId> = f.iter().map(|&i| VertId(i)).collect();
        b.face(&ids).expect("face");
    }
    for &(a, c, s) in &d.creases {
        b.crease(VertId(a), VertId(c), s).expect("crease edge");
    }
    for &(v, s) in &d.corners {
        b.corner(VertId(v), s).expect("corner");
    }
    b.finish(&Tolerance::DEFAULT)
        .unwrap_or_else(|e| panic!("{}: {e}", d.name));
}

fn to_json(d: &Def, levels: &[OsdLevel]) -> Value {
    let o = &d.opts;
    let lv: Vec<Value> = levels
        .iter()
        .enumerate()
        .map(|(k, l)| {
            let limit: Vec<f64> = l
                .limit
                .chunks_exact(9)
                .flat_map(|c| c[..3].to_vec())
                .collect();
            let mut m = serde_json::Map::new();
            m.insert("level".into(), json!(k));
            if k > 0 {
                m.insert("points".into(), json!(l.points));
            }
            if (1..=FACE_LEVELS).contains(&k) {
                m.insert("faces".into(), json!(l.faces));
            }
            m.insert("limit".into(), json!(limit));
            if k <= TANGENT_LEVELS {
                let tangents: Vec<f64> = l
                    .limit
                    .chunks_exact(9)
                    .flat_map(|c| c[3..].to_vec())
                    .collect();
                m.insert("tangents".into(), json!(tangents));
            }
            Value::Object(m)
        })
        .collect();
    json!({
        "name": d.name,
        "generator": "osd-fixtures (OpenSubdiv v3.6.0, Far::PrimvarRefinerReal<double>)",
        "options": {
            "boundary": format!("{:?}", o.boundary),
            "crease": format!("{:?}", o.crease),
            "triangles": format!("{:?}", o.triangles),
        },
        "positions": d.pos.iter().flatten().collect::<Vec<_>>(),
        "faces": d.faces,
        "creases": d.creases.iter().map(|&(a, b, s)| json!([a, b, f64::from(s)])).collect::<Vec<_>>(),
        "corners": d.corners.iter().map(|&(v, s)| json!([v, f64::from(s)])).collect::<Vec<_>>(),
        "levels": lv,
    })
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let Some(exe) = args.get(1) else {
        eprintln!("usage: osd-fixtures <osd_oracle executable> [output dir]");
        std::process::exit(2);
    };
    let out_dir = args.get(2).map_or_else(
        || Path::new(env!("CARGO_MANIFEST_DIR")).join("../../testdata/subd/osd"),
        PathBuf::from,
    );
    let defs = fixtures();
    for d in &defs {
        validate(d);
    }
    let work = std::env::temp_dir().join(format!("osd-fixtures-{}", std::process::id()));
    std::fs::create_dir_all(&work).expect("temp dir");
    let input = work.join("input.txt");
    let output = work.join("output.txt");
    std::fs::write(&input, defs.iter().map(input_text).collect::<String>()).expect("write input");
    let status = std::process::Command::new(exe)
        .arg(&input)
        .arg(&output)
        .status()
        .expect("run oracle");
    assert!(status.success(), "oracle failed: {status}");
    let results = parse_output(&std::fs::read_to_string(&output).expect("read output"));
    std::fs::create_dir_all(&out_dir).expect("output dir");
    let mut total = 0usize;
    for d in &defs {
        let levels = results
            .get(&d.name)
            .unwrap_or_else(|| panic!("no result for {}", d.name));
        assert_eq!(levels.len(), LEVELS + 1, "{}", d.name);
        // The oracle must have read the positions bit-exactly.
        let echoed = &levels[0].points;
        let ours: Vec<f64> = d.pos.iter().flatten().copied().collect();
        assert!(
            echoed
                .iter()
                .zip(&ours)
                .all(|(a, b)| a.to_bits() == b.to_bits()),
            "{}: positions did not round-trip through the oracle",
            d.name
        );
        let text = serde_json::to_string(&to_json(d, levels)).expect("json");
        total += text.len();
        std::fs::write(out_dir.join(format!("{}.json", d.name)), text + "\n").expect("write");
        eprintln!("{}: ok", d.name);
    }
    let _ = std::fs::remove_dir_all(&work);
    eprintln!(
        "{} fixtures, {} bytes, in {}",
        defs.len(),
        total,
        out_dir.display()
    );
}
