//! Periodic strut lattices (design note §7.2): built-in unit cells and the exact evaluation of
//! the distance to a periodic beam skeleton.

use amg_core::Point3;

use super::{StrutCell, UnitCell};

impl StrutCell {
    /// All built-in cells.
    pub const ALL: [StrutCell; 6] = [
        StrutCell::Cubic,
        StrutCell::Bcc,
        StrutCell::Fcc,
        StrutCell::Octet,
        StrutCell::Kelvin,
        StrutCell::Diamond,
    ];
}

/// Collects nodes (deduplicated on a 1/1024 grid of the unit cube; all built-in nodes lie on
/// it) and beams.
struct CellBuilder {
    cell: UnitCell,
}

impl CellBuilder {
    fn node(&mut self, p: [f64; 3]) -> u32 {
        let q = Point3::from_array(p);
        let key = |v: Point3| (v * 1024.0).round();
        if let Some(i) = self.cell.nodes.iter().position(|n| key(*n) == key(q)) {
            return i as u32;
        }
        self.cell.nodes.push(q);
        self.cell.nodes.len() as u32 - 1
    }

    fn beam(&mut self, a: [f64; 3], b: [f64; 3]) {
        let (ia, ib) = (self.node(a), self.node(b));
        let e = [ia.min(ib), ia.max(ib)];
        if ia != ib && !self.cell.beams.contains(&e) {
            self.cell.beams.push(e);
        }
    }
}

const CORNERS: [[f64; 3]; 8] = [
    [0.0, 0.0, 0.0],
    [1.0, 0.0, 0.0],
    [0.0, 1.0, 0.0],
    [1.0, 1.0, 0.0],
    [0.0, 0.0, 1.0],
    [1.0, 0.0, 1.0],
    [0.0, 1.0, 1.0],
    [1.0, 1.0, 1.0],
];

/// Face centres, in pairs of opposite faces (−x, +x, −y, +y, −z, +z).
const FACES: [[f64; 3]; 6] = [
    [0.0, 0.5, 0.5],
    [1.0, 0.5, 0.5],
    [0.5, 0.0, 0.5],
    [0.5, 1.0, 0.5],
    [0.5, 0.5, 0.0],
    [0.5, 0.5, 1.0],
];

/// Equal up to rounding (the built-in coordinates are multiples of ¼).
fn same(a: f64, b: f64) -> bool {
    (a - b).abs() < 1e-12
}

fn dist(a: [f64; 3], b: [f64; 3]) -> f64 {
    Point3::from_array(a).distance(Point3::from_array(b))
}

/// Face-diagonal half struts: every face centre to the 4 corners of its face (FCC).
fn fcc(b: &mut CellBuilder) {
    for (f, fc) in FACES.iter().enumerate() {
        let axis = f / 2;
        for c in CORNERS {
            if same(c[axis], fc[axis]) {
                b.beam(*fc, c);
            }
        }
    }
}

impl UnitCell {
    /// The built-in cell. Beams lying on cell faces belong to both cells that share the face;
    /// each cell lists them, so a cell's list covers its closure.
    ///
    /// - `Cubic`: the 12 cube edges.
    /// - `Bcc`: 8 struts from the centre to the corners.
    /// - `Fcc`: 24 half face diagonals (face centre to corner).
    /// - `Octet`: FCC plus the 12 edges of the octahedron joining adjacent face centres (36).
    /// - `Kelvin`: the 36 edges of the truncated octahedron `0.5 + perm(0, ±¼, ±½)`, whose
    ///   square faces lie on the cell faces (the BCC packing; every edge of the foam is an
    ///   edge of one of these).
    /// - `Diamond`: the 16 bonds of the diamond cubic structure (4 inner atoms at
    ///   `(¼, ¼, ¼) + FCC`, each bonded to 4 FCC sites).
    pub fn builtin(c: StrutCell) -> UnitCell {
        let mut b = CellBuilder {
            cell: UnitCell {
                nodes: Vec::new(),
                beams: Vec::new(),
            },
        };
        match c {
            StrutCell::Cubic => {
                for (i, &p) in CORNERS.iter().enumerate() {
                    for (j, &q) in CORNERS.iter().enumerate().skip(i + 1) {
                        if (i ^ j).count_ones() == 1 {
                            b.beam(p, q);
                        }
                    }
                }
            }
            StrutCell::Bcc => {
                for c in CORNERS {
                    b.beam([0.5; 3], c);
                }
            }
            StrutCell::Fcc => fcc(&mut b),
            StrutCell::Octet => {
                fcc(&mut b);
                for (i, &p) in FACES.iter().enumerate() {
                    for &q in FACES.iter().skip(i + 1) {
                        // Adjacent face centres are √½ apart, opposite ones 1.
                        if dist(p, q) < 0.9 {
                            b.beam(p, q);
                        }
                    }
                }
            }
            StrutCell::Kelvin => {
                let mut v: Vec<[f64; 3]> = Vec::with_capacity(24);
                for perm in [
                    [0, 1, 2],
                    [1, 2, 0],
                    [2, 0, 1],
                    [0, 2, 1],
                    [2, 1, 0],
                    [1, 0, 2],
                ] {
                    for s1 in [-0.25, 0.25] {
                        for s2 in [-0.5, 0.5] {
                            let base = [0.0, s1, s2];
                            let mut p = [0.5; 3];
                            for k in 0..3 {
                                p[perm[k]] += base[k];
                            }
                            if !v.contains(&p) {
                                v.push(p);
                            }
                        }
                    }
                }
                let edge = 0.25 * std::f64::consts::SQRT_2;
                for (i, &p) in v.iter().enumerate() {
                    for &q in v.iter().skip(i + 1) {
                        if (dist(p, q) - edge).abs() < 1e-9 {
                            b.beam(p, q);
                        }
                    }
                }
            }
            StrutCell::Diamond => {
                let inner = [
                    [0.25, 0.25, 0.25],
                    [0.75, 0.75, 0.25],
                    [0.75, 0.25, 0.75],
                    [0.25, 0.75, 0.75],
                ];
                let is_fcc = |q: [f64; 3]| {
                    let halves = q.iter().filter(|v| same(**v, 0.5)).count();
                    let ends = q
                        .iter()
                        .filter(|v| same(**v, 0.0) || same(**v, 1.0))
                        .count();
                    (halves == 0 && ends == 3) || (halves == 2 && ends == 1)
                };
                for a in inner {
                    for s in 0..8u32 {
                        let q =
                            [0, 1, 2].map(|k| a[k] + if s & (1 << k) != 0 { 0.25 } else { -0.25 });
                        if is_fcc(q) {
                            b.beam(a, q);
                        }
                    }
                }
            }
        }
        b.cell
    }
}

/// Floats per beam in the strut op's parameters: `a` (3), `b − a` (3), `1 / |b − a|²` (1).
pub(crate) const BEAM_PARAMS: usize = 7;

/// Tape parameters of a strut op: `[ax, ay, az, n_beams, beams…]` with the beams in mm
/// (unit-cell coordinates × cell size).
pub(crate) fn params(cell: &UnitCell, size: [f64; 3]) -> Vec<f64> {
    let mut k = Vec::with_capacity(4 + BEAM_PARAMS * cell.beams.len());
    k.extend_from_slice(&size);
    k.push(cell.beams.len() as f64);
    for [ia, ib] in &cell.beams {
        let a = cell.nodes[*ia as usize] * Point3::from_array(size);
        let b = cell.nodes[*ib as usize] * Point3::from_array(size);
        let ba = b - a;
        let bb = ba.length_squared();
        k.extend_from_slice(&[
            a.x,
            a.y,
            a.z,
            ba.x,
            ba.y,
            ba.z,
            if bb > 0.0 { 1.0 / bb } else { 0.0 },
        ]);
    }
    k
}

/// Distance from `q` to the closest beam axis of one cell (beams of [`params`]).
#[inline]
fn cell_min(beams: &[f64], q: [f64; 3], mut best: f64) -> f64 {
    for b in beams.chunks_exact(BEAM_PARAMS) {
        let pa = [q[0] - b[0], q[1] - b[1], q[2] - b[2]];
        let h = ((pa[0] * b[3] + pa[1] * b[4] + pa[2] * b[5]) * b[6]).clamp(0.0, 1.0);
        let d = [pa[0] - b[3] * h, pa[1] - b[4] * h, pa[2] - b[5] * h];
        let d2 = d[0] * d[0] + d[1] * d[1] + d[2] * d[2];
        if d2 < best {
            best = d2;
        }
    }
    best
}

/// Most neighbour cells searched per axis and side (the closest beam of the own cell is at
/// most a cell diagonal away, so this covers cells up to 16 : 1 anisotropy).
const MAX_RING: i32 = 16;

/// Exact distance (mm) from a lattice-frame point to the periodic beam skeleton of the strut
/// op with parameters `k` ([`params`]).
///
/// The own cell's beams give an upper bound `d`; every neighbour cell whose box lies closer
/// than `d` is searched too. A beam lies in the closure of a cell that lists it, so the result
/// is the exact minimum over the infinite lattice.
pub(crate) fn value(k: &[f64], p: [f64; 3]) -> f64 {
    let a = [k[0], k[1], k[2]];
    let nb = k[3] as usize;
    let beams = &k[4..4 + BEAM_PARAMS * nb];
    let mut q = [0.0; 3];
    for i in 0..3 {
        q[i] = p[i] - (p[i] / a[i]).floor() * a[i];
    }
    let mut best2 = cell_min(beams, q, f64::INFINITY);
    let best = best2.sqrt();
    let range = a.map(|ai| ((best / ai).floor() as i32 + 1).clamp(1, MAX_RING));
    for ox in -range[0]..=range[0] {
        for oy in -range[1]..=range[1] {
            for oz in -range[2]..=range[2] {
                if ox == 0 && oy == 0 && oz == 0 {
                    continue;
                }
                let o = [f64::from(ox), f64::from(oy), f64::from(oz)];
                // Squared distance from q to the neighbour's box [o·a, (o + 1)·a].
                let mut lb = 0.0;
                let mut qq = q;
                for i in 0..3 {
                    let lo = o[i] * a[i];
                    let e = (lo - q[i]).max(q[i] - (lo + a[i])).max(0.0);
                    lb += e * e;
                    qq[i] = q[i] - lo;
                }
                if lb < best2 {
                    best2 = cell_min(beams, qq, best2);
                }
            }
        }
    }
    best2.sqrt()
}
