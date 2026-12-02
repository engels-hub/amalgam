//! Evaluation of an explicit [`BeamGraph`] (design note §7.3): exact round-cone distances
//! through a uniform grid of beam bounding boxes.

use amg_core::{Aabb3, Point3, Vec3};

use super::BeamGraph;

/// One round cone (the convex hull of two balls), with its shape-only terms precomputed
/// (Quilez's `sdRoundCone`).
#[derive(Clone, Copy, Debug)]
struct Cone {
    a: Point3,
    ba: Vec3,
    r1: f64,
    r2: f64,
    l2: f64,
    rr: f64,
    a2: f64,
    il2: f64,
    /// The larger ball contains the smaller one (or the beam has no length): the shape is
    /// that ball.
    ball: Option<(Point3, f64)>,
}

impl Cone {
    fn new(a: Point3, b: Point3, r1: f64, r2: f64) -> Cone {
        let ba = b - a;
        let l2 = ba.length_squared();
        let rr = r1 - r2;
        let a2 = l2 - rr * rr;
        let ball = if a2 <= 1e-12 * l2.max(r1 * r1).max(r2 * r2) {
            Some(if r1 >= r2 { (a, r1) } else { (b, r2) })
        } else {
            None
        };
        Cone {
            a,
            ba,
            r1,
            r2,
            l2,
            rr,
            a2,
            il2: if l2 > 0.0 { 1.0 / l2 } else { 0.0 },
            ball,
        }
    }

    fn bounds(&self) -> Aabb3 {
        let b = self.a + self.ba;
        Aabb3::new(self.a, self.a)
            .expanded(self.r1)
            .union(&Aabb3::new(b, b).expanded(self.r2))
    }

    /// Exact signed distance.
    #[inline]
    fn dist(&self, p: Point3) -> f64 {
        if let Some((c, r)) = self.ball {
            return (p - c).length() - r;
        }
        let pa = p - self.a;
        let y = pa.dot(self.ba);
        let z = y - self.l2;
        let x2 = (pa * self.l2 - self.ba * y).length_squared();
        let y2 = y * y * self.l2;
        let z2 = z * z * self.l2;
        let k = sign(self.rr) * self.rr * self.rr * x2;
        if sign(z) * self.a2 * z2 > k {
            return (x2 + z2).sqrt() * self.il2 - self.r2;
        }
        if sign(y) * self.a2 * y2 < k {
            return (x2 + y2).sqrt() * self.il2 - self.r1;
        }
        ((x2 * self.a2 * self.il2).sqrt() + y * self.rr) * self.il2 - self.r1
    }
}

/// GLSL `sign`: 0 for 0.
#[inline]
fn sign(v: f64) -> f64 {
    if v > 0.0 {
        1.0
    } else if v < 0.0 {
        -1.0
    } else {
        0.0
    }
}

/// Exact signed distance to the round cone `a`–`b` with end radii `r1`, `r2` (tests).
pub(crate) fn round_cone(p: Point3, a: Point3, b: Point3, r1: f64, r2: f64) -> f64 {
    Cone::new(a, b, r1, r2).dist(p)
}

/// A beam graph prepared for queries: its round cones (and balls) binned into a uniform grid.
#[derive(Debug)]
pub(crate) struct BeamIndex {
    cones: Vec<Cone>,
    origin: Point3,
    cell: f64,
    dims: [i32; 3],
    /// CSR: cell `i` holds `items[offsets[i]..offsets[i + 1]]`.
    offsets: Vec<u32>,
    items: Vec<u32>,
}

/// Most grid cells per axis.
const MAX_DIM: f64 = 256.0;

impl BeamIndex {
    /// Builds the index. `g` must be validated (non-empty, positive radii).
    pub(crate) fn new(g: &BeamGraph) -> BeamIndex {
        let mut cones: Vec<Cone> = g
            .beams
            .iter()
            .map(|b| Cone::new(g.nodes[b.a as usize], g.nodes[b.b as usize], b.r_a, b.r_b))
            .collect();
        if let Some(r) = g.ball_radius {
            cones.extend(g.nodes.iter().map(|&n| Cone::new(n, n, r, r)));
        }
        let boxes: Vec<Aabb3> = cones.iter().map(Cone::bounds).collect();
        let all = boxes.iter().fold(Aabb3::EMPTY, |a, b| a.union(b));
        let size = all.size().max(Vec3::splat(1e-9));
        // About one cone per cell, at most 256 cells per axis.
        let per = (size.x * size.y * size.z / cones.len() as f64).cbrt();
        let cell = per
            .max(size.max_element() / MAX_DIM)
            .max(1e-9 * (1.0 + all.max.abs().max_element()));
        let dims = [0, 1, 2].map(|i| ((size[i] / cell).ceil() as i32).clamp(1, MAX_DIM as i32));
        let n_cells = dims.iter().map(|&d| d as usize).product::<usize>();
        let idx = |p: Point3, i: usize, d: i32| -> i32 {
            (((p[i] - all.min[i]) / cell).floor() as i32).clamp(0, d - 1)
        };
        let mut counts = vec![0u32; n_cells + 1];
        let span = |b: &Aabb3| -> [[i32; 2]; 3] {
            [0, 1, 2].map(|i| [idx(b.min, i, dims[i]), idx(b.max, i, dims[i])])
        };
        let lin = |x: i32, y: i32, z: i32| ((z * dims[1] + y) * dims[0] + x) as usize;
        for b in &boxes {
            let s = span(b);
            for z in s[2][0]..=s[2][1] {
                for y in s[1][0]..=s[1][1] {
                    for x in s[0][0]..=s[0][1] {
                        counts[lin(x, y, z) + 1] += 1;
                    }
                }
            }
        }
        for i in 0..n_cells {
            counts[i + 1] += counts[i];
        }
        let mut fill = counts.clone();
        let mut items = vec![0u32; counts[n_cells] as usize];
        for (k, b) in boxes.iter().enumerate() {
            let s = span(b);
            for z in s[2][0]..=s[2][1] {
                for y in s[1][0]..=s[1][1] {
                    for x in s[0][0]..=s[0][1] {
                        let c = lin(x, y, z);
                        items[fill[c] as usize] = k as u32;
                        fill[c] += 1;
                    }
                }
            }
        }
        BeamIndex {
            cones,
            origin: all.min,
            cell,
            dims,
            offsets: counts,
            items,
        }
    }

    /// Exact signed distance to the union of the round cones (and balls).
    ///
    /// Searches Chebyshev rings of grid cells around the cell nearest to `p` and stops when
    /// the cells not visited yet are all farther than the best distance found: every cone lies
    /// in the boxes of the cells it is binned into.
    pub(crate) fn dist(&self, p: Point3) -> f64 {
        if p.is_nan() {
            return f64::NAN;
        }
        let d = self.dims;
        let hi =
            self.origin + Vec3::new(f64::from(d[0]), f64::from(d[1]), f64::from(d[2])) * self.cell;
        let grid_dist = (self.origin - p).max(p - hi).max(Vec3::ZERO).length();
        let c = [0, 1, 2]
            .map(|i| (((p[i] - self.origin[i]) / self.cell).floor() as i32).clamp(0, d[i] - 1));
        let mut best = f64::INFINITY;
        let max_k = d[0].max(d[1]).max(d[2]);
        for k in 0..=max_k {
            // Lower bound on the distance to any cell at Chebyshev distance ≥ k: the planes of
            // the faces of the (k−1)-cube that are inside the grid.
            let mut lb = f64::INFINITY;
            let mut more = false;
            if k == 0 {
                lb = 0.0;
                more = true;
            } else {
                for i in 0..3 {
                    if c[i] - k >= 0 {
                        more = true;
                        let plane = self.origin[i] + f64::from(c[i] - k + 1) * self.cell;
                        lb = lb.min(p[i] - plane);
                    }
                    if c[i] + k < d[i] {
                        more = true;
                        let plane = self.origin[i] + f64::from(c[i] + k) * self.cell;
                        lb = lb.min(plane - p[i]);
                    }
                }
            }
            if !more || grid_dist.max(lb) > best {
                break;
            }
            let lo = c.map(|v| v - k);
            let hi = c.map(|v| v + k);
            for z in lo[2].max(0)..=hi[2].min(d[2] - 1) {
                for y in lo[1].max(0)..=hi[1].min(d[1] - 1) {
                    let on_yz = z == lo[2] || z == hi[2] || y == lo[1] || y == hi[1];
                    let mut x = lo[0].max(0);
                    while x <= hi[0].min(d[0] - 1) {
                        let cell = ((z * d[1] + y) * d[0] + x) as usize;
                        let (s, e) = (self.offsets[cell] as usize, self.offsets[cell + 1] as usize);
                        for &i in &self.items[s..e] {
                            let v = self.cones[i as usize].dist(p);
                            if v < best {
                                best = v;
                            }
                        }
                        // Inside the ring's shell only the two x ends belong to ring k.
                        if on_yz || x == hi[0] {
                            x += 1;
                        } else {
                            x = hi[0];
                        }
                    }
                }
            }
        }
        best
    }
}
