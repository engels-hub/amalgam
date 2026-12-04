//! Direction sets on S²: the Fibonacci sphere (note §5.2 step 3) and the area-weighted
//! normal histogram on a geodesic grid (step 2).

use std::collections::BTreeMap;

use amg_core::glam::DVec3;
use rayon::prelude::*;

/// `n` Fibonacci-sphere directions (golden-angle spiral, z from +1 to −1), deterministic.
pub fn fibonacci_sphere(n: u32) -> Vec<DVec3> {
    let golden = std::f64::consts::PI * (3.0 - 5f64.sqrt());
    (0..n)
        .map(|i| {
            let z = 1.0 - (2.0 * f64::from(i) + 1.0) / f64::from(n);
            let r = (1.0 - z * z).max(0.0).sqrt();
            let phi = f64::from(i) * golden;
            DVec3::new(r * phi.cos(), r * phi.sin(), z)
        })
        .collect()
}

/// Geodesic grid: the vertices of an icosphere and their neighbours.
pub(crate) struct Geodesic {
    pub(crate) verts: Vec<DVec3>,
    adj: Vec<Vec<u32>>,
}

impl Geodesic {
    /// Icosahedron subdivided `level` times (level 4: 2 562 vertices).
    pub(crate) fn new(level: u32) -> Geodesic {
        let t = (1.0 + 5f64.sqrt()) / 2.0;
        let mut verts: Vec<DVec3> = [
            (-1.0, t, 0.0),
            (1.0, t, 0.0),
            (-1.0, -t, 0.0),
            (1.0, -t, 0.0),
            (0.0, -1.0, t),
            (0.0, 1.0, t),
            (0.0, -1.0, -t),
            (0.0, 1.0, -t),
            (t, 0.0, -1.0),
            (t, 0.0, 1.0),
            (-t, 0.0, -1.0),
            (-t, 0.0, 1.0),
        ]
        .iter()
        .map(|&(x, y, z)| DVec3::new(x, y, z).normalize())
        .collect();
        let mut tris: Vec<[u32; 3]> = vec![
            [0, 11, 5],
            [0, 5, 1],
            [0, 1, 7],
            [0, 7, 10],
            [0, 10, 11],
            [1, 5, 9],
            [5, 11, 4],
            [11, 10, 2],
            [10, 7, 6],
            [7, 1, 8],
            [3, 9, 4],
            [3, 4, 2],
            [3, 2, 6],
            [3, 6, 8],
            [3, 8, 9],
            [4, 9, 5],
            [2, 4, 11],
            [6, 2, 10],
            [8, 6, 7],
            [9, 8, 1],
        ];
        for _ in 0..level {
            let mut mid: BTreeMap<(u32, u32), u32> = BTreeMap::new();
            let mut next = Vec::with_capacity(tris.len() * 4);
            for t in &tris {
                let mut m = [0u32; 3];
                for k in 0..3 {
                    let (a, b) = (t[k], t[(k + 1) % 3]);
                    let key = (a.min(b), a.max(b));
                    m[k] = *mid.entry(key).or_insert_with(|| {
                        verts.push((verts[a as usize] + verts[b as usize]).normalize());
                        (verts.len() - 1) as u32
                    });
                }
                next.push([t[0], m[0], m[2]]);
                next.push([t[1], m[1], m[0]]);
                next.push([t[2], m[2], m[1]]);
                next.push([m[0], m[1], m[2]]);
            }
            tris = next;
        }
        let mut adj = vec![Vec::new(); verts.len()];
        for t in &tris {
            for k in 0..3 {
                let (a, b) = (t[k], t[(k + 1) % 3]);
                adj[a as usize].push(b);
                adj[b as usize].push(a);
            }
        }
        for a in &mut adj {
            a.sort_unstable();
            a.dedup();
        }
        Geodesic { verts, adj }
    }

    /// Index of the grid vertex nearest to unit `n`: the best of the 12 icosahedron vertices,
    /// then a greedy walk over neighbours (exact on the geodesic Delaunay graph up to ties).
    pub(crate) fn nearest(&self, n: DVec3) -> u32 {
        let mut best = 0u32;
        let mut bd = f64::NEG_INFINITY;
        for (i, v) in self.verts.iter().take(12).enumerate() {
            let d = v.dot(n);
            if d > bd {
                bd = d;
                best = i as u32;
            }
        }
        loop {
            let mut moved = false;
            for &j in &self.adj[best as usize] {
                let d = self.verts[j as usize].dot(n);
                if d > bd {
                    bd = d;
                    best = j;
                    moved = true;
                }
            }
            if !moved {
                return best;
            }
        }
    }
}

/// The `k` heaviest cells of the area-weighted histogram of the face normals on the level-4
/// geodesic grid, as their area-weighted mean normals (unit), heaviest first (ties: cell
/// index). Degenerate faces (zero normal or area) are ignored.
pub(crate) fn normal_clusters(normals: &[DVec3], areas: &[f64], k: usize) -> Vec<DVec3> {
    if k == 0 {
        return Vec::new();
    }
    let g = Geodesic::new(4);
    let nc = g.verts.len();
    const BLOCK: usize = 65_536;
    let parts: Vec<Vec<(f64, DVec3)>> = normals
        .par_chunks(BLOCK)
        .zip(areas.par_chunks(BLOCK))
        .map(|(ns, as_)| {
            let mut acc = vec![(0.0, DVec3::ZERO); nc];
            for (&n, &a) in ns.iter().zip(as_) {
                if a > 0.0 && n != DVec3::ZERO {
                    let c = g.nearest(n) as usize;
                    acc[c].0 += a;
                    acc[c].1 += n * a;
                }
            }
            acc
        })
        .collect();
    let mut acc = vec![(0.0, DVec3::ZERO); nc];
    for p in parts {
        for (a, b) in acc.iter_mut().zip(p) {
            a.0 += b.0;
            a.1 += b.1;
        }
    }
    let mut order: Vec<usize> = (0..nc).filter(|&c| acc[c].0 > 0.0).collect();
    order.sort_by(|&a, &b| acc[b].0.total_cmp(&acc[a].0).then(a.cmp(&b)));
    order
        .into_iter()
        .filter_map(|c| {
            let n = acc[c].1.normalize_or_zero();
            (n != DVec3::ZERO).then_some(n)
        })
        .take(k)
        .collect()
}

#[cfg(test)]
#[allow(clippy::expect_used, clippy::unwrap_used, reason = "test")]
mod tests {
    use super::*;

    #[test]
    fn level_four_grid_has_2562_cells_and_greedy_nearest_is_exact() {
        let g = Geodesic::new(4);
        assert_eq!(g.verts.len(), 2562);
        for d in fibonacci_sphere(3000) {
            let brute = g
                .verts
                .iter()
                .map(|v| v.dot(d))
                .fold(f64::NEG_INFINITY, f64::max);
            let got = g.verts[g.nearest(d) as usize].dot(d);
            assert!(got >= brute - 1e-12, "greedy walk missed the nearest cell");
        }
    }

    #[test]
    fn fibonacci_points_are_unit_and_cover_the_sphere() {
        let p = fibonacci_sphere(1024);
        assert!(p.iter().all(|v| (v.length() - 1.0).abs() < 1e-12));
        let mean = p.iter().copied().sum::<DVec3>() / 1024.0;
        assert!(mean.length() < 1e-2);
    }

    #[test]
    fn clusters_of_a_box_are_its_six_face_normals_by_area() {
        let normals = [
            DVec3::Z,
            DVec3::NEG_Z,
            DVec3::X,
            DVec3::NEG_X,
            DVec3::Y,
            DVec3::NEG_Y,
        ];
        let areas = [6.0, 6.0, 2.0, 2.0, 3.0, 3.0];
        let c = normal_clusters(&normals, &areas, 10);
        assert_eq!(c.len(), 6);
        assert!(c[0].dot(DVec3::Z) > 0.999 || c[0].dot(DVec3::NEG_Z) > 0.999);
        assert!(c[4].dot(DVec3::X).abs() > 0.999);
    }
}
