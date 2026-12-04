//! Support points (AM-02 overhang sampling + islands), module docs step 1.

use std::collections::HashMap;

use amg_core::glam::{DVec2, DVec3};
use amg_jobs::JobCtx;
use amg_mesh::IndexedMesh;
use rayon::prelude::*;

use super::{PointKind, TreeOpts};
use crate::AmError;
use crate::overhang::{ANGLE_GUARD, CHUNK, FaceClass, LINEAR_GUARD, islands, normal_of};

/// A support point before its tip is fitted.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Sample {
    /// On the part, plate frame.
    pub(crate) contact: DVec3,
    /// Outward unit normal of the face there (−Z for islands).
    pub(crate) normal: DVec3,
    /// The face (`u32::MAX` for islands).
    pub(crate) face: u32,
    pub(crate) kind: PointKind,
}

/// Points closer than this share a grid cell row entry (same cell, same face height).
const SAME_HEIGHT: f64 = 1e-6;
/// Poisson-disk radius of the centroid fill, × spacing.
const FILL_RADIUS: f64 = 0.75;
/// Islands closer than this to an accepted point are skipped, × spacing.
const ISLAND_RADIUS: f64 = 0.5;
/// Spacing growth factor while the point cap is exceeded.
const GROW: f64 = 1.25;

/// The faces needing support: `Overhang`, plus (elevated items) the bottom `Contact` faces
/// steeper than α.
pub(crate) fn needs_support(
    pm: &IndexedMesh,
    class: &[FaceClass],
    elevated: bool,
    cos_alpha: f64,
) -> Vec<bool> {
    pm.tris
        .par_iter()
        .zip(class.par_iter())
        .map(|(t, &c)| match c {
            FaceClass::Overhang => true,
            FaceClass::Contact if elevated => {
                let (n, _) = normal_of(pm, t);
                -n.z > cos_alpha + ANGLE_GUARD
            }
            _ => false,
        })
        .collect()
}

/// Samples the support points; returns them with the spacing used.
pub(crate) fn sample(
    pm: &IndexedMesh,
    class: &[FaceClass],
    z_min: f64,
    elevated: bool,
    opts: &TreeOpts,
    ctx: &JobCtx,
) -> Result<(Vec<Sample>, f64), AmError> {
    let needs = needs_support(pm, class, elevated, opts.critical_angle.cos());
    ctx.checkpoint()?;
    let z: Vec<f64> = pm.positions.iter().map(|p| p.z).collect();
    // On the plate, minima in the contact slab stand on the plate; lifted, the lowest point
    // needs a support too.
    let tol = if elevated {
        -1.0
    } else {
        opts.contact_tolerance
    };
    let island_vertices = islands(pm, &z, z_min, tol);
    let mut spacing = opts.spacing;
    loop {
        ctx.checkpoint()?;
        let pts = sample_at(pm, &needs, &island_vertices, spacing);
        if pts.len() <= opts.max_points as usize {
            return Ok((pts, spacing));
        }
        let f = (pts.len() as f64 / f64::from(opts.max_points)).sqrt();
        spacing *= f.max(GROW);
    }
}

fn sample_at(
    pm: &IndexedMesh,
    needs: &[bool],
    island_vertices: &[amg_mesh::VertexId],
    s: f64,
) -> Vec<Sample> {
    // 1. Plate-aligned grid: cell centres ((i + ½)s, (j + ½)s) inside a face's projection.
    let mut hits: Vec<(i64, i64, f64, u32)> = pm
        .tris
        .par_chunks(CHUNK)
        .enumerate()
        .flat_map_iter(|(c, chunk)| {
            let mut out = Vec::new();
            for (k, t) in chunk.iter().enumerate() {
                let f = c * CHUNK + k;
                if !needs[f] {
                    continue;
                }
                rasterise(pm, t, s, f as u32, &mut out);
            }
            out
        })
        .collect();
    hits.par_sort_unstable_by(|a, b| {
        a.1.cmp(&b.1)
            .then(a.0.cmp(&b.0))
            .then(a.2.total_cmp(&b.2))
            .then(a.3.cmp(&b.3))
    });
    hits.dedup_by(|b, a| a.0 == b.0 && a.1 == b.1 && (b.2 - a.2).abs() <= SAME_HEIGHT);
    let mut out: Vec<Sample> = hits
        .iter()
        .map(|&(i, j, z, f)| {
            let (n, _) = normal_of(pm, &pm.tris[f as usize]);
            Sample {
                contact: DVec3::new((i as f64 + 0.5) * s, (j as f64 + 0.5) * s, z),
                normal: n,
                face: f,
                kind: PointKind::Overhang,
            }
        })
        .collect();

    // 2. Centroid fill (small regions, strips the grid missed), face order.
    let r = FILL_RADIUS * s;
    let mut hash = Hash3::new(r);
    for p in &out {
        hash.insert(p.contact);
    }
    for (f, t) in pm.tris.iter().enumerate() {
        if !needs[f] {
            continue;
        }
        let c = (pm.positions[t[0] as usize]
            + pm.positions[t[1] as usize]
            + pm.positions[t[2] as usize])
            / 3.0;
        if hash.any_within(c, r) {
            continue;
        }
        let (n, area) = normal_of(pm, t);
        if area <= 0.0 {
            continue;
        }
        hash.insert(c);
        out.push(Sample {
            contact: c,
            normal: n,
            face: f as u32,
            kind: PointKind::Region,
        });
    }

    // 3. Islands.
    for v in island_vertices {
        let p = pm.positions[v.0 as usize];
        if hash.any_within(p, ISLAND_RADIUS * s) {
            continue;
        }
        hash.insert(p);
        out.push(Sample {
            contact: p,
            normal: DVec3::NEG_Z,
            face: u32::MAX,
            kind: PointKind::Island,
        });
    }
    out
}

/// Grid cell centres inside the xy projection of face `t` (closed, with a tiny guard), with
/// the face height there.
fn rasterise(pm: &IndexedMesh, t: &[u32; 3], s: f64, f: u32, out: &mut Vec<(i64, i64, f64, u32)>) {
    let [a, b, c] = t.map(|i| pm.positions[i as usize]);
    let (a2, b2, c2) = (a.truncate(), b.truncate(), c.truncate());
    let det = (b2 - a2).perp_dot(c2 - a2);
    if det.abs() <= 1e-300 {
        return;
    }
    let lo = a2.min(b2).min(c2);
    let hi = a2.max(b2).max(c2);
    let i0 = ((lo.x / s) - 0.5).ceil() as i64;
    let i1 = ((hi.x / s) - 0.5).floor() as i64;
    let j0 = ((lo.y / s) - 0.5).ceil() as i64;
    let j1 = ((hi.y / s) - 0.5).floor() as i64;
    let guard = 1e-12 * det.abs();
    for j in j0..=j1 {
        for i in i0..=i1 {
            let p = DVec2::new((i as f64 + 0.5) * s, (j as f64 + 0.5) * s);
            let wa = (b2 - p).perp_dot(c2 - p) / det;
            let wb = (c2 - p).perp_dot(a2 - p) / det;
            let wc = 1.0 - wa - wb;
            let g = guard / det.abs();
            if wa >= -g && wb >= -g && wc >= -g {
                out.push((i, j, wa * a.z + wb * b.z + wc * c.z, f));
            }
        }
    }
}

/// A 3D hash of points for radius queries (cell = radius).
struct Hash3 {
    cell: f64,
    map: HashMap<(i64, i64, i64), Vec<DVec3>>,
}

impl Hash3 {
    fn new(cell: f64) -> Self {
        Hash3 {
            cell,
            map: HashMap::new(),
        }
    }

    fn key(&self, p: DVec3) -> (i64, i64, i64) {
        (
            (p.x / self.cell).floor() as i64,
            (p.y / self.cell).floor() as i64,
            (p.z / self.cell).floor() as i64,
        )
    }

    fn insert(&mut self, p: DVec3) {
        let k = self.key(p);
        self.map.entry(k).or_default().push(p);
    }

    /// Any stored point within `r` (≤ the cell size) of `p`.
    fn any_within(&self, p: DVec3, r: f64) -> bool {
        let (x, y, z) = self.key(p);
        let r2 = r * r - LINEAR_GUARD;
        for dz in -1..=1 {
            for dy in -1..=1 {
                for dx in -1..=1 {
                    if let Some(v) = self.map.get(&(x + dx, y + dy, z + dz))
                        && v.iter().any(|q| (*q - p).length_squared() < r2)
                    {
                        return true;
                    }
                }
            }
        }
        false
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn grid_points_fall_inside_the_projection() {
        // A downward square 10 × 10 at z = 5 (two faces), pitch 2: 25 points, none doubled on
        // the diagonal.
        let p = vec![
            DVec3::new(0.0, 0.0, 5.0),
            DVec3::new(10.0, 0.0, 5.0),
            DVec3::new(10.0, 10.0, 5.0),
            DVec3::new(0.0, 10.0, 5.0),
        ];
        let m = IndexedMesh::new(p, vec![[0, 2, 1], [0, 3, 2]]).unwrap();
        let pts = sample_at(&m, &[true, true], &[], 2.0);
        let grid = pts.iter().filter(|s| s.kind == PointKind::Overhang).count();
        assert_eq!(grid, 25);
        assert!(pts.iter().all(|s| (s.contact.z - 5.0).abs() < 1e-12));
        assert!(pts.iter().all(|s| (s.normal.z + 1.0).abs() < 1e-12));
    }

    #[test]
    fn a_strip_narrower_than_the_pitch_gets_centroid_points() {
        let mut p = Vec::new();
        let mut tris = Vec::new();
        for k in 0..20u32 {
            let x = f64::from(k) * 2.0;
            p.push(DVec3::new(x, 0.1, 5.0));
            p.push(DVec3::new(x, 0.6, 5.0));
        }
        for k in 0..19u32 {
            let (a, b, c, d) = (2 * k, 2 * k + 1, 2 * k + 2, 2 * k + 3);
            tris.push([a, b, c]);
            tris.push([b, d, c]);
        }
        let m = IndexedMesh::new(p, tris).unwrap();
        let needs = vec![true; m.tris.len()];
        let pts = sample_at(&m, &needs, &[], 3.0);
        assert!(pts.iter().all(|s| s.kind == PointKind::Region));
        // ~38 mm strip at 0.75 × 3 mm disc spacing.
        assert!(pts.len() >= 12, "{}", pts.len());
    }
}
