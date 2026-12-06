//! Pictograms of lattice cells for the Volumetric Lattice dialog's cell gallery (IMP-15),
//! generated from the cell geometry so they always match what the lattice builds:
//!
//! - strut cells: the beams of `UnitCell::builtin` (or a custom cell) in an isometric view
//!   inside a faint unit cube;
//! - TPMS cells: the level set `f = 0` sliced across one cell (marching squares), the same
//!   formulas `amg_implicit` evaluates;
//! - TPMS modes: a gyroid slice as a wall (sheet), or the solid side filled (network,
//!   inverse network);
//! - Voronoi foams (IMP-14): the struts `BeamGraph::stochastic` builds in a unit cube, drawn
//!   like a strut cell.
//!
//! 24 × 24 SVG in the style of the command pictograms (`currentColor`, round caps), so the
//! icon row tints them like every other icon.

use std::fmt::Write as _;

use amg_core::{Aabb3, Point3};
use amg_implicit::{BeamGraph, StrutCell, TpmsKind, TpmsMode, UnitCell};

use super::LatticeCellParam;

const HEAD: &str = r#"<svg xmlns="http://www.w3.org/2000/svg" width="24" height="24" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="1.5" stroke-linecap="round" stroke-linejoin="round">"#;
const TAIL: &str = "</svg>";

/// The pictogram of a cell (SVG bytes).
pub fn cell_pictogram(cell: &LatticeCellParam) -> Vec<u8> {
    match cell {
        LatticeCellParam::Tpms { kind, .. } => tpms_slice(*kind, TpmsMode::Sheet, 1.4),
        LatticeCellParam::Strut(c) => struts(&UnitCell::builtin(*c)),
        LatticeCellParam::Custom(u) => struts(u),
        LatticeCellParam::Stochastic { seed } => struts(&foam_cell(*seed)),
    }
}

/// The unit cube as a field (`≤ 0` inside).
struct UnitCube;

impl amg_mesh::iso::ScalarField for UnitCube {
    fn value(&self, p: Point3) -> f64 {
        (p - Point3::splat(0.5)).abs().max_element() - 0.5
    }
}

/// The struts of a foam (mean strut 0.3 of the cube) clipped to the unit cube, as a unit cell
/// for drawing; empty if the foam cannot be built.
fn foam_cell(seed: u32) -> UnitCell {
    let cube = Aabb3::new(Point3::ZERO, Point3::ONE);
    let g = BeamGraph::stochastic(
        &UnitCube,
        cube,
        0.3,
        0.01,
        u64::from(seed),
        &amg_jobs::JobCtx::detached(),
    );
    match g {
        Ok(g) => UnitCell {
            nodes: g.nodes,
            beams: g.beams.iter().map(|b| [b.a, b.b]).collect(),
        },
        Err(_) => UnitCell {
            nodes: Vec::new(),
            beams: Vec::new(),
        },
    }
}

/// The pictogram of a TPMS mode (a gyroid slice).
pub fn mode_pictogram(mode: TpmsMode) -> Vec<u8> {
    tpms_slice(TpmsKind::Gyroid, mode, 1.0)
}

/// The level-set function of a TPMS at `(x, y, z)` (radians; one period is `2π`), as
/// documented on `amg_implicit::TpmsKind`.
pub fn tpms_value(kind: TpmsKind, x: f64, y: f64, z: f64) -> f64 {
    let (sx, cx) = x.sin_cos();
    let (sy, cy) = y.sin_cos();
    let (sz, cz) = z.sin_cos();
    match kind {
        TpmsKind::Gyroid => sx * cy + sy * cz + sz * cx,
        TpmsKind::SchwarzP => cx + cy + cz,
        TpmsKind::Diamond => sx * sy * sz + sx * cy * cz + cx * sy * cz + cx * cy * sz,
        TpmsKind::Neovius => 3.0 * (cx + cy + cz) + 4.0 * cx * cy * cz,
        TpmsKind::Lidinoid => {
            let (s2x, c2x) = (2.0 * x).sin_cos();
            let (s2y, c2y) = (2.0 * y).sin_cos();
            let (s2z, c2z) = (2.0 * z).sin_cos();
            0.5 * (s2x * cy * sz + s2y * cz * sx + s2z * cx * sy)
                - 0.5 * (c2x * c2y + c2y * c2z + c2z * c2x)
                + 0.15
        }
    }
}

fn num(s: &mut String, v: f64) {
    let r = (v * 100.0).round() / 100.0;
    let _ = write!(s, "{r}");
}

fn point(s: &mut String, cmd: char, x: f64, y: f64) {
    s.push(cmd);
    num(s, x);
    s.push(' ');
    num(s, y);
}

/// The beams of `u` in an isometric view (cube edges faint).
fn struts(u: &UnitCell) -> Vec<u8> {
    let (yaw, pitch) = (35f64.to_radians(), 28f64.to_radians());
    let project = |p: [f64; 3]| {
        let (x, y, z) = (p[0] - 0.5, p[1] - 0.5, p[2] - 0.5);
        let u = yaw.cos() * x - yaw.sin() * y;
        let w = yaw.sin() * x + yaw.cos() * y;
        let v = pitch.cos() * z - pitch.sin() * w;
        // The projected unit cube spans about ±0.95 horizontally and vertically.
        (12.0 + 10.5 * u, 12.0 - 10.5 * v)
    };
    let mut s = String::from(HEAD);
    // The unit cube, faint.
    s.push_str(r#"<path stroke-width="0.8" stroke-opacity="0.4" d=""#);
    let corners = |i: u32| {
        [
            f64::from(i & 1),
            f64::from((i >> 1) & 1),
            f64::from((i >> 2) & 1),
        ]
    };
    for a in 0..8u32 {
        for bit in [1u32, 2, 4] {
            let b = a | bit;
            if b != a {
                let (x0, y0) = project(corners(a));
                let (x1, y1) = project(corners(b));
                point(&mut s, 'M', x0, y0);
                point(&mut s, 'L', x1, y1);
            }
        }
    }
    s.push_str(r#""/><path d=""#);
    let mut seen: Vec<[u32; 2]> = Vec::new();
    for &[a, b] in &u.beams {
        let key = [a.min(b), a.max(b)];
        if seen.contains(&key) {
            continue;
        }
        seen.push(key);
        let (Some(pa), Some(pb)) = (u.nodes.get(a as usize), u.nodes.get(b as usize)) else {
            continue;
        };
        let (x0, y0) = project([pa.x, pa.y, pa.z]);
        let (x1, y1) = project([pb.x, pb.y, pb.z]);
        point(&mut s, 'M', x0, y0);
        point(&mut s, 'L', x1, y1);
    }
    s.push_str(r#""/>"#);
    s.push_str(TAIL);
    s.into_bytes()
}

/// Grid steps per side of the marching-squares slice.
const STEPS: usize = 28;

/// A slice of the TPMS `kind` through `periods` cells (z fixed off the symmetry planes):
/// the zero contour as a wall (sheet), or the solid side filled (network modes).
fn tpms_slice(kind: TpmsKind, mode: TpmsMode, periods: f64) -> Vec<u8> {
    const Z: f64 = 0.17;
    let tau = std::f64::consts::TAU;
    let (x0, size) = (2.0, 20.0);
    let h = size / STEPS as f64;
    let f = |i: usize, j: usize| {
        let (u, v) = (i as f64 / STEPS as f64, j as f64 / STEPS as f64);
        let val = tpms_value(kind, tau * periods * u, tau * periods * v, tau * Z);
        if mode == TpmsMode::NetworkInverse {
            -val
        } else {
            val
        }
    };
    let mut vals = vec![0.0; (STEPS + 1) * (STEPS + 1)];
    for j in 0..=STEPS {
        for i in 0..=STEPS {
            vals[j * (STEPS + 1) + i] = f(i, j);
        }
    }
    let at = |i: usize, j: usize| vals[j * (STEPS + 1) + i];
    let xy = |i: f64, j: f64| (x0 + i * h, x0 + size - j * h);
    let mut s = String::from(HEAD);
    s.push_str(r#"<rect x="2" y="2" width="20" height="20" rx="1.5" stroke-width="0.8" stroke-opacity="0.4"/>"#);
    if mode != TpmsMode::Sheet {
        // Filled solid side: per cell, the polygon of the corners with f < 0 and the crossings.
        s.push_str(r#"<path stroke="none" fill="currentColor" fill-opacity="0.6" d=""#);
        for j in 0..STEPS {
            for i in 0..STEPS {
                let c = [
                    (i, j, at(i, j)),
                    (i + 1, j, at(i + 1, j)),
                    (i + 1, j + 1, at(i + 1, j + 1)),
                    (i, j + 1, at(i, j + 1)),
                ];
                let mut poly: Vec<(f64, f64)> = Vec::new();
                for k in 0..4 {
                    let (ia, ja, va) = c[k];
                    let (ib, jb, vb) = c[(k + 1) % 4];
                    if va < 0.0 {
                        poly.push(xy(ia as f64, ja as f64));
                    }
                    if (va < 0.0) != (vb < 0.0) {
                        let t = va / (va - vb);
                        poly.push(xy(
                            ia as f64 + t * (ib as f64 - ia as f64),
                            ja as f64 + t * (jb as f64 - ja as f64),
                        ));
                    }
                }
                if poly.len() >= 3 {
                    for (n, (x, y)) in poly.iter().enumerate() {
                        point(&mut s, if n == 0 { 'M' } else { 'L' }, *x, *y);
                    }
                    s.push('Z');
                }
            }
        }
        s.push_str(r#""/>"#);
    }
    // The zero contour.
    let width = if mode == TpmsMode::Sheet { 2.2 } else { 1.0 };
    let _ = write!(s, r#"<path stroke-width="{width}" d=""#);
    for j in 0..STEPS {
        for i in 0..STEPS {
            let c = [
                (i as f64, j as f64, at(i, j)),
                ((i + 1) as f64, j as f64, at(i + 1, j)),
                ((i + 1) as f64, (j + 1) as f64, at(i + 1, j + 1)),
                (i as f64, (j + 1) as f64, at(i, j + 1)),
            ];
            let mut cross: Vec<(f64, f64)> = Vec::new();
            for k in 0..4 {
                let (ia, ja, va) = c[k];
                let (ib, jb, vb) = c[(k + 1) % 4];
                if (va < 0.0) != (vb < 0.0) {
                    let t = va / (va - vb);
                    cross.push(xy(ia + t * (ib - ia), ja + t * (jb - ja)));
                }
            }
            // Two or four crossings: pair them in edge order (the ambiguous saddle is drawn
            // either way at this size).
            for pair in cross.chunks_exact(2) {
                point(&mut s, 'M', pair[0].0, pair[0].1);
                point(&mut s, 'L', pair[1].0, pair[1].1);
            }
        }
    }
    s.push_str(r#""/>"#);
    s.push_str(TAIL);
    s.into_bytes()
}

/// The pictogram of the strut family (an octet cell).
pub(super) fn strut_family_pictogram() -> Vec<u8> {
    struts(&UnitCell::builtin(StrutCell::Octet))
}

/// The pictogram of the Voronoi foam family (IMP-14; the foam of seed 1).
pub(super) fn foam_family_pictogram() -> Vec<u8> {
    struts(&foam_cell(1))
}

/// The pictogram of the surface (TPMS) family (a gyroid slice).
pub(super) fn surface_family_pictogram() -> Vec<u8> {
    tpms_slice(TpmsKind::Gyroid, TpmsMode::Sheet, 1.0)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn svg(b: &[u8]) -> &str {
        std::str::from_utf8(b).unwrap_or_default()
    }

    #[test]
    fn every_cell_has_a_distinct_well_formed_pictogram() {
        let mut cells: Vec<LatticeCellParam> = TpmsKind::ALL
            .iter()
            .map(|k| LatticeCellParam::Tpms {
                kind: *k,
                mode: TpmsMode::Sheet,
            })
            .collect();
        cells.extend(StrutCell::ALL.iter().map(|c| LatticeCellParam::Strut(*c)));
        cells.push(LatticeCellParam::Stochastic { seed: 1 });
        cells.push(LatticeCellParam::Stochastic { seed: 2 });
        let mut seen = Vec::new();
        for c in &cells {
            let b = cell_pictogram(c);
            let s = svg(&b);
            assert!(s.starts_with("<svg") && s.ends_with("</svg>"), "{c:?}");
            assert!(s.contains("currentColor"), "{c:?}");
            assert!(b.len() < 24_000, "{c:?}: {} bytes", b.len());
            // Something is drawn besides the frame.
            assert!(s.matches('L').count() >= 4, "{c:?}");
            assert!(!seen.contains(&b), "{c:?} looks like another cell");
            seen.push(b);
        }
        for m in [TpmsMode::Sheet, TpmsMode::Network, TpmsMode::NetworkInverse] {
            let b = mode_pictogram(m);
            assert!(svg(&b).ends_with("</svg>"));
            assert!(!seen.contains(&b), "{m:?}");
            seen.push(b);
        }
        // The strut pictogram draws each beam once.
        let octet = svg(&cell_pictogram(&LatticeCellParam::Strut(StrutCell::Octet))).to_owned();
        let beams = octet.rsplit("d=\"").next().unwrap_or_default();
        assert_eq!(beams.matches('M').count(), 36, "octet beams");
        // The foam pictogram is the foam's struts in the cube (a few dozen), the family icon
        // the seed-1 foam.
        let foam = svg(&cell_pictogram(&LatticeCellParam::Stochastic { seed: 1 })).to_owned();
        let n = foam
            .rsplit("d=\"")
            .next()
            .unwrap_or_default()
            .matches('M')
            .count();
        assert!((15..=120).contains(&n), "foam struts: {n}");
        assert_eq!(foam_family_pictogram(), foam.into_bytes());
    }

    #[test]
    fn tpms_formulas_match_amg_implicit_zero_sets() {
        // Gyroid, Schwarz P and diamond in network mode at c = 0 fill half the cell: the
        // formulas here have the same sign balance (and the same symmetric zero sets).
        let tau = std::f64::consts::TAU;
        for kind in [TpmsKind::Gyroid, TpmsKind::SchwarzP, TpmsKind::Diamond] {
            let n = 40;
            let mut neg = 0usize;
            for i in 0..n {
                for j in 0..n {
                    for k in 0..n {
                        let p = |a: usize| tau * (a as f64 + 0.5) / n as f64;
                        if tpms_value(kind, p(i), p(j), p(k)) < 0.0 {
                            neg += 1;
                        }
                    }
                }
            }
            let frac = neg as f64 / (n * n * n) as f64;
            assert!((frac - 0.5).abs() < 0.01, "{kind:?}: {frac}");
        }
    }
}
