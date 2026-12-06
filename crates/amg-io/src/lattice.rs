//! 3MF beam lattices (IO-18; Beam Lattice extension 1.2.0 with its balls namespace).
//!
//! A [`BeamLattice`] is the explicit strut form of a [`SceneObject`](crate::SceneObject):
//! nodes in object space (mm) joined by beams, each a conical frustum between two radii with
//! a cap at either end ([`BeamCap`]), plus optional balls at the nodes ([`BallMode`]). It is
//! what S08's `amg_implicit::BeamGraph` maps to (the conversion lives in `amg-features::io`,
//! which sees both crates): sphere caps, and balls of `ball_radius` at every node when set.
//!
//! The 3MF reader keeps a lattice as it is when asked to
//! ([`ThreeMfReadOptions::beams_as_mesh`](crate::ThreeMfReadOptions::beams_as_mesh) `= false`);
//! otherwise, and for every writer except 3MF, [`Scene::mesh_beams`](crate::Scene::mesh_beams)
//! turns it into triangles with [`BeamLattice::to_mesh`]: one closed frustum per beam (flat or
//! hemisphere ends) and one closed sphere per node that has a sphere cap or a ball. The
//! shells overlap and are not unioned; slicers fill them with the positive (nonzero) rule,
//! which is the union the extension defines.

use std::f64::consts::{FRAC_PI_2, TAU};

use amg_core::{Point3, Vec3};
use amg_jobs::JobCtx;
use amg_mesh::IndexedMesh;
use rayon::prelude::*;

use crate::error::IoError;

/// Segments around a beam (and a ball) when a lattice becomes triangles: the chord of a
/// 30° arc deviates 3.4 % of the radius from the circle.
pub const BEAM_MESH_SEGMENTS: u32 = 12;

/// Beams per parallel block of [`BeamLattice::to_mesh`] (fixed, so the result does not depend
/// on the thread count).
const BLOCK: usize = 4096;

/// End cap of a beam (`cap`, `cap1`, `cap2`).
#[derive(
    Copy, Clone, Debug, PartialEq, Eq, Hash, Default, serde::Serialize, serde::Deserialize,
)]
pub enum BeamCap {
    /// A sphere of the end radius around the node (the default).
    #[default]
    Sphere,
    /// A half sphere of the end radius, outward.
    Hemisphere,
    /// A flat end.
    Butt,
}

impl BeamCap {
    /// The 3MF enumeration value.
    pub fn as_str(self) -> &'static str {
        match self {
            BeamCap::Sphere => "sphere",
            BeamCap::Hemisphere => "hemisphere",
            BeamCap::Butt => "butt",
        }
    }

    /// Parses the 3MF enumeration value.
    pub fn parse(s: &str) -> Option<BeamCap> {
        Some(match s {
            "sphere" => BeamCap::Sphere,
            "hemisphere" => BeamCap::Hemisphere,
            "butt" => BeamCap::Butt,
            _ => return None,
        })
    }
}

/// Which nodes get a ball (`b2:ballmode`).
#[derive(
    Copy, Clone, Debug, PartialEq, Eq, Hash, Default, serde::Serialize, serde::Deserialize,
)]
pub enum BallMode {
    /// No balls (the default).
    #[default]
    None,
    /// Balls only at the nodes listed in [`BeamLattice::balls`].
    Mixed,
    /// A ball at every beam end node; [`BeamLattice::balls`] overrides radii.
    All,
}

impl BallMode {
    /// The 3MF enumeration value.
    pub fn as_str(self) -> &'static str {
        match self {
            BallMode::None => "none",
            BallMode::Mixed => "mixed",
            BallMode::All => "all",
        }
    }

    /// Parses the 3MF enumeration value.
    pub fn parse(s: &str) -> Option<BallMode> {
        Some(match s {
            "none" => BallMode::None,
            "mixed" => BallMode::Mixed,
            "all" => BallMode::All,
            _ => return None,
        })
    }
}

/// One beam: a conical frustum from node `a` (radius `r_a`) to node `b` (radius `r_b`).
#[derive(Copy, Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct LatticeBeam {
    /// First node (index into [`BeamLattice::nodes`]).
    pub a: u32,
    /// Second node.
    pub b: u32,
    /// Radius at `a`, mm, > 0.
    pub r_a: f64,
    /// Radius at `b`, mm, > 0.
    pub r_b: f64,
    /// Cap at `a`.
    pub cap_a: BeamCap,
    /// Cap at `b`.
    pub cap_b: BeamCap,
}

impl LatticeBeam {
    /// A beam with sphere caps (the form of an S08 `BeamGraph` beam).
    pub fn new(a: u32, b: u32, r_a: f64, r_b: f64) -> LatticeBeam {
        LatticeBeam {
            a,
            b,
            r_a,
            r_b,
            cap_a: BeamCap::Sphere,
            cap_b: BeamCap::Sphere,
        }
    }
}

/// A ball listed explicitly (`b2:ball`).
#[derive(Copy, Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct LatticeBall {
    /// The node (index into [`BeamLattice::nodes`]); must be the end of a beam.
    pub node: u32,
    /// Radius, mm, > 0.
    pub radius: f64,
}

/// The beam lattice of an object (object space, mm).
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct BeamLattice {
    /// Node positions.
    pub nodes: Vec<Point3>,
    /// Beams, in file order (the last one prevails where beams overlap).
    pub beams: Vec<LatticeBeam>,
    /// Which nodes get a ball.
    pub ball_mode: BallMode,
    /// Radius of the balls not listed in `balls`, mm (required unless `ball_mode` is `None`).
    pub ball_radius: Option<f64>,
    /// Explicit balls: the only balls under `Mixed`, radius overrides under `All`.
    pub balls: Vec<LatticeBall>,
    /// Beams shorter than this (mm, > 0) are ignored by consumers (`minlength`).
    pub min_length: f64,
}

/// Default `minlength` of lattices Amalgam writes, mm. S08 beam graphs drop beams shorter
/// than 1e-3 mm, so nothing they hold is ever below it.
pub const DEFAULT_MIN_LENGTH: f64 = 1e-4;

impl BeamLattice {
    /// An empty lattice with [`DEFAULT_MIN_LENGTH`] and no balls.
    pub fn new(nodes: Vec<Point3>, beams: Vec<LatticeBeam>) -> BeamLattice {
        BeamLattice {
            nodes,
            beams,
            ball_mode: BallMode::None,
            ball_radius: None,
            balls: Vec::new(),
            min_length: DEFAULT_MIN_LENGTH,
        }
    }

    /// Number of beams.
    pub fn len(&self) -> usize {
        self.beams.len()
    }

    /// True without beams.
    pub fn is_empty(&self) -> bool {
        self.beams.is_empty()
    }

    /// True if any node gets a ball.
    pub fn has_balls(&self) -> bool {
        match self.ball_mode {
            BallMode::None => false,
            BallMode::Mixed => !self.balls.is_empty(),
            BallMode::All => !self.beams.is_empty(),
        }
    }

    /// Checks indices, radii and lengths.
    ///
    /// # Errors
    /// A message naming the first problem.
    pub fn validate(&self) -> Result<(), String> {
        let n = self.nodes.len();
        if let Some(p) = self.nodes.iter().position(|p| !p.is_finite()) {
            return Err(format!("lattice node {p} is not finite"));
        }
        if !(self.min_length.is_finite() && self.min_length > 0.0) {
            return Err(format!(
                "the lattice minimum length {} is not positive",
                self.min_length
            ));
        }
        let pos = |r: f64| r.is_finite() && r > 0.0;
        for (k, b) in self.beams.iter().enumerate() {
            if b.a as usize >= n || b.b as usize >= n {
                return Err(format!("beam {k} refers to a node beyond {n}"));
            }
            if b.a == b.b {
                return Err(format!("beam {k} joins node {} to itself", b.a));
            }
            if !(pos(b.r_a) && pos(b.r_b)) {
                return Err(format!("beam {k} has a radius that is not positive"));
            }
        }
        match (self.ball_mode, self.ball_radius) {
            (BallMode::None, _) => {}
            (_, Some(r)) if pos(r) => {}
            (_, _) => return Err("balls need a positive ball radius".into()),
        }
        for (k, b) in self.balls.iter().enumerate() {
            if b.node as usize >= n {
                return Err(format!("ball {k} refers to a node beyond {n}"));
            }
            if !pos(b.radius) {
                return Err(format!("ball {k} has a radius that is not positive"));
            }
        }
        Ok(())
    }

    /// The same lattice with every length multiplied by `f(·)` (unit change): node coordinates,
    /// radii, the ball radius and the minimum length.
    pub fn rescale(&mut self, f: &dyn Fn(f64) -> f64) {
        for p in &mut self.nodes {
            p.x = f(p.x);
            p.y = f(p.y);
            p.z = f(p.z);
        }
        for b in &mut self.beams {
            b.r_a = f(b.r_a);
            b.r_b = f(b.r_b);
        }
        self.ball_radius = self.ball_radius.map(f);
        for b in &mut self.balls {
            b.radius = f(b.radius);
        }
        self.min_length = f(self.min_length);
    }

    /// True if beam `b` is shorter than [`min_length`](Self::min_length) (consumers ignore it).
    fn too_short(&self, b: &LatticeBeam) -> bool {
        let (pa, pb) = (self.nodes[b.a as usize], self.nodes[b.b as usize]);
        (pb - pa).length() < self.min_length
    }

    /// Radius of the sphere at every node: the largest of its sphere caps and balls (their
    /// union), 0 for none.
    fn node_spheres(&self) -> Vec<f64> {
        let mut r = vec![0.0f64; self.nodes.len()];
        let mut end = vec![false; self.nodes.len()];
        for b in &self.beams {
            if self.too_short(b) {
                continue;
            }
            end[b.a as usize] = true;
            end[b.b as usize] = true;
            if b.cap_a == BeamCap::Sphere {
                r[b.a as usize] = r[b.a as usize].max(b.r_a);
            }
            if b.cap_b == BeamCap::Sphere {
                r[b.b as usize] = r[b.b as usize].max(b.r_b);
            }
        }
        match self.ball_mode {
            BallMode::None => {}
            BallMode::Mixed => {
                for b in &self.balls {
                    r[b.node as usize] = r[b.node as usize].max(b.radius);
                }
            }
            BallMode::All => {
                let mut ball = vec![None::<f64>; self.nodes.len()];
                for b in &self.balls {
                    let e = &mut ball[b.node as usize];
                    *e = Some(e.map_or(b.radius, |x| x.max(b.radius)));
                }
                let d = self.ball_radius.unwrap_or(0.0);
                for (i, is_end) in end.iter().enumerate() {
                    if *is_end {
                        r[i] = r[i].max(ball[i].unwrap_or(d));
                    }
                }
            }
        }
        r
    }

    /// Number of triangles [`to_mesh`](Self::to_mesh) makes with `segments` around.
    pub fn mesh_triangle_count(&self, segments: u32) -> u64 {
        let n = u64::from(segments.max(3));
        let m = u64::from(latitude_bands(segments));
        let end = |c: BeamCap| match c {
            BeamCap::Hemisphere => n * (2 * m - 1),
            BeamCap::Sphere | BeamCap::Butt => n,
        };
        let beams: u64 = self
            .beams
            .iter()
            .filter(|b| !self.too_short(b))
            .map(|b| 2 * n + end(b.cap_a) + end(b.cap_b))
            .sum();
        let spheres = self.node_spheres().iter().filter(|r| **r > 0.0).count() as u64;
        beams + spheres * 2 * n * (2 * m - 1)
    }

    /// The lattice as triangles: per beam a closed frustum (flat ends, or hemispheres for
    /// [`BeamCap::Hemisphere`]), per node a closed sphere of the largest sphere cap or ball
    /// radius there. Beams shorter than [`min_length`](Self::min_length) are left out. Every
    /// shell is closed and outward; shells overlap (see the module docs). Deterministic.
    ///
    /// # Errors
    /// [`IoError::InvalidScene`] for an invalid lattice, [`IoError::LimitExceeded`] above
    /// `max_triangles`, [`IoError::Mesh`] or [`IoError::Cancelled`].
    pub fn to_mesh(
        &self,
        segments: u32,
        max_triangles: u64,
        ctx: &JobCtx,
    ) -> Result<IndexedMesh, IoError> {
        self.validate()
            .map_err(|message| IoError::InvalidScene { message })?;
        let n = segments.max(3);
        let total = self.mesh_triangle_count(n);
        if total > max_triangles {
            return Err(IoError::LimitExceeded {
                what: "triangles",
                limit: max_triangles,
                actual: total,
            });
        }
        let spheres: Vec<(Point3, f64)> = self
            .node_spheres()
            .iter()
            .enumerate()
            .filter(|(_, r)| **r > 0.0)
            .map(|(i, r)| (self.nodes[i], *r))
            .collect();
        let m = latitude_bands(n);
        let ring = unit_ring(n);
        let jobs = self.beams.len().div_ceil(BLOCK) + spheres.len().div_ceil(BLOCK);
        let parts: Vec<Option<Shells>> = (0..jobs)
            .into_par_iter()
            .map(|k| {
                if ctx.is_cancelled() {
                    return None;
                }
                let mut s = Shells::default();
                let nb = self.beams.len().div_ceil(BLOCK);
                if k < nb {
                    let lo = k * BLOCK;
                    for b in &self.beams[lo..(lo + BLOCK).min(self.beams.len())] {
                        if !self.too_short(b) {
                            s.beam(self, b, &ring, m);
                        }
                    }
                } else {
                    let lo = (k - nb) * BLOCK;
                    for &(c, r) in &spheres[lo..(lo + BLOCK).min(spheres.len())] {
                        s.sphere(c, r, &ring, m);
                    }
                }
                Some(s)
            })
            .collect();
        ctx.checkpoint()?;
        let mut positions = Vec::new();
        let mut tris = Vec::with_capacity(usize::try_from(total).unwrap_or(0));
        for s in parts.into_iter().flatten() {
            let base = u32::try_from(positions.len()).map_err(|_| IoError::LimitExceeded {
                what: "vertices",
                limit: u64::from(u32::MAX),
                actual: positions.len() as u64,
            })?;
            positions.extend(s.positions);
            tris.extend(s.tris.iter().map(|t| t.map(|i| i + base)));
        }
        Ok(IndexedMesh::new(positions, tris)?)
    }
}

/// Latitude bands of a half sphere for `segments` around (about square facets).
fn latitude_bands(segments: u32) -> u32 {
    (segments.max(3) / 4).max(2)
}

/// `(cos, sin)` of `segments` equal angles from 0.
fn unit_ring(segments: u32) -> Vec<(f64, f64)> {
    (0..segments)
        .map(|k| {
            let t = TAU * f64::from(k) / f64::from(segments);
            (t.cos(), t.sin())
        })
        .collect()
}

/// Two unit vectors perpendicular to the unit vector `d`, with `u × v = d`.
fn frame(d: Vec3) -> (Vec3, Vec3) {
    let helper = if d.x.abs() < 0.9 { Vec3::X } else { Vec3::Y };
    let u = helper.cross(d).normalize();
    let v = d.cross(u);
    (u, v)
}

/// Triangles under construction (local indices).
#[derive(Default)]
struct Shells {
    positions: Vec<Point3>,
    tris: Vec<[u32; 3]>,
}

impl Shells {
    fn push(&mut self, p: Point3) -> u32 {
        self.positions.push(p);
        self.positions.len() as u32 - 1
    }

    /// A ring of `ring.len()` vertices around `c` in the plane `(u, v)`; returns the first.
    fn ring(&mut self, c: Point3, r: f64, u: Vec3, v: Vec3, ring: &[(f64, f64)]) -> u32 {
        let first = self.positions.len() as u32;
        for &(cs, sn) in ring {
            self.positions.push(c + (u * cs + v * sn) * r);
        }
        first
    }

    /// Quads between ring `lo` and ring `hi` (both of `n` vertices), where `hi` lies on the
    /// `+d` side of `lo` and the rings run counter-clockwise about `d`: outward faces.
    fn band(&mut self, lo: u32, hi: u32, n: u32) {
        for k in 0..n {
            let k1 = (k + 1) % n;
            self.tris.push([lo + k, lo + k1, hi + k1]);
            self.tris.push([lo + k, hi + k1, hi + k]);
        }
    }

    /// Fan from `pole` to ring `r`: `toward_d` if the pole is on the `+d` side.
    fn fan(&mut self, pole: u32, r: u32, n: u32, toward_d: bool) {
        for k in 0..n {
            let k1 = (k + 1) % n;
            if toward_d {
                self.tris.push([pole, r + k, r + k1]);
            } else {
                self.tris.push([pole, r + k1, r + k]);
            }
        }
    }

    /// A half sphere on ring `base` (centre `c`, radius `r`), bulging along `s·d` (`s = ±1`).
    #[allow(clippy::too_many_arguments, reason = "the frame of the cap")]
    fn half_sphere(
        &mut self,
        base: u32,
        c: Point3,
        r: f64,
        (u, v, d): (Vec3, Vec3, Vec3),
        s: f64,
        ring: &[(f64, f64)],
        m: u32,
    ) {
        let n = ring.len() as u32;
        let mut prev = base;
        for j in 1..m {
            let phi = FRAC_PI_2 * f64::from(j) / f64::from(m);
            let cj = c + d * (s * r * phi.sin());
            let cur = self.ring(cj, r * phi.cos(), u, v, ring);
            if s > 0.0 {
                self.band(prev, cur, n);
            } else {
                self.band(cur, prev, n);
            }
            prev = cur;
        }
        let pole = self.push(c + d * (s * r));
        self.fan(pole, prev, n, s > 0.0);
    }

    /// One beam as a closed frustum (flat or hemisphere ends; sphere caps are node spheres).
    fn beam(&mut self, l: &BeamLattice, b: &LatticeBeam, ring: &[(f64, f64)], m: u32) {
        let n = ring.len() as u32;
        let (pa, pb) = (l.nodes[b.a as usize], l.nodes[b.b as usize]);
        let d = (pb - pa).normalize();
        let (u, v) = frame(d);
        let ra = self.ring(pa, b.r_a, u, v, ring);
        let rb = self.ring(pb, b.r_b, u, v, ring);
        self.band(ra, rb, n);
        if b.cap_a == BeamCap::Hemisphere {
            self.half_sphere(ra, pa, b.r_a, (u, v, d), -1.0, ring, m);
        } else {
            let c = self.push(pa);
            self.fan(c, ra, n, false);
        }
        if b.cap_b == BeamCap::Hemisphere {
            self.half_sphere(rb, pb, b.r_b, (u, v, d), 1.0, ring, m);
        } else {
            let c = self.push(pb);
            self.fan(c, rb, n, true);
        }
    }

    /// A closed sphere (equator ring plus two half spheres).
    fn sphere(&mut self, c: Point3, r: f64, ring: &[(f64, f64)], m: u32) {
        let eq = self.ring(c, r, Vec3::X, Vec3::Y, ring);
        self.half_sphere(eq, c, r, (Vec3::X, Vec3::Y, Vec3::Z), 1.0, ring, m);
        self.half_sphere(eq, c, r, (Vec3::X, Vec3::Y, Vec3::Z), -1.0, ring, m);
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::float_cmp, reason = "tests")]
mod tests {
    use super::*;

    fn analyze(m: &IndexedMesh) -> amg_mesh::AnalysisReport {
        amg_mesh::analyze(m, &amg_mesh::AnalyzeOpts::default(), &JobCtx::detached()).unwrap()
    }

    fn lattice(caps: (BeamCap, BeamCap)) -> BeamLattice {
        let mut l = BeamLattice::new(
            vec![Point3::ZERO, Point3::new(10.0, 0.0, 0.0)],
            vec![LatticeBeam {
                cap_a: caps.0,
                cap_b: caps.1,
                ..LatticeBeam::new(0, 1, 1.0, 0.5)
            }],
        );
        l.min_length = 1e-4;
        l
    }

    #[test]
    fn every_cap_mode_gives_closed_outward_shells() {
        for caps in [
            (BeamCap::Butt, BeamCap::Butt),
            (BeamCap::Hemisphere, BeamCap::Butt),
            (BeamCap::Butt, BeamCap::Hemisphere),
            (BeamCap::Hemisphere, BeamCap::Hemisphere),
            (BeamCap::Sphere, BeamCap::Sphere),
            (BeamCap::Sphere, BeamCap::Hemisphere),
        ] {
            let l = lattice(caps);
            let m = l.to_mesh(16, u64::MAX, &JobCtx::detached()).unwrap();
            assert_eq!(m.face_count() as u64, l.mesh_triangle_count(16), "{caps:?}");
            let a = analyze(&m);
            assert_eq!(a.boundary_edges, 0, "{caps:?}");
            assert!(a.is_manifold, "{caps:?}");
            assert!(a.is_oriented && !a.is_inverted, "{caps:?}");
        }
    }

    #[test]
    fn a_butt_beam_has_the_frustum_volume() {
        let l = lattice((BeamCap::Butt, BeamCap::Butt));
        let m = l.to_mesh(256, u64::MAX, &JobCtx::detached()).unwrap();
        let v = analyze(&m).volume.unwrap();
        // Frustum: π h (R² + R r + r²) / 3 (the polygon is slightly smaller than the circle).
        let exact = std::f64::consts::PI * 10.0 * (1.0 + 0.5 + 0.25) / 3.0;
        assert!((v - exact).abs() / exact < 1e-3, "{v} vs {exact}");
    }

    #[test]
    fn short_beams_are_ignored_and_balls_follow_the_mode() {
        let mut l = lattice((BeamCap::Butt, BeamCap::Butt));
        l.min_length = 20.0;
        assert_eq!(l.mesh_triangle_count(12), 0);
        let mut l = lattice((BeamCap::Butt, BeamCap::Butt));
        l.ball_mode = BallMode::All;
        l.ball_radius = Some(2.0);
        let with_balls = l.mesh_triangle_count(12);
        l.ball_mode = BallMode::Mixed;
        l.balls = vec![LatticeBall {
            node: 1,
            radius: 3.0,
        }];
        let one_ball = l.mesh_triangle_count(12);
        assert!(with_balls > one_ball);
        let m = l.to_mesh(12, u64::MAX, &JobCtx::detached()).unwrap();
        // The ball at node 1 reaches x = 13.
        let xmax = m.positions.iter().map(|p| p.x).fold(f64::MIN, f64::max);
        assert!((xmax - 13.0).abs() < 1e-9, "{xmax}");
        assert!(matches!(
            l.to_mesh(12, 10, &JobCtx::detached()),
            Err(IoError::LimitExceeded { .. })
        ));
    }

    #[test]
    fn validation_names_the_problem() {
        let mut l = lattice((BeamCap::Sphere, BeamCap::Sphere));
        assert!(l.validate().is_ok());
        l.beams[0].b = 0;
        assert!(l.validate().unwrap_err().contains("itself"));
        l.beams[0].b = 7;
        assert!(l.validate().unwrap_err().contains("beyond"));
        l.beams[0].b = 1;
        l.beams[0].r_b = 0.0;
        assert!(l.validate().unwrap_err().contains("radius"));
        l.beams[0].r_b = 1.0;
        l.ball_mode = BallMode::All;
        assert!(l.validate().unwrap_err().contains("ball radius"));
    }
}
