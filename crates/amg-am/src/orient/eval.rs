//! The orientation score of one build direction (note §5.3), on data prepared once per mesh.
//!
//! The per-direction pass reuses AM-02: the effective transform of `place`, the face rule
//! [`classify_face`], the area sums in the same chunk order as `analyze_overhang` (so the
//! areas, heights and support volume are bit-identical to its metrics) and its column
//! support estimate, extended to report the support standing on cosmetic faces.

use amg_core::Transform;
use amg_core::glam::{DQuat, DVec2, DVec3};
use amg_jobs::JobCtx;
use amg_mesh::{FaceId, IndexedMesh, MeshSpatial};
use rayon::prelude::*;

use super::hull::{Facet, convex_hull, facets};
use super::{OrientOpts, OrientTerms, OrientWeights};
use crate::AmError;
use crate::machine::{BedShape, BuildVolume};
use crate::overhang::{
    CHUNK, Classified, FaceClass, Frame, LINEAR_GUARD, SupportOpts, classify_face, closed_oriented,
    face_sums, min_max, normal_of, stability, support_centroids_ext, support_columns_ext,
};
use crate::place::{Placement, ZMode, effective_transform, monotone_chain};

/// Penalty of each violated guard (note §5.3).
pub const GUARD_PENALTY: f64 = 100.0;
/// FFF stability guard: minimum contact area, mm².
pub const MIN_CONTACT_AREA: f64 = 1.0;
/// Stair-stepping counts faces with `|n·d|` strictly between these (flats and walls excluded).
pub const STAIR_RANGE: (f64, f64) = (0.02, 0.999);
/// Fit tolerance of the build-volume guard, mm.
const FIT_TOL: f64 = 1e-6;

/// The rotation (body-local → plate) that turns build direction `d_local` to +Z by the
/// shortest arc (no added yaw). A zero direction gives the identity.
pub fn rotation_for(d_local: DVec3) -> DQuat {
    let d = d_local.normalize_or_zero();
    if d == DVec3::ZERO {
        return DQuat::IDENTITY;
    }
    DQuat::from_rotation_arc(d, DVec3::Z).normalize()
}

/// The rotation that makes `d_local` the build direction, starting from `current` and turning
/// by the shortest arc (keeps the yaw that is not involved, like `face_down_rotation`).
pub fn rotation_keeping_yaw(current: DQuat, d_local: DVec3) -> DQuat {
    let d = (current * d_local).normalize_or_zero();
    if d == DVec3::ZERO {
        return current;
    }
    (DQuat::from_rotation_arc(d, DVec3::Z) * current).normalize()
}

/// Build direction (body-local) of a rotation: `R⁻¹·Z`.
pub fn build_dir_of(rotation: DQuat) -> DVec3 {
    (rotation.normalize().inverse() * DVec3::Z).normalize()
}

/// One evaluated direction.
#[derive(Clone, Debug)]
pub(crate) struct Eval {
    /// Weighted score (a lower bound when `partial`).
    pub(crate) score: f64,
    pub(crate) terms: OrientTerms,
    /// The support pass was skipped because the score could not beat the bound.
    pub(crate) partial: bool,
}

/// Mesh data prepared once for scoring many directions (exposed for tests and benches, e.g.
/// a brute-force reference over many directions).
pub struct OrientScorer<'a> {
    s: &'a MeshSpatial,
    opts: OrientOpts,
    normals: Vec<DVec3>,
    areas: Vec<f64>,
    total_area: f64,
    closed: bool,
    v_ref: f64,
    diag: f64,
    centroid: DVec3,
    hull_pts: Vec<DVec3>,
    facets: Vec<Facet>,
    a_cref: f64,
    cosmetic: Option<Vec<bool>>,
    a_cosmetic: f64,
}

impl std::fmt::Debug for OrientScorer<'_> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("OrientScorer")
            .field("faces", &self.normals.len())
            .field("closed", &self.closed)
            .field("facets", &self.facets.len())
            .finish_non_exhaustive()
    }
}

impl<'a> OrientScorer<'a> {
    /// Prepares `s` for scoring with `opts`: face normals and areas, closedness, volume and
    /// centroid, the convex hull and its merged facets, the cosmetic mask.
    ///
    /// # Errors
    /// [`AmError::InvalidOption`] for bad options, [`AmError::Cancelled`].
    pub fn new(s: &'a MeshSpatial, opts: &OrientOpts, ctx: &JobCtx) -> Result<Self, AmError> {
        opts.validate()?;
        let m: &IndexedMesh = s.mesh();
        let (normals, areas): (Vec<DVec3>, Vec<f64>) =
            m.tris.par_iter().map(|t| normal_of(m, t)).unzip();
        ctx.checkpoint()?;
        let total_area = areas
            .par_chunks(CHUNK)
            .map(|c| c.iter().sum::<f64>())
            .collect::<Vec<f64>>()
            .iter()
            .sum::<f64>();
        let class = vec![FaceClass::Supported; m.tris.len()];
        let sums = face_sums(m, &class, DVec3::Z, ctx)?;
        let closed = sums.vol6 > 0.0 && closed_oriented(m);
        ctx.checkpoint()?;
        let aabb = m.aabb();
        let size = if aabb.is_empty() {
            DVec3::ZERO
        } else {
            aabb.size()
        };
        let diag = size.length().max(f64::MIN_POSITIVE);
        let v_ref = if closed {
            sums.vol6 / 6.0
        } else {
            (size.x * size.y * size.z).max(f64::MIN_POSITIVE)
        };
        // Centroid: the volume centroid for closed meshes, else the area centroid.
        let centroid = if closed {
            sums.centroid(m)
        } else {
            area_centroid(m, &areas).unwrap_or(aabb.center())
        };
        let hull = convex_hull(&m.positions, ctx)?;
        ctx.checkpoint()?;
        let (hull_pts, facets) = match &hull {
            Some(h) => (
                h.verts.iter().map(|&i| m.positions[i as usize]).collect(),
                facets(h, &m.positions, centroid),
            ),
            None => (m.positions.clone(), Vec::new()),
        };
        let a_cref = facets
            .first()
            .map_or(MIN_CONTACT_AREA, |f| f.area)
            .max(MIN_CONTACT_AREA);
        let (cosmetic, a_cosmetic) = if opts.cosmetic_faces.is_empty() {
            (None, 0.0)
        } else {
            let mut mask = vec![false; m.tris.len()];
            for &FaceId(f) in &opts.cosmetic_faces {
                if let Some(b) = mask.get_mut(f as usize) {
                    *b = true;
                }
            }
            let a: f64 = mask
                .iter()
                .zip(&areas)
                .filter(|(b, _)| **b)
                .map(|(_, a)| a)
                .sum();
            (Some(mask), a)
        };
        Ok(OrientScorer {
            s,
            opts: opts.clone(),
            normals,
            areas,
            total_area: total_area.max(f64::MIN_POSITIVE),
            closed,
            v_ref,
            diag,
            centroid,
            hull_pts,
            facets,
            a_cref,
            cosmetic,
            a_cosmetic,
        })
    }

    /// The mesh is closed and consistently oriented (support by columns, volume normalisation).
    pub fn closed(&self) -> bool {
        self.closed
    }

    /// The reference volume `V_ref` of the support term, mm³.
    pub fn reference_volume(&self) -> f64 {
        self.v_ref
    }

    /// Largest merged hull facet area `A_cref`, mm².
    pub fn reference_contact_area(&self) -> f64 {
        self.a_cref
    }

    /// Build directions of the stable hull poses (`−normal` of each stable facet), largest
    /// facet first, at most `max`.
    pub fn stable_pose_dirs(&self, max: usize) -> Vec<DVec3> {
        self.facets
            .iter()
            .filter(|f| f.stable)
            .take(max)
            .map(|f| -f.normal)
            .collect()
    }

    pub(crate) fn normals(&self) -> &[DVec3] {
        &self.normals
    }

    pub(crate) fn areas(&self) -> &[f64] {
        &self.areas
    }

    /// The placement scored for `rotation`: on the plate at the options' elevation (xy = 0).
    pub fn placement(&self, rotation: DQuat) -> Placement {
        Placement {
            rotation,
            xy: DVec2::ZERO,
            z: ZMode::OnPlate {
                elevation: self.opts.elevation,
            },
        }
    }

    /// Score and terms of build direction `d` (body-local), with the support estimate at the
    /// options' resolution. Resin terms are not included (see `optimize_orientation`).
    ///
    /// # Errors
    /// [`AmError::Cancelled`].
    pub fn score_dir(&self, d: DVec3, ctx: &JobCtx) -> Result<(f64, OrientTerms), AmError> {
        let so = self.fine();
        let e = self.eval(rotation_for(d), Some(&so), f64::INFINITY, ctx)?;
        Ok((e.score, e.terms))
    }

    /// Like [`OrientScorer::score_dir`] but stops before the support pass when the other terms
    /// alone reach `bound` (all terms are ≥ 0); then the returned score is a lower bound and
    /// the flag is `false`. With `bound = ∞` it is [`OrientScorer::score_dir`].
    ///
    /// # Errors
    /// [`AmError::Cancelled`].
    pub fn score_dir_bounded(
        &self,
        d: DVec3,
        bound: f64,
        ctx: &JobCtx,
    ) -> Result<(f64, bool), AmError> {
        let so = self.fine();
        let e = self.eval(rotation_for(d), Some(&so), bound, ctx)?;
        Ok((e.score, !e.partial))
    }

    pub(crate) fn fine(&self) -> SupportOpts {
        self.opts.analysis.support.unwrap_or(SupportOpts {
            cell: 0.5,
            max_rays: 262_144,
        })
    }

    /// The screening resolution: twice the cell and at most [`super::SCREEN_RAYS`] rays.
    pub(crate) fn screen(&self) -> SupportOpts {
        let f = self.fine();
        SupportOpts {
            cell: f.cell * 2.0,
            max_rays: f.max_rays.min(super::SCREEN_RAYS),
        }
    }

    /// The transform scored for `rotation`.
    pub(crate) fn transform(&self, rotation: DQuat) -> Transform {
        effective_transform(self.s.mesh(), &self.placement(rotation))
    }

    /// Evaluates `rotation`. `support: None` skips the support estimate (term 0).
    pub(crate) fn eval(
        &self,
        rotation: DQuat,
        support: Option<&SupportOpts>,
        bound: f64,
        ctx: &JobCtx,
    ) -> Result<Eval, AmError> {
        let m: &IndexedMesh = self.s.mesh();
        let o = &self.opts;
        let w = &o.weights;
        let t = self.transform(rotation);
        let fr = Frame::new(&t);
        let z: Vec<f64> = m.positions.par_iter().map(|&p| fr.z(p)).collect();
        let (z_min, z_max) = min_max(&z);
        ctx.checkpoint()?;
        let cos_a = o.analysis.critical_angle.cos();
        let tol = o.analysis.contact_tolerance;
        let cosmetic = self.cosmetic.as_deref();
        let parts: Vec<(Vec<FaceClass>, [f64; 5])> = m
            .tris
            .par_chunks(CHUNK)
            .enumerate()
            .map(|(ci, chunk)| {
                ctx.checkpoint()?;
                let mut cls = Vec::with_capacity(chunk.len());
                // overhang area, projected, contact, stair, cosmetic overhang
                let mut s = [0.0; 5];
                for (k, tri) in chunk.iter().enumerate() {
                    let f = ci * CHUNK + k;
                    let (n, area) = (self.normals[f], self.areas[f]);
                    let h = tri
                        .iter()
                        .map(|&i| z[i as usize])
                        .fold(f64::NEG_INFINITY, f64::max)
                        - z_min;
                    let class = classify_face(n, fr.d, cos_a, h, tol);
                    let c = -n.dot(fr.d);
                    match class {
                        FaceClass::Overhang => {
                            s[0] += area;
                            s[1] += area * c;
                            if cosmetic.is_some_and(|m| m[f]) {
                                s[4] += area;
                            }
                        }
                        FaceClass::Contact => s[2] += area * c,
                        FaceClass::Supported | FaceClass::Degenerate => {}
                    }
                    if class != FaceClass::Degenerate {
                        let a = c.abs();
                        if a > STAIR_RANGE.0 && a < STAIR_RANGE.1 {
                            s[3] += area * a;
                        }
                    }
                    cls.push(class);
                }
                Ok((cls, s))
            })
            .collect::<Result<_, amg_core::Cancelled>>()?;
        let mut class = Vec::with_capacity(m.tris.len());
        let mut sum = [0.0; 5];
        for (c, s) in parts {
            class.extend_from_slice(&c);
            for k in 0..5 {
                sum[k] += s[k];
            }
        }
        let [_oh_area, oh_proj, contact, stair, cos_oh] = sum;

        let on_plate = !o.elevated;
        let mut guards = 0.0;
        if on_plate && contact < MIN_CONTACT_AREA {
            guards += GUARD_PENALTY;
        }
        if on_plate && self.closed && z_min <= tol + LINEAR_GUARD {
            let centroid = t.transform_point3(self.centroid).truncate();
            let lim = tol + LINEAR_GUARD;
            let pts: Vec<DVec2> = z
                .par_iter()
                .enumerate()
                .filter(|&(_, &zz)| zz - z_min <= lim)
                .map(|(i, _)| t.transform_point3(m.positions[i]).truncate())
                .collect();
            if stability(centroid, pts).0 == Some(false) {
                guards += GUARD_PENALTY;
            }
        }
        if let Some(v) = &o.volume
            && !self.fits_any_yaw(&t, v)
        {
            guards += GUARD_PENALTY;
        }
        let mut terms = OrientTerms {
            support: 0.0,
            overhang: oh_proj / self.total_area,
            height: (z_max - z_min) / self.diag,
            contact: 1.0 - contact.min(self.a_cref) / self.a_cref,
            cosmetic: if self.a_cosmetic > 0.0 {
                cos_oh / self.a_cosmetic
            } else {
                0.0
            },
            staircase: stair / self.total_area,
            guards,
            peel: 0.0,
            suction: 0.0,
            trapped: 0.0,
        };
        let partial = terms.weighted(w);
        if partial >= bound || support.is_none() {
            return Ok(Eval {
                score: partial,
                terms,
                partial: support.is_some(),
            });
        }
        let cl = Classified {
            class,
            psi: Vec::new(),
            z,
            z_min,
            z_max,
        };
        let so = support.copied().unwrap_or(self.fine());
        let (est, landing) = if self.closed {
            support_columns_ext(self.s, &t, &fr, &cl, &so, cosmetic, ctx)?
        } else {
            support_centroids_ext(self.s, &fr, &cl, &so, cosmetic, ctx)?
        };
        terms.support = est.volume / self.v_ref;
        if self.a_cosmetic > 0.0 {
            terms.cosmetic = (cos_oh + landing) / self.a_cosmetic;
        }
        Ok(Eval {
            score: terms.weighted(w),
            terms,
            partial: false,
        })
    }

    /// The item fits the build volume in some yaw: height, and the footprint of the hull
    /// vertices in the bed (bounding rectangle of a shaped bed; keep-out areas ignored).
    fn fits_any_yaw(&self, t: &Transform, v: &BuildVolume) -> bool {
        let rot = t.matrix3;
        let (mut zl, mut zh) = (f64::INFINITY, f64::NEG_INFINITY);
        let mut xy = Vec::with_capacity(self.hull_pts.len());
        for &p in &self.hull_pts {
            let q = rot * p;
            zl = zl.min(q.z);
            zh = zh.max(q.z);
            xy.push(q.truncate());
        }
        if zl > zh {
            return true;
        }
        let top = zh - zl + self.opts.elevation.max(0.0);
        if top > v.height + FIT_TOL {
            return false;
        }
        let hull = monotone_chain(xy);
        if hull.len() < 2 {
            return true;
        }
        match &v.bed {
            BedShape::Circle { diameter } => enclosing_radius(&hull) <= 0.5 * diameter + FIT_TOL,
            BedShape::Rect { size } => fits_rect(&hull, size.x, size.y),
            BedShape::Polygon { .. } => {
                let (lo, hi) = v.bed_rect();
                fits_rect(&hull, hi.x - lo.x, hi.y - lo.y)
            }
        }
    }
}

/// Area-weighted face centroid (open meshes).
fn area_centroid(m: &IndexedMesh, areas: &[f64]) -> Option<DVec3> {
    let mut c = DVec3::ZERO;
    let mut a = 0.0;
    for (t, &ar) in m.tris.iter().zip(areas) {
        let [p, q, r] = t.map(|i| m.positions[i as usize]);
        c += (p + q + r) * (ar / 3.0);
        a += ar;
    }
    (a > 0.0).then(|| c / a)
}

/// A convex polygon fits a `w × h` rectangle in some rotation: tried at every hull-edge
/// direction (where the minimal rectangles are) and every 1°.
fn fits_rect(hull: &[DVec2], w: f64, h: f64) -> bool {
    let fits = |dir: DVec2| {
        let perp = dir.perp();
        let (mut a0, mut a1, mut b0, mut b1) = (
            f64::INFINITY,
            f64::NEG_INFINITY,
            f64::INFINITY,
            f64::NEG_INFINITY,
        );
        for &p in hull {
            let (a, b) = (p.dot(dir), p.dot(perp));
            a0 = a0.min(a);
            a1 = a1.max(a);
            b0 = b0.min(b);
            b1 = b1.max(b);
        }
        let (ea, eb) = (a1 - a0, b1 - b0);
        (ea <= w + FIT_TOL && eb <= h + FIT_TOL) || (ea <= h + FIT_TOL && eb <= w + FIT_TOL)
    };
    for k in 0..hull.len() {
        let e = hull[(k + 1) % hull.len()] - hull[k];
        let len = e.length();
        if len > 0.0 && fits(e / len) {
            return true;
        }
    }
    (0..90).any(|deg| {
        let a = f64::from(deg).to_radians();
        fits(DVec2::new(a.cos(), a.sin()))
    })
}

/// Radius of the smallest enclosing circle of `pts` (incremental algorithm over a fixed
/// pseudo-random order, so expected linear time and deterministic).
fn enclosing_radius(pts: &[DVec2]) -> f64 {
    let mut p: Vec<DVec2> = pts.to_vec();
    let mut state: u64 = 0x9E37_79B9_7F4A_7C15;
    for i in (1..p.len()).rev() {
        state = state
            .wrapping_mul(6_364_136_223_846_793_005)
            .wrapping_add(1_442_695_040_888_963_407);
        let j = (state >> 33) as usize % (i + 1);
        p.swap(i, j);
    }
    let inside = |c: DVec2, r: f64, q: DVec2| (q - c).length() <= r * (1.0 + 1e-12) + 1e-12;
    let circle2 = |a: DVec2, b: DVec2| ((a + b) * 0.5, (a - b).length() * 0.5);
    let circle3 = |a: DVec2, b: DVec2, c: DVec2| {
        let (bx, by, cx, cy) = (b.x - a.x, b.y - a.y, c.x - a.x, c.y - a.y);
        let d = 2.0 * (bx * cy - by * cx);
        if d.abs() < f64::MIN_POSITIVE {
            // Collinear: the circle of the farthest pair.
            let cands = [circle2(a, b), circle2(a, c), circle2(b, c)];
            return cands
                .into_iter()
                .fold((a, 0.0), |acc, x| if x.1 > acc.1 { x } else { acc });
        }
        let (b2, c2) = (bx * bx + by * by, cx * cx + cy * cy);
        let ux = (cy * b2 - by * c2) / d;
        let uy = (bx * c2 - cx * b2) / d;
        let o = DVec2::new(ux, uy);
        (a + o, o.length())
    };
    let (mut c, mut r) = (p[0], 0.0);
    for i in 1..p.len() {
        if inside(c, r, p[i]) {
            continue;
        }
        (c, r) = (p[i], 0.0);
        for j in 0..i {
            if inside(c, r, p[j]) {
                continue;
            }
            (c, r) = circle2(p[i], p[j]);
            for k in 0..j {
                if !inside(c, r, p[k]) {
                    (c, r) = circle3(p[i], p[j], p[k]);
                }
            }
        }
    }
    r
}

impl OrientTerms {
    /// `Σ w·term + guards`.
    pub fn weighted(&self, w: &OrientWeights) -> f64 {
        w.support_volume * self.support
            + w.overhang_area * self.overhang
            + w.height * self.height
            + w.contact * self.contact
            + w.cosmetic * self.cosmetic
            + w.staircase * self.staircase
            + w.peel * self.peel
            + w.suction * self.suction
            + w.trapped * self.trapped
            + self.guards
    }

    /// Each weighted contribution with a short label, in display order (zero weights left
    /// out), for the score breakdown of the Auto-Orient dialog.
    pub fn breakdown(&self, w: &OrientWeights) -> Vec<(&'static str, f64)> {
        let all = [
            ("Support volume", w.support_volume, self.support),
            ("Overhang area", w.overhang_area, self.overhang),
            ("Height", w.height, self.height),
            ("Bed contact", w.contact, self.contact),
            ("Cosmetic faces", w.cosmetic, self.cosmetic),
            ("Stair-stepping", w.staircase, self.staircase),
            ("Peel force", w.peel, self.peel),
            ("Suction cups", w.suction, self.suction),
            ("Trapped resin", w.trapped, self.trapped),
        ];
        let mut out: Vec<(&'static str, f64)> = all
            .into_iter()
            .filter(|(_, wt, _)| *wt != 0.0)
            .map(|(l, wt, v)| (l, wt * v))
            .collect();
        if self.guards > 0.0 {
            out.push(("Guards", self.guards));
        }
        out
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used, reason = "test")]
mod tests {
    use super::*;

    #[test]
    fn rect_fit_finds_the_diagonal_yaw() {
        // A 30 × 2 bar fits a 25 × 25 bed only diagonally (diagonal 35.4).
        let bar = vec![
            DVec2::new(0.0, 0.0),
            DVec2::new(30.0, 0.0),
            DVec2::new(30.0, 2.0),
            DVec2::new(0.0, 2.0),
        ];
        assert!(fits_rect(&bar, 25.0, 25.0));
        assert!(!fits_rect(&bar, 20.0, 20.0));
        assert!(fits_rect(&bar, 30.0, 2.0));
    }

    #[test]
    fn enclosing_circle_of_a_square() {
        let sq: Vec<DVec2> = (0..4)
            .map(|k| {
                let a = f64::from(k) * std::f64::consts::FRAC_PI_2;
                DVec2::new(a.cos(), a.sin()) * 5.0 + DVec2::new(3.0, -2.0)
            })
            .collect();
        assert!((enclosing_radius(&sq) - 5.0).abs() < 1e-9);
    }

    #[test]
    fn rotation_helpers_agree() {
        let d = DVec3::new(0.3, -0.5, 0.8).normalize();
        assert!((rotation_for(d) * d - DVec3::Z).length() < 1e-12);
        assert!((build_dir_of(rotation_for(d)) - d).length() < 1e-12);
        let cur = DQuat::from_rotation_z(0.7) * DQuat::from_rotation_x(0.2);
        let r = rotation_keeping_yaw(cur, d);
        assert!((r * d - DVec3::Z).length() < 1e-12);
        assert!((rotation_for(-DVec3::Z) * -DVec3::Z - DVec3::Z).length() < 1e-12);
    }
}
