//! Rotation-minimising frames and centerline sections (KH-15, nurbs note §7).
//!
//! - [`rotation_minimizing`]: the double-reflection method of Wang, Jüttler, Zheng & Liu
//!   (*ACM TOG* 27(1), 2008) at caller-chosen parameters. Each step reflects the frame in the
//!   bisector plane of the chord, then in the plane that maps the reflected tangent onto the
//!   next tangent; the normal is re-orthogonalised against the tangent after every step, so
//!   the frames are orthonormal to rounding. The global error is O(h⁴).
//! - [`centerline_sections`]: intermediate loft sections along a centerline. Every section is
//!   expressed in the RMF frame at its centerline foot point, the local curves are made
//!   compatible per segment index, and the local poles are interpolated (cubic, at the
//!   centerline parameters) and mapped back with the frames at the intermediate parameters.

use crate::fit::{self, InterpOpts};
use crate::skin::{self, CompatOpts, Section};
use crate::{Dir3, NurbsCurve3, NurbsError, Point2, Point3, Tolerance, Vec3};

/// An orthonormal frame on a curve: `tangent × normal = binormal`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Frame {
    /// Curve point.
    pub origin: Point3,
    /// Unit tangent.
    pub tangent: Dir3,
    /// Unit normal (rotation-minimising, not the Frenet normal).
    pub normal: Dir3,
    /// `tangent × normal`.
    pub binormal: Dir3,
}

impl Frame {
    /// Local coordinates `(normal, binormal, tangent)` of the world point `p`.
    fn to_local(self, p: Point3) -> Point3 {
        let d = p - self.origin;
        Point3::new(
            d.dot(self.normal.get()),
            d.dot(self.binormal.get()),
            d.dot(self.tangent.get()),
        )
    }

    /// World point of the local coordinates `l`.
    fn to_world(self, l: Point3) -> Point3 {
        self.origin + self.normal.get() * l.x + self.binormal.get() * l.y + self.tangent.get() * l.z
    }
}

/// Unit tangent at `t`; at a cusp (zero first derivative) the second derivative's direction.
fn tangent(c: &NurbsCurve3, t: f64, tol: &Tolerance) -> Result<Dir3, NurbsError> {
    let d = c.derivs(t, 2);
    Dir3::new(d[1], tol)
        .or_else(|| Dir3::new(d[2], tol))
        .ok_or(NurbsError::Degenerate(
            "curve has no tangent at a frame parameter",
        ))
}

/// Unit part of `v` orthogonal to `t`.
fn orthonormal(v: Vec3, t: Dir3, tol: &Tolerance) -> Option<Dir3> {
    let t = t.get();
    let w = v - t * v.dot(t);
    Dir3::new(
        w,
        &Tolerance {
            linear: tol.linear.min(1e-12),
            ..*tol
        },
    )
}

/// Rotation-minimising frames of `c` at `params` (in the given order, inside the domain),
/// starting with the part of `normal0` orthogonal to the tangent at `params[0]` (double
/// reflection, Wang et al. 2008). Consecutive coincident points keep the normal and rotate it
/// minimally onto the new tangent.
///
/// Errors: `Degenerate` for no parameters, a curve without a tangent at a parameter, or
/// `normal0` parallel to the first tangent; `OutOfDomain` for parameters outside the domain
/// or not finite.
pub fn rotation_minimizing(
    c: &NurbsCurve3,
    params: &[f64],
    normal0: Dir3,
    tol: &Tolerance,
) -> Result<Vec<Frame>, NurbsError> {
    let Some(&t0) = params.first() else {
        return Err(NurbsError::Degenerate("no frame parameters"));
    };
    let (a, b) = c.domain();
    if let Some(&t) = params.iter().find(|t| !(**t >= a && **t <= b)) {
        return Err(NurbsError::OutOfDomain(t));
    }
    let mut tg = tangent(c, t0, tol)?;
    let mut r = orthonormal(normal0.get(), tg, tol).ok_or(NurbsError::Degenerate(
        "the initial normal is parallel to the tangent",
    ))?;
    let mut x = c.eval(t0);
    let mut out = Vec::with_capacity(params.len());
    let frame = |x: Point3, tg: Dir3, r: Dir3| Frame {
        origin: x,
        tangent: tg,
        normal: r,
        binormal: Dir3::new_unchecked(tg.get().cross(r.get()).normalize()),
    };
    out.push(frame(x, tg, r));
    for &t in &params[1..] {
        let x1 = c.eval(t);
        let t1 = tangent(c, t, tol)?;
        let v1 = x1 - x;
        let c1 = v1.dot(v1);
        let (rl, tl) = if c1 > 0.0 {
            (
                r.get() - v1 * (2.0 / c1 * v1.dot(r.get())),
                tg.get() - v1 * (2.0 / c1 * v1.dot(tg.get())),
            )
        } else {
            (r.get(), tg.get())
        };
        let v2 = t1.get() - tl;
        let c2 = v2.dot(v2);
        let r1 = if c2 > 0.0 {
            rl - v2 * (2.0 / c2 * v2.dot(rl))
        } else {
            rl
        };
        r = orthonormal(r1, t1, tol).ok_or(NurbsError::Degenerate(
            "rotation-minimising frame collapsed",
        ))?;
        tg = t1;
        x = x1;
        out.push(frame(x, tg, r));
    }
    Ok(out)
}

/// Sample points of a section (for its centerline foot point).
fn section_center(s: &Section) -> Point3 {
    match s {
        Section::Point(p) => *p,
        Section::Chain(cs) => {
            let mut sum = Point3::ZERO;
            let mut n = 0usize;
            for c in cs {
                let (a, b) = c.domain();
                for k in 0..16 {
                    sum += c.eval(a + (b - a) * (k as f64 / 16.0));
                    n += 1;
                }
            }
            sum / n.max(1) as f64
        }
    }
}

/// Number of non-empty knot spans.
fn span_count(c: &NurbsCurve3) -> usize {
    let u = c.knots().as_slice();
    let p = c.degree();
    (p..c.poles().len())
        .filter(|&s| u[s + 1] > u[s])
        .count()
        .max(1)
}

/// Inserts `per_gap` intermediate sections between every pair of neighbouring sections along
/// `centerline` (nurbs note §7). The input sections are returned unchanged (bit-identical) at
/// positions `k · (per_gap + 1)`.
///
/// 1. Each section's foot point is the closest centerline point to the mean of 16 samples per
///    segment (an apex: the point itself). The foot parameters must be strictly monotone.
/// 2. Rotation-minimising frames run along the centerline through every foot and intermediate
///    parameter (at least 4 and about 64 double-reflection steps per knot span); the initial
///    normal comes from the first section (its first point), which does not change the result.
/// 3. Every section is expressed in its frame (normal, binormal, tangent coordinates). The
///    local segments with the same index are made compatible ([`skin::make_compatible`] with
///    `o`); apex sections become degenerate curves on the same knots.
/// 4. The local poles (rational: homogeneous poles and weights) are interpolated by a cubic
///    (or lower, for few sections) through the sections at their centerline parameters, then
///    evaluated at the `per_gap` equally spaced parameters of each gap and mapped back to
///    world space with the frames there.
///
/// Errors: `Degenerate` for fewer than two sections, chains with different segment counts or
/// sections out of order along the centerline (and the errors of [`rotation_minimizing`] and
/// [`skin::make_compatible`]).
pub fn centerline_sections(
    sections: &[Section],
    centerline: &NurbsCurve3,
    per_gap: usize,
    o: &CompatOpts,
    tol: &Tolerance,
) -> Result<Vec<Section>, NurbsError> {
    if sections.len() < 2 {
        return Err(NurbsError::Degenerate(
            "centerline sections need at least two sections",
        ));
    }
    if per_gap == 0 {
        return Ok(sections.to_vec());
    }
    let n_seg = sections.iter().find_map(|s| match s {
        Section::Chain(c) => Some(c.len()),
        Section::Point(_) => None,
    });
    let Some(n_seg) = n_seg else {
        return Err(NurbsError::Degenerate("all sections are points"));
    };
    if n_seg == 0
        || sections
            .iter()
            .any(|s| matches!(s, Section::Chain(c) if c.len() != n_seg))
    {
        return Err(NurbsError::Degenerate(
            "chain sections must have the same, non-zero segment count",
        ));
    }
    // 1. Foot parameters.
    let feet: Vec<f64> = sections
        .iter()
        .map(|s| centerline.closest_point(section_center(s), tol).t)
        .collect();
    let inc = feet.windows(2).all(|w| w[1] > w[0]);
    let dec = feet.windows(2).all(|w| w[1] < w[0]);
    if !(inc || dec) {
        return Err(NurbsError::Degenerate(
            "sections are not ordered along the centerline",
        ));
    }
    // 2. Frames at every needed parameter.
    let mut needed = Vec::new();
    for w in feet.windows(2) {
        needed.push(w[0]);
        for k in 1..=per_gap {
            needed.push(w[0] + (w[1] - w[0]) * (k as f64 / (per_gap + 1) as f64));
        }
    }
    needed.push(feet[feet.len() - 1]);
    let (ca, cb) = centerline.domain();
    let steps_per_unit = 64.0 * span_count(centerline) as f64 / (cb - ca);
    let mut fine = vec![needed[0]];
    let mut pick = vec![0usize];
    for w in needed.windows(2) {
        let n = ((w[1] - w[0]).abs() * steps_per_unit).ceil().max(4.0) as usize;
        for k in 1..n {
            fine.push(w[0] + (w[1] - w[0]) * (k as f64 / n as f64));
        }
        fine.push(w[1]);
        pick.push(fine.len() - 1);
    }
    let t0 = tangent(centerline, needed[0], tol)?;
    let o0 = centerline.eval(needed[0]);
    let normal0 = match &sections[0] {
        Section::Chain(c) => orthonormal(c[0].start() - o0, t0, tol),
        Section::Point(_) => None,
    }
    .unwrap_or_else(|| t0.any_orthogonal());
    let all = rotation_minimizing(centerline, &fine, normal0, tol)?;
    let frames: Vec<Frame> = pick.iter().map(|&k| all[k]).collect();
    let stride = per_gap + 1;
    let sec_frame = |j: usize| frames[j * stride];
    // Interpolation parameter: distance from the first foot along the parameter.
    let s_of = |t: f64| (t - feet[0]).abs();
    let s_sec: Vec<f64> = feet.iter().map(|&t| s_of(t)).collect();
    let n_sec = sections.len();
    let deg = 3.min(n_sec - 1);
    let interp = |data: Vec<Point3>| {
        fit::interpolate(
            &data,
            &InterpOpts {
                degree: deg,
                params: Some(s_sec.clone()),
                ..InterpOpts::default()
            },
        )
    };
    let interp_w = |data: Vec<Point2>| {
        fit::interpolate(
            &data,
            &InterpOpts {
                degree: deg,
                params: Some(s_sec.clone()),
                ..InterpOpts::default()
            },
        )
    };
    // 3–4. Per segment index.
    let mut inter: Vec<Vec<NurbsCurve3>> = vec![Vec::with_capacity(n_seg); (n_sec - 1) * per_gap];
    for k in 0..n_seg {
        let locals: Vec<NurbsCurve3> = sections
            .iter()
            .enumerate()
            .filter_map(|(j, s)| match s {
                Section::Chain(c) => Some(local_curve(&c[k], &sec_frame(j))),
                Section::Point(_) => None,
            })
            .collect::<Result<_, _>>()?;
        let comp = skin::make_compatible(&locals, o)?;
        let proto = &comp.curves[0];
        let n_poles = proto.poles().len();
        let rational = proto.is_rational();
        // Local poles and weights per section.
        let mut poles: Vec<Vec<Point3>> = Vec::with_capacity(n_sec);
        let mut weights: Vec<Vec<f64>> = Vec::with_capacity(n_sec);
        let mut next = 0usize;
        for (j, s) in sections.iter().enumerate() {
            match s {
                Section::Chain(_) => {
                    let c = &comp.curves[next];
                    next += 1;
                    poles.push(c.poles().to_vec());
                    weights.push(
                        c.weights()
                            .map_or_else(|| vec![1.0; n_poles], <[f64]>::to_vec),
                    );
                }
                Section::Point(p) => {
                    poles.push(vec![sec_frame(j).to_local(*p); n_poles]);
                    weights.push(vec![1.0; n_poles]);
                }
            }
        }
        let mut new_poles = vec![vec![Point3::ZERO; n_poles]; (n_sec - 1) * per_gap];
        let mut new_w = vec![vec![1.0; n_poles]; (n_sec - 1) * per_gap];
        for a in 0..n_poles {
            let hp: Vec<Point3> = (0..n_sec).map(|j| poles[j][a] * weights[j][a]).collect();
            let cp = interp(hp)?;
            let cw = if rational {
                Some(interp_w(
                    (0..n_sec)
                        .map(|j| Point2::new(weights[j][a], 0.0))
                        .collect(),
                )?)
            } else {
                None
            };
            for g in 0..n_sec - 1 {
                for m in 1..=per_gap {
                    let idx = g * per_gap + (m - 1);
                    let s = s_of(needed[g * stride + m]);
                    let w = cw.as_ref().map_or(1.0, |c| c.eval(s).x);
                    if !(w.is_finite() && w > 0.0) {
                        return Err(NurbsError::Degenerate(
                            "interpolated section weights are not positive",
                        ));
                    }
                    new_poles[idx][a] = cp.eval(s) / w;
                    new_w[idx][a] = w;
                }
            }
        }
        for g in 0..n_sec - 1 {
            for m in 1..=per_gap {
                let idx = g * per_gap + (m - 1);
                let f = frames[g * stride + m];
                let world: Vec<Point3> = new_poles[idx].iter().map(|&l| f.to_world(l)).collect();
                let c = NurbsCurve3::new(
                    proto.degree(),
                    proto.knots().clone(),
                    world,
                    rational.then(|| new_w[idx].clone()),
                )?;
                inter[idx].push(c);
            }
        }
    }
    let mut out = Vec::with_capacity(n_sec + inter.len());
    let mut it = inter.into_iter();
    for (j, s) in sections.iter().enumerate() {
        out.push(s.clone());
        if j + 1 < n_sec {
            for _ in 0..per_gap {
                if let Some(c) = it.next() {
                    out.push(Section::Chain(c));
                }
            }
        }
    }
    Ok(out)
}

/// `c` in the local coordinates of `f` (an affine map of the poles; weights unchanged).
fn local_curve(c: &NurbsCurve3, f: &Frame) -> Result<NurbsCurve3, NurbsError> {
    NurbsCurve3::new(
        c.degree(),
        c.knots().clone(),
        c.poles().iter().map(|&p| f.to_local(p)).collect(),
        c.weights().map(<[f64]>::to_vec),
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::analytic;

    #[test]
    fn line_frames_are_constant() {
        let c = analytic::line(Point3::ZERO, Point3::new(0.0, 0.0, 10.0));
        let ps: Vec<f64> = (0..=10).map(|k| k as f64 / 10.0).collect();
        let f = rotation_minimizing(&c, &ps, Dir3::X, &Tolerance::DEFAULT).unwrap();
        for x in &f {
            assert!((x.normal.get() - Vec3::X).length() < 1e-15);
            assert!((x.binormal.get() - Vec3::Y).length() < 1e-15);
        }
        assert!(rotation_minimizing(&c, &ps, Dir3::Z, &Tolerance::DEFAULT).is_err());
        assert!(rotation_minimizing(&c, &[], Dir3::X, &Tolerance::DEFAULT).is_err());
        assert!(rotation_minimizing(&c, &[2.0], Dir3::X, &Tolerance::DEFAULT).is_err());
    }
}
