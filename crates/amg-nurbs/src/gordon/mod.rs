//! Gordon surfaces through curve networks (KH-15; Gordon 1969, TiGL / Siggel et al. 2019,
//! nurbs note §6).
//!
//! [`gordon`] interpolates a network of **profiles** `f_i(u)` and **guides** `g_j(v)`:
//!
//! 1. **Sort the network.** Every profile × guide pair must cross exactly once within
//!    `net_tol` ([`NurbsError::NetworkMiss`] / [`NurbsError::NetworkMultiple`] name the input
//!    indices). Profiles are ordered along the guides and guides along the profiles, reversed
//!    curves are flipped, open curves are trimmed to their outer crossings, and closed curves
//!    get their seam moved to the first crossing.
//! 2. **Common parameters.** `ū_j` (guides on the profiles) and `v̄_i` (profiles on the guides)
//!    are the mean normalised crossing parameters. A family whose crossings already sit at the
//!    common values (iso-curve networks) is made compatible exactly; otherwise every curve is
//!    re-approximated as `c ∘ φ` with a Fritsch–Carlson monotone map `φ` (module `reparam`),
//!    all curves of the family on one knot vector, within `fit_tol / 4` each. A closed family
//!    crossed by only two curves takes its orientation from the tangents at the first crossing.
//! 3. **Boolean sum.** The profile skin `S_p` interpolates the profiles at `v̄`, the guide skin
//!    `S_g` the guides at `ū`, and the tensor term `T` the crossing points (the mean of the
//!    profile and guide point), all with the same interpolation scheme and degrees
//!    `min(degree, count − 1)` (closed families: periodic). The three surfaces are made
//!    compatible exactly (degree elevation + knot union) and `S = S_p + S_g − T` pole-wise.
//!
//! The result interpolates every network curve up to the approximation of step 2 (`fit_tol /
//! 4` per curve) and half the crossing mismatch, times the Lebesgue constant of the skin
//! scheme; [`Gordon::max_network_error`] measures it.

mod network;
mod reparam;

use crate::fit::{self, InterpOpts};
use crate::skin::{self, CompatOpts};
use crate::{Grid, KnotVector, MAX_DEGREE, NurbsCurve3, NurbsError, NurbsSurface3, Point3, UV};

/// Options of [`gordon`].
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct GordonOpts {
    /// Largest distance at which a profile and a guide count as crossing, mm. Default 1e-4.
    pub net_tol: f64,
    /// Compatibility / reparametrisation options (`fit_tol`, `max_poles`). Default: the
    /// [`CompatOpts`] default with `max_poles` 1000 (a reparametrised family on one shared
    /// knot vector needs a few hundred poles at `fit_tol` 1e-5 mm on typical networks).
    pub compat: CompatOpts,
    /// Interpolation degree of the skins across the profiles (`[0]`, in u) and across the
    /// guides (`[1]`, in v), reduced to `count − 1`. Default `[3, 3]`.
    pub degree: [usize; 2],
}

/// Default `compat.max_poles` of [`GordonOpts`].
pub const DEFAULT_MAX_POLES: usize = 1000;

impl Default for GordonOpts {
    fn default() -> Self {
        GordonOpts {
            net_tol: 1e-4,
            compat: CompatOpts {
                max_poles: DEFAULT_MAX_POLES,
                ..CompatOpts::default()
            },
            degree: [3, 3],
        }
    }
}

/// Result of [`gordon`]. u runs along the profiles, v along the guides; domain `[0, 1]²`.
///
/// A curve that repeats an earlier one (every crossing within `max(10·net_tol, 1e-9·D)`, for
/// example the seam guide of a closed network listed at both ends) is used once and reports
/// the parameter of the earlier curve.
#[derive(Clone, Debug)]
pub struct Gordon {
    /// The surface.
    pub surface: NurbsSurface3,
    /// v-parameter of each profile, in **input** order.
    pub profile_params: Vec<f64>,
    /// u-parameter of each guide, in **input** order.
    pub guide_params: Vec<f64>,
    /// Largest distance from a network curve to the surface, mm: 101 samples `c(φ(t))` per
    /// (trimmed) input curve, each measured to `S(t, v̄_i)` (guides: `S(ū_j, t)`) and, when
    /// that exceeds `fit_tol / 100`, projected onto the surface by Newton iteration from
    /// there. A local foot point, so an upper bound of the true distance at those samples.
    pub max_network_error: f64,
}

/// Gordon surface through `profiles` and `guides` (see the module docs).
///
/// Errors: `Degenerate` for fewer than two (distinct) curves per family or invalid options; `NetworkMiss` / `NetworkMultiple` (input
/// indices); `Incompatible` if the curves cross in inconsistent orders or open and closed
/// curves are mixed in one family; `TooManyPoles` / `ToleranceNotMet` if a family cannot be
/// reparametrised within `compat.max_poles` / `compat.fit_tol / 4`.
pub fn gordon(
    profiles: &[NurbsCurve3],
    guides: &[NurbsCurve3],
    o: &GordonOpts,
) -> Result<Gordon, NurbsError> {
    build(profiles, guides, o, false)
}

/// Counter-example for the KH-15 design (`#[doc(hidden)]`): the shortcut of
/// `monstertruck-geometry`'s Gordon. It assumes the crossings sit at **uniform** parameters
/// (no reparametrisation) and uses degree 1 for the skins and the tensor term. The network is
/// still sorted and trimmed as in [`gordon`]. On networks with non-uniform crossing
/// parameters the result does not interpolate the curves.
#[doc(hidden)]
pub fn gordon_uniform_shortcut(
    profiles: &[NurbsCurve3],
    guides: &[NurbsCurve3],
    o: &GordonOpts,
) -> Result<Gordon, NurbsError> {
    build(profiles, guides, o, true)
}

fn build(
    profiles: &[NurbsCurve3],
    guides: &[NurbsCurve3],
    o: &GordonOpts,
    shortcut: bool,
) -> Result<Gordon, NurbsError> {
    if profiles.len() < 2 || guides.len() < 2 {
        return Err(NurbsError::Degenerate(
            "a Gordon network needs at least two profiles and two guides",
        ));
    }
    if !(o.net_tol.is_finite() && o.net_tol > 0.0)
        || o.degree.iter().any(|&d| d == 0 || d > MAX_DEGREE)
    {
        return Err(NurbsError::Degenerate("invalid Gordon options"));
    }
    let diag = {
        let mut bb = profiles[0].bbox();
        for c in profiles.iter().chain(guides) {
            let b = c.bbox();
            bb = bb.union(&b);
        }
        bb.diagonal()
    };
    let net = network::prepare(profiles, guides, o.net_tol, diag)?;
    let (np, ng) = (net.profiles.len(), net.guides.len());
    let mean = |rows: &[Vec<f64>]| -> Vec<f64> {
        let n = rows[0].len();
        let mut m: Vec<f64> = (0..n)
            .map(|k| rows.iter().map(|r| r[k]).sum::<f64>() / rows.len() as f64)
            .collect();
        m[0] = 0.0;
        m[n - 1] = 1.0;
        m
    };
    let uniform = |n: usize| -> Vec<f64> {
        (0..n)
            .map(|k| {
                if k + 1 == n {
                    1.0
                } else {
                    k as f64 / (n - 1) as f64
                }
            })
            .collect()
    };
    let (ubar, vbar) = if shortcut {
        (uniform(net.u_cross[0].len()), uniform(net.v_cross[0].len()))
    } else {
        (mean(&net.u_cross), mean(&net.v_cross))
    };
    if !(ubar.windows(2).all(|w| w[1] > w[0]) && vbar.windows(2).all(|w| w[1] > w[0])) {
        return Err(NurbsError::Degenerate(
            "common crossing parameters are not increasing",
        ));
    }
    let (fp, fg) = if shortcut {
        (
            reparam::Family {
                curves: skin::make_compatible(&net.profiles, &o.compat)?.curves,
                maps: vec![None; np],
            },
            reparam::Family {
                curves: skin::make_compatible(&net.guides, &o.compat)?.curves,
                maps: vec![None; ng],
            },
        )
    } else {
        (
            reparam::family(&net.profiles, &net.u_cross, &ubar, net.closed_u, &o.compat)?,
            reparam::family(&net.guides, &net.v_cross, &vbar, net.closed_v, &o.compat)?,
        )
    };
    if fp
        .curves
        .iter()
        .chain(&fg.curves)
        .any(NurbsCurve3::is_rational)
    {
        // Only the shortcut can keep rational curves (exact compatibility).
        return Err(NurbsError::Incompatible(
            "the uniform shortcut does not take rational curves".to_owned(),
        ));
    }
    let (qu, qv) = if shortcut {
        (1, 1)
    } else {
        (o.degree[0].min(ng - 1), o.degree[1].min(np - 1))
    };
    let su = Scheme {
        params: &ubar,
        degree: qu,
        closed: net.closed_u,
    };
    let sv = Scheme {
        params: &vbar,
        degree: qv,
        closed: net.closed_v,
    };
    // Crossing points: the mean of the profile and the guide point.
    let x: Vec<Vec<Point3>> = (0..np)
        .map(|k| {
            (0..ng)
                .map(|l| {
                    let a = if shortcut {
                        net.profiles[k].eval(net.u_cross[k][l])
                    } else {
                        fp.curves[k].eval(ubar[l])
                    };
                    let b = if shortcut {
                        net.guides[l].eval(net.v_cross[l][k])
                    } else {
                        fg.curves[l].eval(vbar[k])
                    };
                    (a + b) * 0.5
                })
                .collect()
        })
        .collect();
    // Profile skin: u from the profiles, v interpolated through them.
    let pc = &fp.curves;
    let nu_p = pc[0].poles().len();
    let cols: Vec<Vec<Point3>> = (0..nu_p)
        .map(|a| pc.iter().map(|c| c.poles()[a]).collect())
        .collect();
    let (kv_p, poles_p) = sv.interp_all(&cols)?;
    let s_p = NurbsSurface3::new(
        [pc[0].degree(), qv],
        [pc[0].knots().clone(), kv_p],
        Grid::from_fn(nu_p, poles_p[0].len(), |a, b| poles_p[a][b]),
        None,
    )?;
    // Guide skin: v from the guides, u interpolated through them.
    let gc = &fg.curves;
    let nv_g = gc[0].poles().len();
    let cols: Vec<Vec<Point3>> = (0..nv_g)
        .map(|b| gc.iter().map(|c| c.poles()[b]).collect())
        .collect();
    let (ku_g, poles_g) = su.interp_all(&cols)?;
    let s_g = NurbsSurface3::new(
        [qu, gc[0].degree()],
        [ku_g, gc[0].knots().clone()],
        Grid::from_fn(poles_g[0].len(), nv_g, |a, b| poles_g[b][a]),
        None,
    )?;
    // Tensor term through the crossing points, same schemes.
    let (ku_t, rows) = su.interp_all(&x)?;
    let nu_t = rows[0].len();
    let cols: Vec<Vec<Point3>> = (0..nu_t)
        .map(|a| rows.iter().map(|r| r[a]).collect())
        .collect();
    let (kv_t, poles_t) = sv.interp_all(&cols)?;
    let s_t = NurbsSurface3::new(
        [qu, qv],
        [ku_t, kv_t],
        Grid::from_fn(nu_t, poles_t[0].len(), |a, b| poles_t[a][b]),
        None,
    )?;
    let [s_p, s_g, s_t] = compatible_surfaces([s_p, s_g, s_t])?;
    let (gp, gg, gt) = (s_p.poles(), s_g.poles(), s_t.poles());
    let poles = Grid::from_fn(gp.nu(), gp.nv(), |a, b| {
        gp.get(a, b) + gg.get(a, b) - gt.get(a, b)
    });
    let surface = NurbsSurface3::new(
        [s_p.degree(UV::U), s_p.degree(UV::V)],
        [s_p.knots(UV::U).clone(), s_p.knots(UV::V).clone()],
        poles,
        None,
    )?;
    // Network error against the prepared curves through their maps.
    const SAMPLES: usize = 101;
    let mut err = 0.0f64;
    for ((c, map), &v) in net.profiles.iter().zip(&fp.maps).zip(&vbar) {
        for s in 0..SAMPLES {
            let t = s as f64 / (SAMPLES - 1) as f64;
            let ct = map.as_ref().map_or(t, |m| m.eval(t).0);
            err = err.max(foot_distance(
                &surface,
                c.eval(ct),
                (t, v),
                o.compat.fit_tol,
            ));
        }
    }
    for ((c, map), &u) in net.guides.iter().zip(&fg.maps).zip(&ubar) {
        for s in 0..SAMPLES {
            let t = s as f64 / (SAMPLES - 1) as f64;
            let ct = map.as_ref().map_or(t, |m| m.eval(t).0);
            err = err.max(foot_distance(
                &surface,
                c.eval(ct),
                (u, t),
                o.compat.fit_tol,
            ));
        }
    }
    let mut profile_params = vec![0.0; profiles.len()];
    for (k, &i) in net.p_index.iter().enumerate() {
        profile_params[i] = vbar[k];
    }
    for &(dup, kept) in &net.p_alias {
        profile_params[dup] = profile_params[kept];
    }
    let mut guide_params = vec![0.0; guides.len()];
    for (l, &j) in net.g_index.iter().enumerate() {
        guide_params[j] = ubar[l];
    }
    for &(dup, kept) in &net.g_alias {
        guide_params[dup] = guide_params[kept];
    }
    Ok(Gordon {
        surface,
        profile_params,
        guide_params,
        max_network_error: err,
    })
}

/// Distance from `q` to `s` near `(u, v)`: the distance to `S(u, v)` when that is already
/// below `fit_tol / 100`, else a Newton foot point from `(u, v)`. Either way an upper bound
/// of the distance to the surface.
fn foot_distance(s: &NurbsSurface3, q: Point3, uv: (f64, f64), fit_tol: f64) -> f64 {
    let d = (s.eval(uv.0, uv.1) - q).length();
    if d <= 0.01 * fit_tol {
        return d;
    }
    s.newton_foot(q, uv, 1e-12, 20).2.min(d)
}

/// Interpolation scheme of one direction: the same parameters and degree for every column, so
/// every result shares one knot vector.
struct Scheme<'a> {
    /// Crossing parameters (closed: plus the closing value 1).
    params: &'a [f64],
    degree: usize,
    closed: bool,
}

impl Scheme<'_> {
    /// Interpolates every column (one point per crossing curve) and returns the shared knots
    /// and the poles per column.
    fn interp_all(
        &self,
        cols: &[Vec<Point3>],
    ) -> Result<(KnotVector, Vec<Vec<Point3>>), NurbsError> {
        let mut knots: Option<KnotVector> = None;
        let mut out = Vec::with_capacity(cols.len());
        for col in cols {
            let c = if self.closed {
                fit::closed_core(col, self.params, self.degree)?
            } else {
                fit::interpolate(
                    col,
                    &InterpOpts {
                        degree: self.degree,
                        params: Some(self.params.to_vec()),
                        ..InterpOpts::default()
                    },
                )?
            };
            if knots.is_none() {
                knots = Some(c.knots().clone());
            }
            out.push(c.poles().to_vec());
        }
        let knots = knots.ok_or(NurbsError::Degenerate("no columns to interpolate"))?;
        Ok((knots, out))
    }
}

/// Knot-value tolerance of the knot union on `[0, 1]` (as in `skin`).
const KNOT_TOL: f64 = 1e-12;

/// Same degrees and knot vectors per direction, exactly (elevation + knot union).
fn compatible_surfaces(s: [NurbsSurface3; 3]) -> Result<[NurbsSurface3; 3], NurbsError> {
    let mut s = s;
    for d in [UV::U, UV::V] {
        let p = s.iter().map(|x| x.degree(d)).max().unwrap_or(1);
        for x in &mut s {
            let by = p - x.degree(d);
            if by > 0 {
                *x = x.elevate_degree(d, by)?;
            }
        }
        let mut union = s[0].knots(d).clone();
        for x in &s[1..] {
            union = union.union(x.knots(d), KNOT_TOL);
        }
        for x in &mut s {
            let missing = x.knots(d).missing_from(&union, KNOT_TOL);
            if !missing.is_empty() {
                *x = x.refine_knots(d, &missing)?;
            }
        }
    }
    let size = |x: &NurbsSurface3| (x.poles().nu(), x.poles().nv());
    if s.iter().any(|x| size(x) != size(&s[0])) {
        return Err(NurbsError::Incompatible(
            "Gordon skins did not refine onto one knot vector".to_owned(),
        ));
    }
    Ok(s)
}
