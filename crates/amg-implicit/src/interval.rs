//! Outward-rounded interval arithmetic for conservative range evaluation (IMP-01).
//!
//! Every operation rounds its result outwards by one ulp (`next_down` / `next_up`), so an
//! interval computed from intervals that contain some f64 values also contains the f64 result
//! of the same operation on those values, whatever the rounding of the point evaluator.

/// Closed interval `[lo, hi]`, used by interval evaluation.
///
/// An interval with a NaN bound means "unknown" and is treated as the whole real line by
/// [`Interval::contains`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Interval {
    /// Lower bound.
    pub lo: f64,
    /// Upper bound.
    pub hi: f64,
}

impl Interval {
    /// The whole real line.
    pub const EVERYTHING: Interval = Interval {
        lo: f64::NEG_INFINITY,
        hi: f64::INFINITY,
    };

    /// `[lo, hi]` as given (no reordering).
    pub const fn new(lo: f64, hi: f64) -> Interval {
        Interval { lo, hi }
    }

    /// The degenerate interval `[v, v]`.
    pub const fn point(v: f64) -> Interval {
        Interval { lo: v, hi: v }
    }

    /// True if `v` lies in the interval. An interval with a NaN bound contains everything.
    pub fn contains(&self, v: f64) -> bool {
        if self.lo.is_nan() || self.hi.is_nan() {
            return true;
        }
        self.lo <= v && v <= self.hi
    }

    /// `hi − lo`.
    pub fn width(&self) -> f64 {
        self.hi - self.lo
    }

    /// Widened outwards by `e ≥ 0` on both sides (rounded outwards).
    pub fn widened(self, e: f64) -> Interval {
        Interval::new((self.lo - e).next_down(), (self.hi + e).next_up())
    }

    /// Intersection, keeping a valid interval: if the two do not overlap (which only happens
    /// through rounding of two valid enclosures), `self` is returned.
    pub fn intersect(self, o: Interval) -> Interval {
        let lo = self.lo.max(o.lo);
        let hi = self.hi.min(o.hi);
        if lo <= hi {
            Interval::new(lo, hi)
        } else {
            self
        }
    }

    pub(crate) fn round_out(lo: f64, hi: f64) -> Interval {
        Interval::new(lo.next_down(), hi.next_up())
    }

    /// `self · c` for a finite constant (exact sign handling).
    pub fn scale(self, c: f64) -> Interval {
        if c >= 0.0 {
            Interval::round_out(self.lo * c, self.hi * c)
        } else {
            Interval::round_out(self.hi * c, self.lo * c)
        }
    }

    /// `|self|` (exact).
    pub fn abs(self) -> Interval {
        if self.lo >= 0.0 {
            self
        } else if self.hi <= 0.0 {
            -self
        } else {
            Interval::new(0.0, (-self.lo).max(self.hi))
        }
    }

    /// `min(self, o)` (exact).
    pub fn min(self, o: Interval) -> Interval {
        Interval::new(self.lo.min(o.lo), self.hi.min(o.hi))
    }

    /// `max(self, o)` (exact).
    pub fn max(self, o: Interval) -> Interval {
        Interval::new(self.lo.max(o.lo), self.hi.max(o.hi))
    }
}

impl std::ops::Add for Interval {
    type Output = Interval;
    /// `self + o`, rounded outwards.
    fn add(self, o: Interval) -> Interval {
        Interval::round_out(self.lo + o.lo, self.hi + o.hi)
    }
}

impl std::ops::Sub for Interval {
    type Output = Interval;
    /// `self − o`, rounded outwards.
    fn sub(self, o: Interval) -> Interval {
        Interval::round_out(self.lo - o.hi, self.hi - o.lo)
    }
}

impl std::ops::Neg for Interval {
    type Output = Interval;
    /// `−self` (exact).
    fn neg(self) -> Interval {
        Interval::new(-self.hi, -self.lo)
    }
}

impl Default for Interval {
    fn default() -> Self {
        Interval::EVERYTHING
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ops_contain_point_results() {
        let a = Interval::new(-1.5, 2.0);
        let b = Interval::new(0.25, 3.0);
        for x in [-1.5, -0.3, 0.0, 1.1, 2.0] {
            for y in [0.25, 1.0, 3.0] {
                assert!((a + b).contains(x + y));
                assert!((a - b).contains(x - y));
                assert!(a.min(b).contains(f64::min(x, y)));
                assert!(a.max(b).contains(f64::max(x, y)));
                assert!(a.abs().contains(f64::abs(x)));
                assert!((-a).contains(-x));
                assert!(a.scale(-0.7).contains(x * -0.7));
            }
        }
    }

    #[test]
    fn nan_contains_everything_and_intersect_keeps_valid() {
        assert!(Interval::new(f64::NAN, 0.0).contains(5.0));
        let a = Interval::new(0.0, 1.0);
        assert_eq!(a.intersect(Interval::new(2.0, 3.0)), a);
        assert_eq!(
            a.intersect(Interval::new(0.5, 3.0)),
            Interval::new(0.5, 1.0)
        );
    }
}
