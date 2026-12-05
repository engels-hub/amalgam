//! OpenSubdiv `Sdc` creasing rules, reproduced exactly (S09 FRM-01, note §3).
//!
//! Sharpness arithmetic stays in `f32` with the same operation order as OpenSubdiv's
//! `Sdc::Crease` (`sdc/crease.cpp`, v3.6.0), so the semi-sharp decay and the transitional
//! weights match the oracle bit for bit; the weights derived from them are `f64`, as in
//! `Far::PrimvarRefinerReal<double>`.

use crate::SHARPNESS_INFINITE;

/// Vertex subdivision rule (OpenSubdiv `Sdc::Crease::Rule`).
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub(crate) enum Rule {
    Smooth,
    Dart,
    Crease,
    Corner,
}

pub(crate) fn is_sharp(s: f32) -> bool {
    s > 0.0
}

pub(crate) fn is_infinite(s: f32) -> bool {
    s >= SHARPNESS_INFINITE
}

pub(crate) fn is_semi_sharp(s: f32) -> bool {
    0.0 < s && s < SHARPNESS_INFINITE
}

/// `Crease::decrementSharpness`.
pub(crate) fn decrement(s: f32) -> f32 {
    if s <= 0.0 {
        0.0
    } else if is_infinite(s) {
        SHARPNESS_INFINITE
    } else if s > 1.0 {
        s - 1.0
    } else {
        0.0
    }
}

/// `Crease::DetermineVertexVertexRule(vertexSharpness, sharpEdgeCount)`.
pub(crate) fn vertex_rule(vertex_sharpness: f32, sharp_edges: usize) -> Rule {
    if is_sharp(vertex_sharpness) {
        return Rule::Corner;
    }
    match sharp_edges {
        0 => Rule::Smooth,
        1 => Rule::Dart,
        2 => Rule::Crease,
        _ => Rule::Corner,
    }
}

/// Rule from the vertex sharpness and the sharpness of its incident edges.
pub(crate) fn rule_of(vertex_sharpness: f32, edges: impl Iterator<Item = f32>) -> Rule {
    vertex_rule(vertex_sharpness, edges.filter(|&s| is_sharp(s)).count())
}

/// `Crease::SubdivideEdgeSharpnessAtVertex`: the sharpness of the child of an edge with
/// sharpness `s` at its end vertex, whose incident edges have sharpness `ring` (in fan
/// order). Only meaningful for semi-sharp `s`; smooth and infinite pass through.
pub(crate) fn child_edge_sharpness(chaikin: bool, s: f32, ring: &[f32]) -> f32 {
    if !chaikin || ring.len() < 2 {
        return decrement(s);
    }
    if s <= 0.0 {
        return 0.0;
    }
    if is_infinite(s) {
        return SHARPNESS_INFINITE;
    }
    let mut sum = 0.0f32;
    let mut count = 0u32;
    for &r in ring {
        if is_semi_sharp(r) {
            count += 1;
            sum += r;
        }
    }
    let mut s = s;
    if count > 1 {
        let avg = (sum - s) / (count - 1) as f32;
        s = (0.75f32 * s) + (0.25f32 * avg);
    }
    s -= 1.0;
    if is_sharp(s) { s } else { 0.0 }
}

/// `Crease::ComputeFractionalWeightAtVertex`.
pub(crate) fn fractional_weight(
    uniform: bool,
    parent_vertex: f32,
    child_vertex: f32,
    parent: &[f32],
    child: &[f32],
) -> f32 {
    let mut count = 0u32;
    let mut sum = 0.0f32;
    if is_sharp(parent_vertex) && !is_sharp(child_vertex) {
        count = 1;
        sum = parent_vertex;
    }
    if uniform {
        for &p in parent {
            if is_sharp(p) && p <= 1.0 {
                sum += p;
                count += 1;
            }
        }
    } else {
        for (&p, &c) in parent.iter().zip(child) {
            if is_sharp(p) && !is_sharp(c) {
                sum += p;
                count += 1;
            }
        }
    }
    if count == 0 {
        return 0.0;
    }
    let w = sum / count as f32;
    if w > 1.0 { 1.0 } else { w }
}

/// `Crease::GetSharpEdgePairOfCrease`: first and last sharp edge of the fan.
pub(crate) fn crease_ends(ring: &[f32]) -> [usize; 2] {
    let first = ring.iter().position(|&s| is_sharp(s)).unwrap_or(0);
    let last = ring.iter().rposition(|&s| is_sharp(s)).unwrap_or(0);
    [first, last]
}

#[cfg(test)]
mod tests {
    #![allow(clippy::float_cmp, reason = "exact sharpness arithmetic")]

    use super::*;

    #[test]
    fn decrement_matches_opensubdiv() {
        assert_eq!(decrement(0.0), 0.0);
        assert_eq!(decrement(0.5), 0.0);
        assert_eq!(decrement(1.0), 0.0);
        assert_eq!(decrement(1.5), 0.5);
        assert_eq!(decrement(10.0), 10.0);
        assert_eq!(decrement(12.0), 10.0);
    }

    #[test]
    fn rules() {
        assert_eq!(vertex_rule(0.0, 0), Rule::Smooth);
        assert_eq!(vertex_rule(0.0, 1), Rule::Dart);
        assert_eq!(vertex_rule(0.0, 2), Rule::Crease);
        assert_eq!(vertex_rule(0.0, 3), Rule::Corner);
        assert_eq!(vertex_rule(0.1, 0), Rule::Corner);
    }

    #[test]
    fn chaikin_blends_neighbours() {
        // Two semi-sharp edges 2.0 and 1.0: 0.75·2 + 0.25·1 − 1 = 0.75.
        assert_eq!(child_edge_sharpness(true, 2.0, &[2.0, 0.0, 1.0, 0.0]), 0.75);
        assert_eq!(child_edge_sharpness(false, 2.0, &[2.0, 0.0, 1.0, 0.0]), 1.0);
        // One semi-sharp edge: plain decrement.
        assert_eq!(child_edge_sharpness(true, 2.5, &[2.5, 0.0, 10.0, 0.0]), 1.5);
    }

    #[test]
    fn fractional_weight_cases() {
        assert_eq!(
            fractional_weight(true, 0.0, 0.0, &[0.5, 0.0, 0.5], &[0.0; 3]),
            0.5
        );
        assert_eq!(
            fractional_weight(true, 0.0, 0.0, &[2.0, 0.0, 2.0], &[1.0; 3]),
            0.0
        );
        assert_eq!(
            fractional_weight(true, 0.25, 0.0, &[0.0; 3], &[0.0; 3]),
            0.25
        );
        assert_eq!(
            fractional_weight(false, 0.0, 0.0, &[1.5, 0.0], &[0.0, 0.0]),
            1.0
        );
    }
}
