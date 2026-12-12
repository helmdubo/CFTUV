//! Structural frame roles are raw analysis facts. Runtime inheritance and
//! placement promotions do not enter this classifier.

use crate::geometry::{dot, squared, unit, Basis, Point};
use crate::surface::vector::{cross, sub};
use crate::{BoundaryChain, FrameRole, Neighbor};

#[derive(Clone, Copy, Default)]
struct Axis {
    support: f64,
    deviation: f64,
    peak: f64,
}

impl Axis {
    fn record(&mut self, along: f64, across: f64, dn: f64, length: f64) {
        self.support += (along * along + dn * dn).sqrt();
        let drift = across / length;
        self.deviation += drift * length;
        self.peak = self.peak.max(drift);
    }

    fn passes(&self, length: f64, threshold: f64, strict: bool) -> bool {
        let peak_limit = if strict {
            (threshold * 2.).max(threshold + 0.03)
        } else {
            (threshold * 4.).max(threshold + 0.08)
        };
        self.support > 1e-6
            && self.deviation < threshold
            && self.peak < peak_limit
            && self.deviation * length.sqrt() < 0.02
    }
}

#[derive(Default)]
struct Metrics {
    horizontal: Axis,
    vertical: Axis,
    normal: f64,
    length: f64,
}

fn measure(points: &[Point], vertices: &[usize], basis: Basis) -> Metrics {
    let mut result = Metrics::default();
    let n = cross(basis.u, basis.v);
    if squared(n) < 1e-8 {
        return result;
    }
    let n = unit(n);
    // The source classifier measures consecutive stored vertices. A closed
    // chain does not repeat its anchor at the end of this metric.
    for ids in vertices.windows(2) {
        let delta = sub(points[ids[1]], points[ids[0]]);
        let length = squared(delta).sqrt();
        if length < 1e-8 {
            continue;
        }
        let [u, v] = basis.project(delta).map(f64::abs);
        let normal = dot(delta, n).abs();
        result.horizontal.record(u, v, normal, length);
        result.vertical.record(v, u, normal, length);
        result.normal += normal;
        result.length += length;
    }
    if result.length > 0. {
        result.horizontal.deviation /= result.length;
        result.vertical.deviation /= result.length;
    }
    result
}

pub fn classify(points: &[Point], vertices: &[usize], basis: Basis, strict: bool) -> FrameRole {
    use FrameRole::*;
    let Metrics {
        horizontal: h,
        vertical: v,
        length,
        normal,
    } = measure(points, vertices, basis);
    if length < 1e-8 {
        return Free;
    }
    let h_ok = h.passes(length, 0.04_f64.max(0.04 * (normal / length)), strict);
    let v_ok = v.passes(length, 0.04, strict);
    match (h_ok, v_ok) {
        (false, false) => Free,
        (true, false) => Horizontal,
        (false, true) => Vertical,
        (true, true) => {
            let prefer_h = if (h.deviation - v.deviation).abs() > 1e-6 {
                h.deviation < v.deviation
            } else {
                h.support >= v.support
            };
            if prefer_h {
                Horizontal
            } else {
                Vertical
            }
        }
    }
}

fn confidence(
    chain: &BoundaryChain,
    points: &[Point],
    basis: Basis,
) -> (f64, f64, f64, f64, usize, usize) {
    let metrics = measure(points, &chain.vert_indices, basis);
    let axis = if chain.frame_role == FrameRole::Horizontal {
        metrics.horizontal
    } else {
        metrics.vertical
    };
    (
        axis.support,
        metrics.length,
        -axis.deviation,
        -axis.peak,
        chain.vert_indices.len(),
        chain.edge_indices.len(),
    )
}

pub fn resolve_contacts(chains: &mut [BoundaryChain], points: &[Point], basis: Basis) {
    let n = chains.len();
    if n < 2 {
        return;
    }
    for i in 0..if n == 2 { 1 } else { n } {
        let j = (i + 1) % n;
        let (a, b) = (&chains[i], &chains[j]);
        if a.frame_role == FrameRole::Free
            || a.frame_role != b.frame_role
            || (a.neighbor == Neighbor::MeshBorder && b.neighbor == Neighbor::MeshBorder)
        {
            continue;
        }
        // The two adjacent chains already share their meeting vertex.
        let joint = b.vert_indices[0];
        if a.vert_indices
            .iter()
            .any(|&v| v != joint && b.vert_indices.contains(&v))
        {
            continue;
        }
        let drop = if confidence(a, points, basis) >= confidence(b, points, basis) {
            j
        } else {
            i
        };
        chains[drop].frame_role = FrameRole::Free;
    }
}

pub fn demote_isolated(chains: &mut [BoundaryChain]) {
    let n = chains.len();
    if n < 3 {
        return;
    }
    for i in 0..n {
        if chains[i].neighbor == Neighbor::MeshBorder
            && [(i + n - 1) % n, (i + 1) % n].iter().all(|&j| {
                chains[j].frame_role == FrameRole::Free
                    && !matches!(chains[j].neighbor, Neighbor::Patch(_))
            })
        {
            chains[i].frame_role = FrameRole::Free;
        }
    }
}
