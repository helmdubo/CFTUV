//! Exact operations on a common integer denominator. All predicates are homogeneous.
use super::*;
pub(super) type V3 = [IBig; 3];
pub(super) type P = [IBig; 2];
pub(super) type Edge = [usize; 2];
pub(super) type Tri = [usize; 3];

pub(super) fn sign(x: &IBig) -> i8 {
    match x.cmp(&IBig::ZERO) {
        std::cmp::Ordering::Less => -1,
        std::cmp::Ordering::Greater => 1,
        _ => 0,
    }
}

pub(super) fn floor(a: &IBig, b: &IBig) -> IBig {
    let q = a / b;
    if sign(a) * sign(b) < 0 && &q * b != *a {
        q - IBig::ONE
    } else {
        q
    }
}

pub(super) fn sub<const N: usize>(a: &[IBig; N], b: &[IBig; N]) -> [IBig; N] {
    std::array::from_fn(|i| &a[i] - &b[i])
}

pub(super) fn dot<const N: usize>(a: &[IBig; N], b: &[IBig; N]) -> IBig {
    a.iter().zip(b).fold(IBig::ZERO, |v, (x, y)| v + x * y)
}

pub(super) fn cross(a: &V3, b: &V3) -> V3 {
    std::array::from_fn(|i| &a[(i + 1) % 3] * &b[(i + 2) % 3] - &a[(i + 2) % 3] * &b[(i + 1) % 3])
}

pub(super) fn det(a: &P, b: &P) -> IBig {
    &a[0] * &b[1] - &a[1] * &b[0]
}

pub(super) fn orientation(points: &[P], [i, j, k]: Tri) -> i8 {
    sign(&det(
        &sub(&points[j], &points[i]),
        &sub(&points[k], &points[i]),
    ))
}

pub(super) fn area_sign(points: &[P], cycle: &[usize]) -> i8 {
    let sum = cycle.iter().enumerate().fold(IBig::ZERO, |s, (i, v)| {
        s + det(&points[*v], &points[cycle[(i + 1) % cycle.len()]])
    });
    sign(&sum)
}

pub(super) fn cycle(face: &FaceIn) -> Vec<usize> {
    face.vertices.iter().map(|v| *v as usize).collect()
}

/// First occurrence of each physical edge, sorted by (face id, corner ordinal).
pub(super) fn edges(faces: &[FaceIn], boundary_only: bool) -> Vec<Edge> {
    let mut counts = BTreeMap::<u32, usize>::new();
    for edge in faces.iter().flat_map(|f| &f.edges) {
        *counts.entry(*edge).or_default() += 1;
    }
    let mut result = Vec::new();
    for f in faces {
        for (i, e) in f.edges.iter().enumerate() {
            if counts.remove(e).is_some_and(|n| !boundary_only || n == 1) {
                result.push([
                    f.vertices[i] as usize,
                    f.vertices[(i + 1) % f.vertices.len()] as usize,
                ]);
            }
        }
    }
    result
}

pub(super) fn pairs(edges: &[Edge]) -> impl Iterator<Item = (Edge, Edge)> + '_ {
    edges.iter().copied().enumerate().flat_map(|(i, left)| {
        edges[i + 1..]
            .iter()
            .copied()
            .filter(move |[a, b]| !left.contains(a) && !left.contains(b))
            .map(move |right| (left, right))
    })
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Relation {
    Apart,
    Point,
    Overlap,
}

fn interval(a: &IBig, b: &IBig, c: &IBig, d: &IBig) -> Relation {
    let lo = a.min(b).max(c.min(d));
    let hi = a.max(b).min(c.max(d));
    if lo > hi {
        Relation::Apart
    } else if lo == hi {
        Relation::Point
    } else {
        Relation::Overlap
    }
}

pub(super) fn relation(points: &[P], [a, b]: Edge, [c, d]: Edge) -> Relation {
    let first = orientation(points, [a, b, c]);
    let second = orientation(points, [a, b, d]);
    let third = orientation(points, [c, d, a]);
    let fourth = orientation(points, [c, d, b]);
    if first == 0 && second == 0 && third == 0 && fourth == 0 {
        let i = usize::from(points[a][0] == points[b][0]);
        return interval(&points[a][i], &points[b][i], &points[c][i], &points[d][i]);
    }
    if first * second <= 0 && third * fourth <= 0 {
        Relation::Point
    } else {
        Relation::Apart
    }
}

pub(super) fn relation_3d(points: &[V3], [a, b]: Edge, [c, d]: Edge) -> Relation {
    let r = sub(&points[b], &points[a]);
    let s = sub(&points[d], &points[c]);
    let n = cross(&r, &s);
    let off = sub(&points[c], &points[a]);
    let Some(i) = n.iter().position(|x| sign(x) != 0) else {
        if cross(&off, &r).iter().any(|x| sign(x) != 0) {
            return Relation::Apart;
        }
        let Some(i) = r.iter().position(|x| sign(x) != 0) else {
            return if points[a] == points[c] || points[a] == points[d] {
                Relation::Point
            } else {
                Relation::Apart
            };
        };
        return interval(&points[a][i], &points[b][i], &points[c][i], &points[d][i]);
    };
    if sign(&dot(&off, &n)) != 0 {
        return Relation::Apart;
    }
    let inside = |v: &IBig| {
        if sign(&n[i]) > 0 {
            sign(v) >= 0 && *v <= n[i]
        } else {
            sign(v) <= 0 && *v >= n[i]
        }
    };
    if inside(&cross(&off, &s)[i]) && inside(&cross(&off, &r)[i]) {
        Relation::Point
    } else {
        Relation::Apart
    }
}
