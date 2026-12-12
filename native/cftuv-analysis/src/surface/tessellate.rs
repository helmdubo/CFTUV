//! The loop indices themselves are observable triangle provenance. Unlike the
//! UV solver's 2D chart, BMesh uses f32 predicates after a face-local projection.

use super::vector::{cross, dot, sub};

/// A section inserts isolated midpoints on the perimeter of an adjacent
/// panel. Clipping ears on that new polygon could pick a collinear triangle
/// or change the diagonal of a twisted quad. Split its original triangles
/// instead, keeping loop indices (and therefore physical edge provenance).
pub(super) fn subdivide(
    positions: &[[f32; 3]],
    cycle: &[i32],
    original_vertices: usize,
    out: &mut Vec<[usize; 3]>,
) -> Option<[f32; 3]> {
    let indices: Vec<_> = (0..cycle.len())
        .filter(|&i| (cycle[i] as usize) < original_vertices)
        .collect();
    if indices.len() < 3 {
        return None;
    }
    let original: Vec<_> = indices.iter().map(|&i| cycle[i]).collect();
    let normal = super::polygon_normal(positions, &original);
    if !normal.iter().all(|v| v.is_finite()) {
        return None;
    }
    fill(positions, &original, normal, out);
    for triangle in out.iter_mut() {
        *triangle = triangle.map(|i| indices[i]);
    }
    for (mid, &id) in cycle.iter().enumerate() {
        if (id as usize) < original_vertices {
            continue;
        }
        let a = (mid + cycle.len() - 1) % cycle.len();
        let b = (mid + 1) % cycle.len();
        let (t, k) = out.iter().enumerate().find_map(|(t, tri)| {
            (0..3)
                .find(|&k| tri[k] == a && tri[(k + 1) % 3] == b)
                .map(|k| (t, k))
        })?;
        let opposite = out[t][(k + 2) % 3];
        out[t] = [a, mid, opposite];
        out.push([mid, b, opposite]);
    }
    Some(normal)
}

pub(super) fn fill(
    positions: &[[f32; 3]],
    cycle: &[i32],
    normal: [f32; 3],
    out: &mut Vec<[usize; 3]>,
) {
    let point = |i: i32| positions[i as usize];
    match *cycle {
        [_, _, _] => out.push([0, 1, 2]),
        [a, b, c, d] => {
            let [a, b, c, d] = [a, b, c, d].map(point);
            let diagonal = sub(c, a);
            let first = cross(sub(b, a), diagonal);
            let second = cross(sub(d, a), diagonal);
            if dot(first, second) > 0.0 {
                out.extend([[0, 1, 3], [1, 2, 3]]);
            } else {
                out.extend([[0, 1, 2], [0, 2, 3]]);
            }
        }
        _ => {
            let [u, v] = basis(normal);
            let corners: Vec<_> = cycle
                .iter()
                .enumerate()
                .map(|(i, &id)| {
                    let p = point(id);
                    Corner {
                        xy: [dot(u, p), dot(v, p)],
                        prev: (i + cycle.len() - 1) % cycle.len(),
                        next: (i + 1) % cycle.len(),
                        turn: 0,
                    }
                })
                .collect();
            clip(corners, out);
        }
    }
}

fn basis(n: [f32; 3]) -> [[f32; 3]; 2] {
    let [x, y, z] = n;
    let squared = x * x + y * y;
    if squared > f32::EPSILON {
        let scale = 1.0 / squared.sqrt();
        let u = [y * scale, -x * scale, 0.0];
        [u, cross(n, u)]
    } else {
        [
            [1.0, 0.0, 0.0],
            [0.0, if z > 0.0 { 1.0 } else { -1.0 }, 0.0],
        ]
    }
}

#[derive(Clone, Copy)]
struct Corner {
    xy: [f32; 2],
    prev: usize,
    next: usize,
    turn: i8,
}

impl Corner {
    fn step(self, reverse: bool) -> usize {
        if reverse {
            self.prev
        } else {
            self.next
        }
    }
}

fn turn(ring: &[Corner], a: usize, b: usize, c: usize) -> i8 {
    let [[x, y], [u, v], [s, t]] = [a, b, c].map(|i| ring[i].xy);
    // BMesh measures both vectors from c. Re-basing this determinant
    // changes the ear order at nearly collinear corners in binary32.
    let area = (x - s) * (v - t) - (y - t) * (u - s);
    i8::from(area > 0.0) - i8::from(area < 0.0)
}

fn empty_ear(ring: &[Corner], b: usize) -> bool {
    let Corner {
        prev: a, next: c, ..
    } = ring[b];
    // A point outside the projected ear's box cannot block it, including
    // when all three half-plane tests round to zero.
    let bounds = [0, 1].map(|k| {
        let [x, y, z] = [a, b, c].map(|j| ring[j].xy[k]);
        (x.min(y).min(z), x.max(y).max(z))
    });
    let mut i = ring[c].next;
    while i != a {
        if ring[i].turn != 1
            && bounds
                .into_iter()
                .zip(ring[i].xy)
                .all(|((lo, hi), p)| lo <= p && p <= hi)
            && turn(ring, b, c, i) >= 0
            && turn(ring, c, a, i) >= 0
            && turn(ring, a, b, i) >= 0
        {
            return false;
        }
        i = ring[i].next;
    }
    true
}

fn find_ear(ring: &[Corner], start: usize, reverse: bool) -> usize {
    for wanted in [1, 0] {
        let mut i = start;
        loop {
            if ring[i].turn == wanted && empty_ear(ring, i) {
                return i;
            }
            i = ring[i].step(reverse);
            if i == start {
                break;
            }
        }
    }
    // BMesh still emits n - 2 triangles for a collapsed ring.
    let mut i = start;
    while ring[i].turn == -1 {
        i = ring[i].next;
        if i == start {
            break;
        }
    }
    i
}

fn clip(mut ring: Vec<Corner>, out: &mut Vec<[usize; 3]>) {
    let mut non_convex = 0;
    for i in 0..ring.len() {
        ring[i].turn = turn(&ring, ring[i].prev, i, ring[i].next);
        non_convex += usize::from(ring[i].turn != 1);
    }
    let mut head = 0;
    let mut start = 0;
    let mut reverse = false;
    for _ in 3..ring.len() {
        let i = if non_convex == 0 {
            start
        } else {
            find_ear(&ring, start, reverse)
        };
        let Corner { prev, next, .. } = ring[i];
        out.push([prev, i, next]);
        ring[prev].next = next;
        ring[next].prev = prev;
        if head == i {
            head = next;
        }
        non_convex -= usize::from(ring[i].turn != 1);
        for j in [prev, next] {
            if ring[j].turn != 1 {
                ring[j].turn = turn(&ring, ring[j].prev, j, ring[j].next);
                non_convex -= usize::from(ring[j].turn == 1);
            }
        }
        // Advance past the adjacent corner. Skip a non-convex start and
        // reverse the sweep in that case, preserving the host's ear order.
        start = if reverse {
            ring[prev].prev
        } else {
            ring[next].next
        };
        if ring[start].turn != 1 {
            start = ring[start].step(reverse);
            reverse = !reverse;
        }
    }
    out.push([head, ring[head].next, ring[head].prev]);
}
