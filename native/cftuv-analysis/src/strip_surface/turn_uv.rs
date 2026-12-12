//! Direct triangular junctions inherit the longer adjacent strip's UV.
use crate::surface::PatchSurface;
use std::collections::{HashMap, HashSet};

type Point = [f64; 3];

fn length(p: Point) -> f64 {
    p.iter().map(|v| v * v).sum::<f64>().sqrt()
}

fn unit(from: Point, to: Point) -> Point {
    let d = std::array::from_fn(|i| to[i] - from[i]);
    let n = length(d);
    if n > 0. {
        d.map(|x| x / n)
    } else {
        [0.; 3]
    }
}

pub fn preferences(
    surface: &PatchSurface,
    opened: &[usize],
    active: &[i64],
    sizes: &[i32],
) -> HashMap<i64, HashMap<usize, [f64; 3]>> {
    let mut result = HashMap::<i64, HashMap<usize, Point>>::new();
    if opened.is_empty() {
        return result;
    }
    let contacts: HashSet<_> = opened.iter().copied().collect();
    let rails: HashSet<_> = active.iter().copied().collect();
    let points: HashMap<_, _> = surface
        .vertices
        .iter()
        .map(|v| (v.vertex_id, v.position))
        .collect();
    let faces: HashMap<_, _> = surface.faces.iter().map(|f| (f.face_id, f)).collect();
    let edges: HashMap<_, _> = surface.edges.iter().map(|e| (e.edge_id, e)).collect();
    let center = |id: usize| -> Point {
        let [a, b] = edges[&id].vertex_ids.map(|v| points[&v]);
        std::array::from_fn(|i| (a[i] + b[i]) * 0.5)
    };
    // A transverse virtual section changes patch, not strip. Cross it only
    // when the next quad still follows an active longitudinal rail.
    let span = |mut face: usize, mut entry: usize| {
        let mut seen = HashSet::new();
        let mut distance = 0.;
        while let [a, b] = edges[&entry].source_face_ids.as_slice() {
            face = if *a == face { *b } else { *a };
            let f = faces[&face];
            if f.edge_cycle.len() != 4 || !seen.insert(face) {
                break;
            }
            let Some(k) = f.edge_cycle.iter().position(|&e| e == entry) else {
                break;
            };
            let exit = f.edge_cycle[(k + 2) % 4];
            if ![1, 3]
                .iter()
                .any(|i| rails.contains(&(f.edge_cycle[(k + i) % 4] as i64)))
            {
                break;
            }
            let (p, q) = (center(entry), center(exit));
            distance += length(std::array::from_fn(|i| q[i] - p[i]));
            if contacts.contains(&exit) || rails.contains(&(exit as i64)) {
                break;
            }
            entry = exit;
        }
        distance
    };
    let mut lengths = HashMap::new();
    for f in &surface.faces {
        if f.vertex_cycle.len() != 3 || sizes.get(f.face_id) != Some(&3) {
            continue;
        }
        for (i, &v) in f.vertex_cycle.iter().enumerate() {
            let pair = [f.edge_cycle[i], f.edge_cycle[(i + 2) % 3]];
            if !pair.iter().all(|e| contacts.contains(e)) {
                continue;
            }
            let [a, b] = pair.map(|e| *lengths.entry(e).or_insert_with(|| span(f.face_id, e)));
            let [u, w] = [1, 2].map(|k| unit(points[&v], points[&f.vertex_cycle[(i + k) % 3]]));
            let first = a > b || (a == b && pair[0] < pair[1]);
            let dir = std::array::from_fn(|j| if first { u[j] - w[j] } else { w[j] - u[j] });
            result.entry(f.patch_id as i64).or_default().insert(v, dir);
        }
    }
    result
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{strip_surface::StripSurface, SourceBuffers};

    // The x contact (ID 0) has a strip of length 2, the y contact (ID 2)
    // has a strip of length 3, bisected into two separate virtual patches.
    fn fixture() -> SourceBuffers<'static> {
        SourceBuffers {
            positions: &[
                0., 0., 0., 1., 0., 0., 0., 1., 0., 0., -2., 0., 1., -2., 0., -3., 1., 0., -3., 0.,
                0.,
            ],
            edge_vertices: &[0, 1, 1, 2, 2, 0, 0, 3, 3, 4, 4, 1, 2, 5, 5, 6, 6, 0],
            edge_seams: &[0; 9],
            loop_vertices: &[0, 1, 2, 1, 0, 3, 4, 0, 2, 5, 6],
            face_starts: &[0, 3, 7],
            face_sizes: &[3, 4, 4],
        }
    }

    #[test]
    fn follows_both_halves_but_not_an_inactive_quad() {
        let base = fixture();
        let s = StripSurface::new(base, &[3, 5, 6, 8], &[0, 2], &[(2, 6, 8)]).unwrap();
        let active = s.active_edges(&[3, 5, 6, 8]);
        let b = s.analyze("test", &active, |_| unreachable!()).unwrap();
        let p = &b.patch_surface;
        let id = p.faces[0].patch_id as i64;
        let dir = |rails: &[i64]| preferences(p, &[0, 2], rails, base.face_sizes)[&id][&0];
        assert_eq!(dir(&active), [-1., 1., 0.]);
        assert_eq!(dir(&[3, 5]), [1., -1., 0.]);
        assert!(preferences(p, &[2], &active, base.face_sizes).is_empty());
    }

    #[test]
    fn equal_lengths_choose_lower_contact_id_in_either_winding() {
        let base = fixture();
        let mut positions = base.positions.to_vec();
        positions[15] = -2.;
        positions[18] = -2.;
        let mut p = crate::analyze(
            SourceBuffers {
                positions: &positions,
                ..base
            },
            "test",
            None,
        )
        .unwrap()
        .patch_surface;
        for _ in 0..2 {
            let prefs = preferences(&p, &[2, 0], &[3, 5, 6, 8], base.face_sizes);
            assert_eq!(prefs[&(p.faces[0].patch_id as i64)][&0], [1., -1., 0.]);
            p.faces[0].vertex_cycle.swap(1, 2);
            p.faces[0].edge_cycle.reverse();
        }
    }
}
