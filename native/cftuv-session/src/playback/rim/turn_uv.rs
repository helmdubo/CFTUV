//! A junction connects the two strips in space. Only one contact continues
//! the texture. This is a display operation, independent of the kernel owners.
use super::{Anchors, Mesh};
use std::collections::{HashMap, HashSet};
use std::ops::Range;

pub(super) type Uses = HashMap<[usize; 2], Vec<(usize, usize)>>;

pub(super) struct Join {
    apex: usize,
    fixed: usize,
    free: usize,
    // The corresponding loop on each strip if its end can be squared.
    square: [Option<usize>; 2],
    height: f64,
    along: f64,
    detached: Vec<Range<usize>>,
    shift: f64,
}

fn key(a: usize, b: usize) -> [usize; 2] {
    [a.min(b), a.max(b)]
}
fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    (0..3).map(|i| a[i] * b[i]).sum()
}

// Move an entire connected UV island, never just one quad. A second path
// back to the junction means this is not an isolated end of a strip.
pub(super) fn island(
    m: &Mesh,
    edges: &Uses,
    cuts: &HashSet<[usize; 2]>,
    start: usize,
    turn: usize,
) -> Option<Vec<usize>> {
    let mut faces = vec![start];
    let mut seen = HashSet::from([start]);
    let mut pos = 0;
    while pos < faces.len() {
        let f = faces[pos];
        pos += 1;
        let ring = &m.f[f];
        for (i, &a) in ring.iter().enumerate() {
            let b = ring[(i + 1) % ring.len()];
            let edge = key(a, b);
            let &[x, y] = edges[&edge].as_slice() else {
                continue;
            };
            let (g, j) = if x.0 == f { y } else { x };
            if cuts.contains(&edge)
                || m.domains[g] != m.domains[f]
                || m.owners[g] != m.owners[f]
                || seen.contains(&g)
            {
                continue;
            }
            let next = (j + 1) % m.f[g].len();
            if m.f[g][j] != b
                || m.uv[g][j] != m.uv[f][(i + 1) % ring.len()]
                || m.uv[g][next] != m.uv[f][i]
            {
                continue;
            }
            if g == turn {
                return None;
            }
            seen.insert(g);
            faces.push(g);
        }
    }
    Some(faces)
}

pub(super) fn plan(m: &mut Mesh, back: &[usize], anchors: &Anchors) -> Vec<Join> {
    if anchors.is_empty() {
        return vec![];
    }
    let mut starts = Vec::with_capacity(m.f.len());
    let mut cursor = 0;
    let mut edges = Uses::with_capacity(m.f.len() * 2);
    let mut uses = vec![0usize; m.v.len()];
    for (face, ring) in m.f.iter().enumerate() {
        starts.push(cursor);
        cursor += ring.len();
        for (i, &v) in ring.iter().enumerate() {
            uses[v] += 1;
            edges
                .entry(key(v, ring[(i + 1) % ring.len()]))
                .or_default()
                .push((face, i));
        }
    }
    let mut cuts: HashSet<_> = m.seams.iter().map(|&[a, b]| key(a, b)).collect();
    let mut joins = Vec::new();
    for (f, ring) in m.f.iter().enumerate() {
        if ring.len() != 3 {
            continue;
        }
        let uv = &m.uv[f];
        let Some(i) = uv.iter().position(|p| p[1] == 0.) else {
            continue;
        };
        let a = ring[i];
        let Some(&direction) = anchors.get(&(m.domains[f], back.get(a).copied().unwrap_or(a)))
        else {
            continue;
        };
        let (mut l, mut r) = ((i + 1) % 3, (i + 2) % 3);
        if uv[l][1] != 1. || uv[r][1] != 1. || edges[&key(ring[l], ring[r])].len() != 1 {
            continue;
        }
        let delta = |k: usize| std::array::from_fn(|j| m.v[ring[k]][j] - m.v[a][j]);
        if dot(delta(l), direction) < dot(delta(r), direction) {
            std::mem::swap(&mut l, &mut r);
        }
        // Require two intact UV contacts with actual strips. In particular an
        // uncollapsed density fan (triangle next to triangle) is not a turn.
        let contact = |k: usize| -> Option<(usize, Option<usize>)> {
            let edge = key(a, ring[k]);
            let &[x, y] = edges[&edge].as_slice() else {
                return None;
            };
            let (g, s) = if x.0 == f { y } else { x };
            let other = &m.f[g];
            if other.len() < 4
                || cuts.contains(&edge)
                || m.domains[g] != m.domains[f]
                || m.owners[g] != m.owners[f]
            {
                return None;
            }
            let t = (s + 1) % other.len();
            let (base, end) = if other[s] == a { (s, t) } else { (t, s) };
            let w = &m.uv[g];
            if uv[i] != w[base] || uv[k] != w[end] {
                return None;
            }
            // Move only a terminal rim point shared by this quad and turn.
            // Its new U must preserve the orientation of both rails.
            let square = other.len() == 4
                && uses[ring[k]] == 2
                && w[(base + 2) % 4][1] == 1.
                && w[(end + 2) % 4][1] == 0.
                && (w[(base + 2) % 4][0] - uv[i][0]) * (w[(base + 2) % 4][0] - uv[k][0]) > 0.;
            Some((g, square.then_some(starts[g] + end)))
        };
        let (Some((_, left)), Some((arm, right))) = (contact(l), contact(r)) else {
            continue;
        };
        // In the basis of the retained contact, project the third vertex by
        // its distances in 3D. Keep V inside the trim and off the V=0 rail.
        let (p, q) = (delta(l), delta(r));
        let d = dot(p, p);
        let along = dot(p, q) / d;
        let h2 = dot(q, q) / d - along * along;
        if !h2.is_finite() || h2 <= 0. || uv[l][0] == uv[r][0] {
            continue;
        }
        let height = h2.sqrt().copysign(uv[r][0] - uv[l][0]);
        let along = if along > 1.0e-6 && along < 1. {
            along
        } else {
            1.
        };
        let seam = key(a, ring[r]);
        cuts.insert(seam);
        let Some(faces) = island(m, &edges, &cuts, arm, f) else {
            cuts.remove(&seam);
            continue;
        };
        // Reserve whole U periods beyond the tip. This leaves the UV pattern
        // in phase and separates both endpoints, including on a right angle.
        let sign = height.signum();
        let u = uv[i][0];
        let offset = if left.is_some() {
            0.
        } else {
            (uv[l][0] - u) * sign
        };
        let end = 0_f64.max(offset).max(offset * along + height.abs());
        let start_u = faces
            .iter()
            .flat_map(|&g| &m.uv[g])
            .map(|p| (p[0] - u) * sign)
            .fold(0_f64, f64::min);
        let shift = sign * ((end - start_u).floor() + 1.);
        let detached = faces
            .iter()
            .map(|&g| starts[g]..starts[g] + m.f[g].len())
            .collect();
        let start = starts[f];
        joins.push(Join {
            apex: start + i,
            fixed: start + l,
            free: start + r,
            square: [left, right],
            height,
            along,
            shift,
            detached,
        });
        m.seams.push(seam);
    }
    if !joins.is_empty() {
        m.seams.sort_unstable();
    }
    joins
}

// Evaluate from the current apex U on every move. No per-frame topology scan.
pub(super) fn apply<T: Copy + Into<f64> + From<f32>>(joins: &[Join], uv: &mut [[T; 2]]) {
    for j in joins {
        let u = uv[j.apex][0];
        for &k in j.square.iter().flatten() {
            uv[k][0] = u;
        }
        if j.square[0].is_some() {
            uv[j.fixed][0] = u;
        }
        let base = u.into();
        let free = base + (uv[j.fixed][0].into() - base) * j.along + j.height;
        uv[j.free] = [(free as f32).into(), (j.along as f32).into()];
    }
    for j in joins {
        for range in &j.detached {
            for p in &mut uv[range.clone()] {
                p[0] = ((p[0].into() + j.shift) as f32).into();
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::frame_model::PreviewFrame;
    use crate::playback::rim::Gather;

    fn fixture() -> Mesh {
        Mesh {
            w: 1.,
            v: vec![
                [0., 0., 0.],
                [1., 0., 0.],
                [0.6, 0.8, 0.],
                [0., -3., 0.],
                [1., -3., 0.],
                [-3., 0., 0.],
                [-3., 1., 0.],
            ],
            f: vec![vec![0, 1, 2], vec![1, 0, 3, 4], vec![0, 2, 6, 5]],
            uv: vec![
                vec![[3., 0.], [2.5, 1.], [3.5, 1.]],
                vec![[2.5, 1.], [3., 0.], [0., 0.], [0., 1.]],
                vec![[3., 0.], [3.5, 1.], [6., 1.], [6., 0.]],
            ],
            seams: vec![[0, 3]],
            domains: vec![1; 3],
            owners: vec![2; 3],
        }
    }

    #[test]
    fn keep_one_contact_on_direct_and_remapped_triangles_and_live_motion() {
        for back in [vec![], vec![7, 9, 4, 6, 8, 1, 0]] {
            let mut m = fixture();
            let id = back.first().copied().unwrap_or(0);
            let joins = plan(&mut m, &back, &Anchors::from([((1, id), [1., -1., 0.])]));
            assert_eq!(m.seams, [[0, 2], [0, 3]]);
            let mut uv: Vec<_> = m.uv.into_iter().flatten().collect();
            let mut frame = PreviewFrame {
                positions: m.v.as_flattened().iter().map(|&x| x as f32).collect(),
                uvs: uv
                    .iter()
                    .flat_map(|p| [p[0] as f32 + 2., p[1] as f32])
                    .collect(),
                ..Default::default()
            };
            apply(&joins, &mut uv);
            assert_eq!(uv[1], uv[3]);
            assert_eq!(uv[0], uv[4]);
            assert_eq!(uv[8], [4., 1.]);
            assert_eq!(uv[2].map(|x| x as f32), [3.8, 0.6]);
            let gather = Gather {
                vertices: (0..7).collect(),
                corners: (0..11).collect(),
                joins,
                sections: vec![],
            };
            gather.preview(&mut frame).unwrap();
            let (uv, _) = frame.uvs.as_chunks::<2>();
            assert_eq!(uv[1], uv[3]);
            assert_eq!(uv[0], uv[4]);
            assert_eq!(uv[2], [5.8, 0.6]);
            assert_eq!(uv[8], [6., 1.]);
        }
    }

    #[test]
    fn respect_existing_boundaries_and_unrelated_faces() {
        let anchors = Anchors::from([((1, 0), [-1., 1., 0.])]);
        let mut m = fixture();
        assert_eq!(plan(&mut m, &[], &anchors).len(), 1);
        assert_eq!(m.seams, [[0, 1], [0, 3]]);
        assert!(plan(&mut m, &[], &anchors).is_empty());
        for change in [
            (|m: &mut Mesh| m.domains[1] = 0) as fn(&mut Mesh),
            |m| m.owners[1] = 0,
            |m| m.uv[2][1][0] += 0.125,
            |m| m.seams.push([0, 2]),
            |m| m.f[2].truncate(3),
        ] {
            let mut m = fixture();
            change(&mut m);
            let before = m.seams.clone();
            assert!(plan(&mut m, &[], &anchors).is_empty());
            assert_eq!(m.seams, before);
        }
    }
}
