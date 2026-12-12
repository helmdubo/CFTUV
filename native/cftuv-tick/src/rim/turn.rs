//! Collapse only an exposed two-triangle turn at a supplied junction corner.
//! Match on the input mesh, before the ordinary rim pass changes any indices.
use super::{compact, ordinary, validate, CommitData, Mesh, Reduction, Report};
use std::collections::{HashMap, HashSet};

pub(super) struct Pair {
    pub discard: usize,
    pub node: usize,
    pub clip: usize,
    pub corner: usize,
}

fn edge(a: usize, b: usize) -> [usize; 2] {
    [a.min(b), a.max(b)]
}

fn normal(a: [f64; 3], b: [f64; 3], c: [f64; 3]) -> [f64; 3] {
    std::array::from_fn(|i| {
        let (j, k) = ((i + 1) % 3, (i + 2) % 3);
        (b[j] - a[j]) * (c[k] - a[k]) - (b[k] - a[k]) * (c[j] - a[j])
    })
}

fn aligned(a: [f64; 3], b: [f64; 3]) -> bool {
    let dot = (0..3).map(|i| a[i] * b[i]).sum::<f64>();
    dot.is_finite() && dot > 0.
}

#[derive(Clone, Copy)]
struct Wing {
    face: usize,
    start: usize,
}

fn candidates(m: &Mesh, anchors: &HashSet<(i64, usize)>, report: &Report) -> Vec<Pair> {
    if anchors.is_empty() {
        return vec![];
    }
    let mut wings: HashMap<_, Vec<Wing>> = HashMap::new();
    let mut uses = vec![0usize; m.v.len()];
    let mut edges = HashSet::new();
    for (i, f) in m.f.iter().enumerate() {
        for (k, &v) in f.iter().enumerate() {
            uses[v] += 1;
            edges.insert(edge(v, f[(k + 1) % f.len()]));
            let key = (m.domains[i], v);
            if f.len() == 3 && anchors.contains(&key) {
                wings
                    .entry(key)
                    .or_default()
                    .push(Wing { face: i, start: k });
            }
        }
    }
    let mut blocked: HashSet<_> = m.seams.iter().flatten().copied().collect();
    blocked.extend(anchors.iter().map(|&(_, v)| v));
    for &[a, b] in &m.seams {
        edges.insert(edge(a, b));
    }
    let replacements: HashMap<_, _> = report
        .accepted
        .iter()
        .filter_map(|r| r.ids)
        .map(|id| (id.global_node, id.global_clip))
        .collect();
    // Account for both replacements when the ordinary pass changes two
    // corners of one quad. A new turn cannot share its new boundary chord.
    for id in report.accepted.iter().filter_map(|r| r.ids) {
        blocked.extend(m.f[id.global_triangle].iter().copied());
        let quad = &m.f[id.global_quad];
        let mapped = |v: &usize| *replacements.get(v).unwrap_or(v);
        for (p, q) in quad.iter().zip(quad.iter().cycle().skip(1)) {
            edges.insert(edge(mapped(p), mapped(q)));
        }
    }

    let mut found = Vec::new();
    let mut counts = HashMap::new();
    for ((_, a), group) in wings {
        let &[mut x, mut y] = group.as_slice() else {
            continue;
        };
        let vertex = |w: Wing, k: usize| m.f[w.face][(w.start + k) % 3];
        let uv = |w: Wing, k: usize| m.uv[w.face][(w.start + k) % 3];
        // Keep [a,node,r], drop [a,l,node], use l's actual loop in place of node.
        if vertex(x, 1) != vertex(y, 2) {
            std::mem::swap(&mut x, &mut y);
        }
        let (node, l, r) = (vertex(x, 1), vertex(y, 1), vertex(x, 2));
        if vertex(y, 2) != node
            || l == r
            || uses[node] != 2
            || blocked.contains(&node)
            || edges.contains(&edge(l, r))
            || m.owners[x.face] != m.owners[y.face]
            || uv(x, 0) != uv(y, 0)
            || uv(x, 1) != uv(y, 2)
            || [uv(x, 0)[1], uv(x, 1)[1], uv(x, 2)[1], uv(y, 1)[1]] != [0., 1., 1., 1.]
        {
            continue;
        }
        // On a constant-V rim, strict U order proves both original triangles
        // and the replacement have the same nonzero signed UV area.
        let (u, v, w) = (uv(y, 1)[0], uv(x, 1)[0], uv(x, 2)[0]);
        if !((u < v && v < w) || (w < v && v < u)) {
            continue;
        }
        let n = |p: usize, q: usize| normal(m.v[a], m.v[p], m.v[q]);
        let (before, after, result) = (n(l, node), n(node, r), n(l, r));
        if !aligned(before, after) || !aligned(before, result) || !aligned(after, result) {
            continue;
        }
        let chord = edge(l, r);
        *counts.entry(chord).or_insert(0usize) += 1;
        found.push((
            chord,
            Pair {
                discard: y.face,
                node,
                clip: l,
                corner: (y.start + 1) % 3,
            },
        ));
    }
    found
        .into_iter()
        .filter_map(|(chord, pair)| (counts[&chord] == 1).then_some(pair))
        .collect()
}

pub fn reduce_turns(
    mesh: Mesh,
    records: &[(i64, &CommitData)],
    limit: Option<[f64; 2]>,
    anchors: &HashSet<(i64, usize)>,
) -> Result<Reduction, String> {
    validate(&mesh, limit.unwrap_or_default())?;
    let (report, kept) = match limit {
        Some(l) => ordinary(&mesh, records, l)?,
        None => Default::default(),
    };
    let pairs = candidates(&mesh, anchors, &report);
    compact(mesh, report, pairs, kept)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn mesh() -> Mesh {
        Mesh {
            w: 1.,
            v: vec![[0., 0., 0.], [0., 1.2, 0.], [1., 1., 0.], [-1., 1., 0.]],
            f: vec![vec![0, 1, 2], vec![0, 3, 1]],
            uv: vec![
                vec![[0., 0.], [0., 1.], [1., 1.]],
                vec![[0., 0.], [-1., 1.], [0., 1.]],
            ],
            domains: vec![5, 5],
            owners: vec![7, 7],
            seams: vec![],
        }
    }

    #[test]
    fn exact_loop_sources_on_lean_and_optional_rim_paths() {
        for limit in [None, Some([0., 0.])] {
            let out = reduce_turns(mesh(), &[], limit, &HashSet::from([(5, 0)])).unwrap();
            assert_eq!((out.removed, out.turns), (1, 1));
            assert_eq!(out.vertex_map, [0, 2, 3]);
            assert_eq!(out.loop_map, [0, 4, 2]);
            assert_eq!(out.mesh.f, [vec![0, 2, 1]]);
            assert_eq!(out.mesh.uv[0], [[0., 0.], [-1., 1.], [1., 1.]]);
        }
    }

    fn unchanged(m: Mesh) {
        let out = reduce_turns(m, &[], None, &HashSet::from([(5, 0)])).unwrap();
        assert_eq!((out.removed, out.turns), (0, 0));
        assert!(out.loop_map.is_empty() && out.vertex_map.is_empty());
    }

    #[test]
    fn only_explicit_matching_unbroken_turns() {
        for anchors in [
            HashSet::new(),
            HashSet::from([(6, 0)]),
            HashSet::from([(5, 1)]),
        ] {
            assert_eq!(reduce_turns(mesh(), &[], None, &anchors).unwrap().turns, 0);
        }
        let cases: &[fn(&mut Mesh)] = &[
            |m| m.seams.push([0, 1]),
            |m| m.seams.push([1, 2]),
            |m| m.owners[0] += 1,
            |m| m.domains[0] += 1,
            |m| m.uv[0][1][0] = 0.1,
            |m| m.uv[1][0][0] = 0.1,
            |m| m.uv[1][1][0] = 1.,
            |m| m.uv[0][2][1] = 0.5,
            |m| m.f[1].swap(1, 2),
            |m| m.v[3] = [0.5, 1., 0.],
            |m| m.v[3] = [-1., -1., 0.],
        ];
        for change in cases {
            let mut m = mesh();
            change(&mut m);
            unchanged(m);
        }
    }

    #[test]
    fn wider_fan_or_filled_chord_stays_intact() {
        for face in [[1, 2, 4], [0, 2, 4], [2, 3, 4]] {
            let mut m = mesh();
            m.v.push([0., 2., 0.]);
            m.f.push(face.to_vec());
            m.uv.push(m.uv[0].clone());
            m.domains.push(5);
            m.owners.push(7);
            unchanged(m);
        }
    }
}
