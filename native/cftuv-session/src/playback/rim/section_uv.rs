//! Continue the strip station across a virtual transverse chart cut.
//! The physical rails, their two wings and the real junction seams stay distinct.
use super::{
    turn_uv::{island, Uses},
    Anchors, Mesh,
};
use std::collections::{BTreeMap, HashSet};
use std::ops::Range;

type Edge = [usize; 2];

pub(super) struct Arm {
    base: usize,
    ranges: Vec<Range<usize>>,
    tip: Vec<usize>,
}

fn key(a: usize, b: usize) -> Edge {
    [a.min(b), a.max(b)]
}

// When the two fronts reach the middle of the bevel, a junction may be
// clipped into several faces instead of a single triangle. Keep that UV fan
// with the preferred contact just as for the small triangular turn.
fn fan_cuts(
    m: &Mesh,
    back: &[usize],
    stations: &HashSet<usize>,
    anchors: &Anchors,
    edges: &Uses,
    cuts: &mut HashSet<Edge>,
) -> Vec<(Vec<Edge>, [usize; 2])> {
    let old = |v: usize| back.get(v).copied().unwrap_or(v);
    let mut ends = BTreeMap::<(i64, usize), Vec<(usize, usize, usize)>>::new();
    for (f, ring) in m.f.iter().enumerate() {
        let uv = &m.uv[f];
        for (i, &v) in ring.iter().enumerate() {
            if uv[i][1] != 0. || !anchors.contains_key(&(m.domains[f], old(v))) {
                continue;
            }
            let mut a = (i + 1) % ring.len();
            let mut b = (i + ring.len() - 1) % ring.len();
            if uv[a][1] != 0. {
                std::mem::swap(&mut a, &mut b);
            }
            if uv[a][1] == 0. && uv[b][1] > 0. {
                ends.entry((m.domains[f], v))
                    .or_default()
                    .push((f, ring[a], ring[b]));
            }
        }
    }
    let mut added = vec![];
    for ((patch, v), pair) in ends {
        let &[first, second] = pair.as_slice() else {
            continue;
        };
        // Either rail can meet a longer strip. A local wing swap must not
        // carry the vertical strip's atlas transform around that junction.
        if ![first.1, second.1]
            .iter()
            .any(|&w| stations.contains(&old(w)))
            || first.1 == second.1
            || first.2 == second.2
            || m.owners[first.0] != m.owners[second.0]
        {
            continue;
        }
        let direction = anchors[&(patch, old(v))];
        let score = |w: usize| {
            (0..3)
                .map(|k| (m.v[w][k] - m.v[v][k]) * direction[k])
                .sum::<f64>()
        };
        let ((keep, _, _), (loose, _, tip)) = if score(first.2) > score(second.2) {
            (first, second)
        } else {
            (second, first)
        };
        if island(m, edges, cuts, loose, keep).is_some() {
            continue;
        }
        // A clipped contact can be split across multiple fan faces.
        // Only cut the contiguous contact, never the rail or a free rim.
        let ring = &m.f[loose];
        let n = ring.len();
        let mut i = ring.iter().position(|&w| w == v).unwrap();
        let step = if ring[(i + 1) % n] == tip { 1 } else { n - 1 };
        let mut path = vec![];
        for _ in 1..n {
            let j = (i + step) % n;
            let edge = key(ring[i], ring[j]);
            if m.uv[loose][j][1] == 0. || edges[&edge].len() != 2 || !cuts.insert(edge) {
                break;
            }
            path.push(edge);
            if island(m, edges, cuts, loose, keep).is_some() {
                added.push((std::mem::take(&mut path), [loose, keep]));
                break;
            }
            i = j;
        }
        for edge in path {
            cuts.remove(&edge);
        }
    }
    added
}

pub(super) fn plan(
    m: &mut Mesh,
    back: &[usize],
    stations: &HashSet<usize>,
    anchors: &Anchors,
) -> Vec<Arm> {
    if stations.is_empty() {
        return vec![];
    }
    let mut starts = vec![0];
    let mut edges = Uses::new();
    let mut at = BTreeMap::<usize, Vec<(usize, usize)>>::new();
    for (f, ring) in m.f.iter().enumerate() {
        starts.push(starts[f] + ring.len());
        for (i, &v) in ring.iter().enumerate() {
            edges
                .entry(key(v, ring[(i + 1) % ring.len()]))
                .or_default()
                .push((f, i));
            if stations.contains(back.get(v).unwrap_or(&v)) {
                at.entry(v).or_default().push((f, i));
            }
        }
    }
    let mut cuts: HashSet<_> = m.seams.iter().map(|&[a, b]| key(a, b)).collect();
    let added = fan_cuts(m, back, stations, anchors, &edges, &mut cuts);
    let mut removed = HashSet::new();
    let mut result = Vec::new();
    'station: for (&mid, uses) in &at {
        // Two rail intervals with two opposite halfedges each. A border,
        // missing wing or split fan is not an ordinary strip section.
        if !(3..=4).contains(&uses.len()) {
            continue;
        }
        let mut sides = BTreeMap::<usize, Vec<(usize, usize, f64)>>::new();
        let mut rails = BTreeMap::new();
        for &(f, i) in uses {
            let ring = &m.f[f];
            let uv = &m.uv[f];
            let mut a = (i + 1) % ring.len();
            let mut b = (i + ring.len() - 1) % ring.len();
            if uv[a][1] != 0. {
                std::mem::swap(&mut a, &mut b);
            }
            if uses.len() == 3
                && uv[i][1] == 0.
                && uv[a][1] == 0.
                && uv[b][1] == 0.
                && [a, b].iter().all(|&j| edges[&key(mid, ring[j])].len() == 2)
            {
                *rails.entry(ring[a]).or_insert(0) += 1;
                *rails.entry(ring[b]).or_insert(0) += 1;
                continue;
            }
            if uv[i][1] != 0.
                || uv[a][1] != 0.
                || uv[b][1] <= 0.
                || edges[&key(mid, ring[a])].len() != 2
            {
                continue 'station;
            }
            *rails.entry(ring[a]).or_insert(0) += 1;
            sides
                .entry(ring[b])
                .or_default()
                .push((f, i, uv[a][0] - uv[i][0]));
        }
        if rails.len() != 2
            || rails.values().any(|&n| n != 2)
            || sides.len() + 2 != uses.len()
            || sides.values().any(|v| v.len() != 2)
        {
            continue;
        }
        for (tip, pair) in sides {
            let edge = key(mid, tip);
            if !cuts.contains(&edge) || edges[&edge].len() != 2 || pair[0].2 * pair[1].2 >= 0. {
                continue;
            }
            let arm = |(f, i, _): (usize, usize, f64)| {
                let other = if pair[0].0 == f { pair[1].0 } else { pair[0].0 };
                let faces = island(m, &edges, &cuts, f, other)?;
                let mut ends = Vec::new();
                let mut ranges = Vec::new();
                for g in faces {
                    for (j, &v) in m.f[g].iter().enumerate() {
                        if v != mid && at.contains_key(&v) && m.uv[g][j][1] == 0. {
                            return None;
                        }
                        if v == tip {
                            ends.push(starts[g] + j);
                        }
                    }
                    ranges.push(starts[g]..starts[g + 1]);
                }
                Some(Arm {
                    base: starts[f] + i,
                    ranges,
                    tip: ends,
                })
            };
            if let (Some(a), Some(b)) = (arm(pair[0]), arm(pair[1])) {
                removed.insert(edge);
                result.extend([a, b]);
            }
        }
    }
    m.seams.retain(|&[a, b]| !removed.contains(&key(a, b)));
    let shifted: HashSet<_> = result
        .iter()
        .flat_map(|arm| arm.ranges.iter().map(|r| r.start))
        .collect();
    for (path, contacts) in added {
        if contacts.iter().any(|&f| shifted.contains(&starts[f])) {
            m.seams.extend(path);
        }
    }
    m.seams.sort_unstable();
    result
}

// Precomputed loop ranges are shared by exact frames and pointer previews.
// Translate each half as a unit. Both ends of the interface must coincide,
// including a clipped rim whose V can differ between the two charts.
pub(super) fn apply<T: Copy + Into<f64> + From<f32>>(arms: &[Arm], uv: &mut [[T; 2]]) {
    for pair in arms.chunks_exact(2) {
        for arm in pair {
            let base = uv[arm.base][0].into();
            for range in &arm.ranges {
                for val in &mut uv[range.clone()] {
                    val[0] = ((val[0].into() - base) as f32).into();
                }
            }
        }
        let [a, b] = [0, 1].map(|i| uv[pair[i].tip[0]]);
        let common = std::array::from_fn(|k| ((a[k].into() + b[k].into()) * 0.5) as f32);
        for arm in pair {
            for &i in &arm.tip {
                uv[i] = common.map(T::from);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn wide_turn_cuts_the_whole_contact_and_keeps_the_preferred_strip() {
        // The clipped fan is faces 2 and 3. Both touch strip 1.
        let f = vec![
            vec![0, 1, 2],
            vec![0, 3, 4, 5],
            vec![0, 2, 3],
            vec![2, 4, 3],
        ];
        let uv = [[1., 0.], [0., 0.], [0., 1.], [1., 1.], [2., 1.], [3., 0.]];
        let m = Mesh {
            w: 1.,
            v: vec![
                [0., 0., 0.],
                [0., 1., 0.],
                [1., 0., 0.],
                [1., 1., 0.],
                [1., 2., 0.],
                [2., 2., 0.],
            ],
            uv: f
                .iter()
                .map(|row| row.iter().map(|&v| uv[v]).collect())
                .collect(),
            f,
            seams: vec![],
            domains: vec![1; 4],
            owners: vec![2; 4],
        };
        let mut edges = Uses::new();
        for (id, ring) in m.f.iter().enumerate() {
            for (i, &v) in ring.iter().enumerate() {
                edges
                    .entry(key(v, ring[(i + 1) % ring.len()]))
                    .or_default()
                    .push((id, i));
            }
        }
        let anchors = Anchors::from([((1, 0), [1., -1., 0.])]);
        let mut cuts = HashSet::new();
        fan_cuts(&m, &[], &HashSet::new(), &anchors, &edges, &mut cuts);
        assert!(cuts.is_empty());
        fan_cuts(&m, &[], &HashSet::from([1]), &anchors, &edges, &mut cuts);
        assert_eq!(cuts, HashSet::from([[0, 3], [3, 4]]));
        assert_eq!(island(&m, &edges, &cuts, 0, 1), Some(vec![0, 2, 3]));
    }
}
