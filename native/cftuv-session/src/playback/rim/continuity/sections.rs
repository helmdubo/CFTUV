//! Continue a virtual transverse chart cut without joining the two wings.
use super::{dot, key, neighbours, Arm, Cuts, Edge, Topology};
use std::collections::{BTreeMap, HashSet};

impl Topology<'_> {
    // A junction may be clipped into several faces. A cut here is provisional
    // until a station actually moves one of its incident islands.
    fn fan_cuts(&self, cuts: &mut Cuts) -> Vec<(Vec<Edge>, [usize; 2])> {
        let m = self.m;
        let mut added = Vec::new();
        for (&(_, v), pair) in &self.ends {
            let &[first, second] = pair.as_slice() else {
                continue;
            };
            if ![first.rail, second.rail]
                .iter()
                .any(|w| self.stations.contains_key(w))
                || first.rail == second.rail
                || first.tip == second.tip
                || m.owners[first.face] != m.owners[second.face]
            {
                continue;
            }
            let score = |w| dot(self.delta(v, w), first.direction);
            let (keep, loose) = if score(first.tip) > score(second.tip) {
                (first, second)
            } else {
                (second, first)
            };
            if self.island(cuts, loose.face, keep.face).is_some() {
                continue;
            }
            let ring = &m.f[loose.face];
            let n = ring.len();
            let i = ring.iter().position(|&w| w == v).unwrap();
            let step = if ring[(i + 1) % n] == loose.tip {
                1
            } else {
                n - 1
            };
            let path = (1..n).scan(i, |i, _| {
                let j = (*i + step) % n;
                let edge = key(ring[*i], ring[j]);
                *i = j;
                (m.uv[loose.face][j][1] != 0.).then_some(edge)
            });
            if let Some((path, _)) = self.separate(cuts, loose.face, keep.face, path) {
                added.push((path, [loose.face, keep.face]));
            }
        }
        added
    }

    pub(super) fn sections(&self, cuts: &mut Cuts) -> Vec<[Arm; 2]> {
        let m = self.m;
        let at = &self.stations;
        if at.is_empty() {
            return Vec::new();
        }
        let added = self.fan_cuts(cuts);
        let mut result = Vec::new();
        'station: for (&mid, uses) in at {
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
                let [a, b] = neighbours(uv, i);
                if uses.len() == 3
                    && uv[i][1] == 0.
                    && uv[a][1] == 0.
                    && uv[b][1] == 0.
                    && [a, b]
                        .iter()
                        .all(|&j| self.edges[&key(mid, ring[j])].len() == 2)
                {
                    *rails.entry(ring[a]).or_insert(0) += 1;
                    *rails.entry(ring[b]).or_insert(0) += 1;
                    continue;
                }
                if uv[i][1] != 0.
                    || uv[a][1] != 0.
                    || uv[b][1] <= 0.
                    || self.edges[&key(mid, ring[a])].len() != 2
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
                if !cuts.barriers.contains(&edge)
                    || self.edges[&edge].len() != 2
                    || pair[0].2 * pair[1].2 >= 0.
                {
                    continue;
                }
                let arm = |(f, i, _): (usize, usize, f64)| {
                    let other = if pair[0].0 == f { pair[1].0 } else { pair[0].0 };
                    let faces = self.island(cuts, f, other)?;
                    let mut ends = Vec::new();
                    let mut ranges = Vec::new();
                    for g in faces {
                        for (j, &v) in m.f[g].iter().enumerate() {
                            if v != mid && at.contains_key(&v) && m.uv[g][j][1] == 0. {
                                return None;
                            }
                            if v == tip {
                                ends.push(self.starts[g] + j);
                            }
                        }
                        ranges.push(self.range(g));
                    }
                    Some(Arm {
                        base: self.starts[f] + i,
                        ranges,
                        tip: ends,
                    })
                };
                if let (Some(a), Some(b)) = (arm(pair[0]), arm(pair[1])) {
                    cuts.remove.insert(edge);
                    result.push([a, b]);
                }
            }
        }

        let shifted: HashSet<_> = result
            .iter()
            .flatten()
            .flat_map(|arm| arm.ranges.iter().map(|r| r.start))
            .collect();
        for (path, contacts) in added {
            if contacts.iter().any(|&f| shifted.contains(&self.starts[f])) {
                cuts.add.extend(path);
            }
        }
        result
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    use crate::playback::rim::{Anchors, Mesh};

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
        let mut m = Mesh {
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
        let anchors = Anchors::from([((1, 0), [1., -1., 0.])]);
        let mut cuts = Cuts::default();
        let topology = Topology::new(&m, &[], &anchors, &HashSet::new());
        topology.fan_cuts(&mut cuts);
        assert!(cuts.barriers.is_empty());
        let topology = Topology::new(&m, &[], &anchors, &HashSet::from([1]));
        assert!(topology.separate(&mut cuts, 1, 0, [[0, 3]]).is_none());
        assert!(cuts.barriers.is_empty());
        topology.fan_cuts(&mut cuts);
        assert_eq!(cuts.barriers, HashSet::from([[0, 3], [3, 4]]));
        assert_eq!(topology.island(&cuts, 0, 1), Some(vec![0, 2, 3]));
        // A border station cannot move either arm. Its trial cut must not leak.
        let plan = super::super::Plan::compile(&mut m, &[], &anchors, &HashSet::from([1]));
        assert!(plan.is_empty());
        assert!(m.seams.is_empty());

        // Complete the station at vertex 1. Its cut to vertex 2 disappears
        // and the entire clipped contact takes its place in the final mesh.
        m.uv[0][1][0] = 3.;
        m.v.extend([[0., 2., 0.], [1., 2., 0.], [-1., 2., 0.]]);
        m.f.extend([vec![2, 1, 6, 7], vec![0, 8, 6, 1]]);
        m.uv.extend([
            vec![[6., 0.5], [7., 0.], [9., 0.], [9., 1.]],
            vec![[1., 0.], [5., 1.], [5., 0.], [3., 0.]],
        ]);
        m.seams.extend([[0, 1], [1, 2], [1, 6]]);
        m.domains.extend([2, 3]);
        m.owners.extend([3, 4]);
        let plan = super::super::Plan::compile(&mut m, &[], &anchors, &HashSet::from([1]));
        assert_eq!(m.seams, [[0, 1], [0, 3], [1, 6], [3, 4]]);
        let mut exact: Vec<_> = m.uv.into_iter().flatten().collect();
        let mut preview: Vec<_> = exact.iter().map(|p| p.map(|x| x as f32)).collect();
        plan.apply(&mut exact);
        plan.apply(&mut preview);
        assert_eq!(exact[0], [-2., 0.]);
        assert_eq!(exact[0], exact[7]);
        assert_eq!(exact[3], [1., 0.]);
        assert_eq!(exact[1], exact[14]);
        for i in [2, 8, 10, 13] {
            assert_eq!(exact[i], [-2., 0.75]);
        }
        assert_eq!(exact.len(), preview.len());
        assert!(exact
            .iter()
            .zip(preview)
            .all(|(a, b)| a.map(|x| x as f32) == b));
    }
}
