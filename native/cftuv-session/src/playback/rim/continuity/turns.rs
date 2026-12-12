//! A triangular junction inherits one strip's UV. Detach the other
//! strip by whole U periods, preserving its texture phase.
use super::{dot, key, Cuts, Topology, Turn};

impl Topology<'_> {
    pub(super) fn turns(&self, cuts: &mut Cuts) -> Vec<Turn> {
        let m = self.m;
        let mut turns = Vec::new();
        for &((f, i), direction) in &self.triangles {
            let ring = &m.f[f];
            let uv = &m.uv[f];
            let a = ring[i];
            let (mut l, mut r) = ((i + 1) % 3, (i + 2) % 3);
            if self.edges[&key(ring[l], ring[r])].len() != 1 {
                continue;
            }
            let delta = |k: usize| self.delta(a, ring[k]);
            if dot(delta(l), direction) < dot(delta(r), direction) {
                std::mem::swap(&mut l, &mut r);
            }
            // Require two intact UV contacts with actual strips. In particular an
            // uncollapsed density fan (triangle next to triangle) is not a turn.
            let contact = |k: usize| -> Option<(usize, Option<usize>)> {
                let (g, base, end) = if k == (i + 1) % 3 {
                    self.contact(cuts, (f, i))?
                } else {
                    let (g, end, base) = self.contact(cuts, (f, k))?;
                    (g, base, end)
                };
                let other = &m.f[g];
                if other.len() < 4 {
                    return None;
                }
                let w = &m.uv[g];
                // Move only a terminal rim point shared by this quad and turn.
                // Its new U must preserve the orientation of both rails.
                let square = other.len() == 4
                    && self.uses[ring[k]] == 2
                    && w[(base + 2) % 4][1] == 1.
                    && w[(end + 2) % 4][1] == 0.
                    && (w[(base + 2) % 4][0] - uv[i][0]) * (w[(base + 2) % 4][0] - uv[k][0]) > 0.;
                Some((g, square.then_some(self.starts[g] + end)))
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
            let Some((path, faces)) = self.separate(cuts, arm, f, [seam]) else {
                continue;
            };
            cuts.add.extend(path);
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
            let detached = faces.iter().map(|&g| self.range(g)).collect();
            let start = self.starts[f];
            turns.push(Turn {
                apex: start + i,
                fixed: start + l,
                free: start + r,
                square: [left, right],
                height,
                along,
                shift,
                detached,
            });
        }
        turns
    }
}

#[cfg(test)]
mod tests {
    use super::super::Plan;
    use crate::frame_model::PreviewFrame;
    use crate::playback::rim::{Anchors, Gather, Mesh};
    use std::collections::HashSet;

    fn plan(m: &mut Mesh, back: &[usize], anchors: &Anchors) -> Plan {
        Plan::compile(m, back, anchors, &HashSet::new())
    }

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
            let continuity = plan(&mut m, &back, &Anchors::from([((1, id), [1., -1., 0.])]));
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
            continuity.apply(&mut uv);
            assert_eq!(uv[1], uv[3]);
            assert_eq!(uv[0], uv[4]);
            assert_eq!(uv[8], [4., 1.]);
            assert_eq!(uv[2].map(|x| x as f32), [3.8, 0.6]);
            let gather = Gather {
                vertices: (0..7).collect(),
                corners: (0..11).collect(),
                continuity,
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
        assert_eq!(plan(&mut m, &[], &anchors).turns.len(), 1);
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
    #[test]
    fn detached_turn_is_shifted_before_the_station_is_joined_in_both_frames() {
        // Face 2 detaches at [0,2] and meets face 3 across the chart cut [5,6].
        // The other wing (face 4) already spans both rail intervals.
        let mut m = fixture();
        m.v.extend([[-6., 0., 0.], [-6., 1., 0.], [-6., -1., 0.]]);
        m.f.extend([vec![5, 6, 8, 7], vec![0, 5, 7, 9]]);
        m.uv.extend([
            vec![[8., 0.], [9., 0.5], [13., 1.], [13., 0.]],
            vec![[3., 0.], [6., 0.], [9., 0.], [9., 1.]],
        ]);
        m.seams.extend([[6, 5], [0, 5]]);
        m.domains.extend([2, 3]);
        m.owners.extend([3, 4]);
        let back: Vec<_> = (10..20).collect();
        let anchors = Anchors::from([((1, 10), [1., -1., 0.])]);
        let continuity = Plan::compile(&mut m, &back, &anchors, &HashSet::from([15]));
        assert_eq!(m.seams, [[0, 2], [0, 3], [0, 5]]);
        assert_eq!((continuity.turns.len(), continuity.sections.len()), (1, 1));
        let input: Vec<_> = m.uv.into_iter().flatten().collect();
        let gather = Gather {
            vertices: (0..m.v.len()).collect(),
            corners: (0..input.len()).collect(),
            continuity,
        };
        for offset in [0., 2.25, -4.5] {
            let mut exact: Vec<_> = input.iter().map(|&[u, v]| [u + offset, v]).collect();
            let mut preview = PreviewFrame {
                positions: m.v.as_flattened().iter().map(|&x| x as f32).collect(),
                uvs: exact.as_flattened().iter().map(|&x| x as f32).collect(),
                ..Default::default()
            };
            gather.continuity.apply(&mut exact);
            gather.preview(&mut preview).unwrap();
            assert_eq!(exact[0], exact[4]);
            assert_eq!(exact[1], exact[3]);
            assert_eq!(exact[7], [-3., 0.]);
            assert_eq!(exact[8], [-3., 1.]);
            assert_eq!(exact[9], [0.5, 0.75]);
            assert_eq!(exact[9], exact[12]);
            assert_eq!(exact[10], [0., 0.]);
            assert_eq!(exact[10], exact[11]);
            assert_eq!(exact[16], [6. + offset, 0.]);
            assert!(exact
                .as_flattened()
                .iter()
                .zip(preview.uvs)
                .all(|(&x, y)| (x as f32).to_bits() == y.to_bits()));
        }
    }
}
