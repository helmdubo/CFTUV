//! A transverse section partitions a strip face, but its two halves still
//! share the same source face normal at the rail midpoint.
use super::StripSurface;
use crate::surface::{polygon_normal, PatchSurface};
use std::collections::{BTreeMap, HashMap, HashSet};

impl StripSurface<'_> {
    pub fn section_normals(
        &self,
        surface: &PatchSurface,
        active: &[i64],
    ) -> HashMap<i64, BTreeMap<i64, [f64; 3]>> {
        let mut result = HashMap::<i64, BTreeMap<i64, [f64; 3]>>::new();
        let Some(extra) = &self.extra else {
            return result;
        };
        let positions = self.base.positions.as_chunks::<3>().0;
        let split: HashSet<_> = extra.faces.iter().copied().collect();
        // An unsplit panel also acquired the midpoint in its polygon cycle.
        // Only the two children of the same original strip quad contribute.
        let mut incident = HashMap::<(usize, usize), Vec<usize>>::new();
        for face in &surface.faces {
            let original = self.original_face(face.face_id);
            if !split.contains(&original) {
                continue;
            }
            for &vertex in &face.vertex_cycle {
                let Some(i) = vertex.checked_sub(positions.len()) else {
                    continue;
                };
                let Some(&edge) = extra.halves.get(i) else {
                    continue;
                };
                let half = self.base.edge_seams.len() + i;
                if active.binary_search(&(edge as i64)).is_ok()
                    && active.binary_search(&(half as i64)).is_ok()
                {
                    incident
                        .entry((original, vertex))
                        .or_default()
                        .push(face.patch_id);
                }
            }
        }
        for ((face, vertex), patches) in incident {
            let &[a, b] = patches.as_slice() else {
                continue;
            };
            if a == b {
                continue;
            }
            let start = self.base.face_starts[face] as usize;
            let cycle = &self.base.loop_vertices[start..start + 4];
            let normal = polygon_normal(positions, cycle).map(f64::from);
            if normal == [0.; 3] || !normal.iter().all(|v| v.is_finite()) {
                continue;
            }
            for patch in [a, b] {
                result
                    .entry(patch as i64)
                    .or_default()
                    .insert(vertex as i64, normal);
            }
        }
        result
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::SourceBuffers;

    #[test]
    fn warped_strip_keeps_one_normal_across_the_cut_without_changing_the_panel() {
        // Quad 1 twists at vertex 5. Its two sections and the unsplit panel
        // meet at new vertex 6. The opposite rail is passive.
        let base = SourceBuffers {
            positions: &[
                0., 0., 0., 0., 2., 0., 1., 0., 0., 1., 2., 0., 2., 0., 0., 2., 2., 0.25,
            ],
            edge_vertices: &[0, 1, 2, 3, 4, 5, 0, 2, 1, 3, 2, 4, 3, 5],
            edge_seams: &[0; 7],
            loop_vertices: &[0, 2, 3, 1, 2, 4, 5, 3],
            face_starts: &[0, 4],
            face_sizes: &[4, 4],
        };
        let projected = StripSurface::new(base, &[1], &[], &[(1, 1, 2)]).unwrap();
        let active = projected.active_edges(&[1]);
        let bundle = projected.analyze("strip", &active, |_| unreachable!()).unwrap();
        let surface = &bundle.patch_surface;
        let normals = projected.section_normals(surface, &active);
        let expected = polygon_normal(base.positions.as_chunks::<3>().0, &[2, 4, 5, 3]);
        assert_ne!(surface.faces[1].polygon_normal, surface.faces[2].polygon_normal);
        assert_eq!(normals.len(), 2);
        assert!(!normals.contains_key(&(surface.faces[0].patch_id as i64)));
        for face in &surface.faces[1..] {
            assert_eq!(
                normals[&(face.patch_id as i64)],
                BTreeMap::from([(6, expected.map(f64::from))])
            );
        }
        assert!(projected.section_normals(surface, &[1]).is_empty());
    }
}
