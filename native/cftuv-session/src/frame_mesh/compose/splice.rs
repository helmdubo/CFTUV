//! Replace only the weld classes connected to adopted domains. Numbering is by first use, just as in a full weld.
use std::collections::BTreeSet;
use std::sync::Arc;

use super::{Attempt, Composed, Group, Update, LAYOUT_CHANGED, NO_VIEW, OUTSIDE, UNREADABLE, WALL_SPLIT};
use crate::frame_mesh::{rebuild, FrameDomain, FrameSample, Layout, Point, Rebuilt, Uv};

struct Numbering {
    positions: Vec<Point>,
    old_to_new: Vec<Option<usize>>,
    moved: Vec<bool>,
    rebuilt: Vec<usize>,
}

impl Group {
    /// A member of a changed old class can pull in another new class, and conversely.
    fn closure(&self, base: &FrameSample) -> Attempt<Vec<bool>> {
        let mut old = vec![false; base.positions.len()];
        let mut new = vec![false; self.weld.positions.len()];
        for (&i, mapping) in self.order.iter().zip(&self.weld.index) {
            let vertices = &base.domains[i].vertices;
            if self.taken.contains(&i) {
                for &a in vertices {
                    old[a] = true;
                }
                for &b in mapping {
                    new[b] = true;
                }
            } else if vertices.len() != mapping.len() {
                return Err(UNREADABLE);
            }
        }
        loop {
            let mut grew = false;
            for (&i, mapping) in self.order.iter().zip(&self.weld.index) {
                if self.taken.contains(&i) {
                    continue;
                }
                for (&a, &b) in base.domains[i].vertices.iter().zip(mapping) {
                    if old[a] != new[b] {
                        old[a] = true;
                        new[b] = true;
                        grew = true;
                    }
                }
            }
            if !grew {
                break;
            }
        }
        for (i, domain) in base.domains.iter().enumerate() {
            if self.order.binary_search(&i).is_err() && domain.vertices.iter().any(|&v| old[v]) {
                return Err(OUTSIDE);
            }
        }
        Ok(old)
    }

    fn renumber(&self, base: &FrameSample, domains: &mut [FrameDomain], prediction: &[Point]) -> Attempt<Numbering> {
        let touched = self.closure(base)?;
        let mut old_to_new = vec![None; prediction.len()];
        let mut group_to_new = vec![None; self.weld.positions.len()];
        let mut positions = Vec::with_capacity(prediction.len());
        let mut moved = Vec::with_capacity(prediction.len());
        let mut rebuilt = Vec::new();
        let mut partners = self.partners();
        for (i, domain) in domains.iter_mut().enumerate() {
            let adopted = self.taken.contains(&i);
            let old = &base.domains[i].vertices;
            let changed = adopted || old.iter().any(|&v| touched[v]);
            let local = if changed {
                if !domain.wall_splits.is_empty() {
                    return Err(WALL_SPLIT);
                }
                rebuilt.push(i);
                let index = self.order.binary_search(&i).map_err(|_| OUTSIDE)?;
                &self.weld.index[index][..]
            } else {
                &[]
            };
            if adopted {
                domain.vertices.resize(local.len(), 0);
                domain.partners = partners.remove(&i).unwrap_or_default();
            }
            for (k, vertex) in domain.vertices.iter_mut().enumerate() {
                let replace = adopted || touched[old[k]];
                let (slot, point) = if replace {
                    (&mut group_to_new[local[k]], self.weld.positions[local[k]])
                } else {
                    (&mut old_to_new[old[k]], prediction[old[k]])
                };
                *vertex = *slot.get_or_insert_with(|| {
                    moved.push(replace);
                    positions.push(point);
                    positions.len() - 1
                });
            }
        }
        Ok(Numbering { positions, old_to_new, moved, rebuilt })
    }

    fn means(&self, base: &FrameSample) -> Vec<(usize, usize, usize, usize)> {
        let mut means: BTreeSet<_> = base.means.iter().copied()
            .filter(|(a, _, b, _)| !self.taken.contains(a) && !self.taken.contains(b)).collect();
        means.extend(self.weld.means.iter().map(|&(a, v, b, w)| (self.order[a], v, self.order[b], w)));
        means.into_iter().collect()
    }
}

impl Numbering {
    fn seams(&self, base: &Layout, pieces: &Rebuilt) -> Attempt<Vec<[i32; 2]>> {
        let mut pairs = BTreeSet::new();
        let sorted = |a: usize, b: usize| [a.min(b) as i32, a.max(b) as i32];
        for &[a, b] in &base.seams {
            let a = self.old_to_new.get(a as usize).ok_or(UNREADABLE)?;
            let b = self.old_to_new.get(b as usize).ok_or(UNREADABLE)?;
            if let (Some(a), Some(b)) = (a, b) {
                pairs.insert(sorted(*a, *b));
            }
        }
        for pair in pieces.seams.as_chunks::<2>().0.iter().chain(pieces.folds.as_chunks::<2>().0) {
            let (a, b) = (pair[0] as usize, pair[1] as usize);
            if self.moved[a] || self.moved[b] {
                pairs.insert(sorted(a, b));
            }
        }
        Ok(pairs.into_iter().collect())
    }
}

impl Update<'_> {
    fn rebuild_faces(&self, numbering: &Numbering, pieces: &Rebuilt) -> Attempt<(Layout, Vec<i32>)> {
        let image = &self.base.layout;
        let mut starts = Vec::with_capacity(image.face_starts.len());
        let mut vertices = Vec::with_capacity(image.face_vertices.len());
        let mut owners = Vec::with_capacity(self.base.face_owner.len());
        let mut patches = Vec::with_capacity(image.face_domain.len());
        let (mut piece, mut face, mut corner) = (0, 0, 0);
        for (i, domain) in self.base.domains.iter().enumerate() {
            let faces = self.faces[i].clone();
            if numbering.rebuilt.get(piece) == Some(&i) {
                let count = pieces.face_counts[piece];
                if self.rows[i].fresh {
                    owners.extend(pieces.owners[face..face + count].iter().map(|&id| id as i32));
                } else {
                    if count != faces.len() {
                        return Err(LAYOUT_CHANGED);
                    }
                    owners.extend_from_slice(&self.base.face_owner[faces]);
                }
                patches.extend(std::iter::repeat_n(domain.patch_id as i32, count));
                for &size in &pieces.sizes[face..face + count] {
                    starts.push(vertices.len() as i32);
                    let end = corner + size as usize;
                    vertices.extend(pieces.corners[corner..end].iter().map(|&v| v as i32));
                    corner = end;
                }
                face += count;
                piece += 1;
            } else {
                let low = domain.loop_start;
                let high = low + domain.loop_count;
                let offset = vertices.len() as i64 - low as i64;
                starts.extend(image.face_starts[faces.clone()].iter().map(|&v| (v as i64 + offset) as i32));
                owners.extend_from_slice(&self.base.face_owner[faces.clone()]);
                patches.extend_from_slice(&image.face_domain[faces]);
                for &old in &image.face_vertices[low..high] {
                    let new = numbering.old_to_new.get(old as usize).copied().flatten().ok_or(UNREADABLE)?;
                    vertices.push(new as i32);
                }
            }
        }
        let layout = Layout {
            face_starts: starts, face_vertices: vertices, face_domain: patches,
            seams: numbering.seams(image, pieces)?,
        };
        Ok((layout, owners))
    }

    pub(super) fn splice(mut self, group: Group, reason: &'static str, positions: Vec<Point>, predicted_uvs: Vec<Uv>) -> Attempt<Composed> {
        let mut domains = self.base.domains.clone();
        let numbering = group.renumber(self.base, &mut domains, &positions)?;
        let mut uvs = Vec::with_capacity(predicted_uvs.len());
        for (i, domain) in domains.iter_mut().enumerate() {
            let start = uvs.len();
            if self.rows[i].fresh {
                let view = self.views[i].as_ref().ok_or(NO_VIEW)?;
                domain.update_origin(self.rows[i], view);
                uvs.extend_from_slice(&view.uvs);
            } else {
                uvs.extend_from_slice(&predicted_uvs[domain.loop_start..domain.loop_start + domain.loop_count]);
            }
            domain.loop_start = start;
            domain.loop_count = uvs.len() - start;
        }
        let mut parsed = Vec::with_capacity(numbering.rebuilt.len());
        let mut mappings = Vec::with_capacity(numbering.rebuilt.len());
        let mut ids = Vec::with_capacity(numbering.rebuilt.len());
        for &i in &numbering.rebuilt {
            parsed.push(self.views[i].take().ok_or(NO_VIEW)?);
            mappings.push(domains[i].vertices.iter().map(|&v| v as i64).collect());
            ids.push(domains[i].patch_id);
        }
        let pieces = rebuild(&parsed, &mappings, &ids).map_err(|_| UNREADABLE)?;
        let (layout, face_owner) = self.rebuild_faces(&numbering, &pieces)?;
        if layout.face_vertices.len() != uvs.len() {
            return Err(UNREADABLE);
        }
        let sample = FrameSample {
            receipt: None, alpha: self.alpha, positions: numbering.positions, uvs, layout: Arc::new(layout),
            face_owner, domains, means: group.means(self.base),
        };
        let adopted = numbering.moved.iter().filter(|&&v| v).count();
        Ok(Composed { sample, spliced: Some(reason), fallback: None, group_size: group.order.len(), adopted, edge: false })
    }
}
