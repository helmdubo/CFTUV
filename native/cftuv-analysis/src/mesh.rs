//! Reconstruct directed BMesh loops from Blender rows. The repeated visit to
//! a self seam is a different side and retains its own owner face.

use crate::surface::vector::{dot, sub};
use crate::{
    BoundaryLoop, InvalidSource, LoopClassification, LoopKind, Neighbor, SeamEdge, SourceBuffers,
};
use std::collections::{BTreeMap, HashMap};
use std::ops::Range;

pub(crate) struct Mesh<'a> {
    pub source: SourceBuffers<'a>,
    pub points: &'a [[f32; 3]],
    pub loop_edges: Vec<usize>,
    pub loop_faces: Vec<usize>,
    pub face_to_patch: Vec<Option<usize>>,
    pub edge_lengths: Vec<f64>,
    edge_sides: Vec<Vec<usize>>,
}

fn key(a: i32, b: i32) -> (i32, i32) {
    (a.min(b), a.max(b))
}

impl<'a> Mesh<'a> {
    /// `source_revision` already validated row counts, ranges and vertex IDs.
    pub fn new(source: SourceBuffers<'a>) -> Result<Self, InvalidSource> {
        let points = source.positions.as_chunks::<3>().0;
        if let Some(id) = points.iter().position(|p| !p.iter().all(|x| x.is_finite())) {
            return Err(InvalidSource::NonFinitePosition(id));
        }
        let count = source.edge_seams.len();
        let mut edges = HashMap::with_capacity(count);
        let mut edge_lengths = Vec::with_capacity(count);
        for (id, &[a, b]) in source.edge_vertices.as_chunks::<2>().0.iter().enumerate() {
            if edges.insert(key(a, b), id).is_some() {
                return Err(InvalidSource::DuplicateEdge(id));
            }
            let d = sub(points[a as usize], points[b as usize]);
            edge_lengths.push(f64::from(dot(d, d).sqrt()));
        }
        let mut mesh = Self {
            source,
            points,
            edge_lengths,
            loop_edges: Vec::with_capacity(source.loop_vertices.len()),
            loop_faces: Vec::with_capacity(source.loop_vertices.len()),
            edge_sides: vec![Vec::new(); count],
            face_to_patch: vec![None; source.face_starts.len()],
        };
        let mut seen = vec![None; points.len()];
        for face in 0..source.face_starts.len() {
            let range = mesh.sides(face);
            for side in range.clone() {
                let a = source.loop_vertices[side];
                if seen[a as usize].replace(face) == Some(face) {
                    return Err(InvalidSource::RepeatedVertex(face));
                }
                let next = if side + 1 == range.end {
                    range.start
                } else {
                    side + 1
                };
                let b = source.loop_vertices[next];
                let edge = *edges
                    .get(&key(a, b))
                    .ok_or(InvalidSource::MissingEdge(side))?;
                mesh.edge_sides[edge].push(side);
                mesh.loop_edges.push(edge);
                mesh.loop_faces.push(face);
            }
        }
        Ok(mesh)
    }

    pub fn sides(&self, face: usize) -> Range<usize> {
        let start = self.source.face_starts[face] as usize;
        start..start + self.source.face_sizes[face] as usize
    }

    pub fn vertex(&self, side: usize) -> usize {
        self.source.loop_vertices[side] as usize
    }

    pub fn point(&self, side: usize) -> [f32; 3] {
        self.points[self.vertex(side)]
    }

    pub fn next(&self, side: usize) -> usize {
        let range = self.sides(self.loop_faces[side]);
        if side + 1 == range.end {
            range.start
        } else {
            side + 1
        }
    }

    pub fn prev(&self, side: usize) -> usize {
        let range = self.sides(self.loop_faces[side]);
        if side == range.start {
            range.end - 1
        } else {
            side - 1
        }
    }

    pub(crate) fn opposite(&self, side: usize) -> Option<usize> {
        match self.edge_sides[self.loop_edges[side]].as_slice() {
            &[a, b] => Some(if side == a { b } else { a }),
            _ => None,
        }
    }

    pub fn opposite_face(&self, edge: usize, owner: usize) -> Option<usize> {
        self.edge_sides[edge]
            .iter()
            .map(|&side| self.loop_faces[side])
            .find(|&face| face != owner)
    }

    pub fn partition(&mut self, scope: Option<&[i32]>) -> Result<Vec<Vec<usize>>, InvalidSource> {
        let count = self.face_to_patch.len();
        let mut included = vec![scope.is_none(); count];
        let mut order = Vec::new();
        if let Some(ids) = scope {
            for &id in ids {
                let id = id as usize;
                if id < count && !included[id] {
                    included[id] = true;
                    order.push(id);
                }
            }
        } else {
            order.extend(0..count);
        }
        let mut patches = Vec::new();
        for first in order {
            if self.face_to_patch[first].is_some() {
                continue;
            }
            let patch = Some(patches.len());
            self.face_to_patch[first] = patch;
            let mut stack = vec![first];
            let mut faces = Vec::new();
            while let Some(face) = stack.pop() {
                faces.push(face);
                for side in self.sides(face) {
                    let edge = self.loop_edges[side];
                    if self.edge_sides[edge].len() > 2 {
                        return Err(InvalidSource::NonManifoldEdge(edge));
                    }
                    if self.source.edge_seams[edge] != 0 {
                        continue;
                    }
                    let Some(other) = self.opposite(side) else {
                        continue;
                    };
                    let linked = self.loop_faces[other];
                    if !included[linked] {
                        continue;
                    }
                    if self.vertex(side) == self.vertex(other) {
                        return Err(InvalidSource::InconsistentWinding(edge));
                    }
                    if self.face_to_patch[linked].is_none() {
                        self.face_to_patch[linked] = patch;
                        stack.push(linked);
                    }
                }
            }
            patches.push(faces);
        }
        Ok(patches)
    }

    pub fn neighbor(&self, side: usize) -> Neighbor {
        let neighbor = self
            .opposite(side)
            .and_then(|s| self.face_to_patch[self.loop_faces[s]]);
        match neighbor {
            None => Neighbor::MeshBorder,
            Some(id) if Some(id) == self.face_to_patch[self.loop_faces[side]] => Neighbor::SeamSelf,
            Some(id) => Neighbor::Patch(id),
        }
    }

    fn interior_opposite(&self, side: usize) -> Option<usize> {
        if self.source.edge_seams[self.loop_edges[side]] != 0 {
            return None;
        }
        self.opposite(side)
            .filter(|&s| self.face_to_patch[self.loop_faces[s]].is_some())
    }

    /// Walking from an incoming side to the next boundary also visits the
    /// ordered owner-sector loops at their common vertex.
    pub fn fan(&self, incoming: usize) -> impl Iterator<Item = usize> + '_ {
        std::iter::successors(Some(self.next(incoming)), |&s| {
            self.interior_opposite(s).map(|other| self.next(other))
        })
    }

    pub fn boundaries(
        &self,
        faces: &[usize],
        used: &mut [bool],
    ) -> Result<Vec<Vec<usize>>, InvalidSource> {
        let mut boundaries = Vec::new();
        for &face in faces {
            for start in self.sides(face) {
                if used[start] || self.interior_opposite(start).is_some() {
                    continue;
                }
                let mut sides = Vec::new();
                let mut current = start;
                loop {
                    if std::mem::replace(&mut used[current], true) {
                        return Err(InvalidSource::InvalidBoundary(start));
                    }
                    sides.push(current);
                    // Each interior side has exactly one backwards predecessor.
                    // A walk entered from the boundary therefore cannot cycle.
                    current = self
                        .fan(current)
                        .last()
                        .ok_or(InvalidSource::InvalidBoundary(start))?;
                    if current == start {
                        break;
                    }
                }
                boundaries.push(sides);
            }
        }
        Ok(boundaries)
    }

    pub fn boundary(&self, sides: &[usize]) -> BoundaryLoop {
        BoundaryLoop {
            vert_indices: sides.iter().map(|&s| self.vertex(s)).collect(),
            edge_indices: sides.iter().map(|&s| self.loop_edges[s]).collect(),
            side_face_indices: sides.iter().map(|&s| self.loop_faces[s]).collect(),
            kind: LoopKind::Outer,
            depth: 0,
            classification: LoopClassification::SingleBoundary,
            chains: Vec::new(),
            corners: Vec::new(),
            normalized_chains: Vec::new(),
        }
    }

    pub fn seams(&self) -> BTreeMap<(usize, usize), SeamEdge> {
        let mut edges = BTreeMap::new();
        for (edge, sides) in self.edge_sides.iter().enumerate() {
            let &[left, right] = sides.as_slice() else {
                continue;
            };
            let (Some(a), Some(b)) = (
                self.face_to_patch[self.loop_faces[left]],
                self.face_to_patch[self.loop_faces[right]],
            ) else {
                continue;
            };
            if a == b {
                continue;
            }
            let pair = (a.min(b), a.max(b));
            let vertices = self.source.edge_vertices.as_chunks::<2>().0[edge].map(|v| v as usize);
            let length = self.edge_lengths[edge];
            let seam = edges.entry(pair).or_insert_with(|| SeamEdge {
                shared_length: 0.,
                shared_vert_indices: Vec::new(),
                longest_edge_verts: vertices,
                longest_edge_length: length,
            });
            seam.shared_length += length;
            seam.shared_vert_indices.extend(vertices);
            if length > seam.longest_edge_length {
                seam.longest_edge_length = length;
                seam.longest_edge_verts = vertices;
            }
        }
        for seam in edges.values_mut() {
            seam.shared_vert_indices.sort_unstable();
            seam.shared_vert_indices.dedup();
        }
        edges
    }
}
