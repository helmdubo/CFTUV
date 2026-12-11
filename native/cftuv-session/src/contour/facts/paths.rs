use std::collections::BTreeMap;

use super::{length, Endpoint, Outcomes, Patch, PatchFacts, Run, Segment, Side};

type Incidence = BTreeMap<i64, Vec<usize>>;

fn walk(mut index: usize, mut vertex: i64, sides: &[Segment], at: &Incidence, used: &mut [bool]) -> (Vec<Segment>, i64) {
    let mut path = Vec::new();
    loop {
        let mut side = sides[index];
        used[index] = true;
        if side.start.vertex != vertex {
            std::mem::swap(&mut side.start, &mut side.end);
        }
        vertex = side.end.vertex;
        path.push(side);
        let [a, b] = at[&vertex].as_slice() else { break };
        index = if *a == index { *b } else { *a };
        if used[index] {
            break;
        }
    }
    (path, vertex)
}

impl Patch<'_> {
    fn segments(&self, source: &PatchFacts, notes: &mut Outcomes) -> Vec<Segment> {
        let mut selected = source.selected.clone();
        selected.sort_unstable();
        let mut sides = Vec::with_capacity(selected.len());
        for edge in selected {
            let Some(owners) = self.owners.get(&edge) else {
                notes.missing += 1;
                continue;
            };
            for &(face, index) in owners {
                let polygon = &self.faces[face];
                if length(polygon.edge(index)) <= 0.0 {
                    notes.degenerate += 1;
                    continue;
                }
                let vertices = &self.cycle(face).source.vertices;
                let at = |i: usize| Endpoint { vertex: vertices[i], point: polygon.points[i] };
                sides.push(Segment { face, edge, start: at(index), end: at((index + 1) % vertices.len()) });
            }
        }
        sides
    }

    pub(super) fn chain(&self, source: &PatchFacts, runs: &mut Vec<Run>, notes: &mut Outcomes) {
        let segments = self.segments(source, notes);
        let mut sides = Vec::with_capacity(segments.len());
        let mut at = Incidence::new();
        // Both uses of an internal edge stand alone, before paths of single-sided edges.
        for group in segments.chunk_by(|a, b| a.edge == b.edge) {
            if let [side] = group {
                at.entry(side.start.vertex).or_default().push(sides.len());
                at.entry(side.end.vertex).or_default().push(sides.len());
                sides.push(*side);
            } else {
                for &side in group {
                    self.dress(source.id, &[side], false, runs, notes);
                }
            }
        }
        let mut used = vec![false; sides.len()];
        // Start at open ends and branch vertices in physical ID order. What remains is cyclic.
        for (&vertex, indices) in &at {
            if indices.len() != 2 {
                for &index in indices {
                    if !used[index] {
                        let (path, _) = walk(index, vertex, &sides, &at, &mut used);
                        self.dress(source.id, &path, false, runs, notes);
                    }
                }
            }
        }
        for (i, side) in sides.iter().enumerate() {
            if !used[i] {
                let (path, end) = walk(i, side.start.vertex, &sides, &at, &mut used);
                let closed = end == side.start.vertex && path.len() > 1;
                self.dress(source.id, &path, closed, runs, notes);
            }
        }
    }

    fn dress(&self, patch: i64, path: &[Segment], closed: bool, runs: &mut Vec<Run>, notes: &mut Outcomes) {
        let count = path.len();
        let mut sides = Vec::with_capacity(count);
        let mut cuts = Vec::new();
        for (i, &segment) in path.iter().enumerate() {
            let mut side = Side {
                face: segment.face,
                start: segment.start.point,
                end: segment.end.point,
                rays: Vec::new(),
                gentle: false,
                limited: false,
            };
            if closed || i > 0 {
                self.corner(path[(i + count - 1) % count], segment, &mut side);
                if side.rays.is_empty() {
                    notes.broken += 1;
                    cuts.push(i);
                }
            } else {
                cuts.push(0);
            }
            sides.push(side);
        }
        let Some(&start) = cuts.first() else {
            runs.push(Run { patch, sides, ends: None });
            return;
        };
        // A broken ring opens at its first missing fan. Keep every other computed
        // corner and give each open piece two independent terminal rays.
        sides.rotate_left(start);
        cuts.push(start + count);
        let mut remaining = sides.into_iter();
        for bounds in cuts.windows(2) {
            let first = path[bounds[0]];
            let last = path[(bounds[1] - 1) % count];
            let ends = [self.end(first, first.start), self.end(last, last.end)];
            notes.degenerate += ends.iter().filter(|end| end.is_none()).count();
            let sides = remaining.by_ref().take(bounds[1] - bounds[0]).collect();
            runs.push(Run { patch, sides, ends: Some(ends) });
        }
    }
}
