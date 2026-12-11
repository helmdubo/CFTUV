//! Prepare PREVIEW_BINARY64_V1 directly from the selected patch surfaces.
//! Topology is patch-local. Only faces, neighbour links and dressed runs survive preparation.
use std::collections::{HashMap, HashSet};

use cftuv_tick::export::snapshot::{Face as SourceFace, PatchFacts};

use super::{cross, dot, length, sub, unit, Contour, Crossing, Face, Point, Ray, Run, Side};

mod fan;
mod paths;
#[cfg(test)]
mod tests;

const MARCH_STEP_LIMIT: usize = 64;
const STRAIGHT_SINE: f64 = 1e-9;

#[derive(Default)]
struct Outcomes {
    missing: usize,
    degenerate: usize,
    broken: usize,
}

struct Cycle<'a> {
    source: &'a SourceFace,
    winding: f64,
}

struct Patch<'a> {
    faces: &'a [Face],
    first: usize,
    cycles: Vec<Cycle<'a>>,
    // Physical edge -> (face in the contour, index in that face's cycle).
    owners: HashMap<i64, Vec<(usize, usize)>>,
}

#[derive(Clone, Copy)]
struct Endpoint {
    vertex: i64,
    point: Point,
}

#[derive(Clone, Copy)]
struct Segment {
    face: usize,
    edge: i64,
    start: Endpoint,
    end: Endpoint,
}

fn make_face(source: &SourceFace, positions: &HashMap<i64, Point>) -> Option<(Face, f64)> {
    let count = source.vertices.len();
    if count < 3 || count != source.edges.len() {
        return None;
    }
    let normal = unit(source.normal)?;
    let points = source.vertices.iter().map(|v| positions.get(v).copied()).collect::<Option<Vec<_>>>()?;
    // Match the order of binary64 additions in the preview reference.
    let centroid = std::array::from_fn(|i| points.iter().fold(0.0, |sum, p| sum + p[i]) / count as f64);
    let mut area = [0.0; 3];
    let mut size = 0.0_f64;
    for i in 0..count {
        let (a, b) = (points[i], points[(i + 1) % count]);
        let contribution = cross(sub(a, centroid), sub(b, centroid));
        area = std::array::from_fn(|k| area[k] + contribution[k]);
        size = size.max(length(sub(b, a)));
    }
    let winding = if dot(area, normal) >= 0.0 { 1.0 } else { -1.0 };
    Some((Face { normal, centroid, size, points, neighbours: vec![None; count] }, winding))
}

impl<'a> Patch<'a> {
    fn append(source: &'a PatchFacts, faces: &'a mut Vec<Face>) -> Result<Self, String> {
        let first = faces.len();
        let positions: HashMap<_, _> = source.vertices.iter().copied().collect();
        let mut owners = HashMap::<i64, Vec<(usize, usize)>>::with_capacity(source.edges.len());
        let mut cycles = Vec::with_capacity(source.faces.len());
        let mut ids = HashSet::with_capacity(source.faces.len());
        for face in &source.faces {
            if !ids.insert(face.id) {
                return Err("PREVIEW_CONTOUR_SEED_INVALID".into());
            }
            // A rejected face contributes neither sides nor hinges. Count each uncovered
            // selected edge once, even if more than one of its faces was rejected.
            let Some((built, winding)) = make_face(face, &positions) else { continue };
            for (index, &edge) in face.edges.iter().enumerate() {
                let items = owners.entry(edge).or_default();
                if items.last().is_some_and(|&(id, _)| id == faces.len()) {
                    return Err("PREVIEW_CONTOUR_EDGE_MISMATCH".into());
                }
                items.push((faces.len(), index));
            }
            cycles.push(Cycle { source: face, winding });
            faces.push(built);
        }
        for items in owners.values_mut() {
            // SourceEdge.source_face_ids is sorted by physical face ID.
            items.sort_unstable_by_key(|&(id, _)| cycles[id - first].source.id);
            if let &[(a, i), (b, j)] = items.as_slice() {
                faces[a].neighbours[i] = Some(Crossing { edge: i, next: b, entry: j });
                faces[b].neighbours[j] = Some(Crossing { edge: j, next: a, entry: i });
            }
        }
        Ok(Self { faces, first, cycles, owners })
    }

    fn cycle(&self, face: usize) -> &Cycle<'a> {
        &self.cycles[face - self.first]
    }
}

impl Contour {
    /// Keep the request's patch order, including patches refused by the exact evaluator.
    pub fn from_facts(patches: &[PatchFacts]) -> Result<Self, String> {
        let mut faces = Vec::with_capacity(patches.iter().map(|p| p.faces.len()).sum());
        let mut runs = Vec::new();
        let mut notes = Outcomes::default();
        let mut ids = HashSet::with_capacity(patches.len());
        for source in patches {
            if !ids.insert(source.id) {
                return Err("PREVIEW_CONTOUR_SEED_INVALID".into());
            }
            let patch = Patch::append(source, &mut faces)?;
            patch.chain(source, &mut runs, &mut notes);
        }
        let outcomes = vec![
            ("PREVIEW_SIDE_WITHOUT_FACE".into(), notes.missing),
            ("PREVIEW_DEGENERATE_SIDE".into(), notes.degenerate),
            ("PREVIEW_CORNER_WITHOUT_FAN".into(), notes.broken),
        ];
        Ok(Self { faces, runs, outcomes, step_limit: MARCH_STEP_LIMIT, straight_sine: STRAIGHT_SINE })
    }

    pub fn has_runs(&self) -> bool {
        !self.runs.is_empty()
    }

    /// The modal pivot weights every endpoint of every side, including both sides of a seam.
    pub fn chain_centroid(&self) -> Option<Point> {
        let mut total = [0.0; 3];
        let mut count = 0usize;
        for side in self.runs.iter().flat_map(|run| &run.sides) {
            for point in [side.start, side.end] {
                total = std::array::from_fn(|i| total[i] + point[i]);
                count += 1;
            }
        }
        (count > 0).then(|| total.map(|value| value / count as f64))
    }
}
