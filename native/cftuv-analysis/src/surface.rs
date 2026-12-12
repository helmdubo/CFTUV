//! Source polygons and their ordered BMesh loop triangles. Vertex, edge and face
//! IDs are source rows even for a slice. Only triangle IDs are local to a slice.

use crate::{InvalidSource, SourceBuffers};

mod tessellate;
pub(crate) mod vector;
use vector::{cross, newell, normalize, sub};

#[derive(Clone, Debug, PartialEq)]
pub struct PatchSurface {
    pub vertices: Vec<SourceVertex>,
    pub edges: Vec<SourceEdge>,
    pub faces: Vec<SourceFace>,
    pub triangles: Vec<SurfaceTriangle>,
}

#[derive(Clone, Debug, PartialEq)]
pub struct SourceVertex {
    pub vertex_id: usize,
    pub position: [f64; 3],
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct SourceEdge {
    pub edge_id: usize,
    pub vertex_ids: [usize; 2],
    pub source_face_ids: Vec<usize>,
}

#[derive(Clone, Debug, PartialEq)]
pub struct SourceFace {
    pub face_id: usize,
    pub patch_id: usize,
    pub vertex_cycle: Vec<usize>,
    pub edge_cycle: Vec<usize>,
    pub polygon_normal: [f64; 3],
    pub triangle_ids: Vec<usize>,
}

#[derive(Clone, Debug, PartialEq)]
pub struct SurfaceTriangle {
    pub triangle_id: usize,
    pub source_face_id: usize,
    pub vertex_ids: [usize; 3],
    /// Indexed by the opposite vertex. Polygon diagonals have no physical ID.
    pub physical_edge_ids: [Option<usize>; 3],
    pub triangle_normal: [f64; 3],
}

/// BMFace.normal for a validated source cycle. Preserve the f32 subtraction
/// order (including signed zeros) and start Newell with the closing edge.
pub fn polygon_normal(positions: &[[f32; 3]], cycle: &[i32]) -> [f32; 3] {
    let point = |i: i32| positions[i as usize];
    let normal = match *cycle {
        [a, b, c] => cross(sub(point(a), point(b)), sub(point(b), point(c))),
        [a, b, c, d] => cross(sub(point(a), point(c)), sub(point(b), point(d))),
        [.., last] => newell(positions, last, cycle.iter().copied()),
        [] => return [0.0; 3],
    };
    normalize(normal)
}

// The host computes triangle normals independently in Python binary64,
// even on a triangular source face. Exponentiation rounds differently from
// dividing by sqrt on some inputs.
fn triangle_normal(positions: &[[f32; 3]], ids: [usize; 3]) -> [f64; 3] {
    let [a, b, c] = ids.map(|v| positions[v].map(f64::from));
    let [x, y, z] = [0, 1, 2].map(|i| b[i] - a[i]);
    let [u, v, w] = [0, 1, 2].map(|i| c[i] - a[i]);
    let normal = [y * w - z * v, z * u - x * w, x * v - y * u];
    let squared = normal.iter().map(|v| v * v).sum::<f64>();
    if squared <= 0.0 {
        return [0.0; 3];
    }
    let scale = squared.powf(-0.5);
    normal.map(|v| v * scale)
}

fn endpoints(a: usize, b: usize) -> [usize; 2] {
    [a.min(b), a.max(b)]
}

/// Build the surface of the faces mapped to a patch, in source order.
/// Both input tables cover the whole mesh, including unrequested rows.
pub fn build(
    source: SourceBuffers<'_>,
    face_to_patch: &[Option<usize>],
    loop_edges: &[usize],
) -> Result<PatchSurface, InvalidSource> {
    build_with_sections(
        source,
        face_to_patch,
        loop_edges,
        source.positions.len() / 3,
    )
}

pub(crate) fn build_with_sections(
    source: SourceBuffers<'_>,
    face_to_patch: &[Option<usize>],
    loop_edges: &[usize],
    original_vertices: usize,
) -> Result<PatchSurface, InvalidSource> {
    source.validate()?;
    if face_to_patch.len() != source.face_sizes.len() {
        return Err(InvalidSource::FaceCount);
    }
    if loop_edges.len() != source.loop_vertices.len() {
        return Err(InvalidSource::EdgeCount);
    }
    let positions = source.positions.as_chunks::<3>().0;
    let pairs = source.edge_vertices.as_chunks::<2>().0;
    let mut incident = vec![Vec::new(); pairs.len()];
    let mut last_face = vec![None; positions.len()];
    let mut triangles = Vec::new();
    let mut faces = Vec::new();
    let mut cuts = Vec::new();
    for (face_id, &patch) in face_to_patch.iter().enumerate() {
        let Some(patch_id) = patch else { continue };
        let start = source.face_starts[face_id] as usize;
        let end = start + source.face_sizes[face_id] as usize;
        let cycle = &source.loop_vertices[start..end];
        let edges = &loop_edges[start..end];
        for (i, &edge) in edges.iter().enumerate() {
            let a = cycle[i] as usize;
            let b = cycle[(i + 1) % cycle.len()] as usize;
            let &[u, v] = pairs
                .get(edge)
                .ok_or(InvalidSource::MissingEdge(start + i))?;
            if endpoints(a, b) != endpoints(u as usize, v as usize) {
                return Err(InvalidSource::MissingEdge(start + i));
            }
            if last_face[a].replace(face_id) == Some(face_id) {
                return Err(InvalidSource::RepeatedVertex(face_id));
            }
            if !positions[a].iter().all(|v| v.is_finite()) {
                return Err(InvalidSource::NonFinitePosition(a));
            }
            incident[edge].push(face_id);
        }
        cuts.clear();
        let normal = if positions.len() > original_vertices
            && cycle.iter().any(|&v| v as usize >= original_vertices)
            && cycle
                .iter()
                .zip(cycle.iter().cycle().skip(1))
                .all(|(&a, &b)| {
                    (a as usize) < original_vertices || (b as usize) < original_vertices
                }) {
            tessellate::subdivide(positions, cycle, original_vertices, &mut cuts)
                .ok_or(InvalidSource::Tessellation(face_id))?
        } else {
            let normal = polygon_normal(positions, cycle);
            if !normal.iter().all(|v| v.is_finite()) {
                return Err(InvalidSource::Tessellation(face_id));
            }
            tessellate::fill(positions, cycle, normal, &mut cuts);
            normal
        };
        let first = triangles.len();
        for &cut in &cuts {
            let vertex_ids = cut.map(|i| cycle[i] as usize);
            let physical_edge_ids = [0, 1, 2].map(|i| {
                let a = cut[(i + 1) % 3];
                let b = cut[(i + 2) % 3];
                ((a + 1) % cycle.len() == b).then_some(edges[a])
            });
            triangles.push(SurfaceTriangle {
                triangle_id: triangles.len(),
                source_face_id: face_id,
                vertex_ids,
                physical_edge_ids,
                triangle_normal: triangle_normal(positions, vertex_ids),
            });
        }
        faces.push(SourceFace {
            face_id,
            patch_id,
            vertex_cycle: cycle.iter().map(|&id| id as usize).collect(),
            edge_cycle: edges.to_vec(),
            polygon_normal: normal.map(f64::from),
            triangle_ids: (first..triangles.len()).collect(),
        });
    }
    let vertices = last_face
        .into_iter()
        .enumerate()
        .filter(|(_, face)| face.is_some())
        .map(|(vertex_id, _)| SourceVertex {
            vertex_id,
            position: positions[vertex_id].map(f64::from),
        })
        .collect();
    let edges = incident
        .into_iter()
        .enumerate()
        .filter(|(_, faces)| !faces.is_empty())
        .map(|(edge_id, source_face_ids)| {
            let [a, b] = pairs[edge_id];
            SourceEdge {
                edge_id,
                vertex_ids: endpoints(a as usize, b as usize),
                source_face_ids,
            }
        })
        .collect();
    Ok(PatchSurface {
        vertices,
        edges,
        faces,
        triangles,
    })
}
