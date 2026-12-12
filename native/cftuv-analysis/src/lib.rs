//! The flat Blender Mesh view used by analysis. Element IDs are row indices.

#![forbid(unsafe_code)]

use sha2::{Digest, Sha256};
use std::fmt::{self, Write};

pub mod bevel;
mod chains;
mod classify;
mod corners;
mod geometry;
mod graph;
mod mesh;
mod partition;
mod roles;
pub mod strip_surface;
pub mod surface;

pub use classify::Unclassified;
pub use graph::*;

/// Build one immutable analysis across the requested faces. The full mesh
/// contributes to the revision. Scope order determines flood-fill seeds.
/// Normalization runs before any request selects a subset of patch domains.
pub fn analyze(
    source: SourceBuffers<'_>,
    name: &str,
    scope: Option<&[i32]>,
) -> Result<AnalysisBundle, InvalidSource> {
    analyze_with_classifier(source, name, scope, |missing| {
        Err(InvalidSource::UnprovenLoopClassification(
            missing[0].patch_id,
        ))
    })
}

/// A multi-ring patch without a consistent projection needs Blender's
/// conformal loop classification. Such patches are requested together, at
/// most once per analysis. The response is in patch and loop request order.
pub fn analyze_with_classifier(
    source: SourceBuffers<'_>,
    name: &str,
    scope: Option<&[i32]>,
    classifier: impl FnOnce(&[Unclassified<'_>]) -> Result<Vec<Vec<usize>>, InvalidSource>,
) -> Result<AnalysisBundle, InvalidSource> {
    analyze_with_sections(
        source,
        source.positions.len() / 3,
        name,
        scope,
        None,
        classifier,
    )
}

/// Projected bevel sections share the ordinary graph and classifier. For
/// supporting faces retain the original tessellation up to edge subdivision.
fn analyze_with_sections(
    source: SourceBuffers<'_>,
    original_vertices: usize,
    name: &str,
    scope: Option<&[i32]>,
    rails: Option<strip_surface::StripRails<'_>>,
    classifier: impl FnOnce(&[Unclassified<'_>]) -> Result<Vec<Vec<usize>>, InvalidSource>,
) -> Result<AnalysisBundle, InvalidSource> {
    let source_revision = source.source_revision(name, scope)?;
    let mut mesh = mesh::Mesh::new(source)?;
    let patches = mesh.partition(scope)?;
    let patch_surface = surface::build_with_sections(
        source,
        &mesh.face_to_patch,
        &mesh.loop_edges,
        original_vertices,
    )?;
    let geometry = geometry::Geometry::new(&mesh, &patch_surface);
    let mut used = vec![false; source.loop_vertices.len()];
    let mut nodes = Vec::with_capacity(patches.len());
    let mut boundaries = Vec::with_capacity(patches.len());
    for (patch_id, faces) in patches.into_iter().enumerate() {
        let loops = mesh.boundaries(&faces, &mut used)?;
        let mut node = geometry.node(&mesh, patch_id, faces);
        node.boundary_loops = loops.iter().map(|s| mesh.boundary(s)).collect();
        nodes.push(node);
        boundaries.push(loops);
    }
    classify::resolve(
        &mesh,
        &geometry,
        &mut nodes,
        rails.map(|r| r.active),
        classifier,
    )?;
    for (node, loops) in nodes.iter_mut().zip(boundaries) {
        let basis = geometry::Basis {
            u: node.basis_u,
            v: node.basis_v,
        };
        for (sides, boundary) in loops.iter().zip(&mut node.boundary_loops) {
            chains::build(&mesh, &geometry, sides, boundary, basis, rails);
            corners::derive(&mesh, &geometry, sides, boundary, basis);
        }
    }
    let mut patch_graph = PatchGraph {
        nodes,
        edges: mesh.seams(),
        face_to_patch: mesh.face_to_patch,
        junctions: Default::default(),
    };
    patch_graph.collect_junctions();
    partition::normalize(&mut patch_graph, mesh.points)?;
    Ok(AnalysisBundle {
        source_revision,
        patch_graph,
        patch_surface,
    })
}

#[derive(Clone, Copy, Debug)]
pub struct SourceBuffers<'a> {
    pub positions: &'a [f32],
    pub edge_vertices: &'a [i32],
    pub edge_seams: &'a [u8],
    pub loop_vertices: &'a [i32],
    pub face_starts: &'a [i32],
    pub face_sizes: &'a [i32],
}

#[derive(Debug, PartialEq, Eq)]
pub struct SourceRevision {
    pub source_name: String,
    pub digest: String,
}

#[derive(Debug, PartialEq, Eq)]
pub enum InvalidSource {
    PositionCount,
    EdgeCount,
    EdgeVertex(usize),
    Seam(usize),
    FaceCount,
    LoopRange(usize),
    LoopVertex(usize),
    UnusedLoops,
    NonFinitePosition(usize),
    DuplicateEdge(usize),
    MissingEdge(usize),
    RepeatedVertex(usize),
    NonManifoldEdge(usize),
    InconsistentWinding(usize),
    InvalidBoundary(usize),
    UnprovenLoopClassification(usize),
    InvalidLoopClassification(usize),
    InvalidSeamPartition(usize),
    Tessellation(usize),
}

impl fmt::Display for InvalidSource {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "SOURCE_BUFFERS_INVALID:{self:?}")
    }
}

impl std::error::Error for InvalidSource {}

impl SourceBuffers<'_> {
    fn validate(&self) -> Result<(), InvalidSource> {
        let (points, tail) = self.positions.as_chunks::<3>();
        if !tail.is_empty() {
            return Err(InvalidSource::PositionCount);
        }
        let vertices = points.len();
        let (edges, tail) = self.edge_vertices.as_chunks::<2>();
        if !tail.is_empty() || edges.len() != self.edge_seams.len() {
            return Err(InvalidSource::EdgeCount);
        }
        for (id, pair) in edges.iter().enumerate() {
            if pair.iter().any(|&v| v < 0 || v as usize >= vertices) {
                return Err(InvalidSource::EdgeVertex(id));
            }
            if self.edge_seams[id] > 1 {
                return Err(InvalidSource::Seam(id));
            }
        }
        if self.face_starts.len() != self.face_sizes.len() {
            return Err(InvalidSource::FaceCount);
        }
        let mut next = 0;
        for (id, (&start, &size)) in self.face_starts.iter().zip(self.face_sizes).enumerate() {
            if start < 0
                || start as usize != next
                || size < 3
                || size as usize > self.loop_vertices.len() - next
            {
                return Err(InvalidSource::LoopRange(id));
            }
            next += size as usize;
        }
        if next != self.loop_vertices.len() {
            return Err(InvalidSource::UnusedLoops);
        }
        if let Some(id) = self
            .loop_vertices
            .iter()
            .position(|&v| v < 0 || v as usize >= vertices)
        {
            return Err(InvalidSource::LoopVertex(id));
        }
        Ok(())
    }

    /// The scope only changes the prefix. Even unrequested faces and loose edges
    /// contribute to the revision, as in analysis_surface.source_revision_from_bmesh.
    pub fn source_revision(
        &self,
        source_name: &str,
        face_indices: Option<&[i32]>,
    ) -> Result<SourceRevision, InvalidSource> {
        self.validate()?;
        let mut hash = Sha256::new();
        let mut text = String::from("scope:");
        let count = self.face_starts.len();
        let mut included = vec![face_indices.is_none(); count];
        for &id in face_indices.unwrap_or_default() {
            if let Some(bit) = included.get_mut(id as usize) {
                *bit = true;
            }
        }
        append_indices(&mut text, (0..count).filter(|&id| included[id]));
        hash.update(text.as_bytes());

        for (id, xyz) in self.positions.as_chunks::<3>().0.iter().enumerate() {
            text.clear();
            write!(text, "v:{id}:").unwrap();
            for (i, &value) in xyz.iter().enumerate() {
                append_python_hex(&mut text, value);
                text.push(if i == 2 { ';' } else { ',' });
            }
            hash.update(text.as_bytes());
        }
        for (id, pair) in self.edge_vertices.as_chunks::<2>().0.iter().enumerate() {
            let (a, b) = (pair[0].min(pair[1]), pair[0].max(pair[1]));
            text.clear();
            write!(text, "e:{id}:{a},{b}:seam={};", self.edge_seams[id]).unwrap();
            hash.update(text.as_bytes());
        }
        for (id, (&start, &size)) in self.face_starts.iter().zip(self.face_sizes).enumerate() {
            let start = start as usize;
            let cycle = &self.loop_vertices[start..start + size as usize];
            text.clear();
            write!(text, "f:{id}:").unwrap();
            append_indices(&mut text, cycle.iter());
            hash.update(text.as_bytes());
        }
        Ok(SourceRevision {
            source_name: source_name.to_owned(),
            digest: format!("{:x}", hash.finalize()),
        })
    }
}

fn append_indices(text: &mut String, indices: impl Iterator<Item = impl fmt::Display>) {
    for (position, id) in indices.enumerate() {
        if position != 0 {
            text.push(',');
        }
        write!(text, "{id}").unwrap();
    }
    text.push(';');
}

// Python float.hex() after reading a Blender float. Even the smallest nonzero
// binary32 subnormal becomes a normal binary64 value with 13 hex digits.
fn append_python_hex(text: &mut String, value: f32) {
    if value.is_nan() {
        text.push_str("nan");
        return;
    }
    if value.is_sign_negative() {
        text.push('-');
    }
    if value.is_infinite() {
        text.push_str("inf");
    } else if value == 0.0 {
        text.push_str("0x0.0p+0");
    } else {
        let bits = f64::from(value).to_bits();
        let exponent = ((bits >> 52) & 0x7ff) as i32 - 1023;
        let mantissa = bits & ((1 << 52) - 1);
        write!(text, "0x1.{mantissa:013x}p{exponent:+}").unwrap();
    }
}

#[cfg(test)]
mod tests;
