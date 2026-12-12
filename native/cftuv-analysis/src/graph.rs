//! Analysis facts in source row space. Patch and loop IDs are vector offsets.
//! Only positions are shared with the surface, addressed by source vertex ID.

use crate::{surface::PatchSurface, SourceRevision};
use std::collections::BTreeMap;

#[derive(Debug, PartialEq)]
pub struct AnalysisBundle {
    pub source_revision: SourceRevision,
    pub patch_graph: PatchGraph,
    pub patch_surface: PatchSurface,
}

#[derive(Debug, PartialEq)]
pub struct PatchGraph {
    pub nodes: Vec<PatchNode>,
    /// Indexed by source face. Faces outside this analysis have no owner.
    pub face_to_patch: Vec<Option<usize>>,
    pub edges: BTreeMap<(usize, usize), SeamEdge>,
    /// One anchor per physical vertex, including distinct sectors of a self seam.
    pub junctions: BTreeMap<usize, Junction>,
}

#[derive(Debug, PartialEq)]
pub struct PatchNode {
    pub patch_id: usize,
    /// DFS order is significant for boundary anchors and equal-score basis choices.
    pub face_indices: Vec<usize>,
    pub centroid: [f32; 3],
    pub normal: [f32; 3],
    pub area: f64,
    pub perimeter: f64,
    pub basis_u: [f32; 3],
    pub basis_v: [f32; 3],
    pub patch_type: PatchType,
    pub world_facing: WorldFacing,
    pub boundary_loops: Vec<BoundaryLoop>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PatchType {
    Wall,
    Floor,
    Slope,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum WorldFacing {
    Up,
    Down,
    Side,
}

#[derive(Debug, PartialEq)]
pub struct SeamEdge {
    pub shared_length: f64,
    pub shared_vert_indices: Vec<usize>,
    pub longest_edge_verts: [usize; 2],
    pub longest_edge_length: f64,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LoopKind {
    /// A passive strip neighbour has no propagation field to orient.
    Inactive,
    Outer,
    Hole,
}

impl LoopKind {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Inactive => "INACTIVE",
            Self::Outer => "OUTER",
            Self::Hole => "HOLE",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LoopClassification {
    Inactive,
    SingleBoundary,
    ProjectedNesting,
    InteriorSelfSeam,
    BlenderConformal,
}

#[derive(Debug, PartialEq)]
pub struct BoundaryLoop {
    pub vert_indices: Vec<usize>,
    pub edge_indices: Vec<usize>,
    pub side_face_indices: Vec<usize>,
    pub kind: LoopKind,
    pub depth: usize,
    pub classification: LoopClassification,
    pub chains: Vec<BoundaryChain>,
    pub corners: Vec<BoundaryCorner>,
    /// Common refinement across the entire source, before request filtering.
    pub normalized_chains: Vec<NormalizedChain>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Neighbor {
    Patch(usize),
    MeshBorder,
    SeamSelf,
}

impl Neighbor {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Patch(_) => "PATCH",
            Self::MeshBorder => "MESH_BORDER",
            Self::SeamSelf => "SEAM_SELF",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FrameRole {
    Horizontal,
    Vertical,
    Free,
}

#[derive(Debug, PartialEq)]
pub struct BoundaryChain {
    pub neighbor: Neighbor,
    pub is_closed: bool,
    pub vert_indices: Vec<usize>,
    pub edge_indices: Vec<usize>,
    /// Open chains also carry the face of the outgoing side at their endpoint.
    pub side_face_indices: Vec<usize>,
    pub side_face_normals: Vec<[f32; 3]>,
    pub start_loop_index: usize,
    pub end_loop_index: usize,
    pub start_corner_index: Option<usize>,
    pub end_corner_index: Option<usize>,
    pub frame_role: FrameRole,
    pub dihedral_segment_pairs: Vec<DihedralSegmentPair>,
    pub dihedral_convexity: f64,
}

#[derive(Debug, PartialEq)]
pub struct DihedralSegmentPair {
    pub segment_index: usize,
    pub edge_index: usize,
    pub owner_face_index: usize,
    pub neighbor_face_index: usize,
    pub owner_normal: [f32; 3],
    pub neighbor_normal: [f32; 3],
    pub convexity: f64,
}

#[derive(Debug, PartialEq, Eq)]
pub struct NormalizedChain {
    pub source_chain_index: usize,
    pub source_segment_index: usize,
    pub source_is_closed: bool,
    pub neighbor: Neighbor,
    pub is_closed: bool,
    pub vert_indices: Vec<usize>,
    pub edge_indices: Vec<usize>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CornerKind {
    Junction,
    Geometric,
}

#[derive(Debug, PartialEq)]
pub struct BoundaryCorner {
    pub loop_vert_index: usize,
    pub vert_index: usize,
    pub prev_chain_index: usize,
    pub next_chain_index: usize,
    pub corner_kind: CornerKind,
    pub turn_angle_deg: f64,
    pub wedge_face_indices: Vec<usize>,
    pub wedge_normal: [f32; 3],
    pub wedge_normal_valid: bool,
}

#[derive(Debug, Default, PartialEq, Eq)]
pub struct Junction {
    pub corner_refs: Vec<CornerRef>,
    pub chain_refs: Vec<ChainRef>,
}

#[derive(Debug, PartialEq, Eq)]
pub struct CornerRef {
    pub patch_id: usize,
    pub loop_index: usize,
    pub corner_index: usize,
}

#[derive(Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct ChainRef {
    pub patch_id: usize,
    pub loop_index: usize,
    pub chain_index: usize,
}

impl PatchGraph {
    pub(crate) fn collect_junctions(&mut self) {
        for node in &self.nodes {
            let patch_id = node.patch_id;
            for (loop_index, boundary) in node.boundary_loops.iter().enumerate() {
                for (corner_index, corner) in boundary.corners.iter().enumerate() {
                    let junction = self.junctions.entry(corner.vert_index).or_default();
                    junction.corner_refs.push(CornerRef {
                        patch_id,
                        loop_index,
                        corner_index,
                    });
                    for chain_index in [corner.prev_chain_index, corner.next_chain_index] {
                        junction.chain_refs.push(ChainRef {
                            patch_id,
                            loop_index,
                            chain_index,
                        });
                    }
                }
            }
        }
        for junction in self.junctions.values_mut() {
            junction.chain_refs.sort_unstable();
            junction.chain_refs.dedup();
        }
    }
}
