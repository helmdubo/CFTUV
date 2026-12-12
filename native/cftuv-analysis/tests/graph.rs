use cftuv_analysis::{
    analyze, AnalysisBundle, CornerKind, FrameRole, InvalidSource, LoopClassification, LoopKind,
    Neighbor, SourceBuffers,
};
use std::collections::BTreeMap;

// Number the edges in the insertion order of the Blender grid fixtures,
// starting with the closing edge of each polygon. Include unused source rows.
#[derive(Default)]
struct Source {
    positions: Vec<[f32; 3]>,
    edges: Vec<[i32; 2]>,
    seams: Vec<u8>,
    cycles: Vec<i32>,
    starts: Vec<i32>,
    sizes: Vec<i32>,
}

impl Source {
    fn new(points: Vec<[f32; 3]>, faces: &[[i32; 4]], seams: &[[i32; 2]]) -> Self {
        let mut source = Self {
            positions: points,
            ..Self::default()
        };
        let mut ids = BTreeMap::new();
        for cycle in faces {
            source.starts.push(source.cycles.len() as i32);
            source.sizes.push(cycle.len() as i32);
            let mut a = cycle[3];
            for &b in cycle {
                let pair = [a.min(b), a.max(b)];
                let id = ids.len();
                if ids.insert(pair, id).is_none() {
                    source.edges.push(pair);
                    source.seams.push(u8::from(seams.contains(&pair)));
                }
                source.cycles.push(b);
                a = b;
            }
        }
        source
    }

    fn grid(skip: Option<i32>, seams: &[[i32; 2]]) -> Self {
        let points = (0..25)
            .map(|i| [(i % 5) as f32, (i / 5) as f32, 0.])
            .collect();
        let faces: Vec<_> = (0..20)
            .filter(|i| i % 5 < 4 && Some(*i) != skip)
            .map(|i| [i, i + 1, i + 6, i + 5])
            .collect();
        Self::new(points, &faces, seams)
    }

    fn tube(cut: bool, top: f32) -> Self {
        let ring = [[-1., -1.], [1., -1.], [1., 1.], [-1., 1.]];
        let mut points = ring.map(|[x, y]| [x, y, 0.]).to_vec();
        points.extend(ring.map(|[x, y]| [x * top, y * top, 1.]));
        let seams: &[[i32; 2]] = if cut { &[[0, 4]] } else { &[] };
        Self::new(
            points,
            &[[0, 1, 5, 4], [1, 2, 6, 5], [2, 3, 7, 6], [3, 0, 4, 7]],
            seams,
        )
    }

    fn rows(&self) -> SourceBuffers<'_> {
        SourceBuffers {
            positions: self.positions.as_flattened(),
            edge_vertices: self.edges.as_flattened(),
            edge_seams: &self.seams,
            loop_vertices: &self.cycles,
            face_starts: &self.starts,
            face_sizes: &self.sizes,
        }
    }
    fn bundle(&self) -> AnalysisBundle {
        analyze(self.rows(), "grid", None).unwrap()
    }
}

#[test]
fn bmesh_dfs_and_scope_keep_physical_rows_and_requested_seed_order() {
    let source = Source::grid(None, &[[2, 7], [7, 12], [12, 17], [17, 22]]);
    let scope = [10, 9, 6, 5, 10, -4, 55];
    let result = analyze(source.rows(), "partial", Some(&scope)).unwrap();
    let graph = &result.patch_graph;
    assert_eq!(graph.nodes.len(), 2);
    assert_eq!(graph.nodes[0].face_indices, [10, 6]);
    assert_eq!(graph.nodes[1].face_indices, [9, 5]);
    assert_eq!(graph.face_to_patch[11], None);
    assert_eq!(graph.face_to_patch[6], Some(0));
    let [a, b] = [0, 1].map(|id| &graph.nodes[id].boundary_loops[0]);
    assert_eq!(a.vert_indices, [13, 18, 17, 12, 7, 8]);
    assert_eq!(b.vert_indices, [12, 17, 16, 11, 6, 7]);
    assert_eq!(a.chains[0].vert_indices, [17, 12, 7]);
    assert_eq!(b.chains[3].vert_indices, [7, 12, 17]);
    assert_eq!(a.chains[0].neighbor, Neighbor::Patch(1));
    assert_eq!(a.chains[1].neighbor, Neighbor::MeshBorder);
    assert_eq!(a.chains[0].side_face_indices, [10, 6, 6]);
    assert_eq!(a.chains[0].side_face_normals, [[0., 0., 1.]; 2]);
    let seam = &graph.edges[&(0, 1)];
    assert_eq!(seam.shared_vert_indices, [7, 12, 17]);
    assert_eq!(seam.shared_length, 2.);
    assert_eq!(
        result
            .patch_surface
            .faces
            .iter()
            .map(|f| f.face_id)
            .collect::<Vec<_>>(),
        [5, 6, 9, 10]
    );
    let empty = analyze(source.rows(), "empty", Some(&[])).unwrap();
    assert!(empty.patch_graph.nodes.is_empty());
    assert!(empty.patch_surface.faces.is_empty());
    assert!(empty.patch_graph.face_to_patch.iter().all(Option::is_none));
}

#[test]
fn a_closed_hole_and_its_split_neighbor_share_the_same_refinement() {
    let source = Source::grid(None, &[[6, 7], [7, 12], [11, 12], [6, 11]]);
    let bundle = source.bundle();
    let g = &bundle.patch_graph;
    assert_eq!(
        g.nodes[0].face_indices,
        [0, 4, 8, 12, 13, 14, 15, 11, 7, 6, 2, 3, 10, 9, 1]
    );
    let hole = &g.nodes[0].boundary_loops[1];
    assert_eq!(hole.kind, LoopKind::Hole);
    assert_eq!(hole.depth, 1);
    assert_eq!(hole.vert_indices, [6, 11, 12, 7]);
    assert_eq!(hole.chains.len(), 1);
    assert!(hole.chains[0].is_closed);
    assert_eq!(hole.chains[0].start_corner_index, None);
    assert_eq!(hole.corners.len(), 4);
    assert!(hole
        .corners
        .iter()
        .all(|c| c.corner_kind == CornerKind::Geometric
            && c.prev_chain_index == 0
            && c.next_chain_index == 0
            && c.wedge_face_indices.is_empty()));
    let inside = &g.nodes[1].boundary_loops[0];
    assert_eq!(inside.chains.len(), 4);
    assert_eq!(inside.corners[0].wedge_face_indices, [5]);
    assert_eq!(hole.normalized_chains.len(), 4);
    for (i, c) in hole.normalized_chains.iter().enumerate() {
        let opposite = &inside.normalized_chains[3 - i];
        assert!(c.source_is_closed && !c.is_closed);
        assert_eq!((c.source_chain_index, c.source_segment_index), (0, i));
        assert_eq!(c.edge_indices, opposite.edge_indices);
        assert_eq!(
            c.vert_indices,
            [opposite.vert_indices[1], opposite.vert_indices[0]]
        );
        assert_eq!(opposite.source_chain_index, 3 - i);
    }
    let anchor = &g.junctions[&6];
    assert_eq!(anchor.corner_refs.len(), 2);
    assert_eq!(anchor.chain_refs.len(), 3);
    assert_eq!(anchor.corner_refs[1].patch_id, 1);
}

#[test]
fn sector_follows_owner_faces_across_interior_edges_in_boundary_order() {
    let source = Source::grid(Some(6), &[[3, 8], [8, 13]]);
    let result = source.bundle();
    let node = &result.patch_graph.nodes[0];
    let border = &node.boundary_loops[0];
    let slit = &border.chains[0];
    assert_eq!(slit.neighbor, Neighbor::SeamSelf);
    assert_eq!(slit.vert_indices, [3, 8, 13, 8, 3]);
    assert_eq!(slit.side_face_indices, [2, 5, 6, 3, 3]);
    assert_eq!(slit.frame_role, FrameRole::Vertical);
    assert_eq!(slit.dihedral_segment_pairs[0].neighbor_face_index, 3);
    assert_eq!(slit.dihedral_segment_pairs[3].neighbor_face_index, 2);
    let hole = &node.boundary_loops[1];
    assert_eq!(hole.kind, LoopKind::Hole);
    let c = &hole.corners[0];
    assert_eq!(c.vert_index, 6);
    assert_eq!((c.prev_chain_index, c.next_chain_index), (3, 0));
    assert_eq!(c.wedge_face_indices, [1, 0, 4]);
    assert_eq!(c.wedge_normal, [0., 0., 1.]);
    assert!(c.wedge_normal_valid);
    assert_eq!(hole.chains[3].end_corner_index, Some(0));
    assert_eq!(hole.chains[0].start_corner_index, Some(0));
}

#[test]
fn an_internal_seam_is_a_paired_zero_area_ring() {
    let source = Source::grid(None, &[[7, 12], [12, 17]]);
    let result = source.bundle();
    let patch = &result.patch_graph.nodes[0];
    let slit = &patch.boundary_loops[1];
    assert_eq!(slit.classification, LoopClassification::InteriorSelfSeam);
    assert_eq!(slit.kind, LoopKind::Hole);
    assert_eq!(slit.vert_indices, [12, 7, 12, 17]);
    assert_eq!(slit.chains[0].neighbor, Neighbor::SeamSelf);
    assert_eq!(slit.edge_indices[0], slit.edge_indices[1]);
    assert_eq!(slit.edge_indices[2], slit.edge_indices[3]);
    assert_eq!(slit.normalized_chains.len(), 1);
    assert!(slit.normalized_chains[0].is_closed);
}

#[test]
fn a_cut_cylinder_has_two_directed_uses_inside_one_patch() {
    let source = Source::tube(true, 1.);
    let result = source.bundle();
    let graph = &result.patch_graph;
    assert_eq!(graph.nodes.len(), 1);
    assert!(graph.edges.is_empty());
    let boundary = &graph.nodes[0].boundary_loops[0];
    let uses: Vec<_> = boundary
        .normalized_chains
        .iter()
        .filter(|c| c.neighbor == Neighbor::SeamSelf)
        .collect();
    assert_eq!(uses.len(), 2);
    assert_eq!(uses[0].edge_indices, uses[1].edge_indices);
    assert_eq!(uses[0].vert_indices, [0, 4]);
    assert_eq!(uses[1].vert_indices, [4, 0]);
    assert_ne!(uses[0].source_chain_index, uses[1].source_chain_index);
    assert_eq!(graph.junctions[&0].corner_refs.len(), 2);
}

#[test]
fn a_flared_tube_uses_the_ring_orientation_instead_of_trace_order() {
    for (top, kinds) in [
        (0.5, [LoopKind::Outer, LoopKind::Hole]),
        (2., [LoopKind::Hole, LoopKind::Outer]),
    ] {
        let output = Source::tube(false, top).bundle();
        let rings = &output.patch_graph.nodes[0].boundary_loops;
        assert_eq!([rings[0].kind, rings[1].kind], kinds);
    }
}

#[test]
fn malformed_connectivity_never_fabricates_a_physical_edge_or_an_owner_fan() {
    let source = Source::grid(None, &[]);
    let mut damaged = source.edges.clone();
    damaged[2] = damaged[0];
    assert_eq!(
        analyze(
            SourceBuffers {
                edge_vertices: damaged.as_flattened(),
                ..source.rows()
            },
            "",
            None
        ),
        Err(InvalidSource::DuplicateEdge(2))
    );
    damaged[2] = [0, 24];
    assert!(matches!(
        analyze(
            SourceBuffers {
                edge_vertices: damaged.as_flattened(),
                ..source.rows()
            },
            "",
            None
        ),
        Err(InvalidSource::MissingEdge(_))
    ));
    let reversed = Source::new(source.positions.clone(), &[[0, 1, 6, 5], [6, 7, 2, 1]], &[]);
    assert!(matches!(
        analyze(reversed.rows(), "", None),
        Err(InvalidSource::InconsistentWinding(_))
    ));
    let fan = Source::new(
        source.positions,
        &[[0, 1, 6, 5], [1, 2, 7, 6], [1, 8, 9, 6]],
        &[],
    );
    assert!(matches!(
        analyze(fan.rows(), "", None),
        Err(InvalidSource::NonManifoldEdge(_))
    ));
}

#[test]
fn only_ambiguous_patches_request_one_batch_of_conformal_ring_depths() {
    let mut points = Vec::new();
    let mut faces = Vec::new();
    for (offset, top) in [(0., 1.), (6., 0.5), (12., 1.)] {
        let cylinder = Source::tube(false, top);
        let base = points.len() as i32;
        points.extend(
            cylinder
                .positions
                .iter()
                .map(|&[x, y, z]| [x + offset, y, z]),
        );
        faces.extend(
            cylinder
                .cycles
                .as_chunks::<4>()
                .0
                .iter()
                .map(|cycle| cycle.map(|v| base + v)),
        );
    }
    let source = Source::new(points, &faces, &[]);
    let result = cftuv_analysis::analyze_with_classifier(source.rows(), "tube", None, |requests| {
        assert_eq!(requests.len(), 2);
        assert_eq!(requests[0].patch_id, 0);
        assert_eq!(requests[1].patch_id, 2);
        assert_eq!(requests[1].face_indices, [8, 11, 10, 9]);
        assert_eq!(requests[1].loops[0].vert_indices, [16, 17, 18, 19]);
        assert_eq!(requests[1].loops[1].side_face_indices, [8, 11, 10, 9]);
        assert!(requests[1]
            .loops
            .iter()
            .all(|ring| ring.chains.is_empty() && ring.corners.is_empty()));
        Ok(vec![vec![1, 0], vec![0, 1]])
    })
    .unwrap();
    let g = &result.patch_graph;
    assert_eq!(g.nodes[0].boundary_loops[0].kind, LoopKind::Hole);
    assert_eq!(
        g.nodes[0].boundary_loops[0].classification,
        LoopClassification::BlenderConformal
    );
    assert_eq!(
        g.nodes[1].boundary_loops[0].classification,
        LoopClassification::ProjectedNesting
    );
    assert_eq!(g.nodes[2].boundary_loops[0].kind, LoopKind::Outer);
    assert_eq!(g.nodes[2].boundary_loops[1].depth, 1);
    let ordinary = Source::grid(Some(6), &[]);
    cftuv_analysis::analyze_with_classifier(ordinary.rows(), "ring", None, |_| {
        panic!("ordinary ring needs no callback")
    })
    .unwrap();
}

#[test]
fn uncertain_loop_depths_require_a_total_valid_reply_before_publishing_any_chain() {
    let source = Source::tube(false, 1.);
    assert_eq!(
        analyze(source.rows(), "tube", None),
        Err(InvalidSource::UnprovenLoopClassification(0))
    );
    for rows in [
        vec![],
        vec![vec![]],
        vec![vec![0]],
        vec![vec![0, 0]],
        vec![vec![1, 1]],
        vec![vec![0, 2]],
        vec![vec![0, 1, 1]],
        vec![vec![0, 1], vec![1, 0]],
    ] {
        assert_eq!(
            cftuv_analysis::analyze_with_classifier(source.rows(), "tube", None, |_| Ok(rows)),
            Err(InvalidSource::InvalidLoopClassification(0))
        );
    }
}

#[test]
fn strip_neighbors_retain_their_chains_but_only_receiving_tubes_need_uv_depths() {
    let source = Source::tube(false, 1.);
    let surface =
        cftuv_analysis::strip_surface::StripSurface::new(source.rows(), &[], &[], &[]).unwrap();
    let unused = surface
        .analyze("tube", &[], |_| panic!("passive tube"))
        .unwrap();
    for ring in &unused.patch_graph.nodes[0].boundary_loops {
        assert_eq!(ring.kind, LoopKind::Inactive);
        assert_eq!(ring.classification, LoopClassification::Inactive);
        assert!(!ring.normalized_chains.is_empty());
    }
    let edge = source.edges.iter().position(|e| *e == [0, 1]).unwrap() as i64;
    assert_eq!(
        surface.analyze("tube", &[edge], |_| Ok(vec![vec![0, 0]])),
        Err(InvalidSource::InvalidLoopClassification(0))
    );
    let active = surface
        .analyze("tube", &[edge], |_| Ok(vec![vec![0, 1]]))
        .unwrap();
    assert_eq!(active.source_revision, unused.source_revision);
    assert_eq!(
        active.patch_graph.nodes[0].boundary_loops[1].kind,
        LoopKind::Hole
    );
}
