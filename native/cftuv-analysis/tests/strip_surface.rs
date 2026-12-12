use cftuv_analysis::{analyze, strip_surface::StripSurface, SourceBuffers};

fn profile() -> SourceBuffers<'static> {
    // A panel and two bevel quads share the edges on which we need midpoints.
    SourceBuffers {
        positions: &[
            0., 0., 0., 0., 2., 0., 1., 0., 0., 1., 2., 0., 2., 0., 0., 2., 2., 0., 3., 0., 0., 3.,
            2., 0.,
        ],
        edge_vertices: &[0, 1, 2, 3, 4, 5, 6, 7, 0, 2, 1, 3, 2, 4, 3, 5, 4, 6, 5, 7],
        edge_seams: &[0, 0, 0, 0, 0, 0, 1, 1, 1, 1],
        loop_vertices: &[0, 2, 3, 1, 2, 4, 5, 3, 4, 6, 7, 5],
        face_starts: &[0, 4, 8],
        face_sizes: &[4, 4, 4],
    }
}

#[test]
fn section_midpoints_are_shared_and_only_active_half_edges_start_fronts() {
    let original = profile();
    let surface =
        StripSurface::new(original, &[1, 3], &[6, 7, 8, 9], &[(1, 1, 2), (2, 2, 3)]).unwrap();
    let projected = surface.source();
    assert_eq!(projected.positions.len() / 3, 11);
    assert_eq!(projected.face_sizes, &[5, 4, 4, 4, 4]);
    assert_eq!(
        projected.edge_seams,
        &[0, 1, 0, 1, 0, 0, 0, 0, 0, 0, 1, 0, 1, 1, 1]
    );
    assert_eq!(surface.active_edges(&[1, 3]), [1, 3, 10, 12]);
    assert_eq!(surface.original_face(3), 1);
    assert_eq!(surface.original_face(4), 2);
    assert_eq!(original.edge_seams, &[0, 0, 0, 0, 0, 0, 1, 1, 1, 1]);
    let graph = analyze(projected, "test", None).unwrap().patch_graph;
    assert_eq!(graph.nodes.len(), 3);
    let panel = &graph.nodes[0].boundary_loops[0];
    let (verts, edges, faces) = surface.host_loop(panel).unwrap();
    assert_eq!(verts.len(), 4);
    assert!(verts.iter().all(|&i| i < 4));
    assert_eq!(faces, [0; 4]);
    assert!(edges.contains(&1));
}

#[test]
fn invalid_or_conflicting_edits_never_reach_analysis() {
    let base = profile();
    assert!(StripSurface::new(base, &[1], &[1], &[]).is_err());
    for section in [(3, 1, 2), (1, 1, 3), (1, 1, 6), (1, 1, 1), (1, 1, 99)] {
        assert!(StripSurface::new(base, &[], &[], &[section]).is_err());
    }
    assert!(StripSurface::new(base, &[], &[], &[(1, 1, 2), (1, 1, 2)]).is_err());
}

#[test]
fn crossing_sections_share_a_single_center_and_keep_face_provenance() {
    let base = profile();
    let surface = StripSurface::new(base, &[1, 2], &[], &[(1, 1, 2), (1, 7, 6)]).unwrap();
    let mesh = surface.source();
    assert_eq!(mesh.face_sizes, &[5, 4, 5, 4, 4, 4]);
    let center = mesh.positions.len() / 3 - 1;
    assert_eq!(&mesh.positions[center * 3..], &[1.5, 1., 0.]);
    assert_eq!(
        mesh.loop_vertices
            .iter()
            .filter(|&&v| v == center as i32)
            .count(),
        4
    );
    assert_eq!(surface.active_edges(&[1, 2]), [1, 2, 10, 11]);
    for i in [1, 3, 4, 5] {
        assert_eq!(surface.original_face(i), 1);
    }
    assert_eq!(
        analyze(mesh, "crossing", None)
            .unwrap()
            .patch_graph
            .nodes
            .len(),
        6
    );
}

#[test]
fn virtual_sections_keep_a_warped_panels_diagonal_and_physical_edges() {
    let mut positions = profile().positions.to_vec();
    positions[11] = 0.25;
    let base = SourceBuffers {
        positions: &positions,
        ..profile()
    };
    let surface = StripSurface::new(base, &[1, 3], &[], &[(1, 1, 2), (2, 2, 3)]).unwrap();
    let bundle = surface
        .analyze("turn", &surface.active_edges(&[1, 3]), |_| {
            panic!("unexpected multi-loop patch")
        })
        .unwrap();
    let triangles = &bundle.patch_surface.triangles;
    let panel = &bundle.patch_surface.faces[0];
    assert_eq!(panel.triangle_ids.len(), 3);
    let mut physical = Vec::new();
    for &i in &panel.triangle_ids {
        let t = &triangles[i];
        assert!(t.triangle_normal[2] > 0.9);
        assert!(t.vertex_ids.contains(&0));
        physical.extend(t.physical_edge_ids.into_iter().flatten());
    }
    physical.sort_unstable();
    assert_eq!(physical, [0, 1, 4, 5, 10]);
    assert!(triangles.iter().any(|t| t.vertex_ids == [0, 3, 1]));
}
