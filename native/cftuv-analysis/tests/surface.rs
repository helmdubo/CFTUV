use cftuv_analysis::surface::{build, PatchSurface};
use cftuv_analysis::{InvalidSource, SourceBuffers};

fn polygon(points: &[[f32; 3]]) -> PatchSurface {
    let n = points.len();
    let cycle: Vec<_> = (0..n as i32).collect();
    let edges: Vec<_> = (0..n)
        .flat_map(|i| [cycle[i], cycle[(i + 1) % n]])
        .collect();
    let source = SourceBuffers {
        positions: points.as_flattened(),
        edge_vertices: &edges,
        edge_seams: &vec![0; n],
        loop_vertices: &cycle,
        face_starts: &[0],
        face_sizes: &[n as i32],
    };
    build(source, &[Some(0)], &(0..n).collect::<Vec<_>>()).unwrap()
}

fn cuts(surface: &PatchSurface) -> Vec<[usize; 3]> {
    surface.triangles.iter().map(|t| t.vertex_ids).collect()
}

#[test]
fn bmesh_face_and_python_triangle_normals_have_distinct_precision() {
    let s = polygon(&[
        [0.024628919, -0.24317516, -1.2505345],
        [0.3943713, 0.4041416, 0.24212708],
        [-0.45783466, -0.33147553, 0.41163984],
    ]);
    assert_eq!(
        s.faces[0].polygon_normal.map(f64::to_bits),
        [
            0x3fe5_3751_a000_0000,
            0xbfe7_7254_c000_0000,
            0x3fc3_a688_8000_0000
        ]
    );
    assert_eq!(
        s.triangles[0].triangle_normal.map(f64::to_bits),
        [
            0x3fe5_3751_db04_0e60,
            0xbfe7_7254_f73e_3239,
            0x3fc3_a688_86bd_201f
        ]
    );
}

#[test]
fn concave_quads_choose_the_internal_diagonal_in_both_loop_orders() {
    let [a, b, c, d] = [[0., 0., 0.], [0., 2., 0.], [0., 0.3, 0.6], [0., 0., 2.]];
    let s = polygon(&[a, b, c, d]);
    assert_eq!(cuts(&s), [[0, 1, 2], [0, 2, 3]]);
    assert_eq!(s.triangles[0].physical_edge_ids, [Some(1), None, Some(0)]);
    assert_eq!(s.triangles[1].physical_edge_ids, [Some(2), Some(3), None]);
    let rotated = polygon(&[b, c, d, a]);
    assert_eq!(cuts(&rotated), [[0, 1, 3], [1, 2, 3]]);
    assert_eq!(
        rotated.triangles[0].physical_edge_ids,
        [None, Some(3), Some(0)]
    );
    assert_eq!(
        rotated.triangles[1].physical_edge_ids,
        [Some(2), None, Some(1)]
    );
}

#[test]
fn tilted_concave_polygon_preserves_the_bmesh_sweep_and_final_triangle() {
    let s = polygon(&[
        [32.011246, -0.2045593, -1.1183743],
        [32.630157, 0.330649, -0.85071844],
        [32.409058, 0.31763744, -0.053616606],
        [32.307026, 0.33311945, 0.35669702],
        [31.963615, 0.29470402, 1.4696867],
        [31.637266, -0.21361843, 0.5119063],
        [31.740477, -0.23698501, 0.04105261],
        [31.513287, -0.56532955, -0.58058196],
    ]);
    assert_eq!(
        cuts(&s),
        [
            [7, 0, 1],
            [2, 3, 4],
            [7, 1, 2],
            [4, 5, 6],
            [6, 7, 2],
            [2, 4, 6]
        ]
    );
    assert_eq!(s.triangles[5].physical_edge_ids, [None; 3]);
}

#[test]
fn a_nearly_flat_ear_uses_bmesh_binary32_turn_order() {
    // The determinant at corner 0 is zero when based at corner 1 but
    // positive when based at corner 0. A re-based test changes the first ear.
    let s = polygon(&[
        [45.54123, -2.015463, 0.],
        [47.177593, -1.0424912, 0.],
        [47.177593, 2., 0.],
        [44., -2., 0.],
        [45.2685, -2.1776254, 0.],
    ]);
    assert_eq!(cuts(&s), [[0, 1, 2], [2, 3, 4], [0, 2, 4]]);
}

#[test]
fn collapsed_and_collinear_ears_keep_all_triangle_ids() {
    let line = polygon(&[0., 1., 2., 3., 4.].map(|x| [x, 0., 0.]));
    assert_eq!(cuts(&line), [[0, 1, 2], [2, 3, 4], [0, 2, 4]]);
    let collapsed = polygon(&[[0.; 3]; 5]);
    assert_eq!(cuts(&collapsed), [[4, 0, 1], [2, 3, 4], [1, 2, 4]]);
    for s in [line, collapsed] {
        assert_eq!(s.faces[0].polygon_normal, [0.; 3]);
        assert_eq!(s.faces[0].triangle_ids, [0, 1, 2]);
        assert!(s.triangles.iter().all(|t| t.triangle_normal == [0.; 3]));
    }
}

const SOURCE: SourceBuffers<'static> = SourceBuffers {
    positions: &[0., 0., 0., 1., 0., 0., 1., 1., 0., -0., 1., 0., 0., 2., 3.],
    edge_vertices: &[1, 0, 1, 2, 2, 0, 2, 3, 3, 0, 4, 3],
    edge_seams: &[0, 0, 1, 0, 0, 0],
    loop_vertices: &[0, 1, 2, 2, 3, 0],
    face_starts: &[0, 3],
    face_sizes: &[3, 3],
};
const LOOPS: [usize; 6] = [0, 1, 2, 3, 4, 2];

#[test]
fn scope_filters_source_rows_and_edge_incidence_but_only_renumbers_triangles() {
    let full = build(SOURCE, &[Some(3), Some(7)], &LOOPS).unwrap();
    assert_eq!(full.edges.len(), 5);
    assert_eq!(full.vertices.len(), 4);
    assert_eq!(full.edges[2].source_face_ids, [0, 1]);
    assert_eq!(full.edges[2].vertex_ids, [0, 2]);
    assert_eq!(full.faces[1].triangle_ids, [1]);
    let s = build(SOURCE, &[None, Some(7)], &LOOPS).unwrap();
    assert_eq!(
        s.vertices.iter().map(|v| v.vertex_id).collect::<Vec<_>>(),
        [0, 2, 3]
    );
    assert_eq!(s.vertices[2].position[0].to_bits(), (-0.0f64).to_bits());
    assert_eq!(
        s.edges.iter().map(|e| e.edge_id).collect::<Vec<_>>(),
        [2, 3, 4]
    );
    assert_eq!(s.edges[0].source_face_ids, [1]);
    assert_eq!(s.faces[0].face_id, 1);
    assert_eq!(s.faces[0].patch_id, 7);
    assert_eq!(s.faces[0].vertex_cycle, [2, 3, 0]);
    assert_eq!(s.faces[0].edge_cycle, [3, 4, 2]);
    assert_eq!(s.faces[0].triangle_ids, [0]);
    assert_eq!(s.triangles[0].source_face_id, 1);
    assert_eq!(s.triangles[0].triangle_id, 0);
    assert_eq!(
        s.triangles[0].physical_edge_ids,
        [Some(4), Some(2), Some(3)]
    );
}

#[test]
fn mismatched_provenance_is_rejected_before_any_surface_is_published() {
    use InvalidSource::*;
    let patches = [Some(0), Some(1)];
    assert_eq!(build(SOURCE, &[], &LOOPS), Err(FaceCount));
    assert_eq!(build(SOURCE, &patches, &LOOPS[..5]), Err(EdgeCount));
    for id in [1, usize::MAX] {
        let mut broken = LOOPS;
        broken[3] = id;
        assert_eq!(build(SOURCE, &patches, &broken), Err(MissingEdge(3)));
    }
    let mut positions = SOURCE.positions.to_vec();
    positions[9] = f32::NAN;
    let source = SourceBuffers {
        positions: &positions,
        ..SOURCE
    };
    assert_eq!(build(source, &patches, &LOOPS), Err(NonFinitePosition(3)));
}
