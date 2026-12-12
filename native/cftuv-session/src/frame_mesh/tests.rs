use super::*;
use cftuv_tick::view::{view_bytes, ViewFaces, ViewInput, ViewVertex};

const LAW: Law = Law { limit: 4.0, pivot: 1e-9, residual: 1e-9, sine: 1e-2, node: 1e-7, split: true, mean: true };

fn triangle(second: bool) -> Vec<u8> {
    let positions = [[0., 0., 0.], [1., 0., 0.], [0., if second { -1. } else { 1. }, 0.]];
    let vertices = positions.into_iter().enumerate().map(|(i, position)| ViewVertex {
        key: format!("v:{i}"), position, reference: (i < 2).then(|| format!("location:src:{i}")),
    }).collect::<Vec<_>>();
    let patch_id = if second { 2 } else { 1 };
    view_bytes(&ViewInput {
        patch_id, revision: "test", vertices: &vertices, plane: [0., 0., 1.], shifts: &Default::default(), source: None,
        faces: ViewFaces::Resident {
            faces: &[if second { vec![1, 0, 2] } else { vec![0, 1, 2] }],
            uvs: &[0., 0., 1., 0., 0., 1.], owners: &[10 + patch_id],
        },
        interface_chains: &[], boundary_chains: &[],
    }).unwrap()
}

#[test]
fn full_and_spliced_views_share_weld_order_folds_and_owners() {
    let wires = [triangle(false), triangle(true)];
    let views = wires.iter().map(|wire| parse_view(wire).unwrap()).collect::<Vec<_>>();
    let full = assemble(&views, &[1, 2], 0.02, &LAW, true).unwrap();
    let group = weld(&weld_domains(&views), 0.02, &LAW);
    assert_eq!(full.weld.positions, group.positions);
    assert_eq!(full.weld.index, group.index);
    assert_eq!(group.index, [vec![0, 1, 2], vec![0, 1, 3]]);
    let output = full.frame_buffers();
    assert_eq!(output.layout.face_starts, [0, 3]);
    assert_eq!(output.layout.face_vertices, [0, 1, 2, 1, 0, 3]);
    assert_eq!(output.layout.face_domain, [1, 2]);
    assert_eq!(output.face_owner, [11, 12]);
    assert_eq!(output.layout.seams, [[0, 1]]);
    assert_eq!(output.layout.digest(4), "c2674045460a1b2816f186af7ee713db");
    assert_eq!(output.positions[2], 0.02f32);
    assert_eq!(output.uvs, [0., 0., 1., 0., 0., 1., 0., 0., 1., 0., 0., 1.]);
    let parts = rebuild(&views, &[vec![0, 1, 2], vec![0, 1, 3]], &[1, 2]).unwrap();
    assert_eq!(parts.corners, [0, 1, 2, 1, 0, 3]);
    assert_eq!(parts.owners, full.face_owner);
    assert_eq!(parts.folds, [0, 1]);
    assert_eq!(parts.face_counts, [1, 1]);
    assert_eq!(parts.sizes, [3, 3]);
}

#[test]
fn rebase_uses_the_origin_and_keeps_signed_zero_on_a_zero_step() {
    let wire = triangle(false);
    let mut view = parse_view(&wire).unwrap();
    view.positions[0][0] = -0.;
    rebase(&mut view, &[], &[], 1., 1.).unwrap();
    assert_eq!(view.positions[0][0].to_bits(), (-0.0f64).to_bits());
    rebase(&mut view, &[2.; 9], &[3.; 6], 1., 2.).unwrap();
    assert_eq!(view.positions[1], [3., 2., 2.]);
    assert_eq!(view.uvs[1], [2., 1.5]);
}

#[test]
fn partial_layout_input_is_declined_before_it_can_drop_a_domain() {
    let wire = triangle(false);
    let views = [parse_view(&wire).unwrap()];
    assert!(parse_view(&wire[..wire.len()-1]).is_err());
    assert!(assemble(&views, &[], 0.02, &LAW, false).is_err());
    assert!(rebuild(&views, &[], &[1]).is_err());
    assert!(rebuild(&views, &[vec![0, 1]], &[1]).is_err());
    assert!(rebuild(&views, &[vec![0, -1, 2]], &[1]).is_err());
}

#[test]
fn wall_split_and_mean_have_distinct_layouts_but_owners_do_not_define_layout() {
    let wires = [triangle(false), triangle(true)];
    let mut views = wires.iter().map(|wire| parse_view(wire).unwrap()).collect::<Vec<_>>();
    let ids = views.iter().map(|v| v.patch_id).collect::<Vec<_>>();
    assert_eq!(ids, [1, 2]);
    for view in &mut views {
        view.refs[1] = 0;
        view.walls = vec![vec![0, 1]];
    }
    views[0].positions[1][0] = 0.5;
    views[1].seams.push((0, 1));
    let split = assemble(&views, &ids, 0.02, &Law { mean: false, ..LAW }, false).unwrap();
    assert_eq!(split.wall_splits[1], [(1, 1, 0, 0.5)]);
    assert_eq!(split.faces[1], [3, 1, 0, 4]);
    assert_eq!(split.uvs[4], [0.5, 0.]);
    assert_eq!(split.seams, [(0, 1), (1, 3)]);
    let mean = assemble(&views, &ids, 0.02, &LAW, false).unwrap();
    assert_eq!(mean.weld.means, [(0, 1, 1, 1)]);
    assert_eq!(mean.weld.positions[1][0], 0.75);
    assert_ne!(split.layout(), mean.layout());
    views[0].owners[0] += 1;
    let new_owner = assemble(&views, &ids, 0.02, &LAW, false).unwrap().frame_buffers();
    assert_ne!(new_owner.face_owner, mean.frame_buffers().face_owner);
    assert_eq!(*new_owner.layout, mean.layout());
}

#[test]
fn edge_indices_include_the_closing_edge_and_share_it_across_opposite_faces() {
    let layout = Layout {
        face_starts: vec![0, 3], face_vertices: vec![0, 1, 2, 1, 0, 3], face_domain: vec![5, 9],
        seams: vec![[0, 1], [0, 3], [2, 3]],
    };
    let edges = layout.edge_buffers(4, 12).unwrap();
    assert_eq!(edges.vertices, [[0, 2], [0, 1], [1, 2], [1, 3], [0, 3]]);
    assert_eq!(edges.corners, [1, 2, 0, 1, 4, 3]);
    assert_eq!(edges.seams, [0, 1, 0, 0, 1]);
    assert_eq!(edges.marked, 2);
    assert_eq!(edges, layout.edge_buffers(4, 1).unwrap());
    assert!(layout.edge_buffers(3, 12).unwrap_err().contains("FRAME_EDGE_INVALID"));
    let mut invalid = layout;
    invalid.face_starts[1] = -1;
    assert!(invalid.edge_buffers(4, 12).unwrap_err().contains("FRAME_FACE_OFFSETS_INVALID"));
    invalid.face_starts[1] = 3;
    invalid.face_vertices[1] = 0;
    assert!(invalid.edge_buffers(4, 12).unwrap_err().contains("FRAME_EDGE_INVALID"));
}

#[test]
fn blender_edge_order_and_seam_flags_follow_both_sides_of_its_parallel_threshold() {
    for faces in [999, 1000] {
        let layout = Layout {
            face_starts: (0..faces).map(|i| 4 * i).collect(),
            face_vertices: (0..faces).flat_map(|i| [2*i, 2*i+1, 2*i+3, 2*i+2]).collect(),
            face_domain: vec![1; faces as usize],
            seams: vec![[0, 2], [1, 3], [2, 3], [6, 7]],
        };
        for (threads, buckets) in [(1, 1), (2, 2), (3, 2), (4, 4), (6, 4), (8, 8), (12, 8), (24, 8)] {
            let edges = layout.edge_buffers(2 * faces as usize + 2, threads).unwrap();
            let count = if faces < 1000 { 1 } else { buckets };
            assert_eq!(edges.vertices[2][0], count);
            assert_eq!(edges.marked, 4);
            for (id, pair) in edges.vertices.iter().enumerate() {
                assert_eq!(edges.seams[id] == 1, layout.seams.contains(pair));
            }
            for (face, corners) in layout.face_vertices.chunks_exact(4).zip(edges.corners.chunks_exact(4)) {
                for i in 0..4 {
                    let (a, b) = (face[i], face[(i+1) % 4]);
                    assert_eq!(edges.vertices[corners[i] as usize], [a.min(b), a.max(b)]);
                }
            }
        }
    }
}
