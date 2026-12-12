use super::*;

fn polygon(id: i64, vertices: &[i64], edges: &[i64], normal: Point) -> SourceFace {
    SourceFace { id, vertices: vertices.to_vec(), edges: edges.to_vec(), normal, triangles: vec![] }
}

fn patch(id: i64, points: &[Point], faces: Vec<SourceFace>, selected: &[i64]) -> PatchFacts {
    let mut edges = std::collections::BTreeMap::new();
    for face in &faces {
        for (i, &edge) in face.edges.iter().enumerate() {
            let mut pair = [face.vertices[i], face.vertices[(i + 1) % face.vertices.len()]];
            pair.sort();
            assert_eq!(*edges.entry(edge).or_insert(pair), pair);
        }
    }
    PatchFacts {
        id,
        vertices: points.iter().enumerate().map(|(i, &p)| (i as i64, p)).collect(),
        edges: edges.into_iter().collect(),
        faces,
        selected: selected.to_vec(),
        ..Default::default()
    }
}

fn folded(selected: &[i64]) -> PatchFacts {
    let floor = polygon(20, &[0, 1, 2, 3], &[10, 11, 12, 13], [0., 0., 1.]);
    let wall = polygon(10, &[3, 2, 4, 5], &[12, 14, 15, 16], [0., -1., 0.]);
    patch(42, &[[0., 0., 0.], [1., 0., 0.], [1., 1., 0.], [0., 1., 0.], [1., 1., 1.], [0., 1., 1.]], vec![floor, wall], selected)
}

#[test]
fn selected_bottom_casts_its_rays_across_the_unselected_hinge() {
    let contour = Contour::from_facts(&[folded(&[10])]).unwrap();
    assert!(contour.has_runs());
    assert_eq!(contour.chain_centroid(), Some([0.5, 0., 0.]));
    let lines = contour.preview(1.5, 0.125, &HashSet::new());
    assert_eq!(lines.counts, [0; 5]);
    assert_eq!(lines.starts, [0, 2, 4, 6]);
    for p in &lines.points[..2] {
        assert_eq!(&p[1..], &[0.875, 0.5]);
    }
    assert_eq!(lines.points[2], [0., 0., 0.125]);
    assert_eq!(lines.points[4], [1., 0., 0.125]);
}

#[test]
fn a_shared_edge_keeps_both_uses_in_face_id_order_before_chained_sides() {
    let mut source = folded(&[12, 10]);
    let contour = Contour::from_facts(std::slice::from_ref(&source)).unwrap();
    assert_eq!(contour.runs.len(), 3);
    assert_eq!(contour.chain_centroid(), Some([0.5, 2. / 3., 0.]));
    let frame = contour.preview(0.25, 0., &HashSet::new());
    assert_eq!(&frame.points[0][1..], &[1., 0.25]);
    assert_eq!(&frame.points[6][1..], &[0.75, 0.]);
    assert_eq!(&frame.points[12][1..], &[0.25, 0.]);
    source.faces.reverse();
    source.selected.reverse();
    let reordered = Contour::from_facts(&[source]).unwrap().preview(0.25, 0., &HashSet::new());
    assert_eq!(reordered.starts, frame.starts);
    assert_eq!(reordered.points, frame.points);
}

#[test]
fn a_shared_edge_between_patches_cannot_transport_a_ray_across_the_seam() {
    let mut floor = folded(&[12]);
    let mut wall = floor.clone();
    floor.faces.pop();
    wall.id = 7;
    wall.faces.remove(0);
    let contour = Contour::from_facts(&[floor, wall]).unwrap();
    let frame = contour.preview(1.5, 0.125, &HashSet::new());
    assert_eq!(frame.counts, [4, 0, 0, 0, 0]);
    assert_eq!(&frame.points[0][1..], &[0., 0.125]);
    assert_eq!(&frame.points[6][1..], &[0.875, 1.]);
    let skipped = contour.preview(1.5, 0.125, &HashSet::from([42]));
    assert_eq!(skipped.counts, [2, 0, 0, 0, 1]);
    assert_eq!(skipped.points, frame.points[6..]);
}

#[test]
fn a_closed_cycle_starts_at_the_smallest_edge_and_offsets_inward_even_with_reversed_normal() {
    let mut source = folded(&[13, 12, 11, 10]);
    source.faces.pop();
    source.faces[0].normal = [0., 0., -2.];
    let contour = Contour::from_facts(&[source]).unwrap();
    assert_eq!(contour.runs.len(), 1);
    assert!(contour.runs[0].ends.is_none());
    let frame = contour.preview(0.25, 0.125, &HashSet::new());
    assert_eq!(frame.starts, [0, 5]);
    assert_eq!(frame.points.first(), frame.points.last());
    for (p, [x, y]) in frame.points.iter().zip([[0.25, 0.25], [0.75, 0.25], [0.75, 0.75], [0.25, 0.75]]) {
        assert!((p[0] - x).abs() < 1e-15 && (p[1] - y).abs() < 1e-15);
        assert_eq!(p[2], -0.125);
    }
    assert_eq!(contour.preview(0.75, 0., &HashSet::new()).counts[3], 4);
}

#[test]
fn two_missing_fans_open_a_ring_at_the_first_break_and_keep_the_other_corners() {
    let points = [[0., 0., 0.], [1., 0., 0.], [1., 1., 0.], [0., 1., 0.], [0.3, 0.3, 0.], [0.7, 0.7, 0.]];
    let a = polygon(10, &[3, 0, 1, 4], &[3, 0, 4, 5], [0., 0., 1.]);
    let b = polygon(11, &[1, 2, 3, 5], &[1, 2, 6, 7], [0., 0., 1.]);
    let source = patch(5, &points, vec![a, b], &[0, 1, 2, 3]);
    let contour = Contour::from_facts(&[source]).unwrap();
    assert_eq!(contour.outcomes[2], ("PREVIEW_CORNER_WITHOUT_FAN".into(), 2));
    assert_eq!(contour.runs.len(), 2);
    for (run, start) in contour.runs.iter().zip([points[1], points[3]]) {
        assert_eq!(run.sides.len(), 2);
        assert_eq!(run.sides[0].start, start);
        assert!(run.sides[0].rays.is_empty());
        assert_eq!(run.sides[1].rays.len(), 1);
        assert!(run.ends.as_ref().unwrap().iter().all(Option::is_some));
    }
}

#[test]
fn a_sharp_reflex_corner_contributes_two_rays_and_one_limited_mitre() {
    let points = [[0., 0., 0.], [3., 0., 0.], [0., 3., 0.], [-3., 0., 0.], [0., -3., 0.], [3., -0.1, 0.]];
    let face = polygon(5, &[0, 1, 2, 3, 4, 5], &[0, 1, 2, 3, 4, 5], [0., 0., 1.]);
    let contour = Contour::from_facts(&[patch(0, &points, vec![face], &[5, 0])]).unwrap();
    let frame = contour.preview(0.1, 0., &HashSet::new());
    assert_eq!(frame.counts[1], 1);
    assert_eq!(frame.starts, [0, 4, 6, 8]);
    assert!(frame.points[1][0].abs() < 1e-15);
    assert_eq!(frame.points[1][1], 0.1);
}

#[test]
fn acute_boundary_ends_slide_and_a_long_convex_mitre_stays_exact() {
    let points = [[0., 0., 0.], [4., 0., 0.], [1., 1., 0.]];
    let face = polygon(5, &[0, 1, 2], &[0, 1, 2], [0., 0., 1.]);
    let mut source = patch(0, &points, vec![face], &[0]);
    let contour = Contour::from_facts(std::slice::from_ref(&source)).unwrap();
    let frame = contour.preview(0.25, 0., &HashSet::new());
    for (point, x) in frame.points.iter().zip([0.25, 3.25]) {
        assert!((point[0] - x).abs() < 1e-15 && (point[1] - 0.25).abs() < 1e-15);
    }
    source.selected.push(1);
    let contour = Contour::from_facts(&[source]).unwrap();
    let side = &contour.runs[0].sides[1];
    assert_eq!(side.rays.len(), 1);
    assert!(side.rays[0].scale > 4. && !side.limited);
}

#[test]
fn rejected_faces_and_zero_length_sides_have_distinct_outcomes_even_without_runs() {
    let mut source = folded(&[10, 15, 999]);
    source.vertices[1].1 = source.vertices[0].1;
    source.faces[1].normal = [0.; 3];
    let contour = Contour::from_facts(&[source]).unwrap();
    assert!(!contour.has_runs());
    assert_eq!(contour.chain_centroid(), None);
    let lines = contour.preview(0.1, 0., &HashSet::new());
    assert_eq!(lines.starts, [0]);
    assert_eq!(
        lines.original,
        [("PREVIEW_SIDE_WITHOUT_FACE".into(), 2), ("PREVIEW_DEGENERATE_SIDE".into(), 1), ("PREVIEW_CORNER_WITHOUT_FAN".into(), 0)]
    );
}

#[test]
fn a_degenerate_terminal_keeps_the_original_endpoint_and_reports_it() {
    let mut source = folded(&[10, 11]);
    source.vertices[2].1 = source.vertices[1].1;
    let contour = Contour::from_facts(&[source]).unwrap();
    let frame = contour.preview(0.25, 0.125, &HashSet::new());
    assert_eq!(frame.original[1], ("PREVIEW_DEGENERATE_SIDE".into(), 2));
    assert_eq!(frame.points[1], [1., 0., 0.125]);
}

#[test]
fn duplicate_patch_or_face_identity_and_repeated_cycle_edges_are_declined() {
    let mut source = folded(&[10]);
    assert_eq!(Contour::from_facts(&[source.clone(), source.clone()]).unwrap_err(), "PREVIEW_CONTOUR_SEED_INVALID");
    source.faces.push(source.faces[0].clone());
    assert_eq!(Contour::from_facts(std::slice::from_ref(&source)).unwrap_err(), "PREVIEW_CONTOUR_SEED_INVALID");
    source.faces.pop();
    source.faces[0].edges[1] = 10;
    assert_eq!(Contour::from_facts(&[source]).unwrap_err(), "PREVIEW_CONTOUR_EDGE_MISMATCH");
}
