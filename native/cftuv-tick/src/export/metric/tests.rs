use super::*;
use cftuv_prepared::SourceFace;

fn quad(height: f64) -> (Identity, SnapshotFacts) {
    let id = Identity {
        source_revision: "rev".into(),
        patch_domain_id: "domain".into(),
        owner_patch_id: "patch".into(),
        ..Default::default()
    };
    let face = SourceFace {
        face_id: "owner".into(),
        patch_id: "patch".into(),
        vertex_cycle: ["a", "b", "c", "d"].map(String::from).into(),
        edge_cycle: ["ab", "bc", "cd", "da"].map(String::from).into(),
    };
    let other = SourceFace {
        face_id: "other".into(),
        patch_id: "other".into(),
        vertex_cycle: vec![],
        edge_cycle: vec![],
    };
    let snapshot = SnapshotFacts {
        faces: vec![(other, [0., 1., 0.]), (face, [0., 0., 1.])],
        vertices: vec![
            ("d".into(), Some([0., 1., 0.])),
            ("a".into(), Some([0., 0., 0.])),
            ("c".into(), Some([1., 1., height])),
            ("b".into(), Some([1., 0., 0.])),
            ("unused".into(), None),
        ],
        ..Default::default()
    };
    (id, snapshot)
}

#[test]
fn exact_owner_ranks_chart_and_metric_id_are_stable() {
    let (id, mut snapshot) = quad(0.);
    let m = resolve(&id, &snapshot, &[]).unwrap();
    assert_eq!(m.metric_id, "reference-metric:5487bd6da7035a1ea4273f0e");
    assert_eq!(m.base_scale, 262144);
    assert_eq!(
        m.grid.window_step,
        Some(Rat::reduced(1.into(), 65536u32.into()))
    );
    assert_eq!(m.frame.plane_normal, Some([0., 0., 1.]));
    assert_eq!(m.frame.source_normal, Some([0., 0., 1.]));
    assert_eq!(
        m.frame.coordinates[3],
        ("d".into(), Rat::from_i64(-1), Rat::one())
    );
    assert_eq!(m.admission.planarity.as_deref(), Some("PLANAR_EXACT"));
    snapshot.vertices.reverse();
    snapshot.faces.reverse();
    assert_eq!(m.frame, resolve(&id, &snapshot, &[]).unwrap().frame);
    snapshot.faces[0].0.vertex_cycle.reverse();
    snapshot.faces[0].0.edge_cycle = ["cd", "bc", "ab", "da"].map(String::from).into();
    let mirror = resolve(&id, &snapshot, &[]).unwrap();
    assert_eq!(mirror.frame.plane_normal, Some([0., 0., -1.]));
    assert_eq!(
        mirror.frame.chart_orientation,
        "COORDINATE_CW_MATCHES_OWNER_PATCH"
    );
}

#[test]
fn missing_source_position_is_a_named_export_failure() {
    let (id, mut snapshot) = quad(0.);
    snapshot.vertices[0].1 = None;
    assert_eq!(
        resolve(&id, &snapshot, &[]).err().unwrap(),
        unavailable("exact affine metric requires at least three total source vertices")
    );
}

#[test]
fn perfect_square_cell_bound_still_rounds_up() {
    let scale = chart_scale(&[Rat::from_i64(1), Rat::zero(), Rat::from_i64(3)], 7).unwrap();
    assert_eq!(scale, 512);
}

#[test]
fn plane_preserving_law_runs_only_on_an_explicit_retry() {
    let (id, mut snapshot) = quad(1.0 / 65536.);
    snapshot.vertices[0].1 = Some([0.125, 1., 0.]);
    snapshot.vertices[2].1 = Some([0.875, 0.875, 1. / 65536.]);
    let first = resolve(&id, &snapshot, &[]).err().unwrap();
    assert!(
        !matches!(first,MetricFailure::Refused{ref outcome,..} if outcome.starts_with("GRID_"))
    );
    let metric = resolve_with_law(&id, &snapshot, &[], ScaleLaw::PlanePreserving).unwrap();
    assert_eq!(metric.admission.planarity.as_deref(), Some("PLANAR_EXACT"));
    assert_eq!(metric.grid.snap_notes,vec!["SOURCE_SNAP_PLANE_PRESERVED_SCALE_V1: source scale 16384 (step 1/16384) chosen over 2 finer scale(s) that restore the intended right angles but tear the patch plane (skipped_scales=[65536,32768], reason=RELATIONS_RESTORED_PLANE_TORN, trials=3)"]);
    let (id, large) = quad(0.25);
    assert_eq!(
        resolve_with_law(&id, &large, &[], ScaleLaw::PlanePreserving)
            .err()
            .unwrap(),
        resolve(&id, &large, &[]).err().unwrap()
    );
}

#[test]
fn closed_grid_window_refuses_with_its_exact_bounds() {
    let (id, mut snapshot) = quad(0.);
    snapshot.vertices[2].1 = Some([1234., 1., 0.]);
    assert_eq!(resolve(&id,&snapshot,&[]).err().unwrap(),refused("GRID_WINDOW_CLOSED","шага решётки для этого патча не существует: габарит=1234, нижняя=0.017276, верхняя=0.01"));
}
