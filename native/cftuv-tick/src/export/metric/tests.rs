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

fn triangles() -> Vec<Triangle> {
    vec![
        (
            "B".into(),
            "owner".into(),
            ["a", "c", "d"].map(String::from),
        ),
        (
            "A".into(),
            "owner".into(),
            ["a", "b", "c"].map(String::from),
        ),
        (
            "unused".into(),
            "other".into(),
            ["a", "b", "c"].map(String::from),
        ),
    ]
}

#[test]
fn near_projection_certifies_width_and_lifts_the_original_snapped_source() {
    let (id, snapshot) = quad(0.125);
    let m = resolve(&id, &snapshot, &triangles()).unwrap();
    let width = m.admission.width.as_ref().unwrap();
    assert_eq!(
        width.min_cos_squared,
        Rat::reduced(129.into(), 130u32.into())
    );
    assert_eq!(width.worst, Some(("A".into(), "owner".into())));
    assert_eq!(width.measured, 2);
    assert_eq!(m.base_scale, 16);
    let cftuv_prepared::SurfaceLift::Lift(lift) = m.surface(32).unwrap() else {
        panic!("the surface should lift");
    };
    assert_eq!(lift.scale, 32);
    assert_eq!(lift.triangles.len(), 2);
    assert_eq!(
        lift.triangles[0].corners[2][2],
        Rat::reduced(1.into(), 8u32.into())
    );
    assert_eq!(lift.notes.head[1],"min_cos_squared=0.992307692 width_budget=0.02 triangles_measured=2 max_residual_squared=0.00387597 (recorded, not judging; residual_budget=0.0125) ");
}

#[test]
fn unmeasurable_surface_cannot_be_silently_skipped() {
    let (id, snapshot) = quad(0.125);
    let mut bad = triangles();
    bad[0].2[0] = "c".into();
    assert!(
        matches!(resolve(&id,&snapshot,&bad),Err(MetricFailure::Refused{outcome,..}) if outcome=="NEAR_PLANAR_OWNER_TRIANGLE_DEGENERATE")
    );
    assert!(
        matches!(resolve(&id,&snapshot,&[]),Err(MetricFailure::Refused{outcome,..}) if outcome=="NEAR_PLANAR_OWNER_SURFACE_TRIANGLES_UNAVAILABLE")
    );
}

#[test]
fn signed_gauss_reduction_uses_lexicographic_ties() {
    let v = |x: [i64; 3]| x.map(IBig::from);
    assert_eq!(
        near::reduced_basis(&v([1, 1, -16])),
        [v([1, -1, 0]), v([8, 8, 1])]
    );
    assert_eq!(
        near::reduced_basis(&v([0, 0, 1])),
        [v([0, 1, 0]), v([1, 0, 0])]
    );
    for normal in [[13, -17, -9], [5, -2, 1], [1, -1, 1], [0, 2, -9]] {
        let n = v(normal);
        let [a, b] = near::reduced_basis(&n);
        let product = exact::cross(&a, &b);
        assert!(product == n || product == n.map(|x| -x));
        assert!(exact::dot(&a, &a) <= exact::dot(&b, &b));
    }
}
