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

fn faces(raw: &[[f64; 3]], cycles: &[&[usize]]) -> SnapshotFacts {
    let mut result = SnapshotFacts::default();
    result.vertices = raw
        .iter()
        .enumerate()
        .map(|(i, p)| (format!("vertex:{}", i + 100), Some(*p)))
        .collect();
    for (i, ids) in cycles.iter().enumerate() {
        let face = SourceFace {
            face_id: format!("face:{i}"),
            patch_id: "patch".into(),
            vertex_cycle: ids.iter().map(|&i| result.vertices[i].0.clone()).collect(),
            edge_cycle: ids
                .iter()
                .enumerate()
                .map(|(i, &a)| {
                    let b = ids[(i + 1) % ids.len()];
                    format!("{}-{}", a.min(b), a.max(b))
                })
                .collect(),
        };
        result.faces.push((face, [0., 0., 1.]));
    }
    result
}

#[test]
fn snap_refusal_carries_first_contact_distance_and_full_record() {
    let (id, _) = quad(0.);
    let step = 5.7e-6;
    let snapshot = faces(
        &[
            [0., 0., -1.],
            [0., 0., 0.],
            [10., 0., 0.],
            [10., 0., -1.],
            [3., step, 0.],
            [13., step, 0.],
            [13., step, 1.],
            [3., step, 1.],
        ],
        &[&[0, 1, 2, 3], &[4, 5, 6, 7]],
    );
    let Some(MetricFailure::Refused { outcome, detail }) = resolve(&id, &snapshot, &[]).err()
    else {
        panic!("new contact")
    };
    assert_eq!(outcome, "SOURCE_SNAP_NEW_NONADJACENT_EDGE_INTERSECTION");
    let (line, record) = detail.split_once('\n').unwrap();
    assert_eq!(line,"SOURCE_SNAP_NEW_NONADJACENT_EDGE_INTERSECTION: 3 contacts after snap to 2^-12; first edge 101-102 × 104-105, 5.7e-06 m apart");
    assert!(record.starts_with("record: SourceSnapEmbeddingCertificateV1("));
    assert!(record.contains("source_vertex_count=8, source_edge_count=8"));
    assert!(
        record.ends_with("degenerated_intended_right_corner_count=0, exact_pair_test_count=48)")
    );
}

#[test]
fn right_angle_fold_uses_one_chart_and_shared_offset_normals() {
    let (id, _) = quad(0.);
    let snapshot = faces(
        &[[0., 0., 0.], [1., 0., 0.], [0., 1., 0.], [0., 0., 1.]],
        &[&[0, 1, 2], &[1, 0, 3]],
    );
    let triangles: Vec<_> = snapshot
        .faces
        .iter()
        .map(|(f, _)| {
            (
                format!("t:{}", f.face_id),
                f.face_id.clone(),
                f.vertex_cycle.clone().try_into().unwrap(),
            )
        })
        .collect();
    let metric = resolve(&id, &snapshot, &triangles).unwrap();
    assert_eq!(
        metric.admission.planarity.as_deref(),
        Some("DEVELOPABLE_UNFOLDED")
    );
    assert!(metric.frame.plane_normal.is_none());
    assert_eq!(metric.frame.coordinates[3].2, Rat::from_i64(-131072));
    let cftuv_prepared::SurfaceLift::Lift(surface) = metric.surface(1).unwrap() else {
        panic!("expected a lift")
    };
    assert!(surface.notes.head[1]
        .contains("proposal=HINGE proposal_selection=HINGE_ISOMETRIC_ENOUGH_V1"));
    assert!(surface.notes.head[1]
        .contains("previous_refusals=['NEAR_PLANAR_WIDTH_DISTORTION_BUDGET_EXCEEDED']"));
    assert_eq!(
        surface.triangles[0].normals.unwrap()[0],
        surface.triangles[1].normals.unwrap()[1]
    );
    assert_eq!(
        surface.notes.after[0][0],
        "DEVELOPABLE_OFFSET_MIN_GAP_COSINE"
    );

    // The virtual station keeps the same unit normal on all of its incident
    // triangles. Other vertices still use their original angle-weighted fan.
    let section = resolve_sections(
        &id,
        &snapshot,
        &triangles,
        &Policy::default(),
        BTreeMap::from([(snapshot.vertices[0].0.clone(), [0., 3., 4.])]),
    )
    .unwrap();
    let cftuv_prepared::SurfaceLift::Lift(adjusted) = section.surface(1).unwrap() else {
        panic!("expected a lift")
    };
    for (i, corner) in [0, 1].into_iter().enumerate() {
        let mut expected = surface.triangles[i].normals.unwrap();
        expected[corner] = [0., 0.6, 0.8];
        assert_eq!(adjusted.triangles[i].normals.unwrap(), expected);
    }
}

#[test]
fn cone_relief_matches_the_step_patch_lattice() {
    // Source and chart nodes of kernel/tests/developable_factories.py::step_patch.
    let fixture = [
        (7, [-91347, 115426, 239279], [64231, 43990]),
        (9, [-91347, 115426, 203644], [63942, -26953]),
        (33, [-91347, 85935, 239279], [5556, 44407]),
        (34, [-91281, 85935, 217028], [4915, -96]),
        (40, [-91347, 75427, 203644], [-15922, -27090]),
        (41, [-91347, 75427, 217028], [-16117, -356]),
        (44, [-91347, 85935, 203644], [5066, -26881]),
        (46, [-91347, 75427, 212181], [-16056, -10027]),
        (48, [-91347, 115426, 217028], [63932, -194]),
        (121, [-91281, 85935, 227788], [5162, 21425]),
        (242, [-91281, 83477, 217028], [0, 0]),
        (244, [-91281, 83477, 227788], [246, 21485]),
        (296, [-91281, 73379, 202179], [-19997, -30052]),
        (300, [-91281, 73379, 212181], [-20154, -10058]),
    ];
    let indices = [
        [242, 34, 121],
        [242, 121, 244],
        [300, 296, 40],
        [300, 40, 46],
        [46, 40, 44],
        [44, 34, 41],
        [46, 44, 41],
        [44, 9, 48],
        [44, 48, 34],
        [33, 121, 34],
        [34, 48, 7],
        [34, 7, 33],
    ];
    let mesh = unfold::Mesh {
        positions: fixture
            .into_iter()
            .map(|(id, p, _)| {
                (
                    format!("v:{id}"),
                    p.map(|n| Rat::reduced(n.into(), 4096u32.into())),
                )
            })
            .collect(),
        triangles: indices
            .into_iter()
            .enumerate()
            .map(|(t, ids)| {
                (
                    format!("face{t:03}:t01"),
                    format!("face{t:03}"),
                    ids.map(|id| format!("v:{id}")),
                )
            })
            .collect(),
        source_scale: 4096,
        budget: Policy::default().stretch_budget,
        straight: vec![],
        previous_refusals: vec![],
    };
    let chart = unfold::build(&mesh).unwrap();
    assert_eq!(chart.chart_scale, 8192);
    assert!(chart.notes.head[1]
        .contains("proposal=ARAP proposal_selection=ARAP_AFTER_HINGE_REFUSED_V1"));
    for (id, _, p) in fixture {
        assert_eq!(chart.nodes[&format!("v:{id}")], p.map(Rat::from_i64));
    }
}

#[test]
fn refine_the_plane_chart_only_if_double_rounding_would_split_a_host_vertex() {
    let (id, _) = quad(0.);
    let z = 31. / (64. * 16384.);
    let plane = |d: f64| {
        faces(
            &[
                [0., 0., z],
                [0.25, 0., z],
                [0.5, 0.1875, z],
                [-d, 2.375 - d, z],
            ],
            &[&[0, 1, 2, 3]],
        )
    };
    let policy = Policy {
        reach_cap: Some(Rat::from_i64(2)),
        selected_chain_use_ids: BTreeSet::from(["rim".into()]),
        ..Default::default()
    };
    let old = resolve(&id, &plane(z), &[]).unwrap();
    assert_eq!(old.base_scale, 16384);
    let fixed = resolve_policy(&id, &plane(z), &[], &policy).unwrap();
    assert_eq!(fixed.base_scale, 32768);
    assert_eq!(fixed.grid.window_step, old.grid.window_step);
    assert!(fixed
        .grid
        .snap_notes
        .last()
        .unwrap()
        .starts_with("PLANAR_HOST_LIFT_REFINED_V1"));
    let unchanged = resolve_policy(&id, &plane(0.), &[], &policy).unwrap();
    assert_eq!(unchanged.base_scale, old.base_scale);
    assert!(unchanged.grid.snap_notes.is_empty());
}

fn quad_ring(
    id: &Identity,
    snapshot: &mut SnapshotFacts,
    cycles: &[(&str, &[usize])],
) -> Vec<Triangle> {
    let mut triangles = Vec::new();
    for (face, _) in &snapshot.faces {
        let v = &face.vertex_cycle;
        for (i, tri) in [[0, 1, 2], [0, 2, 3]].into_iter().enumerate() {
            triangles.push((
                format!("{}:{i}", face.face_id),
                face.face_id.clone(),
                tri.map(|j| v[j].clone()),
            ));
        }
    }
    for &(name, cycle) in cycles {
        let vertices: Vec<_> = cycle
            .iter()
            .map(|&i| snapshot.vertices[i].0.clone())
            .collect();
        let edges: Vec<_> = (0..cycle.len())
            .map(|i| {
                let (a, b) = (cycle[i], cycle[(i + 1) % cycle.len()]);
                let edge = format!("{}-{}", a.min(b), a.max(b));
                snapshot.edges.push((
                    edge.clone(),
                    vertices[i].clone(),
                    vertices[(i + 1) % cycle.len()].clone(),
                ));
                edge
            })
            .collect();
        snapshot.chains.push(cftuv_prepared::Chain {
            chain_id: name.into(),
            closed: true,
            vertices,
            edges,
        });
        snapshot.uses.push(cftuv_prepared::ChainUse {
            use_id: name.into(),
            chain_id: name.into(),
            owner_patch_id: id.owner_patch_id.clone(),
            patch_domain_id: id.patch_domain_id.clone(),
            loop_id: Some(name.into()),
            orientation: "A_START_TO_END".into(),
        });
    }
    triangles
}

#[test]
fn a_folded_wall_preserves_both_rims_in_one_uncut_chart() {
    let (id, _) = quad(0.);
    let vertices: Vec<_> = (0..16)
        .map(|i| {
            let x = (i % 4) as f64;
            [x, (i / 4) as f64, (x - 1.).max(0.)]
        })
        .collect();
    // Fold a grid with its middle square removed. No seam should bridge the window.
    let quads = [0, 1, 2, 4, 6, 8, 9, 10].map(|i| [i, i + 1, i + 5, i + 4]);
    let mut snapshot = faces(&vertices, &quads.each_ref().map(|q| q.as_slice()));
    let triangles = quad_ring(
        &id,
        &mut snapshot,
        &[
            ("outer", &[0, 1, 2, 3, 7, 11, 15, 14, 13, 12, 8, 4]),
            ("inner", &[5, 9, 10, 6]),
        ],
    );
    let policy = Policy {
        reach_cap: Some(Rat::from_i64(2)),
        selected_chain_use_ids: BTreeSet::from(["outer".into(), "inner".into()]),
        ..Default::default()
    };
    let metric = resolve_policy(&id, &snapshot, &triangles, &policy).unwrap();
    assert!(metric.band.is_none());
    for single in ["inner", "outer"] {
        let one = Policy {
            selected_chain_use_ids: BTreeSet::from([single.into()]),
            ..policy.clone()
        };
        let chosen = resolve_policy(&id, &snapshot, &triangles, &one).unwrap();
        assert!(chosen.band.is_none());
        assert_eq!(chosen.frame.coordinates, metric.frame.coordinates);
    }
    let recipe = metric.recipe.as_ref().unwrap();
    assert_eq!(recipe.ids.len(), 16);
    assert_eq!(recipe.boundary.len(), 16);
    let Some(cftuv_prepared::SurfaceLift::Lift(surface)) = metric.surface(metric.base_scale) else {
        panic!("missing lift")
    };
    assert_eq!(surface.triangles.len(), 16);
    assert!(surface.notes.head[1].contains("proposal_selection=HINGE_CLOSED_WINDOW_V1"));
    assert!(surface.notes.head[1].contains("PERIODIC_CUT_REQUIRED"));
}

#[test]
fn complete_column_cut_opens_two_chart_edges_but_shares_one_physical_normal() {
    use cftuv_domain_topology::BandRole;
    let (id, _) = quad(0.);
    let mut snapshot = faces(
        &[
            [1., 0., 0.],
            [0., 1., 0.],
            [-1., 0., 0.],
            [0., -1., 0.],
            [1., 0., 1.],
            [0., 1., 1.],
            [-1., 0., 1.],
            [0., -1., 1.],
        ],
        &[&[0, 1, 5, 4], &[1, 2, 6, 5], &[2, 3, 7, 6], &[3, 0, 4, 7]],
    );
    let triangles = quad_ring(
        &id,
        &mut snapshot,
        &[("top", &[4, 7, 6, 5]), ("bottom", &[0, 1, 2, 3])],
    );
    let both = Policy {
        reach_cap: Some(Rat::from_i64(2)),
        selected_chain_use_ids: BTreeSet::from(["top".into(), "bottom".into()]),
        ..Default::default()
    };
    assert!(matches!(resolve_policy(&id,&snapshot,&triangles,&both),
        Err(MetricFailure::Refused{outcome,..}) if outcome=="PERIODIC_CUT_PATH_UNAVAILABLE"));
    assert!(
        matches!(resolve(&id,&snapshot,&triangles), Err(MetricFailure::Refused{outcome,..}) if outcome=="PERIODIC_CUT_REQUIRED")
    );
    let policy = Policy {
        reach_cap: Some(Rat::from_i64(2)),
        selected_chain_use_ids: BTreeSet::from(["top".into()]),
        ..Default::default()
    };
    let metric = resolve_policy(&id, &snapshot, &triangles, &policy).unwrap();
    assert_eq!(
        metric.admission.certificate,
        "DevelopableBandChartCertificateV1"
    );
    assert!(!metric.band_is_reach_limited);
    let band = metric.band.as_ref().unwrap();
    assert_eq!(band.sides.len(), 10);
    let left = band
        .sides
        .iter()
        .find(|s| matches!(s.role, BandRole::CutLeft))
        .unwrap();
    let right = band
        .sides
        .iter()
        .find(|s| matches!(s.role, BandRole::CutRight))
        .unwrap();
    assert_eq!(left.edge, right.edge);
    assert_eq!(format!("{}|cut:R", left.start), right.end);
    assert_eq!(format!("{}|cut:R", left.end), right.start);
    assert_eq!(metric.chart_cycles.len(), 1);
    assert_eq!(metric.chart_ends.len(), 4);
    let recipe = metric.recipe.as_ref().unwrap();
    assert_eq!(recipe.boundary.len(), 10);
    for i in [100, 104] {
        let v = format!("vertex:{i}");
        let a = recipe.ids.binary_search(&v).unwrap();
        let b = recipe.ids.binary_search(&format!("{v}|cut:R")).unwrap();
        assert_ne!(recipe.chart[a], recipe.chart[b]);
        assert_eq!(recipe.positions[a], recipe.positions[b]);
        let normals = recipe.normals.as_ref().unwrap();
        assert_eq!(normals[a], normals[b]);
        assert!((normals[a][0] - 1.).abs() < 1e-14);
    }
    let Some(cftuv_prepared::SurfaceLift::Lift(surface)) = metric.surface(metric.base_scale) else {
        panic!("the open chart should lift")
    };
    assert_eq!(surface.triangles.len(), 8);
    assert!(surface.notes.head[1].contains("PERIODIC_CUT_REQUIRED"));
    assert!(surface
        .notes
        .after
        .iter()
        .any(|n| n[0] == "PERIODIC_CUT_SEAM_RESIDUAL"));
}
