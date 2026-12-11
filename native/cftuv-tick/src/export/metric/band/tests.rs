use super::*;
use cftuv_prepared::{Chain, ChainUse};

fn grid(cols: i64, rows: i64) -> Mesh {
    let mut mesh = Mesh {
        positions: BTreeMap::new(),
        triangles: vec![],
        straight: vec![],
        source_scale: 1,
        budget: unfold::half(),
        previous_refusals: vec![],
    };
    for x in 0..=cols {
        for y in 0..=rows {
            let name = format!("{x}{y}");
            mesh.positions
                .insert(name.clone(), [x, y, 0].map(Rat::from_i64));
            if x == cols || y == rows {
                continue;
            }
            let v = [
                name.clone(),
                format!("{}{y}", x + 1),
                format!("{}{}", x + 1, y + 1),
                format!("{x}{}", y + 1),
            ];
            for (i, ids) in [[0, 1, 2], [0, 2, 3]].into_iter().enumerate() {
                mesh.triangles.push((
                    format!("{name}/{i}"),
                    name.clone(),
                    ids.map(|j| v[j].clone()),
                ));
            }
        }
    }
    mesh
}

#[test]
fn exact_reach_selects_whole_faces_and_requires_one_component() {
    let mesh = grid(6, 3);
    let (band, first) = support::select(&mesh, &[("00", "10")], &Rat::one()).unwrap();
    assert_eq!(first, Some("02/0"));
    assert_eq!(band.triangles.len(), 10);
    assert!(band.positions.contains_key("22"));
    assert!(!band.positions.contains_key("32"));
    let result = support::select(&mesh, &[("00", "10"), ("50", "60")], &unfold::half());
    assert_eq!(
        result.err().unwrap(),
        refused(
            "DEVELOPABLE_BAND_SUPPORT_DISCONNECTED",
            "the selected chains of the domain lie in 2 separate components of the \
             support within reach 0.5 m: one chart cannot cover them",
        ),
    );
    let result = support::select(&mesh, &[("00", "32")], &unfold::half());
    assert_eq!(
        result.err().unwrap(),
        unresolved("the rim edge 00->32 is carried by no owner triangle")
    );
}

#[test]
fn supporting_faces_meeting_at_one_vertex_close_the_entire_fan() {
    let mut mesh = grid(5, 4);
    for (v, p) in &mut mesh.positions {
        if !["42", "43", "23", "13", "11", "10", "20"].contains(&v.as_str()) {
            p[2] = Rat::from_i64(10);
        }
    }
    let (band, _) = support::select(&mesh, &[("10", "20")], &Rat::from_i64(8)).unwrap();
    for face in ["21", "30"] {
        assert_eq!(band.triangles.iter().filter(|t| t.1 == face).count(), 2);
    }
    assert!(band.triangles.len() < mesh.triangles.len());
    let topology = unfold::topology(&band).unwrap();
    assert!(topology.fans["31"].1);
}

#[test]
fn directed_rim_respects_domain_orientation_and_ambiguity() {
    let identity = Identity {
        patch_domain_id: "owner".into(),
        ..Default::default()
    };
    let usage = |name: &str, domain: &str| ChainUse {
        use_id: name.into(),
        chain_id: "chain".into(),
        owner_patch_id: "p".into(),
        patch_domain_id: domain.into(),
        loop_id: None,
        orientation: "B_START_TO_END".into(),
    };
    let mut snapshot = SnapshotFacts {
        chains: vec![Chain {
            chain_id: "chain".into(),
            closed: false,
            vertices: ["20", "10", "00"].map(String::from).into(),
            edges: vec!["b".into(), "a".into()],
        }],
        uses: vec![usage("foreign", "other"), usage("selected", "owner")],
        ..Default::default()
    };
    let mut policy = Policy::default();
    policy.selected_chain_use_ids.insert("foreign".into());
    assert!(Request::read(&identity, &snapshot, &policy)
        .unwrap()
        .is_none());
    policy.selected_chain_use_ids.insert("selected".into());
    let request = Request::read(&identity, &snapshot, &policy)
        .unwrap()
        .unwrap();
    assert_eq!(request.rim, [("00", "10"), ("10", "20")]);
    assert_eq!(request.uses[&("00", "10")], Some(("selected", "a")));
    snapshot.uses.push(usage("duplicate", "owner"));
    let request = Request::read(&identity, &snapshot, &policy)
        .unwrap()
        .unwrap();
    let mesh = grid(2, 1);
    let topology = unfold::topology(&mesh).unwrap();
    let result = boundary::cycle(&snapshot, &mesh, &topology, &request, &[]);
    assert_eq!(
        result.err().unwrap(),
        unresolved("the support boundary side 00->10 belongs to more than one ChainUse")
    );
}

fn chart(points: &[(&str, i64, i64)]) -> Chart {
    Chart {
        nodes: points
            .iter()
            .map(|&(name, x, y)| (name.to_owned(), [x, y].map(Rat::from_i64)))
            .collect(),
        chart_scale: 1000,
        admission: Admission {
            planar_metric: true,
            certificate: String::new(),
            planarity: None,
            stretch: None,
            boundary_overlaps: 0,
            width: None,
        },
        notes: Default::default(),
    }
}

fn side(start: &str, end: &str, role: BandRole) -> BandSide {
    BandSide {
        role,
        edge: format!("{start}{end}"),
        start: start.into(),
        end: end.into(),
        use_id: None,
    }
}

#[test]
fn reach_margin_uses_interior_projections_and_the_exact_cap() {
    let chart = chart(&[
        ("a", 0, 0),
        ("b", 1000, 0),
        ("c", 750, 500),
        ("d", 1500, 600),
    ]);
    let sides = [
        side("a", "b", BandRole::Rim),
        side("d", "c", BandRole::ReachWall),
    ];
    let gap = boundary::margin(&chart, &sides).unwrap();
    let cap = unfold::half();
    assert_eq!(gap, Some(cap.mul(&cap)));
    assert_eq!(
        certified_margin(gap.clone(), &cap, &Rat::one(), 3).unwrap(),
        "0.5"
    );
    let larger = cap.add(&Rat::reduced(IBig::ONE, UBig::ONE << 80usize));
    for value in [gap, None] {
        let err = certified_margin(value, &larger, &Rat::one(), 3).unwrap_err();
        assert!(
            matches!(err,MetricFailure::Refused{outcome,..} if outcome=="CHART_REACH_SHORT_OF_CAP")
        );
    }
}

#[test]
fn seam_is_measured_only_in_reach_and_both_cut_bounds_refuse_by_name() {
    let mut chart = chart(&[
        ("a", 0, 0),
        ("b", 0, 100),
        ("c", 0, 250),
        ("a|cut:R", 1000, 0),
        ("b|cut:R", 1000, 104),
        ("c|cut:R", 1000, 270),
        ("x", 100, 0),
        ("y", 900, 0),
    ]);
    let path = ["a", "b", "c"].map(String::from);
    let sides = [
        side("a", "x", BandRole::Rim),
        side("y", "a|cut:R", BandRole::Rim),
    ];
    let cap = Rat::reduced(1.into(), 10u32.into());
    measure::certify(&mut chart, &sides, &path, Some(&cap)).unwrap();
    assert_eq!(
        chart.notes.after[0][2],
        "cut_vertex=a path_edges=2 seam_residual_m=0.002"
    );
    let err = measure::certify(&mut chart, &sides, &path, None).unwrap_err();
    assert!(
        matches!(err,MetricFailure::Refused{outcome,detail} if outcome=="PERIODIC_CUT_SEAM_RESIDUAL_EXCEEDED" && detail.contains("3 of 3"))
    );
    chart.nodes.get_mut("x").unwrap()[1] = Rat::from_i64(20);
    let err = measure::certify(&mut chart, &sides, &path, Some(&cap)).unwrap_err();
    assert!(
        matches!(err,MetricFailure::Refused{outcome,..} if outcome=="PERIODIC_CUT_BISECTOR_DEVIATION_EXCEEDED")
    );
    let err = measure::certify(&mut chart, &sides[..1], &path, Some(&cap)).unwrap_err();
    assert_eq!(
        err,
        no_path("the cut vertex a has 1 outgoing and 0 incoming sides of the strip boundary")
    );
}

#[test]
fn ring_cut_crosses_whole_faces_and_refuses_a_rim_on_both_loops() {
    // Wrap the grid around a square column, preserving its two triangles per face.
    let mut mesh = grid(4, 2);
    for (_, _, vertices) in &mut mesh.triangles {
        for v in vertices {
            if v.starts_with('4') {
                v.replace_range(..1, "0");
            }
        }
    }
    mesh.positions.clear();
    for (i, [x, y]) in [[1, 0], [0, 1], [-1, 0], [0, -1]].into_iter().enumerate() {
        for z in 0..=2 {
            mesh.positions
                .insert(format!("{i}{z}"), [x, y, z].map(Rat::from_i64));
        }
    }
    mesh.straight = vec![
        ["00", "01", "02"].map(String::from).into(),
        ["10", "11", "12"].map(String::from).into(),
    ];
    let topology = unfold::topology(&mesh).unwrap();
    let err = cut::path(&mesh, &topology, &[("12", "02"), ("00", "10")]).unwrap_err();
    assert!(
        matches!(err, MetricFailure::Refused {outcome,..} if outcome=="PERIODIC_CUT_PATH_UNAVAILABLE")
    );
    let path = cut::path(&mesh, &topology, &[("12", "02")]).unwrap();
    assert_eq!(path, ["12", "11", "10"]);
    cut::open(&mut mesh, &topology, &path).unwrap();
    assert_eq!(mesh.straight.len(), 1);
    assert_eq!(mesh.straight[0], ["00", "01", "02"]);
    for v in path {
        assert_eq!(mesh.positions[&right(&v)], mesh.positions[&v]);
    }
    let disk = unfold::topology(&mesh).unwrap();
    assert_eq!((disk.loops, disk.euler), (1, 1));
}
