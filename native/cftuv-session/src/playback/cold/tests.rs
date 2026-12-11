use super::*;
use crate::playback::{Refresh, Slot};
use cftuv_tick::domain::CertificateOrder;
use cftuv_tick::export::snapshot::analyzer::{analyze_with_classifier, select, SourceBuffers};
use rayon::ThreadPoolBuilder;

// The same four quads form either a planar patch with a hole or a closed column.
fn request(column: bool) -> ColdRequest {
    let positions = if column {
        [1., 0., 0., 0., 1., 0., -1., 0., 0., 0., -1., 0., 1., 0., 1., 0., 1., 1., -1., 0., 1., 0., -1., 1.]
    } else {
        [0., 0., 0., 10., 0., 0., 10., 10., 0., 0., 10., 0., 3., 3., 0., 6., 3., 0., 6., 6., 0., 3., 6., 0.]
    };
    let buffers = SourceBuffers {
        positions: &positions,
        edge_vertices: &[0, 1, 1, 2, 2, 3, 3, 0, 4, 5, 5, 6, 6, 7, 7, 4, 0, 4, 1, 5, 2, 6, 3, 7],
        edge_seams: &[0; 12],
        loop_vertices: &[0, 1, 5, 4, 1, 2, 6, 5, 2, 3, 7, 6, 3, 0, 4, 7],
        face_starts: &[0, 4, 8, 12],
        face_sizes: &[4; 4],
    };
    let analysis = analyze_with_classifier(buffers, "ring", None, |_| Ok(vec![vec![0, 1]])).unwrap();
    let facts = select(&analysis, if column { &[4, 5, 6, 7] } else { &[0] }).unwrap();
    ColdRequest {
        request: Request {
            revision: facts.revision,
            request_id: Some(facts.request_id),
            alpha: "0.25".into(),
            density: Some(1),
            reach: Some([2, 1]),
            orders: vec!["NATIVE".into(); 4],
            code_identity: "fixture".into(),
            ..Default::default()
        },
        patches: facts.patches,
        offset: 0.02,
        weld: Law { limit: 4., pivot: 1e-9, residual: 1e-9, sine: 1e-2, node: 1e-6, split: true, mean: true },
        policy: TickPolicy {
            uv_policy_id: cftuv_tick::domain::UV_DIRECT_STRIP.into(),
            topology_law: cftuv_tick::domain::SILHOUETTE_TOPOLOGY.into(),
            lift_law: cftuv_tick::admit::PRODUCT_LIFT_LAW.into(),
            decal_offset: String::new(),
            certificate: CertificateOrder::DEFAULT,
            full_checks: false,
        },
    }
}

fn check_history(column: bool, threads: usize) -> Counters {
    let stop = AtomicBool::new(false);
    let pool = Arc::new(ThreadPoolBuilder::new().num_threads(threads).stack_size(8 << 20).build().unwrap());
    let cold = request(column);
    let mut report = RetryReport::default();
    let domain = snapshot::prepare(&cold.patches[0], &cold.request, &mut report).unwrap();
    let mut expected = cftuv_tick::full_audit(&domain, "0.25", &cold.policy).unwrap();
    assert_eq!(expected.outcome, "MATERIALIZED", "{}", expected.detail);
    assert!(!report.plan_counters.is_empty());
    if !column {
        assert_eq!(report.creeping_walls, 10);
        assert_eq!(report.channels, 1);
        assert!(report.min_distance_micro > 0);
    }
    expected.counters.extend_from_slice(&report.plan_counters);
    expected.counters.extend(report.counters().map(|(name, value)| (name.into(), value as i64)));
    let start = cold.build(1, pool.clone(), &stop).unwrap().frame;
    assert_eq!(start.playback.slots[0].requires_export(), column);
    let row = start.patch_outcomes().next().unwrap().1;
    assert_eq!(row.counters, expected.counters);
    let lean = start.refresh(1, 0.3, Refresh::default(), &stop).unwrap();
    assert!(!lean.outcomes[0].counters.iter().any(|(name, _)| name == "CONVEYOR_ARRIVAL_LAWS"));
    let full = Refresh { commit: true, ..Default::default() };
    let wider = lean.refresh(2, 0.4, full, &stop).unwrap();
    let mut other = request(column);
    other.request.alpha = "0.4".into();
    let direct = other.build(2, pool, &stop).unwrap().frame;
    assert_eq!(wider.outcomes[0].counters, direct.outcomes[0].counters);
    assert_eq!(wider.model.base.frame_buffers(), direct.model.base.frame_buffers());
    let commit = wider.refresh(3, 0.25, full, &stop).unwrap();
    assert_eq!(commit.outcomes[0].counters, expected.counters);
    assert_eq!(row.counters, expected.counters);
    assert_eq!(commit.model.base.frame_buffers(), start.model.base.frame_buffers());
    expected.counters
}

#[test]
fn hole_channel_and_creeping_wall_counters_survive_resident_commits() {
    assert_eq!(check_history(false, 1), check_history(false, 12));
}

#[test]
fn rebuilt_band_chart_reports_its_own_preparation() {
    assert_eq!(check_history(true, 1), check_history(true, 12));
}

#[test]
fn a_plane_retry_reports_only_its_own_preparation_even_on_a_second_refusal() {
    let cold = request(false);
    let engine = Arc::new(EngineSession::new(cold.request.revision.clone(), 1, 0));
    let refused = |key, detail: &str| {
        let mut domain = OpenedWire::Refused(Default::default());
        if let OpenedWire::Refused(reason) = &mut domain {
            reason.outcome = "FACES_DID_NOT_ASSEMBLE".into();
            reason.detail = detail.into();
        }
        engine.insert_prepared(key, domain).unwrap()
    };
    let mut policy = cold.policy;
    policy.full_checks = true;
    let mut slot = Slot {
        patch: 0,
        id: "main".into(),
        main: Some(refused("main", "DENSITY_RATIONAL_AUTHORITY_EXHAUSTED")),
        retry: Some(refused("retry", "SECOND")),
        source: Some(Source {
            patch: cold.patches[0].clone(),
            request: Arc::new(cold.request),
            rebuild: false,
            main_counters: vec![("CONVEYOR_ARRIVAL_LAWS".into(), 7)],
            retry_counters: vec![("CONVEYOR_ARRIVAL_LAWS".into(), 5)],
        }),
    };
    let second = slot.tick("0.25", &policy).unwrap();
    assert!(second.detail.contains("cause DENSITY_RATIONAL_AUTHORITY_EXHAUSTED"));
    assert_eq!(second.counters, [("CONVEYOR_ARRIVAL_LAWS".into(), 5)]);
    slot.retry = None;
    let fresh = slot.tick("0.25", &policy).unwrap();
    assert_eq!(fresh.outcome, "MATERIALIZED");
    assert!(fresh.diagnostics[0].contains("SOURCE_SNAP_PLANE_PRESERVED_RETRY_V1"));
    assert!(fresh.counters.contains(&("CONVEYOR_HOLE_CHANNEL_V1_CHANNELS".into(), 1)));
    assert!(!fresh.counters.contains(&("CONVEYOR_ARRIVAL_LAWS".into(), 7)));
}
