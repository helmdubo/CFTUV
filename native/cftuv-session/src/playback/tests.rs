use super::*;
use crate::frame_mesh::FrameBuffers;
use cftuv_tick::domain::CertificateOrder;
use rayon::ThreadPoolBuilder;

// Synthetic unit fixtures from quad_row_bundle(2) at density 1, edges 0, 1 and 2.
// Both sides of patch 0 advance. At width 1 their fronts meet. Patch 1 has only one source.
const REVISION: &str = "host-source:086a714bd34c4b0974c569cf04c7e82b6c170d8d702de8f962582b2e4e714a4a:playback";
const WIRES: [&[u8]; 2] = [include_bytes!("fixtures/left.wire"), include_bytes!("fixtures/right.wire")];
const IDS: [&str; 2] = ["host-v0:patch-domain:1abf831a31458c069cc53673", "host-v0:patch-domain:11313293d830a4fc7dd16998"];

fn button(threads: usize) -> Arc<Frame> {
    let engine = Arc::new(EngineSession::new(REVISION.to_string(), 1, 1 << 20));
    let law = weld();
    let policy = policy();
    playback(threads, engine, law, policy)
}

fn weld() -> Law {
    Law { limit: 4., pivot: 1e-9, residual: 1e-9, sine: 1e-2, node: 1e-6, split: true, mean: true }
}

fn policy() -> TickPolicy {
    TickPolicy {
        uv_policy_id: cftuv_tick::domain::UV_DIRECT_STRIP.into(),
        topology_law: cftuv_tick::domain::SILHOUETTE_TOPOLOGY.into(),
        lift_law: cftuv_tick::admit::PRODUCT_LIFT_LAW.into(),
        decal_offset: String::new(),
        certificate: CertificateOrder::DEFAULT,
        full_checks: false,
    }
}

fn playback(threads: usize, engine: Arc<EngineSession>, law: Law, policy: TickPolicy) -> Arc<Frame> {
    let mut inputs = Vec::new();
    for i in 0..2 {
        let handle = engine.open(IDS[i], WIRES[i]).unwrap();
        let origin = handle.tick("0.25", &policy).unwrap();
        inputs.push(Seed { patch: i as i64, id: IDS[i].into(), main: Some(IDS[i].into()), retry: None, source: None, origin: Arc::new(origin) });
    }
    let pool = Arc::new(ThreadPoolBuilder::new().num_threads(threads).stack_size(8 << 20).build().unwrap());
    engine.playback(inputs, 0.25, 0.02, law, policy, pool).unwrap()
}

type History = Vec<(FrameBuffers, String, Vec<(String, Vec<String>)>)>;

fn replay(threads: usize) -> History {
    let original = button(threads);
    let stop = AtomicBool::new(false);
    let mut frame = original.clone();
    let first = original.model.base.frame_buffers();
    let mut history = Vec::new();
    for (i, alpha) in [0.5, 0.999999, 1., 1.000001, 1., 0.999999, 0.5, 1.1, 0.7].into_iter().enumerate() {
        let preview = frame.preview(alpha, true).unwrap();
        assert!(preview.positions.iter().chain(&preview.uvs).all(|x| x.is_finite()));
        let accepted = frame.refresh(i as u64 + 1, alpha, Refresh::default(), &stop).unwrap();
        let outcomes = accepted.outcomes.iter().map(|o| (o.outcome.clone(), o.diagnostics.clone())).collect();
        history.push((accepted.model.base.frame_buffers(), accepted.layout_digest.clone(), outcomes));
        frame = accepted;
    }
    assert_ne!(history[1].1, history[3].1);
    assert_eq!(history[1], history[5]);
    assert_eq!(history[0], history[6]);
    let committed = frame.refresh(10, 0.7, Refresh { commit: true, ..Default::default() }, &stop).unwrap();
    assert!(committed.outcomes.iter().all(|row| row.commit_records.is_some()));
    assert_eq!(committed.model.base.frame_buffers(), frame.model.base.frame_buffers());
    let held = committed.model.base.frame_buffers();
    let _move_again = committed.preview(1.1, false).unwrap();
    stop.store(true, Ordering::Release);
    assert!(committed.refresh(11, 1.1, Refresh::default(), &stop).is_err());
    assert_eq!(held, committed.model.base.frame_buffers());
    let outcomes = committed.outcomes.iter().map(|o| (o.outcome.clone(), o.diagnostics.clone())).collect();
    history.push((held, committed.layout_digest.clone(), outcomes));
    assert_eq!(original.model.base.frame_buffers(), first);
    let stats = committed.session().stats();
    assert_eq!(stats["decode_calls"], 2);
    assert_eq!(stats["repeat_decodes"], 0);
    committed.session().release();
    assert!(frame.preview(0.5, false).is_err());
    history
}

#[test]
fn autonomous_move_settle_layout_commit_and_cancel() {
    assert_eq!(replay(1), replay(12));
}

#[test]
fn a_staged_commit_inherits_only_a_compatible_history_and_keeps_the_origin_immutable() {
    let base = button(2);
    let stop = AtomicBool::new(false);
    let prior = base.refresh(1, 0.251, Refresh::default(), &stop).unwrap();
    let before = prior.model.base.frame_buffers();
    let (candidate, check) = base.checked_against(&prior).unwrap();
    assert_eq!(check.alpha, base.model.base.alpha);
    assert_eq!(check.refusal, "");
    assert!(check.checked > 0);
    assert_eq!(base.model.base.frame_buffers(), candidate.model.base.frame_buffers());
    assert_eq!(candidate.event, 0);
    assert_eq!(candidate.ticks, 0);
    assert!(matches!(base.checked_against(&button(1)), Err(name) if name == "PLAYBACK_FOREIGN_COMMIT"));
    assert!(matches!(prior.checked_against(&base), Err(name) if name == "PLAYBACK_FOREIGN_COMMIT"));
    drop(candidate);
    assert_eq!(before, prior.model.base.frame_buffers());
}

fn cold() -> cold::ColdRequest {
    use cftuv_tick::export::snapshot::{Chain, Face, Loop, PatchFacts, Request, Triangle};
    let mut patch = PatchFacts { id: 7, selected: vec![0, 2], ..Default::default() };
    let mut boundary = Loop { kind: "OUTER".into(), corners: Vec::new(), chains: Vec::new() };
    for (i, position) in [[0., 0., 0.], [4., 0., 0.], [4., 4., 0.], [0., 4., 0.]].into_iter().enumerate() {
        let i = i as i64;
        let next = (i + 1) % 4;
        patch.vertices.push((i, position));
        patch.edges.push((i, [i, next]));
        boundary.corners.push([(i + 3) % 4, i, i]);
        boundary.chains.push(Chain {
            source: i,
            source_closed: false,
            neighbour: "MESH_BORDER".into(),
            closed: false,
            vertices: vec![i, next],
            edges: vec![i],
        });
    }
    patch.loops.push(boundary);
    let normal = [0., 0., 1.];
    patch.triangles.push(Triangle { id: 1, face: 9, vertices: [0, 1, 2], edges: [Some(1), None, Some(0)], normal });
    patch.triangles.push(Triangle { id: 2, face: 9, vertices: [0, 2, 3], edges: [Some(2), Some(3), None], normal });
    patch.faces.push(Face { id: 9, vertices: (0..4).collect(), edges: (0..4).collect(), normal, triangles: vec![1, 2] });
    cold::ColdRequest {
        request: Request {
            revision: REVISION.into(),
            alpha: "0.25".into(),
            density: Some(1),
            orders: vec!["NATIVE".into(); 4],
            code_identity: "fixture".into(),
            ..Default::default()
        },
        patches: vec![patch],
        offset: 0.02,
        weld: weld(),
        policy: policy(),
    }
}

#[test]
fn analyzer_to_commit_uses_no_transport_and_does_not_mutate_the_accepted_result() {
    let mut histories = Vec::new();
    for threads in [1, 12] {
        let stop = AtomicBool::new(false);
        let pool = Arc::new(ThreadPoolBuilder::new().num_threads(threads).stack_size(8 << 20).build().unwrap());
        let start = cold().build(17, pool.clone(), &stop).unwrap().frame;
        assert_eq!(start.session().generation(), 17);
        assert_eq!(start.model.base.domains.len(), 1, "{:?}", start.named_failures());
        let keep = start.model.base.frame_buffers();
        let mut history = vec![start.model.base.frame_buffers()];
        let mut current = start.clone();
        for (i, alpha) in [0.5, 1., 1.5, 0.25].into_iter().enumerate() {
            let commit = i >= 2;
            current = current.refresh(i as u64 + 1, alpha, Refresh { commit, ..Default::default() }, &stop).unwrap();
            if commit {
                assert!(current.outcomes[0].commit_records.is_some());
            }
            history.push(current.model.base.frame_buffers());
        }
        assert_eq!(keep, current.model.base.frame_buffers());
        assert_eq!(keep, start.model.base.frame_buffers());
        let stats = start.session().stats();
        assert_eq!((stats["decode_calls"], stats["wire_bytes"], stats["warm_replays"]), (0, 0, 0));
        histories.push(history);
        let mut duplicate = cold();
        duplicate.patches.push(duplicate.patches[0].clone());
        assert_eq!(duplicate.build(18, pool.clone(), &stop).err().unwrap(), "INPUT:COLD_DUPLICATE_PATCH");
        stop.store(true, Ordering::Release);
        assert_eq!(cold().build(19, pool, &stop).err().unwrap(), "RUN:COLD_CANCELLED");
        assert!(start.preview(0.5, true).is_ok());
        start.session().release();
        assert!(current.preview(0.5, true).is_err());
    }
    assert_eq!(histories[0], histories[1]);
}

fn replay_source(threads: usize) -> History {
    use cftuv_tick::export::snapshot::analyzer::{analyze, select, SourceBuffers};
    let input = SourceBuffers {
        positions: &[0., 0., 0., 2., 0., 0., 2., 2., 0., 0., 2., 0.],
        edge_vertices: &[0, 1, 1, 2, 2, 3, 3, 0],
        edge_seams: &[0; 4],
        loop_vertices: &[0, 1, 2, 3],
        face_starts: &[0],
        face_sizes: &[4],
    };
    let selected = select(&analyze(input, "quad", None).unwrap(), &[0, 2]).unwrap();
    let contour = crate::contour::Contour::from_facts(&selected.patches).unwrap();
    assert!(!contour.preview(0.25, 0.02, &Default::default()).points.is_empty());
    let mut request = cold();
    request.request.revision = selected.revision;
    request.request.request_id = Some(selected.request_id);
    request.patches = selected.patches;
    let stop = AtomicBool::new(false);
    let pool = Arc::new(ThreadPoolBuilder::new().num_threads(threads).stack_size(8 << 20).build().unwrap());
    let button = request.build(6, pool, &stop).unwrap().frame;
    assert_eq!(button.model.base.domains.len(), 1, "{:?}", button.named_failures());
    let first = button.model.base.frame_buffers();
    let mut history = Vec::new();
    let mut frame = button.clone();
    for (index, alpha) in [0.5, 0.999999, 1., 1.000001, 1., 0.999999, 0.5, 0.5].into_iter().enumerate() {
        let preview = frame.preview(alpha, true).unwrap();
        assert!(preview.positions.iter().chain(&preview.uvs).all(|x| x.is_finite()));
        let commit = index == 7;
        frame = frame.refresh(index as u64 + 1, alpha, Refresh { commit, ..Default::default() }, &stop).unwrap();
        let outcomes = frame.outcomes.iter().map(|o| (o.outcome.clone(), o.diagnostics.clone())).collect();
        history.push((frame.model.base.frame_buffers(), frame.layout_digest.clone(), outcomes));
    }
    assert_ne!(history[1].1, history[3].1);
    assert_eq!(history[1], history[5]);
    assert_eq!(history[0].0, history[7].0);
    assert!(frame.outcomes[0].commit_records.is_some());
    let saved = frame.model.base.frame_buffers();
    stop.store(true, Ordering::Release);
    assert!(frame.refresh(9, 0.2, Refresh::default(), &stop).is_err());
    assert_eq!(frame.model.base.frame_buffers(), saved);
    assert_eq!(button.model.base.frame_buffers(), first);
    let stats = frame.session().stats();
    assert_eq!((stats["decode_calls"], stats["wire_bytes"], stats["warm_replays"]), (0, 0, 0));
    frame.session().release();
    assert!(frame.preview(1., false).is_err());
    history
}

#[test]
fn flat_mesh_to_confirmed_frame_needs_neither_python_nor_serialized_domains() {
    assert_eq!(replay_source(1), replay_source(12));
}

#[test]
fn changing_offset_reprices_without_replacing_the_accepted_frame() {
    let stop = AtomicBool::new(false);
    let pool = Arc::new(ThreadPoolBuilder::new().num_threads(2).stack_size(8 << 20).build().unwrap());
    let original = cold().build(1, pool.clone(), &stop).unwrap().frame;
    let mut fresh = cold();
    fresh.offset = 0.005;
    fresh.policy.decal_offset = "1/200".into();
    let expected = fresh.build(2, pool, &stop).unwrap().frame;
    let committed = original.refresh_at(1, 0.25, Refresh { commit: true, ..Default::default() }, &stop, Some((0.005, "1/200".into()))).unwrap();
    assert_eq!(original.offset(), 0.02);
    assert_eq!(committed.offset(), 0.005);
    assert_eq!(committed.model.base.frame_buffers(), expected.model.base.frame_buffers());
    assert!(Arc::ptr_eq(original.session(), committed.session()));
    assert_eq!(committed.session().stats()["decode_calls"], 0);
}

#[test]
fn a_bad_width_is_local_but_a_panicking_domain_retires_the_generation() {
    let stop = AtomicBool::new(false);
    let pool = Arc::new(ThreadPoolBuilder::new().num_threads(1).stack_size(8 << 20).build().unwrap());
    let original = cold().build(1, pool, &stop).unwrap().frame;
    let saved = original.model.base.frame_buffers();
    let domain = original.playback.slots[0].main.as_ref().unwrap();
    let result = domain.tick_as::<()>("0.3", &policy(), |_| Err(cftuv_tick::Decline::AtWidth("SAMPLE".into())));
    assert_eq!(result.unwrap_err(), "AT_WIDTH:SAMPLE");
    assert_eq!(domain.tick("0.25", &policy()).unwrap().outcome, "MATERIALIZED");
    let failed = domain.tick_as::<()>("0.25", &policy(), |_| panic!("fixture"));
    assert!(failed.unwrap_err().contains("INTERNAL:TICK_DOMAIN_PANIC: fixture"));
    assert!(original.session().check().is_err());
    assert!(original.preview(0.5, true).is_err());
    assert_eq!(saved, original.model.base.frame_buffers());
}
