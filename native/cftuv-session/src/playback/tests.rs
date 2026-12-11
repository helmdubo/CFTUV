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
