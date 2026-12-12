use super::*;
use crate::{domain::CertificateOrder, TickPolicy};
use cftuv_prepared::{encode, encode_refusal, PreparationRefusalV1, TopologyOperand};

fn session() -> Arc<EngineSession> {
    Arc::new(EngineSession::new("rev-1".into(), 7, 1024))
}

fn policy(full_checks: bool) -> TickPolicy {
    TickPolicy {
        uv_policy_id: crate::domain::UV_DIRECT_STRIP.into(),
        topology_law: "SILHOUETTE_TOPOLOGY_V1".into(),
        lift_law: crate::admit::PRODUCT_LIFT_LAW.into(),
        decal_offset: String::new(),
        certificate: CertificateOrder::DEFAULT,
        full_checks,
    }
}

fn wire() -> Vec<u8> {
    let mut value = crate::domain_tests::domain();
    value.program.geometry = None;
    value.program.operand = TopologyOperand::Sources;
    value.frame.lattice_scale = None;
    value.materialize.as_mut().unwrap().stations.table.scale = 1;
    encode(&value).unwrap()
}

#[test]
fn concurrent_aliases_share_one_decode_one_program_and_one_drag() {
    let engine = session();
    let bytes = wire();
    std::thread::scope(|scope| {
        for _ in 0..12 {
            scope.spawn(|| {
                let handle = engine.open("one", &bytes).unwrap();
                handle.warm().unwrap();
                assert!(handle.coverage("0.25", |_, coverage| coverage.outcome == "EXACT").unwrap());
            });
        }
    });
    let counts = engine.stats();
    assert_eq!((counts["opened"], counts["decode_calls"], counts["hits"], counts["repeat_decodes"]), (1, 1, 11, 0));
    assert_eq!(counts["warm_replays"], 1);
    assert_eq!(counts["resident_wire_bytes"], bytes.len() as u64);
    assert_eq!(engine.domain("one").unwrap().stats(), Ok((0, 1, 0)));
    assert_eq!(engine.open("one", b"other").err().unwrap(), "INPUT:ENGINE_DOMAIN_KEY_CONFLICT");
    assert_eq!(engine.stats()["decode_calls"], 1);
}

#[test]
fn a_new_generation_or_reused_key_never_revives_an_old_handle() {
    let engine = session();
    let other = session();
    let handle = engine.open("one", &wire()).unwrap();
    assert_ne!(engine.session_id(), other.session_id());
    assert_eq!(engine.generation(), 7);
    assert_eq!(handle.check_owner(&other).unwrap_err(), "RUN:ENGINE_SESSION_STALE");
    assert!(engine.drop_domain("one"));
    assert!(!engine.drop_domain("one"));
    let fresh = engine.open("one", &wire()).unwrap();
    assert_eq!(handle.warm().unwrap_err(), STALE_DOMAIN);
    fresh.warm().unwrap();
    engine.cancel();
    assert_eq!(fresh.tick("0.25", &policy(false)).unwrap_err(), "RUN:CANCELLED");
    assert_eq!(fresh.declined(), "");
    assert_eq!(engine.open("one", &wire()).err().unwrap(), "RUN:CANCELLED");
    engine.release();
    engine.release();
    engine.cancel();
    assert_eq!(fresh.tick("0.25", &policy(true)).unwrap_err(), CLOSED);
    assert_eq!(engine.stats()["resident"], 0);
    assert_eq!(engine.stats()["dropped"], 2);
    assert_eq!(engine.stats()["resident_wire_bytes"], 0);
}

#[test]
fn preparation_failure_and_corrupt_wire_keep_distinct_named_outcomes() {
    let engine = session();
    let bytes = encode_refusal(&PreparationRefusalV1 { outcome: "BUDGET_EXHAUSTED".into(), detail: "test".into() }).unwrap();
    let refused = engine.open("refused", &bytes).unwrap();
    refused.warm().unwrap();
    let invalid = engine.open("broken", b"invalid").unwrap();
    let stale = Arc::new(EngineSession::new("other revision".into(), 8, 0));
    let mismatch = stale.open("one", &wire()).unwrap();
    for full in [true, false] {
        let asked = policy(full);
        let answer = refused.tick("0.25", &asked).unwrap();
        assert_eq!(answer.outcome, crate::COVERAGE_IS_NOT_EXACT);
        assert_eq!(answer.detail, "preparation:BUDGET_EXHAUSTED: test");
        assert!(invalid.declined().starts_with("INPUT:PREPARED_WIRE_"));
        assert_eq!(invalid.tick("0.25", &asked).unwrap_err(), invalid.declined());
        assert_eq!(mismatch.tick("0.25", &asked).unwrap_err(), "INPUT:ENGINE_SOURCE_REVISION_MISMATCH");
    }
    assert_eq!(engine.stats()["warm_replays"], 0);
}

#[test]
fn a_panic_cannot_leave_a_readable_memo_or_publish_a_commit() {
    let engine = session();
    let handle = engine.open("one", &wire()).unwrap();
    let reason = handle.coverage("0.25", |_, _| panic!("test panic")).unwrap_err();
    assert_eq!(reason, "INTERNAL:TICK_DOMAIN_PANIC: test panic");
    assert_eq!(handle.declined(), reason);
    assert_eq!(handle.tick("0.25", &policy(true)).unwrap_err(), reason);
}

#[test]
fn a_release_during_work_discards_the_answer_even_while_the_slot_is_borrowed() {
    let engine = session();
    let handle = engine.open("one", &wire()).unwrap();
    let answer = handle.coverage("0.25", |_, _| engine.release());
    assert_eq!(answer.unwrap_err(), CLOSED);
    assert_eq!(engine.stats()["resident"], 0);
}

#[test]
fn full_checks_have_their_own_budget_and_history_in_both_directions() {
    let engine = session();
    let bytes = wire();
    let resident = engine.open("one", &bytes).unwrap();
    let drag = policy(false);
    let commit = policy(true);
    for width in ["0.25", "0.999999999", "1", "1.000000001", "1", "0.999999999", "0.25"] {
        let _ = resident.tick(width, &drag);
        let stats = resident.stats().unwrap();
        let fresh = crate::OpenedWire::from_wire(&bytes).unwrap();
        let expected = crate::tick_opened(&fresh, &mut crate::DomainMemo::new(), width, &commit).map_err(|error| error.reason());
        assert_eq!(resident.tick(width, &commit), expected);
        assert_eq!(resident.stats().unwrap(), stats);
    }
    assert_eq!(engine.stats()["decode_calls"], 1);
    assert_eq!(engine.stats()["commit_ticks"], 7);
    assert_eq!(engine.stats()["drag_ticks"], 7);
}
