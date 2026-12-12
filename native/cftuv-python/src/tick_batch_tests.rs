//! TICK_BATCH_THREADS_V1 on synthetic prepared domains (no owner data): the batch of a frame answers the same bytes, declines and kept
//! declines at 1 and N threads, in the order of its entries; a wire opened in the batch answers as the open handle; a handle twice in one batch is
//! ticked in order; a panic is that entry's named decline, under the handle's lock too; a cancelled entry touches nothing; a single tick and a
//! batch on one handle at once answer what each answers alone; a new thread count builds its own pool; the coverage seam's batch is the single seam.

use cftuv_core::num::{IBig, UBig};
use cftuv_core::rat::{Coef, Rat};
use cftuv_core::sqrt_sum::{SqrtSum, Term};
use cftuv_prepared::*;
use cftuv_tick::TickPolicy;

use super::{checked_threads, pool_of, run_grouped, tick_all, Slot, Stop, TickCancelV1, Ticked, MAX_TICK_THREADS};
use crate::tick_domain::TickDomain;

fn rat(numerator: i64, denominator: i64) -> Rat {
    Rat::new(IBig::from(numerator), IBig::from(denominator)).unwrap()
}

fn sum(numerator: i64) -> SqrtSum {
    let terms = if numerator == 0 { vec![] } else { vec![Term { radicand: UBig::from(1u8), coef: Coef::int(IBig::from(numerator)) }] };
    SqrtSum::from_terms(terms).unwrap()
}

/// The triangle `(i, 0), (i + 1, 0), (i + 1, 1)` grown from its bottom edge: the front `y = t * sqrt(q)`.
fn face(index: i64, q: i64) -> Face {
    Face {
        owner: vec![index, 0, index + 1, 0],
        source_start: (index, 0),
        source_end: (index + 1, 0),
        points: vec![(sum(index), sum(0)), (sum(index + 1), sum(0)), (sum(index + 1), sum(1))],
        doubled_area: sum(1),
        line: Some(Line { a: rat(0, 1), b: rat(1, 1), c: rat(0, 1), q: rat(q, 1) }),
    }
}

/// A domain of `faces` triangles whose coverage the tick computes from its sources (`q` 6 pays articles; a small `cap` exhausts them).
fn wire(faces: i64, q: i64, cap: u64) -> Vec<u8> {
    let id = |text: &str| format!("host-v0:{text}:00000000");
    let value = PreparedDomainV1 {
        identity: Identity {
            patch_domain_id: id("patch-domain"),
            owner_patch_id: id("patch"),
            source_revision: "rev-1".into(),
            decal_request_id: id("request"),
            code_identity: "('kernel', 'NATIVE')".into(),
            orders: vec!["NATIVE".into(); 4],
            budget: Some(WorkBudget {
                mode: "BOUNDED".into(),
                cap: Some(cap),
                stage: "PREPARE".into(),
                domain_id: id("patch-domain"),
                superlevel: String::new(),
                spent: [5, 4, 3, 2, 1, 0],
            }),
        },
        program: CoverageProgram { sources: b"{}".to_vec(), geometry: None, supports: None, topology: b"{}".to_vec(), operand: TopologyOperand::Sources },
        regions: vec![Region {
            region_id: id("region"),
            bridge_outcome: "EXACT".into(),
            skeleton_outcome: Some("EXACT".into()),
            face_outcome: Some("EXACT".into()),
            owner_by_edge: vec![],
            wall_spans: vec![],
            wall_edge_count: 0,
            ambiguous_owner_spans: vec![],
            degraded_miter_corners: vec![],
            crowded_chains: None,
            face_spec_ids: Some((0..faces).map(|_| id("spec")).collect()),
            partition: Some(Partition {
                outcome: "EXACT".into(),
                faces: (0..faces).map(|index| face(index, q)).collect(),
                doubled_area: sum(faces),
                polygon_doubled_area: IBig::from(faces),
                detail: String::new(),
            }),
        }],
        frame: Frame {
            kind: "RationalAffinePlanarMetricV2".into(),
            chart_orientation: "COORDINATE_CCW_MATCHES_OWNER_PATCH".into(),
            origin: [rat(0, 1), rat(0, 1), rat(0, 1)],
            basis_a: [rat(1, 1), rat(0, 1), rat(0, 1)],
            basis_b: [rat(0, 1), rat(1, 1), rat(0, 1)],
            gram: [rat(1, 1), rat(0, 1), rat(0, 1), rat(1, 1)],
            inverse_gram: [rat(1, 1), rat(0, 1), rat(0, 1), rat(1, 1)],
            plane_normal: Some([0.0, 0.0, 1.0]),
            source_normal: Some([0.0, 0.0, 1.0]),
            lattice_scale: None,
            coordinates: vec![],
        },
        plan: PlanFacts { laws: vec![], strips: vec![], free_vertices: vec![], inert_face_pairs: vec![], shell_counters: vec![], shell_lines: vec![] },
        snapshot: SnapshotFacts::default(),
        recovery: None,
        materialize: Some(planar_facts()),
    };
    encode(&value).unwrap()
}

/// The MATERIALIZE facts of a planar frame: admitted, an empty station table whose recorded price is two radicals.
fn planar_facts() -> MaterializeFacts {
    // the frame has no lattice: the table's scale is one (`chain_station_table`)
    let table = StationTable {
        scale: 1,
        gram: [rat(1, 1), rat(0, 1), rat(1, 1)],
        runs: vec![],
        edges: vec![],
        corners: vec![],
        node_vertex_ids: vec![],
        unnamed_chain_ids: vec![],
        restart_chain_ids: vec![],
        counters: vec![],
        skips: vec![],
        flow_of_run: vec![],
        joins: vec![],
        frame_of_run: vec![],
        cuts: vec![],
        same_chain_joins: vec![],
        plan_joins: vec![],
        fold_miters: vec![],
        density_zero_miters: vec![],
    };
    MaterializeFacts {
        admission: Admission {
            planar_metric: true,
            certificate: "ExactSourcePlaneCertificateV1".into(),
            planarity: Some("PLANAR_EXACT".into()),
            stretch: None,
            boundary_overlaps: 0,
            width: None,
        },
        stations: Stations { price: [0, 0, 0, 0, 2, 0], nested: vec![], table, spans: vec![], memory: Default::default() },
        grid: Grid::default(),
        chords: None,
        station_law: cftuv_prepared::StationLaw::default(),
        surface: None,
        opposed: vec![],
    }
}

/// The wires of a frame of 40 domains: answered natively at every width (an exhausted coverage, COVERAGE_IS_NOT_EXACT), declined by the part
/// not ported (kept), and a wire the tick cannot read (kept from the open).
fn wires() -> Vec<Vec<u8>> {
    (0..40)
        .map(|index| match index % 4 {
            0 => wire(1 + index % 3, 6, 15),
            1 | 2 => wire(1 + index % 5, if index % 3 == 0 { 6 } else { 1 }, 1 << 23),
            _ => b"not a wire".to_vec(),
        })
        .collect()
}

fn policy(offset: &str) -> TickPolicy {
    TickPolicy {
        uv_policy_id: "UV_DIRECT_STRIP_V1".into(),
        topology_law: "SILHOUETTE_TOPOLOGY_V1".into(),
        lift_law: "SOURCE_FACES_CLIPPED_V1".into(),
        decal_offset: offset.into(),
        // TICK_CERTIFICATE_FLAT_V1: the verification of a step hit is the one order of the certificate the tick declines (a kept decline before any work)
        certificate: cftuv_tick::domain::CertificateOrder { verify: true, ..cftuv_tick::domain::CertificateOrder::DEFAULT },
        full_checks: false,
    }
}

/// An answer without the handle it may carry: `(bytes, decline, kept decline)`.
type Answer = (Option<Vec<u8>>, String, String);

fn answers(ticked: Vec<Ticked>) -> Vec<Answer> {
    ticked.into_iter().map(|answer| (answer.bytes, answer.reason, answer.kept)).collect()
}

fn slots(handles: &[TickDomain]) -> Vec<Slot<'_>> {
    handles.iter().map(Slot::Handle).collect()
}

/// The frames of a drag: widths (one the tick does not read: a decline of the run), an offset outside the law (answered), a policy off the wire.
fn drag(threads: usize, wires: &[Vec<u8>]) -> Vec<Vec<Answer>> {
    let handles: Vec<TickDomain> = wires.iter().map(|bytes| TickDomain::open_detached(bytes)).collect();
    let refs = slots(&handles);
    let mut debug = policy("");
    debug.uv_policy_id = "ENVELOPE_DEBUG_NO_UV_V1".into();
    let frames = [("0.25", policy("")), ("0", policy("")), ("0.3", policy("3/4")), ("0.3", debug), ("0.27", policy("")), ("0.125", policy("1/200"))];
    frames.iter().map(|(alpha, policy)| answers(tick_all(&refs, alpha, policy, threads, None).unwrap())).collect()
}

#[test]
fn a_frame_answers_the_same_bytes_and_declines_at_one_and_many_threads() {
    let wires = wires();
    let serial = drag(1, &wires);
    for threads in [2, 3, 8, 12] {
        assert_eq!(drag(threads, &wires), serial, "{threads} threads");
    }
    // the frame is real work with every kind of answer: native bytes, a kept decline, a decline of the run that is not kept
    let first = &serial[0];
    assert!(first.iter().any(|(bytes, _, _)| bytes.is_some()));
    assert!(first.iter().any(|(_, reason, kept)| reason.contains("NOT_PORTED:CERTIFICATE") && kept == reason));
    assert!(first.iter().any(|(_, reason, kept)| reason.starts_with("INPUT:PREPARED_WIRE_") && kept == reason));
    let run = &serial[1];
    assert!(run.iter().filter(|(_, _, kept)| kept.is_empty()).all(|(bytes, reason, _)| bytes.is_none() && reason.starts_with("RUN:ALPHA")));
    let debug = &serial[3];
    assert!(debug.iter().any(|(_, reason, kept)| reason == "UNSUPPORTED:ENVELOPE_DEBUG_NO_UV_V1" && kept.is_empty()));
}

#[test]
fn a_wire_opened_in_the_batch_answers_as_the_open_handle_and_comes_back_only_while_the_domain_is_the_ticks() {
    let wires = wires();
    let handles: Vec<TickDomain> = wires.iter().map(|bytes| TickDomain::open_detached(bytes)).collect();
    let expected = answers(tick_all(&slots(&handles), "0.25", &policy(""), 1, None).unwrap());
    for threads in [1, 4, 12] {
        let entries: Vec<Slot> = wires.iter().map(|bytes| Slot::Wire(bytes)).collect();
        let ticked = tick_all(&entries, "0.25", &policy(""), threads, None).unwrap();
        // M4: a handle whose decline is kept is dropped where it was opened; an answered (or run-declined) domain's handle comes back
        assert!(ticked.iter().all(|answer| answer.opened.is_some() == answer.kept.is_empty()), "{threads} threads");
        // the handle that came back is the domain's: its next tick answers as the handle opened by the host
        let next: Vec<Answer> = ticked
            .into_iter()
            .filter_map(|answer| answer.opened)
            .map(|handle| answers(tick_all(&[Slot::Handle(&handle)], "0.25", &policy(""), 1, None).unwrap()).remove(0))
            .collect();
        assert!(!next.is_empty() && next.iter().all(|(bytes, _, _)| bytes.is_some()));
        assert_eq!(answers(tick_all(&entries, "0.25", &policy(""), threads, None).unwrap()), expected, "{threads} threads");
    }
}

#[test]
fn the_entries_of_one_handle_run_in_their_order_and_the_answers_keep_the_input_order() {
    let declined = wire(2, 1, 1 << 23);
    let answered = wire(2, 6, 15);
    let ticked = |threads: usize| {
        let (first, second) = (TickDomain::open_detached(&declined), TickDomain::open_detached(&answered));
        let refs = [Slot::Handle(&first), Slot::Handle(&second), Slot::Handle(&first), Slot::Handle(&second), Slot::Handle(&first)];
        answers(tick_all(&refs, "0.25", &policy(""), threads, None).unwrap())
    };
    let serial = ticked(1);
    assert_eq!(ticked(8), serial);
    // the first entry of the declined handle computes the coverage and declines; its later entries answer the kept decline without work
    assert!(serial[0].1.contains("NOT_PORTED:CERTIFICATE") && serial[2].1 == serial[0].1 && serial[4].1 == serial[0].1);
    assert!(serial[1].0.is_some() && serial[1] == serial[3]);
}

#[test]
fn a_panic_is_the_named_decline_of_its_entry_and_the_others_run_on() {
    let entries: Vec<usize> = (0..16).collect();
    for threads in [1, 4] {
        let answers = run_grouped(threads, &entries, |entry| *entry, || false, |entry| if *entry == 5 { panic!("boom {entry}") } else { *entry * 2 }).unwrap();
        for (index, answer) in answers.iter().enumerate() {
            if index == 5 {
                assert_eq!(answer, &Err(Stop::Panic("INTERNAL:TICK_DOMAIN_PANIC: boom 5".to_owned())));
            } else {
                assert_eq!(answer, &Ok(index * 2));
            }
        }
    }
}

#[test]
fn a_panic_under_the_handle_lock_is_a_named_decline_and_never_a_hang() {
    let answered = wire(2, 6, 15);
    let (poisoned, healthy) = (TickDomain::open_detached(&answered), TickDomain::open_detached(&answered));
    let reason = poisoned.domain.coverage("0.25", |_, _| panic!("while holding drag")).unwrap_err();
    assert_eq!(reason, "INTERNAL:TICK_DOMAIN_PANIC: while holding drag");
    for threads in [1, 4] {
        let ticked = answers(tick_all(&[Slot::Handle(&poisoned), Slot::Handle(&healthy)], "0.25", &policy(""), threads, None).unwrap());
        assert_eq!((ticked[0].0.is_none(), &ticked[0].1, &ticked[0].2), (true, &reason, &reason));
        assert!(ticked[1].0.is_some());
    }
    assert_eq!(poisoned.stats_detached(), Ok((0, 1, 0)));
    assert_eq!(poisoned.coverage_detached("0.25").unwrap_err(), reason);
    assert_eq!(healthy.stats_detached(), Ok((2, 1, 2)));
}

#[test]
fn a_cancelled_entry_answers_run_cancelled_and_touches_nothing_of_its_handle() {
    let wires = wires();
    let handles: Vec<TickDomain> = wires.iter().map(|bytes| TickDomain::open_detached(bytes)).collect();
    let cancel = TickCancelV1::new();
    cancel.set();
    let mut entries = slots(&handles);
    entries.extend(wires.iter().map(|bytes| Slot::Wire(bytes)));
    for threads in [1, 4] {
        for full_checks in [false, true] {
            let policy = TickPolicy { full_checks, ..policy("") };
            for answer in tick_all(&entries, "0.25", &policy, threads, Some(&cancel)).unwrap() {
                assert!(answer.records.is_none());
                assert_eq!((answer.opened.is_none(), answer.bytes, answer.reason.as_str(), answer.kept.as_str()), (true, None, "RUN:CANCELLED", ""));
            }
        }
    }
    assert_eq!(super::CANCELLED, "CANCELLED");
    // nothing advanced: the handles answer as fresh ones, with no tick asked and no decline kept by the cancelled frames
    assert!(handles.iter().all(|handle| handle.stats_detached().is_ok_and(|stats| stats.0 == 0)));
    let fresh: Vec<TickDomain> = wires.iter().map(|bytes| TickDomain::open_detached(bytes)).collect();
    let expected = answers(tick_all(&slots(&fresh), "0.25", &policy(""), 1, None).unwrap());
    assert_eq!(answers(tick_all(&slots(&handles), "0.25", &policy(""), 4, None).unwrap()), expected);
}

#[test]
fn a_flag_set_during_a_batch_stops_the_entries_that_have_not_started() {
    use std::sync::atomic::{AtomicBool, Ordering};

    let entries: Vec<usize> = (0..10).collect();
    let flag = AtomicBool::new(false);
    let stop_at = |entry: &usize| {
        if *entry == 3 {
            flag.store(true, Ordering::SeqCst);
        }
        *entry
    };
    let serial = run_grouped(1, &entries, |entry| *entry, || flag.load(Ordering::SeqCst), stop_at).unwrap();
    assert_eq!(serial[..4], [Ok(0), Ok(1), Ok(2), Ok(3)]);
    assert!(serial[4..].iter().all(|answer| *answer == Err(Stop::Cancelled)));
    flag.store(false, Ordering::SeqCst);
    let threaded = run_grouped(4, &entries, |entry| *entry, || flag.load(Ordering::SeqCst), stop_at).unwrap();
    assert_eq!(threaded[3], Ok(3));
    assert!(threaded.iter().enumerate().all(|(index, answer)| *answer == Ok(index) || *answer == Err(Stop::Cancelled)));
}

#[test]
fn a_single_tick_and_a_batch_on_the_same_handles_at_once_answer_what_each_answers_alone() {
    let wires: Vec<Vec<u8>> = wires().into_iter().take(16).collect();
    let fresh: Vec<TickDomain> = wires.iter().map(|bytes| TickDomain::open_detached(bytes)).collect();
    let expected = answers(tick_all(&slots(&fresh), "0.25", &policy(""), 1, None).unwrap());
    let handles: Vec<TickDomain> = wires.iter().map(|bytes| TickDomain::open_detached(bytes)).collect();
    std::thread::scope(|scope| {
        for _ in 0..4 {
            scope.spawn(|| {
                for _ in 0..10 {
                    for (handle, (bytes, reason, _)) in handles.iter().zip(&expected) {
                        match handle.tick_detached("0.25", &policy("")) {
                            Ok(answer) => assert_eq!(Some(&answer), bytes.as_ref()),
                            Err(decline) => assert_eq!(&decline, reason),
                        }
                    }
                }
            });
        }
        for _ in 0..10 {
            assert_eq!(answers(tick_all(&slots(&handles), "0.25", &policy(""), 8, None).unwrap()), expected);
        }
    });
}

#[test]
fn a_new_thread_count_builds_its_own_pool_and_the_answers_do_not_move() {
    let wires = wires();
    let serial = drag(1, &wires);
    for threads in [2, 3, 2] {
        assert_eq!(pool_of(threads).unwrap().current_num_threads(), threads);
        assert_eq!(drag(threads, &wires), serial, "{threads} threads");
    }
}

#[test]
fn the_thread_count_is_checked() {
    assert!(checked_threads(0).is_err());
    assert!(checked_threads(MAX_TICK_THREADS + 1).is_err());
    assert_eq!(checked_threads(1), Ok(1));
    assert!(run_grouped(0, &[1u8], |entry| *entry, || false, |entry| *entry).is_err());
}

#[test]
fn resident_aliases_share_drag_but_the_full_audit_ignores_its_sticky_transition() {
    use std::sync::Arc;
    use cftuv_tick::EngineSession;

    let bytes = wire(2, 1, 1 << 23);
    let session = Arc::new(EngineSession::new("rev-1".into(), 17, 4096));
    let first = TickDomain { domain: session.open("main", &bytes).unwrap() };
    let other = TickDomain { domain: session.open("main", &bytes).unwrap() };
    assert_eq!(first.domain.group_id(), other.domain.group_id());
    let aliases = [Slot::Handle(&first), Slot::Handle(&other)];
    let drag = policy("");
    let audit = TickPolicy { full_checks: true, ..policy("3/4") };
    let expected = answers(tick_all(&[Slot::Wire(&bytes)], "0.5", &audit, 1, None).unwrap()).remove(0);
    assert!(expected.0.is_some(), "fresh full audit should give a named offset refusal");
    let declined = answers(tick_all(&aliases, "0.25", &drag, 12, None).unwrap());
    assert_eq!(declined[0], declined[1]);
    assert!(declined[0].2.contains("NOT_PORTED:CERTIFICATE"));
    let stats = first.stats_detached().unwrap();
    assert_eq!(stats, (1, 1, 0));
    for threads in [1, 12] {
        let actual = answers(tick_all(&aliases, "0.5", &audit, threads, None).unwrap());
        assert_eq!(actual, vec![expected.clone(), expected.clone()]);
        assert_eq!(other.stats_detached().unwrap(), stats);
    }
    assert_eq!(session.stats()["decode_calls"], 1);
    session.release();
    let late = answers(tick_all(&aliases, "0.5", &audit, 12, None).unwrap());
    assert!(late.iter().all(|(data, reason, kept)| data.is_none() && reason == "RUN:ENGINE_SESSION_RELEASED" && kept.is_empty()));
}

#[test]
fn the_policy_the_tick_does_not_port_is_named_before_anything_is_opened() {
    let lift = cftuv_tick::admit::PRODUCT_LIFT_LAW;
    assert_eq!(super::tick_policy_decline_v1("UV_DIRECT_STRIP_V1", "SILHOUETTE_TOPOLOGY_V1", lift, ""), "");
    assert_eq!(
        super::tick_policy_decline_v1("ENVELOPE_DEBUG_NO_UV_V1", "SILHOUETTE_TOPOLOGY_V1", lift, ""),
        "UNSUPPORTED:ENVELOPE_DEBUG_NO_UV_V1"
    );
    assert_eq!(
        super::tick_policy_decline_v1("UV_DIRECT_STRIP_V1", "SILHOUETTE_TOPOLOGY_V1", "CERTIFIED_PLANE_V1", ""),
        "UNSUPPORTED:LIFT_LAW:CERTIFIED_PLANE_V1"
    );
}

#[test]
fn the_coverage_seam_of_a_batch_is_the_single_seam_at_any_number_of_threads() {
    let wires = wires();
    let widths = ["0.25", "0.3", "0.27", "0.125", "2"];
    let covered = |threads: usize| {
        let handles: Vec<TickDomain> = wires.iter().map(|bytes| TickDomain::open_detached(bytes)).collect();
        let entries: Vec<(&TickDomain, &str)> = widths.iter().flat_map(|alpha| handles.iter().map(move |handle| (handle, *alpha))).collect();
        run_grouped(threads, &entries, |(handle, _)| *handle as *const TickDomain as usize, || false, |(handle, alpha)| handle.coverage_detached(alpha)).unwrap()
    };
    let serial = covered(1);
    assert_eq!(covered(8), serial);
    let handles: Vec<TickDomain> = wires.iter().map(|bytes| TickDomain::open_detached(bytes)).collect();
    let single: Vec<_> = widths.iter().flat_map(|alpha| handles.iter().map(move |handle| Ok(handle.coverage_detached(alpha)))).collect();
    assert_eq!(serial, single);
    assert!(serial.iter().any(|answer| matches!(answer, Ok(Ok(_)))));
}
