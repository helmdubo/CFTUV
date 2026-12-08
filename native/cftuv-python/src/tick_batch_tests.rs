//! TICK_BATCH_THREADS_V1 on synthetic prepared domains (no owner data): the batch of a frame answers the same bytes, declines and kept
//! declines at 1 and N threads, in the order of its entries; a handle twice in one batch is ticked in order; a panic is that entry's named
//! decline; the coverage seam's batch is the single seam.

use cftuv_core::num::{IBig, UBig};
use cftuv_core::rat::{Coef, Rat};
use cftuv_core::sqrt_sum::{SqrtSum, Term};
use cftuv_prepared::*;
use cftuv_tick::TickPolicy;

use super::{checked_threads, run_grouped, tick_all, TickAnswer, MAX_TICK_THREADS};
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
    };
    encode(&value).unwrap()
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
    TickPolicy { uv_policy_id: "UV_DIRECT_STRIP_V1".into(), topology_law: "SILHOUETTE_TOPOLOGY_V1".into(), decal_offset: offset.into(), uv_context: false }
}

/// The frames of a drag: widths (one the tick does not read: a decline of the run), an offset outside the law (answered), a policy off the wire.
fn drag(threads: usize, wires: &[Vec<u8>]) -> Vec<Vec<TickAnswer>> {
    let handles: Vec<TickDomain> = wires.iter().map(|bytes| TickDomain::open_detached(bytes)).collect();
    let refs: Vec<&TickDomain> = handles.iter().collect();
    let mut uniform = policy("");
    uniform.uv_policy_id = "UV_UNIFORM_TRIM_FAN_V1".into();
    let frames = [("0.25", policy("")), ("0", policy("")), ("0.3", policy("3/4")), ("0.3", uniform), ("0.27", policy("")), ("0.125", policy("1/200"))];
    frames.iter().map(|(alpha, policy)| tick_all(&refs, alpha, policy, threads).unwrap()).collect()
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
    assert!(first.iter().any(|(_, reason, kept)| reason.contains("NOT_PORTED:MATERIALIZE") && kept == reason));
    assert!(first.iter().any(|(_, reason, kept)| reason.starts_with("INPUT:PREPARED_WIRE_") && kept == reason));
    let run = &serial[1];
    assert!(run.iter().filter(|(_, _, kept)| kept.is_empty()).all(|(bytes, reason, _)| bytes.is_none() && reason.starts_with("RUN:ALPHA")));
    let uniform = &serial[3];
    assert!(uniform.iter().any(|(_, reason, kept)| reason == "UNSUPPORTED:UV_UNIFORM_TRIM_FAN_V1" && kept.is_empty()));
}

#[test]
fn the_entries_of_one_handle_run_in_their_order_and_the_answers_keep_the_input_order() {
    let declined = wire(2, 1, 1 << 23);
    let answered = wire(2, 6, 15);
    let ticked = |threads: usize| {
        let (first, second) = (TickDomain::open_detached(&declined), TickDomain::open_detached(&answered));
        let refs = [&first, &second, &first, &second, &first];
        tick_all(&refs, "0.25", &policy(""), threads).unwrap()
    };
    let serial = ticked(1);
    assert_eq!(ticked(8), serial);
    // the first entry of the declined handle computes the coverage and declines; its later entries answer the kept decline without work
    assert!(serial[0].1.contains("NOT_PORTED:MATERIALIZE") && serial[2].1 == serial[0].1 && serial[4].1 == serial[0].1);
    assert!(serial[1].0.is_some() && serial[1] == serial[3]);
}

#[test]
fn a_panic_is_the_named_decline_of_its_entry_and_the_others_run_on() {
    let entries: Vec<usize> = (0..16).collect();
    for threads in [1, 4] {
        let answers = run_grouped(threads, &entries, |entry| *entry, |entry| if *entry == 5 { panic!("boom {entry}") } else { Ok(*entry * 2) }).unwrap();
        for (index, answer) in answers.iter().enumerate() {
            if index == 5 {
                assert_eq!(answer.as_ref().unwrap_err(), "INTERNAL:TICK_DOMAIN_PANIC: boom 5");
            } else {
                assert_eq!(answer.as_ref().unwrap(), &(index * 2));
            }
        }
    }
}

#[test]
fn the_thread_count_is_checked() {
    assert!(checked_threads(0).is_err());
    assert!(checked_threads(MAX_TICK_THREADS + 1).is_err());
    assert_eq!(checked_threads(1), Ok(1));
    assert!(run_grouped(0, &[1u8], |entry| *entry, |entry| Ok(*entry)).is_err());
}

#[test]
fn the_coverage_seam_of_a_batch_is_the_single_seam_at_any_number_of_threads() {
    let wires = wires();
    let widths = ["0.25", "0.3", "0.27", "0.125", "2"];
    let covered = |threads: usize| {
        let handles: Vec<TickDomain> = wires.iter().map(|bytes| TickDomain::open_detached(bytes)).collect();
        let entries: Vec<(&TickDomain, &str)> = widths.iter().flat_map(|alpha| handles.iter().map(move |handle| (handle, *alpha))).collect();
        run_grouped(threads, &entries, |(handle, _)| *handle as *const TickDomain as usize, |(handle, alpha)| handle.coverage_detached(alpha)).unwrap()
    };
    let serial = covered(1);
    assert_eq!(covered(8), serial);
    let handles: Vec<TickDomain> = wires.iter().map(|bytes| TickDomain::open_detached(bytes)).collect();
    let single: Vec<_> = widths.iter().flat_map(|alpha| handles.iter().map(move |handle| handle.coverage_detached(alpha))).collect();
    assert_eq!(serial, single);
    assert!(serial.iter().any(|answer| answer.is_ok()));
}
