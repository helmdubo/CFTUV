//! The tick over the prepared wire (slice B2) on a synthetic prepared domain (no owner data): the checks of the consumed fields, the program
//! replayed once per domain, the budget fresh per tick, and the declines named the same at every width.

use cftuv_core::num::{IBig, UBig};
use cftuv_core::rat::{Coef, Rat};
use cftuv_core::sqrt_sum::{SqrtSum, Term};
use cftuv_prepared::*;

use crate::coverage::sum_text;
use crate::domain::{alpha_of, NOT_PORTED, UV_DIRECT_STRIP};
use crate::{tick_domain, Decline, DomainMemo, PreparedDomain, TickPolicy};

fn rat(numerator: i64, denominator: i64) -> Rat {
    Rat::new(IBig::from(numerator), IBig::from(denominator)).unwrap()
}

fn sum(numerator: i64) -> SqrtSum {
    let terms = if numerator == 0 { vec![] } else { vec![Term { radicand: UBig::from(1u8), coef: Coef::int(IBig::from(numerator)) }] };
    SqrtSum::from_terms(terms).unwrap()
}

/// The triangle `(i, 0), (i + 1, 0), (i + 1, 1)` grown from its bottom edge: the front `y = t * sqrt(q)`.
fn face(index: i64) -> Face {
    Face {
        owner: vec![index, 0, index + 1, 0],
        source_start: (index, 0),
        source_end: (index + 1, 0),
        points: vec![(sum(index), sum(0)), (sum(index + 1), sum(0)), (sum(index + 1), sum(1))],
        doubled_area: sum(1),
        line: Some(Line { a: rat(0, 1), b: rat(1, 1), c: rat(0, 1), q: rat(1, 1) }),
    }
}

fn domain() -> PreparedDomainV1 {
    let id = |text: &str| format!("host-v0:{text}:00000000");
    PreparedDomainV1 {
        identity: Identity {
            patch_domain_id: id("patch-domain"),
            owner_patch_id: id("patch"),
            source_revision: "rev-1".into(),
            decal_request_id: id("request"),
            code_identity: "('kernel', 'NATIVE')".into(),
            orders: vec!["NATIVE".into(); 4],
            budget: Some(WorkBudget {
                mode: "BOUNDED".into(),
                cap: Some(1 << 23),
                stage: "PREPARE".into(),
                domain_id: id("patch-domain"),
                superlevel: String::new(),
                spent: [5, 4, 3, 2, 1, 0],
            }),
        },
        program: CoverageProgram {
            sources: b"{}".to_vec(),
            geometry: Some(b"not the facts of a geometry".to_vec()),
            supports: None,
            topology: b"{}".to_vec(),
            operand: TopologyOperand::Geometry,
        },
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
            face_spec_ids: Some(vec![id("spec"), id("spec")]),
            partition: Some(Partition {
                outcome: "EXACT".into(),
                faces: vec![face(0), face(1)],
                doubled_area: sum(2),
                polygon_doubled_area: IBig::from(2),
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
            lattice_scale: Some(rat(1024, 1)),
            coordinates: vec![],
        },
        plan: PlanFacts { laws: vec![], strips: vec![], free_vertices: vec![], inert_face_pairs: vec![], shell_counters: vec![], shell_lines: vec![] },
        snapshot: SnapshotFacts::default(),
        recovery: None,
    }
}

fn policy() -> TickPolicy {
    TickPolicy { uv_policy_id: UV_DIRECT_STRIP.into(), topology_law: "SILHOUETTE_TOPOLOGY_V1".into(), decal_offset: String::new(), uv_context: false }
}

fn declined(value: PreparedDomainV1) -> String {
    match PreparedDomain::from_wire(&encode(&value).unwrap()) {
        Ok(_) => "ACCEPTED".into(),
        Err(decline) => decline.reason(),
    }
}

#[test]
fn a_wire_the_tick_can_read_is_accepted_and_every_consumed_field_is_checked_by_name() {
    assert_eq!(declined(domain()), "ACCEPTED");
    let mut value = domain();
    value.identity.orders.pop();
    assert!(declined(value).starts_with("INPUT:ORDERS"));
    let mut value = domain();
    value.identity.budget.as_mut().unwrap().mode = "GENEROUS".into();
    assert!(declined(value).starts_with("INPUT:BUDGET_MODE"));
    let mut value = domain();
    value.identity.budget.as_mut().unwrap().cap = None;
    assert!(declined(value).starts_with("INPUT:BUDGET: BoundedWithoutCap"));
    let mut value = domain();
    value.frame.chart_orientation = "SIDEWAYS".into();
    assert!(declined(value).starts_with("INPUT:CHART_ORIENTATION"));
    let mut value = domain();
    value.regions[0].partition.as_mut().unwrap().outcome = "ALMOST".into();
    assert!(declined(value).starts_with("INPUT:FACE_OUTCOME"));
    let mut value = domain();
    value.regions[0].face_spec_ids.as_mut().unwrap().pop();
    assert!(declined(value).starts_with("INPUT:FACE_SPEC_IDS: 1 owners for 2 faces"));
    let wire = encode(&domain()).unwrap();
    let decline = PreparedDomain::from_wire(&wire[..wire.len() - 1]).unwrap_err().reason();
    assert!(decline.starts_with("INPUT:PREPARED_WIRE_"), "{decline}");
}

#[test]
fn the_budget_of_every_tick_is_a_fresh_copy_of_the_prepare_budget() {
    let prepared = PreparedDomain::checked(domain()).unwrap();
    let mut first = prepared.fresh_budget().unwrap();
    assert_eq!((first.articles(), first.cap, first.stage.as_str()), ([5, 4, 3, 2, 1, 0], Some(1 << 23), "MATERIALIZE"));
    first.set_articles([1 << 20; 6]);
    assert_eq!(prepared.fresh_budget().unwrap().spent(), 15);
    let mut value = domain();
    value.identity.budget = None;
    assert!(PreparedDomain::checked(value).unwrap().fresh_budget().is_none());
}

#[test]
fn the_program_is_replayed_once_per_domain_and_its_refusal_is_kept() {
    let prepared = PreparedDomain::checked(domain()).unwrap();
    let mut memo = DomainMemo::new();
    let mut reasons = Vec::new();
    for width in ["0.25", "0.3", "0.25"] {
        reasons.push(tick_domain(&prepared, &mut memo, width, &policy()).unwrap_err().reason());
    }
    assert_eq!((memo.replays(), memo.ticks()), (1, 3));
    assert!(reasons[0].starts_with("INPUT:PREPARED_WIRE_PROGRAM_REFUSED: bind_geometry"), "{}", reasons[0]);
    assert!(reasons.iter().all(|reason| *reason == reasons[0]));
}

#[test]
fn a_domain_the_tick_cannot_answer_is_declined_by_the_same_name_at_every_width() {
    let mut value = domain();
    value.program.geometry = None;
    value.program.operand = TopologyOperand::Sources;
    let prepared = PreparedDomain::checked(value).unwrap();
    let mut memo = DomainMemo::new();
    for width in ["0.25", "1e-1", "0.3", ".5"] {
        let decline = tick_domain(&prepared, &mut memo, width, &policy()).unwrap_err();
        assert_eq!(decline, Decline::Unsupported(NOT_PORTED.into()), "{width}");
    }
    assert_eq!(memo.replays(), 1);
}

fn sources_only() -> PreparedDomain {
    let mut value = domain();
    value.program.geometry = None;
    value.program.operand = TopologyOperand::Sources;
    value.frame.lattice_scale = None;
    PreparedDomain::checked(value).unwrap()
}

fn texts(coverage: &crate::coverage::DomainCoverage) -> Vec<String> {
    coverage.regions.iter().flat_map(|region| region.faces.iter().map(|face| sum_text(&face.doubled_area))).collect()
}

#[test]
fn the_coverage_at_the_width_clips_every_face_by_its_front_in_lattice_units() {
    let prepared = sources_only();
    let mut memo = DomainMemo::new();
    // the front y = 1/2 keeps (i, 0), (i + 1, 0), (i + 1, 1/2), (i + 1/2, 1/2): doubled area 3/4 of each unit triangle
    let half = memo.coverage_at(&prepared, &rat(1, 2)).unwrap();
    assert_eq!((half.outcome, half.regions.len()), ("EXACT", 1));
    assert_eq!(texts(&half), ["1:3/4", "1:3/4"]);
    assert_eq!(sum_text(&half.doubled_area), "1:3/2");
    let face = &half.regions[0].faces[0];
    assert_eq!((face.points.len(), face.spec_id.as_str(), face.instance_id.as_deref()), (4, "host-v0:spec:00000000", None));
    // past the apex every face is whole (its original contour and area)
    let whole = memo.coverage_at(&prepared, &rat(2, 1)).unwrap();
    assert_eq!(texts(&whole), ["1:1/1", "1:1/1"]);
    assert_eq!(whole.regions[0].faces[1].points, domain().regions[0].partition.as_ref().unwrap().faces[1].points);
    // the lattice scale multiplies the width: 1/2048 m at scale 1024 is the same front
    let mut value = domain();
    value.program.geometry = None;
    value.program.operand = TopologyOperand::Sources;
    let scaled = PreparedDomain::checked(value).unwrap();
    assert_eq!(texts(&DomainMemo::new().coverage_at(&scaled, &rat(1, 2048)).unwrap()), ["1:3/4", "1:3/4"]);
}

#[test]
fn an_exhausted_budget_is_a_named_coverage_outcome() {
    let mut value = domain();
    value.program.geometry = None;
    value.program.operand = TopologyOperand::Sources;
    value.frame.lattice_scale = None;
    for face in &mut value.regions[0].partition.as_mut().unwrap().faces {
        face.line.as_mut().unwrap().q = rat(6, 1);
    }
    // the PREPARE budget already spent its cap: the first article the coverage pays crosses it
    value.identity.budget.as_mut().unwrap().cap = Some(15);
    let coverage = DomainMemo::new().coverage_at(&PreparedDomain::checked(value).unwrap(), &rat(1, 8)).unwrap();
    assert_eq!(coverage.outcome, "EXACT_CANONICALIZATION_WORK_BUDGET_EXHAUSTED");
    assert!(coverage.detail.starts_with("RUST_DOMAIN_WORK_BUDGET_V1: the exact work budget of COVERAGE"), "{}", coverage.detail);
    assert!(coverage.regions.is_empty());
}

#[test]
fn a_face_without_a_support_line_is_declined_as_a_fact_of_the_partition() {
    let mut value = domain();
    value.program.geometry = None;
    value.program.operand = TopologyOperand::Sources;
    value.regions[0].partition.as_mut().unwrap().faces[1].line = None;
    let prepared = PreparedDomain::checked(value).unwrap();
    let decline = tick_domain(&prepared, &mut DomainMemo::new(), "0.25", &policy()).unwrap_err().reason();
    assert!(decline.starts_with("INPUT:FACE_WITHOUT_LINE: face 1"), "{decline}");
}

#[test]
fn a_policy_off_the_wire_is_declined_by_its_name_before_any_work() {
    let prepared = PreparedDomain::checked(domain()).unwrap();
    let mut memo = DomainMemo::new();
    let uniform = TickPolicy { uv_policy_id: "UV_UNIFORM_TRIM_FAN_V1".into(), ..policy() };
    assert_eq!(tick_domain(&prepared, &mut memo, "0.25", &uniform).unwrap_err().reason(), "UNSUPPORTED:UV_UNIFORM_TRIM_FAN_V1");
    let debug = TickPolicy { uv_policy_id: "ENVELOPE_DEBUG_NO_UV_V1".into(), ..policy() };
    assert_eq!(tick_domain(&prepared, &mut memo, "0.25", &debug).unwrap_err().reason(), "UNSUPPORTED:ENVELOPE_DEBUG_NO_UV_V1");
    let context = TickPolicy { uv_context: true, ..policy() };
    assert_eq!(tick_domain(&prepared, &mut memo, "0.25", &context).unwrap_err().reason(), "UNSUPPORTED:UV_CONTEXT");
    assert_eq!(memo.replays(), 0);
    let offset = TickPolicy { decal_offset: "-0.02".into(), ..policy() };
    assert!(tick_domain(&prepared, &mut memo, "0.25", &offset).unwrap_err().reason().starts_with("INPUT:DECAL_OFFSET"));
}

#[test]
fn the_width_is_the_exact_decimal_of_its_text() {
    assert_eq!(alpha_of("0.1").unwrap(), rat(1, 10));
    assert_eq!(alpha_of("2.5e-2").unwrap(), rat(1, 40));
    assert_eq!(alpha_of(".5").unwrap(), rat(1, 2));
    assert_eq!(alpha_of("+3").unwrap(), rat(3, 1));
    assert_eq!(alpha_of("1E+2").unwrap(), rat(100, 1));
    for text in ["", "0", "-0.1", "nan", "inf", "1/40", "0x10", "1e", ".", "1.2.3", "1e99999", "١"] {
        assert!(alpha_of(text).is_err(), "{text:?}");
    }
}

/// THREAD-1 runs one domain per thread: the prepared domain is shared, its memo moves with the domain.
#[test]
fn the_prepared_domain_is_shared_and_the_memo_moves_across_threads() {
    fn shared<T: Send + Sync>() {}
    fn moved<T: Send>() {}
    shared::<PreparedDomain>();
    moved::<DomainMemo>();
}
