//! The tick over the prepared wire (slice B2) on a synthetic prepared domain (no owner data): the checks of the consumed fields, the program
//! replayed once per domain, the budget fresh per tick, and the declines named the same at every width.

use cftuv_core::num::{IBig, UBig};
use cftuv_core::rat::{Coef, Rat};
use cftuv_core::sqrt_sum::{SqrtSum, Term};
use cftuv_prepared::*;

use crate::coverage::sum_text;
use crate::domain::{
    alpha_of, offset_of, CertificateOrder, NOT_PORTED_CERTIFICATE, NOT_PORTED_CERTIFICATE_SURFACE, NOT_PORTED_SURFACE_LIFT,
    SURFACE_OFFSET_NORMAL_OPPOSES_TRIANGLE, UV_DIRECT_STRIP,
};
use crate::{tick_domain, Decline, DomainMemo, PreparedDomain, TickPolicy, AT_WIDTH, COVERAGE_IS_NOT_EXACT, DECAL_OFFSET_OUT_OF_RANGE};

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

pub(crate) fn domain() -> PreparedDomainV1 {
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
        materialize: Some(planar_facts()),
    }
}

/// The MATERIALIZE section of an exactly planar frame, its station table empty and priced at `[0, 0, 0, 0, 2, 0]`.
fn planar_facts() -> MaterializeFacts {
    MaterializeFacts {
        admission: Admission {
            planar_metric: true,
            certificate: "ExactSourcePlaneCertificateV1".into(),
            planarity: Some("PLANAR_EXACT".into()),
            stretch: None,
            boundary_overlaps: 0,
            width: None,
        },
        stations: Stations {
            price: [0, 0, 0, 0, 2, 0],
            nested: vec![],
            table: StationTable {
                scale: 1024,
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
            },
            spans: vec![],
            memory: Default::default(),
        },
        grid: Grid::default(),
        chords: None,
        station_law: cftuv_prepared::StationLaw::default(),
        surface: None,
        opposed: vec![],
    }
}

fn policy() -> TickPolicy {
    TickPolicy {
        uv_policy_id: UV_DIRECT_STRIP.into(),
        topology_law: "SILHOUETTE_TOPOLOGY_V1".into(),
        lift_law: crate::admit::PRODUCT_LIFT_LAW.into(),
        decal_offset: String::new(),
        // the verification of a step hit is the order the tick declines by name before any work (NOT_PORTED_CERTIFICATE): the tests below lean on it
        certificate: CertificateOrder { verify: true, ..CertificateOrder::DEFAULT },
        full_checks: false,
    }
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
        assert_eq!(decline, Decline::Unsupported(NOT_PORTED_CERTIFICATE.into()), "{width}");
    }
    assert_eq!(memo.replays(), 1);
}

/// PREPARED_WIRE_REFUSAL_V1: a preparation PREPARE refused answers `admit_domain`'s refusal at every width and offset, both unread (a width
/// or an offset the tick does not read is still that answer, as in the reference); a policy the tick does not port is declined by name first.
#[test]
fn a_refused_preparation_answers_its_refusal_at_every_width_and_offset() {
    let refusal = PreparationRefusalV1 { outcome: "PLAN_IS_NOT_COMPILED".into(), detail: "SOME_REASON: \u{43f}\u{440}\u{438}".into() };
    let opened = crate::OpenedWire::from_wire(&encode_refusal(&refusal).unwrap()).unwrap();
    let mut memo = DomainMemo::new();
    for (width, offset) in [("0.25", ""), ("1e-1", "0.005"), ("not a width", "two cm"), ("0.3", "1")] {
        let run = TickPolicy { decal_offset: offset.into(), ..policy() };
        let answer = crate::tick_opened(&opened, &mut memo, width, &run).unwrap();
        assert_eq!(answer.outcome, COVERAGE_IS_NOT_EXACT, "{width}");
        assert_eq!(answer.detail, "preparation:PLAN_IS_NOT_COMPILED: SOME_REASON: \u{43f}\u{440}\u{438}", "{width}");
        assert_eq!(answer, crate::refused_answer(&refusal));
        assert_eq!(answer, crate::domain::refusal(COVERAGE_IS_NOT_EXACT, answer.detail.clone()), "nothing but the outcome and the detail");
    }
    assert_eq!((memo.ticks(), memo.answered(), memo.replays()), (4, 4, 0));
    let bare = PreparationRefusalV1 { detail: String::new(), ..refusal.clone() };
    assert_eq!(crate::refused_answer(&bare).detail, "preparation:PLAN_IS_NOT_COMPILED");
    let debug = TickPolicy { uv_policy_id: "ENVELOPE_DEBUG_NO_UV_V1".into(), ..policy() };
    assert_eq!(crate::tick_opened(&opened, &mut memo, "0.25", &debug).unwrap_err(), Decline::Unsupported("ENVELOPE_DEBUG_NO_UV_V1".into()));
    // the wire of a prepared domain opens as before, and a broken wire is declined by its container name
    assert!(matches!(crate::OpenedWire::from_wire(&encode(&domain()).unwrap()).unwrap(), crate::OpenedWire::Prepared(_)));
    let wire = encode_refusal(&refusal).unwrap();
    let broken = crate::OpenedWire::from_wire(&wire[..wire.len() - 1]).unwrap_err().reason();
    assert!(broken.starts_with("INPUT:PREPARED_WIRE_"), "{broken}");
    // the reader of the prepared domain alone names a refusal wire
    let named = PreparedDomain::from_wire(&wire).unwrap_err().reason();
    assert!(named.starts_with("INPUT:PREPARED_WIRE_PREPARATION_REFUSED"), "{named}");
}

fn sources_only() -> PreparedDomain {
    let mut value = domain();
    value.program.geometry = None;
    value.program.operand = TopologyOperand::Sources;
    value.frame.lattice_scale = None;
    value.materialize.as_mut().unwrap().stations.table.scale = 1;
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
    value.materialize.as_mut().unwrap().stations.table.scale = 1;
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
    let other = TickPolicy { uv_policy_id: "UV_ANOTHER_LAW_V1".into(), ..policy() };
    assert_eq!(tick_domain(&prepared, &mut memo, "0.25", &other).unwrap_err().reason(), "UNSUPPORTED:UV_ANOTHER_LAW_V1");
    let debug = TickPolicy { uv_policy_id: "ENVELOPE_DEBUG_NO_UV_V1".into(), ..policy() };
    assert_eq!(tick_domain(&prepared, &mut memo, "0.25", &debug).unwrap_err().reason(), "UNSUPPORTED:ENVELOPE_DEBUG_NO_UV_V1");
    // the near-planar lift law of the run: only the product's (`HOST_NEAR_PLANAR_LIFT_POLICY`) is ported, any other is named
    for law in ["CERTIFIED_PLANE_V1", ""] {
        let lift = TickPolicy { lift_law: law.into(), ..policy() };
        let decline = tick_domain(&prepared, &mut memo, "0.25", &lift).unwrap_err();
        assert_eq!(decline.reason(), format!("UNSUPPORTED:LIFT_LAW:{law}"));
        assert!(decline.sticky());
    }
    // TICK_TOPOLOGY_LAW_DECLINED_V1: the decal topology law of the run: only the silhouette law is ported (the materialization runs its pass),
    // every other law of the host (`HostDecalTopologyPolicy`) and any other text is named
    for law in ["TRIANGLES_V1", "QUAD_STRIPS_V1", "PLANAR_POLYGONS_V1", ""] {
        let topology = TickPolicy { topology_law: law.into(), ..policy() };
        let decline = tick_domain(&prepared, &mut memo, "0.25", &topology).unwrap_err();
        assert_eq!(decline.reason(), format!("UNSUPPORTED:TOPOLOGY_LAW:{law}"));
        assert_eq!(topology.unsupported().map(|decline| decline.reason()), Some(format!("UNSUPPORTED:TOPOLOGY_LAW:{law}")));
    }
    assert_eq!(policy().unsupported(), None);
    // the UV policy is named first, then the lift law
    let both = TickPolicy { lift_law: "CERTIFIED_PLANE_V1".into(), ..other };
    assert_eq!(tick_domain(&prepared, &mut memo, "0.25", &both).unwrap_err().reason(), "UNSUPPORTED:UV_ANOTHER_LAW_V1");
    let lift_first = TickPolicy { lift_law: "CERTIFIED_PLANE_V1".into(), topology_law: "TRIANGLES_V1".into(), ..policy() };
    assert_eq!(lift_first.unsupported().map(|decline| decline.reason()), Some("UNSUPPORTED:LIFT_LAW:CERTIFIED_PLANE_V1".to_owned()));
    // an offset the tick does not read is a decline of the run: that call only, before any work
    let offset = TickPolicy { decal_offset: "two cm".into(), ..policy() };
    let decline = tick_domain(&prepared, &mut memo, "0.25", &offset).unwrap_err();
    assert!(decline.reason().starts_with("RUN:DECAL_OFFSET"), "{}", decline.reason());
    assert!(!decline.sticky());
    // (the policy's own decline is answered per call by the handle before the tick, `cftuv-python/src/tick_domain.rs`)
    assert_eq!(memo.replays(), 0);
}

#[test]
fn the_offset_is_read_as_the_host_writes_it() {
    // `decal_offset_text`: `p/q`, the reference offset as the empty text; `Fraction(text)` reads a decimal too
    assert_eq!(offset_of("").unwrap(), None);
    assert_eq!(offset_of("1/200").unwrap(), Some(rat(1, 200)));
    assert_eq!(offset_of("2/400").unwrap(), Some(rat(1, 200)));
    assert_eq!(offset_of("-1/50").unwrap(), Some(rat(-1, 50)));
    assert_eq!(offset_of("0.005").unwrap(), Some(rat(1, 200)));
    assert_eq!(offset_of(" 1/200 ").unwrap(), Some(rat(1, 200)));
    for text in ["1/0", "1/-2", "1 / 2", "a/b", "1/", "/2", "1/2/3", "nan", "1/2.5"] {
        let decline = offset_of(text).unwrap_err();
        assert!(decline.reason().starts_with("RUN:DECAL_OFFSET") && !decline.sticky(), "{text:?}");
    }
}

#[test]
fn a_width_the_tick_does_not_read_is_a_decline_of_the_run_and_the_domain_stays_the_ticks() {
    let prepared = sources_only();
    let mut memo = DomainMemo::new();
    for text in ["0", "0.0", "-0.25", "a quarter"] {
        let decline = tick_domain(&prepared, &mut memo, text, &policy()).unwrap_err();
        assert!(decline.reason().starts_with("RUN:ALPHA") && !decline.sticky(), "{text:?}: {}", decline.reason());
    }
    assert_eq!((memo.replays(), memo.answered()), (0, 0));
    assert_eq!(tick_domain(&prepared, &mut memo, "0.25", &policy()).unwrap_err(), Decline::Unsupported(NOT_PORTED_CERTIFICATE.into()));
}

#[test]
fn an_offset_outside_the_law_is_the_domains_outcome_after_an_exact_coverage() {
    let prepared = sources_only();
    for (text, shown) in [("-1/50", "-1/50"), ("3/4", "3/4"), ("0", "0/1")] {
        let offset = TickPolicy { decal_offset: text.into(), ..policy() };
        let buffers = tick_domain(&prepared, &mut DomainMemo::new(), "0.25", &offset).unwrap();
        assert_eq!(buffers.outcome, DECAL_OFFSET_OUT_OF_RANGE);
        assert_eq!(buffers.detail, format!("decal_offset {shown} m outside (0, 1/2] m"));
        assert!(buffers.to_bytes().is_ok());
    }
    // a lawful offset goes on to the materialization at its chord (TICK_CHORD_OFFSET_V1): the verification order is declined first, before the
    // plans of any chord are computed
    for text in ["1/200", "1/2", "0.02", "2/100", ""] {
        let offset = TickPolicy { decal_offset: text.into(), ..policy() };
        let mut memo = DomainMemo::new();
        let decline = tick_domain(&prepared, &mut memo, "0.25", &offset).unwrap_err();
        assert_eq!(decline, Decline::Unsupported(NOT_PORTED_CERTIFICATE.into()), "{text:?}");
        assert_eq!(memo.chord_kept(), None, "{text:?}");
    }
}

#[test]
fn the_plans_of_a_request_chord_are_kept_in_one_slot_and_the_reference_chord_reads_the_wires() {
    // TICK_CHORD_OFFSET_V1: without the verification order the tick materializes at the request chord; the reference chord (no offset, 1/50 m
    // in any spelling) reads the compilation's plans and keeps none, another chord computes its plans once (any spelling of it) into ONE slot,
    // as the reference's memo keeps them (`slots["station_plans"]`): a new chord replaces it
    let prepared = sources_only();
    let unverified = |text: &str| TickPolicy { decal_offset: text.into(), certificate: CertificateOrder::DEFAULT, ..policy() };
    let mut memo = DomainMemo::new();
    let reference = |memo: &mut DomainMemo, text: &str| tick_domain(&prepared, memo, "0.25", &unverified(text)).map(|buffers| buffers.outcome);
    let first = reference(&mut memo, "");
    assert_eq!(reference(&mut memo, "0.02"), first);
    assert_eq!(reference(&mut memo, "2/100"), first);
    assert_eq!(memo.chord_kept(), None);
    let at = reference(&mut memo, "1/200");
    assert_eq!(memo.chord_kept(), Some(&rat(1, 800)));
    assert_eq!(reference(&mut memo, "0.005"), at);
    assert_eq!(reference(&mut memo, ""), first);
    assert_eq!(memo.chord_kept(), Some(&rat(1, 800)));
    for (chord, text) in [(rat(1, 320), "0.0125"), (rat(1, 8), "1/2"), (rat(1, 800), "1/200")] {
        let _ = reference(&mut memo, text);
        assert_eq!(memo.chord_kept(), Some(&chord), "{text}");
    }
}

#[test]
fn the_chord_of_an_offset_and_its_counters_are_the_references() {
    use crate::chord::{chord_counters, chord_of, CHORD_BUDGET_NM, STATION_PLANS_AT_REQUEST_BUDGET};
    // `chord_budget(offset) = offset / 4`; `_chord_counters`: the nanometres rounded up, then the number of plans
    for (offset, chord, nanometres) in [((1, 200), (1, 800), 1_250_000), ((1, 3), (1, 12), 83_333_334), ((1, 2), (1, 8), 125_000_000), ((1, 7), (1, 28), 35_714_286)] {
        let budget = chord_of(&rat(offset.0, offset.1));
        assert_eq!(budget, rat(chord.0, chord.1));
        assert_eq!(
            chord_counters(&budget, 3).unwrap(),
            vec![(CHORD_BUDGET_NM.to_owned(), nanometres), (STATION_PLANS_AT_REQUEST_BUDGET.to_owned(), 3)]
        );
    }
}

#[test]
fn a_domain_off_the_exact_plane_answers_by_its_lift_or_declines_by_name() {
    // TICK_SURFACE_ANSWER_V1: a near-planar frame is admitted (no width-distortion record to judge) and lifted onto its source triangles
    let surfaced = |surface: Option<SurfaceLift>| {
        let mut value = domain();
        value.program.geometry = None;
        value.program.operand = TopologyOperand::Sources;
        value.frame.lattice_scale = None;
        let facts = value.materialize.as_mut().unwrap();
        facts.stations.table.scale = 1;
        facts.admission.certificate = "NearPlanarProjectionCertificateV1".into();
        facts.admission.planarity = Some("NEAR_PLANAR".into());
        facts.admission.width = Some(Width {
            law: "INTRINSIC_WIDTH_RELATIVE_V1".into(),
            budget: rat(1, 20),
            min_cos_squared: rat(1, 1),
            measured: 3,
            worst: Some(("tri".into(), "face".into())),
            degenerate: 0,
            first_degenerate: None,
            folded: 0,
            first_folded: None,
        });
        facts.surface = surface;
        PreparedDomain::checked(value).unwrap()
    };
    let off = TickPolicy { certificate: CertificateOrder::OFF, ..policy() };
    let at = |offset: &str| TickPolicy { decal_offset: offset.into(), ..off.clone() };
    let declined = |prepared: &PreparedDomain, policy: &TickPolicy| tick_domain(prepared, &mut DomainMemo::new(), "0.25", policy).unwrap_err().reason();
    // a lift the wire does not carry is named
    assert_eq!(declined(&surfaced(None), &off), format!("UNSUPPORTED:{NOT_PORTED_SURFACE_LIFT}: the wire has no surface row"));
    let unavailable = surfaced(Some(SurfaceLift::Unavailable("ValueError: no".into())));
    assert_eq!(declined(&unavailable, &off), format!("UNSUPPORTED:{NOT_PORTED_SURFACE_LIFT}: ValueError: no"));
    // the lift's refusal is the domain's answer only where the reference reaches `_lift_of`: after the exact mesh, whose own decline comes
    // first (this fixture's frames do not resolve; the corpora's gate answers the refusal itself)
    let refused = |outcome: &str| surfaced(Some(SurfaceLift::Refused { outcome: outcome.into(), detail: "why".into() }));
    let mesh_first = declined(&refused("SURFACE_LIFT_CHART_SNAP_FLIPPED_TRIANGLE"), &at("0.005"));
    assert!(mesh_first.starts_with("UNSUPPORTED:NOT_PORTED:FRAMES"), "{mesh_first}");
    // a refusal of the offset normals before the judge (no opposition facts) is the row's at every offset: after the exact mesh again
    let opposed = refused(SURFACE_OFFSET_NORMAL_OPPOSES_TRIANGLE);
    assert!(declined(&opposed, &at("0.005")).starts_with("UNSUPPORTED:NOT_PORTED:FRAMES"));
    assert!(declined(&opposed, &at("0.02")).starts_with("UNSUPPORTED:NOT_PORTED:FRAMES"));
    // TICK_CERTIFICATE_SURFACE_V1: under the certificate's order a surface domain takes the same road (its certificate is the tick's), so this
    // fixture meets the exact mesh's decline first there too
    let ordered = TickPolicy { certificate: CertificateOrder::DEFAULT, ..off.clone() };
    assert!(declined(&opposed, &ordered).starts_with("UNSUPPORTED:NOT_PORTED:FRAMES"));
    assert!(!declined(&opposed, &ordered).contains(NOT_PORTED_CERTIFICATE_SURFACE));
}

/// OPPOSITION_FACTS_ON_WIRE_V1: the lift at the request's offset is judged from the facts on the wire, at `min(offset, reference)` - a reach
/// of 2^-8 under a floor of 0.5 is beyond the tolerance at the reference (and above it) and at 0.015, within it at 0.0125 and 0.005; an
/// unbounded triangle refuses at every offset; a refusal before the judge is the row's.
#[test]
fn the_lift_at_an_offset_is_judged_from_the_opposition_facts() {
    use crate::domain::{surface_lift, Surface};
    let notes = SurfaceNotes {
        head: ["DEVELOPABLE_LIFT_ONTO_UNFOLDED_SOURCE_TRIANGLES".into(), "head".into()],
        after: vec![],
        opposition: Some(OppositionLine { at: 0, outcome: "SURFACE_OFFSET_OPPOSITION_TOLERATED".into(), token: "domain".into() }),
    };
    let lift = SurfaceFacts { scale: 1, triangles: vec![], degenerate: 0, snapped: 0, residual: rat(0, 1), collapsed: 0, notes };
    let opposed = |floor: Option<f64>| OpposedTriangle { triangle: "t:1".into(), vertex: "v:1".into(), worst: -(2f64.powi(-8)), floor };
    let mut facts = planar_facts();
    facts.surface = Some(SurfaceLift::Lift(lift));
    facts.opposed = vec![opposed(Some(0.5))];
    let judged = |facts: &MaterializeFacts, offset: &str| -> String {
        let at = offset_of(offset).unwrap();
        match surface_lift(facts, at.as_ref()).unwrap() {
            Surface::Refused(outcome, detail) => format!("{outcome}: {detail}"),
            Surface::Lift(_, judged, remembered) => format!("LIFT {} {remembered} {:?}", judged.tolerated.len(), judged.counters()),
        }
    };
    let beyond = |name: &str, offset: &str, depth: &str| {
        format!(
            "{SURFACE_OFFSET_NORMAL_OPPOSES_TRIANGLE}: the offset normal of vertex v:1 opposes the normal of its triangle t:1 (depth bound {depth} m at \
             the {name} offset {offset} m against the tolerance 0.0001 m)"
        )
    };
    // the values of CPython: `.6g` rounds the binary64 0.015 * 2^-7 (just below 0.0001171875) down; the counter is the ceiling of the depth
    assert_eq!(judged(&facts, "0.02"), beyond("reference", "0.02", "0.00015625"));
    assert_eq!(judged(&facts, "0.05"), beyond("reference", "0.02", "0.00015625"));
    assert_eq!(judged(&facts, "0.015"), beyond("request's", "0.015", "0.000117187"));
    let tolerated = |nanometres: i64| {
        format!("LIFT 1 false [(\"MATERIALIZE_OFFSET_OPPOSITIONS_TOLERATED\", 1), (\"MATERIALIZE_OFFSET_OPPOSITION_WORST_DEPTH_NANOMETRES\", {nanometres})]")
    };
    assert_eq!(judged(&facts, "0.0125"), tolerated(97657));
    assert_eq!(judged(&facts, "0.005"), tolerated(39063));
    let mut unbounded = facts.clone();
    unbounded.opposed = vec![opposed(None)];
    unbounded.surface = Some(SurfaceLift::Refused { outcome: SURFACE_OFFSET_NORMAL_OPPOSES_TRIANGLE.into(), detail: "the wire's".into() });
    let refused = format!("{SURFACE_OFFSET_NORMAL_OPPOSES_TRIANGLE}: the offset normal of vertex v:1 opposes the normal of its triangle t:1");
    assert_eq!((judged(&unbounded, "0.005"), judged(&unbounded, "0.02")), (refused.clone(), refused));
    unbounded.opposed.clear();
    assert_eq!(judged(&unbounded, "0.005"), format!("{SURFACE_OFFSET_NORMAL_OPPOSES_TRIANGLE}: the wire's"));
}

fn exhaustible(cap: u64) -> PreparedDomain {
    let mut value = domain();
    value.program.geometry = None;
    value.program.operand = TopologyOperand::Sources;
    value.frame.lattice_scale = None;
    value.materialize.as_mut().unwrap().stations.table.scale = 1;
    for face in &mut value.regions[0].partition.as_mut().unwrap().faces {
        face.line.as_mut().unwrap().q = rat(6, 1);
    }
    value.identity.budget.as_mut().unwrap().cap = Some(cap);
    PreparedDomain::checked(value).unwrap()
}

#[test]
fn a_coverage_that_is_not_exact_is_answered_by_the_name_the_reference_gives_it() {
    // `admit_domain`: the exhausted coverage is the domain's outcome COVERAGE_IS_NOT_EXACT at this width, the coverage outcome in its detail
    let buffers = tick_domain(&exhaustible(15), &mut DomainMemo::new(), "0.125", &policy()).unwrap();
    assert_eq!(buffers.outcome, COVERAGE_IS_NOT_EXACT);
    assert_eq!(buffers.detail, "coverage:EXACT_CANONICALIZATION_WORK_BUDGET_EXHAUSTED");
    assert!(buffers.to_bytes().is_ok());
}

#[test]
fn a_decline_after_an_answered_tick_is_the_one_way_transition_at_that_width() {
    // (the synthetic partition pays the same at every width, so the answered tick here is the offset's refusal; the rule reads only that
    // the domain was answered before)
    let prepared = sources_only();
    let mut memo = DomainMemo::new();
    let outside = TickPolicy { decal_offset: "3/4".into(), ..policy() };
    assert_eq!(tick_domain(&prepared, &mut memo, "0.25", &outside).unwrap().outcome, DECAL_OFFSET_OUT_OF_RANGE);
    assert_eq!(memo.answered(), 1);
    // a decline of the run stays the run's
    let decline = tick_domain(&prepared, &mut memo, "0", &policy()).unwrap_err();
    assert!(decline.reason().starts_with("RUN:ALPHA") && !decline.sticky());
    // on a cold memo this tick is the part not ported; after an answered tick it is the transition, named, kept
    let cold = tick_domain(&prepared, &mut DomainMemo::new(), "0.3", &policy()).unwrap_err();
    assert_eq!(cold, Decline::Unsupported(NOT_PORTED_CERTIFICATE.into()));
    let decline = tick_domain(&prepared, &mut memo, "0.3", &policy()).unwrap_err();
    assert_eq!(decline, Decline::AtWidth(Decline::Unsupported(NOT_PORTED_CERTIFICATE.into()).reason()));
    assert_eq!(decline.reason(), format!("{AT_WIDTH}UNSUPPORTED:{NOT_PORTED_CERTIFICATE}"));
    assert!(decline.sticky());
    // the transition of a transition, and of a run's decline, is itself
    assert_eq!(decline.clone().at_width(), decline);
    assert_eq!(Decline::Run("ALPHA".into()).at_width(), Decline::Run("ALPHA".into()));
}

fn shown(coverage: &crate::coverage::DomainCoverage) -> (String, String, Vec<String>, Option<[u64; 6]>) {
    (coverage.outcome.to_owned(), coverage.detail.clone(), texts(coverage), coverage.budget.as_ref().map(|budget| budget.articles()))
}

/// RUST_DOMAIN_WORK_BUDGET_V1 at the tick: what the memo keeps between widths is a pure cache, so a width answers the same outcome, the same
/// faces and the same budget articles after any history of widths (warm) as on a memo that never saw another width (cold).
#[test]
fn a_width_answers_the_same_outcome_and_articles_warm_and_cold() {
    let widths = ["0.25", "0.3", "0.27", "0.125", "0.25", "100", "0.3"];
    for cap in [1 << 23, 15, 400] {
        let prepared = exhaustible(cap);
        let mut warm = DomainMemo::new();
        for width in widths {
            let alpha = alpha_of(width).unwrap();
            let hot = shown(&warm.coverage_at(&prepared, &alpha).unwrap());
            let cold = shown(&DomainMemo::new().coverage_at(&prepared, &alpha).unwrap());
            assert_eq!(hot, cold, "cap {cap} width {width}");
            let ticked = |memo: &mut DomainMemo| match tick_domain(&prepared, memo, width, &policy()) {
                Ok(buffers) => (buffers.outcome, buffers.detail),
                Err(decline) => ("DECLINED".to_owned(), decline.reason().trim_start_matches(AT_WIDTH).to_owned()),
            };
            assert_eq!(ticked(&mut warm), ticked(&mut DomainMemo::new()), "cap {cap} width {width}");
        }
    }
}

#[test]
fn the_wire_fields_the_coverage_reads_are_checked_by_name() {
    let mut value = domain();
    value.identity.budget.as_mut().unwrap().cap = Some(14);
    assert!(declined(value).starts_with("INPUT:BUDGET_SPENT: the PREPARE budget spent 15 of the cap 14"));
    let mut value = domain();
    value.frame.lattice_scale = Some(rat(0, 1));
    assert!(declined(value).starts_with("INPUT:LATTICE_SCALE: 0/1 is not positive"));
    let mut value = domain();
    value.frame.lattice_scale = Some(rat(-3, 2));
    assert!(declined(value).starts_with("INPUT:LATTICE_SCALE: -3/2 is not positive"));
    let usage = |id: &str| ChainUse {
        use_id: id.into(),
        chain_id: "chain".into(),
        owner_patch_id: "patch".into(),
        patch_domain_id: "patch-domain".into(),
        loop_id: None,
        orientation: "A_START_TO_END".into(),
    };
    let mut value = domain();
    value.snapshot.uses = vec![usage("b"), usage("a")];
    assert!(declined(value).starts_with("INPUT:SNAPSHOT_USES_ORDER"));
    let mut value = domain();
    value.snapshot.uses = vec![usage("a"), usage("a")];
    assert!(declined(value).starts_with("INPUT:SNAPSHOT_USES_ORDER"));
    let chain = |id: &str| Chain { chain_id: id.into(), closed: false, vertices: vec![], edges: vec![] };
    let mut value = domain();
    value.snapshot.chains = vec![chain("b"), chain("a")];
    assert!(declined(value).starts_with("INPUT:SNAPSHOT_CHAINS_ORDER"));
}

/// The chord law finds a repeated source vertex or face id by adjacency, so an unsorted snapshot (a repeated id away from its twin would pass
/// that guard) is a named decline when the wire is opened; a repeated id side by side stays for the law to name.
#[test]
fn an_unsorted_snapshot_is_declined_by_name_so_the_adjacent_repeat_guards_are_sound() {
    let vertex = |id: &str| (id.to_owned(), Some([0.0, 0.0, 0.0]));
    let face = |id: &str| (SourceFace { face_id: id.into(), patch_id: "p".into(), vertex_cycle: vec![], edge_cycle: vec![] }, [0.0, 0.0, 1.0]);
    for order in [["b", "a", "c"], ["a", "c", "b"], ["c", "a", "a"], ["a", "b", "a"]] {
        let mut value = domain();
        value.snapshot.vertices = order.iter().map(|id| vertex(id)).collect();
        let decline = declined(value);
        assert!(decline.starts_with("INPUT:SNAPSHOT_VERTICES_ORDER"), "{order:?}: {decline}");
        let mut value = domain();
        value.snapshot.faces = order.iter().map(|id| face(id)).collect();
        let decline = declined(value);
        assert!(decline.starts_with("INPUT:SNAPSHOT_FACES_ORDER"), "{order:?}: {decline}");
    }
    let mut value = domain();
    value.snapshot.vertices = ["a", "b", "b", "c"].iter().map(|id| vertex(id)).collect();
    value.snapshot.faces = ["a", "b", "b", "c"].iter().map(|id| face(id)).collect();
    assert!(PreparedDomain::checked(value).is_ok());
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

// ---- slice B3w: admit_domain over the MATERIALIZE section, the station table priced -------------------------------------------------

/// `sources_only` with the MATERIALIZE section changed by `change`.
/// The domain bound from its sources, without a lattice (the station table's scale is then one).
fn sources_bound() -> PreparedDomainV1 {
    let mut value = domain();
    value.program.geometry = None;
    value.program.operand = TopologyOperand::Sources;
    value.frame.lattice_scale = None;
    value.materialize.as_mut().unwrap().stations.table.scale = 1;
    value
}

fn with_facts(change: impl FnOnce(&mut MaterializeFacts)) -> PreparedDomain {
    let mut value = sources_bound();
    change(value.materialize.as_mut().unwrap());
    PreparedDomain::checked(value).unwrap()
}

fn answered(prepared: &PreparedDomain) -> (String, String) {
    let buffers = tick_domain(prepared, &mut DomainMemo::new(), "0.25", &policy()).unwrap();
    assert!(buffers.to_bytes().is_ok());
    (buffers.outcome, buffers.detail)
}

#[test]
fn a_wire_of_an_older_writer_is_declined_by_its_schema_when_opened() {
    let mut value = domain();
    value.materialize = None;
    let decline = declined(value);
    assert!(decline.starts_with("INPUT:PREPARED_WIRE_SCHEMA: the wire carries no MATERIALIZE section"), "{decline}");
}

#[test]
fn the_planar_metric_and_its_certificate_are_judged_as_admit_domain_judges_them() {
    // a frame of another class (its metric is the wire's `RationalAffinePlanarMetricV2`): named by its class
    let mut value = sources_bound();
    value.frame.kind = "DevelopableBandFrameV1".into();
    value.materialize.as_mut().unwrap().admission.planar_metric = false;
    assert_eq!(answered(&PreparedDomain::checked(value).unwrap()), ("DOMAIN_IS_NOT_PLANAR_ADMITTED".into(), "DevelopableBandFrameV1".into()));
    let unknown = with_facts(|facts| {
        facts.admission.planarity = None;
        facts.admission.certificate = "CurvedCertificateV9".into();
    });
    assert_eq!(answered(&unknown), ("DOMAIN_IS_NOT_PLANAR_ADMITTED".into(), "CurvedCertificateV9".into()));
    let near = with_facts(|facts| facts.admission.planarity = Some("NEAR_PLANAR".into()));
    assert_eq!(answered(&near).0, "SURFACE_LIFT_UNAVAILABLE");
    let overlapping = with_facts(|facts| {
        facts.admission.planarity = Some("DEVELOPABLE_UNFOLDED".into());
        facts.admission.boundary_overlaps = 1;
        facts.admission.stretch = Some(Stretch {
            law: "EXACT_GRAM_SINGULAR_VALUE_BAND_V1".into(),
            budget: rat(1, 10),
            measured: 1,
            outside: 0,
            first_outside: None,
            worst: None,
            worst_band_squared_upper: rat(1, 1),
            degenerate: 0,
            flipped: 0,
            first_flipped: None,
        });
    });
    assert_eq!(answered(&overlapping), ("DEVELOPABLE_CHART_SELF_OVERLAP".into(), "1 boundary edge pairs of the unfolded chart meet or overlap".into()));
    // a coverage that is not EXACT is judged first, as `admit_domain` orders it
    let mut value = domain();
    value.program.geometry = None;
    value.program.operand = TopologyOperand::Sources;
    value.frame.lattice_scale = None;
    value.materialize.as_mut().unwrap().stations.table.scale = 1;
    value.frame.kind = "DevelopableBandFrameV1".into();
    value.materialize.as_mut().unwrap().admission.planar_metric = false;
    for face in &mut value.regions[0].partition.as_mut().unwrap().faces {
        face.line.as_mut().unwrap().q = rat(6, 1);
    }
    value.identity.budget.as_mut().unwrap().cap = Some(15);
    let first = tick_domain(&PreparedDomain::checked(value).unwrap(), &mut DomainMemo::new(), "0.125", &policy()).unwrap();
    assert_eq!(first.outcome, COVERAGE_IS_NOT_EXACT);
}

/// RUST_DOMAIN_WORK_BUDGET_V1: the station table read off the wire pays its recorded price on the tick's budget after the coverage; a price
/// that does not fit is declined at the width (STATIONS_PRICE_UNPAID_DECLINED_V1): the reference recomputes the table then (`memo.priced`
/// takes the hit as a miss), which the tick does not port yet, so the reference answers.
#[test]
fn the_station_table_pays_its_recorded_price_as_a_priced_memo_hit() {
    let spent = |prepared: &PreparedDomain| memo_spent(prepared);
    let roomy = with_facts(|_| {});
    let after_coverage = spent(&roomy);
    assert_eq!(tick_domain(&roomy, &mut DomainMemo::new(), "0.25", &policy()).unwrap_err(), Decline::Unsupported(NOT_PORTED_CERTIFICATE.into()));
    // the cap fits the coverage and one article short of the table's price
    let short = |cap: u64| {
        let mut value = domain();
        value.program.geometry = None;
        value.program.operand = TopologyOperand::Sources;
        value.frame.lattice_scale = None;
        value.materialize.as_mut().unwrap().stations.table.scale = 1;
        value.identity.budget.as_mut().unwrap().cap = Some(cap);
        PreparedDomain::checked(value).unwrap()
    };
    let unpaid = tick_domain(&short(after_coverage + 1), &mut DomainMemo::new(), "0.25", &policy()).unwrap_err();
    assert!(matches!(unpaid, Decline::AtWidth(_)), "{unpaid:?}");
    let reason = unpaid.reason();
    assert!(reason.starts_with("AT_WIDTH:UNSUPPORTED:STATIONS_PRICE_UNPAID: RUST_DOMAIN_WORK_BUDGET_V1: the exact work budget of MATERIALIZE"), "{reason}");
    assert!(reason.contains("cannot pay the recorded price 2 of the chain station table"), "{reason}");
    assert!(unpaid.sticky());
    // COMMIT's separate MATERIALIZE transaction can pay the same station table
    // after a coverage that left a single article on the preparation's budget.
    let full = TickPolicy { full_checks: true, ..policy() };
    let full_decline = tick_domain(&short(after_coverage + 1), &mut DomainMemo::new(), "0.25", &full).unwrap_err();
    assert_eq!(full_decline, Decline::Unsupported(NOT_PORTED_CERTIFICATE.into()));
    let fits = tick_domain(&short(after_coverage + 2), &mut DomainMemo::new(), "0.25", &policy()).unwrap_err();
    assert_eq!(fits, Decline::Unsupported(NOT_PORTED_CERTIFICATE.into()));
    // a price with nested priced values is not ported yet: named
    let nested = with_facts(|facts| facts.stations.nested = vec!["inner".into()]);
    let decline = tick_domain(&nested, &mut DomainMemo::new(), "0.25", &policy()).unwrap_err();
    assert!(decline.reason().starts_with("UNSUPPORTED:PRICED_NESTED"), "{}", decline.reason());
}

/// The budget after the coverage at 0.25 (what the station table is charged on).
fn memo_spent(prepared: &PreparedDomain) -> u64 {
    DomainMemo::new().coverage_at(prepared, &rat(1, 4)).unwrap().budget.unwrap().spent()
}

#[test]
fn a_priced_value_is_paid_once_per_tick() {
    let mut budget = cftuv_canon::budget::WorkBudget::bounded(10);
    let mut paid = crate::domain::Paid::default();
    assert!(paid.charge(&mut budget, "stations", [1, 2, 0, 0, 0, 0], &[]).unwrap());
    assert!(paid.charge(&mut budget, "stations", [1, 2, 0, 0, 0, 0], &[]).unwrap());
    assert_eq!((budget.spent(), paid.ids()), (3, &["stations".to_owned()][..]));
    assert!(!paid.charge(&mut budget, "other", [8, 0, 0, 0, 0, 0], &[]).unwrap());
    assert_eq!(budget.spent(), 3, "a price that does not fit pays nothing");
}

/// M3: what the station table repeats of other sections is the same there: the frame's scale and gram, the frame's class as the admission's
/// planar metric, and every region, chain and use it names; a violation is a named `INPUT:` when the wire is opened.
#[test]
fn the_station_table_agrees_with_the_sections_it_repeats() {
    let refused = |change: &dyn Fn(&mut PreparedDomainV1), expected: &str| {
        let mut value = domain();
        value.snapshot.chains = vec![chain("chain:a")];
        value.snapshot.uses = vec![chain_use("use:a", "chain:a")];
        let region = value.regions[0].region_id.clone();
        value.materialize.as_mut().unwrap().stations.table.edges = vec![station_edge(&region, "chain:a", "use:a")];
        value.materialize.as_mut().unwrap().stations.table.runs = vec![station_run("chain:a", "use:a")];
        assert_eq!(declined(value.clone()), "ACCEPTED", "the base agrees");
        change(&mut value);
        let why = declined(value);
        assert!(why.starts_with(expected), "{expected}: {why}");
    };
    refused(&|value| station_table(value).scale = 512, "INPUT:STATIONS_SCALE: the table's scale 512 is not the frame's 1024/1");
    refused(&|value| value.frame.lattice_scale = None, "INPUT:STATIONS_SCALE: the table's scale 1024 is not the frame's 1/1");
    refused(&|value| value.frame.gram[3] = rat(2, 1), "INPUT:STATIONS_GRAM");
    refused(&|value| value.frame.kind = "DevelopableBandFrameV1".into(), "INPUT:ADMISSION_PLANAR_METRIC: true for a frame of the class DevelopableBandFrameV1");
    refused(&|value| station_table(value).edges[0].region_id = "host-v0:other:00000000".into(), "INPUT:STATIONS_REGION: the table names the region host-v0:other");
    refused(
        &|value| value.materialize.as_mut().unwrap().stations.spans = vec![("elsewhere".into(), vec![])],
        "INPUT:STATIONS_REGION: the table names the region elsewhere",
    );
    refused(&|value| value.snapshot.chains = vec![chain("chain:b")], "INPUT:STATIONS_CHAIN: the table names the chain chain:a");
    refused(
        &|value| value.snapshot.uses = vec![chain_use("use:b", "chain:a")],
        "INPUT:STATIONS_USE: the table names the chain use use:a",
    );
    refused(
        &|value| station_table(value).plan_joins = vec![["v".into(), "use:a".into(), "use:z".into()]],
        "INPUT:STATIONS_USE: the table names the chain use use:z",
    );
}

fn station_table(value: &mut PreparedDomainV1) -> &mut StationTable {
    &mut value.materialize.as_mut().unwrap().stations.table
}

fn chain(id: &str) -> Chain {
    Chain { chain_id: id.into(), closed: false, vertices: vec![], edges: vec![] }
}

fn chain_use(id: &str, chain: &str) -> ChainUse {
    ChainUse {
        use_id: id.into(),
        chain_id: chain.into(),
        owner_patch_id: String::new(),
        patch_domain_id: String::new(),
        loop_id: None,
        orientation: "A_START_TO_END".into(),
    }
}

fn station_run(chain: &str, use_id: &str) -> StationRun {
    StationRun {
        run_id: format!("{use_id}#run0").into(),
        chain_id: chain.into(),
        chain_use_id: use_id.into(),
        run_index: 0,
        origin: (0, 0),
        direction: (1, 0),
        s_origin: sum(0),
        inverse_length: sum(1),
        covector: (rat(1, 1), rat(0, 1)),
        physical_edge_ids: vec!["e0".into()],
        lineage_ids: vec![],
    }
}

fn station_edge(region: &str, chain: &str, use_id: &str) -> StationEdge {
    StationEdge {
        region_id: region.into(),
        key: [0, 0, 1, 0],
        run_id: format!("{use_id}#run0").into(),
        chain_id: chain.into(),
        chain_use_id: use_id.into(),
        physical_edge_id: "e0".into(),
        start: (0, 0),
        end: (1, 0),
        start_vertex_id: None,
        end_vertex_id: None,
        along_chain_use: true,
    }
}

/// TICK_CERTIFICATE_ORDER_V1: the switch read as `parametric_enabled()` reads it (`os.environ.get(..., "1").strip().lower() not in ("0", "off",
/// "false", "no")`); the host test pins the same over the process environment.
#[test]
fn the_certificate_is_ordered_unless_the_switch_reads_off() {
    use crate::domain::certificate_ordered_by;
    for (value, ordered) in [
        (None, true),
        (Some(""), true),
        (Some("1"), true),
        (Some("yes"), true),
        (Some("garbage"), true),
        (Some("0"), false),
        (Some("off"), false),
        (Some(" OFF\t"), false),
        (Some("False"), false),
        (Some("no"), false),
        (Some("\u{a0}No\u{3000}"), false),
        (Some("\u{1f}0\u{1c}"), false),
        (Some("0 0"), true),
        (Some("n\u{f6}"), true),
    ] {
        assert_eq!(certificate_ordered_by(value), ordered, "{value:?}");
    }
}

#[test]
fn the_memo_mirrors_the_references_entry_limit_oldest_first() {
    // MEMO_ENTRY_LIMIT_MIRRORED_V1: the entries of `MaterializeMemoV1` (`_store`, `put`), with the step entries of several pairs of laws (the
    // reference keys them by the run's laws; a tick reaches one pair, so the limit needs more pairs than the tick answers)
    use crate::buffers::AlphaInterval;
    use crate::certificate::StepPut;
    use crate::domain::{MemoEntry, MEMO_ENTRY_LIMIT};
    use std::sync::Arc;

    let mut memo = DomainMemo::new();
    let laws = |n: usize| TickPolicy { topology_law: format!("LAW_{n}"), ..policy() };
    let step = |n: usize, put: StepPut| MemoEntry::Step(policy().lift_law, format!("LAW_{n}"), put);
    let certified = AlphaInterval { status: "CERTIFIED".into(), reason: String::new(), alpha: 0.25, low: 0.2, high: Some(0.3), events: 0, clip_events: 0 };
    let templates = Arc::new(vec![Some(vec![])]);
    let record = |memo: &mut DomainMemo, n: usize, complete: bool| {
        let bounds = complete.then_some(&certified);
        let put = memo.step_of(&laws(n)).recorded(true, bounds, &templates).unwrap().unwrap();
        memo.put_entry(MemoEntry::Step(policy().lift_law, format!("LAW_{n}"), put));
    };
    memo.store_entry(MemoEntry::Stations);
    memo.store_entry(MemoEntry::Events);
    for n in 0..5 {
        record(&mut memo, n, true);
        record(&mut memo, n, false);
    }
    assert_eq!(memo.entries().len(), MEMO_ENTRY_LIMIT);
    assert_eq!(memo.step_sizes(), (5, 5));
    // a stored entry already kept stays where it is; a put one is the newest
    memo.store_entry(MemoEntry::Stations);
    assert_eq!(memo.entries()[0], MemoEntry::Stations);
    record(&mut memo, 0, true);
    assert_eq!(memo.entries()[MEMO_ENTRY_LIMIT - 1], step(0, StepPut::Certificates));
    // a new entry evicts the oldest: the station table, then the event table, then the attempts of the first pair (forgotten by its step memo)
    record(&mut memo, 5, true);
    assert!(!memo.entries().contains(&MemoEntry::Stations));
    record(&mut memo, 5, false);
    assert!(!memo.entries().contains(&MemoEntry::Events));
    assert_eq!(memo.step_of(&laws(0)).sizes(), (2, 1));
    record(&mut memo, 6, true);
    assert_eq!(memo.step_of(&laws(0)).sizes(), (2, 0), "the evicted attempts are forgotten, the certificates put since are kept");
    record(&mut memo, 6, false);
    assert_eq!(memo.step_of(&laws(1)).sizes(), (0, 1), "the evicted certificates are forgotten");
    // an evicted table read again is stored again as the newest
    memo.store_entry(MemoEntry::Stations);
    assert_eq!(memo.entries().last(), Some(&MemoEntry::Stations));
    assert_eq!(memo.entries().len(), MEMO_ENTRY_LIMIT);
}

#[test]
fn a_resident_program_is_shared_without_replay_across_audit_and_drag() {
    let mut value = domain();
    value.program.geometry = None;
    value.program.operand = TopologyOperand::Sources;
    let reference = PreparedDomain::checked(value.clone()).unwrap();
    let typed = PreparedDomain::resident(value.map_program(|bytes| bytes.replay().unwrap())).unwrap();
    let mut drag = DomainMemo::new();
    let mut commit = DomainMemo::new();
    assert!(std::ptr::eq(drag.program(&typed).unwrap(), commit.program(&typed).unwrap()));
    for memo in [&mut drag, &mut commit] {
        for width in [rat(1, 2048), rat(1, 1024), rat(1, 2048)] {
            let actual = memo.coverage_at(&typed, &width).unwrap();
            let expected = DomainMemo::new().coverage_at(&reference, &width).unwrap();
            assert_eq!(texts(&actual), texts(&expected));
            assert_eq!(actual.budget.unwrap().articles(), expected.budget.unwrap().articles());
        }
        assert_eq!(memo.replays(), 0);
    }
}
