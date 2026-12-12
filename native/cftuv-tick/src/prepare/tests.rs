use super::*;
use crate::domain::{CertificateOrder, SILHOUETTE_TOPOLOGY, UV_DIRECT_STRIP};
use crate::export::{prepare_domain, RetryReport};
use crate::{full_audit, tick_opened, DomainMemo, TickPolicy};
use cftuv_core::codec::Value;
use cftuv_prepared::{BoundaryLoop, Chain, ChainUse, SourceFace};

fn polygon(points: &[(i64, i64)]) -> (DomainFacts, TopologyFacts) {
    let template = crate::domain_tests::domain();
    let mut identity = template.identity;
    identity.owner_patch_id = "host-patch:fixture:3".into();
    identity.budget = None;
    let mut frame = template.frame;
    frame.lattice_scale = None;
    let mut snapshot = SnapshotFacts::default();
    let host = template.materialize.unwrap();
    let mut topology = TopologyFacts {
        base_scale: 1024,
        metric_id: "frame".into(),
        profile_policy: graph::DENSITY.into(),
        max_subturn: "LINEAR_REFLEX_DENSITY_2_V1".into(),
        ..Default::default()
    };
    let mut station_law = StationLaw::default();
    let mut face = SourceFace {
        face_id: "face".into(),
        patch_id: identity.owner_patch_id.clone(),
        vertex_cycle: vec![],
        edge_cycle: vec![],
    };
    let mut boundary = BoundaryLoop {
        loop_id: "outer".into(),
        patch_domain_id: identity.patch_domain_id.clone(),
        kind: "OUTER".into(),
        uses: vec![],
    };
    for (i, &(x, y)) in points.iter().enumerate() {
        let (a, b) = (format!("v{i}"), format!("v{}", (i + 1) % points.len()));
        let (edge, chain, id) = (format!("e{i}"), format!("c{i}"), format!("u{i}"));
        frame.coordinates.push((a.clone(), Rat::from_i64(x), Rat::from_i64(y)));
        snapshot.vertices.push((a.clone(), Some([x as f64, y as f64, 0.])));
        snapshot.edges.push((edge.clone(), a.clone(), b.clone()));
        face.vertex_cycle.push(a.clone());
        face.edge_cycle.push(edge.clone());
        snapshot.chains.push(Chain {
            chain_id: chain.clone(),
            closed: false,
            vertices: vec![a, b],
            edges: vec![edge],
        });
        snapshot.uses.push(ChainUse {
            use_id: id.clone(),
            chain_id: chain.clone(),
            owner_patch_id: identity.owner_patch_id.clone(),
            patch_domain_id: identity.patch_domain_id.clone(),
            loop_id: Some(boundary.loop_id.clone()),
            orientation: "A_START_TO_END".into(),
        });
        topology
            .source_lineage
            .insert(chain.clone(), [format!("lineage{i}")].into());
        topology
            .record_lineage
            .insert(chain, [format!("chain-source:{}:{i}", identity.owner_patch_id)].into());
        topology.launches.insert(id.clone(), format!("launch{i}"));
        topology.selected.insert(id.clone());
        topology.sectors.push([id.clone(), format!("sector{i}")]);
        boundary.uses.push(id);
        station_law.kinds.push("PHYSICAL_DECAL_SOURCE".into());
    }
    snapshot.faces.push((face, [0., 0., 1.]));
    snapshot.loops.push(boundary);
    let facts = DomainFacts {
        identity,
        frame,
        snapshot,
        admission: host.admission,
        grid: host.grid,
        station_law,
        surface: None,
        opposed: vec![],
        laws: vec![("silhouette_uv_slide".into(), Law::Value(Value::Frac(Rat::zero())))],
    };
    (facts, topology)
}

fn square() -> (DomainFacts, TopologyFacts) {
    polygon(&[(0, 0), (3, 0), (3, 3), (0, 3)])
}

fn same_source(topology: &mut TopologyFacts) {
    let first = topology.record_lineage["c0"].clone();
    for records in topology.record_lineage.values_mut() {
        *records = first.clone();
    }
}

#[test]
fn cold_and_commit_share_the_full_audit_without_replay_or_warm_width_state() {
    let (facts, topology) = square();
    let mut report = RetryReport::default();
    let opened = prepare_domain(facts, topology, &mut report).unwrap();
    let prepared = match &opened {
        OpenedWire::Prepared(v) => v,
        OpenedWire::Refused(e) => panic!("{e:?}"),
    };
    let data = prepared.wire();
    assert_eq!(data.regions.len(), 1);
    assert_eq!(data.plan.strips.len(), 4);
    assert_eq!(data.regions[0].owner_by_edge.len(), 4);
    let stations = &prepared.materialize().unwrap().stations;
    assert_eq!(stations.table.runs.len(), 4);
    assert_eq!(stations.table.edges.len(), 4);
    assert!(stations.table.skips.is_empty());
    assert_eq!(stations.spans[0].1.len(), 4);
    let policy = TickPolicy {
        uv_policy_id: UV_DIRECT_STRIP.into(),
        topology_law: SILHOUETTE_TOPOLOGY.into(),
        lift_law: crate::admit::PRODUCT_LIFT_LAW.into(),
        decal_offset: "0.005".into(),
        certificate: CertificateOrder::DEFAULT,
        full_checks: false,
    };
    let cold = full_audit(&opened, "0.1", &policy).unwrap();
    assert!(cold.view.is_some(), "{:?} {:?}", cold.outcome, cold.detail);
    assert!(cold.commit_records.is_some());
    let mut memo = DomainMemo::new();
    for alpha in ["0.1", "0.3", "0.1"] {
        let live = tick_opened(&opened, &mut memo, alpha, &policy).unwrap();
        if alpha == "0.1" {
            assert_eq!(live.view, cold.view);
        }
        assert_eq!(memo.replays(), 0);
    }
    assert_eq!(cold, full_audit(&opened, "0.1", &policy).unwrap());
    assert!(!policy.full_checks);
}

#[test]
fn named_front_refusals_do_not_leave_a_partial_patch() {
    for (duplicate, expected) in [
        (false, "PLANAR_OWNER_INTERIOR_DIRECTION_REQUIRED"),
        (true, "REFERENCE_MULTISECTOR_CHAIN_USE_UNSUPPORTED"),
    ] {
        let (facts, mut topology) = square();
        if duplicate {
            topology.sectors.push(["u0".into(), "second".into()]);
        } else {
            topology.sectors.remove(0);
        }
        match prepare_domain(facts, topology, &mut RetryReport::default()).unwrap() {
            OpenedWire::Refused(e) => {
                assert_eq!(e.outcome, "PLAN_IS_NOT_COMPILED");
                assert_eq!(e.detail, expected);
            }
            _ => panic!("one invalid use invalidates the domain"),
        }
    }
}

#[test]
fn only_an_owner_source_and_a_strictly_soft_bend_join_flows() {
    let (facts, mut topology) = square();
    same_source(&mut topology);
    let stations = compile(facts, topology).unwrap().stations().unwrap();
    assert_eq!(stations.table.skips.len(), 4);
    assert!(stations
        .table
        .skips
        .iter()
        .all(|(_, why)| &**why == "JOIN_BEND_BEYOND_QUARTER_TURN"));
    assert!(stations.table.joins.is_empty());
    let (facts, mut topology) = polygon(&[(0, 0), (2, 0), (3, 1), (3, 3), (2, 4), (0, 4), (-1, 3), (-1, 1)]);
    same_source(&mut topology);
    let compiled = compile(facts, topology).unwrap();
    let stations = compiled.stations().unwrap();
    assert_eq!(stations.table.same_chain_joins.len(), 8);
    assert_eq!(stations.table.joins.len(), 7);
    assert_eq!(stations.table.cuts.len(), 1);
    let [_, last, first, chain] = &stations.table.cuts[0];
    assert_eq!((&**last, &**first, &**chain), ("u7", "u0", "c0"));
    assert!(stations.price.iter().any(|&n| n > 0));
    assert!(!stations.memory.squarefree.is_empty());
    assert_eq!(stations, compiled.stations().unwrap());
}

#[test]
fn changing_chain_direction_and_uses_input_order_preserves_oriented_station_edges() {
    let (facts, topology) = square();
    let original = compile(facts, topology).unwrap().stations().unwrap();
    let (mut facts, mut topology) = square();
    facts.snapshot.chains[0].vertices.reverse();
    facts.snapshot.uses[0].orientation = "B_START_TO_END".into();
    topology.sectors.reverse();
    let reversed = compile(facts, topology).unwrap().stations().unwrap();
    assert_eq!(original, reversed);
}

fn reflex(fourth: i64, sign: i8) -> (DomainFacts, TopologyFacts) {
    use cftuv_domain_topology::{Angle, Endpoint};
    let (mut facts, mut topology) = polygon(&[(0, 0), (4, 0), (4, 2), (2, 2), (fourth, 4), (0, 4)]);
    let half = ["1".into(), "2".into()];
    topology.corners.push(Corner {
        id: "corner".into(),
        vertex: "v3".into(),
        sector: "reflex".into(),
        angle: Some(Angle {
            lower: half.clone(),
            upper: half,
            lower_kind: Endpoint::Closed,
            upper_kind: Endpoint::Closed,
        }),
    });
    topology.angular_sectors.insert(
        "reflex".into(),
        AngularSector {
            domain: facts.identity.patch_domain_id.clone(),
            uses: vec!["u2".into(), "u3".into()],
        },
    );
    topology.turns.insert("reflex".into(), sign);
    facts.station_law.corners.push("v3".into());
    topology.triangles = vec![
        ("a".into(), "face".into(), ["v1".into(), "v2".into(), "v3".into()]),
        ("b".into(), "face".into(), ["v3".into(), "v4".into(), "v5".into()]),
    ];
    (facts, topology)
}

#[test]
fn a_reflex_corner_has_one_fan_shared_by_its_incident_strips() {
    let (facts, topology) = reflex(2, -1);
    let compiled = compile(facts, topology).unwrap();
    let (_, laws, fans, _) = compiled.retry_inputs();
    assert_eq!(laws.len(), 6);
    assert_eq!(fans.len(), 1);
    assert_eq!(fans[0].supports.len(), 1);
    assert_eq!(compiled.counters[2], ("CONVEYOR_RATIONAL_VERTEX_FANS".into(), 1));
    assert!(compiled
        .counters
        .iter()
        .any(|(name, n)| name == "CONVEYOR_FAN_SUPPORTS" && *n == 1));
}

#[test]
fn a_virtual_rail_midpoint_uses_a_miter_even_with_density_enabled() {
    let (facts, mut topology) = reflex(2, -1);
    topology.section_vertices.insert("v3".into());
    let compiled = compile(facts, topology).unwrap();
    assert!(compiled.retry_inputs().2.is_empty());
    assert!(compiled.counters.iter()
        .any(|(name, n)| name == "CONVEYOR_STRIP_SECTION_MITERED_CORNERS" && *n == 1));
}

#[test]
fn a_fold_miter_still_checks_the_turn_and_quarter_turn_bound_after_binding() {
    for (fourth, sign, reason) in [
        (2, -1, None),
        (3, -1, Some("BINDING_INSIDE_OWN_ORDINAL_WINDOW")),
        (2, 1, Some("PLANAR_OWNER_INTERIOR_DIRECTION_REQUIRED")),
    ] {
        let (mut facts, topology) = reflex(fourth, sign);
        facts.snapshot.vertices[5].1.as_mut().unwrap()[2] = 1.;
        let answer = compile(facts, topology);
        if let Some(expected) = reason {
            let Err(RegionFailure::Refused(error)) = answer else {
                panic!("invalid orientation or angle must refuse the domain")
            };
            assert_eq!(error.outcome, "DOMAIN_GEOMETRY_REFUSED");
            assert!(error.detail.contains(expected), "{}", error.detail);
        } else {
            let compiled = answer.unwrap();
            assert!(compiled.retry_inputs().2.is_empty());
            let table = compiled.stations().unwrap().table;
            assert_eq!(table.fold_miters.len(), 1);
            assert_eq!(&*table.fold_miters[0], "v3");
        }
    }
}

#[test]
fn zero_density_keeps_the_corner_miter_and_audits_orientation() {
    let (facts, mut topology) = reflex(2, -1);
    topology.max_subturn = "LINEAR_REFLEX_DENSITY_0_V1".into();
    let compiled = compile(facts, topology).unwrap();
    assert!(compiled.retry_inputs().2.is_empty());
    let table = compiled.stations().unwrap().table;
    assert!(table.fold_miters.is_empty());
    assert_eq!(table.density_zero_miters.len(), 1);
    assert_eq!(&*table.density_zero_miters[0], "v3");
}
fn split_source() -> (DomainFacts, TopologyFacts) {
    let (mut facts, mut topology) = polygon(&[(0, 0), (1, 0), (2, 0), (2, 2), (0, 2)]);
    let chain = &mut facts.snapshot.chains[0];
    chain.vertices.push("v2".into());
    chain.edges.push("e1".into());
    facts.snapshot.chains.remove(1);
    facts.snapshot.uses.remove(1);
    facts.snapshot.loops[0].uses.remove(1);
    facts.station_law.kinds.remove(1);
    topology.selected.remove("u1");
    topology.sectors.remove(1);
    topology.launches.remove("u1");
    topology.source_lineage.remove("c1");
    topology.record_lineage.remove("c1");
    topology.base_scale = 1;
    facts.frame.coordinates[1].1 = Rat::new(1.into(), 3.into()).unwrap();
    facts.frame.coordinates[2].1 = Rat::one();
    facts.frame.coordinates[3].1 = Rat::one();
    facts.snapshot.vertices[1].1 = Some([1. / 3., 0., 0.]);
    facts.snapshot.vertices[2].1 = Some([1., 0., 0.]);
    facts.snapshot.vertices[3].1 = Some([1., 2., 0.]);
    (facts, topology)
}

#[test]
fn a_refined_straight_chain_preserves_source_spans_and_records_its_unsnapped_residual() {
    let (facts, topology) = split_source();
    let compiled = compile(facts, topology).unwrap();
    assert_eq!(compiled.retry_inputs().1.len(), 5);
    assert_eq!(
        compiled.bridge.diagnostics().unwrap().residual,
        BigRational::new(1.into(), 6.into())
    );
    let table = compiled.stations().unwrap().table;
    assert_eq!(table.scale, 2);
    assert_eq!(table.edges.len(), 5);
    assert_eq!(table.runs.len(), 4);
    assert_eq!(table.runs[0].physical_edge_ids.len(), 2);
    let mut budget = crate::export::preparation_budget(&compiled.facts.identity.patch_domain_id);
    let region = crate::export::prepare_compiled(&compiled, &mut budget, &mut RetryReport::default()).unwrap();
    let OpenedWire::Prepared(prepared) = compiled.finish(region, budget).unwrap() else {
        panic!("valid chart refused")
    };
    let binding = prepared.materialize().unwrap().chords.as_ref().unwrap();
    assert_eq!(binding.refinement_power, 1);
    assert_eq!(binding.chains[0].assignments[0].node, (1, 0));
    assert_eq!(
        binding.chains[0].assignments[0].projection,
        Rat::new(2.into(), 3.into()).unwrap()
    );
}

#[test]
fn a_bent_straight_chain_refuses_before_the_front_error() {
    let (mut facts, mut topology) = split_source();
    facts.frame.coordinates[1].2 = Rat::one();
    topology.sectors.clear();
    let Err(RegionFailure::Refused(error)) = compile(facts, topology) else {
        panic!("invalid chart compiled")
    };
    assert_eq!(error.outcome, "PLAN_IS_NOT_COMPILED");
    assert_eq!(error.detail, "SOURCE_DECLARED_STRAIGHT_CHAIN_IS_NOT_LINEAR");
}
