//! The prefix of the exact plane (MATERIALIZE_PREFIX_TICK_V1) end to end on a synthetic domain: two strips of one run on the line `y = 0`, the mesh
//! with its node keys, the plane's positions, the law's numbers and the canonical triangles; and a strip without its edge declines by name.

use std::sync::Arc;

use cftuv_canon::budget::WorkBudget;
use cftuv_canon::CanonMemory;
use cftuv_core::exact::ExactCtx;
use cftuv_core::num::IBig;
use cftuv_core::products::ProductMemo;
use cftuv_core::rat::Rat;
use cftuv_core::sqrt_sum::{SignCounts, SqrtSum};
use cftuv_prepared::*;

use crate::coverage::{CoveredFace, DomainCoverage, RegionCoverage, CONVEYOR_EXACT, COVERAGE_EXACT};
use crate::prefix::{planar_prefix, Prefix};
use crate::Decline;

pub(crate) fn rat(value: i64) -> Rat {
    Rat::from_int(IBig::from(value))
}

pub(crate) fn sum(value: i64) -> SqrtSum {
    SqrtSum::rational(&rat(value))
}

fn triangle(index: i64) -> Vec<(SqrtSum, SqrtSum)> {
    vec![(sum(index), sum(0)), (sum(index + 1), sum(0)), (sum(index + 1), sum(1))]
}

fn line() -> Line {
    Line { a: rat(0), b: rat(1), c: rat(0), q: rat(1) }
}

pub(crate) fn wire() -> PreparedDomainV1 {
    let faces: Vec<Face> = (0..2)
        .map(|index| Face {
            owner: vec![index, 0, index + 1, 0],
            source_start: (index, 0),
            source_end: (index + 1, 0),
            points: triangle(index),
            doubled_area: sum(1),
            line: Some(line()),
        })
        .collect();
    PreparedDomainV1 {
        identity: Identity {
            patch_domain_id: "domain".into(),
            owner_patch_id: "patch".into(),
            source_revision: "rev".into(),
            decal_request_id: "request".into(),
            code_identity: String::new(),
            orders: vec!["NATIVE".into(); 4],
            budget: None,
        },
        program: CoverageProgram { sources: vec![], geometry: None, supports: None, topology: vec![], operand: TopologyOperand::Geometry },
        regions: vec![Region {
            region_id: "region".into(),
            bridge_outcome: "EXACT".into(),
            skeleton_outcome: None,
            face_outcome: None,
            owner_by_edge: vec![],
            wall_spans: vec![],
            wall_edge_count: 0,
            ambiguous_owner_spans: vec![],
            degraded_miter_corners: vec![],
            crowded_chains: None,
            face_spec_ids: None,
            partition: Some(Partition { outcome: "EXACT".into(), faces, doubled_area: sum(2), polygon_doubled_area: IBig::from(2), detail: String::new() }),
        }],
        frame: Frame {
            kind: "RationalAffinePlanarMetricV2".into(),
            chart_orientation: "COORDINATE_CCW_MATCHES_OWNER_PATCH".into(),
            origin: [rat(10), rat(20), rat(30)],
            basis_a: [rat(1), rat(0), rat(0)],
            basis_b: [rat(0), rat(1), rat(0)],
            gram: [rat(1), rat(0), rat(0), rat(1)],
            inverse_gram: [rat(1), rat(0), rat(0), rat(1)],
            plane_normal: Some([0.0, 0.0, 1.0]),
            source_normal: Some([0.0, 0.0, 1.0]),
            lattice_scale: Some(rat(1)),
            coordinates: vec![],
        },
        plan: PlanFacts { laws: vec![], strips: vec![], free_vertices: vec![], inert_face_pairs: vec![], shell_counters: vec![], shell_lines: vec![] },
        snapshot: SnapshotFacts::default(),
        recovery: None,
        materialize: None,
    }
}

pub(crate) fn edge(index: i64) -> StationEdge {
    StationEdge {
        region_id: Arc::from("region"),
        key: [index, 0, index + 1, 0],
        run_id: Arc::from("run"),
        chain_id: Arc::from("chain"),
        chain_use_id: Arc::from("use"),
        physical_edge_id: Arc::from(format!("edge{index}").as_str()),
        start: (index, 0),
        end: (index + 1, 0),
        start_vertex_id: None,
        end_vertex_id: None,
        along_chain_use: true,
    }
}

pub(crate) fn facts(edges: Vec<StationEdge>) -> MaterializeFacts {
    MaterializeFacts {
        admission: Admission { planar_metric: true, certificate: String::new(), planarity: Some("PLANAR_EXACT".into()), stretch: None, boundary_overlaps: 0, width: None },
        stations: Stations {
            price: [0; 6],
            nested: vec![],
            table: StationTable {
                scale: 1,
                gram: [rat(1), rat(0), rat(1)],
                runs: vec![StationRun {
                    run_id: Arc::from("run"),
                    chain_id: Arc::from("chain"),
                    chain_use_id: Arc::from("use"),
                    run_index: 0,
                    origin: (0, 0),
                    direction: (1, 0),
                    s_origin: sum(0),
                    inverse_length: sum(1),
                    covector: (rat(1), rat(0)),
                    physical_edge_ids: vec![],
                    lineage_ids: vec![],
                }],
                edges,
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

pub(crate) fn coverage() -> DomainCoverage {
    DomainCoverage {
        outcome: CONVEYOR_EXACT,
        detail: String::new(),
        alpha: rat(1),
        lattice_alpha: rat(1),
        regions: vec![RegionCoverage {
            region: 0,
            outcome: COVERAGE_EXACT,
            detail: String::new(),
            faces: (0..2).map(|index| CoveredFace { owner: vec![index, 0, index + 1, 0], spec_id: "spec".into(), instance_id: None, points: triangle(index), doubled_area: sum(1) }).collect(),
            doubled_area: sum(2),
            polygon_doubled_area: IBig::from(2),
        }],
        doubled_area: sum(2),
        polygon_doubled_area: IBig::from(2),
        budget: None,
    }
}

fn prefix(facts: &MaterializeFacts) -> Result<(Prefix, Vec<[f64; 3]>), Decline> {
    let mut memory = CanonMemory::new();
    let mut budget = WorkBudget::unlimited();
    let mut counts = SignCounts::default();
    let mut products = ProductMemo::new();
    let mut ctx = ExactCtx { memory: &mut memory, budget: &mut budget, counts: &mut counts, products: &mut products };
    planar_prefix(&mut ctx, &wire(), facts, &coverage(), false, true)
}

#[test]
fn two_strips_of_one_run_make_a_mesh_on_the_plane() {
    let (found, positions) = prefix(&facts(vec![edge(0), edge(1)])).unwrap();
    assert_eq!(found.covered.items.len(), 2);
    assert_eq!(found.frames.iter().map(|frame| frame.frame_key.as_str()).collect::<Vec<_>>(), ["run", "run"]);
    assert_eq!(found.face_regions, ["region", "region"]);
    let names: Vec<&str> = found.mesh.keys.iter().map(|key| key.name.as_str()).collect();
    assert_eq!(names.len(), 5, "{names:?}");
    assert!(names.iter().all(|name| name.starts_with("node:")), "{names:?}");
    // `origin + a * x + b * y` at the lattice scale 1
    let top = found.mesh.keys.iter().position(|key| key.first == (0, 2)).unwrap();
    assert_eq!(positions[top], [11.0, 21.0, 30.0]);
    assert_eq!(found.canonical.len(), 2);
    assert_eq!(found.settle_counters[0].0, "MATERIALIZE_QUADS_REFUSED_NOT_CONVEX");
}

#[test]
fn a_strip_without_its_edge_declines_by_the_reference_name() {
    let Err(Decline::Unsupported(text)) = prefix(&facts(vec![edge(0)])) else { panic!("an unnamed strip answered") };
    assert!(text.contains("STATION_CHAIN_UNNAMED"), "{text}");
}

#[test]
fn a_named_vertex_is_lifted_at_its_host_position_and_counted() {
    let mut named = facts(vec![edge(0), edge(1)]);
    named.stations.table.node_vertex_ids = vec![((Arc::from("region"), (1, 1)), Some(Arc::from("v")))];
    let (found, positions) = prefix(&named).unwrap();
    assert!(found.mesh.keys.iter().any(|key| key.name == "src:v"));
    let hosts: std::collections::HashMap<&str, Option<[f64; 3]>> = [("v", Some([11.0, 21.0, 30.0]))].into_iter().collect();
    let mut memory = CanonMemory::new();
    let mut budget = WorkBudget::unlimited();
    let mut counts = SignCounts::default();
    let mut products = ProductMemo::new();
    let mut ctx = ExactCtx { memory: &mut memory, budget: &mut budget, counts: &mut counts, products: &mut products };
    let sourced = crate::source::at_host_positions(&mut ctx, &found, positions, &hosts, Some(rat(1)), false).unwrap();
    assert_eq!((sourced.lift.lifted, sourced.lift.moved, sourced.lift.total), (1, 0, 1));
    assert_eq!(sourced.counters()[0], ("MATERIALIZE_SOURCE_VERTICES_LIFTED_AT_HOST".to_owned(), 1));
    assert_eq!(sourced.counters().len(), 7);
    assert_eq!(sourced.polygons, found.mesh.polygons);
    let mut table = named.stations.table.clone();
    table.restart_chain_ids = vec![Arc::from("b"), Arc::from("a")];
    table.fold_miters = (0..7).map(|index| Arc::from(format!("m{index}").as_str())).collect();
    table.skips = vec![(Arc::from("v"), Arc::from("JOIN_CORNER_NOT_ADJACENT"))];
    let mut regions = wire().regions;
    regions[0].degraded_miter_corners =
        vec![MiterCorner { envelope_spec_id: "spec".into(), corner_relation_id: "corner".into(), anchor: None, reason: "WHY".into() }];
    let found = crate::diagnostics::planar_diagnostics(&found.chords, &sourced, &table, &regions);
    assert_eq!(
        found.ids,
        [
            "diagnostic:U_RESTARTS_AT_DOMAIN_BORDER:a",
            "diagnostic:U_RESTARTS_AT_DOMAIN_BORDER:b",
            "diagnostic:CORNER_JOIN_SAME_PCHAIN_V1:domain",
            "diagnostic:CORNER_MITER_ON_FOLD_V1:domain",
            "diagnostic:DEGRADED_MITER_CORNER_IN_GEOMETRY:corner",
        ]
    );
    assert_eq!(
        found.lines[2],
        "CORNER_JOIN_SAME_PCHAIN_V1: 0 junctions of one host chain continued without a seam (none); kept as corners: JOIN_BEND_BEYOND_QUARTER_TURN=0, \
         JOIN_CORNER_NOT_ADJACENT=1, JOIN_WITHDRAWN_AT_STATION_CONFLICT=0"
    );
    assert!(found.lines[3].ends_with(": m0, m1, m2, m3, m4, m5 (+1 more)"), "{}", found.lines[3]);
    assert_eq!(found.lines[4], "DEGRADED_MITER_CORNER_IN_GEOMETRY: corner: WHY");
}