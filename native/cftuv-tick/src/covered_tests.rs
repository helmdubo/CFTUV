//! The merged faces and the chord stations of the tick (MATERIALIZE_PREFIX_TICK_V1) on synthetic faces: a merge of one chain on one line, the area
//! check, the lines of the owners, and the chord law's placement, skip and area balance.

use std::sync::Arc;

use cftuv_canon::budget::WorkBudget;
use cftuv_canon::CanonMemory;
use cftuv_core::exact::ExactCtx;
use cftuv_core::num::IBig;
use cftuv_core::products::ProductMemo;
use cftuv_core::rat::Rat;
use cftuv_core::sqrt_sum::{SignCounts, SqrtSum};
use cftuv_prepared::*;

use crate::coverage::{CoveredFace as CoverageFace, RegionCoverage, COVERAGE_EXACT};
use crate::covered::{covered_regions, station_chord_vertices, CoveredItem, REASON_NOT_MONOTONE};
use crate::Decline;

fn rat(numerator: i64, denominator: i64) -> Rat {
    Rat::new(IBig::from(numerator), IBig::from(denominator)).unwrap()
}

fn sum(numerator: i64, denominator: i64) -> SqrtSum {
    SqrtSum::rational(&rat(numerator, denominator))
}

fn point(x: i64, y: i64) -> (SqrtSum, SqrtSum) {
    (sum(x, 1), sum(y, 1))
}

/// The rectangle `[x0, x1] x [0, 1]` grown from its bottom edge.
fn rectangle(x0: i64, x1: i64) -> Vec<(SqrtSum, SqrtSum)> {
    vec![point(x0, 0), point(x1, 0), point(x1, 1), point(x0, 1)]
}

fn region(faces: &[(i64, i64)]) -> Region {
    Region {
        region_id: "region".into(),
        bridge_outcome: "EXACT".into(),
        skeleton_outcome: Some("EXACT".into()),
        face_outcome: Some("EXACT".into()),
        owner_by_edge: faces.iter().map(|(x0, x1)| (vec![*x0, 0, *x1, 0], "spec".to_owned())).collect(),
        wall_spans: vec![],
        wall_edge_count: 0,
        ambiguous_owner_spans: vec![vec![9, 9, 9, 8]],
        degraded_miter_corners: vec![],
        crowded_chains: None,
        face_spec_ids: None,
        partition: Some(Partition {
            outcome: "EXACT".into(),
            faces: faces
                .iter()
                .map(|(x0, x1)| Face {
                    owner: vec![*x0, 0, *x1, 0],
                    source_start: (*x0, 0),
                    source_end: (*x1, 0),
                    points: rectangle(*x0, *x1),
                    doubled_area: sum(2 * (x1 - x0), 1),
                    line: Some(Line { a: rat(0, 1), b: rat(1, 1), c: rat(0, 1), q: rat(1, 1) }),
                })
                .collect(),
            doubled_area: sum(2 * faces.iter().map(|(x0, x1)| x1 - x0).sum::<i64>(), 1),
            polygon_doubled_area: IBig::from(2 * faces.iter().map(|(x0, x1)| x1 - x0).sum::<i64>()),
            detail: String::new(),
        }),
    }
}

fn coverage(faces: &[(i64, i64)]) -> RegionCoverage {
    RegionCoverage {
        region: 0,
        outcome: COVERAGE_EXACT,
        detail: String::new(),
        faces: faces
            .iter()
            .map(|(x0, x1)| CoverageFace {
                owner: vec![*x0, 0, *x1, 0],
                spec_id: "spec".into(),
                instance_id: None,
                points: rectangle(*x0, *x1),
                doubled_area: sum(2 * (x1 - x0), 1),
            })
            .collect(),
        doubled_area: sum(2 * faces.iter().map(|(x0, x1)| x1 - x0).sum::<i64>(), 1),
        polygon_doubled_area: IBig::from(2 * faces.iter().map(|(x0, x1)| x1 - x0).sum::<i64>()),
    }
}

fn spans(faces: &[(i64, i64)], chain: &str) -> Vec<(Name, Vec<([i64; 4], Name)>)> {
    vec![(Arc::from("region"), faces.iter().map(|(x0, x1)| ([*x0, 0, *x1, 0], Arc::from(chain))).collect())]
}

fn covered(regions: &[Region], records: &[RegionCoverage], spans: &[(Name, Vec<([i64; 4], Name)>)]) -> Result<crate::covered::Covered, Decline> {
    let mut memory = CanonMemory::new();
    let mut budget = WorkBudget::unlimited();
    let mut counts = SignCounts::default();
    let mut products = ProductMemo::new();
    let mut ctx = ExactCtx { memory: &mut memory, budget: &mut budget, counts: &mut counts, products: &mut products };
    covered_regions(&mut ctx, regions, records, spans)
}

#[test]
fn two_faces_of_one_chain_on_one_line_merge_into_one_with_their_parts() {
    let faces = [(0, 2), (2, 4)];
    let found = covered(&[region(&faces)], &[coverage(&faces)], &spans(&faces, "chain")).unwrap();
    assert_eq!(found.items.len(), 1);
    let item = &found.items[0];
    assert_eq!(item.face.owner, vec![0, 0, 2, 0]);
    assert_eq!(item.face.merged_owners, vec![vec![2, 0, 4, 0]]);
    assert_eq!(item.face.parts.len(), 2);
    assert_eq!(item.face.doubled_area, sum(8, 1));
    assert_eq!(item.face.chain_id.as_deref(), Some("chain"));
    assert_eq!(item.line.b, rat(1, 1));
    assert_eq!((found.faces_in, found.matched, found.empty, found.separators), (2, 2, 0, 1));
    assert!(found.source_keys[0].contains(&vec![9, 9, 9, 8]) && found.source_keys[0].contains(&vec![0, 0, 2, 0]));
    assert_eq!(found.match_counters().len(), 8);
}

#[test]
fn faces_without_a_chain_stay_apart() {
    let faces = [(0, 2), (2, 4)];
    let found = covered(&[region(&faces)], &[coverage(&faces)], &[]).unwrap();
    assert_eq!(found.items.len(), 2);
    assert!(found.items.iter().all(|item| item.face.parts.is_empty() && item.face.chain_id.is_none()));
    assert_eq!(found.separators, 0);
}

#[test]
fn an_area_that_does_not_close_and_a_short_contour_with_an_area_decline_by_name() {
    let faces = [(0, 2), (2, 4)];
    let mut record = coverage(&faces);
    record.doubled_area = sum(9, 1);
    let Err(Decline::Unsupported(text)) = covered(&[region(&faces)], &[record], &[]) else { panic!("an open area answered") };
    assert!(text.contains("AREA_DOES_NOT_CLOSE"), "{text}");
    let mut record = coverage(&faces);
    record.faces[1].points.truncate(2);
    let Err(Decline::Unsupported(text)) = covered(&[region(&faces)], &[record], &[]) else { panic!("a lost face answered") };
    assert!(text.contains("SHORT_CONTOUR_WITH_AREA"), "{text}");
    let mut record = coverage(&faces);
    record.faces[1].points.truncate(2);
    record.faces[1].doubled_area = sum(0, 1);
    record.doubled_area = sum(4, 1);
    let found = covered(&[region(&faces)], &[record], &[]).unwrap();
    assert_eq!((found.matched, found.empty, found.items.len()), (1, 1, 1));
}

fn table(nodes: &[((i64, i64), Option<&str>)]) -> StationTable {
    StationTable {
        scale: 1,
        gram: [rat(1, 1), rat(0, 1), rat(1, 1)],
        runs: vec![],
        edges: vec![],
        corners: vec![],
        node_vertex_ids: nodes.iter().map(|(node, name)| ((Arc::from("region"), *node), name.map(Arc::from))).collect(),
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
    }
}

fn binding(projection: Rat) -> ChordBinding {
    ChordBinding {
        refinement_power: 0,
        chains: vec![ChordChain {
            chain_id: Arc::from("chain"),
            refined_span: 4,
            base_start: (0, 0),
            direction: (1, 0),
            assignments: vec![ChordAssignment { ordinal: 0, vertex_id: Arc::from("v"), projection, selected: 1, node: (1, 0) }],
        }],
    }
}

fn items() -> Vec<CoveredItem> {
    [(0, 1), (1, 2)]
        .iter()
        .map(|(x0, x1)| CoveredItem {
            region: 0,
            face: crate::covered::CoveredFace {
                owner: vec![*x0, 0, *x1, 0],
                spec_id: "spec".into(),
                instance_id: None,
                points: rectangle(*x0, *x1),
                doubled_area: sum(2, 1),
                chain_id: None,
                merged_owners: vec![],
                parts: vec![],
            },
            line: Line { a: rat(0, 1), b: rat(1, 1), c: rat(0, 1), q: rat(1, 1) },
        })
        .collect()
}

#[test]
fn a_chain_vertex_moves_to_its_station_in_every_face_and_the_area_balances() {
    let mut found = items();
    let mut products = ProductMemo::new();
    let stations = station_chord_vertices(Some(&binding(rat(3, 2))), &table(&[((1, 0), Some("v"))]), &["region"], &mut found, &mut products).unwrap();
    assert_eq!((stations.total, stations.placed, stations.at_node, stations.not_in_coverage, stations.faces), (1, 1, 0, 0, 2));
    assert_eq!(stations.largest_slide, rat(1, 2));
    assert_eq!(found[0].face.points[1], (sum(3, 2), sum(0, 1)));
    assert_eq!(found[0].face.doubled_area, sum(5, 2));
    assert_eq!(found[1].face.doubled_area, sum(3, 2));
    assert_eq!(stations.names, vec![(0, (sum(3, 2), sum(0, 1)), Arc::from("v"))]);
    assert_eq!(stations.counters()[1], ("MATERIALIZE_CHORD_STATIONS_PLACED".to_owned(), 1));
}

#[test]
fn a_station_out_of_order_keeps_its_chain_on_the_nodes_and_no_binding_is_a_zero_measure() {
    let mut found = items();
    let mut products = ProductMemo::new();
    let stations = station_chord_vertices(Some(&binding(rat(5, 1))), &table(&[]), &["region"], &mut found, &mut products).unwrap();
    assert_eq!(stations.skipped, vec![(Arc::from("chain"), REASON_NOT_MONOTONE, 1)]);
    assert_eq!((stations.placed, stations.faces), (0, 0));
    assert_eq!(found[0].face.points[1], point(1, 0));
    let stations = station_chord_vertices(None, &table(&[]), &["region"], &mut found, &mut products).unwrap();
    assert!(stations.counters().iter().all(|(_, value)| *value == 0));
}

#[test]
fn a_station_that_moves_area_out_of_its_region_declines_by_name() {
    let mut found = items();
    found.truncate(1);
    let mut products = ProductMemo::new();
    let Err(Decline::Unsupported(text)) = station_chord_vertices(Some(&binding(rat(3, 2))), &table(&[]), &["region"], &mut found, &mut products) else {
        panic!("an open drift answered")
    };
    assert!(text.contains("region:CHORD_STATION_AREA_DOES_NOT_CLOSE"), "{text}");
}

#[test]
fn the_notes_of_the_chord_law_read_as_the_reference_writes_them() {
    use crate::covered::format_g6;
    for (value, text) in [
        (0.5, "0.5"),
        (1.0, "1"),
        (2.0 / 3.0, "0.666667"),
        (1234567.0, "1.23457e+06"),
        (999999.5, "1e+06"),
        (100000.0, "100000"),
        (0.0001234567, "0.000123457"),
        (0.00001234567, "1.23457e-05"),
        (0.0, "0"),
    ] {
        assert_eq!(format_g6(value), text, "{value}");
    }
    let mut found = items();
    let mut products = ProductMemo::new();
    let stations = station_chord_vertices(Some(&binding(rat(3, 2))), &table(&[((1, 0), Some("v"))]), &["region"], &mut found, &mut products).unwrap();
    assert_eq!(
        stations.placed_note(),
        "1 of 1 chain-internal source vertices stationed on their chord at the exact Gram projection (law SOURCE_VERTEX_STATIONED_ON_CHORD_V1); \
         2 faces restationed; largest slide 0.5 chord steps"
    );
    let skipped = station_chord_vertices(Some(&binding(rat(5, 1))), &table(&[]), &["region"], &mut found, &mut products).unwrap();
    assert_eq!(skipped.skipped_note(), "1 straight chains keep their internal vertices on lattice nodes: chain:NOT_MONOTONE(1)");
}