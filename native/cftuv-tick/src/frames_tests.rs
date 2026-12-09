//! The frames of the tick (MATERIALIZE_PREFIX_TICK_V1) on a synthetic table: a strip and its merged owners on one run, a flow's claim and frame, a
//! fan's corner and its constant station, the named declines, the layout's numbers and the mesh's input.

use std::collections::HashSet;
use std::sync::Arc;

use cftuv_canon::budget::WorkBudget;
use cftuv_canon::CanonMemory;
use cftuv_core::exact::ExactCtx;
use cftuv_core::num::IBig;
use cftuv_core::products::ProductMemo;
use cftuv_core::rat::Rat;
use cftuv_core::sqrt_sum::{SignCounts, SqrtSum};
use cftuv_prepared::*;

use crate::covered::{CoveredFace, CoveredItem};
use crate::frames::{claim_key_of, mesh_faces, mesh_runs, mesh_table, resolve_frames, FrameFace, Layout, TableIndex, STATION_MODEL_FAN, STATION_MODEL_STRIP};
use crate::Decline;

fn rat(value: i64) -> Rat {
    Rat::from_int(IBig::from(value))
}

fn sum(value: i64) -> SqrtSum {
    SqrtSum::rational(&rat(value))
}

fn run(id: &str, origin: (i64, i64)) -> StationRun {
    StationRun {
        run_id: Arc::from(id),
        chain_id: Arc::from("chain"),
        chain_use_id: Arc::from("use"),
        run_index: 0,
        origin,
        direction: (1, 0),
        s_origin: sum(10),
        inverse_length: sum(1),
        covector: (rat(1), rat(0)),
        physical_edge_ids: vec![],
        lineage_ids: vec![Arc::from("lineage")],
    }
}

fn edge(key: [i64; 4], run_id: &str, physical: &str) -> StationEdge {
    StationEdge {
        region_id: Arc::from("region"),
        key,
        run_id: Arc::from(run_id),
        chain_id: Arc::from("chain"),
        chain_use_id: Arc::from("use"),
        physical_edge_id: Arc::from(physical),
        start: (key[0], key[1]),
        end: (key[2], key[3]),
        start_vertex_id: None,
        end_vertex_id: None,
        along_chain_use: true,
    }
}

fn table() -> StationTable {
    StationTable {
        scale: 1,
        gram: [rat(1), rat(0), rat(1)],
        runs: vec![run("run-a", (0, 0)), run("run-b", (0, 0))],
        edges: vec![edge([0, 0, 2, 0], "run-a", "e1"), edge([2, 0, 4, 0], "run-a", "e2"), edge([4, 0, 4, 2], "run-b", "e3")],
        corners: vec![(
            (Arc::from("region"), (4, 0)),
            vec![StationCorner { region_id: Arc::from("region"), node: (4, 0), vertex_id: Some(Arc::from("v4")), incoming: [2, 0, 4, 0], outgoing: [4, 0, 4, 2] }],
        )],
        node_vertex_ids: vec![((Arc::from("region"), (4, 0)), Some(Arc::from("v4"))), ((Arc::from("region"), (0, 0)), None)],
        unnamed_chain_ids: vec![],
        restart_chain_ids: vec![],
        counters: vec![],
        skips: vec![],
        flow_of_run: vec![(Arc::from("run-b"), Arc::from("flow:use"))],
        joins: vec![((Arc::from("run-a"), Arc::from("run-b")), sum(3))],
        frame_of_run: vec![(Arc::from("run-a"), Arc::from("frame-a"))],
        cuts: vec![],
        same_chain_joins: vec![],
        plan_joins: vec![],
        fold_miters: vec![],
        density_zero_miters: vec![],
    }
}

fn face(owner: Vec<i64>, merged: Vec<Vec<i64>>, spec: &str) -> CoveredItem {
    CoveredItem {
        region: 0,
        face: CoveredFace {
            owner,
            spec_id: spec.to_owned(),
            instance_id: None,
            points: vec![(sum(0), sum(0)), (sum(1), sum(0)), (sum(1), sum(1))],
            doubled_area: sum(1),
            chain_id: Some(Arc::from("chain")),
            merged_owners: merged,
            parts: vec![],
        },
        line: Line { a: rat(0), b: rat(1), c: rat(0), q: rat(1) },
    }
}

fn frames(items: &[CoveredItem], keys: HashSet<EdgeKey>) -> Result<Vec<FrameFace>, Decline> {
    let table = table();
    let index = TableIndex::new(&table);
    let runs = mesh_runs(&table);
    let mut memory = CanonMemory::new();
    let mut budget = WorkBudget::unlimited();
    let mut counts = SignCounts::default();
    let mut products = ProductMemo::new();
    let mut ctx = ExactCtx { memory: &mut memory, budget: &mut budget, counts: &mut counts, products: &mut products };
    resolve_frames(&mut ctx, &index, &runs, &["region"], items, &[keys])
}

#[test]
fn a_strip_with_its_merged_owners_on_one_run_takes_that_run_and_a_flow_takes_its_name() {
    let items = [face(vec![0, 0, 2, 0], vec![vec![2, 0, 4, 0]], "spec"), face(vec![4, 2, 4, 0], vec![], "spec")];
    let found = frames(&items, HashSet::new()).unwrap();
    assert_eq!((found[0].claim_key.as_str(), found[0].frame_key.as_str(), found[0].station_model), ("spec:spec", "run-a", STATION_MODEL_STRIP));
    assert_eq!(found[0].physical_edge_ids.iter().map(|name| &**name).collect::<Vec<_>>(), ["e1", "e2"]);
    // the flow's name is the claim and the frame of a run without its own frame
    assert_eq!((found[1].claim_key.as_str(), found[1].frame_key.as_str(), found[1].instance_claim.as_str()), ("flow:use", "flow:use", "spec:spec"));
    assert_eq!(found[1].flow_key.as_deref(), Some("flow:use"));
    let layout = Layout::new(&found);
    assert_eq!((layout.region_of(&found[0]), layout.region_of(&found[1]), layout.claim["flow:use"]), (1, 0, 0));
    let runs = mesh_runs(&table());
    let faces = mesh_faces(&items, &found, &layout, &runs);
    assert_eq!((faces[0].region, faces[0].in_flow, faces[1].in_flow, faces[0].run.id.as_str()), (1, false, true, "run-a"));
    assert_eq!(faces[0].apex, Some((IBig::from(0), IBig::from(0))));
    let native = mesh_table(&table());
    assert_eq!(native.node_vertex_ids["region"].len(), 1);
    assert_eq!(native.join_station("run-b", "run-a"), Some(&sum(3)));
}

#[test]
fn a_fan_takes_the_constant_station_of_its_named_corner() {
    let items = [face(vec![4, 0], vec![], "spec")];
    let keys: HashSet<EdgeKey> = [vec![4, 0, 2, 0]].into_iter().collect();
    let found = frames(&items, keys).unwrap();
    assert_eq!((found[0].frame_key.as_str(), found[0].station_model), ("fan:v4:run-a", STATION_MODEL_FAN));
    // `s_origin + <(4, 0) - (0, 0), (1, 0)> * 1`
    assert_eq!(found[0].fan_station, Some(sum(14)));
    assert_eq!(found[0].physical_edge_ids.iter().map(|name| &**name).collect::<Vec<_>>(), ["e2", "e3"]);
}

#[test]
fn an_unnamed_owner_and_a_merge_across_runs_decline_by_the_reference_names() {
    let Err(Decline::Unsupported(text)) = frames(&[face(vec![0, 0, 9, 0], vec![], "spec")], HashSet::new()) else { panic!("an unnamed strip answered") };
    assert!(text.contains("STATION_CHAIN_UNNAMED"), "{text}");
    let Err(Decline::Unsupported(text)) = frames(&[face(vec![0, 0, 2, 0], vec![vec![4, 0, 4, 2]], "spec")], HashSet::new()) else { panic!("an ambiguous frame answered") };
    assert!(text.contains("STATION_FRAME_IS_AMBIGUOUS"), "{text}");
    let Err(Decline::Unsupported(text)) = frames(&[face(vec![4, 0], vec![], "spec")], HashSet::new()) else { panic!("a fan off its source answered") };
    assert!(text.contains("STATION_CHAIN_UNNAMED: fan owner"), "{text}");
    let mut unnamed = face(vec![0, 0, 2, 0], vec![], "");
    unnamed.face.chain_id = None;
    assert_eq!(claim_key_of(&unnamed.face), None);
    let Err(Decline::Unsupported(text)) = frames(&[unnamed], HashSet::new()) else { panic!("a face without a claim answered") };
    assert!(text.contains("no instance, spec or chain"), "{text}");
}

#[test]
fn the_frame_rows_of_the_records_carry_the_claim_lineage_and_the_source_faces_of_their_edges() {
    let items = [face(vec![0, 0, 2, 0], vec![vec![2, 0, 4, 0]], "spec"), face(vec![4, 2, 4, 0], vec![], "spec")];
    let found = frames(&items, HashSet::new()).unwrap();
    let layout = Layout::new(&found);
    let faces = vec![SourceFace { face_id: "f2".into(), patch_id: "p".into(), vertex_cycle: vec![], edge_cycle: vec!["e1".into(), "e3".into()] }, SourceFace {
        face_id: "f1".into(),
        patch_id: "p".into(),
        vertex_cycle: vec![],
        edge_cycle: vec!["e1".into()],
    }];
    let edges = crate::frames::edge_faces(&faces);
    assert_eq!(edges["e1"], ["f1", "f2"]);
    let rows = crate::frames::assemble_frames(&found, &layout, &table(), &edges);
    assert_eq!((rows[0].region, rows[0].claim), (1, 1));
    assert_eq!(rows[0].sets[0].iter().map(String::as_str).collect::<Vec<_>>(), ["f1", "f2"]);
    assert_eq!(rows[0].sets[3].iter().map(String::as_str).collect::<Vec<_>>(), ["claim:spec:spec", "lineage"]);
    // a flow names its own claim and the instance it replaced
    assert_eq!(rows[1].sets[3].iter().map(String::as_str).collect::<Vec<_>>(), ["claim:flow:use", "claim:spec:spec", "lineage"]);
    assert_eq!(rows[1].sets[0].iter().map(String::as_str).collect::<Vec<_>>(), ["f2"]);
}