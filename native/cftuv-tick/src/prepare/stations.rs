//! Chain stations on the exact lattice of the original bridge, before wall and hole retries.
use std::collections::{BTreeMap, BTreeSet, HashMap, HashSet};

use cftuv_core::rat::Rat;
use cftuv_domain_topology::OrientedLoop;
use cftuv_mesh::flows::FlowEdge;
use cftuv_prepared::{Name, Node, SnapshotFacts, StationCorner, StationTable, Stations};

use super::{flows, joins, Relations};
use crate::Decline;

const SKIPS: [&str; 14] = [
    "DOMAIN_MISSING",
    "REGION_LOOPS_UNREADABLE",
    "REGION_LATTICE_IMAGE_FAILED",
    "REGION_NODE_COUNT_MISMATCH",
    "LOOP_SEGMENT_COUNT_MISMATCH",
    "EDGE_PROVENANCE_AMBIGUOUS",
    "CHAIN_USE_NOT_IN_SNAPSHOT",
    "USE_EDGE_VERTEX_UNNAMED",
    "USE_EDGE_PAIR_UNRESOLVED",
    "JOIN_CORNER_NOT_ADJACENT",
    "JOIN_USE_NOT_IN_DOMAIN_LOOPS",
    "JOIN_CYCLE_OF_ONE_USE",
    "JOIN_BEND_BEYOND_QUARTER_TURN",
    "JOIN_WITHDRAWN_AT_STATION_CONFLICT",
];

pub(super) fn skip(table: &mut StationTable, at: &str, reason: &str) {
    table.skips.push((at.into(), reason.into()));
}

#[derive(Default)]
pub(super) struct Counters {
    pub flows: usize,
    pub outside: usize,
    pub sharp: usize,
    pub unproven: usize,
}

impl Counters {
    fn finish(&self, table: &mut StationTable) {
        let mut count = |name: &str, value: usize| table.counters.push((name.into(), value as i64));
        count("STATION_RUNS", table.runs.len());
        count("STATION_EDGES", table.edges.len());
        count("STATION_UNNAMED_CHAINS", table.unnamed_chain_ids.len());
        count("STATION_RESTART_CHAINS", table.restart_chain_ids.len());
        count("STATION_SKIPS", table.skips.len());
        for reason in SKIPS {
            count(
                &format!("STATION_SKIP_{reason}"),
                table.skips.iter().filter(|(_, value)| &**value == reason).count(),
            );
        }
        count("STATION_FLOWS", self.flows);
        count("STATION_JOIN_CORNERS", table.joins.len());
        count("STATION_FLOW_CYCLES_OPENED", table.cuts.len());
        count("STATION_JOIN_CORNERS_OUT_OF_DOMAIN", self.outside);
        count("STATION_SAME_PCHAIN_JOINS", table.same_chain_joins.len());
        count("STATION_FOLD_MITER_CORNERS", table.fold_miters.len());
        for (key, value) in [
            ("STATION_DENSITY_ZERO_MITER_CORNERS", table.density_zero_miters.len()),
            ("STATION_DENSITY_ZERO_SHARP_BEVELS", self.sharp),
            ("STATION_DENSITY_ZERO_UNPROVEN_BEVELS", self.unproven),
        ] {
            if value > 0 {
                count(key, value);
            }
        }
    }
}

#[derive(Default)]
struct Names(HashSet<Name>);
impl Names {
    fn get(&mut self, name: &str) -> Name {
        if let Some(found) = self.0.get(name) {
            return found.clone();
        }
        let found: Name = name.into();
        self.0.insert(found.clone());
        found
    }
}

pub(super) struct BoundaryUse {
    pub chain: Name,
    pub lineage: Vec<Name>,
    pub edges: Vec<FlowEdge>,
    pub physical_edges: Vec<Name>,
    pub vertices: Option<Vec<String>>,
    pub closed: bool,
    pub owner: Name,
}

pub(super) type Uses = BTreeMap<Name, BoundaryUse>;

fn only(names: &BTreeSet<String>) -> Option<&str> {
    if names.len() == 1 {
        names.first().map(String::as_str)
    } else {
        None
    }
}

fn source_vertex(name: &str) -> String {
    name.strip_suffix("|cut:R").unwrap_or(name).to_owned()
}

pub(super) fn key(start: Node, end: Node) -> [i64; 4] {
    [start.0, start.1, end.0, end.1]
}

#[derive(Default)]
struct Collector {
    names: Names,
    by_use: Uses,
    node_index: HashMap<Node, usize>,
    corner_index: HashMap<Node, usize>,
    span_index: HashMap<[i64; 4], usize>,
    spans: Vec<([i64; 4], Option<Name>)>,
}

impl Collector {
    fn collect(
        &mut self,
        table: &mut StationTable,
        region: &Name,
        index: usize,
        boundary: &OrientedLoop,
        nodes: &[Node],
    ) {
        let size = nodes.len();
        if size != boundary.segments.len() {
            skip(table, &format!("{region}/loop{index}"), "LOOP_SEGMENT_COUNT_MISMATCH");
            return;
        }
        for (i, segment) in boundary.segments.iter().enumerate() {
            let (start, end) = (nodes[i], nodes[(i + 1) % size]);
            let a = self.names.get(&segment.start);
            let b = self.names.get(&segment.end);
            for (node, vertex) in [(start, &a), (end, &b)] {
                let slot = *self.node_index.entry(node).or_insert_with(|| {
                    table
                        .node_vertex_ids
                        .push(((region.clone(), node), Some(vertex.clone())));
                    table.node_vertex_ids.len() - 1
                });
                let current = &mut table.node_vertex_ids[slot].1;
                if current.as_ref() != Some(vertex) {
                    *current = None;
                }
            }
            let slot = *self.corner_index.entry(start).or_insert_with(|| {
                table.corners.push(((region.clone(), start), Vec::new()));
                table.corners.len() - 1
            });
            table.corners[slot].1.push(StationCorner {
                region_id: region.clone(),
                node: start,
                vertex_id: Some(a),
                incoming: key(nodes[(i + size - 1) % size], start),
                outgoing: key(start, end),
            });
            let chain = only(&segment.chains).map(|id| self.names.get(id));
            if let Some(id) = chain.as_ref().filter(|_| start != end) {
                let span = key(start.min(end), start.max(end));
                let slot = *self.span_index.entry(span).or_insert_with(|| {
                    self.spans.push((span, Some(id.clone())));
                    self.spans.len() - 1
                });
                if self.spans[slot].1.as_ref() != Some(id) {
                    self.spans[slot].1 = None;
                }
            }
            let (Some(usage), Some(chain)) = (only(&segment.uses), chain) else {
                if !segment.uses.is_empty() {
                    skip(
                        table,
                        &format!("{region}/loop{index}/edge{i}"),
                        "EDGE_PROVENANCE_AMBIGUOUS",
                    );
                }
                continue;
            };
            let entry = self.by_use.entry(self.names.get(usage)).or_insert_with(|| BoundaryUse {
                chain,
                lineage: segment.lineage.iter().map(|s| self.names.get(s)).collect(),
                edges: Vec::new(),
                physical_edges: Vec::new(),
                vertices: None,
                closed: false,
                owner: "".into(),
            });
            entry.physical_edges.push(self.names.get(&segment.edge));
            entry.edges.push(FlowEdge {
                start: [start.0.into(), start.1.into()],
                end: [end.0.into(), end.1.into()],
                start_name: Some(source_vertex(&segment.start)),
                end_name: Some(source_vertex(&segment.end)),
            });
        }
    }

    fn direct(&mut self, snapshot: &SnapshotFacts) -> Result<(), Decline> {
        for usage in &snapshot.uses {
            let Some(boundary) = self.by_use.get_mut(usage.use_id.as_str()) else {
                continue;
            };
            let at = snapshot
                .chains
                .binary_search_by(|row| row.chain_id.cmp(&usage.chain_id))
                .map_err(|_| Decline::Input(format!("STATIONS_CHAIN: {}", usage.chain_id)))?;
            let chain = &snapshot.chains[at];
            if chain.vertices.is_empty() || chain.chain_id != &*boundary.chain {
                return Err(Decline::Input(format!("STATIONS_PROVENANCE: {}", usage.use_id)));
            }
            let mut vertices = chain.vertices.clone();
            if usage.orientation == "B_START_TO_END" {
                vertices.reverse();
            }
            boundary.vertices = Some(vertices);
            boundary.closed = chain.closed;
            boundary.owner = self.names.get(&usage.owner_patch_id);
        }
        Ok(())
    }
}

fn empty(scale: i64, gram: &[Rat; 4]) -> StationTable {
    StationTable {
        scale,
        gram: [gram[0].clone(), gram[1].clone(), gram[3].clone()],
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
    }
}

pub(super) fn build<'a>(
    snapshot: &SnapshotFacts,
    relations: &Relations,
    gram: &[Rat; 4],
    scale: i64,
    region: &str,
    boundaries: impl Iterator<Item = &'a OrientedLoop>,
    loops: impl Iterator<Item = &'a [Node]>,
) -> Result<Stations, Decline> {
    let mut table = empty(scale, gram);
    let mut collector = Collector::default();
    let region = collector.names.get(region);
    let (mut boundaries, mut loops) = (boundaries, loops);
    let mut index = 0;
    loop {
        match (boundaries.next(), loops.next()) {
            (Some(boundary), Some(nodes)) => collector.collect(&mut table, &region, index, boundary, nodes),
            (None, None) => break,
            _ => return Err(Decline::Input(format!("REGION_NODE_COUNT_MISMATCH: {region}"))),
        }
        index += 1;
    }
    collector.direct(snapshot)?;
    let mut counts = Counters::default();
    let successors = joins::successors(&mut table, &collector.by_use, relations, &mut counts);
    let (memory, price) = flows::build(&mut table, &region, &collector.by_use, successors, &mut counts)?;
    counts.finish(&mut table);
    let spans = collector
        .spans
        .into_iter()
        .filter_map(|(span, chain)| Some((span, chain?)))
        .collect();
    Ok(Stations {
        price,
        nested: vec![],
        table,
        spans: vec![(region, spans)],
        memory,
    })
}
