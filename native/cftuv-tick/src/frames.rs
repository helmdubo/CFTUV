//! The frames of the merged faces and the input of the exact mesh as the tick reads them off the wire (MATERIALIZE_PREFIX_TICK_V1):
//! `frames.resolve_frame` of every item of `covered`, `assemble.Layout` of the frame faces, and what `materialize_w1.rs` reads of the Python objects
//! for `cftuv_mesh::mesh::exact_mesh` (the faces with their runs, the table's node names, joins and frames, the chord names), built from the
//! station table of the wire.
//!
//! A refusal of `resolve_frame` (`STATION_CHAIN_UNNAMED`, `STATION_FRAME_IS_AMBIGUOUS`) is a decline by name: the reference names it with the
//! numbers of the table, the port does not.

use std::collections::{BTreeMap, BTreeSet, HashMap, HashSet};
use std::rc::Rc;

use cftuv_core::exact::ExactCtx;
use cftuv_core::num::IBig;
use cftuv_core::rat::Rat;
use cftuv_core::sqrt_sum::SqrtSum;
use cftuv_mesh::data::{ChordNames, Face, Line, Part, Run, Table};
use cftuv_mesh::stations::station_of;
use cftuv_prepared::{EdgeKey, Name, Node, StationCorner, StationEdge, StationTable};

use crate::covered::{ChordStations, CoveredFace, CoveredItem};
use crate::Decline;

/// The prefix of every decline of this module.
pub const FRAMES_DECLINE: &str = "NOT_PORTED:FRAMES";
/// `StationModelId.SEMANTIC_CHAIN_USE_S`: a strip's station runs along its chain use.
pub const STATION_MODEL_STRIP: &str = "SEMANTIC_CHAIN_USE_S";
/// `StationModelId.CONSTANT_PHYSICAL_ENDPOINT_S`: a fan's station is the constant one of its corner.
pub const STATION_MODEL_FAN: &str = "CONSTANT_PHYSICAL_ENDPOINT_S";

fn declined<T>(text: impl std::fmt::Display) -> Result<T, Decline> {
    Err(Decline::Unsupported(format!("{FRAMES_DECLINE}: {text}")))
}

/// `FrameFaceV1` of the tick, by the index of its item.
#[derive(Debug, Clone, PartialEq)]
pub struct FrameFace {
    pub claim_key: String,
    pub frame_key: String,
    pub station_model: &'static str,
    /// The index of the run in the wire's `table.runs`.
    pub run: usize,
    pub fan_station: Option<SqrtSum>,
    pub physical_edge_ids: BTreeSet<Name>,
    pub chain_use_ids: BTreeSet<Name>,
    pub chain_ids: BTreeSet<Name>,
    pub flow_key: Option<Name>,
    pub instance_claim: String,
}

impl FrameFace {
    pub fn is_fan(&self) -> bool {
        self.fan_station.is_some()
    }
}

/// `claim_key_of(face)`: the instance, else the spec, else the source chain; `None` when none names it.
pub fn claim_key_of(face: &CoveredFace) -> Option<String> {
    if let Some(instance) = face.instance_id.as_ref().filter(|instance| !instance.is_empty()) {
        return Some(instance.clone());
    }
    if !face.spec_id.is_empty() {
        return Some(format!("spec:{}", face.spec_id));
    }
    face.chain_id.as_ref().filter(|chain| !chain.is_empty()).map(|chain| format!("chain:{chain}"))
}

/// The station table of the wire by its dictionary keys.
pub struct TableIndex<'t> {
    pub table: &'t StationTable,
    edges: HashMap<(&'t str, [i64; 4]), &'t StationEdge>,
    runs: HashMap<&'t str, usize>,
    corners: HashMap<(&'t str, Node), &'t [StationCorner]>,
    flow_of_run: HashMap<&'t str, &'t Name>,
    frame_of_run: HashMap<&'t str, &'t Name>,
}

impl<'t> TableIndex<'t> {
    pub fn new(table: &'t StationTable) -> TableIndex<'t> {
        TableIndex {
            table,
            edges: table.edges.iter().map(|edge| ((&*edge.region_id, edge.key), edge)).collect(),
            runs: table.runs.iter().enumerate().map(|(index, run)| (&*run.run_id, index)).collect(),
            corners: table.corners.iter().map(|((region, node), corners)| ((&**region, *node), corners.as_slice())).collect(),
            flow_of_run: table.flow_of_run.iter().map(|(run, flow)| (&**run, flow)).collect(),
            frame_of_run: table.frame_of_run.iter().map(|(run, frame)| (&**run, frame)).collect(),
        }
    }

    fn edge(&self, region: &str, key: [i64; 4]) -> Option<&'t StationEdge> {
        self.edges.get(&(region, key)).copied()
    }

    /// `table.edge_of_owner(region_id, owner)`: the edge by the owner's key or its reverse, `None` when neither or both.
    fn edge_of_owner(&self, region: &str, owner: &[i64]) -> Option<&'t StationEdge> {
        let key: [i64; 4] = owner.try_into().ok()?;
        let direct = self.edge(region, key);
        let reverse = self.edge(region, [key[2], key[3], key[0], key[1]]);
        match (direct, reverse) {
            (Some(_), Some(_)) => None,
            (Some(edge), None) | (None, Some(edge)) => Some(edge),
            (None, None) => None,
        }
    }

    fn run(&self, run_id: &str) -> Result<usize, Decline> {
        match self.runs.get(run_id) {
            Some(index) => Ok(*index),
            None => declined(format!("an edge names the run {run_id:.80} the table does not hold (the reference raises KeyError)")),
        }
    }
}

/// The runs of the table in the mesh's form (`run_of` of `materialize_w1.rs`): one per run of the wire, by index.
pub fn mesh_runs(table: &StationTable) -> Vec<Rc<Run>> {
    let lattice = |value: i64| SqrtSum::rational(&Rat::from_int(IBig::from(value)));
    table
        .runs
        .iter()
        .map(|run| {
            Rc::new(Run {
                id: run.run_id.to_string(),
                origin: (lattice(run.origin.0), lattice(run.origin.1)),
                covector: run.covector.clone(),
                s_origin: run.s_origin.clone(),
                inverse_length: run.inverse_length.clone(),
            })
        })
        .collect()
}

fn names<'e>(edges: impl IntoIterator<Item = &'e StationEdge>, field: impl Fn(&'e StationEdge) -> &'e Name) -> BTreeSet<Name> {
    edges.into_iter().map(|edge| field(edge).clone()).collect()
}

/// `_strip_frame` and the strip branch of `resolve_frame`.
fn strip_frame(index: &TableIndex<'_>, region: &str, face: &CoveredFace, claim: String) -> Result<FrameFace, Decline> {
    let mut edges = Vec::with_capacity(1 + face.merged_owners.len());
    for owner in std::iter::once(&face.owner).chain(&face.merged_owners) {
        match index.edge_of_owner(region, owner) {
            Some(edge) => edges.push(edge),
            None => return declined(format!("STATION_CHAIN_UNNAMED: owner {:?}: no chain-use edge in the domain loops", face.owner)),
        }
    }
    let runs: BTreeSet<&str> = edges.iter().map(|edge| &*edge.run_id).collect();
    if runs.len() != 1 {
        return declined(format!("STATION_FRAME_IS_AMBIGUOUS: owner {:?}: merged owners span stations {runs:?}", face.owner));
    }
    let run_id = &*edges[0].run_id;
    let run = index.run(run_id)?;
    let flow = index.flow_of_run.get(run_id).copied();
    let (claim_key, frame_key) = match flow {
        None => (claim.clone(), run_id.to_owned()),
        Some(flow) => (flow.to_string(), index.frame_of_run.get(run_id).copied().unwrap_or(flow).to_string()),
    };
    Ok(FrameFace {
        claim_key,
        frame_key,
        station_model: STATION_MODEL_STRIP,
        run,
        fan_station: None,
        physical_edge_ids: names(edges.iter().copied(), |edge| &edge.physical_edge_id),
        chain_use_ids: names(edges.iter().copied(), |edge| &edge.chain_use_id),
        chain_ids: names(edges.iter().copied(), |edge| &edge.chain_id),
        flow_key: flow.cloned(),
        instance_claim: claim,
    })
}

fn is_source(source_keys: &HashSet<EdgeKey>, key: &[i64; 4]) -> bool {
    source_keys.contains(key.as_slice()) || source_keys.contains([key[2], key[3], key[0], key[1]].as_slice())
}

/// `_fan_frame` and the fan branch of `resolve_frame`.
#[allow(clippy::too_many_arguments)]
fn fan_frame(
    ctx: &mut ExactCtx<'_>,
    index: &TableIndex<'_>,
    runs: &[Rc<Run>],
    region: &str,
    face: &CoveredFace,
    source_keys: &HashSet<EdgeKey>,
    claim: String,
) -> Result<FrameFace, Decline> {
    let (Some(x), Some(y)) = (face.owner.first(), face.owner.get(1)) else {
        return declined(format!("a fan owner {:?} without a node (the reference raises on it)", face.owner));
    };
    let mut found = None;
    'corners: for corner in index.corners.get(&(region, (*x, *y))).copied().unwrap_or(&[]) {
        for key in [&corner.incoming, &corner.outgoing] {
            if let Some(edge) = index.edge(region, *key).filter(|_| is_source(source_keys, key)) {
                // `break` of the reference leaves the two keys of this corner, not the corners
                if corner.vertex_id.is_none() {
                    break;
                }
                found = Some((edge, corner));
                break 'corners;
            }
        }
    }
    let Some((edge, corner)) = found else {
        return declined(format!("STATION_CHAIN_UNNAMED: fan owner {:?}: its corner has no named source edge", face.owner));
    };
    let run = index.run(&edge.run_id)?;
    let incident: Vec<&StationEdge> = [corner.incoming, corner.outgoing].iter().filter_map(|key| index.edge(region, *key)).collect();
    let node = (SqrtSum::rational(&Rat::from_int(IBig::from(corner.node.0))), SqrtSum::rational(&Rat::from_int(IBig::from(corner.node.1))));
    let station = station_of(ctx, &runs[run], &node);
    let vertex = corner.vertex_id.as_deref().unwrap_or_default();
    Ok(FrameFace {
        claim_key: claim.clone(),
        frame_key: format!("fan:{vertex}:{}", edge.run_id),
        station_model: STATION_MODEL_FAN,
        run,
        fan_station: Some(station),
        physical_edge_ids: names(incident.iter().copied(), |edge| &edge.physical_edge_id),
        chain_use_ids: names(incident.iter().copied(), |edge| &edge.chain_use_id),
        chain_ids: names(incident.iter().copied(), |edge| &edge.chain_id),
        flow_key: None,
        instance_claim: claim,
    })
}

/// `[resolve_frame(table, region_id, face, line, source_keys) for region_id, face, line, source_keys in items]`. `region_ids[i]` is the id of wire
/// region `i`, `source_keys[i]` its source keys, `runs` the table's runs in the mesh's form ([`mesh_runs`]).
pub fn resolve_frames(
    ctx: &mut ExactCtx<'_>,
    index: &TableIndex<'_>,
    runs: &[Rc<Run>],
    region_ids: &[&str],
    items: &[CoveredItem],
    source_keys: &[HashSet<EdgeKey>],
) -> Result<Vec<FrameFace>, Decline> {
    let mut frames = Vec::with_capacity(items.len());
    for item in items {
        let region = region_ids[item.region];
        let Some(claim) = claim_key_of(&item.face) else {
            return declined(format!("STATION_CHAIN_UNNAMED: owner {:?}: no instance, spec or chain names its claim", item.face.owner));
        };
        frames.push(if item.face.owner.len() == 4 {
            strip_frame(index, region, &item.face, claim)?
        } else {
            fan_frame(ctx, index, runs, region, &item.face, &source_keys[item.region], claim)?
        });
    }
    Ok(frames)
}

/// `Layout(frame_faces)`: the claims and the `(claim, frame)` regions, sorted, numbered.
#[derive(Debug, Default)]
pub struct Layout {
    pub claim: BTreeMap<String, u32>,
    pub region: BTreeMap<(String, String), u32>,
}

impl Layout {
    pub fn new(frames: &[FrameFace]) -> Layout {
        let claims: BTreeSet<&String> = frames.iter().map(|frame| &frame.claim_key).collect();
        let regions: BTreeSet<(&String, &String)> = frames.iter().map(|frame| (&frame.claim_key, &frame.frame_key)).collect();
        Layout {
            claim: claims.into_iter().enumerate().map(|(index, name)| (name.clone(), index as u32)).collect(),
            region: regions.into_iter().enumerate().map(|(index, (claim, frame))| ((claim.clone(), frame.clone()), index as u32)).collect(),
        }
    }

    /// `layout.region_of(frame_face)`.
    pub fn region_of(&self, frame: &FrameFace) -> u32 {
        self.region[&(frame.claim_key.clone(), frame.frame_key.clone())]
    }
}

pub(crate) fn mesh_line(line: &cftuv_prepared::Line) -> Line {
    Line { a: line.a.clone(), b: line.b.clone(), c: SqrtSum::rational(&line.c), q: line.q.clone() }
}

/// The faces of `exact_mesh` (`face_of` of `materialize_w1.rs`): every item with its frame, its layout region and its run.
pub fn mesh_faces(items: &[CoveredItem], frames: &[FrameFace], layout: &Layout, runs: &[Rc<Run>]) -> Vec<Face> {
    items
        .iter()
        .zip(frames)
        .map(|(item, frame)| {
            let face = &item.face;
            Face {
                region: layout.region_of(frame),
                points: face.points.clone(),
                area: face.doubled_area.clone(),
                apex: (face.owner.len() >= 2).then(|| (IBig::from(face.owner[0]), IBig::from(face.owner[1]))),
                parts: if face.parts.len() >= 2 {
                    face.parts.iter().map(|part| Part { points: part.points.clone(), area: part.doubled_area.clone() }).collect()
                } else {
                    Vec::new()
                },
                line: mesh_line(&item.line),
                run: runs[frame.run].clone(),
                fan_station: frame.fan_station.clone(),
                in_flow: frame.flow_key.is_some(),
            }
        })
        .collect()
}

/// `table_of` of `materialize_w1.rs` on the wire's table: the node names (a node without a name is no entry: `get` answers `None` for both), the
/// joins and the frames of the runs.
pub fn mesh_table(table: &StationTable) -> Table {
    let mut native = Table::default();
    for ((region, node), vertex_id) in &table.node_vertex_ids {
        if let Some(vertex_id) = vertex_id {
            native.node_vertex_ids.entry(region.to_string()).or_default().insert((IBig::from(node.0), IBig::from(node.1)), vertex_id.to_string());
        }
    }
    for ((run_a, run_b), station) in &table.joins {
        native.joins.insert((run_a.to_string(), run_b.to_string()), station.clone());
    }
    for (run, frame) in &table.frame_of_run {
        native.frame_of_run.insert(run.to_string(), frame.to_string());
    }
    native
}

/// `chords.names` as `exact_mesh` reads them.
pub fn chord_names(chords: &ChordStations, region_ids: &[&str]) -> ChordNames {
    ChordNames { entries: chords.names.iter().map(|(region, point, vertex)| (region_ids[*region].to_owned(), point.clone(), vertex.to_string())).collect() }
}

/// `_edge_faces(context)`: the source faces that hold every physical edge, sorted, from the snapshot's faces (their edge cycles).
pub fn edge_faces<'f>(faces: impl IntoIterator<Item = &'f cftuv_prepared::SourceFace>) -> HashMap<&'f str, Vec<&'f str>> {
    let mut found: HashMap<&str, Vec<&str>> = HashMap::new();
    for face in faces {
        for edge in &face.edge_cycle {
            found.entry(edge.as_str()).or_default().push(face.face_id.as_str());
        }
    }
    for names in found.values_mut() {
        names.sort_unstable();
    }
    found
}

/// The frame rows of `assemble_batch` (`materialize_hot_op.py`: region, claim, the run's lineage and `_claim_lineage`, the physical edges, the chain
/// uses, the run's lineage) with the source faces of the physical edges (`_provenance`).
pub fn assemble_frames(frames: &[FrameFace], layout: &Layout, table: &StationTable, edges: &HashMap<&str, Vec<&str>>) -> Vec<crate::assemble::Frame> {
    frames
        .iter()
        .map(|frame| {
            let run_lineage: BTreeSet<String> = table.runs[frame.run].lineage_ids.iter().map(|name| name.to_string()).collect();
            let mut lineage = run_lineage.clone();
            lineage.insert(format!("claim:{}", frame.claim_key));
            if frame.instance_claim != frame.claim_key {
                lineage.insert(format!("claim:{}", frame.instance_claim));
            }
            let source_faces: BTreeSet<String> =
                frame.physical_edge_ids.iter().flat_map(|edge| edges.get(&**edge).into_iter().flatten()).map(|name| (*name).to_owned()).collect();
            crate::assemble::Frame {
                region: layout.region_of(frame),
                claim: layout.claim[&frame.claim_key],
                sets: [
                    source_faces,
                    frame.physical_edge_ids.iter().map(|name| name.to_string()).collect(),
                    frame.chain_use_ids.iter().map(|name| name.to_string()).collect(),
                    lineage,
                ],
                run_lineage,
            }
        })
        .collect()
}