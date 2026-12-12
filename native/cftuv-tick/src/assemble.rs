//! ASSEMBLE_ROWS_V1 (TICK-1 slice B3e): the records of `assemble.assemble_batch` as native rows, pyo3-free. Every check the records make is taken here,
//! in the order the records make it (the first decline is the one the records always named), and the rows keep what the records are built from:
//! the frame faces, the vertices (key, location, the place of the lifted position, the frame faces that hold it), the UV facts, the faces, the station
//! facts (coordinates as `Decimal` texts) and the chains. Nothing Python is held: the lifted positions, the station models, the material and chains
//! handed over as objects stay with the edge (`cftuv-python/src/assemble_hot.rs`), which builds the Python records from the rows (`project`) and is
//! the only reader of Python here (the lifted positions, read on demand through [`Positions`] in the order the records read them).
//!
//! A decline is `Decline::Input` with the text the records always named: the reference answers on the same input.
//!
//! The numbers: `uv_direct_strip_v1` and `decimal_of` (`cftuv_silhouette::assemble_law`); the chains when no silhouette pass built them: `chains_of`
//! (`cftuv_silhouette::silhouette::chains_of_cycles`).

use std::collections::{BTreeSet, HashMap, HashSet};
use std::sync::Arc;

use cftuv_canon::fxhash::FxBuild;
use cftuv_core::num::IBig;
use cftuv_core::rat::Rat;
use cftuv_core::sqrt_sum::SqrtSum;
use cftuv_silhouette::assemble_law::{decimal_of, decimal_text, uv_coordinate};
use cftuv_silhouette::silhouette::{chains_of_cycles, Chain, SilError, SilInput};

use crate::keys::{Key, KeyTable};
use crate::view::ViewVertex;
use crate::Decline;

/// The record classes in the order the shim hands them over (`materialize_hot_op.ASSEMBLE_CLASSES`); a kind is an index of this table.
pub const CLASS_NAMES: [&str; 22] = [
    "SourceFaceId",
    "PhysicalEdgeId",
    "ChainUseId",
    "LineageId",
    "VertexKey",
    "SemanticLocationId",
    "GeometryFaceId",
    "SemanticRegionId",
    "OwnershipClaimId",
    "GeometryStationFactId",
    "SemanticBoundaryId",
    "SemanticInterfaceId",
    "GeometryProvenanceV1",
    "GeometryVertexV1",
    "GeometryUvFactV1",
    "UvPoint2V1",
    "GeometryStationFactV1",
    "LocalCoordinateV1",
    "GeometryFaceV1",
    "GeometrySemanticRegionV1",
    "GeometryBoundaryChainV1",
    "GeometryInterfaceChainV1",
];

pub const SOURCE_FACE: usize = 0;
pub const PHYSICAL_EDGE: usize = 1;
pub const CHAIN_USE: usize = 2;
pub const LINEAGE: usize = 3;
pub const VERTEX_KEY: usize = 4;
pub const LOCATION: usize = 5;
pub const FACE_ID: usize = 6;
pub const REGION_ID: usize = 7;
pub const CLAIM_ID: usize = 8;
pub const STATION_ID: usize = 9;
pub const BOUNDARY_ID: usize = 10;
pub const INTERFACE_ID: usize = 11;
pub const PROVENANCE: usize = 12;
pub const VERTEX: usize = 13;
pub const UV_FACT: usize = 14;
pub const UV_POINT: usize = 15;
pub const STATION_FACT: usize = 16;
pub const COORDINATE: usize = 17;
pub const FACE: usize = 18;
pub const REGION: usize = 19;
pub const BOUNDARY_CHAIN: usize = 20;
pub const INTERFACE_CHAIN: usize = 21;

fn refuse<T, E: From<Decline>>(text: impl Into<String>) -> Result<T, E> {
    Err(Decline::Input(text.into()).into())
}

/// `str.strip()` of Python empties the text: every character is whitespace in Python's sense (`str.isspace`: Unicode White_Space plus the four
/// separators U+001C..U+001F).
pub fn blank(text: &str) -> bool {
    text.chars().all(|c| c.is_whitespace() || ('\u{1c}'..='\u{1f}').contains(&c))
}

/// The decline of an id the oracle's `__post_init__` refuses (`str.strip` empties its text).
pub fn blank_id<T, E: From<Decline>>(kind: usize) -> Result<T, E> {
    refuse(format!("{} of a blank text (the oracle raises ValueError)", CLASS_NAMES[kind]))
}

/// `location:<key without the trailing copy mark>`.
pub fn located(bytes: &[u8], mark: &[u8]) -> Result<String, Decline> {
    let place = if !mark.is_empty() && bytes.ends_with(mark) { &bytes[..bytes.len() - mark.len()] } else { bytes };
    match std::str::from_utf8(place) {
        Ok(text) => Ok(format!("location:{text}")),
        Err(_) => refuse("a vertex key is not UTF-8 after its copy mark"),
    }
}

/// One frame face as the records read it: its region and claim, its four provenance sets (source faces, physical edges, chain uses, lineage) and the
/// lineage of its run. Its station model is an object of the edge, by the same index.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Frame {
    pub region: u32,
    pub claim: u32,
    pub sets: [BTreeSet<String>; 4],
    pub run_lineage: BTreeSet<String>,
}

/// The union of the provenance sets of the frame faces `members`.
pub fn union(frames: &[Frame], members: &[usize]) -> [BTreeSet<String>; 4] {
    let mut sets: [BTreeSet<String>; 4] = Default::default();
    for &member in members {
        for (into, from) in sets.iter_mut().zip(&frames[member].sets) {
            into.extend(from.iter().cloned());
        }
    }
    sets
}

/// Facts `(s, r)` by `(region, key)`.
pub type FactMap = HashMap<(u32, Key), (SqrtSum, SqrtSum), FxBuild>;

/// The two chain lists of a batch, `(boundary, interface)`.
pub type ChainRows = (Vec<Chain>, Vec<Chain>);

/// The chains of the batch: handed over as objects (they stay with the edge), the rows a silhouette pass made, or `chains_of` of the contours,
/// computed where the oracle computes them (after the station facts).
pub enum Chains<'r, E> {
    Given,
    Rows(Vec<Chain>, Vec<Chain>),
    Compute(Box<dyn FnOnce() -> Result<ChainRows, E> + 'r>),
}

/// The lifted positions in the order of their dict: the key of each, and its three coordinates when the mesh of the view is captured (read in the
/// order the records read them; `exact` when all three are `float`).
pub trait Positions {
    type Error: From<Decline>;
    fn len(&self) -> usize;
    fn is_empty(&self) -> bool {
        self.len() == 0
    }
    fn key(&self, at: usize) -> Key;
    /// `([x, y, z], exact)` of the position at `at`.
    fn read(&mut self, at: usize) -> Result<([f64; 3], bool), Self::Error>;
}

/// What the records are built from: the frame faces, the contours and vertex contours, the faces, the facts in the order of their dict, the UV
/// numerators, the merged faces, the law's numbers.
pub struct Assembly<'r> {
    pub frames: Vec<Frame>,
    pub cycles: &'r [Vec<Key>],
    pub vertex_cycles: Option<&'r [Vec<Key>]>,
    pub polygons: &'r [Vec<Vec<Key>>],
    pub fact_order: &'r [(u32, Key)],
    pub facts: &'r FactMap,
    pub uv: Option<&'r FactMap>,
    pub merged: &'r HashMap<(u32, Vec<Key>), Vec<usize>, FxBuild>,
    pub inverse_alpha: &'r Rat,
    pub scale: &'r IBig,
    pub mark: &'r [u8],
    pub capture_mesh: bool,
}

/// A vertex record: its key, its location text, the place of its lifted position (in the order of the positions), its coordinates when the mesh read
/// them as three `float`s, and the frame faces whose contours hold it (sorted).
#[derive(Clone, Debug, PartialEq)]
pub struct VertexRow {
    pub key: Key,
    pub location: String,
    pub position: usize,
    pub xyz: Option<[f64; 3]>,
    pub members: Vec<usize>,
}

/// A UV fact: the key of the face vertex that made it (the slot's) and its two coordinates.
#[derive(Clone, Debug, PartialEq)]
pub struct UvRow {
    pub key: Key,
    pub uv: [f64; 2],
}

/// A face record: its frame face, its ring, the UV fact of each corner (an index of [`BatchRows::uvs`]) and the frame faces merged into it (`None`:
/// its frame face's provenance).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct FaceRow {
    pub frame: usize,
    pub ring: Vec<Key>,
    pub uvs: Vec<usize>,
    pub merged: Option<Vec<usize>>,
}

/// A station fact: its region, its key, the last frame face of the region (claim, station model, run lineage) and its two coordinates as `Decimal`
/// texts.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct StationRow {
    pub region: u32,
    pub key: Key,
    pub last: usize,
    pub coordinates: [String; 2],
}

/// The chains of a batch: the objects handed over (kept by the edge), or `(id, path)` rows.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum ChainRecords {
    Given,
    Rows(Vec<Chain>, Vec<Chain>),
}

/// The mesh of the view, captured while the rows are made: the vertices sorted by key, the faces as vertex numbers, the flat UV of every corner and
/// the claim of every face.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Mesh {
    pub vertices: Vec<ViewVertex>,
    pub faces: Vec<Vec<u32>>,
    pub uvs: Vec<f64>,
    pub owners: Vec<i64>,
}

/// BATCH_HANDLE_NATIVE_V1: the records of a batch as native rows, every decline of the records already taken ([`collect`]).
#[derive(Clone, Debug, PartialEq)]
pub struct BatchRows {
    texts: Vec<Arc<str>>,
    pub frames: Vec<Frame>,
    regions: Vec<(u32, Vec<usize>)>,
    region_last: HashMap<u32, usize, FxBuild>,
    pub vertices: Vec<VertexRow>,
    pub uvs: Vec<UvRow>,
    pub faces: Vec<FaceRow>,
    pub stations: Vec<StationRow>,
    pub chains: ChainRecords,
}

fn text_at(texts: &[Arc<str>], key: Key) -> Result<&str, Decline> {
    match texts.get(key as usize) {
        Some(found) => Ok(found),
        None => refuse("a vertex key is not UTF-8"),
    }
}

impl BatchRows {
    pub(crate) fn index_bytes(&self) -> usize {
        let shared: usize = self.texts.iter().map(|text| text.len() + 2 * std::mem::size_of::<usize>()).sum();
        shared + self.texts.capacity() * std::mem::size_of::<Arc<str>>()
            + self.regions.capacity() * std::mem::size_of::<(u32, Vec<usize>)>()
            + self.regions.iter().map(|(_, ids)| ids.capacity() * std::mem::size_of::<usize>()).sum::<usize>()
            + self.region_last.capacity() * 2 * std::mem::size_of::<(u32, usize)>()
    }

    /// The text of a key of the rows (every key of a row was read when the rows were made).
    pub fn text(&self, key: Key) -> Result<&str, Decline> {
        text_at(&self.texts, key)
    }

    /// The semantic regions in the order of the records: the region number and its frame faces.
    pub fn regions(&self) -> &[(u32, Vec<usize>)] {
        &self.regions
    }

    /// The last frame face of `region` (its claim names the region's claim).
    pub fn region_last(&self, region: u32) -> Option<usize> {
        self.region_last.get(&region).copied()
    }

    /// `region:N` and `claim:N` of every semantic region, in the order of the records.
    pub fn region_rows(&self) -> Vec<(u32, u32)> {
        self.regions.iter().map(|(region, _)| (*region, self.frames[self.region_last[region]].claim)).collect()
    }

    /// The vertex keys, sorted as `sorted(..., key=vert_key.value)` sorts them (code point order is UTF-8 byte order).
    pub fn sorted_keys(&self) -> Result<Vec<&str>, Decline> {
        let mut keys = Vec::with_capacity(self.vertices.len());
        for vertex in &self.vertices {
            keys.push(self.text(vertex.key)?);
        }
        keys.sort_unstable();
        Ok(keys)
    }

    /// How many records the frozenset of the chains of a kind holds: a record equal to one before it is the same element (the keys of a call are
    /// interned, so equal paths are equal key numbers).
    pub fn chain_count(&self, chains: &[Chain]) -> usize {
        let mut seen: HashSet<(&str, &[Key]), FxBuild> = HashSet::default();
        chains.iter().filter(|(id, path)| seen.insert((id.as_str(), path.as_slice()))).count()
    }

    /// The `(id, keys)` of each chain of a kind as the frozenset holds them: a record equal to one before it is the same element.
    pub fn chain_texts(&self, chains: &[Chain]) -> Result<Vec<(String, Vec<String>)>, Decline> {
        let mut seen: HashSet<(&str, &[Key]), FxBuild> = HashSet::default();
        let mut found = Vec::with_capacity(chains.len());
        for (id, path) in chains {
            if !seen.insert((id.as_str(), path.as_slice())) {
                continue;
            }
            let mut keys = Vec::with_capacity(path.len());
            for key in path {
                keys.push(self.text(*key)?.to_string());
            }
            found.push((id.clone(), keys));
        }
        Ok(found)
    }
}

/// The checks the chain records make, in their order: the text of every key of a path, the id of the key, then the chain's id.
fn check_chains(texts: &[Arc<str>], boundary: &[Chain], interface: &[Chain]) -> Result<(), Decline> {
    for (chains, id_kind) in [(boundary, BOUNDARY_ID), (interface, INTERFACE_ID)] {
        for (id, path) in chains {
            for key in path {
                if blank(text_at(texts, *key)?) {
                    return blank_id(VERTEX_KEY);
                }
            }
            if blank(id) {
                return blank_id(id_kind);
            }
        }
    }
    Ok(())
}

/// `chains_of(frame_faces, cycles, layout, facts, lattice_alpha)` of the contours: the oracle's `HALF_EDGE_SHARED_IN_ONE_DIRECTION` and an
/// exhaustion are declined.
pub fn chains_of(source: &SilInput) -> Result<ChainRows, Decline> {
    match chains_of_cycles(source) {
        Ok(found) => Ok(found),
        Err(SilError::HalfEdgeShared(..)) => refuse("HALF_EDGE_SHARED_IN_ONE_DIRECTION: the oracle names it"),
        Err(SilError::Exhausted) => refuse("an exhaustion in chains_of"),
        Err(SilError::Unsupported(text)) => refuse(text),
    }
}

/// Every check the records make, in the order they make it, and the rows the records are built from; the mesh of the view when `capture_mesh`. The
/// keys are those of `table` (the rows keep their names).
pub fn collect<P: Positions>(table: &KeyTable, input: Assembly<'_>, positions: &mut P, chains: Chains<'_, P::Error>) -> Result<(BatchRows, Option<Mesh>), P::Error> {
    let texts: Vec<Arc<str>> = table.shared_names().collect();
    let mark = input.mark;
    let frames = input.frames;

    // the provenance of each frame face (its ids), and the frame faces of each region, in order
    for frame in &frames {
        for (kind, set) in [SOURCE_FACE, PHYSICAL_EDGE, CHAIN_USE, LINEAGE].into_iter().zip(&frame.sets) {
            if set.iter().any(|text| blank(text)) {
                return blank_id(kind);
            }
        }
    }
    let mut regions: Vec<(u32, Vec<usize>)> = Vec::new();
    let mut region_last: HashMap<u32, usize, FxBuild> = HashMap::default();
    for (index, frame) in frames.iter().enumerate() {
        match regions.iter_mut().find(|(region, _)| *region == frame.region) {
            Some((_, members)) => members.push(index),
            None => regions.push((frame.region, vec![index])),
        }
        region_last.insert(frame.region, index);
    }

    // vertices: the faces whose cycles hold the key
    let vertex_source = input.vertex_cycles.unwrap_or(input.cycles);
    let mut holders: HashMap<Key, Vec<usize>, FxBuild> = HashMap::default();
    for (index, cycle) in vertex_source.iter().enumerate().take(frames.len()) {
        for key in cycle {
            let entry = holders.entry(*key).or_default();
            if !entry.contains(&index) {
                entry.push(index);
            }
        }
    }
    let count = positions.len();
    let mut mesh = input.capture_mesh.then(Mesh::default);
    let mut indices: HashMap<Key, u32, FxBuild> = HashMap::default();
    let mut exact: Vec<Option<[f64; 3]>> = vec![None; count];
    if let Some(mesh) = mesh.as_mut() {
        let mut rows = Vec::with_capacity(count);
        for (at, slot) in exact.iter_mut().enumerate() {
            let key = positions.key(at);
            let text = text_at(&texts, key)?.to_string();
            let reference = located(table.name(key)?.as_bytes(), mark)?;
            let (position, all_floats) = positions.read(at)?;
            if all_floats {
                *slot = Some(position);
            }
            rows.push((key, ViewVertex { key: text, position, reference: Some(reference) }));
        }
        rows.sort_unstable_by(|a, b| a.1.key.cmp(&b.1.key));
        for (i, (key, vertex)) in rows.into_iter().enumerate() {
            indices.insert(key, u32::try_from(i).map_err(|_| Decline::Input("a mesh index exceeds u32".into()))?);
            mesh.vertices.push(vertex);
        }
    }
    let mut vertices = Vec::with_capacity(count);
    for (at, xyz) in exact.into_iter().enumerate() {
        let key = positions.key(at);
        let Some(members) = holders.get(&key) else {
            return refuse("a lifted vertex in no cycle (the oracle raises KeyError)");
        };
        let mut members = members.clone();
        members.sort_unstable();
        if blank(text_at(&texts, key)?) {
            return blank_id(VERTEX_KEY);
        }
        let location = located(table.name(key)?.as_bytes(), mark)?;
        vertices.push(VertexRow { key, location, position: at, xyz, members });
    }

    // faces, in the order of the frame faces and their polygons
    let mut uv_slots: HashMap<(u32, Key), usize, FxBuild> = HashMap::default();
    let mut uvs: Vec<UvRow> = Vec::new();
    let mut faces = Vec::new();
    for (index, (frame, rings)) in frames.iter().zip(input.polygons).enumerate() {
        for ring in rings {
            if ring.len() < 3 {
                return refuse("a face of fewer than three vertices (GeometryFaceV1 raises ValueError)");
            }
            let mut slots = Vec::with_capacity(ring.len());
            for key in ring {
                if blank(text_at(&texts, *key)?) {
                    return blank_id(VERTEX_KEY);
                }
                let slot = (frame.region, *key);
                let number = match uv_slots.get(&slot) {
                    Some(found) => *found,
                    None => {
                        let Some(physical) = input.facts.get(&slot) else {
                            return refuse("a face vertex without a fact (the oracle raises KeyError)");
                        };
                        let (s, r) = match input.uv {
                            Some(table) => table.get(&slot).ok_or_else(|| Decline::Input("a face vertex without a UV numerator".into()))?,
                            None => physical,
                        };
                        let (Some(u), Some(v)) = (uv_coordinate(s, input.inverse_alpha), uv_coordinate(r, input.inverse_alpha)) else {
                            return refuse("a UV that is not finite (UvPoint2V1 raises ValueError)");
                        };
                        uvs.push(UvRow { key: *key, uv: [u, v] });
                        uv_slots.insert(slot, uvs.len() - 1);
                        uvs.len() - 1
                    }
                };
                if let Some(mesh) = mesh.as_mut() {
                    mesh.uvs.extend_from_slice(&uvs[number].uv);
                }
                slots.push(number);
            }
            let merged = match input.merged.get(&(index as u32, ring.clone())) {
                Some(others) if !others.is_empty() => {
                    let mut members = vec![index];
                    members.extend(others.iter().copied());
                    Some(members)
                }
                _ => None,
            };
            if let Some(mesh) = mesh.as_mut() {
                let row = ring
                    .iter()
                    .map(|key| indices.get(key).copied().ok_or_else(|| Decline::Input("face vertex absent from lifted positions".into())))
                    .collect::<Result<_, Decline>>()?;
                mesh.faces.push(row);
                mesh.owners.push(i64::from(frame.claim));
            }
            faces.push(FaceRow { frame: index, ring: ring.clone(), uvs: slots, merged });
        }
    }

    // station facts
    let mut lineage_read: HashSet<u32, FxBuild> = HashSet::default();
    let mut stations = Vec::with_capacity(input.fact_order.len());
    for (region, key) in input.fact_order {
        let Some((s, r)) = input.facts.get(&(*region, *key)) else {
            return refuse("a fact in the order of the facts but not in their dict");
        };
        let Some(&last) = region_last.get(region) else {
            return refuse("a fact of a region no frame face has (the oracle raises KeyError)");
        };
        if lineage_read.insert(*region) && frames[last].run_lineage.iter().any(|text| blank(text)) {
            return blank_id(LINEAGE);
        }
        let mut coordinates = Vec::with_capacity(2);
        for value in [s, r] {
            let Some((negative, coefficient, exponent)) = decimal_of(value, input.scale) else {
                return refuse("a zero scale (the oracle raises ZeroDivisionError)");
            };
            coordinates.push(decimal_text(negative, &coefficient, exponent));
        }
        if blank(text_at(&texts, *key)?) {
            return blank_id(VERTEX_KEY);
        }
        let [first, second]: [String; 2] = coordinates.try_into().map_err(|_| Decline::Input("two coordinates".into()))?;
        stations.push(StationRow { region: *region, key: *key, last, coordinates: [first, second] });
    }

    // chains
    let chains = match chains {
        Chains::Given => ChainRecords::Given,
        Chains::Rows(boundary, interface) => {
            check_chains(&texts, &boundary, &interface)?;
            ChainRecords::Rows(boundary, interface)
        }
        Chains::Compute(compute) => {
            let (boundary, interface) = compute()?;
            check_chains(&texts, &boundary, &interface)?;
            ChainRecords::Rows(boundary, interface)
        }
    };
    let rows = BatchRows { texts, frames, regions, region_last, vertices, uvs, faces, stations, chains };
    Ok((rows, mesh))
}

#[cfg(test)]
mod tests {
    use std::collections::{BTreeSet, HashMap};

    use cftuv_core::num::IBig;
    use cftuv_core::rat::Rat;
    use cftuv_core::sqrt_sum::SqrtSum;
    use cftuv_silhouette::assemble_law::{decimal_of, decimal_text};

    use super::{blank, collect, located, Assembly, ChainRecords, Chains, FactMap, Frame, Positions};
    use crate::keys::{Key, KeyTable};
    use crate::Decline;

    /// Positions of synthetic keys: `(key, [x, y, z], all three floats)`, and the places read, in order.
    struct Stub {
        rows: Vec<(Key, [f64; 3], bool)>,
        read: Vec<usize>,
    }

    impl Positions for Stub {
        type Error = Decline;
        fn len(&self) -> usize {
            self.rows.len()
        }
        fn key(&self, at: usize) -> Key {
            self.rows[at].0
        }
        fn read(&mut self, at: usize) -> Result<([f64; 3], bool), Decline> {
            self.read.push(at);
            Ok((self.rows[at].1, self.rows[at].2))
        }
    }

    struct Case {
        table: KeyTable,
        frames: Vec<Frame>,
        cycles: Vec<Vec<Key>>,
        polygons: Vec<Vec<Vec<Key>>>,
        fact_order: Vec<(u32, Key)>,
        facts: FactMap,
        merged: HashMap<(u32, Vec<Key>), Vec<usize>, cftuv_canon::fxhash::FxBuild>,
        inverse_alpha: Rat,
        scale: IBig,
        positions: Stub,
    }

    fn frame(region: u32, claim: u32) -> Frame {
        let set = |text: &str| BTreeSet::from([text.to_string()]);
        Frame { region, claim, sets: [set("src:0"), set("edge:0"), set("use:0"), set("lineage:0")], run_lineage: set("lineage:run") }
    }

    /// One triangle `v:b, v:a#m, v:c` of region 3 (claim 7), a fact per corner, positions in the order `c, a#m, b`.
    fn triangle() -> Case {
        let mut table = KeyTable::new();
        let [b, a, c] = ["v:b", "v:a#m", "v:c"].map(|name| table.key(name).unwrap());
        let mut facts = FactMap::default();
        let mut fact_order = Vec::new();
        for (key, s, r) in [(b, 1, 2), (a, 3, 4), (c, 5, 6)] {
            facts.insert((3, key), (SqrtSum::rational(&Rat::from_i64(s)), SqrtSum::rational(&Rat::from_i64(r))));
            fact_order.push((3, key));
        }
        Case {
            table,
            frames: vec![frame(3, 7)],
            cycles: vec![vec![b, a, c]],
            polygons: vec![vec![vec![b, a, c]]],
            fact_order,
            facts,
            merged: HashMap::default(),
            inverse_alpha: Rat::one(),
            scale: IBig::from(1),
            positions: Stub { rows: vec![(c, [5.0, 0.0, 0.0], true), (a, [3.0, 0.0, 0.0], false), (b, [1.0, 0.0, 0.0], true)], read: Vec::new() },
        }
    }

    fn run(case: &mut Case, capture_mesh: bool, chains: Chains<'_, Decline>) -> Result<(super::BatchRows, Option<super::Mesh>), Decline> {
        let input = Assembly {
            frames: case.frames.clone(),
            cycles: &case.cycles,
            vertex_cycles: None,
            polygons: &case.polygons,
            fact_order: &case.fact_order,
            facts: &case.facts,
            uv: None,
            merged: &case.merged,
            inverse_alpha: &case.inverse_alpha,
            scale: &case.scale,
            mark: b"#m",
            capture_mesh,
        };
        collect(&case.table, input, &mut case.positions, chains)
    }

    fn declined(found: Result<(super::BatchRows, Option<super::Mesh>), Decline>) -> String {
        match found {
            Err(Decline::Input(text)) => text,
            other => panic!("not an input decline: {:?}", other.map(|(rows, _)| rows.vertices.len())),
        }
    }

    #[test]
    fn blank_is_what_python_strip_empties() {
        assert!(blank(""));
        assert!(blank(" \t\n\u{1c}\u{1f}\u{a0}\u{2003}"));
        assert!(!blank(" a "));
        assert!(!blank("face:0"));
    }

    #[test]
    fn the_location_drops_the_copy_mark_at_the_end_only() {
        assert_eq!(located(b"v:a#m", b"#m"), Ok("location:v:a".to_string()));
        assert_eq!(located(b"v:#ma", b"#m"), Ok("location:v:#ma".to_string()));
        assert_eq!(located(b"v:a", b""), Ok("location:v:a".to_string()));
    }

    #[test]
    fn the_rows_and_the_mesh_of_a_triangle() {
        let mut case = triangle();
        let (rows, mesh) = run(&mut case, true, Chains::Rows(vec![("boundary:0".into(), vec![0, 1])], Vec::new())).unwrap();
        assert_eq!(case.positions.read, [0, 1, 2], "every position read once, in the order of the dict");
        let vertices: Vec<_> = rows.vertices.iter().map(|vertex| (rows.text(vertex.key).unwrap(), vertex.location.as_str(), vertex.position, vertex.xyz, vertex.members.clone())).collect();
        assert_eq!(
            vertices,
            [
                ("v:c", "location:v:c", 0, Some([5.0, 0.0, 0.0]), vec![0]),
                ("v:a#m", "location:v:a", 1, None, vec![0]),
                ("v:b", "location:v:b", 2, Some([1.0, 0.0, 0.0]), vec![0]),
            ]
        );
        assert_eq!(rows.uvs.iter().map(|uv| (uv.key, uv.uv)).collect::<Vec<_>>(), [(0, [1.0, 2.0]), (1, [3.0, 4.0]), (2, [5.0, 6.0])]);
        assert_eq!(rows.faces.len(), 1);
        assert_eq!((rows.faces[0].frame, rows.faces[0].uvs.clone(), rows.faces[0].merged.clone()), (0, vec![0, 1, 2], None));
        assert_eq!(rows.region_rows(), [(3, 7)]);
        assert_eq!(rows.sorted_keys().unwrap(), ["v:a#m", "v:b", "v:c"]);
        let decimal = |value: i64| {
            let (negative, coefficient, exponent) = decimal_of(&SqrtSum::rational(&Rat::from_i64(value)), &IBig::from(1)).unwrap();
            decimal_text(negative, &coefficient, exponent)
        };
        assert_eq!(rows.stations.iter().map(|station| (station.region, station.key, station.last, station.coordinates.clone())).collect::<Vec<_>>(), [
            (3, 0, 0, [decimal(1), decimal(2)]),
            (3, 1, 0, [decimal(3), decimal(4)]),
            (3, 2, 0, [decimal(5), decimal(6)]),
        ]);
        assert_eq!(rows.chains, ChainRecords::Rows(vec![("boundary:0".into(), vec![0, 1])], Vec::new()));
        let mesh = mesh.unwrap();
        assert_eq!(mesh.vertices.iter().map(|vertex| (vertex.key.as_str(), vertex.reference.as_deref())).collect::<Vec<_>>(), [
            ("v:a#m", Some("location:v:a")),
            ("v:b", Some("location:v:b")),
            ("v:c", Some("location:v:c")),
        ]);
        assert_eq!(mesh.faces, [vec![1, 0, 2]]);
        assert_eq!(mesh.uvs, [1.0, 2.0, 3.0, 4.0, 5.0, 6.0]);
        assert_eq!(mesh.owners, [7]);
    }

    #[test]
    fn without_the_mesh_no_position_is_read() {
        let mut case = triangle();
        let (rows, mesh) = run(&mut case, false, Chains::Given).unwrap();
        assert!(mesh.is_none() && case.positions.read.is_empty());
        assert!(rows.vertices.iter().all(|vertex| vertex.xyz.is_none()));
        assert_eq!(rows.chains, ChainRecords::Given);
    }

    #[test]
    fn the_declines_keep_the_texts_and_the_order_of_the_records() {
        let mut case = triangle();
        case.frames[0].sets[1].insert(" ".into());
        assert_eq!(declined(run(&mut case, false, Chains::Given)), "PhysicalEdgeId of a blank text (the oracle raises ValueError)");

        let mut case = triangle();
        let lone = case.table.key("v:lone").unwrap();
        case.positions.rows.push((lone, [0.0; 3], true));
        case.polygons[0][0].truncate(2);
        assert_eq!(declined(run(&mut case, false, Chains::Given)), "a lifted vertex in no cycle (the oracle raises KeyError)", "the vertices are checked before the faces");

        let mut case = triangle();
        case.polygons[0][0].truncate(2);
        assert_eq!(declined(run(&mut case, false, Chains::Given)), "a face of fewer than three vertices (GeometryFaceV1 raises ValueError)");

        let mut case = triangle();
        case.facts.remove(&(3, 1));
        case.fact_order.retain(|slot| *slot != (3, 1));
        assert_eq!(declined(run(&mut case, false, Chains::Given)), "a face vertex without a fact (the oracle raises KeyError)");

        let mut case = triangle();
        case.scale = IBig::from(0);
        assert_eq!(declined(run(&mut case, false, Chains::Given)), "a zero scale (the oracle raises ZeroDivisionError)");

        let mut case = triangle();
        case.frames[0].run_lineage.insert("\u{2003}".into());
        assert_eq!(declined(run(&mut case, false, Chains::Given)), "LineageId of a blank text (the oracle raises ValueError)");

        let mut case = triangle();
        let other = case.table.key("v:far").unwrap();
        case.facts.insert((9, other), (SqrtSum::zero(), SqrtSum::zero()));
        case.fact_order.push((9, other));
        assert_eq!(declined(run(&mut case, false, Chains::Given)), "a fact of a region no frame face has (the oracle raises KeyError)");

        let mut case = triangle();
        let blank_key = case.table.key(" ").unwrap();
        case.cycles[0].push(blank_key);
        case.positions.rows.push((blank_key, [0.0; 3], true));
        assert_eq!(declined(run(&mut case, false, Chains::Given)), "VertexKey of a blank text (the oracle raises ValueError)");

        let mut case = triangle();
        let found = run(&mut case, false, Chains::Rows(Vec::new(), vec![(" ".into(), vec![0])]));
        assert_eq!(declined(found), "SemanticInterfaceId of a blank text (the oracle raises ValueError)");

        let mut case = triangle();
        let found = run(&mut case, false, Chains::Compute(Box::new(|| Err(Decline::Input("HALF_EDGE_SHARED_IN_ONE_DIRECTION: the oracle names it".into())))));
        assert_eq!(declined(found), "HALF_EDGE_SHARED_IN_ONE_DIRECTION: the oracle names it", "the chains are computed after the station facts");
    }

    #[test]
    fn a_merged_face_names_its_frame_and_the_others() {
        let mut case = triangle();
        case.frames.push(frame(3, 7));
        case.cycles.push(Vec::new());
        case.polygons.push(Vec::new());
        let ring = case.polygons[0][0].clone();
        case.merged.insert((0, ring), vec![1]);
        let (rows, _) = run(&mut case, false, Chains::Given).unwrap();
        assert_eq!(rows.faces[0].merged, Some(vec![0, 1]));
        assert_eq!(rows.region_last(3), Some(1));
        assert_eq!(super::union(&rows.frames, &[0, 1])[0], BTreeSet::from(["src:0".to_string()]));
    }
}
