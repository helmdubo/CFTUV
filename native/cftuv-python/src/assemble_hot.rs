//! `assemble.assemble_batch` behind the persistent session (the ASSEMBLE stage of the materializer): every record of the batch but the diagnostics, the contract
//! versions and the batch itself, which the shim adds (`materialize_hot_op.assemble_batch`).
//!
//! The oracle builds frozen `slots` dataclasses through their `__init__`; here they are built through the slot layout the shim's class table names (`Raw` where the
//! probe confirms it, the generic setter otherwise), with the values the `__post_init__` of the oracle would accept checked first: an id text that `str.strip`
//! empties, a face of fewer than three vertices, a UV that is not finite. Such an input, a key missing from a table (the oracle's `KeyError`) or the oracle's
//! `HALF_EDGE_SHARED_IN_ONE_DIRECTION` of `chains_of` is declined: nothing is built and the shim runs the oracle on the same input. No exact work, no budget, no memory.
//!
//! The numbers: `uv_direct_strip_v1` and `decimal_of` (`cftuv_silhouette::assemble_law`); the chains when no silhouette pass built them: `chains_of`
//! (`cftuv_silhouette::silhouette::chains_of_cycles`).

use std::collections::{BTreeSet, HashMap, HashSet};
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;

use pyo3::exceptions::PyRuntimeError;
use pyo3::prelude::*;
use pyo3::types::{PyFloat, PyFrozenSet, PyInt, PyString, PyTuple};

use cftuv_canon::fxhash::FxBuild;
use cftuv_core::num::IBig;
use cftuv_core::rat::Rat;
use cftuv_core::sqrt_sum::SqrtSum;
use cftuv_silhouette::assemble_law::{decimal_of, decimal_text, uv_coordinate};
use cftuv_silhouette::silhouette::{chains_of_cycles, Chain, Key, SilError, SilInput};

use crate::materialize_hot::{exact_dict, pair_of, rat_of, read_fact_table, sequence, small_int, split_uv_facts, unsupported, Classes, Fail, Host, Keys, Read};
use crate::pyobj::{alloc, ibig_from_int, note_attr_build, set_slot, Raw, SlotMode};

/// The classes of the table, in the order the shim hands them over (`materialize_hot_op.ASSEMBLE_CLASSES`).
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

pub(crate) const SOURCE_FACE: usize = 0;
pub(crate) const PHYSICAL_EDGE: usize = 1;
pub(crate) const CHAIN_USE: usize = 2;
pub(crate) const LINEAGE: usize = 3;
pub(crate) const VERTEX_KEY: usize = 4;
pub(crate) const LOCATION: usize = 5;
pub(crate) const FACE_ID: usize = 6;
pub(crate) const REGION_ID: usize = 7;
pub(crate) const CLAIM_ID: usize = 8;
pub(crate) const STATION_ID: usize = 9;
pub(crate) const BOUNDARY_ID: usize = 10;
pub(crate) const INTERFACE_ID: usize = 11;
pub(crate) const PROVENANCE: usize = 12;
pub(crate) const VERTEX: usize = 13;
pub(crate) const UV_FACT: usize = 14;
pub(crate) const UV_POINT: usize = 15;
pub(crate) const STATION_FACT: usize = 16;
pub(crate) const COORDINATE: usize = 17;
pub(crate) const FACE: usize = 18;
pub(crate) const REGION: usize = 19;
pub(crate) const BOUNDARY_CHAIN: usize = 20;
pub(crate) const INTERFACE_CHAIN: usize = 21;

/// One class of the table: the class, its field names (the dataclass order), the raw layout when the probe confirms it.
struct Kind {
    class: Py<PyAny>,
    names: Vec<Py<PyString>>,
    raw: Option<Raw>,
}

impl Kind {
    fn make<'py>(&self, py: Python<'py>, raw_on: bool, values: Vec<Bound<'py, PyAny>>) -> PyResult<Bound<'py, PyAny>> {
        if let (true, Some(raw)) = (raw_on, &self.raw) {
            return raw.build_values(py, &self.class, values);
        }
        note_attr_build();
        let object = alloc(py, &self.class)?;
        for (name, value) in self.names.iter().zip(&values) {
            set_slot(&object, name, value)?;
        }
        Ok(object)
    }
}

/// The class table of the records, shared by the session and every batch handle it made (`batch_handle.rs`): a handle builds its records later with the classes it was
/// made with.
pub(crate) struct AssembleClasses {
    kinds: Vec<Kind>,
    decimal: Py<PyAny>,
    metric_space: Py<PyAny>,
    /// `false` once the test-only `disable_assemble_raw` ran: every record through the attribute protocol.
    raw_on: AtomicBool,
}

impl AssembleClasses {
    /// The address of the class of kind `kind` (the identity `batch_checks.rs` compares records by).
    pub(crate) fn class_ptr(&self, kind: usize) -> usize {
        self.kinds[kind].class.as_ptr() as usize
    }
}

impl Host {
    /// The class table (`(name, class, field names)` in the order of [`CLASS_NAMES`]), `decimal.Decimal` and the default metric space of `LocalCoordinateV1`.
    pub fn bind_assemble(&mut self, py: Python<'_>, table: &Bound<'_, PyAny>, decimal: &Bound<'_, PyAny>, metric_space: &Bound<'_, PyAny>, mode: SlotMode) -> PyResult<()> {
        let rows: Vec<Bound<'_, PyAny>> = table.try_iter()?.collect::<PyResult<_>>()?;
        if rows.len() != CLASS_NAMES.len() {
            return Err(PyRuntimeError::new_err(format!("cftuv_native: the assemble class table has {} rows, not {}", rows.len(), CLASS_NAMES.len())));
        }
        let mut kinds = Vec::with_capacity(rows.len());
        for (row, wanted) in rows.iter().zip(CLASS_NAMES) {
            let (name, class, fields): (String, Bound<'_, PyAny>, Vec<String>) = row.extract()?;
            if name != wanted {
                return Err(PyRuntimeError::new_err(format!("cftuv_native: the assemble class table names {name} where {wanted} is expected")));
            }
            let names: Vec<Py<PyString>> = fields.iter().map(|field| PyString::intern(py, field).unbind()).collect();
            let class = class.unbind();
            let refs: Vec<&Py<PyString>> = names.iter().collect();
            let raw = Raw::select(py, mode, wanted, &class, &refs)?;
            kinds.push(Kind { class, names, raw });
        }
        self.assemble = Some(Arc::new(AssembleClasses { kinds, decimal: decimal.clone().unbind(), metric_space: metric_space.clone().unbind(), raw_on: AtomicBool::new(true) }));
        Ok(())
    }

    pub fn disable_assemble_raw(&mut self) {
        if let Some(classes) = self.assemble.as_ref() {
            classes.raw_on.store(false, Ordering::Relaxed);
        }
    }
}

/// What the shim hands over for one `assemble_batch` (see `materialize_hot_op.assemble_batch`).
pub struct AssembleArgs<'r, 'py> {
    /// One row per frame face: `(region, claim number, lineage texts, physical edge ids, chain use ids, run lineage ids, station model)`.
    pub frames: &'r Bound<'py, PyAny>,
    pub edge_faces: &'r Bound<'py, PyAny>,
    pub cycles: &'r Bound<'py, PyAny>,
    pub vertex_cycles: &'r Bound<'py, PyAny>,
    pub positions: &'r Bound<'py, PyAny>,
    pub polygons: &'r Bound<'py, PyAny>,
    pub facts: &'r Bound<'py, PyAny>,
    pub merged: &'r Bound<'py, PyAny>,
    /// `None`: the chains are `chains_of(frame_faces, cycles, ...)`, built here; else `(boundary, interface)` handed back as they are.
    pub chains: &'r Bound<'py, PyAny>,
    pub cut_pairs: &'r Bound<'py, PyAny>,
    pub mark: &'r str,
    pub lattice_alpha: &'r Bound<'py, PyAny>,
    pub scale: &'r Bound<'py, PyAny>,
    pub capture_mesh: bool,
    pub material: &'r Bound<'py, PyAny>,
}

/// `str.strip()` of Python empties the text: every character is whitespace in Python's sense (`str.isspace`: Unicode White_Space plus the four separators U+001C..U+001F).
fn blank(text: &str) -> bool {
    text.chars().all(|c| c.is_whitespace() || ('\u{1c}'..='\u{1f}').contains(&c))
}

fn text_of(object: &Bound<'_, PyAny>, what: &str) -> Read<String> {
    if !object.is_exact_instance_of::<PyString>() {
        return unsupported(format!("{what} is not a str"));
    }
    let text: String = object.extract()?;
    Ok(text)
}

fn texts_of(object: &Bound<'_, PyAny>, what: &str) -> Read<Vec<String>> {
    let mut found = Vec::new();
    for item in object.try_iter()? {
        found.push(text_of(&item?, what)?);
    }
    Ok(found)
}

/// One frame face as the records read it: its region and claim, its four provenance sets (source faces, physical edges, chain uses, lineage), the lineage of its
/// run and its station model.
pub(crate) struct Frame {
    pub(crate) region: u32,
    pub(crate) claim: u32,
    sets: [BTreeSet<String>; 4],
    run_lineage: BTreeSet<String>,
    pub(crate) station_model: Py<PyAny>,
}

/// The decline of an id the oracle's `__post_init__` refuses (`str.strip` empties its text).
fn blank_id<T>(kind: usize) -> Read<T> {
    unsupported(format!("{} of a blank text (the oracle raises ValueError)", CLASS_NAMES[kind]))
}

/// The text objects of the vertex keys a batch handle already gave out (`BatchHandle::key_strings`), by key: the `VertexKey` of such a key holds that object, so
/// what was read through the handle before the records were built shares them as it shared the records' own texts.
pub(crate) type KeyStrings = HashMap<Key, Py<PyString>, FxBuild>;

/// The objects of one projection: ids interned by `(class, text)` (equal values, one object each: the oracle builds one per use, equal and of equal hash).
struct Builder<'c, 'py> {
    py: Python<'py>,
    classes: &'c AssembleClasses,
    raw_on: bool,
    ids: Vec<HashMap<String, Bound<'py, PyAny>, FxBuild>>,
    strings: Option<&'c KeyStrings>,
}

impl<'c, 'py> Builder<'c, 'py> {
    fn new(py: Python<'py>, classes: &'c AssembleClasses, strings: Option<&'c KeyStrings>) -> Self {
        Builder { py, classes, raw_on: classes.raw_on.load(Ordering::Relaxed), ids: (0..CLASS_NAMES.len()).map(|_| HashMap::default()).collect(), strings }
    }

    fn id(&mut self, kind: usize, text: &str) -> Read<Bound<'py, PyAny>> {
        self.id_of(kind, text, None)
    }

    /// The `VertexKey` of a key of the rows (its text object the one the handle gave out, if it did).
    fn vertex_key(&mut self, rows: &BatchRows, key: Key) -> Read<Bound<'py, PyAny>> {
        let text = rows.text(key)?;
        self.id_of(VERTEX_KEY, text, Some(key))
    }

    fn id_of(&mut self, kind: usize, text: &str, key: Option<Key>) -> Read<Bound<'py, PyAny>> {
        if let Some(found) = self.ids[kind].get(text) {
            return Ok(found.clone());
        }
        if blank(text) {
            return blank_id(kind);
        }
        let given = match (key, self.strings) {
            (Some(key), Some(strings)) => strings.get(&key).map(|found| found.bind(self.py).clone()),
            _ => None,
        };
        let value = given.unwrap_or_else(|| PyString::new(self.py, text));
        let object = self.classes.kinds[kind].make(self.py, self.raw_on, vec![value.into_any()])?;
        self.ids[kind].insert(text.to_string(), object.clone());
        Ok(object)
    }

    fn make(&self, kind: usize, values: Vec<Bound<'py, PyAny>>) -> Read<Bound<'py, PyAny>> {
        Ok(self.classes.kinds[kind].make(self.py, self.raw_on, values)?)
    }

    fn frozenset(&mut self, kind: usize, texts: &BTreeSet<String>) -> Read<Bound<'py, PyAny>> {
        let mut items = Vec::with_capacity(texts.len());
        for text in texts {
            items.push(self.id(kind, text)?);
        }
        Ok(PyFrozenSet::new(self.py, &items)?.into_any())
    }

    fn provenance(&mut self, sets: &[BTreeSet<String>; 4]) -> Read<Bound<'py, PyAny>> {
        let values = vec![self.frozenset(SOURCE_FACE, &sets[0])?, self.frozenset(PHYSICAL_EDGE, &sets[1])?, self.frozenset(CHAIN_USE, &sets[2])?, self.frozenset(LINEAGE, &sets[3])?];
        self.make(PROVENANCE, values)
    }
}

fn union(frames: &[Frame], members: &[usize]) -> [BTreeSet<String>; 4] {
    let mut sets: [BTreeSet<String>; 4] = Default::default();
    for &member in members {
        for (into, from) in sets.iter_mut().zip(&frames[member].sets) {
            into.extend(from.iter().cloned());
        }
    }
    sets
}

pub(crate) fn read_frames<'py>(frames: &Bound<'py, PyAny>, edge_faces: &Bound<'py, PyAny>) -> Read<Vec<Frame>> {
    let edge_faces = exact_dict(edge_faces, "edge_faces")?;
    let mut found = Vec::new();
    for row in sequence(frames, "frames")? {
        let items = sequence(&row, "a frame row")?;
        if items.len() != 7 {
            return unsupported("a frame row is not seven items");
        }
        let physical = texts_of(&items[3], "a physical edge id")?;
        let mut source_faces = BTreeSet::new();
        for edge in &physical {
            if let Some(names) = edge_faces.get_item(edge.as_str())? {
                source_faces.extend(texts_of(&names, "a source face id")?);
            }
        }
        found.push(Frame {
            region: small_int(&items[0], "a region")?,
            claim: small_int(&items[1], "a claim number")?,
            sets: [source_faces, physical.into_iter().collect(), texts_of(&items[4], "a chain use id")?.into_iter().collect(), texts_of(&items[2], "a lineage id")?.into_iter().collect()],
            run_lineage: texts_of(&items[5], "a lineage id")?.into_iter().collect(),
            station_model: items[6].clone().unbind(),
        });
    }
    Ok(found)
}

/// `(key, ...)` of the first items of every cycle (the vertex cycles are cycles of `(key, point)` as well).
pub(crate) fn read_cycles<'a, 'py>(py: Python<'py>, object: &Bound<'py, PyAny>, keys: &mut Keys<'a, 'py>) -> Read<Vec<Vec<Key>>> {
    let mut cycles = Vec::new();
    for cycle in sequence(object, "cycles")? {
        let mut found = Vec::new();
        for item in sequence(&cycle, "a cycle")? {
            let Ok(item) = item.cast_exact::<PyTuple>() else {
                return unsupported("a cycle item is not a tuple");
            };
            if item.len() != 2 {
                return unsupported("a cycle item is not (key, point) (the oracle unpacks two)");
            }
            found.push(keys.key(py, &item.get_item(0)?)?);
        }
        cycles.push(found);
    }
    Ok(cycles)
}

fn located(bytes: &[u8], mark: &[u8]) -> Read<String> {
    let place = if !mark.is_empty() && bytes.ends_with(mark) { &bytes[..bytes.len() - mark.len()] } else { bytes };
    match std::str::from_utf8(place) {
        Ok(text) => Ok(format!("location:{text}")),
        Err(_) => unsupported("a vertex key is not UTF-8 after its copy mark"),
    }
}

/// Facts `(s, r)` by `(region, key)`.
pub(crate) type FactMap = HashMap<(u32, Key), (SqrtSum, SqrtSum), FxBuild>;

/// The two chain lists of a batch, `(boundary, interface)`.
pub(crate) type ChainRows = (Vec<Chain>, Vec<Chain>);

/// The chains of the batch: handed back as they are (`(boundary, interface)` frozensets), the rows a silhouette pass made, or `chains_of` of the contours,
/// computed where the oracle computes them (after the station facts).
pub(crate) enum Chains<'r, 'py> {
    Given(Bound<'py, PyAny>, Bound<'py, PyAny>),
    Rows(Vec<Chain>, Vec<Chain>),
    Compute(Box<dyn FnOnce() -> Read<ChainRows> + 'r>),
}

/// What the records are built from, read: the frame faces, the contours and vertex contours, the faces, the positions (`(key, position)` in the order of the
/// dict), the facts in the order of their dict, the UV numerators, the merged faces.
pub(crate) struct Assembly<'r, 'py> {
    pub(crate) frames: Vec<Frame>,
    pub(crate) cycles: &'r [Vec<Key>],
    pub(crate) vertex_cycles: Option<&'r [Vec<Key>]>,
    pub(crate) polygons: &'r [Vec<Vec<Key>>],
    pub(crate) positions: &'r [(Key, Bound<'py, PyAny>)],
    pub(crate) fact_order: &'r [(u32, Key)],
    pub(crate) facts: &'r FactMap,
    pub(crate) uv: Option<&'r FactMap>,
    pub(crate) merged: &'r HashMap<(u32, Vec<Key>), Vec<usize>, FxBuild>,
    pub(crate) inverse_alpha: &'r Rat,
    pub(crate) scale: &'r IBig,
    pub(crate) mark: &'r [u8],
    pub(crate) material: &'r Bound<'py, PyAny>,
    pub(crate) capture_mesh: bool,
}

/// A vertex record: its key, its location text, the lifted position (the oracle's object), its three coordinates when all three are `float` (read for the mesh), and
/// the frame faces whose contours hold it (sorted).
pub(crate) struct VertexRow {
    pub(crate) key: Key,
    location: String,
    pub(crate) position: Py<PyAny>,
    pub(crate) xyz: Option<[f64; 3]>,
    members: Vec<usize>,
}

/// A UV fact: the key of the face vertex that made it (the slot's) and its two coordinates.
pub(crate) struct UvRow {
    pub(crate) key: Key,
    pub(crate) uv: [f64; 2],
}

/// A face record: its frame face, its ring, the UV fact of each corner (an index of [`BatchRows::uvs`]) and the frame faces merged into it (`None`: its frame face's
/// provenance).
pub(crate) struct FaceRow {
    pub(crate) frame: usize,
    pub(crate) ring: Vec<Key>,
    pub(crate) uvs: Vec<usize>,
    merged: Option<Vec<usize>>,
}

/// A station fact: its region, its key, the last frame face of the region (claim, station model, run lineage) and its two coordinates as `Decimal` texts.
pub(crate) struct StationRow {
    pub(crate) region: u32,
    pub(crate) key: Key,
    pub(crate) last: usize,
    coordinates: [String; 2],
}

/// The chains of a batch: the frozensets handed over as they are, or `(id, path)` rows.
pub(crate) enum ChainRecords {
    Given(Py<PyAny>, Py<PyAny>),
    Rows(Vec<Chain>, Vec<Chain>),
}

/// BATCH_HANDLE_NATIVE_V1: the records of a batch as native rows, every decline of the records already taken ([`collect`]); [`project`] builds the Python records
/// from them, the same objects (values, sharing, order) the records of one call always were.
pub(crate) struct BatchRows {
    texts: Vec<Option<String>>,
    pub(crate) frames: Vec<Frame>,
    regions: Vec<(u32, Vec<usize>)>,
    region_last: HashMap<u32, usize, FxBuild>,
    pub(crate) vertices: Vec<VertexRow>,
    pub(crate) uvs: Vec<UvRow>,
    pub(crate) faces: Vec<FaceRow>,
    pub(crate) stations: Vec<StationRow>,
    pub(crate) chains: ChainRecords,
    pub(crate) material: Py<PyAny>,
}

fn text_at(texts: &[Option<String>], key: Key) -> Read<&str> {
    match texts.get(key as usize) {
        Some(Some(found)) => Ok(found.as_str()),
        _ => unsupported("a vertex key is not UTF-8"),
    }
}

impl BatchRows {
    /// The text of a key of the rows (every key of a row was read when the rows were made).
    pub(crate) fn text(&self, key: Key) -> Read<&str> {
        text_at(&self.texts, key)
    }

    /// `region:N` and `claim:N` of every semantic region, in the order of the records.
    pub(crate) fn region_rows(&self) -> Vec<(u32, u32)> {
        self.regions.iter().map(|(region, _)| (*region, self.frames[self.region_last[region]].claim)).collect()
    }

    /// The vertex keys, sorted as `sorted(..., key=vert_key.value)` sorts them (code point order is UTF-8 byte order).
    pub(crate) fn sorted_keys(&self) -> Read<Vec<&str>> {
        let mut keys = Vec::with_capacity(self.vertices.len());
        for vertex in &self.vertices {
            keys.push(self.text(vertex.key)?);
        }
        keys.sort_unstable();
        Ok(keys)
    }

    /// How many records the frozenset of the chains of a kind holds: a record equal to one before it is the same element (the keys of a call are interned, so equal
    /// paths are equal key numbers).
    pub(crate) fn chain_count(&self, chains: &[Chain]) -> usize {
        let mut seen: HashSet<(&str, &[Key]), FxBuild> = HashSet::default();
        chains.iter().filter(|(id, path)| seen.insert((id.as_str(), path.as_slice()))).count()
    }

    /// The `(id, keys)` of each chain of a kind as the frozenset holds them: a record equal to one before it is the same element.
    pub(crate) fn chain_texts(&self, chains: &[Chain]) -> Read<Vec<(String, Vec<String>)>> {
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

/// `chain_kind(id_kind(text), tuple(VertexKey(key) ...))` of every row, one frozenset per kind.
fn chain_sets<'py>(builder: &mut Builder<'_, 'py>, rows: &BatchRows, boundary: &[Chain], interface: &[Chain]) -> Read<(Bound<'py, PyAny>, Bound<'py, PyAny>)> {
    let py = builder.py;
    let mut sets = Vec::with_capacity(2);
    for (chains, id_kind, chain_kind) in [(boundary, BOUNDARY_ID, BOUNDARY_CHAIN), (interface, INTERFACE_ID, INTERFACE_CHAIN)] {
        let mut items = Vec::with_capacity(chains.len());
        for (id, path) in chains {
            let mut ordered = Vec::with_capacity(path.len());
            for key in path {
                ordered.push(builder.vertex_key(rows, *key)?);
            }
            let values = vec![builder.id(id_kind, id)?, PyTuple::new(py, ordered)?.into_any()];
            items.push(builder.make(chain_kind, values)?);
        }
        sets.push(PyFrozenSet::new(py, &items)?.into_any());
    }
    Ok((sets[0].clone(), sets[1].clone()))
}

/// The checks `chain_sets` makes, in its order: the text of every key of a path, the id of the key, then the chain's id.
fn check_chains(texts: &[Option<String>], boundary: &[Chain], interface: &[Chain]) -> Read<()> {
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

/// Every check the records make, in the order they make it (the first decline is the one the records always named), and the rows [`project`] builds them from; the
/// mesh of the view when `capture_mesh`. Nothing Python is built here but the reads of the positions.
pub(crate) fn collect(keys: &Keys<'_, '_>, input: Assembly<'_, '_>, chains: Chains<'_, '_>) -> Read<(BatchRows, Option<crate::domain_view::MaterializedMesh>)> {
    let texts: Vec<Option<String>> = keys.bytes.iter().map(|bytes| std::str::from_utf8(bytes).ok().map(str::to_string)).collect();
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
    let mut mesh = input.capture_mesh.then(crate::domain_view::MaterializedMesh::default);
    let mut indices = HashMap::new();
    let mut exact: Vec<Option<[f64; 3]>> = vec![None; input.positions.len()];
    if let Some(mesh) = mesh.as_mut() {
        let mut rows = Vec::with_capacity(input.positions.len());
        for (at, (key, point)) in input.positions.iter().enumerate() {
            let text = text_at(&texts, *key)?.to_string();
            let reference = located(keys.bytes[*key as usize], mark)?;
            let x = point.getattr("x")?;
            let first: f64 = x.extract()?;
            let y = point.getattr("y")?;
            let second: f64 = y.extract()?;
            let z = point.getattr("z")?;
            let third: f64 = z.extract()?;
            let position = [first, second, third];
            if x.is_exact_instance_of::<PyFloat>() && y.is_exact_instance_of::<PyFloat>() && z.is_exact_instance_of::<PyFloat>() {
                exact[at] = Some(position);
            }
            rows.push((*key, crate::domain_view::Vertex { key: text, position, reference: Some(reference) }));
        }
        rows.sort_unstable_by(|a, b| a.1.key.cmp(&b.1.key));
        for (i, (key, vertex)) in rows.into_iter().enumerate() {
            indices.insert(key, u32::try_from(i).map_err(|_| Fail::Unsupported("a mesh index exceeds u32".into()))?);
            mesh.vertices.push(vertex);
        }
    }
    let mut vertices = Vec::with_capacity(input.positions.len());
    for (at, (key, position)) in input.positions.iter().enumerate() {
        let Some(members) = holders.get(key) else {
            return unsupported("a lifted vertex in no cycle (the oracle raises KeyError)");
        };
        let mut members = members.clone();
        members.sort_unstable();
        if blank(text_at(&texts, *key)?) {
            return blank_id(VERTEX_KEY);
        }
        let location = located(keys.bytes[*key as usize], mark)?;
        vertices.push(VertexRow { key: *key, location, position: position.clone().unbind(), xyz: exact[at], members });
    }

    // faces, in the order of the frame faces and their polygons
    let mut uv_slots: HashMap<(u32, Key), usize, FxBuild> = HashMap::default();
    let mut uvs: Vec<UvRow> = Vec::new();
    let mut faces = Vec::new();
    for (index, (frame, rings)) in frames.iter().zip(input.polygons).enumerate() {
        for ring in rings {
            if ring.len() < 3 {
                return unsupported("a face of fewer than three vertices (GeometryFaceV1 raises ValueError)");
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
                            return unsupported("a face vertex without a fact (the oracle raises KeyError)");
                        };
                        let (s, r) = match input.uv {
                            Some(table) => table.get(&slot).ok_or_else(|| Fail::Unsupported("a face vertex without a UV numerator".into()))?,
                            None => physical,
                        };
                        let (Some(u), Some(v)) = (uv_coordinate(s, input.inverse_alpha), uv_coordinate(r, input.inverse_alpha)) else {
                            return unsupported("a UV that is not finite (UvPoint2V1 raises ValueError)");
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
                let row = ring.iter().map(|key| indices.get(key).copied()
                    .ok_or_else(|| Fail::Unsupported("face vertex absent from lifted positions".into()))).collect::<Read<_>>()?;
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
        let (s, r) = &input.facts[&(*region, *key)];
        let Some(&last) = region_last.get(region) else {
            return unsupported("a fact of a region no frame face has (the oracle raises KeyError)");
        };
        if lineage_read.insert(*region) && frames[last].run_lineage.iter().any(|text| blank(text)) {
            return blank_id(LINEAGE);
        }
        let mut coordinates = Vec::with_capacity(2);
        for value in [s, r] {
            let Some((negative, coefficient, exponent)) = decimal_of(value, input.scale) else {
                return unsupported("a zero scale (the oracle raises ZeroDivisionError)");
            };
            coordinates.push(decimal_text(negative, &coefficient, exponent));
        }
        if blank(text_at(&texts, *key)?) {
            return blank_id(VERTEX_KEY);
        }
        let [first, second]: [String; 2] = coordinates.try_into().map_err(|_| Fail::Unsupported("two coordinates".into()))?;
        stations.push(StationRow { region: *region, key: *key, last, coordinates: [first, second] });
    }

    // chains
    let chains = match chains {
        Chains::Given(boundary, interface) => ChainRecords::Given(boundary.unbind(), interface.unbind()),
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
    let rows = BatchRows { texts, frames, regions, region_last, vertices, uvs, faces, stations, chains, material: input.material.clone().unbind() };
    Ok((rows, mesh))
}

/// The records of the rows: `(vertices, faces, station facts, regions, boundary chains, interface chains)`, built in the order the records always were (the same
/// objects shared: one id per `(class, text)`, one provenance per frame face and per set of holders, one UV fact per slot, one lineage per region).
pub(crate) fn project<'py>(py: Python<'py>, classes: &AssembleClasses, rows: &BatchRows, strings: Option<&KeyStrings>) -> Read<[Bound<'py, PyAny>; 6]> {
    let frames = &rows.frames;
    let mut builder = Builder::new(py, classes, strings);
    let mut face_prov = Vec::with_capacity(frames.len());
    for frame in frames {
        face_prov.push(builder.provenance(&frame.sets)?);
    }
    let mut merged_prov: HashMap<&[usize], Bound<'py, PyAny>, FxBuild> = HashMap::default();
    let mut vertices = Vec::with_capacity(rows.vertices.len());
    for vertex in &rows.vertices {
        let provenance = match merged_prov.get(vertex.members.as_slice()) {
            Some(found) => found.clone(),
            None => {
                let built = builder.provenance(&union(frames, &vertex.members))?;
                merged_prov.insert(vertex.members.as_slice(), built.clone());
                built
            }
        };
        let vertex_key = builder.vertex_key(rows, vertex.key)?;
        let location = builder.id(LOCATION, &vertex.location)?;
        vertices.push(builder.make(VERTEX, vec![vertex_key, vertex.position.bind(py).clone(), location, provenance])?);
    }

    // regions
    let material = rows.material.bind(py);
    let mut regions = Vec::with_capacity(rows.regions.len());
    for (region, members) in &rows.regions {
        let region_id = builder.id(REGION_ID, &format!("region:{region}"))?;
        let claim_id = builder.id(CLAIM_ID, &format!("claim:{}", frames[rows.region_last[region]].claim))?;
        let provenance = builder.provenance(&union(frames, members))?;
        regions.push(builder.make(REGION, vec![region_id, claim_id, material.clone(), provenance])?);
    }

    // faces
    let mut uv_facts: Vec<Option<Bound<'py, PyAny>>> = vec![None; rows.uvs.len()];
    let mut faces = Vec::with_capacity(rows.faces.len());
    for (number, face) in rows.faces.iter().enumerate() {
        let frame = &frames[face.frame];
        let region_id = builder.id(REGION_ID, &format!("region:{}", frame.region))?;
        let claim_id = builder.id(CLAIM_ID, &format!("claim:{}", frame.claim))?;
        let face_id = builder.id(FACE_ID, &format!("face:{number}"))?;
        let mut ordered = Vec::with_capacity(face.ring.len());
        let mut uvs = Vec::with_capacity(face.ring.len());
        for (key, slot) in face.ring.iter().zip(&face.uvs) {
            let vertex_key = builder.vertex_key(rows, *key)?;
            ordered.push(vertex_key.clone());
            let fact = match &uv_facts[*slot] {
                Some(found) => found.clone(),
                None => {
                    let [u, v] = rows.uvs[*slot].uv;
                    let point = builder.make(UV_POINT, vec![PyFloat::new(py, u).into_any(), PyFloat::new(py, v).into_any()])?;
                    let built = builder.make(UV_FACT, vec![vertex_key, point])?;
                    uv_facts[*slot] = Some(built.clone());
                    built
                }
            };
            uvs.push(fact);
        }
        let provenance = match &face.merged {
            Some(members) => builder.provenance(&union(frames, members))?,
            None => face_prov[face.frame].clone(),
        };
        let values = vec![face_id, PyTuple::new(py, ordered)?.into_any(), PyTuple::new(py, uvs)?.into_any(), region_id, claim_id, provenance, material.clone()];
        faces.push(builder.make(FACE, values)?);
    }

    // station facts
    let decimal = classes.decimal.bind(py);
    let metric = classes.metric_space.bind(py);
    let mut lineage_of: HashMap<u32, Bound<'py, PyAny>, FxBuild> = HashMap::default();
    let mut station_facts = Vec::with_capacity(rows.stations.len());
    for station in &rows.stations {
        let frame = &frames[station.last];
        let lineage = match lineage_of.get(&station.region) {
            Some(found) => found.clone(),
            None => {
                let built = builder.frozenset(LINEAGE, &frame.run_lineage)?;
                lineage_of.insert(station.region, built.clone());
                built
            }
        };
        let mut coordinates = Vec::with_capacity(2);
        for text in &station.coordinates {
            let number = decimal.call1((text.as_str(),))?;
            coordinates.push(builder.make(COORDINATE, vec![number, metric.clone()])?);
        }
        let name = rows.text(station.key)?;
        let values = vec![
            builder.id(STATION_ID, &format!("station:{}:{name}", station.region))?,
            builder.vertex_key(rows, station.key)?,
            builder.id(REGION_ID, &format!("region:{}", station.region))?,
            builder.id(CLAIM_ID, &format!("claim:{}", frame.claim))?,
            coordinates[0].clone(),
            coordinates[1].clone(),
            frame.station_model.bind(py).clone(),
            lineage,
        ];
        station_facts.push(builder.make(STATION_FACT, values)?);
    }

    // chains
    let (boundary, interface) = match &rows.chains {
        ChainRecords::Given(boundary, interface) => (boundary.bind(py).clone(), interface.bind(py).clone()),
        ChainRecords::Rows(boundary, interface) => chain_sets(&mut builder, rows, boundary, interface)?,
    };
    Ok([
        PyFrozenSet::new(py, &vertices)?.into_any(),
        PyTuple::new(py, faces)?.into_any(),
        PyFrozenSet::new(py, &station_facts)?.into_any(),
        PyFrozenSet::new(py, &regions)?.into_any(),
        boundary,
        interface,
    ])
}

/// The records: `(vertices, faces, station facts, regions, boundary chains, interface chains, mesh or None)`.
pub(crate) fn records<'py>(py: Python<'py>, classes: &AssembleClasses, keys: &Keys<'_, 'py>, input: Assembly<'_, 'py>, chains: Chains<'_, 'py>) -> Read<Bound<'py, PyAny>> {
    let (rows, mesh) = collect(keys, input, chains)?;
    let [vertices, faces, station_facts, regions, boundary, interface] = project(py, classes, &rows, None)?;
    let mesh = match mesh {
        Some(mesh) => Py::new(py, mesh)?.into_bound(py).into_any(),
        None => py.None().into_bound(py),
    };
    Ok(PyTuple::new(py, [vertices, faces, station_facts, regions, boundary, interface, mesh])?.into_any())
}

/// `chains_of(frame_faces, cycles, layout, facts, lattice_alpha)` of the contours: the oracle's `HALF_EDGE_SHARED_IN_ONE_DIRECTION` and an exhaustion are declined.
pub(crate) fn chains_of(source: &SilInput) -> Read<(Vec<Chain>, Vec<Chain>)> {
    match chains_of_cycles(source) {
        Ok(found) => Ok(found),
        Err(SilError::HalfEdgeShared(..)) => unsupported("HALF_EDGE_SHARED_IN_ONE_DIRECTION: the oracle names it"),
        Err(SilError::Exhausted) => unsupported("an exhaustion in chains_of"),
        Err(SilError::Unsupported(text)) => unsupported(text),
    }
}

/// The records of one `assemble_batch` call: the shim's arguments read, then [`records`].
fn assemble<'py>(py: Python<'py>, hot: &Classes, classes: &AssembleClasses, args: &AssembleArgs<'_, 'py>) -> Read<Bound<'py, PyAny>> {
    let pool = &hot.pool;
    let frames = read_frames(args.frames, args.edge_faces)?;
    let mut keys = Keys::new();
    let cycles = read_cycles(py, args.cycles, &mut keys)?;
    if cycles.len() != frames.len() {
        return unsupported("cycles and frame faces of different lengths");
    }
    let vertex_cycles = if args.vertex_cycles.is_none() { None } else { Some(read_cycles(py, args.vertex_cycles, &mut keys)?) };
    let polygon_objects = sequence(args.polygons, "polygons")?;
    let mut polygons: Vec<Vec<Vec<Key>>> = Vec::with_capacity(polygon_objects.len());
    for face in &polygon_objects {
        let mut rings = Vec::new();
        for ring in sequence(face, "the polygons of a face")? {
            let mut found = Vec::new();
            for key in sequence(&ring, "a polygon")? {
                found.push(keys.key(py, &key)?);
            }
            rings.push(found);
        }
        polygons.push(rings);
    }
    let mut position_rows = Vec::new();
    for (key, value) in exact_dict(args.positions, "positions")?.iter() {
        position_rows.push((keys.key(py, &key)?, value));
    }
    let mut fact_order: Vec<(u32, Key)> = Vec::new();
    let mut facts: FactMap = HashMap::default();
    let (physical, uv, _freeze_geometry) = split_uv_facts(args.facts)?;
    for (slot, value) in exact_dict(&physical, "facts")?.iter() {
        let Ok(slot) = slot.cast_exact::<PyTuple>() else {
            return unsupported("a fact slot is not a tuple");
        };
        if slot.len() != 2 {
            return unsupported("a fact slot is not (region, key)");
        }
        let region = small_int(&slot.get_item(0)?, "a fact region")?;
        let key = keys.key(py, &slot.get_item(1)?)?;
        facts.insert((region, key), pair_of(pool, &value, "a fact")?);
        fact_order.push((region, key));
    }
    let uv_numerators = uv.as_ref().map(|value| read_fact_table(py, pool, value, &mut keys)).transpose()?;
    let mut merged: HashMap<(u32, Vec<Key>), Vec<usize>, FxBuild> = HashMap::default();
    if !args.merged.is_none() {
        for (slot, others) in exact_dict(args.merged, "merged_frames")?.iter() {
            let items = sequence(&slot, "a merged slot")?;
            if items.len() != 2 {
                return unsupported("a merged slot is not (face, polygon)");
            }
            let index = small_int(&items[0], "a merged face")?;
            let mut ring = Vec::new();
            for key in sequence(&items[1], "a merged polygon")? {
                ring.push(keys.key(py, &key)?);
            }
            let mut found = Vec::new();
            for other in sequence(&others, "the other merged faces")? {
                let other = small_int(&other, "a merged face")? as usize;
                if other >= frames.len() {
                    return unsupported("a merged face beyond the frame faces (the oracle raises IndexError)");
                }
                found.push(other);
            }
            merged.insert((index, ring), found);
        }
    }
    let alpha = rat_of(pool, args.lattice_alpha, "lattice_alpha")?;
    if alpha.is_zero() {
        return unsupported("lattice_alpha is zero");
    }
    let inverse_alpha = Rat::one().div(&alpha).map_err(|_| Fail::Unsupported("lattice_alpha is zero".to_string()))?;
    if !args.scale.is_exact_instance_of::<PyInt>() {
        return unsupported("the scale is not an int");
    }
    let scale: IBig = ibig_from_int(args.scale)?;
    let mark = args.mark.as_bytes();
    let frame_regions: Vec<u32> = frames.iter().map(|frame| frame.region).collect();
    let chains = if args.chains.is_none() {
        let (keys, cycles, frame_regions, facts, uv_numerators, inverse_alpha) = (&keys, &cycles, &frame_regions, &facts, &uv_numerators, &inverse_alpha);
        let cut_pairs = args.cut_pairs;
        Chains::Compute(Box::new(move || {
            let mut cut_pairs_set = std::collections::HashSet::<(u32, u32), FxBuild>::default();
            for pair in sequence(cut_pairs, "cut_pairs")? {
                let items = sequence(&pair, "a cut pair")?;
                if items.len() != 2 {
                    return unsupported("a cut pair is not two regions");
                }
                let (a, b) = (small_int(&items[0], "a cut region")?, small_int(&items[1], "a cut region")?);
                cut_pairs_set.insert((a.min(b), a.max(b)));
            }
            let count = keys.bytes.len();
            let source = SilInput {
                rank: keys.ranks(),
                place: keys.places(mark),
                polygons: Vec::new(),
                cycles: cycles.clone(),
                regions: frame_regions.clone(),
                cut_pairs: cut_pairs_set,
                positions: vec![None; count],
                points: vec![None; count],
                facts: facts.clone(),
                uv_facts: uv_numerators.clone(),
                freeze_geometry: false,
                front: SqrtSum::rational(&alpha),
                inverse_alpha: inverse_alpha.clone(),
                uv_slide: Rat::zero(),
                // never read: `chains_of_cycles` reads no budget (the silhouette that judges chords takes the request's own, CHORD_BUDGET_FROM_OFFSET_V1)
                chord_budget: Rat::zero(),
                reverse: false,
                free: vec![false; count],
                free_any: false,
            };
            chains_of(&source)
        }))
    } else {
        let items = sequence(args.chains, "chains")?;
        if items.len() != 2 {
            return unsupported("chains is not (boundary, interface)");
        }
        Chains::Given(items[0].clone(), items[1].clone())
    };
    let input = Assembly {
        frames,
        cycles: &cycles,
        vertex_cycles: vertex_cycles.as_deref(),
        polygons: &polygons,
        positions: &position_rows,
        fact_order: &fact_order,
        facts: &facts,
        uv: uv_numerators.as_ref(),
        merged: &merged,
        inverse_alpha: &inverse_alpha,
        scale: &scale,
        mark,
        material: args.material,
        capture_mesh: args.capture_mesh,
    };
    records(py, classes, &keys, input, chains)
}

impl Host {
    /// One `assemble_batch` (see the module note): `Ok(records)` or `Err(why the port declined)`.
    pub fn assemble<'py>(&self, py: Python<'py>, args: &AssembleArgs<'_, 'py>) -> PyResult<Result<Bound<'py, PyAny>, String>> {
        let hot = self.classes()?;
        let Some(classes) = self.assemble.as_ref() else {
            return Err(PyRuntimeError::new_err("cftuv_native: the assemble classes were not bound (`bind_assemble`)"));
        };
        let outcome = catch_unwind(AssertUnwindSafe(|| assemble(py, hot, classes, args))).map_err(|panic| PyRuntimeError::new_err(format!("Session.hot_assemble: native panic: {}", crate::panic_message(&panic))))?;
        match outcome {
            Ok(found) => Ok(Ok(found)),
            Err(Fail::Py(error)) => Err(error),
            Err(Fail::Unsupported(text)) => Ok(Err(text)),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::blank;

    #[test]
    fn blank_is_what_python_strip_empties() {
        assert!(blank(""));
        assert!(blank(" \t\n\u{1c}\u{1f}\u{a0}\u{2003}"));
        assert!(!blank(" a "));
        assert!(!blank("face:0"));
    }
}
