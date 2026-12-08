//! `assemble.assemble_batch` behind the persistent session (the ASSEMBLE stage of the materializer): every record of the batch but the diagnostics, the contract
//! versions and the batch itself, which the shim adds (`materialize_hot_op.assemble_batch`).
//!
//! The oracle builds frozen `slots` dataclasses through their `__init__`; here they are built through the slot layout the shim's class table names (`Raw` where the
//! probe confirms it, the generic setter otherwise), with the values the `__post_init__` of the oracle would accept checked first: an id text that `str.strip`
//! empties, a face of fewer than three vertices, a UV that is not finite. Such an input, a key missing from a table (the oracle's `KeyError`) or the oracle's
//! `HALF_EDGE_SHARED_IN_ONE_DIRECTION` of `chains_of` is declined: nothing is built and the shim runs the oracle on the same input. No exact work, no budget, no memory.
//!
//! ASSEMBLE_ROWS_V1 (TICK-1 B3e): the checks and the rows are the pyo3-free core `cftuv_tick::assemble::collect`; this file reads the shim's arguments, keeps
//! the objects the records hold as they were handed over (the lifted positions, the station models, the material, chains given as frozensets: [`BatchObjects`])
//! and builds the Python records from the rows ([`project`]).

use std::collections::{BTreeSet, HashMap};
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
use cftuv_silhouette::silhouette::{Chain, Key, SilInput};
use cftuv_tick::assemble::{self as core, blank, blank_id, union, ChainRows, Positions, BOUNDARY_CHAIN, BOUNDARY_ID, CHAIN_USE, COORDINATE, FACE, INTERFACE_CHAIN, INTERFACE_ID, LINEAGE, LOCATION, PHYSICAL_EDGE, PROVENANCE, REGION, SOURCE_FACE, STATION_FACT, UV_FACT, VERTEX};

pub(crate) use cftuv_tick::assemble::{Assembly, BatchRows, ChainRecords, FactMap, Frame, CLASS_NAMES, CLAIM_ID, FACE_ID, REGION_ID, STATION_ID, UV_POINT, VERTEX_KEY};

use crate::materialize_hot::{exact_dict, pair_of, rat_of, read_fact_table, sequence, small_int, split_uv_facts, unsupported, Classes, Fail, Host, Keys, Read};
use crate::pyobj::{alloc, ibig_from_int, note_attr_build, set_slot, Raw, SlotMode};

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

/// The frame faces of the records and, by the same index, their station models (objects the records hold as they are).
pub(crate) fn read_frames<'py>(frames: &Bound<'py, PyAny>, edge_faces: &Bound<'py, PyAny>) -> Read<(Vec<Frame>, Vec<Py<PyAny>>)> {
    let edge_faces = exact_dict(edge_faces, "edge_faces")?;
    let mut found = Vec::new();
    let mut models = Vec::new();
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
        });
        models.push(items[6].clone().unbind());
    }
    Ok((found, models))
}

/// `(key, ...)` of the first items of every cycle (the vertex cycles are cycles of `(key, point)` as well).
pub(crate) fn read_cycles<'a, 'py>(py: Python<'py>, object: &Bound<'py, PyAny>, keys: &mut Keys<'py>) -> Read<Vec<Vec<Key>>> {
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

/// The chains of one `assemble_batch` call: handed back as they are (`(boundary, interface)` frozensets), or `chains_of` of the contours, computed where the
/// oracle computes them (after the station facts). The rows a silhouette pass made are the fused tail's (`cftuv_tick::shaped`).
pub(crate) enum Chains<'r, 'py> {
    Given(Bound<'py, PyAny>, Bound<'py, PyAny>),
    Compute(Box<dyn FnOnce() -> Read<ChainRows> + 'r>),
}

/// The objects the records hold as they were handed over, by the places the rows name: the lifted position of each vertex row (`VertexRow::position`), the station
/// model of each frame face, the material, and the chains when they were given as frozensets (`ChainRecords::Given`).
pub(crate) struct BatchObjects {
    pub(crate) positions: Vec<Py<PyAny>>,
    pub(crate) station_models: Vec<Py<PyAny>>,
    pub(crate) material: Py<PyAny>,
    pub(crate) given: Option<(Py<PyAny>, Py<PyAny>)>,
}

impl BatchObjects {
    /// The chains given as frozensets (`ChainRecords::Given`); the rows of a batch name them only when they were given.
    pub(crate) fn given(&self) -> PyResult<(&Py<PyAny>, &Py<PyAny>)> {
        match &self.given {
            Some((boundary, interface)) => Ok((boundary, interface)),
            None => Err(PyRuntimeError::new_err("cftuv_native: the rows of a batch name given chains its objects do not hold")),
        }
    }
}

/// The lifted positions of the shim, in the order of their dict: their coordinates read as the mesh of the view reads them (three `getattr` and `float(...)`).
pub(crate) struct PyPositions<'r, 'py> {
    pub(crate) rows: &'r [(Key, Bound<'py, PyAny>)],
}

impl Positions for PyPositions<'_, '_> {
    type Error = Fail;

    fn len(&self) -> usize {
        self.rows.len()
    }

    fn key(&self, at: usize) -> Key {
        self.rows[at].0
    }

    fn read(&mut self, at: usize) -> Read<([f64; 3], bool)> {
        let point = &self.rows[at].1;
        let x = point.getattr("x")?;
        let first: f64 = x.extract()?;
        let y = point.getattr("y")?;
        let second: f64 = y.extract()?;
        let z = point.getattr("z")?;
        let third: f64 = z.extract()?;
        let exact = x.is_exact_instance_of::<PyFloat>() && y.is_exact_instance_of::<PyFloat>() && z.is_exact_instance_of::<PyFloat>();
        Ok(([first, second, third], exact))
    }
}

/// What the edge hands to the core besides the core's own input: the lifted positions (`(key, position)` in the order of the dict), the station models of the frame
/// faces and the material.
pub(crate) struct EdgeObjects<'r, 'py> {
    pub(crate) positions: &'r [(Key, Bound<'py, PyAny>)],
    pub(crate) station_models: Vec<Py<PyAny>>,
    pub(crate) material: &'r Bound<'py, PyAny>,
}

/// Every check the records make and the rows they are built from (the core, `cftuv_tick::assemble::collect`), the objects the records hold, and the mesh of the view
/// when `capture_mesh`.
pub(crate) fn collect(keys: &Keys<'_>, input: Assembly<'_>, objects: EdgeObjects<'_, '_>, chains: Chains<'_, '_>) -> Read<(BatchRows, BatchObjects, Option<crate::domain_view::MaterializedMesh>)> {
    let (chains, given) = match chains {
        Chains::Given(boundary, interface) => (core::Chains::Given, Some((boundary.unbind(), interface.unbind()))),
        Chains::Compute(compute) => (core::Chains::Compute(compute), None),
    };
    let mut positions = PyPositions { rows: objects.positions };
    let (rows, mesh) = core::collect(&keys.table, input, &mut positions, chains)?;
    let kept = BatchObjects {
        positions: objects.positions.iter().map(|(_, position)| position.clone().unbind()).collect(),
        station_models: objects.station_models,
        material: objects.material.clone().unbind(),
        given,
    };
    Ok((rows, kept, mesh.map(crate::domain_view::MaterializedMesh::from)))
}

/// The records of rows already collected: `(vertices, faces, station facts, regions, boundary chains, interface chains, mesh or None)`.
pub(crate) fn records_of<'py>(py: Python<'py>, classes: &AssembleClasses, rows: &BatchRows, kept: &BatchObjects, mesh: Option<crate::domain_view::MaterializedMesh>) -> Read<Bound<'py, PyAny>> {
    let [vertices, faces, station_facts, regions, boundary, interface] = project(py, classes, rows, kept, None)?;
    let mesh = match mesh {
        Some(mesh) => Py::new(py, mesh)?.into_bound(py).into_any(),
        None => py.None().into_bound(py),
    };
    Ok(PyTuple::new(py, [vertices, faces, station_facts, regions, boundary, interface, mesh])?.into_any())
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

/// The records of the rows: `(vertices, faces, station facts, regions, boundary chains, interface chains)`, built in the order the records always were (the same
/// objects shared: one id per `(class, text)`, one provenance per frame face and per set of holders, one UV fact per slot, one lineage per region).
pub(crate) fn project<'py>(py: Python<'py>, classes: &AssembleClasses, rows: &BatchRows, objects: &BatchObjects, strings: Option<&KeyStrings>) -> Read<[Bound<'py, PyAny>; 6]> {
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
        vertices.push(builder.make(VERTEX, vec![vertex_key, objects.positions[vertex.position].bind(py).clone(), location, provenance])?);
    }

    // regions
    let material = objects.material.bind(py);
    let mut regions = Vec::with_capacity(rows.regions().len());
    for (region, members) in rows.regions() {
        let last = rows.region_last(*region).ok_or_else(|| Fail::Unsupported("a region without a last frame face".into()))?;
        let region_id = builder.id(REGION_ID, &format!("region:{region}"))?;
        let claim_id = builder.id(CLAIM_ID, &format!("claim:{}", frames[last].claim))?;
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
            objects.station_models[station.last].bind(py).clone(),
            lineage,
        ];
        station_facts.push(builder.make(STATION_FACT, values)?);
    }

    // chains
    let (boundary, interface) = match &rows.chains {
        ChainRecords::Given => {
            let (boundary, interface) = objects.given()?;
            (boundary.bind(py).clone(), interface.bind(py).clone())
        }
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
pub(crate) fn records<'py>(py: Python<'py>, classes: &AssembleClasses, keys: &Keys<'py>, input: Assembly<'_>, objects: EdgeObjects<'_, 'py>, chains: Chains<'_, 'py>) -> Read<Bound<'py, PyAny>> {
    let (rows, kept, mesh) = collect(keys, input, objects, chains)?;
    records_of(py, classes, &rows, &kept, mesh)
}

/// `chains_of(frame_faces, cycles, layout, facts, lattice_alpha)` of the contours (the core's: the oracle's `HALF_EDGE_SHARED_IN_ONE_DIRECTION` and an exhaustion are
/// declined).
pub(crate) fn chains_of(source: &SilInput) -> Read<ChainRows> {
    Ok(core::chains_of(source)?)
}

/// The records of one `assemble_batch` call: the shim's arguments read, then [`records`].
fn assemble<'py>(py: Python<'py>, hot: &Classes, classes: &AssembleClasses, args: &AssembleArgs<'_, 'py>) -> Read<Bound<'py, PyAny>> {
    let pool = &hot.pool;
    let (frames, station_models) = read_frames(args.frames, args.edge_faces)?;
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
    let mark_text = args.mark;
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
            let count = keys.len();
            let source = SilInput {
                rank: keys.ranks(),
                place: keys.places(mark_text),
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
        fact_order: &fact_order,
        facts: &facts,
        uv: uv_numerators.as_ref(),
        merged: &merged,
        inverse_alpha: &inverse_alpha,
        scale: &scale,
        mark,
        capture_mesh: args.capture_mesh,
    };
    let objects = EdgeObjects { positions: &position_rows, station_models, material: args.material };
    records(py, classes, &keys, input, objects, chains)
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
