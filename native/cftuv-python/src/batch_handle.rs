//! BATCH_HANDLE_NATIVE_V1: the records of a fused tail (`shaped_tail.rs`) kept as native rows behind an opaque handle. The tail took every decline of the records
//! already ([`collect`](crate::assemble_hot::collect)); the Python records - `(vertices, faces, station facts, regions, boundary chains, interface chains)` - are
//! built once, when something outside the native readers asks for them (`records`), and they are the objects the records of the call always were (values,
//! sharing, order: [`project`]). The readers of the worker read the rows instead: `batch_checks.rs` (validation, audit, structure), `certificate.rs` (the arrays of the
//! drag certificate) and `domain_view.rs` (the view, with the resident mesh the tail captured). The other answers a reader asks of every batch - the counts, the
//! shape counters, the sorted keys and the mesh - come with the handle out of the tail's own crossing when the shim asks (`facts`, TAIL_READERS_NATIVE_V1).

use std::collections::{HashMap, HashSet};
use std::sync::{Arc, OnceLock};

use pyo3::exceptions::PyRuntimeError;
use pyo3::prelude::*;
use pyo3::types::{PyList, PyString, PyTuple};

use cftuv_canon::fxhash::FxBuild;
use cftuv_silhouette::silhouette::Key;

use crate::assemble_hot::{project, AssembleClasses, BatchObjects, BatchRows, ChainRecords, KeyStrings};
use crate::domain_view::MaterializedMesh;
use crate::materialize_hot::Fail;

/// A vertex as the handle gives it out in key order: its text, its text object and its position.
type SortedRow<'a> = (&'a str, &'a Py<PyString>, &'a Py<PyAny>);

/// The rows of one batch, the class table they are built with, the mesh of the view (when the call captured it) and the records once built.
#[pyclass(frozen, module = "cftuv_native._core")]
pub struct BatchHandle {
    pub(crate) rows: BatchRows,
    /// The objects the records hold as they were handed over (the lifted positions, the station models, the material, given chains).
    pub(crate) objects: BatchObjects,
    pub(crate) classes: Arc<AssembleClasses>,
    pub(crate) mesh: Option<Py<MaterializedMesh>>,
    records: OnceLock<Py<PyTuple>>,
    strings: OnceLock<KeyStrings>,
}

impl BatchHandle {
    pub(crate) fn new(rows: BatchRows, objects: BatchObjects, classes: Arc<AssembleClasses>, mesh: Option<Py<MaterializedMesh>>) -> Self {
        BatchHandle { rows, objects, classes, mesh, records: OnceLock::new(), strings: OnceLock::new() }
    }

    /// The text object of each vertex key, made once: the keys the handle gives out (`sorted_keys`, `sorted_positions`) and the `VertexKey` values of the
    /// records are these objects, so whatever read the keys before the records were built shares them with the records, as it shared the records' own.
    fn key_strings(&self, py: Python<'_>) -> PyResult<&KeyStrings> {
        if let Some(found) = self.strings.get() {
            return Ok(found);
        }
        let mut made = KeyStrings::default();
        for vertex in &self.rows.vertices {
            let text = self.rows.text(vertex.key).map_err(failed)?;
            made.entry(vertex.key).or_insert_with(|| PyString::new(py, text).unbind());
        }
        Ok(self.strings.get_or_init(move || made))
    }

    /// `(text, text object, position)` of each vertex, in the order of the texts (code point order is UTF-8 byte order).
    fn sorted_rows(&self, py: Python<'_>) -> PyResult<Vec<SortedRow<'_>>> {
        let strings = self.key_strings(py)?;
        let mut rows = Vec::with_capacity(self.rows.vertices.len());
        for vertex in &self.rows.vertices {
            rows.push((self.rows.text(vertex.key).map_err(failed)?, &strings[&vertex.key], &self.objects.positions[vertex.position]));
        }
        rows.sort_unstable_by(|a, b| a.0.cmp(b.0));
        Ok(rows)
    }

    /// TAIL_READERS_NATIVE_V1: what the worker's readers ask of a handle besides the checks and the view, answered by the tail in its own crossing -
    /// `(faces, vertices, shape counts | None, sorted keys, mesh | None)`, the answers of `counts`, `shape_counts`, `sorted_keys` (a tuple) and `mesh`.
    pub(crate) fn facts<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyTuple>> {
        let (faces, vertices) = self.counts();
        let shape = self.shape_counts(py)?;
        let keys = PyTuple::new(py, self.sorted_rows(py)?.into_iter().map(|(_, string, _)| string.bind(py)))?;
        (faces, vertices, shape, keys, self.mesh(py)).into_pyobject(py)
    }
}

fn failed(error: impl Into<Fail>) -> PyErr {
    match error.into() {
        Fail::Py(error) => error,
        Fail::Unsupported(text) => PyRuntimeError::new_err(format!("cftuv_native: the rows of a batch handle do not hold its records: {text}")),
    }
}

#[pymethods]
impl BatchHandle {
    /// `(vertices, faces, station facts, regions, boundary chains, interface chains)`: built at the first call, the same objects on every call after it.
    fn records<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyTuple>> {
        if let Some(found) = self.records.get() {
            return Ok(found.bind(py).clone());
        }
        let strings = self.key_strings(py)?;
        let built = PyTuple::new(py, project(py, &self.classes, &self.rows, &self.objects, Some(strings)).map_err(failed)?)?;
        // a concurrent first call (the projection runs Python code) keeps the first tuple set; both return it
        let _ = self.records.set(built.clone().unbind());
        Ok(self.records.get().map_or(built, |found| found.bind(py).clone()))
    }

    /// Whether the records were built.
    fn built(&self) -> bool {
        self.records.get().is_some()
    }

    /// `(faces, vertices)`: the numbers of the records, without building them.
    fn counts(&self) -> (usize, usize) {
        (self.rows.faces.len(), self.rows.vertices.len())
    }

    /// What `audit.batch_shape_counters` counts of the records, in its order - triangles (the sum of `n - 2`), faces, quads, vertices, regions, station facts, the
    /// facts of the station model `CONSTANT_PHYSICAL_ENDPOINT_S`, boundary chains, interface chains - without building them. `None` when the rows do not prove each
    /// row one element of its frozenset (two vertices of one key, two facts of one region and key, two regions of one number): the caller counts the records.
    fn shape_counts(&self, py: Python<'_>) -> PyResult<Option<[i64; 9]>> {
        let rows = &self.rows;
        // a key is one text (the keys of the call are interned), so distinct keys are distinct records, and so are distinct (region, key) and region numbers
        let mut vertices: HashSet<Key, FxBuild> = HashSet::default();
        if !rows.vertices.iter().all(|vertex| vertices.insert(vertex.key)) {
            return Ok(None);
        }
        let mut stations: HashSet<(u32, Key), FxBuild> = HashSet::default();
        if !rows.stations.iter().all(|station| stations.insert((station.region, station.key))) {
            return Ok(None);
        }
        let mut regions: HashSet<u32, FxBuild> = HashSet::default();
        if !rows.region_rows().iter().all(|(region, _)| regions.insert(*region)) {
            return Ok(None);
        }
        let triangles = rows.faces.iter().map(|face| face.ring.len() as i64 - 2).sum();
        let quads = rows.faces.iter().filter(|face| face.ring.len() == 4).count();
        // the station model of a fact is the one of the last frame face of its region (`project`); `fact.station_model_id.value == "..."`, as the oracle compares
        let mut constant: HashMap<usize, bool, FxBuild> = HashMap::default();
        let mut constant_s = 0i64;
        for station in &rows.stations {
            let found = match constant.get(&station.last) {
                Some(found) => *found,
                None => {
                    let found = self.objects.station_models[station.last].bind(py).getattr("value")?.eq("CONSTANT_PHYSICAL_ENDPOINT_S")?;
                    constant.insert(station.last, found);
                    found
                }
            };
            constant_s += i64::from(found);
        }
        let (boundary, interface) = match &rows.chains {
            ChainRecords::Given => {
                let (boundary, interface) = self.objects.given()?;
                (boundary.bind(py).len()?, interface.bind(py).len()?)
            }
            ChainRecords::Rows(boundary, interface) => (rows.chain_count(boundary), rows.chain_count(interface)),
        };
        let count = |value: usize| value as i64;
        Ok(Some([
            triangles,
            count(rows.faces.len()),
            count(quads),
            count(rows.vertices.len()),
            count(rows.region_rows().len()),
            count(rows.stations.len()),
            constant_s,
            count(boundary),
            count(interface),
        ]))
    }

    /// The vertex keys in the order of `sorted(batch.vertices, key=lambda item: item.vert_key.value)`.
    fn sorted_keys<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyList>> {
        PyList::new(py, self.sorted_rows(py)?.into_iter().map(|(_, string, _)| string.bind(py)))
    }

    /// `[(key, position), ...]` of the vertices in the order of their keys (`position` is the record's object).
    fn sorted_positions<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyList>> {
        let rows = self.sorted_rows(py)?;
        let items: Vec<Bound<'py, PyTuple>> = rows.into_iter().map(|(_, string, position)| (string.bind(py), position.bind(py)).into_pyobject(py)).collect::<PyResult<_>>()?;
        PyList::new(py, items)
    }

    /// The mesh of the view the call captured (`None`: not captured).
    fn mesh(&self, py: Python<'_>) -> Option<Py<MaterializedMesh>> {
        self.mesh.as_ref().map(|mesh| mesh.clone_ref(py))
    }
}
