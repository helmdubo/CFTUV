//! VIEW_BYTES_NATIVE_V1: the bytes of the view of a materialized domain, `envelope_view_bytes.encode_view(build_domain_view(result), structure_token(view))`,
//! read from the batch in one pass (the host's Python is the oracle, its digest is pinned by `tests/test_native_domain_view.py`).
//!
//! The answer is the oracle's bytes or the text of a decline (a `str`): every view the oracle would refuse to the writer (`ADAPTER_*`: empty batch, normal
//! missing or opposing the source, a value that is not finite, a face vertex missing), every value the encoder would not repeat exactly (a number that is not a
//! `float`, an index past `uint32`, a text that is not a `str`) and every input the port does not read like Python (an ownership claim whose ordinal is not plain
//! digits, a reference whose `repr` is not plain ASCII, a chain name without `:`) is declined: the oracle then answers, as it did. A Python error met while
//! reading is a decline too (nothing was written).
//!
//! TICK-1: this file READS the batch objects into `cftuv_tick::view::ViewInput`; the view itself (checks, seams, walls, the structure token and the bytes) is
//! the pyo3-free core `cftuv_tick::view::view_bytes`, which the tick calls on its own rows. The token's BLAKE2b is the core's (`cftuv_tick::blake2b`).

use std::collections::{BTreeSet, HashMap};

use cftuv_canon::fxhash::FxBuild;
use pyo3::prelude::*;
use pyo3::types::{PyBytes, PyDict, PyFloat, PyFrozenSet, PyInt, PyList, PyString, PyTuple};

use cftuv_tick::view::{view_bytes, KeyedFace, ViewFaces, ViewInput};

use crate::assemble_hot::ChainRecords;
use crate::batch_handle::BatchHandle;

pub(crate) use cftuv_tick::view::ViewVertex as Vertex;

enum Fail {
    Decline(String),
    Py(PyErr),
}

impl From<PyErr> for Fail {
    fn from(error: PyErr) -> Fail {
        Fail::Py(error)
    }
}

type Read<T> = Result<T, Fail>;

fn decline<T>(reason: impl Into<String>) -> Read<T> {
    Err(Fail::Decline(reason.into()))
}

fn exact_float(value: &Bound<'_, PyAny>, what: &str) -> Read<f64> {
    match value.cast_exact::<PyFloat>() {
        Ok(number) => Ok(number.value()),
        Err(_) => decline(format!("{what} is not a float")),
    }
}

/// A number of the source normal (`float` or `int`, as Python multiplies it).
fn number(value: &Bound<'_, PyAny>, what: &str) -> Read<f64> {
    if let Ok(found) = value.cast_exact::<PyFloat>() {
        return Ok(found.value());
    }
    if value.cast_exact::<PyInt>().is_ok() {
        if let Ok(small) = value.extract::<i64>() {
            if small.unsigned_abs() <= (1u64 << 53) {
                return Ok(small as f64);
            }
        }
    }
    decline(format!("{what} is not a float or a small int"))
}

fn text(value: &Bound<'_, PyAny>, what: &str) -> Read<String> {
    match value.cast_exact::<PyString>() {
        Ok(found) => Ok(found.to_str()?.to_string()),
        Err(_) => decline(format!("{what} is not a str")),
    }
}

fn items<'py>(value: &Bound<'py, PyAny>, what: &str) -> Read<Vec<Bound<'py, PyAny>>> {
    if let Ok(tuple) = value.cast_exact::<PyTuple>() {
        return Ok(tuple.iter().collect());
    }
    if let Ok(list) = value.cast_exact::<PyList>() {
        return Ok(list.iter().collect());
    }
    if value.cast_exact::<PyFrozenSet>().is_ok() {
        // the order of the oracle's own iteration of the same object
        let mut found = Vec::new();
        for item in value.try_iter()? {
            found.push(item?);
        }
        return Ok(found);
    }
    decline(format!("{what} is not a tuple, a list or a frozenset"))
}

/// `value.value` of an id record, as a `str`.
fn id_text(py: Python<'_>, record: &Bound<'_, PyAny>, what: &str) -> Read<String> {
    text(&record.getattr(pyo3::intern!(py, "value"))?, what)
}

/// Values captured before GeometryBatch contract objects are projected.
#[pyclass(frozen, module = "cftuv_native._core")]
#[derive(Default)]
pub struct MaterializedMesh {
    pub(crate) vertices: Vec<Vertex>,
    pub(crate) faces: Vec<Vec<u32>>,
    pub(crate) uvs: Vec<f64>,
    pub(crate) owners: Vec<i64>,
}

impl From<cftuv_tick::assemble::Mesh> for MaterializedMesh {
    fn from(mesh: cftuv_tick::assemble::Mesh) -> MaterializedMesh {
        let cftuv_tick::assemble::Mesh { vertices, faces, uvs, owners } = mesh;
        MaterializedMesh { vertices, faces, uvs, owners }
    }
}

/// The plane normal, the offset normals by key and the source normal the plane must not oppose (`None`: no check).
type Normals = ([f64; 3], HashMap<String, [f64; 3], FxBuild>, Option<[f64; 3]>);

fn read_normals<'py>(normal: &Bound<'py, PyAny>, vertex_normals: &Bound<'py, PyAny>, source_normal: &Bound<'py, PyAny>) -> Read<Normals> {
    if normal.is_none() {
        return decline("the plane normal is absent (ADAPTER_NORMAL_MISSING)");
    }
    let normal_items = items(normal, "the plane normal")?;
    if normal_items.len() != 3 {
        return decline("the plane normal is not three numbers");
    }
    let plane = [exact_float(&normal_items[0], "the plane normal")?, exact_float(&normal_items[1], "the plane normal")?, exact_float(&normal_items[2], "the plane normal")?];
    if !plane.iter().all(|value| value.is_finite()) {
        return decline("the plane normal is not finite (ADAPTER_NORMAL_MISSING)");
    }
    // `dict(getattr(result, "vertex_normals", ()) or ())`
    let mut shifts: HashMap<String, [f64; 3], FxBuild> = HashMap::default();
    let pairs: Vec<(Bound<'py, PyAny>, Bound<'py, PyAny>)> = if vertex_normals.is_none() {
        Vec::new()
    } else if let Ok(dict) = vertex_normals.cast_exact::<PyDict>() {
        dict.iter().collect()
    } else {
        let mut found = Vec::new();
        for pair in items(vertex_normals, "the vertex normals")? {
            let pair = items(&pair, "a vertex normal")?;
            if pair.len() != 2 {
                return decline("a vertex normal is not a (key, normal) pair");
            }
            found.push((pair[0].clone(), pair[1].clone()));
        }
        found
    };
    for (key, value) in &pairs {
        let row = items(value, "a vertex normal")?;
        if row.len() != 3 {
            return decline("a vertex normal is not three numbers");
        }
        shifts.insert(text(key, "a vertex normal key")?, [exact_float(&row[0], "a vertex normal")?, exact_float(&row[1], "a vertex normal")?, exact_float(&row[2], "a vertex normal")?]);
    }
    let mut source = None;
    if !source_normal.is_none() && shifts.is_empty() {
        let found = items(source_normal, "the source normal")?;
        let mut truthy = false;
        for item in &found {
            truthy |= item.is_truthy()?;
        }
        if truthy {
            if found.len() != 3 {
                return decline("the source normal is not three numbers");
            }
            let checked = [number(&found[0], "the source normal")?, number(&found[1], "the source normal")?, number(&found[2], "the source normal")?];
            let dot = plane[0] * checked[0] + plane[1] * checked[1] + plane[2] * checked[2];
            #[allow(clippy::neg_cmp_op_on_partial_ord)] // a NaN opposes too, as in the reference
            if !(dot > 0.0) {
                return decline("the plane normal opposes the source (ADAPTER_NORMAL_OPPOSES_SOURCE)");
            }
            source = Some(checked);
        }
    }
    Ok((plane, shifts, source))
}

fn read_vertices(py: Python<'_>, vertex_objects: &[Bound<'_, PyAny>]) -> Read<Vec<Vertex>> {
    let mut vertices = Vec::with_capacity(vertex_objects.len());
    for vertex in vertex_objects {
        let key = id_text(py, &vertex.getattr(pyo3::intern!(py, "vert_key"))?, "a vertex key")?;
        let point = vertex.getattr(pyo3::intern!(py, "position"))?;
        let position = [
            exact_float(&point.getattr(pyo3::intern!(py, "x"))?, "a vertex position")?,
            exact_float(&point.getattr(pyo3::intern!(py, "y"))?, "a vertex position")?,
            exact_float(&point.getattr(pyo3::intern!(py, "z"))?, "a vertex position")?,
        ];
        let reference = match vertex.getattr_opt(pyo3::intern!(py, "semantic_location_ref"))? {
            None => None,
            Some(location) if location.is_none() => None,
            Some(location) => Some(id_text(py, &location, "a vertex reference")?),
        };
        vertices.push(Vertex { key, position, reference });
    }
    vertices.sort_by(|a, b| a.key.cmp(&b.key));
    Ok(vertices)
}

fn read_faces(py: Python<'_>, face_objects: &[Bound<'_, PyAny>]) -> Read<Vec<KeyedFace>> {
    let mut faces = Vec::with_capacity(face_objects.len());
    for face in face_objects {
        let mut ring = Vec::new();
        for key in items(&face.getattr(pyo3::intern!(py, "ordered_vert_keys"))?, "a face loop")? {
            ring.push(id_text(py, &key, "a face vertex key")?);
        }
        let mut uvs = Vec::new();
        for fact in items(&face.getattr(pyo3::intern!(py, "uv_facts"))?, "the UV facts of a face")? {
            let uv = fact.getattr(pyo3::intern!(py, "uv"))?;
            uvs.push([exact_float(&uv.getattr(pyo3::intern!(py, "u"))?, "a UV")?, exact_float(&uv.getattr(pyo3::intern!(py, "v"))?, "a UV")?]);
        }
        let claim = id_text(py, &face.getattr(pyo3::intern!(py, "ownership_claim_id"))?, "an ownership claim")?;
        faces.push(KeyedFace { ring, uvs, claim });
    }
    Ok(faces)
}

/// `(interface chain keys, (boundary chain name, keys))`: from the handle's rows, from the chains the handle was given, or from the batch.
type ChainKeys = (Vec<Vec<String>>, Vec<(String, Vec<String>)>);

fn read_chains(py: Python<'_>, batch: &Bound<'_, PyAny>, handle: Option<&BatchHandle>) -> Read<ChainKeys> {
    // BATCH_HANDLE_NATIVE_V1: the chains of the handle's rows as their frozensets hold them; the order of two chains of one name would be the frozenset's
    let rows = handle.and_then(|handle| match &handle.rows.chains {
        ChainRecords::Rows(boundary, interface) => Some((&handle.rows, boundary, interface)),
        ChainRecords::Given => None,
    });
    if let Some((rows, boundary, interface)) = rows {
        let interface = rows.chain_texts(interface).map_err(|_| Fail::Decline("a chain key is not UTF-8".to_string()))?.into_iter().map(|(_id, keys)| keys).collect();
        let chains = rows.chain_texts(boundary).map_err(|_| Fail::Decline("a chain key is not UTF-8".to_string()))?;
        let names: BTreeSet<&str> = chains.iter().map(|(name, _)| name.as_str()).collect();
        if names.len() != chains.len() {
            return decline("two boundary chains of one name (their order is the frozenset's)");
        }
        return Ok((interface, chains));
    }
    let given = match handle {
        Some(handle) if matches!(handle.rows.chains, ChainRecords::Given) => {
            let (boundary, interface) = handle.objects.given()?;
            Some((boundary.bind(py).clone(), interface.bind(py).clone()))
        }
        _ => None,
    };
    let interface_object = match &given {
        Some((_, interface)) => interface.clone(),
        None => batch.getattr(pyo3::intern!(py, "interface_chains"))?,
    };
    let mut interface = Vec::new();
    for chain in interface_object.try_iter()? {
        let mut keys = Vec::new();
        for key in items(&chain?.getattr(pyo3::intern!(py, "ordered_vert_keys"))?, "an interface chain")? {
            keys.push(id_text(py, &key, "an interface chain key")?);
        }
        interface.push(keys);
    }
    let boundary = match &given {
        Some((boundary, _)) => Some(boundary.clone()),
        None => batch.getattr_opt(pyo3::intern!(py, "boundary_chains"))?,
    };
    let mut chains = Vec::new();
    if let Some(boundary) = boundary {
        if boundary.is_truthy()? {
            for chain in boundary.try_iter()? {
                let chain = chain?;
                let name = id_text(py, &chain.getattr(pyo3::intern!(py, "semantic_boundary_id"))?, "a boundary chain name")?;
                let mut keys = Vec::new();
                for key in items(&chain.getattr(pyo3::intern!(py, "ordered_vert_keys"))?, "a boundary chain")? {
                    keys.push(id_text(py, &key, "a boundary chain key")?);
                }
                chains.push((name, keys));
            }
        }
    }
    Ok((interface, chains))
}

#[allow(clippy::too_many_arguments)]
fn build<'py>(
    py: Python<'py>,
    batch: &Bound<'py, PyAny>,
    normal: &Bound<'py, PyAny>,
    vertex_normals: &Bound<'py, PyAny>,
    source_normal: &Bound<'py, PyAny>,
    patch_id: &Bound<'py, PyAny>,
    resident: Option<&MaterializedMesh>,
    handle: Option<&BatchHandle>,
) -> Read<Bound<'py, PyBytes>> {
    let revision = id_text(py, &batch.getattr(pyo3::intern!(py, "source_revision"))?, "the source revision")?;
    let (face_objects, vertex_objects) = if let Some(mesh) = resident {
        if mesh.vertices.is_empty() || mesh.faces.is_empty() {
            return decline("the batch has no faces or no vertices (ADAPTER_EMPTY_BATCH)");
        }
        (Vec::new(), Vec::new())
    } else {
        let faces = items(&batch.getattr(pyo3::intern!(py, "faces"))?, "the faces")?;
        let vertices = items(&batch.getattr(pyo3::intern!(py, "vertices"))?, "the vertices")?;
        if faces.is_empty() || vertices.is_empty() {
            return decline("the batch has no faces or no vertices (ADAPTER_EMPTY_BATCH)");
        }
        (faces, vertices)
    };
    let (plane, shifts, source) = read_normals(normal, vertex_normals, source_normal)?;
    let Ok(patch) = patch_id.cast_exact::<PyInt>() else {
        return decline("the patch id is not an int");
    };
    let Ok(patch) = patch.extract::<i64>() else {
        return decline("the patch id is past int64");
    };
    let read_vertices = read_vertices(py, &vertex_objects)?;
    let keyed = if resident.is_some() { Vec::new() } else { read_faces(py, &face_objects)? };
    let (interface, boundary) = read_chains(py, batch, handle)?;
    let faces = match resident {
        Some(mesh) => ViewFaces::Resident { faces: &mesh.faces, uvs: &mesh.uvs, owners: &mesh.owners },
        None => ViewFaces::Keyed(&keyed),
    };
    let input = ViewInput {
        patch_id: patch,
        revision: &revision,
        plane,
        shifts: &shifts,
        source,
        vertices: resident.map_or(read_vertices.as_slice(), |mesh| mesh.vertices.as_slice()),
        faces,
        interface_chains: &interface,
        boundary_chains: &boundary,
    };
    match view_bytes(&input) {
        Ok(found) => Ok(PyBytes::new(py, &found)),
        Err(reason) => decline(reason),
    }
}

/// The bytes of the view of a materialized domain, or the text of a decline (a `str`).
#[pyfunction(signature=(batch, normal, vertex_normals, source_normal, patch_id, resident=None, handle=None))]
#[allow(clippy::too_many_arguments)]
pub fn domain_view_bytes<'py>(
    py: Python<'py>,
    batch: &Bound<'py, PyAny>,
    normal: &Bound<'py, PyAny>,
    vertex_normals: &Bound<'py, PyAny>,
    source_normal: &Bound<'py, PyAny>,
    patch_id: &Bound<'py, PyAny>,
    resident: Option<&MaterializedMesh>,
    handle: Option<&Bound<'py, BatchHandle>>,
) -> PyResult<Bound<'py, PyAny>> {
    match build(py, batch, normal, vertex_normals, source_normal, patch_id, resident, handle.map(|found| found.get())) {
        Ok(found) => Ok(found.into_any()),
        Err(Fail::Decline(reason)) => Ok(PyString::new(py, &reason).into_any()),
        Err(Fail::Py(error)) => Ok(PyString::new(py, &format!("a Python error while reading: {error}")).into_any()),
    }
}
