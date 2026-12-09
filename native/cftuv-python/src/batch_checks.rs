//! BATCH_READERS_NATIVE_V1: the worker's three readers of a materialized domain's `GeometryBatchV1`, in one pass over the batch:
//!
//! * `validation.validate_geometry_batch` as a PROOF: `True` is "the oracle finds no issue" (every check of the oracle holds), `False` is "not proven" and the
//!   host runs the oracle for the named issues (the port never writes an issue, so it never names one differently);
//! * `materialize.audit.audit_batch`: the fields of `BatchAuditV1` (the same binary64 operations in the same order: the sums are CPython 3.11 left folds);
//! * `materialize.structure.batch_structure`: the digest and the part digests of `StructureSignatureV1` (the same text, the same sha256).
//!
//! The answer is a tuple `(proved clean | None, audit fields | None, (digest, parts) | None)` or the text of a decline (a `str`): every input the oracle would raise on
//! (a missing key, a face with fewer than three corners, a chain name without `:`, no reference normal) and every input the port does not read like Python (a number that
//! is not a `float`, an id whose `value` is not a `str`, a text that is not UTF-8) is declined, and the host's Python answers it, as it did. A Python error met while
//! reading is a decline too. The oracle's sources are pinned by `tests/test_native_batch_checks.py`.

use std::collections::HashMap;

use pyo3::prelude::*;
use pyo3::types::{PyDict, PyFloat, PyList, PyString, PyTuple};
use cftuv_canon::fxhash::FxBuild;

use cftuv_tick::checks::{audit, proved_clean, structure, Batch, Face, Id, Region, Station, Uv};

use crate::batch_handle::BatchHandle;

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


fn float_of(value: &Bound<'_, PyAny>, what: &str) -> Read<f64> {
    match value.cast_exact::<PyFloat>() {
        Ok(number) => Ok(number.value()),
        Err(_) => decline(format!("{what} is not a float")),
    }
}

fn text(value: &Bound<'_, PyAny>, what: &str) -> Read<String> {
    match value.cast_exact::<PyString>() {
        Ok(found) => Ok(found.to_str()?.to_string()),
        Err(_) => decline(format!("{what} is not a str")),
    }
}

fn items<'py>(value: &Bound<'py, PyAny>) -> Read<Vec<Bound<'py, PyAny>>> {
    if let Ok(tuple) = value.cast_exact::<PyTuple>() {
        return Ok(tuple.iter().collect());
    }
    if let Ok(list) = value.cast_exact::<PyList>() {
        return Ok(list.iter().collect());
    }
    let mut found = Vec::new();
    for item in value.try_iter()? {
        found.push(item?);
    }
    Ok(found)
}

fn id_of(py: Python<'_>, record: &Bound<'_, PyAny>, what: &str) -> Read<Id> {
    let value = text(&record.getattr(pyo3::intern!(py, "value"))?, what)?;
    Ok((record.get_type().as_ptr() as usize, value))
}

fn attr_id(py: Python<'_>, owner: &Bound<'_, PyAny>, name: &Bound<'_, PyString>, what: &str) -> Read<Id> {
    id_of(py, &owner.getattr(name)?, what)
}

fn keys_of(py: Python<'_>, owner: &Bound<'_, PyAny>, what: &str) -> Read<Vec<Id>> {
    let mut found = Vec::new();
    for key in items(&owner.getattr(pyo3::intern!(py, "ordered_vert_keys"))?)? {
        found.push(id_of(py, &key, what)?);
    }
    Ok(found)
}

fn triple(value: &Bound<'_, PyAny>, what: &str) -> Read<[f64; 3]> {
    let row = items(value)?;
    if row.len() != 3 {
        return decline(format!("{what} is not three numbers"));
    }
    Ok([float_of(&row[0], what)?, float_of(&row[1], what)?, float_of(&row[2], what)?])
}


fn read_batch(py: Python<'_>, batch: &Bound<'_, PyAny>, schema: &Bound<'_, PyAny>, digest_class: &Bound<'_, PyAny>, positions: bool, diagnostics: bool) -> Read<Batch> {
    let schema_ok = batch.getattr(pyo3::intern!(py, "schema_version"))?.eq(schema)?;
    // `batch.semantic_digest != SemanticDigestValue(batch.semantic_digest.value)` (`check_semantic_digest=False`): unequal only for a digest record of another class
    let declared = batch.getattr(pyo3::intern!(py, "semantic_digest"))?;
    let digest_ok = declared.get_type().is(digest_class) && declared.getattr(pyo3::intern!(py, "value"))?.cast_exact::<PyString>().is_ok();
    let mut vertices = Vec::new();
    for vertex in items(&batch.getattr(pyo3::intern!(py, "vertices"))?)? {
        let key = attr_id(py, &vertex, pyo3::intern!(py, "vert_key"), "a vertex key")?;
        let position = if positions {
            let point = vertex.getattr(pyo3::intern!(py, "position"))?;
            [
                float_of(&point.getattr(pyo3::intern!(py, "x"))?, "a vertex position")?,
                float_of(&point.getattr(pyo3::intern!(py, "y"))?, "a vertex position")?,
                float_of(&point.getattr(pyo3::intern!(py, "z"))?, "a vertex position")?,
            ]
        } else {
            [0.0; 3]
        };
        vertices.push((key, position));
    }
    let mut faces = Vec::new();
    for face in items(&batch.getattr(pyo3::intern!(py, "faces"))?)? {
        let mut uv = Vec::new();
        for fact in items(&face.getattr(pyo3::intern!(py, "uv_facts"))?)? {
            let point = fact.getattr(pyo3::intern!(py, "uv"))?;
            uv.push(Uv {
                vert: attr_id(py, &fact, pyo3::intern!(py, "vert_key"), "a UV fact key")?,
                class: point.get_type().as_ptr() as usize,
                u: float_of(&point.getattr(pyo3::intern!(py, "u"))?, "a UV")?,
                v: float_of(&point.getattr(pyo3::intern!(py, "v"))?, "a UV")?,
            });
        }
        faces.push(Face {
            id: attr_id(py, &face, pyo3::intern!(py, "face_id"), "a face id")?,
            keys: keys_of(py, &face, "a face vertex key")?,
            uv,
            region: attr_id(py, &face, pyo3::intern!(py, "semantic_region_id"), "a face region")?,
            claim: attr_id(py, &face, pyo3::intern!(py, "ownership_claim_id"), "a face claim")?,
            material: attr_id(py, &face, pyo3::intern!(py, "material_id"), "a face material")?,
        });
    }
    let mut stations = Vec::new();
    for fact in items(&batch.getattr(pyo3::intern!(py, "station_facts"))?)? {
        stations.push(Station {
            id: attr_id(py, &fact, pyo3::intern!(py, "station_fact_id"), "a station fact id")?,
            vert: attr_id(py, &fact, pyo3::intern!(py, "vert_key"), "a station fact key")?,
            region: attr_id(py, &fact, pyo3::intern!(py, "semantic_region_id"), "a station fact region")?,
            claim: attr_id(py, &fact, pyo3::intern!(py, "ownership_claim_id"), "a station fact claim")?,
        });
    }
    let mut regions = Vec::new();
    for region in items(&batch.getattr(pyo3::intern!(py, "semantic_regions"))?)? {
        regions.push(Region {
            id: attr_id(py, &region, pyo3::intern!(py, "semantic_region_id"), "a region id")?,
            claim: attr_id(py, &region, pyo3::intern!(py, "ownership_claim_id"), "a region claim")?,
            material: attr_id(py, &region, pyo3::intern!(py, "material_id"), "a region material")?,
        });
    }
    let mut boundary = Vec::new();
    for chain in items(&batch.getattr(pyo3::intern!(py, "boundary_chains"))?)? {
        let name = attr_id(py, &chain, pyo3::intern!(py, "semantic_boundary_id"), "a boundary chain name")?.1;
        boundary.push((name, keys_of(py, &chain, "a boundary chain key")?));
    }
    let mut interface = Vec::new();
    for chain in items(&batch.getattr(pyo3::intern!(py, "interface_chains"))?)? {
        interface.push(keys_of(py, &chain, "an interface chain key")?);
    }
    let mut notes = Vec::new();
    if diagnostics {
        for item in items(&batch.getattr(pyo3::intern!(py, "diagnostics"))?)? {
            notes.push(attr_id(py, &item, pyo3::intern!(py, "diagnostic_id"), "a diagnostic id")?.1);
        }
    }
    Ok(Batch { schema_ok, digest_ok, vertices, faces, stations, regions, boundary, interface, diagnostics: notes })
}

/// BATCH_HANDLE_NATIVE_V1: the batch read from the rows of its handle, the same `Batch` [`read_batch`] reads from its records (the scalar fields from the batch
/// itself): ids by the class the records are built with and their text, chains as their frozensets hold them (an equal record is one element). No record is built.
fn read_rows(py: Python<'_>, batch: &Bound<'_, PyAny>, handle: &BatchHandle, schema: &Bound<'_, PyAny>, digest_class: &Bound<'_, PyAny>, positions: bool, diagnostics: bool) -> Read<Batch> {
    use crate::assemble_hot::{ChainRecords, CLAIM_ID, FACE_ID, REGION_ID, STATION_ID, UV_POINT, VERTEX_KEY};

    let schema_ok = batch.getattr(pyo3::intern!(py, "schema_version"))?.eq(schema)?;
    let declared = batch.getattr(pyo3::intern!(py, "semantic_digest"))?;
    let digest_ok = declared.get_type().is(digest_class) && declared.getattr(pyo3::intern!(py, "value"))?.cast_exact::<PyString>().is_ok();
    let rows = &handle.rows;
    let classes = &handle.classes;
    let key_class = classes.class_ptr(VERTEX_KEY);
    let key_id = |key| -> Read<Id> {
        match rows.text(key) {
            Ok(found) => Ok((key_class, found.to_string())),
            Err(_) => decline("a vertex key is not UTF-8"),
        }
    };
    let mut vertices = Vec::with_capacity(rows.vertices.len());
    for vertex in &rows.vertices {
        let position = match (positions, vertex.xyz) {
            (false, _) => [0.0; 3],
            (true, Some(found)) => found,
            (true, None) => {
                let point = handle.objects.positions[vertex.position].bind(py);
                [
                    float_of(&point.getattr(pyo3::intern!(py, "x"))?, "a vertex position")?,
                    float_of(&point.getattr(pyo3::intern!(py, "y"))?, "a vertex position")?,
                    float_of(&point.getattr(pyo3::intern!(py, "z"))?, "a vertex position")?,
                ]
            }
        };
        vertices.push((key_id(vertex.key)?, position));
    }
    let material = handle.objects.material.bind(py);
    let (face_class, region_class, claim_class, uv_class) = (classes.class_ptr(FACE_ID), classes.class_ptr(REGION_ID), classes.class_ptr(CLAIM_ID), classes.class_ptr(UV_POINT));
    let face_material = if rows.faces.is_empty() { None } else { Some(id_of(py, material, "a face material")?) };
    let mut faces = Vec::with_capacity(rows.faces.len());
    for (number, face) in rows.faces.iter().enumerate() {
        let frame = &rows.frames[face.frame];
        let mut keys = Vec::with_capacity(face.ring.len());
        for key in &face.ring {
            keys.push(key_id(*key)?);
        }
        let mut uv = Vec::with_capacity(face.uvs.len());
        for slot in &face.uvs {
            let fact = &rows.uvs[*slot];
            uv.push(Uv { vert: key_id(fact.key)?, class: uv_class, u: fact.uv[0], v: fact.uv[1] });
        }
        faces.push(Face {
            id: (face_class, format!("face:{number}")),
            keys,
            uv,
            region: (region_class, format!("region:{}", frame.region)),
            claim: (claim_class, format!("claim:{}", frame.claim)),
            material: face_material.clone().unwrap_or_default(),
        });
    }
    let station_class = classes.class_ptr(STATION_ID);
    let mut stations = Vec::with_capacity(rows.stations.len());
    for station in &rows.stations {
        let vert = key_id(station.key)?;
        stations.push(Station {
            id: (station_class, format!("station:{}:{}", station.region, vert.1)),
            vert,
            region: (region_class, format!("region:{}", station.region)),
            claim: (claim_class, format!("claim:{}", rows.frames[station.last].claim)),
        });
    }
    let region_rows = rows.region_rows();
    let region_material = if region_rows.is_empty() { None } else { Some(id_of(py, material, "a region material")?) };
    let regions = region_rows
        .into_iter()
        .map(|(region, claim)| Region { id: (region_class, format!("region:{region}")), claim: (claim_class, format!("claim:{claim}")), material: region_material.clone().unwrap_or_default() })
        .collect();
    let (boundary, interface) = match &rows.chains {
        ChainRecords::Rows(boundary, interface) => {
            let as_ids = |keys: Vec<String>| keys.into_iter().map(|key| (key_class, key)).collect::<Vec<Id>>();
            let boundary = rows.chain_texts(boundary).map_err(|_| Fail::Decline("a chain key is not UTF-8".to_string()))?;
            let interface = rows.chain_texts(interface).map_err(|_| Fail::Decline("a chain key is not UTF-8".to_string()))?;
            (boundary.into_iter().map(|(name, keys)| (name, as_ids(keys))).collect(), interface.into_iter().map(|(_, keys)| as_ids(keys)).collect())
        }
        ChainRecords::Given => {
            let (boundary, interface) = handle.objects.given()?;
            let mut found = Vec::new();
            for chain in items(boundary.bind(py))? {
                let name = attr_id(py, &chain, pyo3::intern!(py, "semantic_boundary_id"), "a boundary chain name")?.1;
                found.push((name, keys_of(py, &chain, "a boundary chain key")?));
            }
            let mut other = Vec::new();
            for chain in items(interface.bind(py))? {
                other.push(keys_of(py, &chain, "an interface chain key")?);
            }
            (found, other)
        }
    };
    let mut notes = Vec::new();
    if diagnostics {
        for item in items(&batch.getattr(pyo3::intern!(py, "diagnostics"))?)? {
            notes.push(attr_id(py, &item, pyo3::intern!(py, "diagnostic_id"), "a diagnostic id")?.1);
        }
    }
    Ok(Batch { schema_ok, digest_ok, vertices, faces, stations, regions, boundary, interface, diagnostics: notes })
}

#[allow(clippy::too_many_arguments)]
fn run<'py>(
    py: Python<'py>,
    batch: &Bound<'py, PyAny>,
    schema: &Bound<'py, PyAny>,
    digest_class: &Bound<'py, PyAny>,
    source_normal: &Bound<'py, PyAny>,
    vertex_normals: &Bound<'py, PyAny>,
    mark: &str,
    want: (bool, bool, bool),
    handle: Option<&BatchHandle>,
) -> Read<Bound<'py, PyTuple>> {
    let (want_validate, want_audit, want_structure) = want;
    let read = match handle {
        Some(handle) => read_rows(py, batch, handle, schema, digest_class, want_audit, want_structure)?,
        None => read_batch(py, batch, schema, digest_class, want_audit, want_structure)?,
    };
    let clean = if want_validate { Some(proved_clean(&read)) } else { None };
    let audited = if want_audit {
        let source = if source_normal.is_none() { None } else { Some(triple(source_normal, "the source normal")?) };
        let mut normals: HashMap<String, [f64; 3], FxBuild> = HashMap::default();
        if !vertex_normals.is_none() {
            let Ok(dict) = vertex_normals.cast_exact::<PyDict>() else {
                return decline("the vertex normals are not a dict");
            };
            for (key, value) in dict.iter() {
                normals.insert(text(&key, "a vertex normal key")?, triple(&value, "a vertex normal")?);
            }
        }
        Some(audit(&read, source, &normals, mark).map_err(Fail::Decline)?)
    } else {
        None
    };
    let signature = if want_structure { Some(structure(&read).map_err(Fail::Decline)?) } else { None };
    let audit_value: Bound<'py, PyAny> = match audited {
        None => py.None().into_bound(py),
        Some(found) => (
            found.faces,
            found.boundary_edges,
            found.overshared,
            found.duplicated,
            found.mismatch,
            found.v_min,
            found.v_max,
            found.flipped,
            found.degenerate,
            found.reversed,
            found.spread,
            found.seam_clip,
        )
            .into_pyobject(py)?
            .into_any(),
    };
    let structure_value: Bound<'py, PyAny> = match signature {
        None => py.None().into_bound(py),
        Some((digest, parts)) => (digest, PyTuple::new(py, parts)?).into_pyobject(py)?.into_any(),
    };
    let clean_value: Bound<'py, PyAny> = match clean {
        None => py.None().into_bound(py),
        Some(found) => pyo3::types::PyBool::new(py, found).to_owned().into_any(),
    };
    Ok(PyTuple::new(py, [clean_value, audit_value, structure_value])?)
}

/// `(proved clean | None, audit fields | None, (digest, parts) | None)` of a materialized batch, or the text of a decline (a `str`).
#[pyfunction]
#[pyo3(signature = (batch, schema, digest_class, source_normal, vertex_normals, copy_mark, validate, audit, structure, handle=None))]
#[allow(clippy::too_many_arguments)]
pub fn batch_checks<'py>(
    py: Python<'py>,
    batch: &Bound<'py, PyAny>,
    schema: &Bound<'py, PyAny>,
    digest_class: &Bound<'py, PyAny>,
    source_normal: &Bound<'py, PyAny>,
    vertex_normals: &Bound<'py, PyAny>,
    copy_mark: &str,
    validate: bool,
    audit: bool,
    structure: bool,
    handle: Option<&Bound<'py, BatchHandle>>,
) -> PyResult<Bound<'py, PyAny>> {
    if copy_mark.is_empty() {
        return Ok(PyString::new(py, "the copy mark of a cut vertex is empty").into_any());
    }
    match run(py, batch, schema, digest_class, source_normal, vertex_normals, copy_mark, (validate, audit, structure), handle.map(|found| found.get())) {
        Ok(found) => Ok(found.into_any()),
        Err(Fail::Decline(reason)) => Ok(PyString::new(py, &reason).into_any()),
        Err(Fail::Py(error)) => Ok(PyString::new(py, &format!("a Python error while reading: {error}")).into_any()),
    }
}
