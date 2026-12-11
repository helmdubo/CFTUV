//! The checks of the assembled decal mesh in the main process (MESH_ASSEMBLY_NATIVE_V1, slice B1): `kernel/src/cftuv_envelope/mesh_checks.py` is the oracle.
//!
//! * `mesh_off_plane(positions, faces)`: `off_plane_measure`, `(worst metres, faces off by a nanometre)`;
//! * `mesh_cross_seams(faces, uvs, face_domain)`: `cross_domain_seams`, the sorted edges between two faces of different domains with a UV jump;
//! * `mesh_half_edges(faces)`: `half_edge_conflicts`, the directed edges of two faces;
//! * `mesh_weld(domains, offset)`: `mesh_weld.weld_core` (slice B2), the welded positions with the miter offset and the numbers of the receipt;
//! * `mesh_reports(...)`: the reports of the assembled mesh in one read (slice B3): `arrays_digest`, `seam_report_numbers`, `off_plane_measure`, `half_edge_conflicts`.
//!
//! CPython semantics, bit for bit: binary64 subtraction and sums left to right (Rust never contracts to FMA), `max` keeps the first of equals, `round` to
//! even (`round_ties_even`), `!=` over UV numbers is numeric (`-0.0 == 0.0`). What the port does not carry it declines by a text (the shim raises
//! `NativePortUnsupported` and the oracle answers): a coordinate or UV that is not an exact `float` (an `int` subtracts exactly in Python, a subclass may
//! override the operators), a non-finite number (`max` over a NaN depends on order), an index outside the arrays or negative (Python wraps it or raises),
//! a vertex or domain id that is not an `int` in `i64`. Declining is always safe: the oracle answers the same input.

use std::collections::HashMap;

use cftuv_session::frame_mesh::{
    assemble, cross_seams, half_edges, off_plane, parse_view, seam_numbers, weld, Assembled, Chains, FrameBuffers, Point, Uv, WeldDomain, WELD_LOCATION_PREFIX,
};
pub(crate) use cftuv_session::frame_mesh::{check_view_header, Law, VIEW_HEADER_BYTES};
use pyo3::prelude::*;
use pyo3::types::{PyFloat, PyList, PyTuple};

pub(crate) type Decline = String;

pub(crate) fn exact_float(item: &Bound<'_, PyAny>, what: &str) -> Result<f64, Decline> {
    if !item.is_exact_instance_of::<PyFloat>() {
        return Err(format!("{what} is not an exact float"));
    }
    let value = item.cast::<PyFloat>().map_err(|_| format!("{what} is not a float"))?.value();
    if !value.is_finite() {
        return Err(format!("{what} is not finite"));
    }
    Ok(value)
}

pub(crate) fn items<'py>(sequence: &Bound<'py, PyAny>, what: &str) -> Result<Vec<Bound<'py, PyAny>>, Decline> {
    if let Ok(list) = sequence.cast::<PyList>() {
        return Ok(list.iter().collect());
    }
    if let Ok(tuple) = sequence.cast::<PyTuple>() {
        return Ok(tuple.iter().collect());
    }
    Err(format!("{what} is not a list or a tuple"))
}

pub(crate) fn floats(item: &Bound<'_, PyAny>, size: usize, what: &str) -> Result<Vec<f64>, Decline> {
    let parts = items(item, what)?;
    if parts.len() != size {
        return Err(format!("{what} has {} numbers, not {size}", parts.len()));
    }
    parts.iter().map(|part| exact_float(part, what)).collect()
}

fn read_faces(faces: &Bound<'_, PyAny>) -> Result<Vec<Vec<i64>>, Decline> {
    items(faces, "faces")?
        .iter()
        .map(|loop_| {
            items(loop_, "a face")?
                .iter()
                .map(|vertex| {
                    if !vertex.is_exact_instance_of::<pyo3::types::PyInt>() {
                        return Err("a face vertex is not an exact int".to_string());
                    }
                    vertex.extract::<i64>().map_err(|_| "a face vertex is outside i64".to_string())
                })
                .collect()
        })
        .collect()
}

pub(crate) fn declined<'py>(py: Python<'py>, reason: Decline) -> PyResult<Bound<'py, PyAny>> {
    Ok(pyo3::types::PyString::new(py, &reason).into_any())
}

/// `(worst, off)` or the text of a decline (a `str`).
#[pyfunction]
pub fn mesh_off_plane<'py>(py: Python<'py>, positions: &Bound<'py, PyAny>, faces: &Bound<'py, PyAny>) -> PyResult<Bound<'py, PyAny>> {
    let read = || -> Result<(Vec<Point>, Vec<Vec<i64>>), Decline> {
        let points = items(positions, "positions")?
            .iter()
            .map(|item| floats(item, 3, "a position").map(|v| [v[0], v[1], v[2]]))
            .collect::<Result<Vec<Point>, Decline>>()?;
        Ok((points, read_faces(faces)?))
    };
    match read().and_then(|(points, faces)| off_plane(&points, &faces)) {
        Ok((worst, off)) => Ok((worst, off).into_pyobject(py)?.into_any()),
        Err(reason) => declined(py, reason),
    }
}

/// The sorted fold edges `((a, b), ...)` or the text of a decline.
#[pyfunction]
pub fn mesh_cross_seams<'py>(py: Python<'py>, faces: &Bound<'py, PyAny>, uvs: &Bound<'py, PyAny>, face_domain: &Bound<'py, PyAny>) -> PyResult<Bound<'py, PyAny>> {
    let read = || -> Result<(Vec<Vec<i64>>, Vec<Uv>, Vec<i64>), Decline> {
        let loops = read_faces(faces)?;
        let uv = items(uvs, "uvs")?
            .iter()
            .map(|item| floats(item, 2, "a uv").map(|v| [v[0], v[1]]))
            .collect::<Result<Vec<Uv>, Decline>>()?;
        let domains = items(face_domain, "face_domain")?
            .iter()
            .map(|item| {
                if !item.is_exact_instance_of::<pyo3::types::PyInt>() {
                    return Err("a face domain is not an exact int".to_string());
                }
                item.extract::<i64>().map_err(|_| "a face domain is outside i64".to_string())
            })
            .collect::<Result<Vec<i64>, Decline>>()?;
        Ok((loops, uv, domains))
    };
    match read().and_then(|(loops, uv, domains)| cross_seams(&loops, &uv, &domains)) {
        Ok(edges) => Ok(PyTuple::new(py, edges)?.into_any()),
        Err(reason) => declined(py, reason),
    }
}

/// The number of directed edges of two faces or the text of a decline.
#[pyfunction]
pub fn mesh_half_edges<'py>(py: Python<'py>, faces: &Bound<'py, PyAny>) -> PyResult<Bound<'py, PyAny>> {
    match read_faces(faces) {
        Ok(loops) => Ok(half_edges(&loops).into_pyobject(py)?.into_any()),
        Err(reason) => declined(py, reason),
    }
}

fn read_points(sequence: &Bound<'_, PyAny>, what: &str) -> Result<Vec<Point>, Decline> {
    items(sequence, what)?.iter().map(|item| floats(item, 3, what).map(|v| [v[0], v[1], v[2]])).collect()
}

fn read_weld_domains(domains: &Bound<'_, PyAny>) -> Result<Vec<WeldDomain>, Decline> {
    let mut ids: HashMap<String, u32> = HashMap::new();
    let mut found = Vec::new();
    for domain in items(domains, "domains")? {
        let attribute = |name: &str| domain.getattr(name).map_err(|_| format!("a domain has no `{name}`"));
        let positions = read_points(&attribute("positions")?, "a position")?;
        let normals = read_points(&attribute("normals")?, "a normal")?;
        let mut refs = Vec::new();
        for reference in items(&attribute("refs")?, "refs")? {
            if reference.is_none() {
                refs.push(None);
                continue;
            }
            if !reference.is_exact_instance_of::<pyo3::types::PyString>() {
                return Err("a vertex reference is not an exact str".to_string());
            }
            let text = reference.cast::<pyo3::types::PyString>().map_err(|_| "a vertex reference is not a str".to_string())?.to_str().map_err(|_| "a vertex reference is not UTF-8".to_string())?;
            if !text.starts_with(WELD_LOCATION_PREFIX) {
                refs.push(None);
                continue;
            }
            let next = ids.len() as u32;
            refs.push(Some(*ids.entry(text.to_string()).or_insert(next)));
        }
        if normals.len() != positions.len() || refs.len() != positions.len() {
            return Err("the vertex rows of a domain differ in length".to_string());
        }
        let walls_object = match domain.getattr("walls") {
            Ok(walls) => walls,
            Err(_) => PyTuple::empty(domain.py()).into_any(),
        };
        let mut walls = Vec::new();
        for chain in items(&walls_object, "walls")? {
            let mut locals = Vec::new();
            for vertex in items(&chain, "a wall")? {
                if !vertex.is_exact_instance_of::<pyo3::types::PyInt>() {
                    return Err("a wall vertex is not an exact int".to_string());
                }
                let local = vertex.extract::<i64>().map_err(|_| "a wall vertex is outside i64".to_string())?;
                if local < 0 || local as u64 >= positions.len() as u64 {
                    return Err(format!("wall vertex {local} is outside the domain"));
                }
                locals.push(local as usize);
            }
            walls.push(locals);
        }
        let faces_object = match domain.getattr("faces") {
            Ok(faces) => faces,
            Err(_) => PyTuple::empty(domain.py()).into_any(),
        };
        let mut faces = Vec::new();
        for ring in read_faces(&faces_object)? {
            if ring.iter().any(|item| *item < 0 || *item as u64 >= positions.len() as u64) {
                return Err("a face vertex is outside the domain".to_string());
            }
            faces.push(ring.iter().map(|item| *item as usize).collect());
        }
        found.push(WeldDomain { positions, normals, refs, walls, faces });
    }
    Ok(found)
}

fn point_tuple<'py>(py: Python<'py>, point: &Point) -> PyResult<Bound<'py, PyTuple>> {
    PyTuple::new(py, point.iter().copied())
}

/// The tuple of `weld_core` or the text of a decline.
#[pyfunction]
pub fn mesh_weld<'py>(py: Python<'py>, domains: &Bound<'py, PyAny>, offset: &Bound<'py, PyAny>, law: &Bound<'py, PyAny>) -> PyResult<Bound<'py, PyAny>> {
    let read = || -> Result<(Vec<WeldDomain>, f64, Law), Decline> {
        let law = law_of(law)?;
        Ok((read_weld_domains(domains)?, exact_float(offset, "the offset")?, law))
    };
    let (domains, offset, law) = match read() {
        Ok(found) => found,
        Err(reason) => return declined(py, reason),
    };
    let answer = weld(&domains, offset, &law);
    let positions = PyTuple::new(py, answer.positions.iter().map(|point| point_tuple(py, point)).collect::<PyResult<Vec<_>>>()?)?;
    let index = PyTuple::new(py, answer.index.iter().map(|mapping| PyTuple::new(py, mapping.iter().copied())).collect::<PyResult<Vec<_>>>()?)?;
    let gaps = PyTuple::new(
        py,
        answer.gaps.iter().map(|points| PyTuple::new(py, points.iter().map(|point| point_tuple(py, point)).collect::<PyResult<Vec<_>>>()?)).collect::<PyResult<Vec<_>>>()?,
    )?;
    let reasons = PyTuple::new(py, answer.reasons.iter().copied())?;
    let wall_reasons = PyTuple::new(py, answer.wall_reasons.iter().copied())?;
    let partners = PyTuple::new(py, answer.partners.iter().copied())?;
    let parts: Vec<Bound<'py, PyAny>> = vec![
        positions.into_any(),
        index.into_any(),
        answer.groups.into_pyobject(py)?.into_any(),
        answer.merged.into_pyobject(py)?.into_any(),
        answer.mismatches.into_pyobject(py)?.into_any(),
        gaps.into_any(),
        answer.fallbacks.into_pyobject(py)?.into_any(),
        PyFloat::new(py, answer.factor).into_any(),
        reasons.into_any(),
        answer.lifted.into_pyobject(py)?.into_any(),
        answer.welded.into_pyobject(py)?.into_any(),
        answer.alone.into_pyobject(py)?.into_any(),
        answer.wall_fallbacks.into_pyobject(py)?.into_any(),
        PyFloat::new(py, answer.wall_factor).into_any(),
        wall_reasons.into_any(),
        partners.into_any(),
        answer.near.into_pyobject(py)?.into_any(),
        PyTuple::new(py, answer.splits.iter().copied())?.into_any(),
        PyTuple::new(py, answer.means.iter().copied())?.into_any(),
        answer.mean_refused.into_pyobject(py)?.into_any(),
    ];
    Ok(PyTuple::new(py, parts)?.into_any())
}

// ---------------------------------------------------------------------------------------------------------------------------------------------
// `mesh_reports(positions, faces, uvs, face_domain, face_owner, seams, chains)` (slice B3): the reports of the assembled mesh in one read of the arrays —
// `mesh_checks.arrays_digest` (the JSON of `json.dumps(sort_keys=True, separators=(",", ":"))`, floats by CPython's own `float.__repr__` through
// `PyOS_double_to_string(x, 'r', 0, Py_DTSF_ADD_DOT_0)`), `seam_report_numbers`, `off_plane_measure` and `half_edge_conflicts`.
// ---------------------------------------------------------------------------------------------------------------------------------------------

fn float_repr(out: &mut Vec<u8>, value: f64) -> Result<(), Decline> {
    // SAFETY: the GIL is held (the caller is a #[pyfunction]); the buffer is CPython's, freed with PyMem_Free after the copy.
    unsafe {
        let text = pyo3::ffi::PyOS_double_to_string(value, b'r' as std::ffi::c_char, 0, pyo3::ffi::Py_DTSF_ADD_DOT_0, std::ptr::null_mut());
        if text.is_null() {
            return Err("float.__repr__ failed".to_string());
        }
        out.extend_from_slice(std::ffi::CStr::from_ptr(text).to_bytes());
        pyo3::ffi::PyMem_Free(text as *mut std::ffi::c_void);
    }
    Ok(())
}

fn json_ints<I: IntoIterator<Item = i64>>(out: &mut Vec<u8>, values: I) {
    out.push(b'[');
    let mut first = true;
    for value in values {
        if !first {
            out.push(b',');
        }
        first = false;
        out.extend_from_slice(value.to_string().as_bytes());
    }
    out.push(b']');
}

fn json_floats(out: &mut Vec<u8>, values: &[f64]) -> Result<(), Decline> {
    out.push(b'[');
    for (at, value) in values.iter().enumerate() {
        if at > 0 {
            out.push(b',');
        }
        float_repr(out, *value)?;
    }
    out.push(b']');
    Ok(())
}

/// `mesh_checks.arrays_digest` over read arrays.
pub fn arrays_digest(positions: &[Point], faces: &[Vec<i64>], uvs: &[Uv], face_domain: &[i64], face_owner: &[i64], seams: &[(i64, i64)]) -> Result<String, Decline> {
    use sha2::Digest;

    let mut out: Vec<u8> = Vec::with_capacity(64 * (positions.len() + uvs.len()) + 16 * faces.len());
    out.extend_from_slice(b"{\"face_domain\":");
    json_ints(&mut out, face_domain.iter().copied());
    out.extend_from_slice(b",\"face_owner\":");
    json_ints(&mut out, face_owner.iter().copied());
    out.extend_from_slice(b",\"faces\":[");
    for (at, face) in faces.iter().enumerate() {
        if at > 0 {
            out.push(b',');
        }
        json_ints(&mut out, face.iter().copied());
    }
    out.extend_from_slice(b"],\"positions\":[");
    for (at, point) in positions.iter().enumerate() {
        if at > 0 {
            out.push(b',');
        }
        json_floats(&mut out, point)?;
    }
    out.extend_from_slice(b"],\"seams\":[");
    for (at, (a, b)) in seams.iter().enumerate() {
        if at > 0 {
            out.push(b',');
        }
        json_ints(&mut out, [*a, *b]);
    }
    out.extend_from_slice(b"],\"uvs\":[");
    for (at, uv) in uvs.iter().enumerate() {
        if at > 0 {
            out.push(b',');
        }
        json_floats(&mut out, uv)?;
    }
    out.extend_from_slice(b"]}");
    let digest = sha2::Sha256::digest(&out);
    Ok(digest.iter().map(|byte| format!("{byte:02x}")).collect())
}

fn read_int_list(sequence: &Bound<'_, PyAny>, what: &str) -> Result<Vec<i64>, Decline> {
    items(sequence, what)?
        .iter()
        .map(|item| {
            if !item.is_exact_instance_of::<pyo3::types::PyInt>() {
                return Err(format!("{what} holds a value that is not an exact int"));
            }
            item.extract::<i64>().map_err(|_| format!("{what} holds an int outside i64"))
        })
        .collect()
}

fn read_chains(chains: &Bound<'_, PyAny>) -> Result<Chains, Decline> {
    let mut ids: HashMap<String, u32> = HashMap::new();
    let (mut is_src, mut is_clip) = (Vec::new(), Vec::new());
    let mut domains = Vec::new();
    for domain in items(chains, "chains")? {
        let mut found = Vec::new();
        for chain in items(&domain, "the chains of a domain")? {
            let parts = items(&chain, "a chain")?;
            if parts.len() != 2 || !parts[0].is_exact_instance_of::<pyo3::types::PyString>() {
                return Err("a chain is not a (name, keys) pair".to_string());
            }
            let name = parts[0].cast::<pyo3::types::PyString>().map_err(|_| "a chain name is not a str".to_string())?.to_str().map_err(|_| "a chain name is not UTF-8".to_string())?;
            let kind = match name.split(':').nth(1) {
                Some("SOURCE") => 0u8,
                Some("WALL") => 1u8,
                Some(_) => 2u8,
                None => return Err("a chain name has no kind (Python's split raises)".to_string()),
            };
            let mut keys = Vec::new();
            for key in items(&parts[1], "the keys of a chain")? {
                if !key.is_exact_instance_of::<pyo3::types::PyString>() {
                    return Err("a chain key is not an exact str".to_string());
                }
                let text = key.cast::<pyo3::types::PyString>().map_err(|_| "a chain key is not a str".to_string())?.to_str().map_err(|_| "a chain key is not UTF-8".to_string())?;
                let next = ids.len() as u32;
                let id = *ids.entry(text.to_string()).or_insert_with(|| {
                    is_src.push(text.starts_with("src:"));
                    is_clip.push(text.starts_with("clip:"));
                    next
                });
                keys.push(id);
            }
            found.push((kind, keys));
        }
        domains.push(found);
    }
    Ok((domains, is_src, is_clip))
}

/// `(digest, (junctions, clip vertices), (worst, off), conflicts)` or the text of a decline.
#[pyfunction]
#[allow(clippy::too_many_arguments)]
pub fn mesh_reports<'py>(
    py: Python<'py>,
    positions: &Bound<'py, PyAny>,
    faces: &Bound<'py, PyAny>,
    uvs: &Bound<'py, PyAny>,
    face_domain: &Bound<'py, PyAny>,
    face_owner: &Bound<'py, PyAny>,
    seams: &Bound<'py, PyAny>,
    chains: &Bound<'py, PyAny>,
) -> PyResult<Bound<'py, PyAny>> {
    let answer = || -> Result<(String, (u64, u64), (f64, u64), u64), Decline> {
        let points = read_points(positions, "a position")?;
        let loops = read_faces(faces)?;
        let uv = items(uvs, "uvs")?.iter().map(|item| floats(item, 2, "a uv").map(|v| [v[0], v[1]])).collect::<Result<Vec<Uv>, Decline>>()?;
        let domains = read_int_list(face_domain, "face_domain")?;
        let owners = read_int_list(face_owner, "face_owner")?;
        let mut pairs = Vec::new();
        for seam in items(seams, "seams")? {
            let pair = read_int_list(&seam, "a seam")?;
            if pair.len() != 2 {
                return Err("a seam is not a pair".to_string());
            }
            pairs.push((pair[0], pair[1]));
        }
        let (chain_domains, is_src, is_clip) = read_chains(chains)?;
        let digest = arrays_digest(&points, &loops, &uv, &domains, &owners, &pairs)?;
        Ok((digest, seam_numbers(&chain_domains, &is_src, &is_clip), off_plane(&points, &loops)?, half_edges(&loops)))
    };
    match answer() {
        Ok(found) => Ok(found.into_pyobject(py)?.into_any()),
        Err(reason) => declined(py, reason),
    }
}

pub(crate) fn bytes_of<'py, T: Copy, const N: usize>(py: Python<'py>, values: impl ExactSizeIterator<Item = T>, to_bytes: impl Fn(T) -> [u8; N]) -> PyResult<Bound<'py, pyo3::types::PyBytes>> {
    let size = values.len() * N;
    let mut values = values;
    pyo3::types::PyBytes::new_with(py, size, |buffer| {
        for chunk in buffer.chunks_exact_mut(N) {
            chunk.copy_from_slice(&to_bytes(values.next().expect("the size was counted")));
        }
        Ok(())
    })
}

/// The host's weld law, the 7-tuple `(limit, pivot, residual, sine, node, split, mean)` of `envelope_production_weld.WELD_LAW*`.
pub(crate) fn law_of(law: &Bound<'_, PyAny>) -> Result<Law, Decline> {
    let numbers = floats(law, 7, "the weld law")?;
    Ok(Law { limit: numbers[0], pivot: numbers[1], residual: numbers[2], sine: numbers[3], node: numbers[4], split: numbers[5] != 0.0, mean: numbers[6] != 0.0 })
}

/// The patch ids of the views (`int` in `i64` each).
pub(crate) fn patch_ids_of(patch_ids: &Bound<'_, PyAny>) -> Result<Vec<i64>, Decline> {
    read_int_list(patch_ids, "patch_ids")
}

/// The buffers of the assembled mesh, or the text of a decline.
///
/// `(positions f64x3, face starts u32 (F+1), face corners u32, uvs f64x2, face domain i64, face owner i64, seams u32x2, weld index u32 (the local
/// vertices of every domain in turn), vertex counts, loop counts, tokens, revisions, weld numbers, folds, reports | None)`; the weld numbers are the
/// tuple of `weld_core` without its positions and index, the reports `(digest, (junctions, clip vertices), (worst, off), conflicts)`.
/// `digest=False` (MESH_DIGEST_OFF_CONFIRM_V1, the commit of the live width): the reports without `arrays_digest` (an empty text in its place; the other reports the same).
#[pyfunction]
#[pyo3(signature = (views, patch_ids, offset, law, reports, digest=true, blender_buffers=false))]
pub fn mesh_assemble<'py>(py: Python<'py>, views: &Bound<'py, PyAny>, patch_ids: &Bound<'py, PyAny>, offset: &Bound<'py, PyAny>, law: &Bound<'py, PyAny>, reports: bool, digest: bool, blender_buffers: bool) -> PyResult<Bound<'py, PyAny>> {
    let read = || -> Result<(Vec<Bound<'py, pyo3::types::PyBytes>>, Vec<i64>, f64, Law), Decline> {
        let law = law_of(law)?;
        let data = items(views, "views")?
            .into_iter()
            .map(|item| item.cast_into::<pyo3::types::PyBytes>().map_err(|_| "a view is not bytes (it travels as an object)".to_string()))
            .collect::<Result<Vec<_>, Decline>>()?;
        let ids = patch_ids_of(patch_ids)?;
        if ids.len() != data.len() {
            return Err("one patch id per view is expected".to_string());
        }
        Ok((data, ids, exact_float(offset, "the offset")?, law))
    };
    let (data, ids, offset, law) = match read() {
        Ok(found) => found,
        Err(reason) => return declined(py, reason),
    };
    let slices: Vec<&[u8]> = data.iter().map(|item| item.as_bytes()).collect();
    assembled_answer(py, &slices, &ids, offset, &law, reports, digest, blender_buffers)
}

/// The answer of `mesh_assemble` over VIEW_BYTES_V1 slices already in hand: the one answer builder of `mesh_assemble` and of the frame entry
/// (`frame_mesh::frame_mesh_v1`, FRAME_MESH_V1), so the two answer the same tuple for the same views by construction.
#[allow(clippy::too_many_arguments)]
pub(crate) fn assembled_answer<'py>(py: Python<'py>, slices: &[&[u8]], ids: &[i64], offset: f64, law: &Law, reports: bool, digest: bool, blender_buffers: bool) -> PyResult<Bound<'py, PyAny>> {
    let computed = py.detach(|| -> Result<(Assembled, Vec<String>, Vec<String>, Option<FrameBuffers>), Decline> {
        let parsed = slices.iter().map(|bytes| parse_view(bytes)).collect::<Result<Vec<_>, Decline>>()?;
        let tokens = parsed.iter().map(|view| view.token.to_string()).collect();
        let revisions = parsed.iter().map(|view| view.texts[view.revision].to_string()).collect();
        let answer = assemble(&parsed, ids, offset, law, reports)?;
        let output = blender_buffers.then(|| answer.frame_buffers());
        Ok((answer, tokens, revisions, output))
    });
    let (answer, tokens, revisions, output) = match computed {
        Ok(found) => found,
        Err(reason) => return declined(py, reason),
    };
    let digest = if reports && !digest {
        Some(String::new())
    } else if reports {
        match arrays_digest(&answer.weld.positions, &answer.faces, &answer.uvs, &answer.face_domain, &answer.face_owner, &answer.seams) {
            Ok(text) => Some(text),
            Err(reason) => return declined(py, reason),
        }
    } else {
        None
    };
    let layout;
    let flat = match &output {
        Some(write) => write.layout.as_ref(),
        None => {
            layout = answer.layout();
            &layout
        }
    };
    // The packed Python answer includes the terminal offset, unlike the Blender writer.
    let face_starts = (0..flat.face_starts.len() + 1).map(|i| flat.face_starts.get(i).copied().unwrap_or(flat.face_vertices.len() as i32));
    let weld = &answer.weld;
    let gaps = PyTuple::new(
        py,
        weld.gaps.iter().map(|points| PyTuple::new(py, points.iter().map(|point| point_tuple(py, point)).collect::<PyResult<Vec<_>>>()?)).collect::<PyResult<Vec<_>>>()?,
    )?;
    let numbers: Vec<Bound<'py, PyAny>> = vec![
        weld.groups.into_pyobject(py)?.into_any(),
        weld.merged.into_pyobject(py)?.into_any(),
        weld.mismatches.into_pyobject(py)?.into_any(),
        gaps.into_any(),
        weld.fallbacks.into_pyobject(py)?.into_any(),
        PyFloat::new(py, weld.factor).into_any(),
        PyTuple::new(py, weld.reasons.iter().copied())?.into_any(),
        weld.lifted.into_pyobject(py)?.into_any(),
        weld.welded.into_pyobject(py)?.into_any(),
        weld.alone.into_pyobject(py)?.into_any(),
        weld.wall_fallbacks.into_pyobject(py)?.into_any(),
        PyFloat::new(py, weld.wall_factor).into_any(),
        PyTuple::new(py, weld.wall_reasons.iter().copied())?.into_any(),
        PyTuple::new(py, weld.partners.iter().copied())?.into_any(),
        weld.near.into_pyobject(py)?.into_any(),
        PyTuple::new(py, weld.splits.iter().copied())?.into_any(),
        PyTuple::new(py, weld.means.iter().copied())?.into_any(),
        weld.mean_refused.into_pyobject(py)?.into_any(),
    ];
    let found_reports = match (digest, answer.reports) {
        (Some(digest), Some((seam, plane, conflicts))) => (digest, seam, plane, conflicts).into_pyobject(py)?.into_any(),
        _ => py.None().into_bound(py),
    };
    let mut parts: Vec<Bound<'py, PyAny>> = vec![
        bytes_of(py, weld.positions.as_flattened().iter().copied(), f64::to_le_bytes)?.into_any(),
        bytes_of(py, face_starts, i32::to_le_bytes)?.into_any(),
        bytes_of(py, flat.face_vertices.iter().copied(), i32::to_le_bytes)?.into_any(),
        bytes_of(py, answer.uvs.as_flattened().iter().copied(), f64::to_le_bytes)?.into_any(),
        bytes_of(py, answer.face_domain.iter().copied(), i64::to_le_bytes)?.into_any(),
        bytes_of(py, answer.face_owner.iter().copied(), i64::to_le_bytes)?.into_any(),
        bytes_of(py, flat.seams.as_flattened().iter().copied(), i32::to_le_bytes)?.into_any(),
        bytes_of(py, weld.index.iter().flat_map(|mapping| mapping.iter().map(|item| *item as u32)).collect::<Vec<u32>>().into_iter(), u32::to_le_bytes)?.into_any(),
        PyTuple::new(py, answer.vertex_counts.iter().copied())?.into_any(),
        PyTuple::new(py, answer.loop_counts.iter().copied())?.into_any(),
        PyTuple::new(py, tokens)?.into_any(),
        PyTuple::new(py, revisions)?.into_any(),
        PyTuple::new(py, numbers)?.into_any(),
        answer.folds.into_pyobject(py)?.into_any(),
        found_reports,
        PyTuple::new(py, answer.wall_splits.iter().map(|placed| PyTuple::new(py, placed.iter().copied())).collect::<PyResult<Vec<_>>>()?)?.into_any(),
        answer.unplaced.into_pyobject(py)?.into_any(),
    ];
    if let Some(write) = output {
        let xyz = bytes_of(py, write.positions.into_iter(), f32::to_le_bytes)?;
        let uv = bytes_of(py, write.uvs.into_iter(), f32::to_le_bytes)?;
        let domains = bytes_of(py, write.layout.face_domain.iter().copied(), i32::to_le_bytes)?;
        let owners = bytes_of(py, write.face_owner.into_iter(), i32::to_le_bytes)?;
        parts.push((xyz, uv, domains, owners).into_pyobject(py)?.into_any());
    }
    Ok(PyTuple::new(py, parts)?.into_any())
}
