//! PREVIEW_DEVIATION_NATIVE_V1: the per-domain errors of `envelope_width_preview_model.deviation` in one call.
//!
//! The oracle is the host's Python `errors` of `deviation`: `float(np.max(np.abs(predicted - exact), initial=0.0))` over the vertices of a domain (positions) and over
//! its loops (UVs). The same binary64 subtraction and absolute value per element; the reduction is `np.maximum` over the elements from `0.0` (NaN propagates), which
//! is order-independent for every other value, so a maximum of finite and infinite differences is the same number bit for bit.
//! What the port would not repeat exactly it declines by a text and the Python path answers: a buffer that is not a C-contiguous float64 array of the shape the
//! oracle reads, an index outside the array (numpy would raise, or wrap a negative one), a loop range numpy would clip, a pair whose sizes differ.

use pyo3::buffer::PyBuffer;
use pyo3::prelude::*;
use pyo3::types::{PyBytes, PyList, PyTuple};

use crate::mesh_assembly::{declined, Decline};

/// A float64 `(rows, width)` C-contiguous array: the buffer and its row count.
fn table(item: &Bound<'_, PyAny>, width: usize, what: &str) -> Result<(PyBuffer<f64>, usize), Decline> {
    let buffer = PyBuffer::<f64>::get(item).map_err(|_| format!("{what} is not a float64 buffer"))?;
    if !buffer.is_c_contiguous() || buffer.dimensions() != 2 || buffer.shape()[1] != width {
        return Err(format!("{what} is not a C-contiguous float64 array of {width} columns"));
    }
    let rows = buffer.shape()[0];
    Ok((buffer, rows))
}

fn index_list(item: &Bound<'_, PyAny>, what: &str) -> Result<Vec<i64>, Decline> {
    if let Ok(buffer) = PyBuffer::<i32>::get(item) {
        return Ok(buffer.to_vec(item.py()).map_err(|_| format!("{what} is not a contiguous int32 buffer"))?.into_iter().map(i64::from).collect());
    }
    let buffer = PyBuffer::<i64>::get(item).map_err(|_| format!("{what} is not an int32 or int64 buffer"))?;
    buffer.to_vec(item.py()).map_err(|_| format!("{what} is not a contiguous int64 buffer"))
}

/// `np.maximum(acc, value)`: NaN propagates, else `acc` when `acc >= value`.
fn np_max(acc: f64, value: f64) -> f64 {
    if acc >= value || acc.is_nan() {
        acc
    } else {
        value
    }
}

/// `(start, count)` of a domain's loops, inside `rows` loops (a range numpy would clip is declined).
fn loops_of(item: &Bound<'_, PyAny>, rows: usize, what: &str) -> Result<(usize, usize), Decline> {
    let start: i64 = item.getattr("loop_start").and_then(|value| value.extract()).map_err(|_| format!("{what}: loop_start is not an integer"))?;
    let count: i64 = item.getattr("loop_count").and_then(|value| value.extract()).map_err(|_| format!("{what}: loop_count is not an integer"))?;
    if start < 0 || count < 0 || (start + count) as usize > rows {
        return Err(format!("{what}: the loop range {start}+{count} is outside {rows} loops"));
    }
    Ok((start as usize, count as usize))
}

fn vertices_of(item: &Bound<'_, PyAny>, rows: usize, what: &str) -> Result<Vec<usize>, Decline> {
    let vertices = item.getattr("vertices").map_err(|_| format!("{what}: no vertices"))?;
    let mut out = Vec::new();
    for vertex in index_list(&vertices, what)? {
        if vertex < 0 || vertex as usize >= rows {
            return Err(format!("{what}: vertex {vertex} is outside {rows} vertices"));
        }
        out.push(vertex as usize);
    }
    Ok(out)
}

fn list_of<'py>(item: &Bound<'py, PyAny>, what: &str) -> Result<Bound<'py, PyList>, Decline> {
    item.cast::<PyList>().map(|list| list.clone()).map_err(|_| format!("{what} is not a list"))
}

fn bytes_of<'py>(py: Python<'py>, values: &[f64]) -> Bound<'py, PyAny> {
    let raw: Vec<u8> = values.iter().flat_map(|value| value.to_le_bytes()).collect();
    PyBytes::new(py, &raw).into_any()
}

/// `(position errors, UV errors)`, float64 little-endian bytes, one number per pair of `domains[i]`, `twins[i]` (`DomainSampleV1` rows): the largest `|predicted - exact|`
/// over the vertices of the pair and over its loops; or the text of a decline (a `str`).
#[pyfunction]
pub fn preview_deviation_errors<'py>(
    py: Python<'py>,
    positions: &Bound<'py, PyAny>,
    uvs: &Bound<'py, PyAny>,
    exact_positions: &Bound<'py, PyAny>,
    exact_uvs: &Bound<'py, PyAny>,
    domains: &Bound<'py, PyAny>,
    twins: &Bound<'py, PyAny>,
) -> PyResult<Bound<'py, PyAny>> {
    match errors(py, positions, uvs, exact_positions, exact_uvs, domains, twins) {
        Ok(answer) => Ok(answer),
        Err(reason) => declined(py, reason),
    }
}

fn errors<'py>(
    py: Python<'py>,
    positions: &Bound<'py, PyAny>,
    uvs: &Bound<'py, PyAny>,
    exact_positions: &Bound<'py, PyAny>,
    exact_uvs: &Bound<'py, PyAny>,
    domains: &Bound<'py, PyAny>,
    twins: &Bound<'py, PyAny>,
) -> Result<Bound<'py, PyAny>, Decline> {
    let (predicted_p, count_p) = table(positions, 3, "positions")?;
    let (predicted_u, count_u) = table(uvs, 2, "uvs")?;
    let (exact_p, exact_count_p) = table(exact_positions, 3, "exact positions")?;
    let (exact_u, exact_count_u) = table(exact_uvs, 2, "exact uvs")?;
    let predicted_p = predicted_p.as_slice(py).ok_or_else(|| "positions are not readable in place".to_string())?;
    let predicted_u = predicted_u.as_slice(py).ok_or_else(|| "uvs are not readable in place".to_string())?;
    let exact_p = exact_p.as_slice(py).ok_or_else(|| "exact positions are not readable in place".to_string())?;
    let exact_u = exact_u.as_slice(py).ok_or_else(|| "exact uvs are not readable in place".to_string())?;
    let domains = list_of(domains, "domains")?;
    let twins = list_of(twins, "twins")?;
    if domains.len() != twins.len() {
        return Err("domains and twins differ in number".to_string());
    }
    let mut position_errors: Vec<f64> = Vec::with_capacity(domains.len());
    let mut uv_errors: Vec<f64> = Vec::with_capacity(domains.len());
    for (domain, twin) in domains.iter().zip(twins.iter()) {
        let vertices = vertices_of(&domain, count_p, "domain")?;
        let twin_vertices = vertices_of(&twin, exact_count_p, "twin")?;
        let (start, count) = loops_of(&domain, count_u, "domain")?;
        let (twin_start, twin_count) = loops_of(&twin, exact_count_u, "twin")?;
        if vertices.len() != twin_vertices.len() || count != twin_count {
            return Err("a domain and its twin differ in size".to_string());
        }
        let mut worst = 0.0f64;
        for (&vertex, &twin_vertex) in vertices.iter().zip(&twin_vertices) {
            for axis in 0..3 {
                worst = np_max(worst, (predicted_p[vertex * 3 + axis].get() - exact_p[twin_vertex * 3 + axis].get()).abs());
            }
        }
        position_errors.push(worst);
        let mut worst = 0.0f64;
        for step in 0..count {
            for axis in 0..2 {
                worst = np_max(worst, (predicted_u[(start + step) * 2 + axis].get() - exact_u[(twin_start + step) * 2 + axis].get()).abs());
            }
        }
        uv_errors.push(worst);
    }
    Ok(PyTuple::new(py, [bytes_of(py, &position_errors), bytes_of(py, &uv_errors)]).map_err(|error| error.to_string())?.into_any())
}
