//! PREVIEW_MODEL_NATIVE_V1: `envelope_width_preview_model.build_model` over the domain rows of a sample (`DomainSampleV1`), in one call.
//!
//! The oracle is the host's Python (`build_model` with `_domain_reason`, `_partner_state`, `_weld_conflicts`, `_entries_of`, `_scatter_last`, `_trusted_reach`,
//! `_display_reach`, `_normal_sources`, `_vertex_windows`): the same binary64 operations in the same order, the Python `max` / `min` of two floats (the first
//! unless the second is strictly greater / smaller) where the oracle calls them, the numpy `maximum` / `minimum` (NaN propagates) where it reduces arrays.
//! The answer is the model's arrays as `bytearray` (writable, the dtypes of the oracle), the rows tuple and the layout entries (`_EntriesV1`).
//! What the port would not repeat exactly it declines by a text and the Python path answers: a row whose slopes are not one per vertex or loop (numpy would
//! broadcast or raise), a mesh vertex outside the sample, loops that do not tile the sample, a wall partner outside the rows, a buffer of another type.

use pyo3::buffer::PyBuffer;
use pyo3::prelude::*;
use pyo3::types::{PyBool, PyByteArray, PyDict, PyFloat, PyInt, PyTuple};

use crate::mesh_assembly::{declined, Decline};

use cftuv_session::frame_model::columns::{self, Columns, Law, Reason, Row, Trust};

struct Labels<'py> {
    patch: Bound<'py, PyAny>,
    domain: Bound<'py, PyAny>,
    marker: Option<Bound<'py, PyAny>>,
}

fn f64_buffer(item: &Bound<'_, PyAny>, what: &str) -> Result<Vec<f64>, Decline> {
    let buffer = PyBuffer::<f64>::get(item).map_err(|_| format!("{what} is not a float64 buffer"))?;
    buffer.to_vec(item.py()).map_err(|_| format!("{what} is not a contiguous float64 buffer"))
}

fn index_buffer(item: &Bound<'_, PyAny>, what: &str) -> Result<Vec<i64>, Decline> {
    if let Ok(buffer) = PyBuffer::<i32>::get(item) {
        return Ok(buffer.to_vec(item.py()).map_err(|_| format!("{what} is not a contiguous int32 buffer"))?.into_iter().map(i64::from).collect());
    }
    let buffer = PyBuffer::<i64>::get(item).map_err(|_| format!("{what} is not an int32 or int64 buffer"))?;
    buffer.to_vec(item.py()).map_err(|_| format!("{what} is not a contiguous int64 buffer"))
}

struct Failure(Result<Decline, PyErr>);

impl From<PyErr> for Failure {
    /// A row the port cannot read (a field of another type, a lookup that raised) is a decline: the Python path answers it, with whatever it raises.
    fn from(error: PyErr) -> Failure {
        Failure(Ok(format!("a row is not read: {error}")))
    }
}

impl From<Decline> for Failure {
    fn from(reason: Decline) -> Failure {
        Failure(Ok(reason))
    }
}

fn read_row<'py>(py: Python<'py>, item: &Bound<'py, PyAny>, certified: &str, no_certificate: &str) -> Result<(Labels<'py>, Row<'static>), Failure> {
    let get = |name: &Bound<'py, pyo3::types::PyString>| item.getattr(name);
    let token = get(pyo3::intern!(py, "token"))?;
    let status: String = get(pyo3::intern!(py, "status"))?.extract()?;
    let interval = get(pyo3::intern!(py, "interval"))?;
    let markers = get(pyo3::intern!(py, "markers"))?;
    let marker_items: Vec<Bound<'py, PyAny>> = markers.try_iter()?.collect::<PyResult<_>>()?;
    let reason = if !token.is_truthy()? {
        Reason::NotMaterialized
    } else if status != certified || interval.is_none() {
        Reason::NoInterval
    } else if !marker_items.is_empty() {
        Reason::Marker
    } else {
        Reason::None
    };
    let mut no_cert = false;
    for marker in &marker_items {
        if let Ok(text) = marker.extract::<String>() {
            no_cert |= text == no_certificate;
        }
    }
    let partners_object = get(pyo3::intern!(py, "partners"))?;
    let mut partners = Vec::new();
    for other in partners_object.try_iter()? {
        let other: i64 = other?.extract()?;
        if other < 0 {
            return Err(Decline::from("a wall partner is negative").into());
        }
        partners.push(other as usize);
    }
    let high = get(pyo3::intern!(py, "high"))?;
    let slopes = get(pyo3::intern!(py, "slopes"))?;
    let uv_slopes = get(pyo3::intern!(py, "uv_slopes"))?;
    let rate: f64 = get(pyo3::intern!(py, "approximate_rate"))?.extract()?;
    let labels = Labels {
        patch: get(pyo3::intern!(py, "patch_id"))?,
        domain: get(pyo3::intern!(py, "domain_id"))?,
        marker: marker_items.into_iter().next(),
    };
    let row = Row {
        trust: None,
        reason,
        no_certificate: no_cert,
        approximate: get(pyo3::intern!(py, "approximate"))?.is_truthy()?,
        rate,
        partners,
        low: get(pyo3::intern!(py, "low"))?.extract()?,
        high: if high.is_none() { f64::INFINITY } else { high.extract()? },
        normal_alpha: get(pyo3::intern!(py, "normal_alpha"))?.extract()?,
        slopes: if slopes.is_none() { None } else { Some(f64_buffer(&slopes, "the position slopes")?.into()) },
        uv_slopes: if uv_slopes.is_none() { None } else { Some(f64_buffer(&uv_slopes, "the loop slopes")?.into()) },
        loop_start: get(pyo3::intern!(py, "loop_start"))?.extract()?,
        loop_count: get(pyo3::intern!(py, "loop_count"))?.extract()?,
        vertices: index_buffer(&get(pyo3::intern!(py, "vertices"))?, "the mesh vertices of a domain")?,
    };
    Ok((labels, row))
}

fn bytearray_f64<'py>(py: Python<'py>, values: &[f64]) -> PyResult<Bound<'py, PyByteArray>> {
    PyByteArray::new_with(py, values.len() * 8, |buffer| {
        for (chunk, value) in buffer.chunks_exact_mut(8).zip(values) {
            chunk.copy_from_slice(&value.to_le_bytes());
        }
        Ok(())
    })
}

fn bytearray_i64<'py>(py: Python<'py>, values: &[i64]) -> PyResult<Bound<'py, PyByteArray>> {
    PyByteArray::new_with(py, values.len() * 8, |buffer| {
        for (chunk, value) in buffer.chunks_exact_mut(8).zip(values) {
            chunk.copy_from_slice(&value.to_le_bytes());
        }
        Ok(())
    })
}

fn bytearray_bool<'py>(py: Python<'py>, values: &[bool]) -> PyResult<Bound<'py, PyByteArray>> {
    PyByteArray::new_with(py, values.len(), |buffer| {
        for (byte, &value) in buffer.iter_mut().zip(values) {
            *byte = value as u8;
        }
        Ok(())
    })
}

/// `build_model` (the arrays, the rows and the layout entries) or the text of a decline (a `str`).
///
/// `names`: `(MODELLED, NOT_MATERIALIZED, NO_INTERVAL, WELD_PARTNER, WELD_DISAGREES, DISPLAY_APPROXIMATE, QUARANTINED, ABANDONED, PARAM_NO_CERTIFICATE,
/// CERTIFIED, TRUST_QUARANTINED, TRUST_ABANDONED)`; `law`: `(READMIT_NOMINAL_REACH_RATIO, DISPLAY_APPROXIMATE_REACH_RATIO, DISPLAY_APPROXIMATE_ERROR_LIMIT,
/// DISPLAY_APPROXIMATE_ERROR_SAFETY, WELD_SLOPE_TOLERANCE)`; `trust`: the entries of the ledger of the sample's key (`{(patch, domain): DomainTrustV1}`) or `None`.
#[pyfunction]
#[allow(clippy::too_many_arguments)]
pub fn preview_model_build<'py>(
    py: Python<'py>,
    domains: &Bound<'py, PyAny>,
    vertex_count: usize,
    uvs: &Bound<'py, PyAny>,
    alpha0: f64,
    offset: f64,
    trust: &Bound<'py, PyAny>,
    names: &Bound<'py, PyTuple>,
    law: (f64, f64, f64, f64, f64),
) -> PyResult<Bound<'py, PyAny>> {
    match build(py, domains, vertex_count, uvs, alpha0, offset, trust, names, law) {
        Ok(answer) => Ok(answer),
        Err(Failure(Ok(reason))) => declined(py, reason),
        Err(Failure(Err(error))) => Err(error),
    }
}

#[allow(clippy::too_many_arguments)]
fn build<'py>(
    py: Python<'py>,
    domains: &Bound<'py, PyAny>,
    vertex_count: usize,
    uvs: &Bound<'py, PyAny>,
    alpha0: f64,
    offset: f64,
    trust: &Bound<'py, PyAny>,
    names: &Bound<'py, PyTuple>,
    law: (f64, f64, f64, f64, f64),
) -> Result<Bound<'py, PyAny>, Failure> {
    let law = Law { readmit_reach: law.0, reach_ratio: law.1, error_limit: law.2, error_safety: law.3, weld_tolerance: law.4 };
    let name = |at: usize| names.get_item(at);
    let certified: String = name(9)?.extract()?;
    let no_certificate: String = name(8)?.extract()?;
    let trust_quarantined: String = name(10)?.extract()?;
    let trust_abandoned: String = name(11)?.extract()?;
    let trust_entries = if trust.is_none() { None } else { Some(trust.cast::<PyDict>().map_err(|_| Decline::from("the trust entries are not a dict"))?.clone()) };
    let trust_of = |row: &Labels<'py>| -> Result<Option<Trust>, Failure> {
        let Some(entries) = &trust_entries else { return Ok(None) };
        if entries.is_empty() {
            return Ok(None);
        }
        let key = PyTuple::new(py, [row.patch.clone(), row.domain.clone()])?;
        let Some(entry) = entries.get_item(key)? else { return Ok(None) };
        let state: String = entry.getattr(pyo3::intern!(py, "state"))?.extract()?;
        Ok(Some(Trust {
            quarantined: state == trust_quarantined,
            abandoned: state == trust_abandoned,
            scale: entry.getattr(pyo3::intern!(py, "scale"))?.extract()?,
            reach_cap: entry.getattr(pyo3::intern!(py, "reach_cap"))?.extract()?,
        }))
    };
    let mut labels = Vec::new();
    let mut rows = Vec::new();
    for item in domains.try_iter()? {
        let (label, mut row) = read_row(py, &item?, &certified, &no_certificate)?;
        row.trust = trust_of(&label)?;
        labels.push(label);
        rows.push(row);
    }
    let base_uvs = f64_buffer(uvs, "the sample uvs")?;
    let Columns {
        entries, outcomes, a1, e1, vlow, vhigh, dlow, dhigh, quarantined, vertex_quarantined,
        shadow_low, shadow_high, approximate, any_approximate,
    } = py.detach(|| columns::build(&rows, vertex_count, &base_uvs, alpha0, offset, law))?;
    let none = py.None().into_bound(py);
    let mut out_rows = Vec::with_capacity(labels.len());
    for (label, outcome) in labels.into_iter().zip(&outcomes) {
        let text = match outcome.reason {
            Reason::None => name(0)?,
            Reason::NotMaterialized => name(1)?,
            Reason::NoInterval => name(2)?,
            Reason::WeldPartner => name(3)?,
            Reason::WeldDisagrees => name(4)?,
            Reason::Approximate => name(5)?,
            Reason::Quarantined => name(6)?,
            Reason::Abandoned => name(7)?,
            Reason::Marker => label.marker.expect("a marker reason has a marker"),
        };
        let reach = match outcome.reach {
            None => none.clone(),
            Some(value) => PyFloat::new(py, value).into_any(),
        };
        let serves = PyInt::new(py, i64::from(outcome.modelled)).into_any();
        out_rows.push(PyTuple::new(py, [label.patch, label.domain, text, serves, reach])?.into_any());
    }
    let rows_tuple = PyTuple::new(py, out_rows)?;
    let entries_tuple = PyTuple::new(
        py,
        [
            bytearray_i64(py, &entries.domain)?,
            bytearray_i64(py, &entries.vertex)?,
            bytearray_i64(py, &entries.bounds)?,
            bytearray_i64(py, &entries.total)?,
            bytearray_i64(py, &entries.order)?,
            bytearray_i64(py, &entries.starts)?,
            bytearray_i64(py, &entries.groups)?,
        ],
    )?;
    if !outcomes.iter().any(|row| row.modelled) {
        return Ok(PyTuple::new(py, [rows_tuple.into_any(), entries_tuple.into_any()])?.into_any());
    }
    let parts: Vec<Bound<'py, PyAny>> = vec![
        rows_tuple.into_any(),
        entries_tuple.into_any(),
        bytearray_f64(py, &a1)?.into_any(),
        bytearray_f64(py, &e1)?.into_any(),
        bytearray_f64(py, &vlow)?.into_any(),
        bytearray_f64(py, &vhigh)?.into_any(),
        bytearray_f64(py, &dlow)?.into_any(),
        bytearray_f64(py, &dhigh)?.into_any(),
        bytearray_bool(py, &quarantined)?.into_any(),
        bytearray_bool(py, &vertex_quarantined)?.into_any(),
        bytearray_f64(py, &shadow_low)?.into_any(),
        bytearray_f64(py, &shadow_high)?.into_any(),
        bytearray_bool(py, &approximate)?.into_any(),
        PyBool::new(py, quarantined.iter().any(|&q| q)).to_owned().into_any(),
        PyBool::new(py, any_approximate).to_owned().into_any(),
    ];
    Ok(PyTuple::new(py, parts)?.into_any())
}
