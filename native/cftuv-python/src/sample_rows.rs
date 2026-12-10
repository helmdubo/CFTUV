//! PREVIEW_SAMPLE_ROWS_NATIVE_V1 (DRAG-FULL part 2d): the domain rows of a preview sample and its origins in one call.
//!
//! The oracle is the host's `domain_sample_of` (with `_certificate_slopes` and `kernel_vertex_limits`) over the domains of the mesh in the
//! mesh's order, and `_has_slopes_to_move` over the run's results for the origins. Every field is read, compared and converted as the oracle
//! reads, compares and converts it: the same attribute reads (a missing optional attribute is the oracle's default), the text, integer and
//! float of the same values (a fraction turned into a float by the true division of its two integers, as its own conversion does; two
//! fractions compared by their two integers, as fraction equality compares them; anything else through the conversion of the language), and
//! the same numpy calls on the same objects for the slopes and the limits. The wall split of the loop slopes (the oracle's numpy insert) is
//! the same binary64 operations in the same order, placed as numpy places them (stable by place).
//!
//! Two things differ in form only: a row is made without running the class's generated constructor (its fields set one by one through the
//! slot descriptors, as the generated constructor sets them), and the vertices of a domain are a view of ONE int32 copy of the frame's index
//! instead of an int32 copy per domain (the same numbers, the same type and shape).
//!
//! What the port would not repeat exactly it declines by a text and the Python path answers (the decline is named by the host:
//! `NATIVE_PORT_UNSUPPORTED` in the assembly's fallbacks, and on the drag frame's fast lane `DRAG_FRAME_DECLINED_FINISH_SAMPLE_ROWS`).

use std::collections::HashMap;

use pyo3::buffer::PyBuffer;
use pyo3::exceptions::PyAttributeError;
use pyo3::prelude::*;
use pyo3::types::{PyByteArray, PyBytes, PyDict, PyFloat, PyInt, PyMemoryView, PyString, PyTuple};
use pyo3::{intern, IntoPyObjectExt};

use crate::mesh_assembly::{declined, items, Decline};
use crate::pyobj::{alloc, set_slot, slice};

/// The version of the sample rows entry the host is written against (`SAMPLE_ROWS_SCHEMA` of `cftuv_native`).
pub(crate) const SAMPLE_ROWS_SCHEMA: u32 = 1;

/// The fields of the host's row class in their order: the port sets each by its name, so a class whose fields moved is declined.
const ROW_FIELDS: [&str; 22] = [
    "patch_id", "domain_id", "token", "structure", "status", "low", "high", "vertices", "loop_start", "loop_count", "interval", "slopes",
    "uv_slopes", "markers", "approximate", "approximate_rate", "partners", "limits", "floors", "normal_alpha", "wall_splits", "own_slopes",
];

fn fail(error: PyErr) -> Decline {
    format!("raised {error}")
}

/// The oracle's `getattr(item, name, None)`: only a missing attribute is the default.
fn attr_or_none<'py>(item: &Bound<'py, PyAny>, name: &Bound<'py, PyString>) -> PyResult<Option<Bound<'py, PyAny>>> {
    match item.getattr(name) {
        Ok(value) => Ok(if value.is_none() { None } else { Some(value) }),
        Err(error) if error.is_instance_of::<PyAttributeError>(item.py()) => Ok(None),
        Err(error) => Err(error),
    }
}

/// The oracle's `getattr(item, name, default)`.
fn attr_or<'py>(item: &Bound<'py, PyAny>, name: &Bound<'py, PyString>, default: &Bound<'py, PyAny>) -> PyResult<Bound<'py, PyAny>> {
    match item.getattr(name) {
        Ok(value) => Ok(value),
        Err(error) if error.is_instance_of::<PyAttributeError>(item.py()) => Ok(default.clone()),
        Err(error) => Err(error),
    }
}

/// The host's laws the port reads once per call.
struct Law<'py> {
    class: Py<PyAny>,
    names: Vec<Py<PyString>>,
    no_certificate: Bound<'py, PyAny>,
    alpha_mismatch: Bound<'py, PyAny>,
    shape_mismatch: Bound<'py, PyAny>,
    limit_field: Bound<'py, PyString>,
    floor_field: Bound<'py, PyString>,
    frombuffer: Bound<'py, PyAny>,
    asarray: Bound<'py, PyAny>,
    float64: Bound<'py, PyAny>,
    fraction: Bound<'py, PyAny>,
}

fn law_of<'py>(law: &Bound<'py, PyAny>) -> Result<Law<'py>, Decline> {
    let law = items(law, "the law")?;
    if law.len() != 8 {
        return Err("the law is not (row class, fields, markers, limit fields, frombuffer, asarray, float64, Fraction)".to_string());
    }
    let fields = items(&law[1], "the row fields")?;
    let names: Vec<String> = fields.iter().map(|item| item.extract::<String>()).collect::<PyResult<_>>().map_err(fail)?;
    if names.iter().map(String::as_str).ne(ROW_FIELDS.iter().copied()) {
        return Err(format!("the row's fields moved: {names:?}"));
    }
    let markers = items(&law[2], "the markers")?;
    let limits = items(&law[3], "the limit fields")?;
    if markers.len() != 3 || limits.len() != 2 {
        return Err("the markers are not three or the limit fields not two".to_string());
    }
    let text = |item: &Bound<'py, PyAny>| item.cast::<PyString>().map(|value| value.clone()).map_err(|_| "a limit field is not a text".to_string());
    Ok(Law {
        class: law[0].clone().unbind(),
        names: fields.iter().map(|item| item.cast::<PyString>().map(|value| value.clone().unbind())).collect::<Result<_, _>>().map_err(|_| "a field is not a text".to_string())?,
        no_certificate: markers[0].clone(),
        alpha_mismatch: markers[1].clone(),
        shape_mismatch: markers[2].clone(),
        limit_field: text(&limits[0])?,
        floor_field: text(&limits[1])?,
        frombuffer: law[4].clone(),
        asarray: law[5].clone(),
        float64: law[6].clone(),
        fraction: law[7].clone(),
    })
}

impl<'py> Law<'py> {
    /// The oracle's float of `value`: the float itself, a fraction's two integers truly divided, else the language's conversion.
    fn float(&self, value: &Bound<'py, PyAny>) -> PyResult<Bound<'py, PyAny>> {
        if value.is_exact_instance_of::<PyFloat>() {
            return Ok(value.clone());
        }
        if value.get_type().is(&self.fraction) {
            let py = value.py();
            return value.getattr(intern!(py, "_numerator"))?.div(value.getattr(intern!(py, "_denominator"))?);
        }
        let number: f64 = value.extract()?;
        Ok(PyFloat::new(value.py(), number).into_any())
    }

    /// The oracle's `left != right`, two exact fractions compared by their two integers.
    fn differ(&self, left: &Bound<'py, PyAny>, right: &Bound<'py, PyAny>) -> PyResult<bool> {
        if left.get_type().is(&self.fraction) && right.get_type().is(&self.fraction) {
            let py = left.py();
            return Ok(left.getattr(intern!(py, "_numerator"))?.ne(right.getattr(intern!(py, "_numerator"))?)?
                || left.getattr(intern!(py, "_denominator"))?.ne(right.getattr(intern!(py, "_denominator"))?)?);
        }
        left.ne(right)
    }

    /// `np.frombuffer(raw, dtype=np.float64).reshape(-1, width)`.
    fn table(&self, raw: &Bound<'py, PyAny>, width: i64) -> PyResult<Bound<'py, PyAny>> {
        self.frombuffer.call1((raw, &self.float64))?.call_method1(intern!(raw.py(), "reshape"), (-1_i64, width))
    }

    /// `kernel_vertex_limits(certificate, vertices, name)`.
    fn limits(&self, certificate: &Bound<'py, PyAny>, vertices: usize, name: &Bound<'py, PyString>) -> PyResult<Option<Bound<'py, PyAny>>> {
        let Some(raw) = attr_or_none(certificate, name)? else {
            return Ok(None);
        };
        let limits = if raw.is_instance_of::<PyBytes>() || raw.is_instance_of::<PyByteArray>() || raw.is_instance_of::<PyMemoryView>() {
            self.frombuffer.call1((&raw, &self.float64))?
        } else {
            self.asarray.call1((&raw, &self.float64))?.call_method1(intern!(raw.py(), "reshape"), (-1_i64,))?
        };
        let shape = limits.getattr(intern!(raw.py(), "shape"))?;
        let shape = shape.cast::<PyTuple>()?;
        Ok(if shape.len() == 1 && shape.get_item(0)?.extract::<usize>()? == vertices { Some(limits) } else { None })
    }
}

/// `int(value)`: an exact integer is itself.
fn int_of<'py>(value: &Bound<'py, PyAny>) -> PyResult<Bound<'py, PyAny>> {
    if value.is_exact_instance_of::<PyInt>() {
        return Ok(value.clone());
    }
    value.py().get_type::<PyInt>().call1((value,))
}

/// `tuple(value)`: an exact tuple is itself.
fn tuple_of<'py>(value: &Bound<'py, PyAny>) -> PyResult<Bound<'py, PyAny>> {
    if value.is_exact_instance_of::<PyTuple>() {
        return Ok(value.clone());
    }
    value.py().get_type::<PyTuple>().call1((value,))
}

/// Is the class's `is_materialized` the host result's own property (its getter named as the pinned one, of its module)? Any other class (a
/// stand-in of a test, a subclass with its own rule) is asked its own attribute.
fn the_property(kind: &Bound<'_, pyo3::types::PyType>) -> bool {
    let py = kind.py();
    let Ok(getter) = kind.getattr(intern!(py, "is_materialized")).and_then(|value| value.getattr(intern!(py, "fget"))) else {
        return false;
    };
    let text = |name: &Bound<'_, PyString>| getter.getattr(name).and_then(|value| value.extract::<String>()).unwrap_or_default();
    text(intern!(py, "__qualname__")) == "ProductionDomainResultV1.is_materialized" && text(intern!(py, "__module__")).ends_with("envelope_production_result")
}

/// The materialized mirror's verdict per class: is the class's getter the host's property, and does the attribute lookup of `outcome` reach
/// the instance's dictionary (the class gives no outcome, or a plain text default that the instance's own value shadows)?
#[derive(Default)]
pub(crate) struct Materialized {
    plain: HashMap<usize, bool>,
}

impl Materialized {
    /// The result's `is_materialized` as the property computes it, read from the instance's dictionary: the outcome is the materialized name
    /// and the dictionary holds a heavy payload, a batch or a true lean flag. A result whose dictionary does not hold the outcome, or whose
    /// class gives the outcome by anything but a plain text, asks the property itself.
    pub(crate) fn of(&mut self, item: &Bound<'_, PyAny>) -> PyResult<bool> {
        let py = item.py();
        let kind = item.get_type();
        let plain = match self.plain.get(&(kind.as_ptr() as usize)) {
            Some(&plain) => plain,
            None => {
                let plain = match kind.getattr(intern!(py, "outcome")) {
                    Ok(value) => value.is_exact_instance_of::<PyString>(),
                    Err(error) => error.is_instance_of::<PyAttributeError>(py),
                } && the_property(&kind);
                self.plain.insert(kind.as_ptr() as usize, plain);
                plain
            }
        };
        if plain {
            if let Ok(state) = item.getattr(intern!(py, "__dict__")) {
                if let Ok(state) = state.cast::<PyDict>() {
                    if let Some(outcome) = state.get_item(intern!(py, "outcome"))? {
                        if !outcome.eq(intern!(py, "MATERIALIZED"))? {
                            return Ok(false);
                        }
                        if state.get_item(intern!(py, "heavy"))?.is_some_and(|value| !value.is_none())
                            || state.get_item(intern!(py, "batch"))?.is_some_and(|value| !value.is_none())
                        {
                            return Ok(true);
                        }
                        return match state.get_item(intern!(py, "lean"))? {
                            Some(value) => value.is_truthy(),
                            None => Ok(false),
                        };
                    }
                }
            }
        }
        item.getattr(intern!(py, "is_materialized"))?.is_truthy()
    }
}

/// `np.insert(uv_slopes, places, values, axis=0)` of `_certificate_slopes` with `values[i] = uv[a] + (uv[b] - uv[a]) * t` per split
/// `(place, a, b, t)`: a new writable C-contiguous float64 `(rows + splits, 2)` array; a split numpy would read otherwise is declined.
fn split_loops<'py>(law: &Law<'py>, uv: &Bound<'py, PyAny>, splits: &[Bound<'py, PyAny>]) -> Result<Bound<'py, PyAny>, Decline> {
    let py = uv.py();
    let buffer = PyBuffer::<f64>::get(uv).map_err(|_| "the loop slopes are not a float64 buffer".to_string())?;
    if !buffer.is_c_contiguous() || buffer.dimensions() != 2 || buffer.shape()[1] != 2 {
        return Err("the loop slopes are not a C-contiguous float64 array of 2 columns".to_string());
    }
    let rows = buffer.shape()[0];
    let old = buffer.to_vec(py).map_err(fail)?;
    let mut inserted: Vec<(usize, [f64; 2])> = Vec::with_capacity(splits.len());
    for split in splits {
        let split = items(split, "a wall split")?;
        if split.len() < 4 || !split[..3].iter().all(|item| item.is_exact_instance_of::<PyInt>()) {
            return Err("a wall split is not (place, end, end, share) with integer places".to_string());
        }
        let place: i64 = split[0].extract().map_err(fail)?;
        let first: i64 = split[1].extract().map_err(fail)?;
        let second: i64 = split[2].extract().map_err(fail)?;
        if place < 0 || place as usize > rows || first < 0 || first as usize >= rows || second < 0 || second as usize >= rows {
            return Err("a wall split's place or ends are outside the loop slopes".to_string());
        }
        let share = &split[3];
        let share: f64 = if share.is_exact_instance_of::<PyFloat>() || share.is_exact_instance_of::<PyInt>() {
            share.extract().map_err(fail)?
        } else {
            return Err("a wall split's share is not a float".to_string());
        };
        let (a, b) = (first as usize, second as usize);
        let value = [old[a * 2] + (old[b * 2] - old[a * 2]) * share, old[a * 2 + 1] + (old[b * 2 + 1] - old[a * 2 + 1]) * share];
        inserted.push((place as usize, value));
    }
    // numpy orders the inserted values stably by place: before the old row `place`, in their own order
    let mut order: Vec<usize> = (0..inserted.len()).collect();
    order.sort_by_key(|&at| inserted[at].0);
    let mut out: Vec<u8> = Vec::with_capacity((rows + inserted.len()) * 16);
    let mut next = 0;
    for row in 0..=rows {
        while next < order.len() && inserted[order[next]].0 == row {
            for value in inserted[order[next]].1 {
                out.extend_from_slice(&value.to_ne_bytes());
            }
            next += 1;
        }
        if row < rows {
            out.extend_from_slice(&old[row * 2].to_ne_bytes());
            out.extend_from_slice(&old[row * 2 + 1].to_ne_bytes());
        }
    }
    law.table(&PyByteArray::new(py, &out).into_any(), 2).map_err(fail)
}

/// `_certificate_slopes`: `(position slopes, loop slopes, markers)`.
type Slopes<'py> = (Option<Bound<'py, PyAny>>, Option<Bound<'py, PyAny>>, Bound<'py, PyAny>);

fn certificate_slopes<'py>(law: &Law<'py>, certificate: Option<&Bound<'py, PyAny>>, vertices: usize, loops: &Bound<'py, PyAny>, alpha: &Bound<'py, PyAny>, splits: &[Bound<'py, PyAny>]) -> Result<Slopes<'py>, Decline> {
    let py = alpha.py();
    let one = |marker: &Bound<'py, PyAny>| PyTuple::new(py, [marker]).map(|value| value.into_any()).map_err(fail);
    let Some(certificate) = certificate else {
        return Ok((None, None, one(&law.no_certificate)?));
    };
    let markers = certificate.getattr(intern!(py, "markers")).map_err(fail)?;
    if markers.is_truthy().map_err(fail)? {
        return Ok((None, None, tuple_of(&markers).map_err(fail)?));
    }
    if law.differ(&certificate.getattr(intern!(py, "alpha")).map_err(fail)?, alpha).map_err(fail)? {
        return Ok((None, None, one(&law.alpha_mismatch)?));
    }
    let shape = certificate.getattr(intern!(py, "vertex_count")).map_err(fail)?.ne(vertices).map_err(fail)?
        || certificate.getattr(intern!(py, "loop_count")).map_err(fail)?.add(splits.len()).map_err(fail)?.ne(loops).map_err(fail)?;
    if shape {
        return Ok((None, None, one(&law.shape_mismatch)?));
    }
    let slopes = law.table(&certificate.getattr(intern!(py, "position_slopes")).map_err(fail)?, 3).map_err(fail)?;
    let mut uv = law.table(&certificate.getattr(intern!(py, "loop_slopes")).map_err(fail)?, 2).map_err(fail)?;
    if !splits.is_empty() {
        uv = split_loops(law, &uv, splits)?;
    }
    Ok((Some(slopes), Some(uv), PyTuple::empty(py).into_any()))
}

/// `(rows, origins | None)`: the rows of `domain_sample_of` over the mesh's domains (`domain_keys`, with their loop counts, tokens, the
/// int32 index of the frame and each domain's start in it, wall partners and wall splits) and, when `origins` is asked, the origins of
/// the sample (`_has_slopes_to_move` over `results`, keyed by the integer patch); or the text of a decline (a `str`).
#[pyfunction]
#[allow(clippy::too_many_arguments)]
pub fn preview_sample_rows_v1<'py>(
    py: Python<'py>,
    law: &Bound<'py, PyAny>,
    results: &Bound<'py, PyAny>,
    bevel_copy: &Bound<'py, PyAny>,
    domain_keys: &Bound<'py, PyAny>,
    loop_counts: &Bound<'py, PyAny>,
    tokens: &Bound<'py, PyAny>,
    index: &Bound<'py, PyAny>,
    vertex_starts: &Bound<'py, PyAny>,
    partners: &Bound<'py, PyAny>,
    wall_splits: &Bound<'py, PyAny>,
    alpha: &Bound<'py, PyAny>,
    origins: bool,
) -> PyResult<Bound<'py, PyAny>> {
    match rows(py, law, results, bevel_copy, domain_keys, loop_counts, tokens, index, vertex_starts, partners, wall_splits, alpha, origins) {
        Ok(answer) => Ok(answer),
        Err(reason) => declined(py, reason),
    }
}

#[allow(clippy::too_many_arguments)]
fn rows<'py>(
    py: Python<'py>,
    law: &Bound<'py, PyAny>,
    results: &Bound<'py, PyAny>,
    bevel_copy: &Bound<'py, PyAny>,
    domain_keys: &Bound<'py, PyAny>,
    loop_counts: &Bound<'py, PyAny>,
    tokens: &Bound<'py, PyAny>,
    index: &Bound<'py, PyAny>,
    vertex_starts: &Bound<'py, PyAny>,
    partners: &Bound<'py, PyAny>,
    wall_splits: &Bound<'py, PyAny>,
    alpha: &Bound<'py, PyAny>,
    want_origins: bool,
) -> Result<Bound<'py, PyAny>, Decline> {
    let law = law_of(law)?;
    let results = items(results, "the results")?;
    let keys = items(domain_keys, "the domain keys")?;
    let loop_counts = items(loop_counts, "the loop counts")?;
    let tokens = items(tokens, "the tokens")?;
    let starts: Vec<isize> = items(vertex_starts, "the vertex starts")?.iter().map(|item| item.extract::<isize>()).collect::<PyResult<_>>().map_err(fail)?;
    let partners = items(partners, "the partners")?;
    let wall_splits = items(wall_splits, "the wall splits")?;
    if loop_counts.len() < keys.len() || tokens.len() < keys.len() || starts.len() < keys.len() + 1 {
        return Err("the mesh's domain tables are shorter than its domains".to_string());
    }
    let index_rows: usize = index.len().map_err(fail)?;
    // `by_key` of the oracle: a dictionary of the same tuple keys (the bevel copy over its results)
    let by_key = PyDict::new(py);
    let key_of = |item: &Bound<'py, PyAny>| -> PyResult<Bound<'py, PyAny>> {
        Ok(PyTuple::new(py, [item.getattr(intern!(py, "patch_id"))?, item.getattr(intern!(py, "domain_id"))?])?.into_any())
    };
    for item in &results {
        by_key.set_item(key_of(item).map_err(fail)?, item).map_err(fail)?;
    }
    if !bevel_copy.is_none() {
        by_key.set_item(key_of(bevel_copy).map_err(fail)?, bevel_copy).map_err(fail)?;
    }
    let names = (
        intern!(py, "alpha_interval"), intern!(py, "parametric"), intern!(py, "structure_digest"), intern!(py, "status"), intern!(py, "low"),
        intern!(py, "high"), intern!(py, "approximate"), intern!(py, "approximate_rate"), intern!(py, "normals_alpha"),
    );
    let empty_text = PyString::new(py, "").into_any();
    let empty_tuple = PyTuple::empty(py).into_any();
    let zero = PyFloat::new(py, 0.0).into_any();
    let nan = PyFloat::new(py, f64::NAN).into_any();
    let none = py.None().into_bound(py);
    let mut rows: Vec<Bound<'py, PyAny>> = Vec::with_capacity(keys.len());
    let mut start: i64 = 0;
    for (number, key) in keys.iter().enumerate() {
        let result = by_key.get_item(key).map_err(fail)?.ok_or_else(|| "a domain of the mesh is not among the results".to_string())?;
        let count = int_of(&loop_counts[number]).map_err(fail)?;
        let count_value: i64 = count.extract().map_err(fail)?;
        let token = tokens[number].str().map_err(fail)?.into_any();
        let (low_at, high_at) = (starts[number], starts[number + 1]);
        if low_at < 0 || high_at < low_at || high_at as usize > index_rows {
            return Err("a domain's vertices are outside the frame's index".to_string());
        }
        let vertices = index.get_item(slice(py, low_at, high_at).map_err(fail)?).map_err(fail)?;
        let vertex_count = (high_at - low_at) as usize;
        let mine = if number < partners.len() {
            let values: Vec<Bound<'py, PyAny>> = items(&partners[number], "a domain's partners")?.iter().map(int_of).collect::<PyResult<_>>().map_err(fail)?;
            PyTuple::new(py, values).map_err(fail)?.into_any()
        } else {
            empty_tuple.clone()
        };
        let splits = if number < wall_splits.len() { wall_splits[number].clone() } else { empty_tuple.clone() };
        let split_items = items(&splits, "a domain's wall splits")?;
        let interval = attr_or_none(&result, names.0).map_err(fail)?;
        let certificate = attr_or_none(&result, names.1).map_err(fail)?;
        let (slopes, uv_slopes, markers) = certificate_slopes(&law, certificate.as_ref(), vertex_count, &count, alpha, &split_items)?;
        let (status, low, high) = match &interval {
            None => (empty_text.clone(), nan.clone(), none.clone()),
            Some(interval) => {
                let high = interval.getattr(names.5).map_err(fail)?;
                (
                    interval.getattr(names.3).map_err(fail)?.str().map_err(fail)?.into_any(),
                    law.float(&interval.getattr(names.4).map_err(fail)?).map_err(fail)?,
                    if high.is_none() { none.clone() } else { law.float(&high).map_err(fail)? },
                )
            }
        };
        let (approximate, rate, normal, limits, floors) = match (&slopes, &certificate) {
            (Some(_), Some(certificate)) => {
                let approximate = attr_or(certificate, names.6, &empty_tuple).map_err(fail)?;
                let approximate = if approximate.is_truthy().map_err(fail)? { tuple_of(&approximate).map_err(fail)? } else { empty_tuple.clone() };
                let rate = attr_or(certificate, names.7, &zero).map_err(fail)?;
                let rate = law.float(if rate.is_truthy().map_err(fail)? { &rate } else { &zero }).map_err(fail)?;
                let normals = attr_or(&result, names.8, &zero).map_err(fail)?;
                let normal = if normals.is_truthy().map_err(fail)? { normals } else { certificate.getattr(intern!(py, "alpha")).map_err(fail)? };
                (
                    approximate,
                    rate,
                    law.float(&normal).map_err(fail)?,
                    law.limits(certificate, vertex_count, &law.limit_field).map_err(fail)?.unwrap_or_else(|| none.clone()),
                    law.limits(certificate, vertex_count, &law.floor_field).map_err(fail)?.unwrap_or_else(|| none.clone()),
                )
            }
            _ => (empty_tuple.clone(), zero.clone(), nan.clone(), none.clone(), none.clone()),
        };
        let values: [Bound<'py, PyAny>; 22] = [
            int_of(&result.getattr(intern!(py, "patch_id")).map_err(fail)?).map_err(fail)?,
            result.getattr(intern!(py, "domain_id")).map_err(fail)?.str().map_err(fail)?.into_any(),
            token,
            attr_or(&result, names.2, &empty_text).map_err(fail)?.str().map_err(fail)?.into_any(),
            status,
            low,
            high,
            vertices,
            start.into_bound_py_any(py).map_err(fail)?,
            count,
            interval.unwrap_or_else(|| none.clone()),
            slopes.unwrap_or_else(|| none.clone()),
            uv_slopes.unwrap_or_else(|| none.clone()),
            markers,
            approximate,
            rate,
            mine,
            limits,
            floors,
            normal,
            tuple_of(&splits).map_err(fail)?,
            none.clone(),
        ];
        let row = alloc(py, &law.class).map_err(fail)?;
        for (name, value) in law.names.iter().zip(values.iter()) {
            set_slot(&row, name, value).map_err(fail)?;
        }
        rows.push(row);
        start += count_value;
    }
    let origins = if want_origins {
        let found = PyDict::new(py);
        let mut materialized = Materialized::default();
        for item in &results {
            if !materialized.of(item).map_err(fail)? {
                continue;
            }
            let Some(certificate) = attr_or_none(item, names.1).map_err(fail)? else {
                continue;
            };
            if certificate.getattr(intern!(py, "markers")).map_err(fail)?.is_truthy().map_err(fail)? {
                continue;
            }
            if !certificate.getattr(intern!(py, "vertex_count")).map_err(fail)?.gt(0_i64).map_err(fail)? {
                continue;
            }
            found.set_item(int_of(&item.getattr(intern!(py, "patch_id")).map_err(fail)?).map_err(fail)?, item).map_err(fail)?;
        }
        found.into_any()
    } else {
        none
    };
    Ok(PyTuple::new(py, [PyTuple::new(py, rows).map_err(fail)?.into_any(), origins]).map_err(fail)?.into_any())
}
