//! FRAME_TALLY_NATIVE_V1 (DRAG-FULL, part 1): the walks of a drag frame's tail over every domain result, in Rust.
//!
//! Each function mirrors one per-domain walk of the host (`cftuv/envelope_frame_tally.py`) and reads the results through the same attributes
//! (properties and the result's own attribute lookup run as they run for the reference): `lean_counter_totals_v1` - `lean_counter_walk` (the lean
//! counters of a lean run); `backend_groups_v1` - `backend_walk` (the results grouped by the record each carries: a run's domains share a handful of
//! immutable records, so the backend summary reads a record once per group). A value the walk does not read as the reference reads it raises:
//! the host then walks the results itself, by name (`FRAME_TALLY_RAISED_<walk>`).

use pyo3::exceptions::{PyAttributeError, PyTypeError};
use pyo3::prelude::*;
use pyo3::types::{PyList, PyString, PyTuple};

use crate::mesh_assembly::items;

/// The version of the tallies the host shim is written for (`FRAME_TALLY_SCHEMA` of `cftuv_native`).
pub(crate) const FRAME_TALLY_SCHEMA: u32 = 1;

fn seq<'py>(value: &Bound<'py, PyAny>, what: &str) -> PyResult<Vec<Bound<'py, PyAny>>> {
    items(value, what).map_err(PyTypeError::new_err)
}

/// One counter pair: unpacked as two values (anything else raises), its value added to the total of its name when the name is a text of `names`.
fn add_pair<'py>(pair: &Bound<'py, PyAny>, names: &[String], totals: &mut [Bound<'py, PyAny>]) -> PyResult<()> {
    let pair = pair.cast::<PyTuple>().map_err(|_| PyTypeError::new_err("FRAME_TALLY: a counter is not a (name, value) pair"))?;
    if pair.len() != 2 {
        return Err(PyTypeError::new_err("FRAME_TALLY: a counter is not a (name, value) pair"));
    }
    let key = pair.get_borrowed_item(0)?;
    let Ok(key) = key.cast::<PyString>() else {
        return Ok(());
    };
    let key = key.to_str()?;
    if let Some(at) = names.iter().position(|name| name == key) {
        totals[at] = totals[at].add(pair.get_borrowed_item(1)?)?;
    }
    Ok(())
}

/// `item.lean and item.placement != rebased`, read in that order (the placement only of a lean result).
fn lean_kept(item: &Bound<'_, PyAny>, rebased: &Bound<'_, PyAny>) -> PyResult<bool> {
    let py = item.py();
    Ok(item.getattr(pyo3::intern!(py, "lean"))?.is_truthy()? && item.getattr(pyo3::intern!(py, "placement"))?.ne(rebased)?)
}

/// `(lean, materialized, totals)` of `lean_counter_walk`: the lean results not rebased, the materialized results not rebased, and per name of
/// `names` the sum of that counter over the lean results not rebased (a counter pair whose name is not a text is not one of them).
#[pyfunction]
pub fn lean_counter_totals_v1<'py>(py: Python<'py>, results: &Bound<'py, PyAny>, rebased: &Bound<'py, PyAny>, names: Vec<String>) -> PyResult<(usize, usize, Bound<'py, PyTuple>)> {
    let results = seq(results, "the results")?;
    let zero = 0_i64.into_pyobject(py)?.into_any();
    let mut totals: Vec<Bound<'py, PyAny>> = names.iter().map(|_| zero.clone()).collect();
    let mut lean = 0;
    for item in &results {
        if !lean_kept(item, rebased)? {
            continue;
        }
        lean += 1;
        let counters = item.getattr(pyo3::intern!(py, "counters"))?;
        // a tuple of pairs (every lean result's) is read in place, borrowed; anything else through the iteration protocol
        let pairs: Vec<Bound<'py, PyAny>> = match counters.cast::<PyTuple>() {
            Ok(tuple) => {
                for pair in tuple.iter_borrowed() {
                    add_pair(&pair, &names, &mut totals)?;
                }
                continue;
            }
            Err(_) => counters.try_iter()?.collect::<PyResult<_>>()?,
        };
        for pair in &pairs {
            add_pair(pair, &names, &mut totals)?;
        }
    }
    let mut materialized = 0;
    for item in &results {
        if item.getattr(pyo3::intern!(py, "is_materialized"))?.is_truthy()? && item.getattr(pyo3::intern!(py, "placement"))?.ne(rebased)? {
            materialized += 1;
        }
    }
    Ok((lean, materialized, PyTuple::new(py, totals)?))
}

/// The attribute, or `None` as the reference's three-argument `getattr` gives it: only `AttributeError` reads as `None`.
fn attr_or_none<'py>(item: &Bound<'py, PyAny>, name: &Bound<'py, PyString>) -> PyResult<Option<Bound<'py, PyAny>>> {
    match item.getattr(name) {
        Ok(value) if value.is_none() => Ok(None),
        Ok(value) => Ok(Some(value)),
        Err(error) if error.is_instance_of::<PyAttributeError>(item.py()) => Ok(None),
        Err(error) => Err(error),
    }
}

/// `(groups, cached)` of `backend_walk`: `cached` - the results whose placement is `cached` (with or without a record); `groups` -
/// `[(record, fresh, [patch_id, ...])]` of the results carrying a record, one group per record object and freshness (placement not `cached`) in
/// the order of their first result, the patch ids (the results' own, as Python integers) in the order of the results.
#[pyfunction]
pub fn backend_groups_v1<'py>(py: Python<'py>, results: &Bound<'py, PyAny>, cached: &Bound<'py, PyAny>) -> PyResult<(Bound<'py, PyList>, usize)> {
    let results = seq(results, "the results")?;
    let mut groups: Vec<(Bound<'py, PyAny>, bool, Vec<i64>)> = Vec::new();
    let mut hits = 0;
    let field = pyo3::intern!(py, "backend_record");
    for item in &results {
        let record = attr_or_none(item, field)?;
        let fresh = item.getattr(pyo3::intern!(py, "placement"))?.ne(cached)?;
        hits += usize::from(!fresh);
        let Some(record) = record else {
            continue;
        };
        let patch_id: i64 = py.get_type::<pyo3::types::PyInt>().call1((item.getattr(pyo3::intern!(py, "patch_id"))?,))?.extract()?;
        match groups.iter_mut().find(|(known, known_fresh, _)| known.is(&record) && *known_fresh == fresh) {
            Some((_, _, patches)) => patches.push(patch_id),
            None => groups.push((record, fresh, vec![patch_id])),
        }
    }
    let rows = PyList::empty(py);
    for (record, fresh, patches) in groups {
        rows.append((record, fresh, PyList::new(py, patches)?))?;
    }
    Ok((rows, hits))
}
