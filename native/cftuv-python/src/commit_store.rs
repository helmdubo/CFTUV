//! A CFCB lease crosses to Python with just its frame and eight dispatch labels.

use std::collections::HashMap;
use std::sync::Arc;

use cftuv_tick::commit_store::{labels, CommitRows, CommitStore};
use pyo3::exceptions::PyValueError;
use pyo3::prelude::*;
use pyo3::types::{PyBytes, PyTuple};

#[pyclass(frozen, module = "cftuv_native._core")]
pub struct CommitRecordV1 {
    #[pyo3(get)]
    identity: Py<PyTuple>,
    rows: Arc<CommitRows>,
}

#[pymethods]
impl CommitRecordV1 {
    fn read<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyBytes>> {
        PyBytes::new_with(py, self.rows.byte_len(), |buffer| {
            self.rows.copy_into(buffer).map_err(PyValueError::new_err)
        })
    }
}

pub(crate) fn bind<'py>(
    py: Python<'py>,
    store: &CommitStore,
    frame_id: u64,
    data: Vec<u8>,
    resident_results: bool,
) -> PyResult<Bound<'py, PyAny>> {
    if resident_results {
        if let Some(labels) = labels(&data) {
            let identity = (frame_id, PyTuple::new(py, labels)?).into_pyobject(py)?.unbind();
            let rows = store.keep(frame_id, data);
            return Ok(Bound::new(py, CommitRecordV1 { identity, rows })?.into_any());
        }
    }
    // The ordinary CFCB reader names a malformed record for its own domain.
    store.exported_eagerly(data.len());
    Ok(PyBytes::new(py, &data).into_any())
}

pub(crate) fn stats(store: &CommitStore) -> HashMap<&'static str, usize> {
    store.stats()
}
