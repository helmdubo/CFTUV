//! A CFCB lease crosses to Python with just its frame and eight dispatch labels.

use std::collections::HashMap;
use std::sync::Arc;

use cftuv_tick::commit_store::{CommitData, CommitRows, CommitStore};
use pyo3::exceptions::PyValueError;
use pyo3::prelude::*;
use pyo3::types::{PyBytes, PyTuple};

#[pyclass(frozen, module = "cftuv_native._core")]
pub struct CommitRecordV1 {
    #[pyo3(get)]
    identity: Py<PyTuple>,
    pub(crate) rows: Arc<CommitRows>,
}

#[pymethods]
impl CommitRecordV1 {
    fn read<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyBytes>> {
        let data = py.detach(|| self.rows.read()).map_err(PyValueError::new_err)?;
        Ok(PyBytes::new(py, &data))
    }
}

pub(crate) fn bind<'py>(
    py: Python<'py>,
    store: &CommitStore,
    frame_id: u64,
    data: CommitData,
    resident_results: bool,
) -> PyResult<Bound<'py, PyAny>> {
    if resident_results {
        let identity = (frame_id, PyTuple::new(py, data.identity())?).into_pyobject(py)?.unbind();
        let rows = store
            .keep(frame_id, data)
            .map_err(|reason| PyValueError::new_err(reason.reason()))?;
        return Ok(Bound::new(py, CommitRecordV1 { identity, rows })?.into_any());
    }
    let data = store.eager(data).map_err(|reason| PyValueError::new_err(reason.reason()))?;
    Ok(PyBytes::new(py, &data).into_any())
}

pub(crate) fn stats(store: &CommitStore) -> HashMap<&'static str, usize> {
    store.stats()
}
