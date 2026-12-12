//! The host supplies frozen wire bytes once. Native tasks borrow slices only until the detached call returns.

use std::collections::HashMap;
use std::sync::Arc;

use cftuv_tick::EngineSession;
use pyo3::exceptions::{PyRuntimeError, PyValueError};
use pyo3::prelude::*;
use pyo3::types::PyBytes;

use crate::tick_batch::{run_grouped, Stop, TickCancelV1};
use crate::tick_domain::TickDomain;

#[pyclass(frozen, module = "cftuv_native._core")]
pub struct EngineSessionV1 {
    pub(crate) inner: Arc<EngineSession>,
}

impl EngineSessionV1 {
    pub(crate) fn check(&self) -> PyResult<()> {
        self.inner.check().map_err(PyRuntimeError::new_err)
    }

    fn batch<'a, T: Sync, R: Send>(
        &self,
        py: Python<'_>,
        entries: &[(&'a str, T)],
        threads: usize,
        cancel: Option<Bound<'_, TickCancelV1>>,
        work: impl Fn(&str, &T) -> Result<R, String> + Sync,
    ) -> PyResult<Vec<R>> {
        self.check()?;
        let flag = cancel.as_ref().map(|token| token.get());
        let cancelled = || flag.is_some_and(TickCancelV1::is_set);
        let answers = py
            .detach(|| run_grouped(threads, entries, |(key, _)| *key, cancelled, |(key, value)| work(key, value)))
            .map_err(PyValueError::new_err)?;
        self.check()?;
        if cancelled() {
            return Err(PyRuntimeError::new_err("RUN:CANCELLED"));
        }
        answers
            .into_iter()
            .map(|answer| match answer {
                Ok(Ok(value)) => Ok(value),
                Ok(Err(reason)) | Err(Stop::Panic(reason)) => Err(PyRuntimeError::new_err(reason)),
                Err(Stop::Cancelled) => Err(PyRuntimeError::new_err("RUN:CANCELLED")),
            })
            .collect()
    }
}

#[pymethods]
impl EngineSessionV1 {
    #[new]
    #[pyo3(signature = (source_revision, generation = 0, result_limit = 134217728))]
    fn new(source_revision: String, generation: u64, result_limit: usize) -> PyResult<Self> {
        if source_revision.is_empty() {
            return Err(PyValueError::new_err("INPUT:ENGINE_SOURCE_REVISION_EMPTY"));
        }
        Ok(Self { inner: Arc::new(EngineSession::new(source_revision, generation, result_limit)) })
    }

    #[getter]
    fn session_id(&self) -> u64 {
        self.inner.session_id()
    }

    #[getter]
    fn source_revision(&self) -> &str {
        self.inner.source_revision()
    }

    #[getter]
    fn generation(&self) -> u64 {
        self.inner.generation()
    }

    #[pyo3(signature = (entries, threads = 1, cancel = None))]
    fn open_v1(
        &self,
        py: Python<'_>,
        entries: Vec<(String, Bound<'_, PyBytes>)>,
        threads: usize,
        cancel: Option<Bound<'_, TickCancelV1>>,
    ) -> PyResult<Vec<TickDomain>> {
        let wires: Vec<_> = entries.iter().map(|(key, wire)| (key.as_str(), wire.as_bytes())).collect();
        let handles = self.batch(py, &wires, threads, cancel, |key, wire| self.inner.open(key, wire))?;
        handles
            .into_iter()
            .map(|domain| {
                domain.check_owner(&self.inner).map_err(PyRuntimeError::new_err)?;
                Ok(TickDomain { domain })
            })
            .collect()
    }

    #[pyo3(signature = (keys, threads = 1, cancel = None))]
    fn warm_v1(&self, py: Python<'_>, keys: Vec<String>, threads: usize, cancel: Option<Bound<'_, TickCancelV1>>) -> PyResult<Vec<String>> {
        let entries: Vec<_> = keys.iter().map(|key| (key.as_str(), ())).collect();
        self.batch(py, &entries, threads, cancel, |key, _| Ok(self.inner.domain(key)?.warm().err().unwrap_or_default()))
    }

    fn drop_v1(&self, py: Python<'_>, keys: Vec<String>) -> usize {
        py.detach(|| keys.iter().filter(|key| self.inner.drop_domain(key)).count())
    }

    fn cancel(&self) {
        self.inner.cancel();
    }

    fn release(&self, py: Python<'_>) {
        py.detach(|| self.inner.release());
    }

    fn stats(&self) -> HashMap<&'static str, u64> {
        self.inner.stats()
    }

    fn publish_results(&self, frame_id: u64, records: Vec<Bound<'_, crate::commit_store::CommitRecordV1>>) -> PyResult<()> {
        self.check()?;
        let selected = records.iter().map(|record| Arc::clone(&record.get().rows)).collect();
        self.inner.results.publish(frame_id, selected);
        self.check()
    }

    fn clear_results(&self, py: Python<'_>) {
        py.detach(|| self.inner.results.clear());
    }

    fn result_stats(&self) -> HashMap<&'static str, usize> {
        crate::commit_store::stats(&self.inner.results)
    }
}
