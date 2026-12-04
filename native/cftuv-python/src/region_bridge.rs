//! The native polygon is consumed by the skeleton before a downstream diagnostic
//! client may request its ordinary Python projection.
use super::domain_preparation::check_process;
use cftuv_domain_topology::RegionBridge;
use cftuv_skeleton::polygon::Polygon;
use pyo3::{exceptions::PyValueError, prelude::*, types::PyBytes};

#[pyclass(frozen, module = "cftuv_native._core")]
pub struct OwnedRegionBridge {
    pub(crate) data: Result<RegionBridge, String>,
    pub(crate) pid: u32,
}

impl OwnedRegionBridge {
    fn ready(&self) -> PyResult<&RegionBridge> {
        check_process(self.pid)?;
        self.data
            .as_ref()
            .map_err(|err| PyValueError::new_err(err.clone()))
    }
    pub(crate) fn polygon(&self) -> PyResult<&Polygon> {
        Ok(&self.ready()?.polygon)
    }
}

#[pymethods]
impl OwnedRegionBridge {
    #[getter]
    pub fn exact(&self) -> PyResult<bool> {
        check_process(self.pid)?;
        Ok(self.data.is_ok())
    }

    #[getter]
    pub fn vertex_count(&self) -> PyResult<usize> {
        Ok(self.polygon()?.vertex_count())
    }
    #[getter]
    pub fn reflex_count(&self) -> PyResult<usize> {
        Ok(self
            .polygon()?
            .loops
            .iter()
            .flat_map(|l| l.reflex_flags())
            .filter(|b| *b)
            .count())
    }
    #[getter]
    pub fn fan_edge_count(&self) -> PyResult<usize> {
        Ok(self.ready()?.fan_count())
    }

    pub fn response<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyBytes>> {
        check_process(self.pid)?;
        let bytes = py.detach(|| match &self.data {
            Ok(data) => data.response(),
            Err(detail) => serde_json::to_vec(
                &serde_json::json!({"outcome":"REFERENCE_REQUIRED","detail":detail}),
            )
            .unwrap(),
        });
        Ok(PyBytes::new(py, &bytes))
    }
}
