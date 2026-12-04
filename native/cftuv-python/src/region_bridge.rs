//! The native polygon is consumed by the skeleton before a downstream diagnostic
//! client may request its ordinary Python projection.
use super::domain_preparation::check_process;
use cftuv_domain_topology::RegionBridge;
use cftuv_skeleton::polygon::Polygon;
use pyo3::{exceptions::PyValueError, prelude::*, types::PyBytes};

#[pyclass(frozen, module = "cftuv_native._core")]
pub struct OwnedRegionBridge {
    pub(crate) faces: std::sync::Mutex<crate::region_faces::FaceStage>,
    pub(crate) domain_faces: crate::region_faces::DomainFaces,
    pub(crate) data: Result<RegionBridge, String>,
    pub(crate) pid: u32,
}

impl OwnedRegionBridge {
    pub(crate) fn ready(&self) -> PyResult<&RegionBridge> {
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
    pub fn request_faces(&self) -> PyResult<()> {
        check_process(self.pid)?;
        *self.faces.lock().unwrap() = crate::region_faces::FaceStage::Requested;
        Ok(())
    }

    pub fn decline_face_caps(&self) -> PyResult<()> {
        check_process(self.pid)?;
        *self.faces.lock().unwrap() = crate::region_faces::FaceStage::Declined("FACE_PARTITION_REFERENCE_REQUIRED: crowded search caps replaced".into());
        Ok(())
    }

    #[getter]
    pub fn face_status(&self) -> PyResult<String> {
        check_process(self.pid)?;
        Ok(self.faces.lock().unwrap().status().into())
    }

    pub fn saved_skeleton(&self) -> PyResult<crate::saved_skeleton::SavedRegionSkeleton> {
        check_process(self.pid)?;
        Ok(crate::saved_skeleton::SavedRegionSkeleton { skeleton: self.faces.lock().unwrap().saved()?, pid: self.pid })
    }

    pub fn face_result(&self, py: Python<'_>, work_budget: &Bound<'_, PyAny>) -> PyResult<Option<Py<PyAny>>> {
        check_process(self.pid)?;
        self.faces.lock().unwrap().result(py, work_budget)
    }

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
