//! Blender-facing handles retain Rust data only. The process check also rejects inherited handles after fork.
use cftuv_core::coverage::Partition;
use cftuv_domain_topology::{
    BoundGeometry, DomainPreparation, PreparedSupports, SourcePreparation, StripInstances,
};
use pyo3::exceptions::{PyRuntimeError, PyValueError};
use pyo3::prelude::*;
use pyo3::types::PyBytes;
use std::collections::BTreeMap;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::Arc;

pub(crate) fn check_process(pid: u32) -> PyResult<()> {
    if pid != std::process::id() {
        return Err(PyRuntimeError::new_err(
            "DOMAIN_PREPARATION_PROCESS_MISMATCH",
        ));
    }
    Ok(())
}

#[pyclass(frozen, module = "cftuv_native._core")]
pub struct OwnedSources {
    graph: Arc<SourcePreparation>,
    pid: u32,
}

#[pyfunction]
pub fn prepare_domain_sources_v1(py: Python<'_>, facts: &[u8]) -> OwnedSources {
    let graph = py.detach(|| Arc::new(SourcePreparation::new(facts)));
    OwnedSources {
        graph,
        pid: std::process::id(),
    }
}

#[pymethods]
impl OwnedSources {
    pub fn response<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyBytes>> {
        check_process(self.pid)?;
        let bytes = py
            .detach(|| self.graph.response())
            .map_err(PyValueError::new_err)?;
        Ok(PyBytes::new(py, &bytes))
    }

    pub fn bind_geometry(&self, py: Python<'_>, facts: &[u8]) -> PyResult<OwnedGeometry> {
        check_process(self.pid)?;
        let binding = py
            .detach(|| self.graph.bind_geometry(facts))
            .map_err(PyValueError::new_err)?;
        Ok(OwnedGeometry {
            binding: Arc::new(binding),
            pid: self.pid,
        })
    }

    pub fn bind_topology(&self, py: Python<'_>, facts: &[u8]) -> PyResult<OwnedDomain> {
        check_process(self.pid)?;
        let domain = py.detach(|| self.graph.bind_topology(facts));
        Ok(OwnedDomain {
            domain: Arc::new(domain),
            faces: Default::default(),
            pid: self.pid,
        })
    }
}

#[pyclass(frozen, module = "cftuv_native._core")]
pub struct OwnedGeometry {
    binding: Arc<BoundGeometry>,
    pid: u32,
}

#[pymethods]
impl OwnedGeometry {
    pub fn prepare_supports(&self, py: Python<'_>, facts: &[u8]) -> PyResult<OwnedSupports> {
        check_process(self.pid)?;
        let prepared = py
            .detach(|| self.binding.prepare_supports(facts))
            .map_err(PyValueError::new_err)?;
        Ok(OwnedSupports {
            prepared,
            pid: self.pid,
        })
    }

    pub fn response<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyBytes>> {
        check_process(self.pid)?;
        let bytes = py
            .detach(|| self.binding.response())
            .map_err(PyValueError::new_err)?;
        Ok(PyBytes::new(py, &bytes))
    }
    pub fn bind_topology(&self, py: Python<'_>, facts: &[u8]) -> PyResult<OwnedDomain> {
        check_process(self.pid)?;
        let domain = py
            .detach(|| self.binding.bind_topology(facts))
            .map_err(PyValueError::new_err)?;
        Ok(OwnedDomain {
            domain: Arc::new(domain),
            faces: Default::default(),
            pid: self.pid,
        })
    }
}

#[pyclass(frozen, module = "cftuv_native._core")]
pub struct OwnedSupports {
    prepared: PreparedSupports,
    pid: u32,
}

/// Both exact raw geometries and their noise coordinates remain in Rust until the batch call.
#[pyclass(frozen, module = "cftuv_native._core")]
pub struct OwnedDensityCorner {
    data: cftuv_domain_topology::DensityCorner,
    pid: u32,
}

impl OwnedDensityCorner {
    pub(crate) fn get(&self) -> PyResult<&cftuv_domain_topology::DensityCorner> {
        check_process(self.pid)?;
        Ok(&self.data)
    }
}

#[pymethods]
impl OwnedSupports {
    pub fn density_corner(
        &self,
        py: Python<'_>,
        first_use: &str,
        last_use: &str,
        anchor: &str,
    ) -> PyResult<OwnedDensityCorner> {
        check_process(self.pid)?;
        let data = py
            .detach(|| self.prepared.density_corner(first_use, last_use, anchor))
            .map_err(PyValueError::new_err)?;
        Ok(OwnedDensityCorner {
            data,
            pid: self.pid,
        })
    }

    #[pyo3(signature=(first_use,last_use,anchor,source,count,orientation,canonical=None,rays=None))]
    pub fn angular_fan<'py>(
        &self,
        py: Python<'py>,
        first_use: &str,
        last_use: &str,
        anchor: &str,
        source: bool,
        count: i32,
        orientation: i8,
        canonical: Option<(String, String)>,
        rays: Option<Vec<(i64, i64)>>,
    ) -> PyResult<Bound<'py, PyBytes>> {
        check_process(self.pid)?;
        let bytes = py
            .detach(|| {
                self.prepared.angular_fan(
                    first_use,
                    last_use,
                    anchor,
                    source,
                    count,
                    orientation,
                    canonical.as_ref().map(|(n, d)| (n.as_str(), d.as_str())),
                    rays.as_deref(),
                )
            })
            .map_err(PyValueError::new_err)?;
        Ok(PyBytes::new(py, &bytes))
    }

    /// One angular spec's binding reasons on both resident charts: `CERTIFIED`, or `DEFER` with the reason the frozen
    /// reference must decide it (EVALUATION_BINDING_REASONS_NATIVE_V1).
    pub fn binding_reasons<'py>(&self, py: Python<'py>, facts: &[u8]) -> PyResult<Bound<'py, PyBytes>> {
        check_process(self.pid)?;
        let bytes = py
            .detach(|| self.prepared.binding_reasons(facts))
            .map_err(PyValueError::new_err)?;
        Ok(PyBytes::new(py, &bytes))
    }

    /// `_density_ideal_is_subturn_feasible` of one chart's principal fan, or `None` when the reference must decide it.
    #[allow(clippy::too_many_arguments)]
    pub fn subturn_feasible(
        &self,
        py: Python<'_>,
        first_use: &str,
        last_use: &str,
        anchor: &str,
        source: bool,
        count: i32,
        orientation: i8,
        q: u8,
    ) -> PyResult<Option<bool>> {
        check_process(self.pid)?;
        Ok(py.detach(|| self.prepared.subturn_feasible(first_use, last_use, anchor, source, count, orientation, q)))
    }

    /// The strip arrival law of every support segment of one ChainUse on one chart (ARRIVAL_LAWS_NATIVE_V1).
    pub fn strip_laws<'py>(&self, py: Python<'py>, use_id: &str, source: bool) -> PyResult<Bound<'py, PyBytes>> {
        check_process(self.pid)?;
        let bytes = py
            .detach(|| self.prepared.strip_laws(use_id, source))
            .map_err(PyValueError::new_err)?;
        Ok(PyBytes::new(py, &bytes))
    }

    /// The integer supports of one fan whose hidden rays are bound covectors, or `DEFER` and why (ARRIVAL_LAWS_NATIVE_V1).
    pub fn fan_laws<'py>(&self, py: Python<'py>, facts: &[u8]) -> PyResult<Bound<'py, PyBytes>> {
        check_process(self.pid)?;
        let bytes = py
            .detach(|| self.prepared.fan_laws(facts))
            .map_err(PyValueError::new_err)?;
        Ok(PyBytes::new(py, &bytes))
    }

    pub fn bind_topology(&self, py: Python<'_>, facts: &[u8]) -> PyResult<OwnedDomain> {
        check_process(self.pid)?;
        let domain = py
            .detach(|| self.prepared.bind_topology(facts))
            .map_err(PyValueError::new_err)?;
        Ok(OwnedDomain {
            domain: Arc::new(domain),
            faces: Default::default(),
            pid: self.pid,
        })
    }
    pub fn segments<'py>(
        &self,
        py: Python<'py>,
        use_id: &str,
        source: bool,
    ) -> PyResult<Bound<'py, PyBytes>> {
        check_process(self.pid)?;
        let bytes = py
            .detach(|| self.prepared.segments(use_id, source))
            .map_err(PyValueError::new_err)?;
        Ok(PyBytes::new(py, &bytes))
    }
}

#[pyclass(frozen, module = "cftuv_native._core")]
pub struct OwnedDomain {
    pub(crate) faces: crate::region_faces::DomainFaces,
    domain: Arc<DomainPreparation>,
    pid: u32,
}

impl OwnedDomain {
    pub(crate) fn retry_region(&self, data: Result<cftuv_domain_topology::RegionBridge, String>) -> PyResult<crate::region_bridge::OwnedRegionBridge> {
        check_process(self.pid)?;
        Ok(crate::region_bridge::OwnedRegionBridge {
            data, faces: Default::default(), domain_faces: self.faces.clone(), pid: self.pid,
        })
    }
}

#[pymethods]
impl OwnedDomain {
    pub fn topology_status(&self) -> PyResult<(&str, &str, usize, String)> {
        check_process(self.pid)?;
        Ok(self.domain.topology_status())
    }
    pub fn prepare_region_bridge(
        &self,
        py: Python<'_>,
        facts: &[u8],
    ) -> PyResult<crate::region_bridge::OwnedRegionBridge> {
        check_process(self.pid)?;
        Ok(crate::region_bridge::OwnedRegionBridge {
            data: py.detach(|| self.domain.prepare_region_bridge(facts)),
            faces: Default::default(),
            domain_faces: self.faces.clone(),
            pid: self.pid,
        })
    }

    pub fn topology_response<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyBytes>> {
        check_process(self.pid)?;
        let bytes = py
            .detach(|| self.domain.topology_response())
            .map_err(PyValueError::new_err)?;
        Ok(PyBytes::new(py, &bytes))
    }

    pub fn strip_instances(
        &self,
        requested: &str,
        resolutions: BTreeMap<String, String>,
    ) -> PyResult<StripInstances> {
        check_process(self.pid)?;
        self.domain
            .strip_instances(requested, &resolutions)
            .map_err(PyValueError::new_err)
    }

    pub fn certified_strip_instances(
        &self,
        requested: &str,
        kinds: BTreeMap<String, Option<String>>,
    ) -> PyResult<Option<BTreeMap<String, String>>> {
        check_process(self.pid)?;
        self.domain
            .certified_strip_instances(requested, &kinds)
            .map_err(PyValueError::new_err)
    }

    pub fn contact_boundary_indices(&self, source_physical_edge_id: &str) -> PyResult<Vec<usize>> {
        check_process(self.pid)?;
        self.domain
            .contact_boundary_indices(source_physical_edge_id)
            .map_err(PyValueError::new_err)
    }
}

/// Native numerical state is independent of interpreter lifetimes and callbacks.
struct ResidentRegions {
    _domain: Arc<DomainPreparation>,
    partitions: Vec<Arc<Partition>>,
    recovery: (Box<[u8]>, Box<[u8]>),
}

/// Adapter to the remaining Python result builders. Keeping the projections alive here
/// also prevents pointer reuse when low-level callers hold this adapter directly.
#[pyclass(frozen, module = "cftuv_native._core")]
pub struct CoverageBindings {
    resident: ResidentRegions,
    projections: Vec<Py<PyAny>>,
    pid: u32,
    calls: AtomicUsize,
    unmatched: AtomicUsize,
}

impl CoverageBindings {
    pub fn new(
        owner: &OwnedDomain,
        partitions: Vec<Arc<Partition>>,
        projections: Vec<Py<PyAny>>,
        snapshot: &[u8],
        request: &[u8],
    ) -> PyResult<Self> {
        check_process(owner.pid)?;
        Ok(Self {
            resident: ResidentRegions {
                _domain: owner.domain.clone(),
                partitions,
                recovery: (snapshot.into(), request.into()),
            },
            projections,
            pid: owner.pid,
            calls: AtomicUsize::new(0),
            unmatched: AtomicUsize::new(0),
        })
    }

    pub fn partition(&self, operand: &Bound<'_, PyAny>) -> PyResult<Option<Arc<Partition>>> {
        check_process(self.pid)?;
        let index = self
            .projections
            .iter()
            .position(|projection| projection.is(operand));
        if index.is_none() {
            self.unmatched.fetch_add(1, Ordering::Relaxed);
        }
        Ok(index.map(|i| self.resident.partitions[i].clone()))
    }

    pub fn used(&self) {
        self.calls.fetch_add(1, Ordering::Relaxed);
    }
}

#[pymethods]
impl CoverageBindings {
    pub fn recovery_inputs<'py>(
        &self,
        py: Python<'py>,
    ) -> PyResult<(Bound<'py, PyBytes>, Bound<'py, PyBytes>)> {
        check_process(self.pid)?;
        let (snapshot, request) = &self.resident.recovery;
        Ok((PyBytes::new(py, snapshot), PyBytes::new(py, request)))
    }

    pub fn stats(&self) -> (usize, usize, usize) {
        (
            self.resident.partitions.len(),
            self.calls.load(Ordering::Relaxed),
            self.unmatched.load(Ordering::Relaxed),
        )
    }
}
