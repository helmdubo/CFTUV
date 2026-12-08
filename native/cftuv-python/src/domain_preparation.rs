//! Blender-facing handles retain Rust data only. The process check also rejects inherited handles after fork.
use cftuv_core::coverage::Partition;
use cftuv_domain_topology::{
    BoundGeometry, DomainPreparation, PreparedSupports, ResidentFan, SourcePreparation, StripInstances,
    SupportText,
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

/// PREPARED_DOMAIN_WIRE_V1: the facts a resident handle was built from, in the order the kernel passed them (`prepare_domain_sources_v1`,
/// `bind_geometry`, `prepare_supports`, `bind_topology`): the prepared wire carries them, and Rust replays the same program from them.
#[derive(Clone)]
pub(crate) struct ProgramFacts {
    pub sources: Arc<[u8]>,
    pub geometry: Option<Arc<[u8]>>,
    pub supports: Option<Arc<[u8]>>,
    pub topology: Option<(Arc<[u8]>, cftuv_prepared::TopologyOperand)>,
}

impl ProgramFacts {
    fn with(&self, edit: impl FnOnce(&mut ProgramFacts)) -> ProgramFacts {
        let mut next = self.clone();
        edit(&mut next);
        next
    }
}

#[pyclass(frozen, module = "cftuv_native._core")]
pub struct OwnedSources {
    graph: Arc<SourcePreparation>,
    pid: u32,
    facts: ProgramFacts,
}

#[pyfunction]
pub fn prepare_domain_sources_v1(py: Python<'_>, facts: &[u8]) -> OwnedSources {
    let graph = py.detach(|| Arc::new(SourcePreparation::new(facts)));
    OwnedSources {
        graph,
        pid: std::process::id(),
        facts: ProgramFacts { sources: Arc::from(facts), geometry: None, supports: None, topology: None },
    }
}

/// `(radicand, coefficient numerator, coefficient denominator)` per term of one covector component.
type WireTerms = Vec<(String, String, String)>;

/// SQUARE_CLASS_SYMPY_V1, for the differential test against `support_directions_native._project_unit`: the covector `G.(v / sqrt(q))` of one
/// unit row (`tangent_squared`: a face normal) as RESOLVE_ALPHAS writes it, or the name of the yield. Rationals are `(numerator, denominator)`.
#[pyfunction]
#[allow(clippy::type_complexity)]
pub fn resolve_alphas_unit_covector(
    gram: [(String, String); 4],
    vector: [(String, String); 2],
    squared: (String, String),
    tangent_squared: Option<(String, String)>,
) -> PyResult<(Option<(WireTerms, WireTerms)>, Option<String>)> {
    let rational = |(numerator, denominator): &(String, String)| -> PyResult<cftuv_core::rat::Rat> {
        let parse = |text: &str| text.parse::<cftuv_core::num::IBig>().map_err(|_| PyValueError::new_err("cftuv_native: not an integer ratio"));
        cftuv_core::rat::Rat::new(parse(numerator)?, parse(denominator)?).map_err(|_| PyValueError::new_err("cftuv_native: a zero denominator"))
    };
    let gram = [rational(&gram[0])?, rational(&gram[1])?, rational(&gram[2])?, rational(&gram[3])?];
    let vector = (rational(&vector[0])?, rational(&vector[1])?);
    let squared = rational(&squared)?;
    let tangent_squared = tangent_squared.as_ref().map(rational).transpose()?;
    Ok(match cftuv_domain_topology::unit_covector(&gram, &vector, &squared, tangent_squared.as_ref()) {
        Ok((x, y)) => {
            let wire = |terms: &[_]| -> WireTerms {
                terms
                    .iter()
                    .map(|(radicand, value): &(cftuv_core::num::UBig, cftuv_core::rat::Rat)| {
                        (radicand.to_string(), value.numerator().to_string(), value.denominator().to_string())
                    })
                    .collect()
            };
            (Some((wire(x.terms()), wire(y.terms()))), None)
        }
        Err(why) => (None, Some(why)),
    })
}

/// DENSITY_TURN_CERTIFIED_V1: `reference/validation._density_interval_contains_oriented_support_delta_exact` on rational supports (the angle
/// certificate of a Density-bounded domain), `(matches, None)` when proven, `(None, why)` when the reference decides. Rationals are
/// `(numerator, denominator)`; `gram` row-major, `ends` the interval ends over pi, `closed` their kinds, `ccw` the expected turn.
#[pyfunction]
#[allow(clippy::type_complexity, clippy::too_many_arguments)]
pub fn density_turn_certified(
    py: Python<'_>,
    gram: [(String, String); 4],
    owner: i8,
    incoming: [(String, String); 2],
    outgoing: [(String, String); 2],
    ccw: bool,
    ends: [(String, String); 2],
    closed: [bool; 2],
) -> (Option<bool>, Option<&'static str>) {
    let rational = |(numerator, denominator): &(String, String)| -> Option<cftuv_core::rat::Rat> {
        let parse = |text: &str| text.parse::<cftuv_core::num::IBig>().ok();
        cftuv_core::rat::Rat::new(parse(numerator)?, parse(denominator)?).ok()
    };
    let read = || -> Option<_> {
        let [g00, g01, g10, g11] = [rational(&gram[0])?, rational(&gram[1])?, rational(&gram[2])?, rational(&gram[3])?];
        Some((
            [[g00, g01], [g10, g11]],
            [rational(&incoming[0])?, rational(&incoming[1])?],
            [rational(&outgoing[0])?, rational(&outgoing[1])?],
            [rational(&ends[0])?, rational(&ends[1])?],
        ))
    };
    let Some((gram, incoming, outgoing, ends)) = read() else {
        return (None, Some("INVALID_OPERANDS"));
    };
    if !matches!(owner, -1 | 1) {
        return (None, Some("UNSUPPORTED_DECLARATION"));
    }
    let turn = if ccw { cftuv_snapshot::model::Turn::Ccw } else { cftuv_snapshot::model::Turn::Cw };
    let sympy_sqrt = |radicand: &cftuv_core::rat::Rat| cftuv_domain_topology::sympy_sqrt_class(radicand).map(|_| ());
    let verdict = py.detach(|| {
        cftuv_snapshot::angle::density_contains_turn(&gram, owner, &incoming, &outgoing, turn, [&ends[0], &ends[1]], closed, sympy_sqrt)
    });
    match verdict {
        Ok(matches) => (Some(matches), None),
        Err(why) => (None, Some(why)),
    }
}

/// The resident principal fan of two support normals in a synthetic Density chart, assembled as a prepared domain's
/// (`fan_handle`): `(handle, None)` or `(None, (code, detail))`. For the differential tests of the fan's consumers
/// (DENSITY_BINDINGS_NATIVE_V1) on charts no fixture has; rationals are `(numerator, denominator)`, `gram` row-major.
#[pyfunction]
#[allow(clippy::type_complexity)]
pub fn synthetic_principal_fan(
    gram: Vec<(String, String)>,
    owner: i8,
    normals: [[(String, String); 2]; 2],
    tangent_squared: [Option<(String, String)>; 2],
    count: i32,
    orientation: i8,
) -> (Option<OwnedAngularFan>, Option<(String, String)>) {
    match ResidentFan::synthetic_principal_text(&gram, owner, &normals, &tangent_squared, count, orientation) {
        Ok(fan) => (Some(OwnedAngularFan { fan: Arc::new(fan), pid: std::process::id() }), None),
        Err((code, detail)) => (None, Some((code.to_string(), detail))),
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
            facts: self.facts.with(|next| next.geometry = Some(Arc::from(facts))),
        })
    }

    pub fn bind_topology(&self, py: Python<'_>, facts: &[u8]) -> PyResult<OwnedDomain> {
        check_process(self.pid)?;
        let domain = py.detach(|| self.graph.bind_topology(facts));
        Ok(OwnedDomain {
            domain: Arc::new(domain),
            faces: Default::default(),
            pid: self.pid,
            facts: self.facts.with(|next| next.topology = Some((Arc::from(facts), cftuv_prepared::TopologyOperand::Sources))),
        })
    }
}

#[pyclass(frozen, module = "cftuv_native._core")]
pub struct OwnedGeometry {
    binding: Arc<BoundGeometry>,
    pid: u32,
    facts: ProgramFacts,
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
            facts: self.facts.with(|next| next.supports = Some(Arc::from(facts))),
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
            facts: self.facts.with(|next| next.topology = Some((Arc::from(facts), cftuv_prepared::TopologyOperand::Geometry))),
        })
    }
}

#[pyclass(frozen, module = "cftuv_native._core")]
pub struct OwnedSupports {
    pub(crate) prepared: PreparedSupports,
    pub(crate) pid: u32,
    pub(crate) facts: ProgramFacts,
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

    /// The exact fan of `angular_fan`, kept in Rust: `(handle, None)` or `(None, (code, detail))` with the wire's refusal
    /// (RESIDENT_FAN_NATIVE_V1).
    #[pyo3(signature=(first_use,last_use,anchor,source,count,orientation,canonical=None,rays=None))]
    #[allow(clippy::too_many_arguments)]
    pub fn fan_handle(
        &self,
        py: Python<'_>,
        first_use: &str,
        last_use: &str,
        anchor: &str,
        source: bool,
        count: i32,
        orientation: i8,
        canonical: Option<(String, String)>,
        rays: Option<Vec<(i64, i64)>>,
    ) -> PyResult<(Option<OwnedAngularFan>, Option<(String, String)>)> {
        check_process(self.pid)?;
        let fan = py.detach(|| {
            self.prepared.resident_fan(
                first_use,
                last_use,
                anchor,
                source,
                count,
                orientation,
                canonical.as_ref().map(|(n, d)| (n.as_str(), d.as_str())),
                rays.as_deref(),
            )
        });
        Ok(match fan {
            Ok(fan) => (Some(OwnedAngularFan { fan: Arc::new(fan), pid: self.pid }), None),
            Err((code, detail)) => (None, Some((code.to_string(), detail))),
        })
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

    /// `strip_laws` as typed rows: `(rows, None)` with `(plain, [8 decimal texts])` per segment, or `(None, (code, detail))`
    /// (RESIDENT_FAN_NATIVE_V1: no JSON on the hot path).
    #[allow(clippy::type_complexity)]
    pub fn strip_law_rows(
        &self,
        py: Python<'_>,
        use_id: &str,
        source: bool,
    ) -> PyResult<(Option<Vec<(bool, [String; 8])>>, Option<(String, String)>)> {
        check_process(self.pid)?;
        Ok(match py.detach(|| self.prepared.strip_law_rows(use_id, source)) {
            Ok(rows) => (Some(rows), None),
            Err((code, detail)) => (None, Some((code.to_string(), detail))),
        })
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
            facts: self.facts.with(|next| next.topology = Some((Arc::from(facts), cftuv_prepared::TopologyOperand::Supports))),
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

/// One resident Density fan; its consumers ask it directly and its rays are projected only on request.
#[pyclass(frozen, module = "cftuv_native._core")]
pub struct OwnedAngularFan {
    fan: Arc<ResidentFan>,
    pid: u32,
}

#[pymethods]
impl OwnedAngularFan {
    /// The `angular_fan` wire, for a consumer that projects the rays into SymPy.
    pub fn reply<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyBytes>> {
        check_process(self.pid)?;
        let bytes = self.fan.reply().map_err(PyValueError::new_err)?;
        Ok(PyBytes::new(py, &bytes))
    }

    pub fn support_ids(&self) -> PyResult<(String, String)> {
        check_process(self.pid)?;
        let (first, last) = self.fan.support_ids();
        Ok((first.to_string(), last.to_string()))
    }

    pub fn hidden_count(&self) -> PyResult<usize> {
        check_process(self.pid)?;
        Ok(self.fan.hidden_count())
    }

    /// `(dot sign, cos^2 numerator, denominator)` of the boundary turn, or `None` without hidden rays.
    pub fn turn_witness(&self) -> PyResult<Option<(i8, String, String)>> {
        check_process(self.pid)?;
        Ok(self.fan.turn_witness_text())
    }

    pub fn rays_rational(&self) -> PyResult<Option<bool>> {
        check_process(self.pid)?;
        Ok(self.fan.rays_rational())
    }

    pub fn sectors_hold(&self, q: u8) -> PyResult<Option<bool>> {
        check_process(self.pid)?;
        Ok(self.fan.sectors_hold(q))
    }

    pub fn rotation_holds(&self, expected: i8, denominator: u8) -> PyResult<Option<bool>> {
        check_process(self.pid)?;
        Ok(self.fan.rotation_holds(expected, denominator))
    }

    /// DENSITY_BINDINGS_NATIVE_V1: `None` when the reference's Density binding check (`verify_huber_density_direction_bindings`
    /// with `supplied` EMPTY certificates) passes on this fan, else the name of why the reference must decide it.
    #[allow(clippy::too_many_arguments)]
    pub fn density_bindings(
        &self,
        py: Python<'_>,
        gram: Vec<(String, String)>,
        inverse: Vec<(String, String)>,
        owner: i8,
        expected: i8,
        q: u8,
        supplied: usize,
    ) -> PyResult<Option<&'static str>> {
        check_process(self.pid)?;
        Ok(py
            .detach(|| self.fan.density_bindings_text(&gram, &inverse, owner, expected, q, supplied))
            .err())
    }

    /// `(supports, None)` with `(a, b, q numerator, q denominator, rescaled)` per hidden ray, or `(None, why)`: the bound
    /// ordinals read their integer covectors, the others their quarter-turn rays (RESIDENT_FAN_NATIVE_V1).
    pub fn arrival_supports(
        &self,
        py: Python<'_>,
        point: Vec<(String, String)>,
        inverse: Vec<(String, String)>,
        bound: Vec<(i32, String, String)>,
    ) -> PyResult<(Option<Vec<SupportText>>, Option<&'static str>)> {
        check_process(self.pid)?;
        Ok(match py.detach(|| self.fan.arrival_supports_text(&point, &inverse, &bound)) {
            Ok(supports) => (Some(supports), None),
            Err(why) => (None, Some(why)),
        })
    }
}

#[pyclass(frozen, module = "cftuv_native._core")]
pub struct OwnedDomain {
    pub(crate) faces: crate::region_faces::DomainFaces,
    pub(crate) domain: Arc<DomainPreparation>,
    pub(crate) pid: u32,
    pub(crate) facts: ProgramFacts,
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

    /// RESOLVE_ALPHAS_NATIVE_V1: `(names, kinds, window, None)` of the strip instances at the requested width (`numerator / denominator`, its
    /// `ExactScalar` text `requested`), or `(None, None, None, why)`: the reference resolves. `specs` are `(spec, ChainUse, component)` in the
    /// resolver's order; `window` is `(low numerator, low denominator, (high numerator, high denominator) | None)` or `None` (no window).
    #[allow(clippy::type_complexity)]
    pub fn resolve_alphas(
        &self,
        py: Python<'_>,
        supports: PyRef<'_, OwnedSupports>,
        specs: Vec<(String, String, String)>,
        numerator: &str,
        denominator: &str,
        requested: &str,
    ) -> PyResult<(
        Option<BTreeMap<String, String>>,
        Option<BTreeMap<String, Option<String>>>,
        Option<(String, String, Option<(String, String)>)>,
        Option<String>,
    )> {
        check_process(self.pid)?;
        check_process(supports.pid)?;
        let parse = |text: &str| text.parse::<cftuv_core::num::IBig>().map_err(|_| PyValueError::new_err("cftuv_native: the requested width is not an integer ratio"));
        let value = cftuv_core::rat::Rat::new(parse(numerator)?, parse(denominator)?)
            .map_err(|_| PyValueError::new_err("cftuv_native: the requested width has a zero denominator"))?;
        let specs: Vec<cftuv_domain_topology::AlphaSpec> = specs
            .into_iter()
            .map(|(spec, use_id, component)| cftuv_domain_topology::AlphaSpec { spec, use_id, component })
            .collect();
        let prepared = &supports.prepared;
        let domain = &self.domain;
        let resolution = py.detach(|| domain.resolve_alphas(prepared, &specs, &value, requested));
        Ok(match resolution {
            cftuv_domain_topology::Resolution::Names { names, kinds, window } => {
                let window = window.map(|(low, high)| {
                    (
                        low.numerator().to_string(),
                        low.denominator().to_string(),
                        high.map(|high| (high.numerator().to_string(), high.denominator().to_string())),
                    )
                });
                (Some(names), Some(kinds), window, None)
            }
            cftuv_domain_topology::Resolution::Defer(why) => (None, None, None, Some(why)),
        })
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
