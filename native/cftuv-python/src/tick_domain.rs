//! The pyo3 entry of the domain tick (TICK_DOMAIN_NATIVE_V1): one handle per prepared domain, opened from its wire (PREPARED_DOMAIN_WIRE_V1),
//! each tick ONE crossing under `py.detach` (`cftuv_tick::tick_domain`). The answer is TICK_BUFFERS_V1 bytes, or the name of the decline that
//! hands the whole domain to the Python reference (`TICK_DOMAIN_DECLINED:<reason>` in the host's ledger, `cftuv/envelope_tick_domain.py`).
//!
//! STICKY. A wire that does not open, a panic of the tick (`INTERNAL:TICK_DOMAIN_PANIC`) and every decline of `tick_domain` that
//! `Decline::sticky` names are kept on the handle: every later tick answers the same name without work, so a domain declined once stays on the
//! reference for the whole drag. A decline after the domain was answered is `AT_WIDTH:<reason>`, the one-way transition to the reference. A law or
//! an input of the run (`ENVELOPE_DEBUG_NO_UV_V1`, an unreadable width or offset: `UNSUPPORTED:` of the policy, `RUN:`) is declined per call
//! and not kept: it depends on the run, not on the domain.

use std::any::Any;
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::sync::Mutex;

use cftuv_tick::domain::{BUDGET_MODES, CHART_ORIENTATIONS, FACE_OUTCOMES, UV_DIRECT_STRIP};
use cftuv_tick::{tick_opened, Decline, DomainMemo, OpenedWire, PreparedDomain, TickPolicy};
use pyo3::prelude::*;
use pyo3::types::{PyBytes, PyDict};

/// The version of this entry (`tick_domain_open_v1`, `TickDomain.tick`); the host shim checks it. 2: the run passes its near-planar lift law
/// (`lift_law`, after `topology_law`).
pub const TICK_DOMAIN_SCHEMA: u32 = 2;
/// The name of a panic of the tick: an `INTERNAL` decline of the domain, kept.
pub(crate) const PANIC: &str = "TICK_DOMAIN_PANIC";
/// The coverage seam of a refusal wire (PREPARED_WIRE_REFUSAL_V1): a refused preparation has no coverage.
pub(crate) const REFUSED_COVERAGE: &str = "PREPARED_WIRE_PREPARATION_REFUSED";

pub(crate) fn panic_text(payload: &(dyn Any + Send)) -> String {
    let text = payload.downcast_ref::<&str>().map(|text| (*text).to_owned()).or_else(|| payload.downcast_ref::<String>().cloned());
    text.unwrap_or_else(|| "a panic without a message".to_owned()).chars().take(200).collect()
}

struct State {
    /// The opened wire: a prepared domain, or the refusal of its preparation (PREPARED_WIRE_REFUSAL_V1); `None` when the wire did not open.
    prepared: Option<OpenedWire>,
    memo: DomainMemo,
    declined: Option<String>,
    native: u64,
}

/// A prepared domain the tick answers, with what its ticks keep between widths.
#[pyclass(frozen, module = "cftuv_native._core")]
pub struct TickDomain {
    state: Mutex<State>,
}

pub(crate) const POISONED: &str = "INTERNAL:the tick state was poisoned by a panic";

type FaceRow = (Vec<i64>, String, Option<String>, String, Vec<(String, String)>);
type RegionRow = (String, String, String, String, String, Vec<FaceRow>);
pub(crate) type CoverageRows = (String, String, Vec<RegionRow>);

fn state_declined(declined: &Option<String>) -> String {
    declined.clone().unwrap_or_else(|| "INTERNAL:an open handle without its prepared domain".to_owned())
}

fn coverage_rows(prepared: &PreparedDomain, coverage: &cftuv_tick::coverage::DomainCoverage) -> CoverageRows {
    use cftuv_tick::coverage::sum_text;
    let regions = coverage
        .regions
        .iter()
        .map(|region| {
            let faces = region
                .faces
                .iter()
                .map(|face| {
                    let points = face.points.iter().map(|(x, y)| (sum_text(x), sum_text(y))).collect();
                    (face.owner.clone(), face.spec_id.clone(), face.instance_id.clone(), sum_text(&face.doubled_area), points)
                })
                .collect();
            let region_id = prepared.wire().regions[region.region].region_id.clone();
            (
                region_id,
                region.outcome.to_owned(),
                region.detail.clone(),
                sum_text(&region.doubled_area),
                region.polygon_doubled_area.to_string(),
                faces,
            )
        })
        .collect();
    (coverage.outcome.to_owned(), coverage.detail.clone(), regions)
}

/// Opens the handle of one domain from its wire: decoded and checked with no Python object. A wire the tick cannot read gives a handle that is
/// declined from the start (`TickDomain.declined`), not an exception.
#[pyfunction]
pub fn tick_domain_open_v1(py: Python<'_>, wire: &[u8]) -> TickDomain {
    py.detach(|| TickDomain::open_detached(wire))
}

/// TICK_CERTIFICATE_ORDER_V1: `parametric_enabled()` of this process, read where it reads it (the environment switch, by the tick's pure rule
/// `certificate_ordered_by`; a value that is not Unicode is ordered, as in Python): what every policy of a tick carries.
pub fn certificate_ordered() -> bool {
    switch_on(cftuv_tick::domain::CERTIFICATE_SWITCH)
}

/// A switch read as `parametric_enabled()` reads its own (unset or not Unicode: on).
fn switch_on(name: &str) -> bool {
    use cftuv_tick::domain::certificate_ordered_by;
    match std::env::var(name) {
        Ok(value) => certificate_ordered_by(Some(&value)),
        Err(std::env::VarError::NotPresent) => certificate_ordered_by(None),
        Err(std::env::VarError::NotUnicode(_)) => true,
    }
}

/// TICK_CERTIFICATE_FLAT_V1: the order of the drag certificate in this process, every switch read where the reference reads it
/// (`parametric_enabled()`, `memo_enabled() and step_enabled()`, `parametric_memo_enabled()`, `verify_enabled()`). The reference reads
/// `CFTUV_MATERIALIZE_MEMO` once, when `memo` is imported; the edge reads it at every policy (the product never changes it in a process).
pub fn certificate_order() -> cftuv_tick::domain::CertificateOrder {
    use cftuv_tick::domain::{verify_ordered_by, CertificateOrder, MEMO_SWITCH, SLOPE_MEMO_SWITCH, STEP_SWITCH, VERIFY_SWITCH};
    let verify = match std::env::var(VERIFY_SWITCH) {
        Ok(value) => verify_ordered_by(Some(&value)),
        Err(_) => false,
    };
    CertificateOrder { ordered: certificate_ordered(), stepped: switch_on(MEMO_SWITCH) && switch_on(STEP_SWITCH), slope_memo: switch_on(SLOPE_MEMO_SWITCH), verify }
}

/// TICK_CERTIFICATE_ORDER_V1: whether the tick reads the drag certificate as ordered in this process ([`certificate_ordered`]); the host test
/// pins it to `parametric.parametric_enabled()` over the switch's values.
#[pyfunction]
pub fn tick_certificate_ordered_v1() -> bool {
    certificate_ordered()
}

/// TICK_CERTIFICATE_FLAT_V1: the order the tick reads in this process ([`certificate_order`]) as `(ordered, stepped, slope_memo, verify)`; the
/// host test pins it to the reference's switches over their values.
#[pyfunction]
pub fn tick_certificate_order_v1() -> (bool, bool, bool, bool) {
    let order = certificate_order();
    (order.ordered, order.stepped, order.slope_memo, order.verify)
}

/// The names the tick reads off the wire as the kernel's enums spell them (the host test compares them with the Python enums).
#[pyfunction]
pub fn tick_domain_known_values(py: Python<'_>) -> PyResult<Bound<'_, PyDict>> {
    let found = PyDict::new(py);
    found.set_item("FACE_OUTCOMES", FACE_OUTCOMES.to_vec())?;
    found.set_item("CHART_ORIENTATIONS", CHART_ORIENTATIONS.to_vec())?;
    found.set_item("BUDGET_MODES", BUDGET_MODES.to_vec())?;
    found.set_item("UV_POLICY", UV_DIRECT_STRIP)?;
    Ok(found)
}

#[pymethods]
impl TickDomain {
    /// The kept decline (`<KIND>:<text>`), or `None` while the domain is still the tick's.
    #[getter]
    fn declined(&self) -> String {
        match self.state.lock() {
            Ok(state) => state.declined.clone().unwrap_or_default(),
            Err(_) => POISONED.to_owned(),
        }
    }

    /// `(ticks asked, program replays, native answers)`; a handle poisoned by a panic is a `RuntimeError` by that name, never zeros (THREAD-1a2).
    fn stats(&self) -> PyResult<(u64, u32, u64)> {
        self.stats_detached().map_err(pyo3::exceptions::PyRuntimeError::new_err)
    }

    /// TEST SEAM of the coverage at the width (slice B3a; the product never calls it): `(rows, "")` or `(None, decline)`. A declined handle
    /// answers its decline, as `tick` does. It reads the domain's memo, whose coverage part is a pure cache (the partitions in the native form and
    /// the product memory), and keeps nothing on the handle: no decline (but a panic's), no count of ticks or answers. `rows` is `(outcome, detail, regions)`, a
    /// region `(region id, outcome, detail, doubled area, polygon doubled area, faces)`, a face `(owner, spec id, instance id | None, doubled area,
    /// ((x, y), ...))`; every exact sum is `cftuv_tick::coverage::sum_text`.
    #[allow(clippy::type_complexity)]
    fn coverage_v1(&self, py: Python<'_>, alpha_text: &str) -> (Option<CoverageRows>, String) {
        let answer = py.detach(|| self.coverage_detached(alpha_text));
        match answer {
            Ok(rows) => (Some(rows), String::new()),
            Err(reason) => (None, reason),
        }
    }

    /// One tick: `(TICK_BUFFERS_V1 bytes, "")` or `(None, decline)`. `lift_law` is the run's `NearPlanarLiftLawV1` (the host's
    /// `HOST_NEAR_PLANAR_LIFT_POLICY`): another than the ported one is declined per call, by name.
    #[pyo3(signature = (alpha_text, uv_policy_id, topology_law, lift_law, decal_offset = ""))]
    fn tick<'py>(
        &self,
        py: Python<'py>,
        alpha_text: &str,
        uv_policy_id: &str,
        topology_law: &str,
        lift_law: &str,
        decal_offset: &str,
    ) -> (Option<Bound<'py, PyBytes>>, String) {
        let policy = TickPolicy {
            uv_policy_id: uv_policy_id.to_owned(),
            topology_law: topology_law.to_owned(),
            lift_law: lift_law.to_owned(),
            decal_offset: decal_offset.to_owned(),
            certificate: crate::tick_domain::certificate_order(),
            full_checks: false,
        };
        let answer = py.detach(|| self.tick_detached(alpha_text, &policy));
        match answer {
            Ok(bytes) => (Some(PyBytes::new(py, &bytes)), String::new()),
            Err(reason) => (None, reason),
        }
    }
}

/// The bodies of `tick` and `coverage_v1` without the GIL: the single call runs them under its own `py.detach`, the batch of a frame
/// (`tick_batch.rs`, TICK_BATCH_THREADS_V1) on its pool, so the two forms keep ONE set of stickiness rules.
impl TickDomain {
    pub(crate) fn open_detached(wire: &[u8]) -> TickDomain {
        let (prepared, declined) = match OpenedWire::from_wire(wire) {
            Ok(prepared) => (Some(prepared), None),
            Err(decline) => (None, Some(decline.reason())),
        };
        TickDomain { state: Mutex::new(State { prepared, memo: DomainMemo::new(), declined, native: 0 }) }
    }

    /// The kept decline as the `declined` getter answers it (empty while the domain is the tick's).
    pub(crate) fn kept_decline(&self) -> String {
        self.declined()
    }

    pub(crate) fn stats_detached(&self) -> Result<(u64, u32, u64), String> {
        let state = self.state.lock().map_err(|_| POISONED.to_owned())?;
        Ok((state.memo.ticks(), state.memo.replays(), state.native))
    }

    pub(crate) fn coverage_detached(&self, alpha_text: &str) -> Result<CoverageRows, String> {
        let mut state = self.state.lock().map_err(|_| POISONED.to_owned())?;
        let State { prepared, memo, declined, .. } = &mut *state;
        if let Some(reason) = declined.as_ref() {
            return Err(reason.clone());
        }
        let prepared = match prepared.as_ref() {
            Some(OpenedWire::Prepared(prepared)) => prepared,
            // PREPARED_WIRE_REFUSAL_V1: a refused preparation has no coverage (its answer is the refusal at every width); nothing is kept
            Some(OpenedWire::Refused(refused)) => {
                return Err(Decline::Input(format!("{REFUSED_COVERAGE}: the preparation was refused ({:.80})", refused.outcome)).reason())
            }
            None => return Err(state_declined(declined)),
        };
        // guarded as the tick is (THREAD-1a2): a panic never poisons the handle's lock; the memo it may have left half-written is never read
        // again, the panic is the handle's kept decline (the one thing the seam keeps)
        let computed = catch_unwind(AssertUnwindSafe(|| -> Result<CoverageRows, String> {
            let alpha = cftuv_tick::domain::alpha_of(alpha_text).map_err(|decline| decline.reason())?;
            let coverage = memo.coverage_at(prepared, &alpha).map_err(|decline| decline.reason())?;
            Ok(coverage_rows(prepared, &coverage))
        }));
        computed.unwrap_or_else(|panic| {
            let reason = Decline::Internal(format!("{PANIC}: {}", panic_text(panic.as_ref()))).reason();
            *declined = Some(reason.clone());
            Err(reason)
        })
    }

    /// TEST ONLY: a panic while the handle's lock is held (the state a panic outside every guard would leave).
    #[cfg(test)]
    pub(crate) fn poison_for_test(&self) {
        let _ = std::thread::scope(|scope| {
            scope
                .spawn(|| {
                    let _held = self.state.lock();
                    panic!("poisoned on purpose");
                })
                .join()
        });
    }

    pub(crate) fn tick_detached(&self, alpha_text: &str, policy: &TickPolicy) -> Result<Vec<u8>, String> {
        self.tick_with_records(alpha_text, policy).map(|(view, _records)| view)
    }

    pub(crate) fn tick_with_records(&self, alpha_text: &str, policy: &TickPolicy) -> Result<(Vec<u8>, Option<Vec<u8>>), String> {
        let mut state = self.state.lock().map_err(|_| POISONED.to_owned())?;
        if let Some(reason) = &state.declined {
            return Err(reason.clone());
        }
        if let Some(decline) = policy.unsupported() {
            return Err(decline.reason());
        }
        let State { prepared, memo, declined, native } = &mut *state;
        let Some(prepared) = prepared.as_ref() else {
            return Err("INTERNAL:an open handle without its prepared domain".to_owned());
        };
        // a panic of the port is a named, kept decline of the domain (TICK_DOMAIN_PANIC), never an abort of the run; the memo it may
        // have left half-written is never read again, the decline keeps the domain on the reference
        let ticked = catch_unwind(AssertUnwindSafe(|| tick_opened(prepared, memo, alpha_text, policy)));
        let bytes = match ticked {
            Ok(answer) => answer.and_then(|buffers| {
                let bytes = buffers.to_bytes().map_err(Decline::Internal)?;
                Ok((bytes, buffers.commit_records))
            }),
            Err(panic) => Err(Decline::Internal(format!("{PANIC}: {}", panic_text(panic.as_ref())))),
        };
        match bytes {
            Ok(bytes) => {
                *native += 1;
                Ok(bytes)
            }
            Err(decline) => {
                let reason = decline.reason();
                if decline.sticky() {
                    *declined = Some(reason.clone());
                }
                Err(reason)
            }
        }
    }
}
