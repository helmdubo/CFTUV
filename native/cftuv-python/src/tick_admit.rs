//! TEST SEAMS of the tick's admission (PREPARED_DOMAIN_WIRE_MATERIALIZE_V1; the product never calls them): the judges of
//! `cftuv_tick::admit` over an admission row as the worker writes it (`envelope_prepared_wire.admission_row`), and the names they read, so the
//! host tests hold them equal to `admit_domain` and the kernel's enums. The tick itself reads the same facts off the wire.

use cftuv_prepared::PLANARITY_KINDS;
use cftuv_tick::admit::{admit, Verdict, PRODUCT_LIFT_LAW};
use pyo3::exceptions::PyValueError;
use pyo3::prelude::*;
use pyo3::types::PyDict;

use crate::pyobj::{self, Pool};

/// `admit_domain` past the offset, as the tick judges it, over an admission row of a frame of kind `frame_kind` (`type(frame).__name__`):
/// `(outcome, detail, planarity, lift_law)`, the outcome `""` when the domain is admitted. A decline of the tick is a `ValueError` with its reason.
#[pyfunction]
pub fn tick_admit_v1<'py>(
    py: Python<'py>,
    frame_kind: &str,
    admission: &Bound<'py, PyAny>,
    fraction: &Bound<'py, PyAny>,
    sqrt_sum: &Bound<'py, PyAny>,
) -> PyResult<(String, String, String, String)> {
    let pool = Pool::new(py, fraction, sqrt_sum, pyobj::process_mode())?;
    let admission = crate::prepared_wire::read_admission(&pool, admission)?;
    match admit(frame_kind, &admission).map_err(|decline| PyValueError::new_err(decline.reason()))? {
        Verdict::Admitted(found) => Ok((String::new(), String::new(), found.planarity.to_owned(), found.lift_law.to_owned())),
        Verdict::Refused(outcome, detail) => Ok((outcome.to_owned(), detail, String::new(), String::new())),
    }
}

/// TEST SEAM of the opposition judge (OPPOSITION_FACTS_ON_WIRE_V1): the judge the tick runs over the facts of `opposition_facts` (`(triangle,
/// vertex, worst cosine, floor | None)` in the judge's order) at the host's offset text (`p/q`; empty: the reference offset). `("TOLERATED",
/// ((triangle, vertex, cosine, depth), ...), note)` (the note is empty when nothing was tolerated) or `("REFUSED", (), detail)`. A decline of the
/// tick (an offset it does not read, a value that is not finite) is a `ValueError` with its reason.
#[pyfunction]
pub fn tick_opposition_judge_v1(facts: Vec<(String, String, f64, Option<f64>)>, offset: &str) -> PyResult<(String, Vec<(String, String, f64, f64)>, String)> {
    use cftuv_prepared::OpposedTriangle;
    use cftuv_tick::domain::{judged_at, offset_of};
    use cftuv_tick::opposition::Verdict as Judge;

    let opposed: Vec<OpposedTriangle> = facts
        .into_iter()
        .map(|(triangle, vertex, worst, floor)| OpposedTriangle { triangle: triangle.into(), vertex: vertex.into(), worst, floor })
        .collect();
    let offset = offset_of(offset).map_err(|decline| PyValueError::new_err(decline.reason()))?;
    match judged_at(&opposed, offset.as_ref()).map_err(PyValueError::new_err)? {
        Judge::Refused(detail) => Ok(("REFUSED".to_owned(), Vec::new(), detail)),
        Judge::Tolerated(judged) => {
            let note = judged.note().map_err(PyValueError::new_err)?;
            let found = judged.tolerated.iter().map(|item| (item.triangle.clone(), item.vertex.clone(), item.cosine, item.depth)).collect();
            Ok(("TOLERATED".to_owned(), found, note))
        }
    }
}

/// `{"PLANARITY_KINDS": [...], "LIFT_LAW": ...}`: the `PlanarityKind` names the wire carries and the lift law the tick judges under.
#[pyfunction]
pub fn tick_admit_known_values(py: Python<'_>) -> PyResult<Bound<'_, PyDict>> {
    let found = PyDict::new(py);
    found.set_item("PLANARITY_KINDS", PLANARITY_KINDS.to_vec())?;
    found.set_item("LIFT_LAW", PRODUCT_LIFT_LAW)?;
    Ok(found)
}
