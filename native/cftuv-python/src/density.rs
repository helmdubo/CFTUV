//! ОДИН pure raw batch; ни Python callbacks, ни выражений, ни общего состояния.
#[path = "density_input.rs"]
mod input;
#[path = "density_memo_input.rs"]
mod memo_input;
#[path = "density_memo_output.rs"]
mod memo_output;
#[path = "density_output.rs"]
mod output;

use pyo3::exceptions::{PyRuntimeError, PyTypeError, PyValueError};
use pyo3::prelude::*;
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::sync::atomic::{AtomicU64, Ordering};
use std::time::Instant;

/// `(decode, compute, encode)` nanoseconds of the last `density_compute_with_memo` whose batch was computed without a panic (a diagnostic: reading the Python
/// batch, the Rust batch, building the Python report); zeros before the first such call.
static LAST_TIMINGS: [AtomicU64; 3] = [AtomicU64::new(0), AtomicU64::new(0), AtomicU64::new(0)];

#[pyfunction]
pub fn density_last_timings() -> (u64, u64, u64) {
    (LAST_TIMINGS[0].load(Ordering::Relaxed), LAST_TIMINGS[1].load(Ordering::Relaxed), LAST_TIMINGS[2].load(Ordering::Relaxed))
}

/// `(phase, calls, nanoseconds)` of every phase timer of the raw Density operation since the last read (the counters reset);
/// only in a wheel built with `density-profile`.
#[cfg(feature = "density-profile")]
#[pyfunction]
pub fn density_phase_timings() -> Vec<(&'static str, u64, u64)> {
    cftuv_density::profile::take()
}

#[pyfunction]
pub fn density_compute<'py>(
    py: Python<'py>,
    batch: &Bound<'py, PyAny>,
    fraction: &Bound<'py, PyAny>,
) -> PyResult<Bound<'py, PyAny>> {
    let decoder = input::Decoder::new(py, fraction)?;
    let raw = decoder.batch(batch)?;
    let report = py.detach(|| {
        catch_unwind(AssertUnwindSafe(|| {
            cftuv_density::density_raw_frontend_v1::evaluate_raw_density_batch(&raw)
        }))
    });
    match report {
        Ok(report) => output::Encoder::new(py, &decoder.fraction)?.report(&report),
        Err(panic) => Err(PyRuntimeError::new_err(format!(
            "density_compute: native panic: {}",
            crate::panic_message(&panic)
        ))),
    }
}

#[pyfunction]
pub fn density_compute_with_memo<'py>(
    py: Python<'py>,
    batch: &Bound<'py, PyAny>,
    snapshot: &Bound<'py, PyAny>,
    fraction: &Bound<'py, PyAny>,
) -> PyResult<Bound<'py, PyAny>> {
    let started = Instant::now();
    let decoder = input::Decoder::new(py, fraction)?;
    let raw = decoder.batch(batch)?;
    let snapshot = memo_input::snapshot(&decoder, snapshot, &raw.canon_ids).map_err(|error| {
        if error.is_instance_of::<PyTypeError>(py) || error.is_instance_of::<PyValueError>(py) {
            error
        } else {
            PyTypeError::new_err(error.to_string())
        }
    })?;
    let decoded = Instant::now();
    let report = py.detach(|| {
        catch_unwind(AssertUnwindSafe(|| {
            cftuv_density::density_raw_frontend_v1::evaluate_raw_density_batch_with_memo(
                &raw, &snapshot,
            )
        }))
    });
    let computed = Instant::now();
    match report {
        Ok(report) => {
            let encoder = output::Encoder::new(py, &decoder.fraction)?;
            let answer = memo_output::report(&encoder, &report);
            let nanos = |from: Instant, to: Instant| to.duration_since(from).as_nanos() as u64;
            for (slot, value) in LAST_TIMINGS.iter().zip([nanos(started, decoded), nanos(decoded, computed), nanos(computed, Instant::now())]) {
                slot.store(value, Ordering::Relaxed);
            }
            answer
        }
        Err(panic) => Err(PyRuntimeError::new_err(format!(
            "density_compute: native panic: {}",
            crate::panic_message(&panic)
        ))),
    }
}
