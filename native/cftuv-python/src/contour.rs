//! Width contours cross the boundary as line starts and a contiguous binary64 coordinate buffer.

use std::collections::HashSet;

use cftuv_session::contour::{Contour, Lines};
use pyo3::exceptions::PyValueError;
use pyo3::prelude::*;
use pyo3::types::PyBytes;

use crate::mesh_assembly::bytes_of;

pub(crate) fn read(inputs: &Bound<'_, PyAny>) -> PyResult<Contour> {
    let (bytes, outcomes, limit, sine): (Bound<'_, PyBytes>, Vec<(String, usize)>, usize, f64) = inputs.extract()?;
    let seed = bytes.as_bytes();
    inputs.py().detach(move || Contour::read(seed, outcomes, limit, sine)).map_err(PyValueError::new_err)
}

pub(crate) fn pack(py: Python<'_>, lines: Lines) -> PyResult<Bound<'_, PyAny>> {
    let starts = bytes_of(py, lines.starts.into_iter(), u64::to_le_bytes)?;
    let points = bytes_of(py, lines.points.as_flattened().iter().copied(), f64::to_le_bytes)?;
    Ok((lines.width, lines.lift, starts, points, lines.counts.to_vec(), lines.original, lines.seconds).into_pyobject(py)?.into_any())
}

pub(crate) fn preview<'py>(py: Python<'py>, contour: &Contour, alpha: f64, offset: f64, skip: &HashSet<i64>) -> PyResult<Bound<'py, PyAny>> {
    pack(py, py.detach(|| contour.preview(alpha, offset, skip)))
}
