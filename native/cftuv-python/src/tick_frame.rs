//! TICK_ANSWERS_KEPT_V1 (THREAD-1b, slice 1b-2): the tick answers of a lean drag frame stay in Rust.
//!
//! The batch of a frame (`tick_batch_v1(..., frame=TickFrameV1)`) moves each domain's TICK_BUFFERS_V1 into a `TickAnswerV1` instead of copying it
//! into a Python `bytes`: the answer owns its bytes and the frame's tag (`FrameTag`: the frame id, the width text and the run's laws), and it lives
//! as long as the host's result of that domain holds it (one answer per domain, never the whole frame: a result the composite sample keeps for
//! later ticks keeps only its own bytes). The host reads it without a Python decode of the tick bytes:
//! * `fields()` - what the lean result carries besides the view (texts, normals, counters, diagnostics, the interval, the certificate with its
//!   slopes as float64 bytes), read by `tick_answer::read_tick_buffers` in one call; bytes that do not read are a `ValueError` naming why (the
//!   refusals of `decode_tick_buffers`);
//! * the view is read in place by the frame's mesh (`frame_mesh_v1`) and by the composite splice (`mesh_splice_weld`, `mesh_splice_rebuilt`),
//!   which check the tag: a tick answer of another width or of other laws than the frame they assemble is a named decline, never spliced;
//! * `view_bytes()` copies the view out only for the paths that read it in Python (a named fallback, the composite's parts of a recomputed domain).
//!
//! The tick crate and its format are untouched: the bytes are the tick's as it wrote them.

use std::sync::Arc;

use pyo3::exceptions::PyValueError;
use pyo3::prelude::*;
use pyo3::types::{PyBytes, PyString, PyTuple};

use crate::mesh_assembly::{Decline, VIEW_HEADER_BYTES};
use crate::tick_answer::{read_tick_buffers, Reals};

/// The version of the kept answers (`TickFrameV1`, `TickAnswerV1`, `tick_batch_v1(frame=...)`); the host passes a frame only to this version.
pub(crate) const TICK_FRAME_SCHEMA: u32 = 1;

/// What a frame's answers were ticked under: the frame (a dispatch of the host) and the run's width and laws.
#[derive(Debug)]
pub(crate) struct FrameTag {
    pub id: u64,
    pub alpha_text: String,
    pub uv_policy_id: String,
    pub topology_law: String,
    pub lift_law: String,
    pub decal_offset: String,
}

impl FrameTag {
    /// The same width and laws (the id may differ: the snap-lottery retry is a second dispatch of the same frame).
    pub(crate) fn same_run(&self, other: &FrameTag) -> bool {
        (&self.alpha_text, &self.uv_policy_id, &self.topology_law, &self.lift_law, &self.decal_offset)
            == (&other.alpha_text, &other.uv_policy_id, &other.topology_law, &other.lift_law, &other.decal_offset)
    }

    /// The width of the tag as the host's float (`float(alpha_text)`: both are correctly rounded), or the named decline.
    pub(crate) fn alpha(&self) -> Result<f64, Decline> {
        self.alpha_text.parse::<f64>().map_err(|_| format!("the width {:?} of a tick answer is not a number", self.alpha_text))
    }
}

/// A frame of tick answers: the tag every answer of one batch call carries.
#[pyclass(frozen, module = "cftuv_native._core")]
pub struct TickFrameV1 {
    pub(crate) tag: Arc<FrameTag>,
}

#[pymethods]
impl TickFrameV1 {
    #[new]
    #[pyo3(signature = (frame_id, alpha_text, uv_policy_id, topology_law, lift_law, decal_offset = ""))]
    fn new(frame_id: u64, alpha_text: &str, uv_policy_id: &str, topology_law: &str, lift_law: &str, decal_offset: &str) -> Self {
        TickFrameV1 {
            tag: Arc::new(FrameTag {
                id: frame_id,
                alpha_text: alpha_text.to_owned(),
                uv_policy_id: uv_policy_id.to_owned(),
                topology_law: topology_law.to_owned(),
                lift_law: lift_law.to_owned(),
                decal_offset: decal_offset.to_owned(),
            }),
        }
    }

    #[getter]
    fn frame_id(&self) -> u64 {
        self.tag.id
    }

    #[getter]
    fn alpha_text(&self) -> &str {
        &self.tag.alpha_text
    }
}

/// One domain's tick answer, kept: its TICK_BUFFERS_V1 bytes and the tag of the frame that ticked it.
#[pyclass(frozen, module = "cftuv_native._core")]
pub struct TickAnswerV1 {
    pub(crate) data: Vec<u8>,
    pub(crate) tag: Arc<FrameTag>,
}

fn reals<'py>(py: Python<'py>, values: &Reals<'_>) -> Bound<'py, PyAny> {
    PyBytes::new(py, values.0).into_any()
}

fn texts<'py>(py: Python<'py>, values: &[&str]) -> PyResult<Bound<'py, PyAny>> {
    Ok(PyTuple::new(py, values.iter().map(|text| PyString::new(py, text)))?.into_any())
}

fn counters<'py>(py: Python<'py>, pairs: &[(&str, i64)]) -> PyResult<Bound<'py, PyAny>> {
    let rows = pairs.iter().map(|(name, value)| (*name, *value).into_pyobject(py)).collect::<PyResult<Vec<_>>>()?;
    Ok(PyTuple::new(py, rows)?.into_any())
}

#[pymethods]
impl TickAnswerV1 {
    /// A copy of `data` kept under `frame` (the single tick's bytes, a test).
    #[new]
    fn new(data: &[u8], frame: &TickFrameV1) -> Self {
        TickAnswerV1 { data: data.to_vec(), tag: Arc::clone(&frame.tag) }
    }

    /// `(texts, normal, source normal, counters, diagnostics, interval, certificate)` of the answer, the order and values `decode_tick_buffers`
    /// reads: the ten texts in their order; a normal is three floats or `None`; the interval `(status, reason, alpha, low, high | None, events,
    /// clip events)` or `None`; the certificate `(law, width numerator text, width denominator text, scale text, markers, detail, vertex count,
    /// loop count, position slopes, loop slopes, counters, approximate, approximate rate, memo, vertex limit widths, vertex floor widths)` with the
    /// slopes as float64 little-endian bytes, or `None`. Bytes that do not read: `ValueError` naming why.
    fn fields<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyTuple>> {
        let answer = read_tick_buffers(&self.data).map_err(PyValueError::new_err)?;
        let normal = |value: Option<[f64; 3]>| -> PyResult<Bound<'py, PyAny>> {
            Ok(match value {
                Some(axes) => PyTuple::new(py, axes)?.into_any(),
                None => py.None().into_bound(py),
            })
        };
        let interval = match &answer.interval {
            Some(found) => PyTuple::new(
                py,
                [
                    PyString::new(py, found.status).into_any(),
                    PyString::new(py, found.reason).into_any(),
                    found.alpha.into_pyobject(py)?.into_any(),
                    found.low.into_pyobject(py)?.into_any(),
                    found.high.into_pyobject(py)?.into_any(),
                    found.events.into_pyobject(py)?.into_any(),
                    found.clip_events.into_pyobject(py)?.into_any(),
                ],
            )?
            .into_any(),
            None => py.None().into_bound(py),
        };
        let certificate = match &answer.certificate {
            Some(found) => PyTuple::new(
                py,
                [
                    PyString::new(py, found.law).into_any(),
                    PyString::new(py, found.alpha_numerator).into_any(),
                    PyString::new(py, found.alpha_denominator).into_any(),
                    PyString::new(py, found.scale).into_any(),
                    texts(py, &found.markers)?,
                    PyString::new(py, found.detail).into_any(),
                    found.vertex_count.into_pyobject(py)?.into_any(),
                    found.loop_count.into_pyobject(py)?.into_any(),
                    reals(py, &found.position_slopes),
                    reals(py, &found.loop_slopes),
                    counters(py, &found.counters)?,
                    texts(py, &found.approximate)?,
                    found.approximate_rate.into_pyobject(py)?.into_any(),
                    PyString::new(py, found.memo).into_any(),
                    reals(py, &found.vertex_limit_widths),
                    reals(py, &found.vertex_floor_widths),
                ],
            )?
            .into_any(),
            None => py.None().into_bound(py),
        };
        PyTuple::new(
            py,
            [
                texts(py, &answer.texts)?,
                normal(answer.normal)?,
                normal(answer.source_normal)?,
                counters(py, &answer.counters)?,
                texts(py, &answer.diagnostics)?,
                interval,
                certificate,
            ],
        )
    }

    /// A copy of the view (VIEW_BYTES_V1) for the paths that read it in Python; `None` - the answer carries no view. Bytes that do not read:
    /// `ValueError` naming why.
    fn view_bytes<'py>(&self, py: Python<'py>) -> PyResult<Option<Bound<'py, PyBytes>>> {
        let answer = read_tick_buffers(&self.data).map_err(PyValueError::new_err)?;
        Ok(answer.view.map(|view| PyBytes::new(py, view)))
    }

    /// The header of the view (its first `VIEW_HEADER_BYTES`, fewer if the view is shorter) for the host's `view_bytes_failed`, without copying
    /// the view; `None` - the answer carries no view. Bytes that do not read: `ValueError` naming why.
    fn view_head<'py>(&self, py: Python<'py>) -> PyResult<Option<Bound<'py, PyBytes>>> {
        let answer = read_tick_buffers(&self.data).map_err(PyValueError::new_err)?;
        Ok(answer.view.map(|view| PyBytes::new(py, &view[..view.len().min(VIEW_HEADER_BYTES)])))
    }

    /// A copy of the whole TICK_BUFFERS_V1 bytes.
    fn data<'py>(&self, py: Python<'py>) -> Bound<'py, PyBytes> {
        PyBytes::new(py, &self.data)
    }

    #[getter]
    fn nbytes(&self) -> usize {
        self.data.len()
    }

    #[getter]
    fn frame_id(&self) -> u64 {
        self.tag.id
    }

    #[getter]
    fn alpha_text(&self) -> &str {
        &self.tag.alpha_text
    }

    /// `(width text, uv policy, topology law, lift law, decal offset)` the answer was ticked under.
    #[getter]
    fn laws(&self) -> (&str, &str, &str, &str, &str) {
        let tag = &self.tag;
        (&tag.alpha_text, &tag.uv_policy_id, &tag.topology_law, &tag.lift_law, &tag.decal_offset)
    }
}

/// The tick answers among the entries of one assembly agree on the run (width and laws); `alpha`: and their width is the assembly's. The
/// named decline otherwise: a stale answer is never spliced into a newer frame.
pub(crate) fn check_tags<'a>(tags: impl IntoIterator<Item = &'a FrameTag>, alpha_text: Option<&str>) -> Result<(), Decline> {
    let mut first: Option<&FrameTag> = None;
    for tag in tags {
        if let Some(expected) = alpha_text {
            if tag.alpha_text != expected {
                return Err(format!("TICK_ANSWER_STALE: a tick answer of the width {:?} in a frame of the width {:?}", tag.alpha_text, expected));
            }
        }
        match first {
            None => first = Some(tag),
            Some(seen) if !seen.same_run(tag) => {
                return Err(format!("TICK_ANSWER_STALE: tick answers of two runs in one frame ({:?} and {:?})", seen.alpha_text, tag.alpha_text));
            }
            Some(_) => {}
        }
    }
    Ok(())
}

#[cfg(test)]
#[path = "tick_frame_tests.rs"]
mod tests;
