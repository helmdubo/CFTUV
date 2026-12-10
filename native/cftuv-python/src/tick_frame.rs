//! TICK_ANSWERS_KEPT_V1 (THREAD-1b, slice 1b-2): the tick answers of a lean drag frame stay in Rust.
//!
//! The batch of a frame (`tick_batch_v1(..., frame=TickFrameV1)`) moves each domain's TICK_BUFFERS_V1 into a `TickAnswerV1` instead of copying it
//! into a Python `bytes`. The answer carries the tag of what it was ticked under (`FrameTag`): the frame's id from the host and the width text and
//! the run's laws from the batch's OWN arguments (TICK_ANSWER_STALE_NAMED_V1, M3: the host never states what the tick computed under). It lives
//! as long as the host's result of that domain holds it (one answer per domain, never the whole frame).
//!
//! An answer is read ONCE where it is kept (`TickAnswerV1::kept`, on the batch's threads): the view is located, its header checked, and the bytes
//! split in two - the head (texts, counters, the interval, the certificate) and the view (VIEW_BYTES_V1). Bytes that do not read keep only the
//! reason, which every read of the answer then names (the host's settle: `UNREADABLE`). The host reads:
//! * `take_fields()` - what the lean result carries besides the view, read from the head in one call, ONCE: the head is released then, so the
//!   slopes the host copies into its certificate are never held twice (M6);
//! * the view in place - the frame's mesh (`frame_mesh_v1`) and the composite splice (`mesh_splice_weld`, `mesh_splice_rebuilt`), which check the
//!   tag against the frame (`check_tags`, `check_group`): an answer of another width, other laws or another frame is a named decline
//!   (`TICK_ANSWER_STALE`), never assembled;
//! * `view_bytes()` / `view_head()` - a copy of the view (or of its header) for the paths that read it in Python.
//!
//! The tick crate and its format are untouched: the bytes are the tick's as it wrote them.

use std::sync::{Arc, Mutex};

use pyo3::exceptions::PyValueError;
use pyo3::prelude::*;
use pyo3::types::{PyBytes, PyString, PyTuple};

use crate::mesh_assembly::{check_view_header, items, Decline, VIEW_HEADER_BYTES};
use crate::tick_answer::{read_tick_buffers, read_tick_head, Reals, TickAnswer};

/// The version of the kept answers (`TickFrameV1`, `TickAnswerV1`, `tick_batch_v1(frame=...)`); the host passes a frame only to this version.
/// 2: the frame is its id alone, the tag comes from the batch's arguments, the answer is split where it is kept (TICK_ANSWER_STALE_NAMED_V1).
pub(crate) const TICK_FRAME_SCHEMA: u32 = 2;
/// The name of every decline of an answer that does not belong to the assembly it was handed to.
pub(crate) const STALE: &str = "TICK_ANSWER_STALE";

/// The width text and the laws of a run: what a tick answer was computed under, or what an assembly expects of its answers.
#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) struct FrameLaws {
    pub alpha_text: String,
    pub uv_policy_id: String,
    pub topology_law: String,
    pub lift_law: String,
    pub decal_offset: String,
}

impl FrameLaws {
    /// The width as the host's float (`float(alpha_text)`: both are correctly rounded), or the named decline.
    pub(crate) fn alpha(&self) -> Result<f64, Decline> {
        self.alpha_text.parse::<f64>().map_err(|_| format!("the width {:?} of a tick frame is not a number", self.alpha_text))
    }

    /// The same laws (the width aside).
    fn same_laws(&self, other: &FrameLaws) -> bool {
        (&self.uv_policy_id, &self.topology_law, &self.lift_law, &self.decal_offset)
            == (&other.uv_policy_id, &other.topology_law, &other.lift_law, &other.decal_offset)
    }

    /// `(width text, uv policy, topology law, lift law, decal offset)` from the host (`envelope_tick_domain.frame_laws`), or the decline.
    pub(crate) fn read(value: &Bound<'_, PyAny>) -> Result<FrameLaws, Decline> {
        let parts = items(value, "the frame's laws")?;
        let texts = parts.iter().map(|part| part.extract::<String>()).collect::<Result<Vec<_>, _>>().map_err(|_| "a law of the frame is not a text".to_string())?;
        let [alpha_text, uv_policy_id, topology_law, lift_law, decal_offset]: [String; 5] =
            texts.try_into().map_err(|_| "the frame's laws are not (width, uv policy, topology law, lift law, decal offset)".to_string())?;
        Ok(FrameLaws { alpha_text, uv_policy_id, topology_law, lift_law, decal_offset })
    }

    fn tuple(&self) -> (&str, &str, &str, &str, &str) {
        (&self.alpha_text, &self.uv_policy_id, &self.topology_law, &self.lift_law, &self.decal_offset)
    }
}

/// What a frame's answers were ticked under: the frame (the host's id of a production run; the snap-lottery retry is a second dispatch of the
/// same run, the same id) and the width and laws the batch ticked at.
#[derive(Debug)]
pub(crate) struct FrameTag {
    pub id: u64,
    pub laws: FrameLaws,
}

/// A frame of tick answers: the host's id of the run whose dispatch it is (the rest of the tag is the batch's own arguments).
#[pyclass(frozen, module = "cftuv_native._core")]
pub struct TickFrameV1 {
    pub(crate) id: u64,
}

#[pymethods]
impl TickFrameV1 {
    #[new]
    fn new(frame_id: u64) -> Self {
        TickFrameV1 { id: frame_id }
    }

    #[getter]
    fn frame_id(&self) -> u64 {
        self.id
    }
}

/// One domain's tick answer, kept: the head of its TICK_BUFFERS_V1 until the host takes the fields, the view, and the tag.
#[pyclass(frozen, module = "cftuv_native._core")]
pub struct TickAnswerV1 {
    /// The bytes before the view section (`read_tick_head`), released by `take_fields`.
    head: Mutex<Option<Box<[u8]>>>,
    /// The VIEW_BYTES_V1 of a materialized answer (its header checked), `None` for a refusal.
    view: Option<Box<[u8]>>,
    /// Bytes that did not read where they were kept: the reason, named by every read.
    unread: Option<String>,
    pub(crate) tag: Arc<FrameTag>,
}

impl TickAnswerV1 {
    /// The answer of TICK_BUFFERS_V1 bytes moved in (no copy of the whole; the view moves out of the head once), read once: the tag checked
    /// against what the bytes say (`agrees`), the view located and its header checked; bytes that do not read, and bytes their tag contradicts,
    /// keep only their reason.
    pub(crate) fn kept(mut data: Vec<u8>, tag: Arc<FrameTag>) -> TickAnswerV1 {
        let located = read_tick_buffers(&data).and_then(|answer| agrees(&answer, &tag.laws).map(|()| answer)).and_then(|answer| match answer.view {
            Some(view) => check_view_header(view)
                .map_err(|reason| format!("the view of a tick answer: {reason}"))
                .map(|()| Some(view.as_ptr() as usize - data.as_ptr() as usize)),
            None => Ok(None),
        });
        let (head, view, unread) = match located {
            Err(reason) => (None, None, Some(reason)),
            Ok(None) => (Some(data.into_boxed_slice()), None, None),
            Ok(Some(at)) => {
                let view = data.split_off(at).into_boxed_slice();
                data.truncate(at - 4); // the view's length prefix: the head reads up to it (`read_tick_head`)
                (Some(data.into_boxed_slice()), Some(view), None)
            }
        };
        TickAnswerV1 { head: Mutex::new(head), view, unread, tag }
    }

    /// The view read in place, or the named decline (bytes that did not read, an answer without a view).
    pub(crate) fn view(&self) -> Result<&[u8], Decline> {
        if let Some(reason) = &self.unread {
            return Err(format!("a tick answer does not read: {reason}"));
        }
        self.view.as_deref().ok_or_else(|| "a tick answer without a view".to_string())
    }

    fn readable(&self) -> PyResult<()> {
        self.unread.as_ref().map_or(Ok(()), |reason| Err(PyValueError::new_err(reason.clone())))
    }

    /// The head, taken ONCE (M6), as `take_fields` takes it: the reason it is not there (bytes that did not read, fields taken already) is the
    /// `ValueError` text `take_fields` raises.
    pub(crate) fn take_head(&self) -> Result<Box<[u8]>, Decline> {
        if let Some(reason) = &self.unread {
            return Err(reason.clone());
        }
        let head = self.head.lock().unwrap_or_else(|poisoned| poisoned.into_inner()).take();
        head.ok_or_else(|| "the fields of this tick answer were taken already".to_string())
    }

    /// The view of a readable answer (`None`: a refusal), the slice `view_head` copies the header of.
    pub(crate) fn kept_view(&self) -> Option<&[u8]> {
        self.view.as_deref()
    }
}

/// The tag of an answer agrees with what the bytes say: the uv policy and the topology law of a materialized answer are its texts, the width is
/// its interval's. The lift law and the decal offset are not in the bytes: the tag states them.
fn agrees(answer: &TickAnswer<'_>, laws: &FrameLaws) -> Result<(), Decline> {
    let [outcome, .., topology_law, _, uv_policy_id] = answer.texts;
    if outcome == "MATERIALIZED" && (uv_policy_id != laws.uv_policy_id || topology_law != laws.topology_law) {
        return Err(format!("TICK_ANSWER_TAG_MISMATCH: an answer of {uv_policy_id:?} / {topology_law:?} tagged {:?} / {:?}", laws.uv_policy_id, laws.topology_law));
    }
    if let Some(interval) = &answer.interval {
        if interval.alpha.to_bits() != laws.alpha()?.to_bits() {
            return Err(format!("TICK_ANSWER_TAG_MISMATCH: an answer at the width {:?} tagged {:?}", interval.alpha, laws.alpha_text));
        }
    }
    Ok(())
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
    /// An answer of `data` the host keeps itself (a test, a tool): the tag is stated and checked against the bytes (`agrees`, as every kept answer is); a tag the bytes
    /// contradict and bytes that do not read are a `ValueError` naming why.
    #[new]
    #[pyo3(signature = (data, frame_id, alpha_text, uv_policy_id, topology_law, lift_law, decal_offset = ""))]
    fn new(data: &[u8], frame_id: u64, alpha_text: &str, uv_policy_id: &str, topology_law: &str, lift_law: &str, decal_offset: &str) -> PyResult<Self> {
        let laws = FrameLaws {
            alpha_text: alpha_text.to_owned(),
            uv_policy_id: uv_policy_id.to_owned(),
            topology_law: topology_law.to_owned(),
            lift_law: lift_law.to_owned(),
            decal_offset: decal_offset.to_owned(),
        };
        let answer = TickAnswerV1::kept(data.to_vec(), Arc::new(FrameTag { id: frame_id, laws }));
        answer.readable()?;
        Ok(answer)
    }

    /// `(texts, normal, source normal, counters, diagnostics, interval, certificate)` of the answer, the order and values `decode_tick_buffers`
    /// reads: the ten texts in their order; a normal is three floats or `None`; the interval `(status, reason, alpha, low, high | None, events,
    /// clip events)` or `None`; the certificate `(law, width numerator text, width denominator text, scale text, markers, detail, vertex count,
    /// loop count, position slopes, loop slopes, counters, approximate, approximate rate, memo, vertex limit widths, vertex floor widths)` with the
    /// slopes as float64 little-endian bytes, or `None`. ONCE: the head is released (M6); a second take, and bytes that do not read, are a
    /// `ValueError` naming why.
    fn take_fields<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyTuple>> {
        let head = self.take_head().map_err(PyValueError::new_err)?;
        let answer = read_tick_head(&head).map_err(PyValueError::new_err)?;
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

    /// A copy of the view (VIEW_BYTES_V1) for the paths that read it in Python; `None` - the answer carries no view. Bytes that did not read:
    /// `ValueError` naming why.
    fn view_bytes<'py>(&self, py: Python<'py>) -> PyResult<Option<Bound<'py, PyBytes>>> {
        self.readable()?;
        Ok(self.view.as_deref().map(|view| PyBytes::new(py, view)))
    }

    /// The header of the view (its first `VIEW_HEADER_BYTES`, checked where the answer was kept) for the host's `view_bytes_failed`, without
    /// copying the view; `None` - the answer carries no view. Bytes that did not read: `ValueError` naming why.
    fn view_head<'py>(&self, py: Python<'py>) -> PyResult<Option<Bound<'py, PyBytes>>> {
        self.readable()?;
        Ok(self.view.as_deref().map(|view| PyBytes::new(py, &view[..VIEW_HEADER_BYTES])))
    }

    /// The bytes the answer holds now: the head until the fields are taken, and the view.
    #[getter]
    fn nbytes(&self) -> usize {
        let head = self.head.lock().unwrap_or_else(|poisoned| poisoned.into_inner()).as_ref().map_or(0, |head| head.len());
        head + self.view.as_ref().map_or(0, |view| view.len())
    }

    #[getter]
    fn frame_id(&self) -> u64 {
        self.tag.id
    }

    #[getter]
    fn alpha_text(&self) -> &str {
        &self.tag.laws.alpha_text
    }

    /// `(width text, uv policy, topology law, lift law, decal offset)` the answer was ticked under.
    #[getter]
    fn laws(&self) -> (&str, &str, &str, &str, &str) {
        self.tag.laws.tuple()
    }
}

/// The kept answers of one frame assembly (`frame_mesh_v1`) against the frame they are assembled into: every answer of the frame's width and laws
/// (`expected`, required as soon as one answer is kept), all of one frame. The named decline otherwise: a stale answer is never assembled.
pub(crate) fn check_tags<'a>(tags: impl IntoIterator<Item = &'a FrameTag>, expected: Option<&FrameLaws>) -> Result<(), Decline> {
    let mut first: Option<&FrameTag> = None;
    for tag in tags {
        let expected = expected.ok_or_else(|| format!("{STALE}: kept tick answers in an assembly that does not state its frame's width and laws"))?;
        if !tag.laws.same_laws(expected) {
            return Err(format!("{STALE}: a tick answer of the laws {:?} in a frame of {:?}", tag.laws.tuple(), expected.tuple()));
        }
        if tag.laws.alpha()?.to_bits() != expected.alpha()?.to_bits() {
            return Err(format!("{STALE}: a tick answer of the width {:?} in a frame of the width {:?}", tag.laws.alpha_text, expected.alpha_text));
        }
        match first {
            None => first = Some(tag),
            Some(seen) if seen.id != tag.id => return Err(format!("{STALE}: tick answers of two frames ({} and {}) in one assembly", seen.id, tag.id)),
            Some(_) => {}
        }
    }
    Ok(())
}

/// The kept answers of a composite group (the splice) against the tick: every answer of the frame's laws; the width of each the one its view is
/// taken at (`width`: the tick's for a recomputed domain, its certificate's for a moved one); the recomputed ones (`fresh`) all of one frame; the
/// frame's width the tick's. `expected` is required as soon as one answer is kept. The named decline otherwise.
pub(crate) fn check_group<'a>(kept: impl IntoIterator<Item = (&'a FrameTag, f64, bool)>, expected: Option<&FrameLaws>, alpha: f64) -> Result<(), Decline> {
    let mut frame: Option<u64> = None;
    for (tag, width, fresh) in kept {
        let expected = expected.ok_or_else(|| format!("{STALE}: kept tick answers in a splice that does not state its frame's laws"))?;
        if expected.alpha()?.to_bits() != alpha.to_bits() {
            return Err(format!("{STALE}: the frame's width {:?} is not the tick's {alpha:?}", expected.alpha_text));
        }
        if !tag.laws.same_laws(expected) {
            return Err(format!("{STALE}: a tick answer of the laws {:?} in a frame of {:?}", tag.laws.tuple(), expected.tuple()));
        }
        if tag.laws.alpha()?.to_bits() != width.to_bits() {
            return Err(format!("{STALE}: a tick answer of the width {:?} where the view is taken at {width:?}", tag.laws.alpha_text));
        }
        if fresh {
            match frame {
                None => frame = Some(tag.id),
                Some(id) if id != tag.id => return Err(format!("{STALE}: recomputed tick answers of two frames ({id} and {}) in one splice", tag.id)),
                Some(_) => {}
            }
        }
    }
    Ok(())
}

#[cfg(test)]
#[path = "tick_frame_tests.rs"]
mod tests;
