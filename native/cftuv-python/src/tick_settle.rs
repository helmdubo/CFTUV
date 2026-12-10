//! TICK_SETTLE_NATIVE_V1 (DRAG-FULL, part 1): the lean results of a frame's kept tick answers, read in ONE call.
//!
//! Mirrors the host's `_read_answer` (`cftuv/envelope_tick_domain.py`) over a kept answer (`thin_result`, `_reals` and `patch_mismatch`): each
//! answer's head is taken once (M6) and read as `TickAnswerV1.take_fields` reads it; the host's classes, handed in (`ProductionDomainResultV1`,
//! `AlphaIntervalV1`, `ParametricCertificateV1`, the fraction and array types), are called with the arguments `thin_result` passes them; a
//! materialized result is the same copy without the batch fields, carrying the answer; the view's patch is checked as `patch_mismatch` checks it.
//! Only where the loop runs differs, and that texts which repeat across domains (counter names, the outcome and law texts) and the counter pairs
//! are shared immutable objects rather than one per domain (bounded: past the bound they are built fresh).
//!
//! Per domain `(result, "")` or `(None, reason)`: an answer that does not read is `UNREADABLE`, as the reference's `ValueError`; an exception of
//! the host's classes that is not a `ValueError` is `UNREADABLE: <type>: <text[:200]>`, as the reference names it; a view of another patch is
//! the reference's `PATCH_MISMATCH` text. A `None` answer is `(None, "")` (the host settles it without reading). Arguments that do not read (not
//! kept answers, lengths that differ, kinds that are not the tuple below) raise: the host then reads every domain itself, by name.

use std::collections::HashMap;
use std::hash::{BuildHasherDefault, Hasher};
use std::sync::{Mutex, TryLockError};

use pyo3::exceptions::{PyException, PyTypeError, PyValueError};
use pyo3::prelude::*;
use pyo3::types::{PyBytes, PyDict, PyList, PySlice, PyString, PyTuple};

use crate::mesh_assembly::items;
use crate::tick_answer::{read_tick_head, Reals, TickAnswer};
use crate::tick_frame::TickAnswerV1;

/// The version of `tick_settle_v1` the host shim is written for (its `TICK_SETTLE_SCHEMA`).
pub(crate) const TICK_SETTLE_SCHEMA: u32 = 1;
/// The fields a materialized lean result does not carry (popped by `thin_result`).
const DROPPED: [&str; 4] = ["batch", "vertex_normals", "content_digest", "view"];
/// The texts of an answer that repeat across domains (outcome, clip memo, chart orientation, offset normal law, topology law, uv policy): shared.
const SHARED_TEXTS: [bool; 10] = [true, false, false, true, true, true, false, true, false, true];
const NAMES_BOUND: usize = 4096;
/// SETTLE_PAIRS_BOUND_V1: the counter pairs of a frame that repeat are the ones its first frames insert; a value that moves with the width is a
/// new pair on every tick, and a bound of 1 << 16 of them was most of the drag's steady memory slope (cover008, tracemalloc over ticks 400-500:
/// +9.4k objects of this call).
const PAIRS_BOUND: usize = 1 << 13;

/// FNV-1a: the shared names are a few hundred short texts; the default hasher's keyed rounds would cost more than the lookup saves.
struct Fnv(u64);

impl Default for Fnv {
    fn default() -> Fnv {
        Fnv(0xcbf2_9ce4_8422_2325)
    }
}

impl Hasher for Fnv {
    fn finish(&self) -> u64 {
        self.0
    }

    fn write(&mut self, bytes: &[u8]) {
        for byte in bytes {
            self.0 = (self.0 ^ u64::from(*byte)).wrapping_mul(0x0100_0000_01b3);
        }
    }
}

type FnvMap<K, V> = HashMap<K, V, BuildHasherDefault<Fnv>>;

/// One position of a counter list as the last domain had it: the name, its text, the value and the pair.
struct Slot {
    name: Box<str>,
    text: Py<PyString>,
    value: i64,
    pair: Py<PyTuple>,
}

/// The counter lists (the answer's, the certificate's) whose positions are remembered: the domains of a frame write the same names in the same
/// order, so a name is checked against the one at its position before it is looked up.
const ANSWER_COUNTERS: usize = 0;
const CERTIFICATE_COUNTERS: usize = 1;
const SLOTS_BOUND: usize = 1024;

/// The shared texts and counter pairs of the process (immutable Python objects; a domain's result holds them like any other value).
#[derive(Default)]
pub(crate) struct Shared {
    names: FnvMap<Box<str>, (u32, Py<PyString>)>,
    pairs: FnvMap<(u32, i64), Py<PyTuple>>,
    slots: [Vec<Slot>; 2],
}

static SHARED: Mutex<Option<Shared>> = Mutex::new(None);

impl Shared {
    fn name<'py>(&mut self, py: Python<'py>, text: &str) -> (Option<u32>, Bound<'py, PyString>) {
        if let Some((index, name)) = self.names.get(text) {
            return (Some(*index), name.bind(py).clone());
        }
        let name = PyString::new(py, text);
        if self.names.len() >= NAMES_BOUND {
            return (None, name);
        }
        let index = self.names.len() as u32;
        self.names.insert(text.into(), (index, name.clone().unbind()));
        (Some(index), name)
    }

    fn text<'py>(&mut self, py: Python<'py>, text: &str) -> Bound<'py, PyAny> {
        self.name(py, text).1.into_any()
    }

    fn texts<'py>(&mut self, py: Python<'py>, values: &[&str]) -> PyResult<Bound<'py, PyAny>> {
        let names: Vec<_> = values.iter().map(|value| self.text(py, value)).collect();
        Ok(PyTuple::new(py, names)?.into_any())
    }

    fn pair<'py>(&mut self, py: Python<'py>, name: &str, value: i64) -> PyResult<Bound<'py, PyAny>> {
        let (index, text) = self.name(py, name);
        if let Some(found) = index.and_then(|index| self.pairs.get(&(index, value))) {
            return Ok(found.bind(py).clone().into_any());
        }
        let pair = PyTuple::new(py, [text.into_any(), value.into_pyobject(py)?.into_any()])?;
        if let (Some(index), true) = (index, self.pairs.len() < PAIRS_BOUND) {
            self.pairs.insert((index, value), pair.clone().unbind());
        }
        Ok(pair.into_any())
    }

    fn counters<'py>(&mut self, py: Python<'py>, pairs: &[(&str, i64)], list: usize) -> PyResult<Bound<'py, PyAny>> {
        let mut rows = Vec::with_capacity(pairs.len());
        for (at, (name, value)) in pairs.iter().enumerate() {
            if let Some(slot) = self.slots[list].get_mut(at) {
                if &*slot.name == *name {
                    if slot.value != *value {
                        slot.pair = PyTuple::new(py, [slot.text.bind(py).clone().into_any(), value.into_pyobject(py)?.into_any()])?.unbind();
                        slot.value = *value;
                    }
                    rows.push(slot.pair.bind(py).clone().into_any());
                    continue;
                }
            }
            let pair = self.pair(py, name, *value)?;
            if at < SLOTS_BOUND {
                let slot = Slot { name: (*name).into(), text: pair.get_item(0)?.cast_into::<PyString>()?.unbind(), value: *value, pair: pair.clone().cast_into::<PyTuple>()?.unbind() };
                let slots = &mut self.slots[list];
                if at < slots.len() {
                    slots[at] = slot;
                } else if at == slots.len() {
                    slots.push(slot);
                }
            }
            rows.push(pair);
        }
        Ok(PyTuple::new(py, rows)?.into_any())
    }
}

/// The host's classes and names `thin_result` and `patch_mismatch` use.
pub(crate) struct Kinds<'py> {
    result: Bound<'py, PyAny>,
    interval: Bound<'py, PyAny>,
    certificate: Bound<'py, PyAny>,
    fraction: Bound<'py, PyAny>,
    array: Bound<'py, PyAny>,
    answer_field: Bound<'py, PyString>,
    unreadable: String,
    mismatch: String,
    /// The certificate width of the last domain read in this call (its numerator and denominator texts) and its `Fraction`: the domains of a frame
    /// are ticked at one width, so the frame builds ONE `Fraction` (immutable; equal to the one the reference builds per domain).
    alpha: std::cell::RefCell<Option<(String, String, Bound<'py, PyAny>)>>,
    /// The state of the call's first materialized result (RESULT_TEMPLATE_V1); never shared between calls.
    template: std::cell::RefCell<Option<Bound<'py, PyDict>>>,
}

impl<'py> Kinds<'py> {
    /// `Fraction(numerator, denominator)` of a certificate's width, built once per distinct width of the call.
    fn alpha(&self, py: Python<'py>, numerator: &str, denominator: &str) -> PyResult<Bound<'py, PyAny>> {
        if let Some((known_numerator, known_denominator, value)) = self.alpha.borrow().as_ref() {
            if known_numerator == numerator && known_denominator == denominator {
                return Ok(value.clone());
            }
        }
        let value = self.fraction.call1((integer(py, numerator)?, integer(py, denominator)?))?;
        *self.alpha.borrow_mut() = Some((numerator.to_owned(), denominator.to_owned(), value.clone()));
        Ok(value)
    }

    pub(crate) fn read(kinds: &Bound<'py, PyAny>) -> PyResult<Kinds<'py>> {
        let parts = items(kinds, "the kinds").map_err(PyTypeError::new_err)?;
        let [result, interval, certificate, fraction, array, answer_field, unreadable, mismatch]: [Bound<'py, PyAny>; 8] = parts
            .try_into()
            .map_err(|_| PyTypeError::new_err("the kinds are not (result, interval, certificate, fraction, array, answer field, unreadable, mismatch)"))?;
        Ok(Kinds {
            result,
            interval,
            certificate,
            fraction,
            array,
            answer_field: answer_field.cast_into::<PyString>().map_err(|_| PyTypeError::new_err("the answer field is not a text"))?,
            unreadable: unreadable.extract()?,
            mismatch: mismatch.extract()?,
            alpha: std::cell::RefCell::new(None),
            template: std::cell::RefCell::new(None),
        })
    }
}

/// The array `_reals` makes: an empty array of typecode d filled by its frombytes (`array("d", data)` is that call). The bytes are an owned copy
/// (READS_OWNED_COPY_V1): nothing the array type keeps can point into the head, which is freed when the answer is (no `unsafe` view of it).
fn reals<'py>(py: Python<'py>, kinds: &Kinds<'py>, values: &Reals<'_>) -> PyResult<Bound<'py, PyAny>> {
    if values.0.is_empty() {
        return kinds.array.call1(("d",));
    }
    kinds.array.call1(("d", PyBytes::new(py, values.0)))
}

/// A decimal text the reader checked (ASCII digits, a leading minus) as the Python integer the reference's conversion of the text gives.
fn integer<'py>(py: Python<'py>, text: &str) -> PyResult<Bound<'py, PyAny>> {
    match text.parse::<i64>() {
        Ok(value) => Ok(value.into_pyobject(py)?.into_any()),
        Err(_) => py.get_type::<pyo3::types::PyInt>().call1((text,)),
    }
}

fn normal<'py>(py: Python<'py>, value: Option<[f64; 3]>) -> PyResult<Bound<'py, PyAny>> {
    Ok(match value {
        Some(axes) => PyTuple::new(py, axes)?.into_any(),
        None => py.None().into_bound(py),
    })
}

/// `thin_result(answer, patch_id, domain_id)` over the answer's head as read; `extras` (DRAG_FRAME_FAST_LANE_V1) are fields written over the
/// result as it is built, as the parent's path writes them after it (none: the result `thin_result` gives).
#[allow(clippy::too_many_arguments)]
fn thin<'py>(
    py: Python<'py>,
    shared: &mut Shared,
    kinds: &Kinds<'py>,
    answer: &TickAnswer<'_>,
    kept: &Bound<'py, TickAnswerV1>,
    patch_id: i64,
    domain_id: &Bound<'py, PyAny>,
    extras: Option<&Bound<'py, PyDict>>,
) -> PyResult<Bound<'py, PyAny>> {
    let texts: Vec<Bound<'py, PyAny>> = answer
        .texts
        .iter()
        .zip(SHARED_TEXTS)
        .map(|(text, shared_text)| if shared_text { shared.text(py, text) } else { PyString::new(py, text).into_any() })
        .collect();
    let interval = match &answer.interval {
        Some(found) => kinds.interval.call1((
            shared.text(py, found.status),
            PyString::new(py, found.reason),
            found.alpha,
            found.low,
            found.high,
            found.events,
            found.clip_events,
        ))?,
        None => py.None().into_bound(py),
    };
    let certificate = match &answer.certificate {
        Some(found) => {
            let alpha = kinds.alpha(py, found.alpha_numerator, found.alpha_denominator)?;
            let positional = PyTuple::new(
                py,
                [
                    shared.text(py, found.law),
                    alpha,
                    integer(py, found.scale)?,
                    shared.texts(py, &found.markers)?,
                    PyString::new(py, found.detail).into_any(),
                    found.vertex_count.into_pyobject(py)?.into_any(),
                    found.loop_count.into_pyobject(py)?.into_any(),
                    reals(py, kinds, &found.position_slopes)?,
                    reals(py, kinds, &found.loop_slopes)?,
                ],
            )?;
            let named = PyDict::new(py);
            named.set_item(pyo3::intern!(py, "counters"), shared.counters(py, &found.counters, CERTIFICATE_COUNTERS)?)?;
            named.set_item(pyo3::intern!(py, "approximate"), shared.texts(py, &found.approximate)?)?;
            named.set_item(pyo3::intern!(py, "approximate_rate"), found.approximate_rate)?;
            named.set_item(pyo3::intern!(py, "memo"), shared.text(py, found.memo))?;
            named.set_item(pyo3::intern!(py, "vertex_limit_widths"), reals(py, kinds, &found.vertex_limit_widths)?)?;
            named.set_item(pyo3::intern!(py, "vertex_floor_widths"), reals(py, kinds, &found.vertex_floor_widths)?)?;
            kinds.certificate.call(positional, Some(&named))?
        }
        None => py.None().into_bound(py),
    };
    let materialized = answer.texts[0] == "MATERIALIZED";
    // RESULT_TEMPLATE_V1: a materialized result after the first of the call is the first one's state (every field the constructor gave it, the
    // dropped ones gone, the answer and `lean` set) with this domain's values written over it - the keys in the same order, the defaults the
    // same immutable values - instead of the constructor, a copy and a second object per domain
    let template = if materialized { kinds.template.borrow().as_ref().map(|template| template.copy()).transpose()? } else { None };
    let named = template.clone().unwrap_or_else(|| PyDict::new(py));
    named.set_item(pyo3::intern!(py, "patch_id"), patch_id)?;
    named.set_item(pyo3::intern!(py, "domain_id"), domain_id.str()?)?;
    named.set_item(pyo3::intern!(py, "outcome"), &texts[0])?;
    if template.is_none() {
        named.set_item(pyo3::intern!(py, "batch"), py.None())?;
    }
    named.set_item(pyo3::intern!(py, "detail"), &texts[1])?;
    named.set_item(pyo3::intern!(py, "counters"), shared.counters(py, &answer.counters, ANSWER_COUNTERS)?)?;
    named.set_item(pyo3::intern!(py, "normal"), normal(py, answer.normal)?)?;
    let diagnostics: Vec<_> = answer.diagnostics.iter().map(|text| PyString::new(py, text)).collect();
    named.set_item(pyo3::intern!(py, "diagnostics"), PyTuple::new(py, diagnostics)?)?;
    named.set_item(pyo3::intern!(py, "source_normal"), normal(py, answer.source_normal)?)?;
    named.set_item(pyo3::intern!(py, "chart_orientation"), &texts[4])?;
    named.set_item(pyo3::intern!(py, "offset_normal_law"), &texts[5])?;
    named.set_item(pyo3::intern!(py, "offset_normals_digest"), &texts[6])?;
    named.set_item(pyo3::intern!(py, "decal_topology_law"), &texts[7])?;
    named.set_item(pyo3::intern!(py, "clip_memo"), &texts[3])?;
    named.set_item(pyo3::intern!(py, "alpha_interval"), interval)?;
    named.set_item(pyo3::intern!(py, "structure_digest"), &texts[8])?;
    named.set_item(pyo3::intern!(py, "step_path"), &texts[2])?;
    named.set_item(pyo3::intern!(py, "parametric"), certificate)?;
    named.set_item(pyo3::intern!(py, "uv_policy_id"), &texts[9])?;
    if let Some(extras) = extras {
        for (name, value) in extras.iter() {
            named.set_item(name, value)?;
        }
    }
    let state = match template {
        Some(state) => {
            state.set_item(&kinds.answer_field, kept)?;
            state
        }
        None => {
            let result = kinds.result.call((), Some(&named))?;
            if !materialized {
                return Ok(result);
            }
            let state = result.getattr(pyo3::intern!(py, "__dict__"))?.cast_into::<PyDict>()?.copy()?;
            for name in DROPPED {
                if state.contains(name)? {
                    state.del_item(name)?;
                }
            }
            state.set_item(&kinds.answer_field, kept)?;
            state.set_item(pyo3::intern!(py, "lean"), true)?;
            *kinds.template.borrow_mut() = Some(state.copy()?);
            state
        }
    };
    let copy = kinds.result.getattr(pyo3::intern!(py, "__new__"))?.call1((&kinds.result,))?;
    copy.getattr(pyo3::intern!(py, "__dict__"))?.call_method1(pyo3::intern!(py, "update"), (state,))?;
    Ok(copy)
}

/// `patch_mismatch(result, patch_id)`: the view's patch (`int64` at 8 of its header) against the domain's, or the reason.
fn mismatch(py: Python<'_>, kinds: &Kinds<'_>, result: &Bound<'_, PyAny>, kept: &TickAnswerV1, materialized: bool, patch_id: i64) -> PyResult<String> {
    let header: Option<Vec<u8>> = if materialized {
        kept.kept_view().map(|view| view[..view.len().min(16)].to_vec())
    } else {
        let state = result.getattr(pyo3::intern!(py, "__dict__"))?.cast_into::<PyDict>()?;
        match state.get_item("view_bytes")? {
            None => None,
            Some(value) if value.is_none() => None,
            Some(value) => Some(value.cast_into::<PyBytes>().map_err(|_| PyTypeError::new_err("TICK_SETTLE: a view that is not bytes"))?.as_bytes().iter().take(16).copied().collect()),
        }
    };
    let Some(header) = header else {
        return Ok(String::new());
    };
    if header.len() < 16 {
        return Ok(format!("{}: the view header does not read (error)", kinds.mismatch));
    }
    let viewed = i64::from_le_bytes(header[8..16].try_into().expect("eight bytes"));
    Ok(if viewed == patch_id { String::new() } else { format!("{}: a view of patch {viewed} answered for patch {patch_id}", kinds.mismatch) })
}

/// The reason the reference gives an exception of the host's classes: a `ValueError` is `UNREADABLE`, another `Exception` is named with its
/// type and text; what is not an `Exception` (an interrupt) propagates, as it does past the reference's `except Exception`.
fn named(py: Python<'_>, error: PyErr, unreadable: &str) -> PyResult<String> {
    if error.is_instance_of::<PyValueError>(py) {
        return Ok(unreadable.to_string());
    }
    if !error.is_instance_of::<PyException>(py) {
        return Err(error);
    }
    let value = error.value(py);
    let kind = value.get_type().name()?;
    let text = value.str()?.get_item(PySlice::new(py, 0, 200, 1))?;
    Ok(format!("{unreadable}: {kind}: {text}"))
}

/// One domain read: the result (or `None`), the reason, and whether the result is a materialized one (it carries the answer).
pub(crate) type Settled<'py> = (Option<Bound<'py, PyAny>>, String, bool);

/// One domain: the head taken and read, the result built (with `extras`) and checked.
#[allow(clippy::too_many_arguments)]
pub(crate) fn settle_one<'py>(
    py: Python<'py>,
    shared: &mut Shared,
    kinds: &Kinds<'py>,
    kept: &Bound<'py, TickAnswerV1>,
    patch_id: i64,
    domain_id: &Bound<'py, PyAny>,
    extras: Option<&Bound<'py, PyDict>>,
) -> PyResult<Settled<'py>> {
    let answer = kept.get();
    let Ok(head) = answer.take_head() else {
        return Ok((None, kinds.unreadable.clone(), false));
    };
    let Ok(read) = read_tick_head(&head) else {
        return Ok((None, kinds.unreadable.clone(), false));
    };
    let materialized = read.texts[0] == "MATERIALIZED";
    let result = match thin(py, shared, kinds, &read, kept, patch_id, domain_id, extras) {
        Ok(result) => result,
        Err(error) => return Ok((None, named(py, error, &kinds.unreadable)?, false)),
    };
    let refused = mismatch(py, kinds, &result, answer, materialized, patch_id)?;
    Ok(if refused.is_empty() { (Some(result), refused, materialized) } else { (None, refused, false) })
}

/// `work` with the process's shared names, never waited for: the host's classes run Python, which may hand the GIL to another thread settling
/// its own frame; that call then reads with names of its own (the same values, not shared).
pub(crate) fn with_shared<R>(work: impl FnOnce(&mut Shared) -> R) -> R {
    let mut guard = match SHARED.try_lock() {
        Ok(guard) => Some(guard),
        Err(TryLockError::Poisoned(poisoned)) => Some(poisoned.into_inner()),
        Err(TryLockError::WouldBlock) => None,
    };
    let mut own = None;
    let shared = match guard.as_mut() {
        Some(guard) => guard.get_or_insert_with(Shared::default),
        None => own.get_or_insert_with(Shared::default),
    };
    work(shared)
}

/// `[(result | None, reason)]` of a frame's kept answers (`None` entries answer `(None, "")`), in the order given.
#[pyfunction]
pub fn tick_settle_v1<'py>(py: Python<'py>, answers: &Bound<'py, PyAny>, patch_ids: Vec<i64>, domain_ids: &Bound<'py, PyAny>, kinds: &Bound<'py, PyAny>) -> PyResult<Bound<'py, PyList>> {
    let answers = items(answers, "the answers").map_err(PyTypeError::new_err)?;
    let domain_ids = items(domain_ids, "the domain ids").map_err(PyTypeError::new_err)?;
    if answers.len() != patch_ids.len() || answers.len() != domain_ids.len() {
        return Err(PyTypeError::new_err("TICK_SETTLE: the answers, patch ids and domain ids differ in length"));
    }
    let kinds = Kinds::read(kinds)?;
    let mut kept = Vec::with_capacity(answers.len());
    for answer in &answers {
        kept.push(if answer.is_none() {
            None
        } else {
            Some(answer.cast::<TickAnswerV1>().map_err(|_| PyTypeError::new_err("TICK_SETTLE: an answer is not a kept tick answer"))?.clone())
        });
    }
    with_shared(|shared| {
        let rows = PyList::empty(py);
        for ((answer, patch_id), domain_id) in kept.iter().zip(patch_ids).zip(&domain_ids) {
            let (result, reason) = match answer {
                None => (None, String::new()),
                Some(answer) => {
                    let (result, reason, _materialized) = settle_one(py, shared, &kinds, answer, patch_id, domain_id, None)?;
                    (result, reason)
                }
            };
            let result = result.unwrap_or_else(|| py.None().into_bound(py));
            rows.append(PyTuple::new(py, [result, PyString::new(py, &reason).into_any()])?)?;
        }
        Ok(rows)
    })
}
