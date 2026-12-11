//! THREAD-1a (TICK_BATCH_THREADS_V1): the drag tick of EVERY domain of a frame as ONE crossing. The domains of the frame (an open `TickDomain`,
//! TICK_DOMAIN_NATIVE_V1, or the bytes of its wire, PREPARED_DOMAIN_WIRE_V1) are opened and ticked on a dedicated pool of threads under one
//! `py.detach`, instead of one crossing per domain (or a task of the worker processes per domain).
//!
//! The batch is the single tick N times: every entry runs `TickDomain::tick_detached`, the body of `TickDomain.tick`, so the stickiness rules
//! are ONE set (a domain decline is kept by the handle, a decline of the run is not). On top of it the batch keeps:
//! * ORDER: the answers come back in the order of the entries. Entries of the same handle are one task, run in their input order on one thread;
//!   different handles share nothing (each owns its memo), so the answers are the same bytes at any number of threads;
//! * OPEN: a wire entry is opened on the pool (`TickDomain::open_detached`, in parallel, inside the batch's wall); the handle comes back to the
//!   host only while the domain is the tick's: a handle whose decline is kept is dropped where it was opened (THREAD-1a2, M4);
//! * PANIC: a panic of an entry is that entry's named decline (`INTERNAL:TICK_DOMAIN_PANIC: ...`), kept by the host; the other entries run on;
//! * CANCEL: an entry that starts after the run's flag (`TickCancelV1`) is set answers `RUN:CANCELLED`, a decline of that call: nothing of its
//!   handle is touched (no open, no lock, no tick), nothing is kept (THREAD-1a2, M2);
//! * THREADS: from the argument (the host reads `CFTUV_TICK_THREADS`, default the physical cores); 1 runs the entries in order on the calling
//!   thread, with no pool. The pool is the batch's own (never rayon's global one), built once per thread count and kept for the process.
//!
//! A call that fails as a whole (a thread count out of range, a pool that does not start) is a `ValueError` and ticks nothing; the host answers
//! that frame with single ticks, by name (THREAD-1a2, M1). `tick_policy_decline_v1` names the run's policy the tick does not port BEFORE the host
//! opens anything (M4). `tick_coverage_batch_v1` is the batch form of the TEST SEAM `TickDomain.coverage_v1` (the product never calls it).

use std::collections::HashMap;
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};

use cftuv_tick::{Decline, TickPolicy};
use pyo3::exceptions::{PyRuntimeError, PyTypeError, PyValueError};
use pyo3::prelude::*;
use pyo3::types::PyBytes;
use rayon::prelude::*;
use rayon::{ThreadPool, ThreadPoolBuilder};

use crate::engine_session::EngineSessionV1;
use crate::tick_domain::{CoverageRows, TickDomain};
use crate::tick_frame::{FrameLaws, FrameTag, TickAnswerV1, TickFrameV1};

/// The version of the batch entries (`tick_batch_v1`, `tick_coverage_batch_v1`, `tick_policy_decline_v1`, `TickCancelV1`); the host shim checks it.
/// 2: wire entries opened in the batch, the opened handle in the answer, the cancel flag, the policy asked before opening (THREAD-1a2).
pub const TICK_BATCH_SCHEMA: u32 = 2;
/// The most threads a batch takes (a guard against a misread setting, not a tuning).
pub const MAX_TICK_THREADS: usize = 256;
/// The stack of a pool thread: the tick runs on the worker's main thread elsewhere, so it gets a main thread's room, not a spawned thread's 2 MiB.
const STACK_BYTES: usize = 8 << 20;
/// The decline of an entry that started after the run was cancelled: `RUN:CANCELLED`, that call only.
pub(crate) const CANCELLED: &str = "CANCELLED";

/// The batch's own pool, for the thread count it was built with: the next batch with the same count reuses it; another count builds its own and the
/// old one ends when the last batch holding it returns.
static POOL: Mutex<Option<(usize, Arc<ThreadPool>)>> = Mutex::new(None);

pub(crate) fn pool_of(threads: usize) -> Result<Arc<ThreadPool>, String> {
    let mut kept = POOL.lock().unwrap_or_else(|poisoned| poisoned.into_inner());
    if let Some((count, pool)) = kept.as_ref() {
        if *count == threads {
            return Ok(Arc::clone(pool));
        }
    }
    let pool = ThreadPoolBuilder::new()
        .num_threads(threads)
        .thread_name(|index| format!("cftuv-tick-{index}"))
        .stack_size(STACK_BYTES)
        .build()
        .map_err(|error| format!("TICK_BATCH_POOL_UNAVAILABLE: {error}"))?;
    let pool = Arc::new(pool);
    *kept = Some((threads, Arc::clone(&pool)));
    Ok(pool)
}

/// The thread count of a batch, checked: `1..=MAX_TICK_THREADS`.
pub(crate) fn checked_threads(threads: usize) -> Result<usize, String> {
    if threads == 0 || threads > MAX_TICK_THREADS {
        return Err(format!("threads must be in 1..={MAX_TICK_THREADS}, not {threads}"));
    }
    Ok(threads)
}

/// The run's order to stop, read by the threads of a batch without the GIL (M2). The host links it to the run's `threading.Event`
/// (`CancelOrderV1.link`): setting the order sets the flag, and every entry that has not started answers `RUN:CANCELLED`.
#[pyclass(frozen, module = "cftuv_native._core")]
pub struct TickCancelV1 {
    pub(crate) flag: AtomicBool,
}

#[pymethods]
impl TickCancelV1 {
    #[new]
    fn new() -> Self {
        TickCancelV1 { flag: AtomicBool::new(false) }
    }

    /// Sets the flag (never cleared: a cancelled run stays cancelled).
    pub(crate) fn set(&self) {
        self.flag.store(true, Ordering::Release);
    }

    pub(crate) fn is_set(&self) -> bool {
        self.flag.load(Ordering::Acquire)
    }
}

/// Why an entry has no answer of its work: a panic escaped it (named; the host keeps it), or the run was cancelled before it started.
#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) enum Stop {
    Panic(String),
    Cancelled,
}

/// The name of a panic that escaped an entry (the inner tick catches its own; this one catches the rest of the entry).
fn panicked(payload: Box<dyn std::any::Any + Send>) -> String {
    cftuv_tick::engine::panic_name(payload.as_ref())
}

/// `work` over `entries`, answered in the order of the entries. Entries with the same `key` (one handle) form one task that runs them in their
/// input order; the tasks run on the batch's pool of `threads` (1: in order on this thread). An entry that starts after `cancelled()` is
/// `Stop::Cancelled` without its work; a panic of `work` is that entry's `Stop::Panic`.
pub(crate) fn run_grouped<E, K, R>(
    threads: usize,
    entries: &[E],
    key: impl Fn(&E) -> K,
    cancelled: impl Fn() -> bool + Sync,
    work: impl Fn(&E) -> R + Sync,
) -> Result<Vec<Result<R, Stop>>, String>
where
    E: Sync,
    K: Eq + std::hash::Hash,
    R: Send,
{
    let threads = checked_threads(threads)?;
    let guarded = |entry: &E| {
        if cancelled() {
            return Err(Stop::Cancelled);
        }
        catch_unwind(AssertUnwindSafe(|| work(entry))).map_err(|payload| Stop::Panic(panicked(payload)))
    };
    if threads == 1 {
        return Ok(entries.iter().map(guarded).collect());
    }
    let mut group_of: HashMap<K, usize> = HashMap::new();
    let mut groups: Vec<Vec<usize>> = Vec::new();
    for (index, entry) in entries.iter().enumerate() {
        let group = *group_of.entry(key(entry)).or_insert_with(|| {
            groups.push(Vec::new());
            groups.len() - 1
        });
        groups[group].push(index);
    }
    let pool = pool_of(threads)?;
    let answered: Vec<Vec<(usize, Result<R, Stop>)>> = pool.install(|| {
        groups.par_iter().with_max_len(1).map(|group| group.iter().map(|&index| (index, guarded(&entries[index]))).collect()).collect()
    });
    let mut ordered: Vec<Option<Result<R, Stop>>> = (0..entries.len()).map(|_| None).collect();
    for (index, answer) in answered.into_iter().flatten() {
        ordered[index] = Some(answer);
    }
    Ok(ordered.into_iter().map(|answer| answer.unwrap_or_else(|| Err(Stop::Panic("INTERNAL:TICK_BATCH_ENTRY_UNANSWERED".to_owned())))).collect())
}

/// One entry of a tick batch: a handle the host holds, or the wire of a domain the batch opens.
pub(crate) enum Slot<'a> {
    Handle(&'a TickDomain),
    Wire(&'a [u8]),
}

/// The answer of one entry: the handle the batch opened (only for a wire entry, only while the domain is the tick's), the TICK_BUFFERS_V1 bytes
/// or `None`, the decline of this call and the decline the handle keeps after it (empty while the domain is the tick's).
#[derive(Default)]
pub(crate) struct Ticked {
    pub(crate) opened: Option<TickDomain>,
    pub(crate) bytes: Option<Vec<u8>>,
    pub(crate) records: Option<cftuv_tick::commit_store::CommitData>,
    /// The bytes kept where they were ticked (`tick_all_kept` with a frame's tag): `bytes` is then `None`.
    pub(crate) answer: Option<TickAnswerV1>,
    pub(crate) reason: String,
    pub(crate) kept: String,
}

fn ticked(handle: &TickDomain, alpha_text: &str, policy: &TickPolicy) -> Ticked {
    match handle.tick_with_records(alpha_text, policy) {
        Ok((bytes, records)) => Ticked { bytes: Some(bytes), records, ..Ticked::default() },
        // A full audit carries no drag history. In particular an old AT_WIDTH decline is not the result of this audit.
        Err(reason) if policy.full_checks => {
            let local = reason.starts_with("RUN:") || policy.unsupported().is_some();
            let kept = if local { String::new() } else { reason.clone() };
            Ticked { reason, kept, ..Ticked::default() }
        }
        Err(reason) => Ticked { reason, kept: handle.kept_decline(), ..Ticked::default() },
    }
}

/// The tick of every entry at one width and one policy: a wire is opened here, then `TickDomain::tick_detached` per entry and the decline the
/// handle keeps. `cancel` set: the entries not started yet answer `RUN:CANCELLED` and touch nothing. The product calls `tick_all_kept`; this
/// form is the tests'.
#[cfg(test)]
pub(crate) fn tick_all(slots: &[Slot], alpha_text: &str, policy: &TickPolicy, threads: usize, cancel: Option<&TickCancelV1>) -> Result<Vec<Ticked>, String> {
    tick_all_kept(slots, alpha_text, policy, threads, cancel, None)
}

/// `tick_all`; with a frame's `tag` every answer's bytes are moved into a `TickAnswerV1` where they were ticked (on the batch's threads: read
/// once, the view located and split from the head, TICK_ANSWER_STALE_NAMED_V1).
pub(crate) fn tick_all_kept(
    slots: &[Slot],
    alpha_text: &str,
    policy: &TickPolicy,
    threads: usize,
    cancel: Option<&TickCancelV1>,
    tag: Option<&Arc<FrameTag>>,
) -> Result<Vec<Ticked>, String> {
    tick_projected(slots, alpha_text, policy, threads, cancel, tag, false)
}

fn tick_projected(
    slots: &[Slot],
    alpha_text: &str,
    policy: &TickPolicy,
    threads: usize,
    cancel: Option<&TickCancelV1>,
    tag: Option<&Arc<FrameTag>>,
    defer_records: bool,
) -> Result<Vec<Ticked>, String> {
    let key = |slot: &Slot| match slot {
        Slot::Handle(handle) => (0u8, handle.domain.group_id()),
        Slot::Wire(wire) => (1u8, wire.as_ptr() as usize),
    };
    let keep = |mut answer: Ticked| {
        if !defer_records {
            if let Some(records) = &mut answer.records {
                if let Err(reason) = records.make_portable() {
                    return Ticked { reason: reason.reason(), ..Ticked::default() };
                }
            }
        }
        if let Some(tag) = tag {
            if let Some(bytes) = answer.bytes.take() {
                answer.answer = Some(TickAnswerV1::kept(bytes, Arc::clone(tag)));
            }
        }
        answer
    };
    let answers = run_grouped(threads, slots, key, || cancel.is_some_and(TickCancelV1::is_set), |slot| match slot {
        Slot::Handle(handle) => keep(ticked(handle, alpha_text, policy)),
        Slot::Wire(wire) => {
            let handle = TickDomain::open_detached(wire);
            let answer = keep(ticked(&handle, alpha_text, policy));
            // a kept decline: the domain is the reference's for good, its handle is dropped here and never held by the host (M4)
            Ticked { opened: answer.kept.is_empty().then_some(handle), ..answer }
        }
    })?;
    Ok(answers
        .into_iter()
        .zip(slots)
        .map(|(answer, slot)| {
            // A fast slot may have been released while the pool was still running other domains.
            if let Slot::Handle(handle) = slot {
                if let Err(reason) = handle.domain.check() {
                    return Ticked { reason, ..Ticked::default() };
                }
            }
            match answer {
                Ok(ticked) => ticked,
                Err(Stop::Cancelled) => Ticked { reason: Decline::Run(CANCELLED.to_owned()).reason(), ..Ticked::default() },
                Err(Stop::Panic(reason)) => Ticked { kept: reason.clone(), reason, ..Ticked::default() },
            }
        })
        .collect())
}

/// The batch of a frame: `[(opened handle | None, answer | None, decline, kept decline), ...]` in the order of `entries` (TICK_BATCH_THREADS_V1).
/// An entry is an open `TickDomain` or the bytes of a wire (opened here; the handle comes back while the domain is the tick's). A handle that
/// appears twice is ticked twice, in order, on one thread. `cancel` (a `TickCancelV1`) stops the entries that have not started. `threads`
/// outside `1..=256` and a pool that does not start are a `ValueError` of the call (nothing was ticked); an entry of another type is a `TypeError`.
/// An answer is the TICK_BUFFERS_V1 `bytes`, or with `frame` (a `TickFrameV1`, TICK_ANSWERS_KEPT_V1) a `TickAnswerV1` that keeps them in Rust
/// (moved, not copied into Python) under the frame's id and THIS call's width and laws (TICK_ANSWER_STALE_NAMED_V1).
#[pyfunction]
#[pyo3(signature = (entries, alpha_text, uv_policy_id, topology_law, lift_law, decal_offset = "", threads = 1, cancel = None, frame = None))]
#[allow(clippy::too_many_arguments, clippy::type_complexity)]
pub fn tick_batch_v1<'py>(
    py: Python<'py>,
    entries: Vec<Bound<'py, PyAny>>,
    alpha_text: &str,
    uv_policy_id: &str,
    topology_law: &str,
    lift_law: &str,
    decal_offset: &str,
    threads: usize,
    cancel: Option<Bound<'py, TickCancelV1>>,
    frame: Option<Bound<'py, TickFrameV1>>,
) -> PyResult<Vec<BatchEntryAnswer<'py>>> {
    let policy = batch_policy(uv_policy_id, topology_law, lift_law, decal_offset, false);
    dispatch_batch(py, entries, alpha_text, policy, threads, cancel, frame, None, false, |entry, _| Ok(entry))
}

/// A production COMMIT validates and audits all materialized domains under the same laws, cancellation and batch scheduling as the drag.
#[pyfunction]
#[pyo3(signature = (entries, alpha_text, uv_policy_id, topology_law, lift_law, decal_offset = "", threads = 1, cancel = None, frame = None, *, engine = None, resident_results = true))]
#[allow(clippy::too_many_arguments, clippy::type_complexity)]
pub fn tick_commit_batch_v1<'py>(
    py: Python<'py>,
    entries: Vec<Bound<'py, PyAny>>,
    alpha_text: &str,
    uv_policy_id: &str,
    topology_law: &str,
    lift_law: &str,
    decal_offset: &str,
    threads: usize,
    cancel: Option<Bound<'py, TickCancelV1>>,
    frame: Option<Bound<'py, TickFrameV1>>,
    engine: Option<Bound<'py, EngineSessionV1>>,
    resident_results: bool,
) -> PyResult<Vec<CommitEntryAnswer<'py>>> {
    let policy = batch_policy(uv_policy_id, topology_law, lift_law, decal_offset, true);
    let owner = engine.as_ref().map(|engine| engine.get());
    let id = frame.as_ref().map(|frame| frame.get().id);
    let defer_records = resident_results && owner.is_some() && id.is_some();
    dispatch_batch(py, entries, alpha_text, policy, threads, cancel, frame, owner, defer_records, |(opened, answer, reason, kept), records| {
        let heavy = match (records, owner, id) {
            (Some(data), Some(owner), Some(id)) => Some(crate::commit_store::bind(py, &owner.inner.results, id, data, resident_results)?),
            (Some(data), _, _) => Some(PyBytes::new(py, &data.into_bytes().map_err(|d| PyValueError::new_err(d.reason()))?).into_any()),
            (None, _, _) => None,
        };
        Ok((opened, answer, reason, kept, heavy))
    })
}

type BatchEntryAnswer<'py> = (Option<Bound<'py, TickDomain>>, Option<Bound<'py, PyAny>>, String, String);

type CommitEntryAnswer<'py> = (Option<Bound<'py, TickDomain>>, Option<Bound<'py, PyAny>>, String, String, Option<Bound<'py, PyAny>>);

pub(crate) fn batch_policy(uv_policy_id: &str, topology_law: &str, lift_law: &str, decal_offset: &str, full_checks: bool) -> TickPolicy {
    TickPolicy {
        uv_policy_id: uv_policy_id.to_owned(),
        topology_law: topology_law.to_owned(),
        lift_law: lift_law.to_owned(),
        decal_offset: decal_offset.to_owned(),
        certificate: crate::tick_domain::certificate_order(),
        full_checks,
    }
}

#[allow(clippy::too_many_arguments)]
fn dispatch_batch<'py, T>(
    py: Python<'py>,
    entries: Vec<Bound<'py, PyAny>>,
    alpha_text: &str,
    policy: TickPolicy,
    threads: usize,
    cancel: Option<Bound<'py, TickCancelV1>>,
    frame: Option<Bound<'py, TickFrameV1>>,
    engine: Option<&EngineSessionV1>,
    defer_records: bool,
    project: impl Fn(BatchEntryAnswer<'py>, Option<cftuv_tick::commit_store::CommitData>) -> PyResult<T>,
) -> PyResult<Vec<T>> {
    let mut slots = Vec::with_capacity(entries.len());
    for entry in &entries {
        if let Ok(handle) = entry.cast::<TickDomain>() {
            slots.push(Slot::Handle(handle.get()));
        } else if let Ok(wire) = entry.cast::<PyBytes>() {
            slots.push(Slot::Wire(wire.as_bytes()));
        } else {
            return Err(PyTypeError::new_err("an entry of a tick batch is a TickDomain or the bytes of a prepared wire"));
        }
    }
    let flag = cancel.as_ref().map(|cancel| cancel.get());
    let validate = || -> PyResult<()> {
        if let Some(owner) = engine {
            owner.check()?;
            for slot in &slots {
                let Slot::Handle(handle) = slot else { return Err(PyRuntimeError::new_err("RUN:ENGINE_SESSION_STALE")) };
                handle.domain.check_owner(&owner.inner).map_err(PyRuntimeError::new_err)?;
            }
        }
        Ok(())
    };
    validate()?;
    // M3: the tag is what THIS call ticks under - its own width and laws; the frame gives only its id
    let tag = frame.as_ref().map(|frame| {
        let laws = FrameLaws {
            alpha_text: alpha_text.to_owned(),
            uv_policy_id: policy.uv_policy_id.clone(),
            topology_law: policy.topology_law.clone(),
            lift_law: policy.lift_law.clone(),
            decal_offset: policy.decal_offset.clone(),
        };
        Arc::new(FrameTag { id: frame.get().id, laws })
    });
    let answers = py.detach(|| tick_projected(&slots, alpha_text, &policy, threads, flag, tag.as_ref(), defer_records)).map_err(PyValueError::new_err)?;
    validate()?;
    if engine.is_some() && flag.is_some_and(TickCancelV1::is_set) {
        return Err(PyRuntimeError::new_err("RUN:CANCELLED"));
    }
    answers
        .into_iter()
        .map(|answer| {
            let opened = answer.opened.map(|handle| Bound::new(py, handle)).transpose()?;
            let data = match (answer.answer, answer.bytes) {
                (Some(kept), _) => Some(Bound::new(py, kept)?.into_any()),
                (None, Some(data)) => Some(PyBytes::new(py, &data).into_any()),
                (None, None) => None,
            };
            project((opened, data, answer.reason, answer.kept), answer.records)
        })
        .collect()
}

/// The decline of a run's policy the tick does not port (`UNSUPPORTED:<policy>`, `UNSUPPORTED:LIFT_LAW:<law>`), `""` when the tick reads it:
/// the same decline every handle answers, asked ONCE before the host opens anything (M4). A decline of the run, never kept.
#[pyfunction]
#[pyo3(signature = (uv_policy_id, topology_law, lift_law, decal_offset = ""))]
pub fn tick_policy_decline_v1(uv_policy_id: &str, topology_law: &str, lift_law: &str, decal_offset: &str) -> String {
    let policy = batch_policy(uv_policy_id, topology_law, lift_law, decal_offset, false);
    policy.unsupported().map(|decline| decline.reason()).unwrap_or_default()
}

/// TEST SEAM, batch form of `TickDomain.coverage_v1`: `[(rows | None, decline), ...]` in the order of `entries` (`(handle, width)`), on
/// `threads` as the tick batch runs (TICK_BATCH_THREADS_V1). Keeps nothing on the handles but a panic's decline.
#[pyfunction]
#[pyo3(signature = (entries, threads = 1))]
#[allow(clippy::type_complexity)]
pub fn tick_coverage_batch_v1<'py>(
    py: Python<'py>,
    entries: Vec<(Bound<'py, TickDomain>, String)>,
    threads: usize,
) -> PyResult<Vec<(Option<CoverageRows>, String)>> {
    let refs: Vec<(&TickDomain, &str)> = entries.iter().map(|(handle, alpha)| (handle.get(), alpha.as_str())).collect();
    let answers = py
        .detach(|| {
            run_grouped(threads, &refs, |(handle, _)| handle.domain.group_id(), || false, |(handle, alpha)| handle.coverage_detached(alpha))
        })
        .map_err(PyValueError::new_err)?;
    Ok(answers
        .into_iter()
        .map(|answer| match answer {
            Ok(Ok(rows)) => (Some(rows), String::new()),
            Ok(Err(reason)) | Err(Stop::Panic(reason)) => (None, reason),
            Err(Stop::Cancelled) => (None, Decline::Run(CANCELLED.to_owned()).reason()),
        })
        .collect())
}

#[cfg(test)]
#[path = "tick_batch_tests.rs"]
mod tests;
