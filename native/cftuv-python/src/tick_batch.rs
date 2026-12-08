//! THREAD-1a (TICK_BATCH_THREADS_V1): the drag tick of EVERY domain of a frame as ONE crossing. The handles of the frame (`TickDomain`,
//! TICK_DOMAIN_NATIVE_V1) are ticked on a dedicated pool of threads under one `py.detach`, instead of one crossing per domain (or a task of the
//! worker processes per domain).
//!
//! The batch is the single tick N times: every entry runs `TickDomain::tick_detached`, the body of `TickDomain.tick`, so the stickiness rules
//! are ONE set (a domain decline is kept by the handle, a decline of the run is not). On top of it the batch keeps:
//! * ORDER: the answers come back in the order of the entries. Entries of the same handle are one task, run in their input order on one thread;
//!   different handles share nothing (each owns its memo), so the answers are the same bytes at any number of threads;
//! * PANIC: a panic of an entry is that entry's named decline (`INTERNAL:TICK_DOMAIN_PANIC: ...`), kept by the host; the other entries run on;
//! * THREADS: from the argument (the host reads `CFTUV_TICK_THREADS`, default the physical cores); 1 runs the entries in order on the calling
//!   thread, with no pool. The pool is the batch's own (never rayon's global one), built once per thread count and kept for the process.
//!
//! `tick_coverage_batch_v1` is the batch form of the TEST SEAM `TickDomain.coverage_v1` (the product never calls it): the determinism and the
//! speed of the threads are measured on real Rust work while the tick still declines its materialization.

use std::collections::HashMap;
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::sync::{Arc, Mutex};

use cftuv_tick::TickPolicy;
use pyo3::exceptions::PyValueError;
use pyo3::prelude::*;
use pyo3::types::PyBytes;
use rayon::prelude::*;
use rayon::{ThreadPool, ThreadPoolBuilder};

use crate::tick_domain::{panic_text, CoverageRows, TickDomain, PANIC};

/// The version of the batch entries (`tick_batch_v1`, `tick_coverage_batch_v1`); the host shim checks it.
pub const TICK_BATCH_SCHEMA: u32 = 1;
/// The most threads a batch takes (a guard against a misread setting, not a tuning).
pub const MAX_TICK_THREADS: usize = 256;
/// The stack of a pool thread: the tick runs on the worker's main thread elsewhere, so it gets a main thread's room, not a spawned thread's 2 MiB.
const STACK_BYTES: usize = 8 << 20;

/// The batch's own pool, for the thread count it was built with: the next batch with the same count reuses it.
static POOL: Mutex<Option<(usize, Arc<ThreadPool>)>> = Mutex::new(None);

fn pool_of(threads: usize) -> Result<Arc<ThreadPool>, String> {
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

/// The name of a panic that escaped an entry (the inner tick catches its own; this one catches the rest of the entry).
fn panicked(payload: Box<dyn std::any::Any + Send>) -> String {
    format!("INTERNAL:{PANIC}: {}", panic_text(payload.as_ref()))
}

/// `work` over `entries`, answered in the order of the entries. Entries with the same `key` (one handle) form one task that runs them in their
/// input order; the tasks run on the batch's pool of `threads` (1: in order on this thread). A panic of `work` is that entry's `Err`.
pub(crate) fn run_grouped<E, K, R>(
    threads: usize,
    entries: &[E],
    key: impl Fn(&E) -> K,
    work: impl Fn(&E) -> Result<R, String> + Sync,
) -> Result<Vec<Result<R, String>>, String>
where
    E: Sync,
    K: Eq + std::hash::Hash,
    R: Send,
{
    let threads = checked_threads(threads)?;
    let guarded = |entry: &E| catch_unwind(AssertUnwindSafe(|| work(entry))).unwrap_or_else(|payload| Err(panicked(payload)));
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
    let answered: Vec<Vec<(usize, Result<R, String>)>> = pool.install(|| {
        groups.par_iter().with_max_len(1).map(|group| group.iter().map(|&index| (index, guarded(&entries[index]))).collect()).collect()
    });
    let mut ordered: Vec<Option<Result<R, String>>> = (0..entries.len()).map(|_| None).collect();
    for (index, answer) in answered.into_iter().flatten() {
        ordered[index] = Some(answer);
    }
    Ok(ordered.into_iter().map(|answer| answer.unwrap_or_else(|| Err("INTERNAL:TICK_BATCH_ENTRY_UNANSWERED".to_owned()))).collect())
}

/// One entry of a tick batch: `(TICK_BUFFERS_V1 bytes | None, the decline of this call, the decline the handle keeps after it)`.
pub(crate) type TickAnswer = (Option<Vec<u8>>, String, String);

/// The tick of every handle at one width and one policy: `TickDomain::tick_detached` per handle, then the decline the handle keeps.
pub(crate) fn tick_all(handles: &[&TickDomain], alpha_text: &str, policy: &TickPolicy, threads: usize) -> Result<Vec<TickAnswer>, String> {
    let answers = run_grouped(threads, handles, |handle| *handle as *const TickDomain as usize, |handle| {
        Ok(match handle.tick_detached(alpha_text, policy) {
            Ok(bytes) => (Some(bytes), String::new(), String::new()),
            Err(reason) => (None, reason, handle.kept_decline()),
        })
    })?;
    // a panic past the inner guard leaves the handle's state poisoned: the entry is declined by the panic's name, and the host keeps that name
    Ok(answers.into_iter().map(|answer| answer.unwrap_or_else(|reason| (None, reason.clone(), reason))).collect())
}

/// The batch of a frame: `[(bytes | None, decline, kept decline), ...]` in the order of `handles` (TICK_BATCH_THREADS_V1). A handle that
/// appears twice is ticked twice, in order, on one thread. `threads` outside `1..=256` and a pool that does not start are a `ValueError` of the
/// call (nothing was ticked).
#[pyfunction]
#[pyo3(signature = (handles, alpha_text, uv_policy_id, topology_law, decal_offset = "", uv_context = false, threads = 1))]
#[allow(clippy::too_many_arguments, clippy::type_complexity)]
pub fn tick_batch_v1<'py>(
    py: Python<'py>,
    handles: Vec<Bound<'py, TickDomain>>,
    alpha_text: &str,
    uv_policy_id: &str,
    topology_law: &str,
    decal_offset: &str,
    uv_context: bool,
    threads: usize,
) -> PyResult<Vec<(Option<Bound<'py, PyBytes>>, String, String)>> {
    let policy = TickPolicy {
        uv_policy_id: uv_policy_id.to_owned(),
        topology_law: topology_law.to_owned(),
        decal_offset: decal_offset.to_owned(),
        uv_context,
    };
    let refs: Vec<&TickDomain> = handles.iter().map(|handle| handle.get()).collect();
    let answers = py.detach(|| tick_all(&refs, alpha_text, &policy, threads)).map_err(PyValueError::new_err)?;
    Ok(answers.into_iter().map(|(bytes, reason, kept)| (bytes.map(|bytes| PyBytes::new(py, &bytes)), reason, kept)).collect())
}

/// TEST SEAM, batch form of `TickDomain.coverage_v1`: `[(rows | None, decline), ...]` in the order of `entries` (`(handle, width)`), on
/// `threads` as the tick batch runs (TICK_BATCH_THREADS_V1). Keeps nothing on the handles.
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
            run_grouped(threads, &refs, |(handle, _)| *handle as *const TickDomain as usize, |(handle, alpha)| handle.coverage_detached(alpha))
        })
        .map_err(PyValueError::new_err)?;
    Ok(answers
        .into_iter()
        .map(|answer| match answer {
            Ok(rows) => (Some(rows), String::new()),
            Err(reason) => (None, reason),
        })
        .collect())
}

#[cfg(test)]
#[path = "tick_batch_tests.rs"]
mod tests;
