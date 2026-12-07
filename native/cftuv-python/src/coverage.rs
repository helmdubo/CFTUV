//! `coverage._coverage_at` behind the persistent session: partitions converted ONCE and kept by identity, the
//! result built from Rust, the store and the cost answer exchanged with the shim.
//!
//! A `FacePartitionV1` is a frozen record, so `id(partition)` plus a strong reference identifies its content for as
//! long as the entry lives; the session keeps at most [`PARTITION_LIMIT`] partitions (least recently used out). The
//! same holds for the `(universe, delta, price, memory)` records of the store (`id` of the tuple the store hands back). Per call
//! only `alpha`, the partition handle, the cost header (memory sync + budget) and the store cross the boundary.
//!
//! The answer is `(result, status, detail, counts, articles, changed, timings)`: `result` is the `CoverageV1` (or `None`
//! when the arithmetic refused), `status` and `detail` are the outcome codes of `session.rs` (0 ok; the shim raises
//! the exception of a refusal after it applied every effect), `counts` the five sign-counter deltas, `articles` the
//! six budget articles after the call, `changed` the bits of the memory tables the call changed (its memory log was
//! replayed on the host's real tables here, in the one crossing, see `memlog.rs`), `timings` are nanoseconds
//! `(prepare, arguments, compute, result, memory log)` measured here.
//!
//! An outcome of the ORACLE (`refusal::ORACLE_STATUSES`: an exhaustion, a negative radicand, a zero divisor, a failed reconstruction, a face without a
//! line) is applied whole, as the oracle's exception leaves its partial effects (memory log, store record, traces). A refusal of the PORT (5 invalid mirror
//! input, 6 the generic division did not finish, 7 an internal state, anything unknown) is applied NOWHERE: the call answers with zero counts, the articles it
//! was given and no changed tables, writes nothing into the store or the traces, and the session resets its mirror (`lib.rs`), so the host can run the oracle on
//! the very same state. Inside the call that means: compute (native state only), classify, build the result, the store record and the trace tuples (new objects
//! only), and only then commit (the memory log on the real tables, the store record, the traces).

use std::panic::{catch_unwind, AssertUnwindSafe};
use std::sync::Arc;
use std::time::Instant;

use pyo3::exceptions::{PyRuntimeError, PyValueError};
use pyo3::prelude::*;
use pyo3::types::{PyDict, PyList, PyTuple};

use cftuv_canon::{CanonError, Operation, Pairs, UniverseRecord};
use cftuv_core::codec::Reader;
use cftuv_core::coverage::{self, Answer, Area, Clipped, CoverageError, Face, Line, Partition, Vertex};
use cftuv_core::coverage_template::{record_template, TemplateFace, TemplateItem};
use cftuv_core::exact::{ExactCtx, ExactError, UniverseStore};
use cftuv_core::num::IBig;
use cftuv_core::rat::Rat;
use cftuv_core::session::{CostRun, Session};
use cftuv_core::sqrt_sum::SignCounts;

use crate::identity_cache::Tally;
use crate::memlog::{apply_log, insort, Tables};
use crate::pyobj::{self, alloc, fresh_sqrt_sum_to_py, int_from_ibig, int_from_ubig, note_attr_build, refuse, set_slot, sqrt_sum_from_py, sqrt_sum_to_py, Pool, Raw, SlotMode};
use crate::refusal::{is_native_only, Forced};

/// Partitions kept converted per session.
pub const PARTITION_LIMIT: usize = 64;
/// `(universe, delta, price, memory)` store records kept converted per session.
pub const RECORD_LIMIT: usize = 16;
/// `status` of the cost answer for a face without a supporting line (the shim raises `ValueError`).
const STATUS_MISSING_LINE: u64 = 8;

struct Names {
    outcome: Py<pyo3::types::PyString>,
    alpha: Py<pyo3::types::PyString>,
    faces: Py<pyo3::types::PyString>,
    doubled_area: Py<pyo3::types::PyString>,
    polygon_doubled_area: Py<pyo3::types::PyString>,
    detail: Py<pyo3::types::PyString>,
    work_budget: Py<pyo3::types::PyString>,
    owner: Py<pyo3::types::PyString>,
    points: Py<pyo3::types::PyString>,
}

/// What `bind_coverage` hands over: the kernel classes and enum members this module builds and recognises.
struct Classes {
    pool: Pool,
    coverage: Py<PyAny>,
    face_coverage: Py<PyAny>,
    /// Where the three slots of a `FaceCoverageV1` (owner, points, doubled_area) sit (see [`Raw`]).
    face_raw: Option<Raw>,
    outcome_exact: Py<PyAny>,
    outcome_not_exact: Py<PyAny>,
    outcome_negative: Py<PyAny>,
    face_exact: Py<PyAny>,
    /// `cost.StoreKey`: the lookup key of a store, whose hash is taken once (see `prepare_lookup`).
    store_key: Py<PyAny>,
    /// `FactorizationMemoryDeltaV1`: the fourth part of a store record.
    memory_delta: Py<PyAny>,
    /// `bisect.insort`, for the replay of the memory log (see `memlog.rs`).
    insort: Py<PyAny>,
    empty_str: Py<PyAny>,
    names: Names,
}

/// The Python objects of one face that a result reuses.
struct PyFace {
    owner: Py<PyAny>,
    /// The original `points` tuple (what an unclipped face returns, by identity).
    points: Py<PyAny>,
    /// The original point tuples (what a clipped contour keeps, by identity).
    point_items: Vec<Py<PyAny>>,
    /// The `SqrtSumV1` of the unclipped doubled area, built once.
    area: Option<Py<PyAny>>,
}

struct Prepared {
    id: usize,
    stamp: u64,
    /// Keeps `id` valid (the identity of a frozen record is its content).
    _partition: Py<PyAny>,
    core: Arc<Partition>,
    faces: Vec<PyFace>,
    polygon_area: Py<PyAny>,
    /// `("prime-universe", (Fraction(q), ...))`: the store key, equal to the one `prime_universe_remembered` builds.
    key: Py<PyAny>,
    /// The same key as a `cost.StoreKey` (hash cached): what a lookup in a plain `dict` store presents; `None` when there is no key.
    lookup: Option<Py<PyAny>>,
}

struct Remembered {
    id: usize,
    stamp: u64,
    /// Keeps `id` valid.
    _holder: Py<PyAny>,
    record: Arc<UniverseRecord>,
}

/// What one call hands the host besides the memory log, built before anything is written (see `Host::build`).
struct Built<'py> {
    /// The record a store miss writes (`None`: no store, or no record).
    stored: Option<Bound<'py, PyAny>>,
    /// The `(signs, values)` the oracle appends to its `traces`.
    traces: Vec<Bound<'py, PyAny>>,
    result: Option<Bound<'py, PyAny>>,
}

/// `(result, status, detail, counts, articles, changed tables, timings)`.
pub type Answer7<'py> = (Option<Bound<'py, PyAny>>, u8, Option<Bound<'py, PyTuple>>, [u64; 5], [u64; 6], u8, [u64; 5]);

/// The coverage template of the last traced exact call (TEMPLATE_RECORD_NATIVE_V1): its partition (by identity), its `alpha` and the faces, or the name of the reason the recorder left it to the oracle.
struct Recorded {
    partition: Py<PyAny>,
    alpha: Rat,
    faces: Result<Vec<TemplateFace>, &'static str>,
    /// The serial of the call that recorded it ([`Host::coverage_serial`]).
    serial: u64,
}

pub struct Host {
    classes: Option<Classes>,
    prepared: Vec<Prepared>,
    /// The limit and the counters of the converted partitions (CACHE_LIMITS_BY_SCENE_V1, `identity_cache.rs`).
    partitions: Tally,
    records: Vec<Remembered>,
    record_tally: Tally,
    clock: u64,
    recorded: Option<Recorded>,
    /// TEMPLATE_RECORD_NATIVE_V1, schema 2: the number of `coverage_at` calls this host has entered. A reader that took the serial before its own call
    /// accepts only a record of a later call, so a record its call did not make (the oracle ran, the port declined) is never read.
    serial: u64,
}

impl Default for Host {
    fn default() -> Host {
        Host { classes: None, prepared: Vec::new(), partitions: Tally::new(PARTITION_LIMIT), records: Vec::new(), record_tally: Tally::new(RECORD_LIMIT), clock: 0, recorded: None, serial: 0 }
    }
}

fn nanos(since: Instant) -> u64 {
    u64::try_from(since.elapsed().as_nanos()).unwrap_or(u64::MAX)
}

fn panic_text(panic: &Box<dyn std::any::Any + Send>) -> String {
    if let Some(text) = panic.downcast_ref::<&str>() {
        (*text).to_string()
    } else if let Some(text) = panic.downcast_ref::<String>() {
        text.clone()
    } else {
        "non-text panic payload".to_string()
    }
}

impl Host {
    #[allow(clippy::too_many_arguments)]
    pub fn bind(
        &mut self,
        py: Python<'_>,
        sqrt_sum: &Bound<'_, PyAny>,
        fraction: &Bound<'_, PyAny>,
        coverage: &Bound<'_, PyAny>,
        face_coverage: &Bound<'_, PyAny>,
        outcomes: [&Bound<'_, PyAny>; 3],
        face_exact: &Bound<'_, PyAny>,
        store_key: &Bound<'_, PyAny>,
        memory_delta: &Bound<'_, PyAny>,
        mode: SlotMode,
    ) -> PyResult<()> {
        let intern = |text: &str| pyo3::types::PyString::intern(py, text).unbind();
        let face_coverage = face_coverage.clone().unbind();
        let (owner, points, doubled_area) = (intern("owner"), intern("points"), intern("doubled_area"));
        let face_raw = Raw::select(py, mode, "FaceCoverageV1", &face_coverage, &[&owner, &points, &doubled_area])?;
        self.classes = Some(Classes {
            pool: Pool::new(py, fraction, sqrt_sum, mode)?,
            coverage: coverage.clone().unbind(),
            face_coverage,
            face_raw,
            outcome_exact: outcomes[0].clone().unbind(),
            outcome_not_exact: outcomes[1].clone().unbind(),
            outcome_negative: outcomes[2].clone().unbind(),
            face_exact: face_exact.clone().unbind(),
            store_key: store_key.clone().unbind(),
            memory_delta: memory_delta.clone().unbind(),
            insort: insort(py)?,
            empty_str: pyo3::types::PyString::intern(py, "").into_any().unbind(),
            names: Names {
                outcome: intern("outcome"),
                alpha: intern("alpha"),
                faces: intern("faces"),
                doubled_area: intern("doubled_area"),
                polygon_doubled_area: intern("polygon_doubled_area"),
                detail: intern("detail"),
                work_budget: intern("work_budget"),
                owner: intern("owner"),
                points: intern("points"),
            },
        });
        self.prepared.clear();
        self.records.clear();
        Ok(())
    }

    fn classes(&self) -> PyResult<&Classes> {
        self.classes.as_ref().ok_or_else(|| PyRuntimeError::new_err("cftuv_native: the coverage classes were not bound (`bind_coverage`)"))
    }

    /// `(Fraction, SqrtSumV1, FaceCoverageV1)` slots read and written raw; `None` before `bind_coverage`.
    pub fn raw_layouts(&self) -> Option<(bool, bool, bool)> {
        self.classes.as_ref().map(|classes| {
            let (fraction, sqrt_sum) = classes.pool.raw_layouts();
            (fraction, sqrt_sum, classes.face_raw.is_some())
        })
    }

    /// Test-only: the attribute protocol everywhere (and for the partitions converted from now on).
    pub fn disable_raw(&mut self) {
        if let Some(classes) = self.classes.as_mut() {
            classes.pool.disable_raw();
            classes.face_raw = None;
        }
    }

    /// Test-only: `Fraction`/`SqrtSumV1` through the conversions of the boundary and back.
    pub fn round_trip<'py>(&self, py: Python<'py>, value: &Bound<'py, PyAny>, sum: bool) -> PyResult<Bound<'py, PyAny>> {
        let pool = &self.classes()?.pool;
        if sum {
            sqrt_sum_to_py(py, pool, &sqrt_sum_from_py(pool, value)?)
        } else {
            pyobj::fraction_from_rat(py, pool, &pyobj::rat_from_number(pool, value)?)
        }
    }

    /// The number of `coverage_at` calls this host has entered (TEMPLATE_RECORD_NATIVE_V1, schema 2).
    pub fn coverage_serial(&self) -> u64 {
        self.serial
    }

    pub fn cache_sizes(&self) -> (usize, usize) {
        (self.prepared.len(), self.records.len())
    }

    /// `(hits, conversions, evictions, kept, limit)` of the converted partitions and of the store records.
    pub fn identity_stats(&self) -> [(u64, u64, u64, usize, usize); 2] {
        [self.partitions.view(self.prepared.len()), self.record_tally.view(self.records.len())]
    }

    pub fn forget(&mut self) {
        self.prepared.clear();
        self.records.clear();
    }

    /// EVENT_TABLE_NATIVE_V1: the native faces of an EXACT `FacePartitionV1`, the one `coverage_at` keeps converted by identity (converted
    /// here only when the session has not seen the object).
    pub(crate) fn partition_core(&mut self, py: Python<'_>, partition: &Bound<'_, PyAny>) -> PyResult<Arc<Partition>> {
        let (index, _converted) = self.prepare(py, partition, None)?;
        Ok(Arc::clone(&self.prepared[index].core))
    }

    /// The conversions of the bound classes.
    pub(crate) fn pool(&self) -> PyResult<&Pool> {
        Ok(&self.classes()?.pool)
    }

    // ---- the two refusals --------------------------------------------------------------------------------------

    /// `CoverageV1(PARTITION_IS_NOT_EXACT / ALPHA_IS_NEGATIVE, alpha, (), zero, polygon_doubled_area, detail)`.
    pub fn refused<'py>(&self, py: Python<'py>, partition: &Bound<'py, PyAny>, alpha: &Bound<'py, PyAny>, negative: bool) -> PyResult<Bound<'py, PyAny>> {
        let classes = self.classes()?;
        let (outcome, detail) = if negative {
            (&classes.outcome_negative, alpha.str()?.into_any())
        } else {
            (&classes.outcome_not_exact, partition.getattr("outcome")?.getattr("value")?)
        };
        let area = partition.getattr("polygon_doubled_area")?;
        let result = alloc(py, &classes.coverage)?;
        let names = &classes.names;
        set_slot(&result, &names.outcome, outcome.bind(py))?;
        set_slot(&result, &names.alpha, alpha)?;
        set_slot(&result, &names.faces, PyTuple::empty(py).as_any())?;
        set_slot(&result, &names.doubled_area, classes.pool.zero_sum.bind(py))?;
        set_slot(&result, &names.polygon_doubled_area, &area)?;
        set_slot(&result, &names.detail, &detail)?;
        set_slot(&result, &names.work_budget, py.None().bind(py))?;
        Ok(result)
    }

    // ---- partitions --------------------------------------------------------------------------------------------

    /// Index of the prepared partition (converting it first when the session has not seen this object) and whether
    /// this call converted it.
    fn prepare(&mut self, py: Python<'_>, partition: &Bound<'_, PyAny>, resident: Option<&Arc<Partition>>) -> PyResult<(usize, bool)> {
        let id = partition.as_ptr() as usize;
        self.clock += 1;
        if let Some(index) = self.prepared.iter().position(|entry| entry.id == id) {
            self.prepared[index].stamp = self.clock;
            self.partitions.hits += 1;
            return Ok((index, false));
        }
        let entry = convert_partition(py, self.classes()?, partition, id, self.clock, resident)?;
        self.partitions.converted += 1;
        self.partitions.make_room(&mut self.prepared, 1, |entry| entry.stamp);
        self.prepared.push(entry);
        Ok((self.prepared.len() - 1, true))
    }

    pub fn bind_partitions(&mut self, py: Python<'_>, owner: &crate::domain_preparation::OwnedDomain, operands: Vec<Py<PyAny>>, snapshot: &[u8], request: &[u8]) -> PyResult<crate::domain_preparation::CoverageBindings> {
        let mut native = Vec::with_capacity(operands.len());
        for operand in &operands {
            let resident = owner.faces.find(operand.bind(py));
            let (index, _) = self.prepare(py, operand.bind(py), resident.as_ref())?;
            native.push(self.prepared[index].core.clone());
        }
        crate::domain_preparation::CoverageBindings::new(owner, native, operands, snapshot, request)
    }

    // ---- store records -----------------------------------------------------------------------------------------

    /// The record a store holds under the key, converted once (by the identity of its tuple); `None` for a tuple that is not a 4-tuple: the
    /// oracle's `len(found) != 4` is a miss, and the miss replaces it.
    fn remembered(&mut self, found: &Bound<'_, PyAny>) -> PyResult<Option<Arc<UniverseRecord>>> {
        let id = found.as_ptr() as usize;
        self.clock += 1;
        if let Some(entry) = self.records.iter_mut().find(|entry| entry.id == id) {
            entry.stamp = self.clock;
            self.record_tally.hits += 1;
            return Ok(Some(entry.record.clone()));
        }
        let Some(record) = record_from_py(found)? else {
            return Ok(None);
        };
        self.record_tally.converted += 1;
        let record = Arc::new(record);
        self.remember(found, record.clone());
        Ok(Some(record))
    }

    fn remember(&mut self, holder: &Bound<'_, PyAny>, record: Arc<UniverseRecord>) {
        self.record_tally.make_room(&mut self.records, 1, |entry| entry.stamp);
        self.records.push(Remembered { id: holder.as_ptr() as usize, stamp: self.clock, _holder: holder.clone().unbind(), record });
    }

    // ---- the call ----------------------------------------------------------------------------------------------

    /// One `_coverage_at` on an exact partition and a non-negative `alpha`: see the module note. `sync` is the memory
    /// sync in the wire format (`None`: unchanged), `budget` the cap and the six articles (`None`: no budget).
    #[allow(clippy::too_many_arguments)]
    pub fn coverage_at<'py>(
        &mut self,
        py: Python<'py>,
        session: &mut Session,
        partition: &Bound<'py, PyAny>,
        alpha: &Bound<'py, PyAny>,
        sync: Option<&[u8]>,
        budget: Option<(Option<u64>, [u64; 6])>,
        store: Option<&Bound<'py, PyAny>>,
        work_budget: &Bound<'py, PyAny>,
        tables: &Tables<'py>,
        traces: Option<&Bound<'py, PyList>>,
        forced: Option<Forced>,
        bindings: Option<&crate::domain_preparation::CoverageBindings>,
    ) -> PyResult<Answer7<'py>> {
        if forced == Some(Forced::Unsupported) {
            return Err(PyValueError::new_err("the forced refusal `unsupported` is a clip's (status 12): a coverage has no such refusal"));
        }
        self.recorded = None;
        self.serial += 1;
        let started = Instant::now();
        let resident = bindings.map(|binding| binding.partition(partition)).transpose()?.flatten();
        let used_binding = bindings.filter(|_| resident.is_some());
        let (index, converted) = self.prepare(py, partition, resident.as_ref())?;
        let prepare_ns = if converted { nanos(started) } else { 0 };
        let began = Instant::now();
        let alpha_rat = pyobj::rat_from_number(&self.classes()?.pool, alpha)?;
        let (core, key, lookup) = (resident.unwrap_or_else(|| self.prepared[index].core.clone()), self.prepared[index].key.clone_ref(py), self.prepared[index].lookup.as_ref().map(|lookup| lookup.clone_ref(py)));
        // The store: absent, a miss (nothing under the key) or a hit (the record, converted once).
        let mut hit: Option<Arc<UniverseRecord>> = None;
        let mut miss = false;
        if let Some(store) = store {
            let found = match store.cast_exact::<PyDict>() {
                Ok(dict) => dict.get_item(lookup.as_ref().unwrap_or(&key).bind(py))?,
                Err(_) => {
                    let found = store.call_method1("get", (key.bind(py),))?;
                    if found.is_none() { None } else { Some(found) }
                }
            };
            if let Some(found) = found.filter(|found| !found.is_none()) {
                hit = self.remembered(&found)?;
            }
            miss = hit.is_none();
        }
        let sync_value = match sync {
            Some(bytes) => Some(Reader::new(bytes, true).get_value().map_err(|error| PyValueError::new_err(format!("the memory sync is not in the wire format: {error}")))?),
            None => None,
        };
        let budgeted = budget.is_some();
        let traced = traces.is_some();
        let has_store = store.is_some();
        let (cap, articles) = match budget {
            Some((cap, articles)) => (cap, Some(articles)),
            None => (None, None),
        };
        // what a refusal of the port answers for the articles: the ones it was given (nothing was spent as far as the host is concerned)
        let given = articles.unwrap_or([0; 6]);
        let mut run = CostRun::begin_parts(session, sync_value.as_ref(), cap, articles).map_err(|error| PyValueError::new_err(error.to_string()))?;
        let arguments_ns = nanos(began);

        let computing = Instant::now();
        let outcome = py.detach(|| {
            catch_unwind(AssertUnwindSafe(|| {
                let mut counts = SignCounts::default();
                let mut run_result = {
                    let mut ctx = ExactCtx { memory: &mut session.memory, budget: run.budget_mut(), counts: &mut counts, products: &mut session.products };
                    let universe = match (&hit, miss) {
                        (Some(record), _) => UniverseStore::Hit(record),
                        (None, true) => UniverseStore::Miss,
                        (None, false) => UniverseStore::Absent,
                    };
                    if let Some(binding) = used_binding { binding.used(); }
                    coverage::coverage_at(&mut ctx, &core, &alpha_rat, universe, budgeted, traced)
                };
                if let Some(knob) = forced {
                    // the test knob: the computation DID run (the call has effects to drop), then the port refuses
                    assert!(!knob.panics(), "forced by the test knob");
                    if let Some(error) = knob.exact_error() {
                        run_result.outcome = Err(CoverageError::Exact(error));
                    }
                }
                let articles = run.budget_mut().articles();
                // the recording pass (a traced exact call): the template of the same call, or the name of the reason the oracle records it
                let template = (traced && forced.is_none() && matches!(run_result.outcome, Ok(Answer::Exact { .. }))).then(|| {
                    affordable(&run_result, hit.as_deref(), has_store, budgeted.then_some((cap, &articles)))?;
                    let recorded = catch_unwind(AssertUnwindSafe(|| match &run_result.outcome {
                        Ok(answer) => record_template(&session.memory, &mut session.products, &core, &alpha_rat, &run_result.universe, answer, &run_result.traces),
                        Err(_) => Err("COVERAGE_REFUSED"),
                    }));
                    recorded.unwrap_or(Err("NATIVE_PANIC"))
                });
                (run_result, counts, articles, session.memory.take_log(), template)
            }))
        });
        let compute_ns = nanos(computing);
        let (run_result, counts, articles, log, template) = match outcome {
            Ok(done) => done,
            Err(panic) => return Err(PyRuntimeError::new_err(format!("Session.coverage_at: native panic: {}", panic_text(&panic)))),
        };

        // Classify first: a refusal of the port is applied nowhere (module note), so nothing below it may have run.
        let (status, detail) = self.status_of(py, &run_result.outcome)?;
        if is_native_only(status) {
            return Ok((None, status, detail, [0; 5], given, 0, [prepare_ns, arguments_ns, compute_ns, 0, 0]));
        }

        // Build everything the host receives (the result, the store record, the trace tuples): new objects only, no host object is written yet.
        let building = Instant::now();
        let built = self.build(py, &run_result, index, store.is_some(), traces.is_some(), alpha, work_budget)?;
        let building_ns = nanos(building);

        // Commit: the memory log on the real tables, then the store record, then the traces (what the oracle leaves behind, also when it raised afterwards).
        let applying = Instant::now();
        let changed = {
            let classes = self.classes()?;
            apply_log(py, &classes.pool, &classes.insort, tables, log)?
        };
        let log_ns = nanos(applying);
        let committing = Instant::now();
        if let (Some(stored), Some(store), Some(record)) = (&built.stored, store, &run_result.record) {
            store.set_item(key.bind(py), stored)?;
            self.remember(stored, Arc::new(record.clone()));
        }
        if let Some(list) = traces {
            for trace in &built.traces {
                list.append(trace)?;
            }
        }
        let result_ns = building_ns + nanos(committing);
        if let (0, Some(faces)) = (status, template) {
            self.recorded = Some(Recorded { partition: partition.clone().unbind(), alpha: alpha_rat, faces, serial: self.serial });
        }
        Ok((built.result, status, detail, counts.as_array(), articles, changed, [prepare_ns, arguments_ns, compute_ns, result_ns, log_ns]))
    }

    /// The outcome code and detail of a run (`cost.OpResult`): 0 ok, 1 exhaustion `(operation index, radicand)`, 2 negative
    /// radicand `(numerator, denominator)`, 3 zero divisor, 4 failed reconstruction `(radicand,)`, 5 invalid input `(text,)`, 6 diverged, 7 internal `(text,)`,
    /// 8 a face without a line `(face,)`.
    fn status_of<'py>(&self, py: Python<'py>, outcome: &Result<Answer, CoverageError>) -> PyResult<(u8, Option<Bound<'py, PyTuple>>)> {
        let pool = &self.classes()?.pool;
        Ok(match outcome {
            Ok(_) => (0, None),
            Err(CoverageError::MissingLine { face }) => (STATUS_MISSING_LINE as u8, Some(PyTuple::new(py, [int_from_ibig(py, pool, &IBig::from(*face as u64))?])?)),
            Err(CoverageError::Exact(error)) => exact_status(py, pool, error)?,
        })
    }

    /// What the host receives besides the memory log, as NEW objects (nothing is written into a host object here): the miss record the oracle stores before the
    /// faces are touched (`has_store`), the `(signs, values)` tuples of the oracle's `traces.append` (`has_traces`: one per face whose clipping completed, whatever happened
    /// after) and the result (`None` when the arithmetic refused).
    #[allow(clippy::too_many_arguments)]
    fn build<'py>(
        &mut self,
        py: Python<'py>,
        run: &coverage::Run,
        index: usize,
        has_store: bool,
        has_traces: bool,
        alpha: &Bound<'py, PyAny>,
        work_budget: &Bound<'py, PyAny>,
    ) -> PyResult<Built<'py>> {
        let stored = match (&run.record, has_store) {
            (Some(record), true) => Some(record_to_py(py, self.classes()?, record)?),
            _ => None,
        };
        let mut recorded = Vec::new();
        if has_traces {
            let pool = &self.classes()?.pool;
            for trace in &run.traces {
                let signs = PyList::new(py, trace.signs.iter().map(|sign| i64::from(*sign)))?;
                let values: Vec<Bound<'py, PyAny>> = trace.values.iter().map(|value| sqrt_sum_to_py(py, pool, value)).collect::<PyResult<_>>()?;
                recorded.push(PyTuple::new(py, [signs.into_any(), PyList::new(py, values)?.into_any()])?.into_any());
            }
        }
        let result = self.result_of(py, run, index, alpha, work_budget)?;
        Ok(Built { stored, traces: recorded, result })
    }

    /// The `CoverageV1` of an exact answer (`None` for a refusal of the arithmetic).
    fn result_of<'py>(&mut self, py: Python<'py>, run: &coverage::Run, index: usize, alpha: &Bound<'py, PyAny>, work_budget: &Bound<'py, PyAny>) -> PyResult<Option<Bound<'py, PyAny>>> {
        let Ok(Answer::Exact { faces, total }) = &run.outcome else {
            return Ok(None);
        };
        let classes = self.classes.as_ref().ok_or_else(|| refuse("the coverage classes were not bound"))?;
        let prepared = &mut self.prepared[index];
        let pool = &classes.pool;
        let names = &classes.names;
        let mut covered = Vec::with_capacity(faces.len());
        for (position, out) in faces.iter().enumerate() {
            let face = &mut prepared.faces[position];
            let points = match &out.clipped {
                Clipped::Unchanged => face.points.bind(py).clone(),
                Clipped::Empty => PyTuple::empty(py).into_any(),
                Clipped::Polygon(vertices) => {
                    let mut items = Vec::with_capacity(vertices.len());
                    for vertex in vertices {
                        items.push(match vertex {
                            Vertex::Kept(original) => face.point_items[*original].bind(py).clone(),
                            Vertex::Cut(point) => PyTuple::new(py, [sqrt_sum_to_py(py, pool, &point.0)?, sqrt_sum_to_py(py, pool, &point.1)?])?.into_any(),
                        });
                    }
                    PyTuple::new(py, items)?.into_any()
                }
            };
            let doubled = match &out.area {
                Area::Original => {
                    if face.area.is_none() {
                        let original = prepared.core.faces()[position].cached_area().ok_or_else(|| refuse("the unclipped area was not computed"))?;
                        face.area = Some(sqrt_sum_to_py(py, pool, original)?.unbind());
                    }
                    face.area.as_ref().map(|area| area.bind(py).clone()).ok_or_else(|| refuse("the unclipped area is missing"))?
                }
                Area::Fresh(value) => sqrt_sum_to_py(py, pool, value)?,
            };
            let item = match &classes.face_raw {
                Some(raw) => raw.build(py, &classes.face_coverage, [face.owner.bind(py).clone(), points, doubled])?,
                None => {
                    note_attr_build();
                    let item = alloc(py, &classes.face_coverage)?;
                    set_slot(&item, &names.owner, face.owner.bind(py))?;
                    set_slot(&item, &names.points, &points)?;
                    set_slot(&item, &names.doubled_area, &doubled)?;
                    item
                }
            };
            covered.push(item);
        }
        let result = alloc(py, &classes.coverage)?;
        set_slot(&result, &names.outcome, classes.outcome_exact.bind(py))?;
        set_slot(&result, &names.alpha, alpha)?;
        set_slot(&result, &names.faces, PyTuple::new(py, covered)?.as_any())?;
        set_slot(&result, &names.doubled_area, &sqrt_sum_to_py(py, pool, total)?)?;
        set_slot(&result, &names.polygon_doubled_area, prepared.polygon_area.bind(py))?;
        set_slot(&result, &names.detail, classes.empty_str.bind(py))?;
        set_slot(&result, &names.work_budget, work_budget)?;
        Ok(Some(result))
    }
}

/// Whether the universe of the oracle's `build_template` of this call costs nothing the recorder does not know (TEMPLATE_RECORD_NATIVE_V1): its
/// `prime_universe_remembered` finds the store record of this call and replays it into its fork of the budget within the cap (`spent + sum(price) <= cap`).
/// Without a store it would build the universe; a record without a price is a miss for a budget (the oracle would rebuild the universe and rewrite the
/// store); a price over the cap is the same miss. Each is named, and the oracle records that template itself.
fn affordable(run: &coverage::Run, hit: Option<&UniverseRecord>, has_store: bool, budget: Option<(Option<u64>, &[u64; 6])>) -> Result<(), &'static str> {
    if !has_store {
        return Err("NO_STORE");
    }
    let Some((cap, articles)) = budget else {
        return Ok(());
    };
    // a miss (or a hit whose replay did not fit) wrote this call's own record: that is what the template finds
    let Some(price) = run.record.as_ref().or(hit).and_then(|record| record.price) else {
        return Err("UNPRICED_RECORD");
    };
    let fits = cap.is_none_or(|cap| articles.iter().chain(price.iter()).map(|value| u128::from(*value)).sum::<u128>() <= u128::from(cap));
    if fits { Ok(()) } else { Err("PRICE_OVER_CAP") }
}

/// One face of a recorded template as the shim reads it: `(0,)` behind, `(1,)` ahead, `(2, items)` cut, an item the index of an original point or
/// `(base_x, base_y, slope_x, slope_y, limits)` with `limits` `(low, high)` or `()`.
fn template_face_to_py<'py>(py: Python<'py>, pool: &Pool, face: &TemplateFace) -> PyResult<Bound<'py, PyAny>> {
    Ok(match face {
        TemplateFace::Behind => PyTuple::new(py, [0u8])?.into_any(),
        TemplateFace::Ahead => PyTuple::new(py, [1u8])?.into_any(),
        TemplateFace::Cut(items) => {
            let mut out = Vec::with_capacity(items.len());
            for item in items {
                out.push(match item {
                    TemplateItem::Kept(index) => index.into_pyobject(py)?.into_any(),
                    TemplateItem::Cut(cut) => {
                        let limits = match cut.limits {
                            Some((low, high)) => PyTuple::new(py, [low, high])?,
                            None => PyTuple::empty(py),
                        };
                        // a fresh object per part, zeros included, as the oracle's arithmetic builds them: the reach of a cut point is found by `id(slope_x)`
                        let parts = [
                            fresh_sqrt_sum_to_py(py, pool, &cut.base.0)?,
                            fresh_sqrt_sum_to_py(py, pool, &cut.base.1)?,
                            fresh_sqrt_sum_to_py(py, pool, &cut.slope.0)?,
                            fresh_sqrt_sum_to_py(py, pool, &cut.slope.1)?,
                            limits.into_any(),
                        ];
                        PyTuple::new(py, parts)?.into_any()
                    }
                });
            }
            PyTuple::new(py, [2u8.into_pyobject(py)?.into_any(), PyTuple::new(py, out)?.into_any()])?.into_any()
        }
    })
}

impl Host {
    /// The template the last call recorded for `partition` at `alpha` (TEMPLATE_RECORD_NATIVE_V1): the faces ([`template_face_to_py`]), the name of the reason
    /// (a `str`) when the recorder left it to the oracle, `None` when the last call was another one or recorded nothing. The record is read once: a later call
    /// (which may have run on the oracle) never finds the template of an earlier one.
    /// `after` (schema 2): the [`Host::coverage_serial`] the reader took before its own call; a record of that call or an earlier one is no record of its call.
    pub fn recorded_template<'py>(
        &mut self,
        py: Python<'py>,
        partition: &Bound<'py, PyAny>,
        alpha: &Bound<'py, PyAny>,
        after: Option<u64>,
    ) -> PyResult<Option<Bound<'py, PyAny>>> {
        let Some(recorded) = self.recorded.take() else {
            return Ok(None);
        };
        if after.is_some_and(|after| recorded.serial <= after) {
            return Ok(None);
        }
        let pool = &self.classes()?.pool;
        if !recorded.partition.bind(py).is(partition) || pyobj::rat_from_number(pool, alpha)? != recorded.alpha {
            return Ok(None);
        }
        let faces = match &recorded.faces {
            Err(reason) => return Ok(Some(pyo3::types::PyString::new(py, reason).into_any())),
            Ok(faces) => faces,
        };
        let out: Vec<Bound<'py, PyAny>> = faces.iter().map(|face| template_face_to_py(py, pool, face)).collect::<PyResult<_>>()?;
        Ok(Some(PyTuple::new(py, out)?.into_any()))
    }
}
/// The outcome code and detail of an exact-layer refusal (the codes of `cost.OpResult`): 1 exhaustion `(operation index,
/// radicand)`, 2 negative radicand `(numerator, denominator)`, 3 zero divisor, 4 failed reconstruction `(radicand,)`, 5 invalid
/// input `(text,)`, 6 diverged, 7 internal `(text,)`. Shared by the whole operations that spend a budget.
pub(crate) fn exact_status<'py>(py: Python<'py>, pool: &Pool, error: &ExactError) -> PyResult<(u8, Option<Bound<'py, PyTuple>>)> {
    let pair = |first: Bound<'py, PyAny>, second: Bound<'py, PyAny>| PyTuple::new(py, [first, second]).map(Some);
    Ok(match error {
        ExactError::Canon(CanonError::Exhausted(exhausted)) => {
            let operation = Operation::ALL.iter().position(|operation| *operation == exhausted.operation).unwrap_or(0);
            (1, pair(int_from_ibig(py, pool, &IBig::from(operation as u64))?, int_from_ubig(py, pool, &exhausted.radicand)?)?)
        }
        ExactError::Canon(CanonError::NegativeRadicand { numerator, denominator }) => (2, pair(int_from_ibig(py, pool, numerator)?, int_from_ubig(py, pool, denominator)?)?),
        ExactError::ZeroDivisor => (3, None),
        ExactError::Canon(CanonError::ReconstructionFailed { radicand }) => (4, Some(PyTuple::new(py, [int_from_ubig(py, pool, radicand)?])?)),
        ExactError::Canon(CanonError::InvalidInput(text)) => (5, Some(PyTuple::new(py, [pyo3::types::PyString::new(py, text)])?)),
        ExactError::Diverged => (6, None),
        ExactError::Internal(text) => (7, Some(PyTuple::new(py, [pyo3::types::PyString::new(py, text)])?)),
    })
}

// --------------------------------------------------------------------------
// converting a partition once
// --------------------------------------------------------------------------

fn convert_partition(py: Python<'_>, classes: &Classes, partition: &Bound<'_, PyAny>, id: usize, stamp: u64, resident: Option<&Arc<Partition>>) -> PyResult<Prepared> {
    let pool = &classes.pool;
    let outcome = partition.getattr(pyo3::intern!(py, "outcome"))?;
    if !outcome.is(classes.face_exact.bind(py)) {
        return Err(refuse("a partition whose outcome is not EXACT has no faces to prepare"));
    }
    let faces = partition.getattr(pyo3::intern!(py, "faces"))?;
    let faces = faces.cast::<PyTuple>()?;
    let mut native = Vec::with_capacity(faces.len());
    let mut objects = Vec::with_capacity(faces.len());
    for face in faces.iter() {
        let owner = face.getattr(pyo3::intern!(py, "owner"))?;
        let points = face.getattr(pyo3::intern!(py, "points"))?;
        let tuple = points.cast::<PyTuple>()?;
        let items = tuple.iter().map(Bound::unbind).collect();
        if resident.is_none() {
            let mut contour = Vec::with_capacity(tuple.len());
            for point in tuple.iter() {
                let pair = point.cast::<PyTuple>().map_err(|_| refuse("a face point must be a tuple of two SqrtSumV1"))?;
                if pair.len() != 2 { return Err(refuse("a face point must be a tuple of two SqrtSumV1")); }
                contour.push((sqrt_sum_from_py(pool, &pair.get_item(0)?)?, sqrt_sum_from_py(pool, &pair.get_item(1)?)?));
            }
            let line = face.getattr(pyo3::intern!(py, "line"))?;
            let line = if line.is_none() { None } else {
                let part = |name: &Bound<'_, pyo3::types::PyString>| -> PyResult<Rat> { pool_rat(pool, &line.getattr(name)?) };
                Some(Line { a: part(pyo3::intern!(py, "a"))?, b: part(pyo3::intern!(py, "b"))?,
                    c: part(pyo3::intern!(py, "c"))?, q: part(pyo3::intern!(py, "q"))? })
            };
            native.push(Face::new(contour, line));
        }
        objects.push(PyFace { owner: owner.unbind(), points: points.unbind(), point_items: items, area: None });
    }
    let core = resident.cloned().unwrap_or_else(|| Arc::new(Partition::new(true, native)));
    let key = if core.faces().iter().all(|face| face.line().is_some()) {
        let mut q_values = Vec::with_capacity(core.faces().len());
        for face in core.faces() {
            if let Some(line) = face.line() {
                q_values.push(pyobj::fraction_from_rat(py, pool, &line.q)?);
            }
        }
        PyTuple::new(py, [pyo3::types::PyString::intern(py, "prime-universe").into_any(), PyTuple::new(py, q_values)?.into_any()])?.into_any().unbind()
    } else {
        py.None()
    };
    let lookup = prepare_lookup(py, classes, &key)?;
    Ok(Prepared {
        id,
        stamp,
        _partition: partition.clone().unbind(),
        core,
        faces: objects,
        polygon_area: partition.getattr(pyo3::intern!(py, "polygon_doubled_area"))?.unbind(),
        key,
        lookup,
    })
}

/// The `cost.StoreKey` of a store key: `hash(key)` of a tuple of `Fraction`s is Python code per fraction (a lookup of 54 of them cost 80 us on 3.11), so it is
/// taken once here and the lookup presents a key that answers `hash` from memory and `==` by identity with `key` first (the shim's class does both, and falls back to
/// the tuple comparison, so a store holding an equal key made by anyone else is found exactly as before). The key itself is what a miss writes.
fn prepare_lookup(py: Python<'_>, classes: &Classes, key: &Py<PyAny>) -> PyResult<Option<Py<PyAny>>> {
    let plain = key.bind(py);
    if plain.is_none() {
        return Ok(None);
    }
    let hash = plain.hash()?;
    let parts = PyTuple::new(py, [plain.get_item(0)?, plain.get_item(1)?, hash.into_pyobject(py)?.into_any(), plain.clone(), pyo3::types::PyList::empty(py).into_any()])?;
    Ok(Some(classes.store_key.bind(py).call1((parts,))?.unbind()))
}

fn pool_rat(pool: &Pool, value: &Bound<'_, PyAny>) -> PyResult<Rat> {
    pyobj::rat_from_number(pool, value)
}

// --------------------------------------------------------------------------
// store records
// --------------------------------------------------------------------------

/// The ints of a tuple of `(prime, power)` pairs of one factorization.
fn pairs_from_py(found: &Bound<'_, PyAny>, bad: &dyn Fn() -> PyErr) -> PyResult<Pairs> {
    let mut pairs = Pairs::new();
    for pair in found.try_iter()? {
        let pair = pair?;
        let pair = pair.cast::<PyTuple>().map_err(|_| bad())?;
        if pair.len() != 2 {
            return Err(bad());
        }
        let power = pyobj::ibig_from_int(&pair.get_item(1)?)?;
        pairs.push((pyobj::ubig_from_int(&pair.get_item(0)?)?, u64::try_from(&power).map_err(|_| bad())?));
    }
    Ok(pairs)
}

/// The entries `(key, value)` of one table of the memory delta, `value` read by `read`.
fn entries_from_py<V>(found: &Bound<'_, PyAny>, bad: &dyn Fn() -> PyErr, read: impl Fn(&Bound<'_, PyAny>) -> PyResult<V>) -> PyResult<Vec<(cftuv_core::num::UBig, V)>> {
    let mut entries = Vec::new();
    for entry in found.try_iter()? {
        let entry = entry?;
        let entry = entry.cast::<PyTuple>().map_err(|_| bad())?;
        if entry.len() != 2 {
            return Err(bad());
        }
        entries.push((pyobj::ubig_from_int(&entry.get_item(0)?)?, read(&entry.get_item(1)?)?));
    }
    Ok(entries)
}

fn ubigs_from_py(found: &Bound<'_, PyAny>) -> PyResult<Vec<cftuv_core::num::UBig>> {
    found.try_iter()?.map(|item| pyobj::ubig_from_int(&item?)).collect()
}

/// `(universe, delta, price, memory)` of the store: `universe` a tuple of ints, `delta` a tuple of `(number, ((prime, power), ...))`, `price` `None`
/// or the six articles, `memory` a `FactorizationMemoryDeltaV1`. A tuple of another length is no record of this kind (`None`: the oracle's
/// `len(found) != 4` is a miss); a value that is no tuple, or a part of the wrong shape, is a named refusal.
fn record_from_py(found: &Bound<'_, PyAny>) -> PyResult<Option<UniverseRecord>> {
    let bad = || refuse("a store record must be (universe, delta, price, memory) of ints, (prime, power) pairs and a FactorizationMemoryDeltaV1");
    let found = found.cast::<PyTuple>().map_err(|_| bad())?;
    if found.len() != 4 {
        return Ok(None);
    }
    let universe = ubigs_from_py(&found.get_item(0)?)?;
    let mut delta = Vec::new();
    for (number, pairs) in entries_from_py(&found.get_item(1)?, &bad, |pairs| pairs_from_py(pairs, &bad))? {
        delta.push((number, pairs));
    }
    let price = found.get_item(2)?;
    let price = if price.is_none() {
        None
    } else {
        let articles: Vec<u64> = price
            .try_iter()?
            .map(|article| u64::try_from(&pyobj::ibig_from_int(&article?)?).map_err(|_| bad()))
            .collect::<PyResult<_>>()?;
        Some(<[u64; 6]>::try_from(articles).map_err(|_| bad())?)
    };
    let memory = found.get_item(3)?;
    let memory = cftuv_canon::MemoryDelta {
        factorizations: entries_from_py(&memory.getattr("factorizations")?, &bad, |pairs| pairs_from_py(pairs, &bad))?,
        squarefree: entries_from_py(&memory.getattr("squarefree")?, &bad, |split| {
            let split = split.cast::<PyTuple>().map_err(|_| bad())?;
            if split.len() != 2 {
                return Err(bad());
            }
            Ok((pyobj::ubig_from_int(&split.get_item(0)?)?, pyobj::ubig_from_int(&split.get_item(1)?)?))
        })?,
        supports: entries_from_py(&memory.getattr("supports")?, &bad, ubigs_from_py)?,
        primes: ubigs_from_py(&memory.getattr("primes")?)?,
    };
    Ok(Some(UniverseRecord { universe, delta, price, memory }))
}

fn pairs_to_py<'py>(py: Python<'py>, pool: &Pool, pairs: &Pairs) -> PyResult<Bound<'py, PyTuple>> {
    let mut items = Vec::with_capacity(pairs.len());
    for (prime, power) in pairs {
        items.push(PyTuple::new(py, [int_from_ubig(py, pool, prime)?, int_from_ibig(py, pool, &IBig::from(*power))?])?);
    }
    PyTuple::new(py, items)
}

fn ubigs_to_py<'py>(py: Python<'py>, pool: &Pool, values: &[cftuv_core::num::UBig]) -> PyResult<Bound<'py, PyTuple>> {
    let items: Vec<Bound<'py, PyAny>> = values.iter().map(|value| int_from_ubig(py, pool, value)).collect::<PyResult<_>>()?;
    PyTuple::new(py, items)
}

/// The record a miss writes: the same tuples of ints (and the `FactorizationMemoryDeltaV1`) the oracle stores.
fn record_to_py<'py>(py: Python<'py>, classes: &Classes, record: &UniverseRecord) -> PyResult<Bound<'py, PyAny>> {
    let pool = &classes.pool;
    let mut delta = Vec::with_capacity(record.delta.len());
    for (number, pairs) in &record.delta {
        delta.push(PyTuple::new(py, [int_from_ubig(py, pool, number)?, pairs_to_py(py, pool, pairs)?.into_any()])?);
    }
    let price = match &record.price {
        None => py.None().into_bound(py),
        Some(price) => {
            let articles: Vec<Bound<'py, PyAny>> = price.iter().map(|article| int_from_ibig(py, pool, &IBig::from(*article))).collect::<PyResult<_>>()?;
            PyTuple::new(py, articles)?.into_any()
        }
    };
    let memory = &record.memory;
    let mut factorizations = Vec::with_capacity(memory.factorizations.len());
    for (key, pairs) in &memory.factorizations {
        factorizations.push(PyTuple::new(py, [int_from_ubig(py, pool, key)?, pairs_to_py(py, pool, pairs)?.into_any()])?);
    }
    let mut squarefree = Vec::with_capacity(memory.squarefree.len());
    for (key, (outside, inside)) in &memory.squarefree {
        let split = PyTuple::new(py, [int_from_ubig(py, pool, outside)?, int_from_ubig(py, pool, inside)?])?;
        squarefree.push(PyTuple::new(py, [int_from_ubig(py, pool, key)?, split.into_any()])?);
    }
    let mut supports = Vec::with_capacity(memory.supports.len());
    for (key, support) in &memory.supports {
        supports.push(PyTuple::new(py, [int_from_ubig(py, pool, key)?, ubigs_to_py(py, pool, support)?.into_any()])?);
    }
    let memory = classes.memory_delta.bind(py).call1((
        PyTuple::new(py, factorizations)?,
        PyTuple::new(py, squarefree)?,
        PyTuple::new(py, supports)?,
        ubigs_to_py(py, pool, &memory.primes)?,
    ))?;
    Ok(PyTuple::new(py, [ubigs_to_py(py, pool, &record.universe)?.into_any(), PyTuple::new(py, delta)?.into_any(), price, memory])?.into_any())
}
