//! Thin PyO3 layer: whole-operation entry points over byte buffers. No arithmetic here.
//!
//! Every entry point is panic-proof: a panic in the core is caught and raised as `RuntimeError` naming the
//! entry point, so it never unwinds across the boundary. A request the core refuses (a buffer it cannot
//! decode, an unknown opcode) is a `ValueError` with the core's own message.

mod angular;
mod bevel;
mod hotspot;
mod cold_reply;
mod commit_store;
mod engine_session;
mod batch_checks;
mod batch_handle;
mod certificate;
mod chain_station;
mod clip;
mod clip_seams;
mod coverage;
mod covered_regions;
mod density;
mod domain_preparation;
mod region_bridge;
mod region_faces;
mod saved_skeleton;
mod effective_alpha;
mod event_table;
mod embedding;
mod identity_cache;
mod frame;
mod content_key;
mod contour;
mod graph_facts;
mod graph_pack;
mod assemble_hot;
mod canonical_json;
mod materialize_hot;
mod materialize_w1;
mod memlog;
mod memo_key;
mod mesh_assembly;
mod frame_mesh;
mod prepared_wire;
mod tick_admit;
mod pyobj;
mod radical_v2;
mod refusal;
mod side_cut;
mod station_flows;
mod skeleton;
mod skeleton_seams;
mod snapshot_check;
mod domain_view;
mod preview_deviation;
mod preview_model;
mod analysis_packet;
mod source_mesh;
mod playback;
mod splice;
mod straight_uv;
mod shaped_tail;
mod tick_answer;
mod tick_batch;
mod tick_domain;
mod tick_frame;
mod tick_settle;
mod drag_frame;
mod frame_tally;
mod sample_rows;
mod rebase_views;
mod fact_slopes;
mod unfold;
mod view;

// The digest of the Rust sources, shared with `build.rs` (which embeds it) and exposed for the tests to check the algorithm on a tree of their own.
#[path = "../digest.rs"]
mod digest;

use std::panic::{catch_unwind, AssertUnwindSafe};

use pyo3::exceptions::{PyRuntimeError, PyValueError};
use pyo3::prelude::*;
use pyo3::types::{PyBytes, PyDict, PyList, PyString, PyTuple};

#[cfg(not(test))]
#[global_allocator]
static GLOBAL: mimalloc::MiMalloc = mimalloc::MiMalloc;

/// The tests' allocator: mimalloc, counting the bytes each thread holds (what a kept answer holds is measured, not assumed: `tick_frame_tests`).
#[cfg(test)]
#[global_allocator]
static GLOBAL: counting::Counting = counting::Counting;

#[cfg(test)]
pub(crate) mod counting {
    use std::alloc::{GlobalAlloc, Layout};
    use std::cell::Cell;

    thread_local! {
        static LIVE: Cell<isize> = const { Cell::new(0) };
    }

    fn add(delta: isize) {
        let _ = LIVE.try_with(|live| live.set(live.get() + delta));
    }

    /// The bytes this thread allocated and has not freed (requested sizes).
    pub(crate) fn live() -> isize {
        LIVE.with(Cell::get)
    }

    pub(crate) struct Counting;

    unsafe impl GlobalAlloc for Counting {
        unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
            let found = unsafe { mimalloc::MiMalloc.alloc(layout) };
            if !found.is_null() {
                add(layout.size() as isize);
            }
            found
        }

        unsafe fn alloc_zeroed(&self, layout: Layout) -> *mut u8 {
            let found = unsafe { mimalloc::MiMalloc.alloc_zeroed(layout) };
            if !found.is_null() {
                add(layout.size() as isize);
            }
            found
        }

        unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {
            unsafe { mimalloc::MiMalloc.dealloc(ptr, layout) };
            add(-(layout.size() as isize));
        }

        unsafe fn realloc(&self, ptr: *mut u8, layout: Layout, new_size: usize) -> *mut u8 {
            let found = unsafe { mimalloc::MiMalloc.realloc(ptr, layout, new_size) };
            if !found.is_null() {
                add(new_size as isize - layout.size() as isize);
            }
            found
        }
    }
}

#[pyfunction]
fn version() -> &'static str {
    env!("CARGO_PKG_VERSION")
}

#[pyfunction]
fn build_domain_topology_v1<'py>(py: Python<'py>, request: &[u8]) -> PyResult<Bound<'py, PyBytes>> {
    let outcome = py.detach(|| catch_unwind(AssertUnwindSafe(|| cftuv_domain_topology::build_json(request))));
    match outcome {
        Ok(Ok(response)) => Ok(PyBytes::new(py, &response)),
        Ok(Err(error)) => Err(PyValueError::new_err(error)),
        Err(panic) => Err(PyRuntimeError::new_err(format!("build_domain_topology_v1: native panic: {}", panic_message(&panic)))),
    }
}

#[pyfunction]
fn compile_domain_sources_v1<'py>(py: Python<'py>, request: &[u8]) -> PyResult<Bound<'py, PyBytes>> {
    let outcome = py.detach(|| catch_unwind(AssertUnwindSafe(|| cftuv_domain_topology::compile_json(request))));
    match outcome {
        Ok(Ok(response)) => Ok(PyBytes::new(py, &response)),
        Ok(Err(error)) => Err(PyValueError::new_err(error)),
        Err(panic) => Err(PyRuntimeError::new_err(format!("compile_domain_sources_v1: native panic: {}", panic_message(&panic)))),
    }
}

/// `run_number_ops(request: bytes) -> bytes`: a whole script of number operations (test-only differential
/// entry, format in `cftuv_core::script`).
#[pyfunction]
fn run_number_ops<'py>(py: Python<'py>, request: &[u8]) -> PyResult<Bound<'py, PyBytes>> {
    let outcome = py.detach(|| catch_unwind(AssertUnwindSafe(|| cftuv_core::script::run_number_ops(request))));
    match outcome {
        Ok(Ok(response)) => Ok(PyBytes::new(py, &response)),
        Ok(Err(error)) => Err(PyValueError::new_err(error.to_string())),
        Err(panic) => Err(PyRuntimeError::new_err(format!("run_number_ops: native panic: {}", panic_message(&panic)))),
    }
}

/// Test-only: a Python `int` through the boundary conversions and back.
#[pyfunction]
fn int_round_trip<'py>(value: &Bound<'py, PyAny>) -> PyResult<Bound<'py, PyAny>> {
    pyobj::int_round_trip(value)
}

/// `source_digest() -> str`: the sha256 of the Rust sources this extension was built from (`build.rs`, rule in `digest.rs`).
#[pyfunction]
fn source_digest() -> &'static str {
    env!("CFTUV_NATIVE_SOURCE_DIGEST")
}

/// `tree_digest(native_root: str) -> str`: the same digest over the workspace at `native_root` (test-only: the algorithm on a tree of the test's own).
#[pyfunction]
fn tree_digest(native_root: &str) -> PyResult<String> {
    digest::tree_digest(std::path::Path::new(native_root)).map(|found| found.hex).map_err(|error| PyValueError::new_err(format!("tree_digest({native_root:?}): {error}")))
}

/// `reference_digest() -> str`: the sha256 of the frozen Python reference (`kernel/src/cftuv_envelope`) the extension was built against (`build.rs`,
/// rule in `digest.rs`; PIN_REFERENCE_CERTIFIED_V1); "" when the build saw no kernel tree.
#[pyfunction]
fn reference_digest() -> &'static str {
    env!("CFTUV_NATIVE_REFERENCE_DIGEST")
}

/// `tree_reference_digest(package: str) -> str`: the same digest over the package at `package` (test-only: the algorithm on a tree of the test's own).
#[pyfunction]
fn tree_reference_digest(package: &str) -> PyResult<String> {
    digest::reference_digest(std::path::Path::new(package))
        .map(|found| found.hex)
        .map_err(|error| PyValueError::new_err(format!("tree_reference_digest({package:?}): {error}")))
}

/// `process_slot_mode() -> str`: the mode of the raw slot access the extension read from `CFTUV_NATIVE_SLOTS` when it was imported (`raw`, `attr` or `auto`).
#[pyfunction]
fn process_slot_mode() -> &'static str {
    pyobj::process_mode().name()
}

/// `slot_counters() -> (raw reads, attribute reads, raw builds, attribute builds)`: which path the slot accesses of the whole operations actually took (`pyobj::slot_counters`).
#[pyfunction]
fn slot_counters() -> (u64, u64, u64, u64) {
    let [raw_reads, attr_reads, raw_builds, attr_builds] = pyobj::slot_counters();
    (raw_reads, attr_reads, raw_builds, attr_builds)
}

/// Zeroes the four slot counters.
#[pyfunction]
fn reset_slot_counters() {
    pyobj::reset_slot_counters();
}

/// `number_op_table() -> list[tuple[int, str]]`: the opcode table, for the harness to compare with its own.
#[pyfunction]
fn number_op_table() -> Vec<(u8, &'static str)> {
    cftuv_core::script::OPS.to_vec()
}

/// A persistent native session: the mirror of the canonicalization memory and the product cache. `run` takes the
/// same buffer as `run_number_ops` (with the cost flag, a sync of the host's memory and a budget).
///
/// Any refusal or panic resets the session to empty: the host's real tables were not updated by a failed call,
/// so the mirror must not keep what the aborted call did to it. The host shim drops its own mirror state on
/// every exception for the same reason. The whole operations (`coverage_at`, `clip_geometry`) do the same for a refusal of the PORT that they
/// ANSWER instead of raising (`refusal.rs`): the call's effects are dropped, nothing of the host is touched, the mirror is forgotten.
#[pyclass(module = "cftuv_native._core")]
struct Session {
    pub(crate) inner: cftuv_core::session::Session,
    coverage: coverage::Host,
    clip: clip::Host,
    /// The host's memory tables as this session's mirror last saw them (see `view.rs`).
    view: view::View,
    /// Test knob (`force_refusal`): a refusal of the port the NEXT whole operation takes after it computed.
    forced: Option<refusal::Forced>,
    /// The whole `build_skeleton` (WP-S6): the bound classes of its result.
    skeleton: skeleton::Host,
    /// How the slots of the bound classes are read and written (`pyobj::SlotMode`): the process-wide mode (`CFTUV_NATIVE_SLOTS`) unless the session was made with its own.
    slots: pyobj::SlotMode,
    /// W1 of the MATERIALIZE chain (`mesh.exact_mesh`, `mesh.canonical_triangles`).
    w1: materialize_w1::Host,
    /// The hot part of the SILHOUETTE stage (`silhouette.apply_silhouette`, `PlaneLiftV1.lift`).
    hot: materialize_hot::Host,
    /// `codec.canonical_json_bytes` (`canonical_json.rs`): the bound classes and the kind of every class met.
    canonical: canonical_json::Host,
    /// `clip_memo.clip_key` (`memo_key.rs`): the bound classes and the kind of every class met.
    memo_key: memo_key::Host,
}

#[pymethods]
impl Session {
    /// `slots`: `raw`, `attr` or `auto` for this session alone (tests); `None` takes the process-wide mode the extension read from `CFTUV_NATIVE_SLOTS` when it was imported.
    #[new]
    #[pyo3(signature = (slots=None))]
    fn new(slots: Option<&str>) -> PyResult<Session> {
        let slots = match slots {
            Some(text) => pyobj::SlotMode::parse(text).map_err(|why| pyobj::refuse(format!("Session(slots=...): {why}")))?,
            None => pyobj::process_mode(),
        };
        Ok(Session { inner: cftuv_core::session::Session::new(), coverage: coverage::Host::default(), clip: clip::Host::default(), view: view::View::default(), forced: None, skeleton: skeleton::Host::default(), slots, w1: materialize_w1::Host::default(), hot: materialize_hot::Host::default(), canonical: canonical_json::Host::default(), memo_key: memo_key::Host::default() })
    }

    fn run<'py>(&mut self, py: Python<'py>, request: &[u8]) -> PyResult<Bound<'py, PyBytes>> {
        let inner = &mut self.inner;
        let outcome = py.detach(|| catch_unwind(AssertUnwindSafe(|| cftuv_core::script::run_script(inner, request))));
        match outcome {
            Ok(Ok(response)) => Ok(PyBytes::new(py, &response)),
            Ok(Err(error)) => {
                self.reset_memory();
                Err(PyValueError::new_err(error.to_string()))
            }
            Err(panic) => {
                self.reset_memory();
                Err(PyRuntimeError::new_err(format!("Session.run: native panic: {}", panic_message(&panic))))
            }
        }
    }

    /// Hands the kernel classes to the coverage entry points (`SqrtSumV1`, `Fraction`, `CoverageV1`, `FaceCoverageV1`,
    /// the three `CoverageOutcome` members the entry points build, `FaceOutcome.EXACT`, the shim's `StoreKey`, `FactorizationMemoryDeltaV1`). Forgets every
    /// prepared partition and every converted store record.
    #[allow(clippy::too_many_arguments)]
    fn bind_coverage(
        &mut self,
        py: Python<'_>,
        sqrt_sum: &Bound<'_, PyAny>,
        fraction: &Bound<'_, PyAny>,
        coverage: &Bound<'_, PyAny>,
        face_coverage: &Bound<'_, PyAny>,
        outcome_exact: &Bound<'_, PyAny>,
        outcome_not_exact: &Bound<'_, PyAny>,
        outcome_negative: &Bound<'_, PyAny>,
        face_exact: &Bound<'_, PyAny>,
        store_key: &Bound<'_, PyAny>,
        memory_delta: &Bound<'_, PyAny>,
    ) -> PyResult<()> {
        self.coverage.bind(py, sqrt_sum, fraction, coverage, face_coverage, [outcome_exact, outcome_not_exact, outcome_negative], face_exact, store_key, memory_delta, self.slots)
    }

    fn bind_domain_partitions(&mut self, py: Python<'_>, owner: &domain_preparation::OwnedDomain, operands: Vec<Py<PyAny>>, snapshot: &[u8], request: &[u8]) -> PyResult<domain_preparation::CoverageBindings> {
        self.coverage.bind_partitions(py, owner, operands, snapshot, request)
    }

    /// The `CoverageV1` of a refused call (`negative`: `ALPHA_IS_NEGATIVE`, else `PARTITION_IS_NOT_EXACT`).
    fn refused_coverage<'py>(&self, py: Python<'py>, partition: &Bound<'py, PyAny>, alpha: &Bound<'py, PyAny>, negative: bool) -> PyResult<Bound<'py, PyAny>> {
        self.coverage.refused(py, partition, alpha, negative)
    }

    /// `_coverage_at` on an exact partition and `alpha >= 0`: `(result or None, status, detail, sign-counter deltas, budget
    /// articles after, changed-tables bits, (prepare, arguments, compute, result, memory log) nanoseconds)`. `sync` is the memory sync
    /// in the wire format (`None`: unchanged since the last call), `budget` is `(cap, six articles)` or `None`, `tables` the real memory tables
    /// `(registry list, registry set, factorizations, squarefree splits, supports)` the memory log of the call is replayed on, in place (as
    /// for `clip_geometry`), `traces` the list the oracle's `traces` argument is (`None`: not asked for): the `(signs, values)` of every face
    /// whose signs were computed are appended to it. Any error resets the session, as `run` does, and so does a status that is a refusal of the port (`refusal.rs`): then nothing of the call is applied to `tables`, `store` or `traces`.
    #[allow(clippy::too_many_arguments)]
    #[pyo3(signature=(partition, alpha, sync, budget, store, work_budget, tables, traces, bindings=None))]
    fn coverage_at<'py>(
        &mut self,
        py: Python<'py>,
        partition: &Bound<'py, PyAny>,
        alpha: &Bound<'py, PyAny>,
        sync: Option<&[u8]>,
        budget: Option<(Option<u64>, [u64; 6])>,
        store: Option<Bound<'py, PyAny>>,
        work_budget: &Bound<'py, PyAny>,
        tables: memlog::Tables<'py>,
        traces: Option<Bound<'py, pyo3::types::PyList>>,
        bindings: Option<&domain_preparation::CoverageBindings>,
    ) -> PyResult<coverage::Answer7<'py>> {
        let forced = self.forced.take();
        let outcome = self.coverage.coverage_at(py, &mut self.inner, partition, alpha, sync, budget, store.as_ref(), work_budget, &tables, traces.as_ref(), forced, bindings);
        // an error, or an answer that is a refusal of the port: nothing of the call reached the host, and the mirror holds what the call did to it
        if outcome.as_ref().map_or(true, |answer| refusal::is_native_only(answer.1)) {
            self.reset_memory();
        }
        outcome
    }

    /// The coverage template the last `coverage_at` recorded for `partition` at `alpha` (TEMPLATE_RECORD_NATIVE_V1, `coverage.rs`): the faces, the name of the
    /// reason the recorder left it to the oracle, or `None`. `after` (schema 2): the `coverage_serial` taken before the reader's own call; an older record is none.
    #[pyo3(signature = (partition, alpha, after=None))]
    fn recorded_template<'py>(&mut self, py: Python<'py>, partition: &Bound<'py, PyAny>, alpha: &Bound<'py, PyAny>, after: Option<u64>) -> PyResult<Option<Bound<'py, PyAny>>> {
        self.coverage.recorded_template(py, partition, alpha, after)
    }

    /// The number of `coverage_at` calls the coverage host has entered (TEMPLATE_RECORD_NATIVE_V1, schema 2).
    fn coverage_serial(&self) -> u64 {
        self.coverage.coverage_serial()
    }

    /// `(partitions, store records)` the coverage side keeps converted.
    fn coverage_cache(&self) -> (usize, usize) {
        self.coverage.cache_sizes()
    }

    /// Drops every converted partition and store record.
    fn forget_coverage(&mut self) {
        self.coverage.forget();
    }

    /// Hands the kernel classes to `clip_geometry` (`SqrtSumV1`, `Fraction`, `ClippedV1`, `LocalPoint3V1`). Forgets every converted plane.
    fn bind_clip(&mut self, py: Python<'_>, sqrt_sum: &Bound<'_, PyAny>, fraction: &Bound<'_, PyAny>, clipped: &Bound<'_, PyAny>, local_point: &Bound<'_, PyAny>) -> PyResult<()> {
        self.clip.bind(py, sqrt_sum, fraction, clipped, local_point, self.slots)
    }

    /// `clip.clip_geometry` whole (see `clip.rs`): `(result or None, status, detail, sign-counter deltas, budget articles after,
    /// changed-tables bits, (plane, arguments, compute, result, memory log) nanoseconds)`. `triangles` is `plane.triangles`, `law` the code of
    /// the topology law (0 planar polygons, 1 quad strips, 2 any other), `inert` the chain station plan's pairs of faces (a frozenset of frozensets of names), `chord` the request's chord budget `(numerator, denominator)` or `None` for the reference (CHORD_BUDGET_FROM_OFFSET_V1), `sync` the memory sync
    /// in the wire format (`None`: unchanged), `budget` `(cap, six articles)` or `None`, `normals` the plane's
    /// `_normal_by_position`, `tables` the real memory tables `(registry list, registry set, factorizations, squarefree splits,
    /// supports)` the memory log of the call is replayed on, in place. Any error resets the session, as `run` does, and so does a status that is a refusal of the port (`refusal.rs`): then nothing of the call is applied to `tables` or `normals`.
    #[allow(clippy::too_many_arguments)]
    fn clip_geometry<'py>(
        &mut self,
        py: Python<'py>,
        triangles: &Bound<'py, PyAny>,
        points: &Bound<'py, pyo3::types::PyDict>,
        cycles: &Bound<'py, PyAny>,
        polygons: &Bound<'py, PyAny>,
        law: u8,
        seam: &Bound<'py, PyAny>,
        fans: &Bound<'py, PyAny>,
        flows: &Bound<'py, PyAny>,
        by_faces: bool,
        inert: &Bound<'py, PyAny>,
        chord: Option<&Bound<'py, PyAny>>,
        sync: Option<&[u8]>,
        budget: Option<(Option<u64>, [u64; 6])>,
        normals: Option<&Bound<'py, pyo3::types::PyDict>>,
        tables: memlog::Tables<'py>,
    ) -> PyResult<clip::Answer<'py>> {
        let forced = self.forced.take();
        let outcome = self.clip.clip_geometry(py, &mut self.inner, triangles, points, cycles, polygons, law, seam, fans, flows, by_faces, inert, chord, sync, budget, normals, &tables, forced);
        // an error, or an answer that is a refusal of the port: nothing of the call reached the host, and the mirror holds what the call did to it
        if outcome.as_ref().map_or(true, |answer| refusal::is_native_only(answer.1)) {
            self.reset_memory();
        }
        outcome
    }

    /// `assemble.lift_vertices(points, plane)` on a bound surface (SURFACE_LIFT_NATIVE_V1, `clip.rs` `surface_lift`): the plane's triangles, the points,
    /// the memory sync, the plane's budget (cap and articles), its `_normal_by_position` and the real tables, as `clip_geometry` takes them. A refusal of
    /// the port (status 12) applies nothing and resets the session's mirror.
    #[allow(clippy::too_many_arguments)]
    fn surface_lift<'py>(
        &mut self,
        py: Python<'py>,
        triangles: &Bound<'py, PyAny>,
        points: &Bound<'py, pyo3::types::PyDict>,
        sync: Option<&[u8]>,
        budget: Option<(Option<u64>, [u64; 6])>,
        normals: &Bound<'py, pyo3::types::PyDict>,
        tables: memlog::Tables<'py>,
    ) -> PyResult<clip::SurfaceAnswer<'py>> {
        let outcome = self.clip.surface_lift(py, &mut self.inner, triangles, points, sync, budget, normals, &tables);
        if outcome.as_ref().map_or(true, |answer| refusal::is_native_only(answer.1)) {
            self.reset_memory();
        }
        outcome
    }

    /// `parametric._surface_vertex_facts` per `(triangle name, point, slope)` (SURFACE_LIFT_NATIVE_V1): a list of `(leaves, (values, slopes) or None)`, or `None`
    /// when the port does not answer the call (the oracle then does). No cost, no memory.
    fn surface_vertex_facts<'py>(&mut self, py: Python<'py>, triangles: &Bound<'py, PyAny>, items: &Bound<'py, PyAny>, floats: bool) -> PyResult<Option<Bound<'py, pyo3::types::PyList>>> {
        self.clip.surface_vertex_facts(py, triangles, items, floats)
    }

    /// Hands the kernel classes to `build_skeleton`: `SqrtSumV1`, `Fraction`, then `SkeletonV1`, `SkeletonNodeV1`, `EventTimeV1`, `EventPointV1`, `ProofObligationV1`, then the tables
    /// `{value: member}` of `SkeletonOutcome`, `EventKind`, `ProofStatus`, `ProofObligationBranch`, `ProofObligationDisposition`, `CandidateRefusal`.
    #[allow(clippy::too_many_arguments)]
    fn bind_skeleton(
        &mut self,
        py: Python<'_>,
        sqrt_sum: &Bound<'_, PyAny>,
        fraction: &Bound<'_, PyAny>,
        skeleton: &Bound<'_, PyAny>,
        node: &Bound<'_, PyAny>,
        time: &Bound<'_, PyAny>,
        point: &Bound<'_, PyAny>,
        obligation: &Bound<'_, PyAny>,
        outcomes: &Bound<'_, PyAny>,
        kinds: &Bound<'_, PyAny>,
        statuses: &Bound<'_, PyAny>,
        branches: &Bound<'_, PyAny>,
        dispositions: &Bound<'_, PyAny>,
        refusals: &Bound<'_, PyAny>,
    ) -> PyResult<()> {
        self.skeleton.bind(py, sqrt_sum, fraction, [skeleton, node, time, point, obligation], [outcomes, kinds, statuses, branches, dispositions, refusals], self.slots)
    }

    /// `skeleton.build_skeleton` whole (see `skeleton.rs`; `exhaustive`: `split_search is EXHAUSTIVE`): `(result or None, status, detail, sign-counter deltas, budget articles after, changed-tables bits,
    /// (arguments, compute, result, memory log) nanoseconds, the `superlevel` string the oracle wrote into the budget or None)`. `level_limit` is the live `level_budget(polygon)`, `march_steps` the live
    /// number of march steps when the oracle's `march_budget` was replaced (`None`: the declared one), `sync` the memory sync in the wire format (`None`: unchanged), `budget` `(cap, six
    /// articles)` or `None`, `tables` the real memory tables the memory log of the call is replayed on, in place. Any error resets the session, as `run` does, and so does a status that is a refusal
    /// of the port (`skeleton::is_native_only`): then nothing of the call is applied to `tables`.
    #[allow(clippy::too_many_arguments)]
    #[pyo3(signature=(polygon, dense_hydration, exhaustive, replay_check, level_limit, march_steps, sync, budget, tables, faces=None))]
    fn build_skeleton<'py>(
        &mut self,
        py: Python<'py>,
        polygon: &Bound<'py, PyAny>,
        dense_hydration: bool,
        exhaustive: bool,
        replay_check: bool,
        level_limit: i64,
        march_steps: Option<i64>,
        sync: Option<&[u8]>,
        budget: Option<(Option<u64>, [u64; 6])>,
        tables: memlog::Tables<'py>,
        faces: Option<&Bound<'py, PyTuple>>,
    ) -> PyResult<skeleton::Answer<'py>> {
        let values = faces.map(|v| -> PyResult<_> { Ok((v.get_item(0)?.cast_into::<PyTuple>()?, v.get_item(1)?)) }).transpose()?;
        let faces = values.as_ref().map(|(classes, budget)| (classes, budget));
        let forced = self.forced.take();
        let outcome = self.skeleton.build_skeleton(py, &mut self.inner, polygon, dense_hydration, exhaustive, replay_check, level_limit, march_steps, sync, budget, &tables, forced, faces);
        // an error, or an answer that is a refusal of the port: nothing of the call reached the host, and the mirror holds what the call did to it
        if outcome.as_ref().map_or(true, |answer| skeleton::is_native_only(answer.1)) {
            self.reset_memory();
        }
        outcome
    }

    fn project_region_skeleton<'py>(&self, py: Python<'py>, saved: &saved_skeleton::SavedRegionSkeleton) -> PyResult<Bound<'py, PyAny>> {
        domain_preparation::check_process(saved.pid)?;
        self.skeleton.project(py, &saved.skeleton.restore())
    }

    fn prepare_retry_faces(
        &self, py: Python<'_>, owner: &domain_preparation::OwnedDomain, polygon: &Bound<'_, PyAny>,
        owner_by_edge: Vec<(Vec<i64>, String)>, wall_spans: Vec<Vec<i64>>,
    ) -> PyResult<region_bridge::OwnedRegionBridge> {
        let polygon = self.skeleton.read_polygon(py, polygon)?;
        owner.retry_region(polygon.map(|polygon| cftuv_domain_topology::RegionBridge::for_retry(
            polygon, owner_by_edge.into_iter().collect(), wall_spans.into_iter().collect(),
        )))
    }

    /// Hands the kernel classes to the W1 entry points: `SqrtSumV1`, `Fraction`, `ExactMeshV1`, `collections.Counter`. Forgets every converted table.
    fn bind_w1(&mut self, py: Python<'_>, sqrt_sum: &Bound<'_, PyAny>, fraction: &Bound<'_, PyAny>, result: &Bound<'_, PyAny>, counter: &Bound<'_, PyAny>) -> PyResult<()> {
        self.w1.bind(py, sqrt_sum, fraction, result, counter, self.slots)
    }

    /// `mesh.exact_mesh` whole (see `materialize_w1.rs`): `(result or None, status, detail, sign-counter deltas, budget articles after, changed-tables bits,
    /// (tables, arguments, compute, result, memory log) nanoseconds)`. `regions` are the layout numbers of the faces, `law` the code of the topology law (0 planar polygons,
    /// 1 quad strips, 2 any other), `sync` the memory sync in the wire format (`None`: unchanged), `budget` `(cap, six articles)` or `None`, `tables` the real memory tables
    /// the memory log of the call is replayed on, in place; the lines of `SOURCE_VERTEX_NAME_DROPPED` are appended to `notes` in place. Any error resets the session, and so does
    /// a status that is a refusal of the port: then nothing of the call is applied to `tables` or `notes`.
    #[allow(clippy::too_many_arguments)]
    fn w1_exact_mesh<'py>(
        &mut self,
        py: Python<'py>,
        frame_faces: &Bound<'py, PyAny>,
        region_ids: &Bound<'py, PyAny>,
        regions: &Bound<'py, PyAny>,
        table: &Bound<'py, PyAny>,
        notes: &Bound<'py, PyList>,
        chord_names: &Bound<'py, PyAny>,
        lattice_alpha: &Bound<'py, PyAny>,
        chart_cw: bool,
        law: u8,
        exact_plane: bool,
        consumed_piece: bool,
        sync: Option<&[u8]>,
        budget: Option<(Option<u64>, [u64; 6])>,
        tables: memlog::Tables<'py>,
    ) -> PyResult<materialize_w1::Answer<'py>> {
        let forced = self.forced.take();
        let outcome = self.w1.exact_mesh(py, &mut self.inner, frame_faces, region_ids, regions, table, notes, chord_names, lattice_alpha, chart_cw, law, exact_plane, consumed_piece, sync, budget, &tables, forced);
        if outcome.as_ref().map_or(true, |answer| refusal::is_native_only(answer.1)) {
            self.reset_memory();
        }
        outcome
    }

    /// `domain._covered_regions` without its clock (COVERED_REGIONS_NATIVE_V1, see `covered_regions.rs`): the answer of `w1_exact_mesh` with
    /// `(items, (separators, groups, unresolved), (faces_in, matched, empty), laps)` as the result; `regions` are `prepared.regions`, `coverage` is
    /// `coverage.regions`, `spans` the chains by span, `class` the `CoveredFaceV1` of the records. A decline (status 12) applies nothing; an
    /// oracle status (the budget in a merge) applies the effects up to the failure, as the reference does.
    #[allow(clippy::too_many_arguments)]
    fn w1_covered_regions<'py>(
        &mut self,
        py: Python<'py>,
        regions: &Bound<'py, PyAny>,
        coverage: &Bound<'py, PyAny>,
        spans: &Bound<'py, PyAny>,
        class: &Bound<'py, PyAny>,
        sync: Option<&[u8]>,
        budget: Option<(Option<u64>, [u64; 6])>,
        tables: memlog::Tables<'py>,
    ) -> PyResult<materialize_w1::Answer<'py>> {
        let forced = self.forced.take();
        let outcome = self.w1.covered_regions(py, &mut self.inner, regions, coverage, spans, class, sync, budget, &tables, forced);
        if outcome.as_ref().map_or(true, |answer| refusal::is_native_only(answer.1)) {
            self.reset_memory();
        }
        outcome
    }

    /// `stations._flow_tables` (STATION_FLOWS_NATIVE_V1, `station_flows.rs`): the answer of `w1_exact_mesh` with `(runs, edges, restarted, flow_of_run,
    /// frame_of_run, joins, skips, unnamed, cuts)` as the result; `classes` are `(StationRunV1, StationEdgeV1)`, `texts` the reference's
    /// `(OPENING_FRAME_SUFFIX, SKIP_USE_NOT_IN_SNAPSHOT, SKIP_USE_EDGE_VERTEX_UNNAMED, SKIP_USE_EDGE_PAIR_UNRESOLVED)`, read live. A decline (status 12)
    /// applies nothing; an oracle status (the budget, a negative length) applies the effects up to the failure, as the reference's loop does.
    #[allow(clippy::too_many_arguments)]
    fn w1_station_flows<'py>(
        &mut self,
        py: Python<'py>,
        context: &Bound<'py, PyAny>,
        uses: &Bound<'py, PyAny>,
        by_use: &Bound<'py, PyAny>,
        flows: &Bound<'py, PyAny>,
        gram: &Bound<'py, PyAny>,
        classes: (Bound<'py, PyAny>, Bound<'py, PyAny>),
        texts: &Bound<'py, PyAny>,
        sync: Option<&[u8]>,
        budget: Option<(Option<u64>, [u64; 6])>,
        tables: memlog::Tables<'py>,
    ) -> PyResult<materialize_w1::Answer<'py>> {
        let forced = self.forced.take();
        let outcome = self.w1.station_flows(py, &mut self.inner, context, uses, by_use, flows, gram, (&classes.0, &classes.1), texts, sync, budget, &tables, forced);
        if outcome.as_ref().map_or(true, |answer| refusal::is_native_only(answer.1)) {
            self.reset_memory();
        }
        outcome
    }
    /// `mesh.canonical_triangles` whole: the answer of `w1_exact_mesh` with a list of faces by keys as the result.
    #[allow(clippy::too_many_arguments)]
    fn w1_canonical<'py>(
        &mut self,
        py: Python<'py>,
        frame_faces: &Bound<'py, PyAny>,
        cycles: &Bound<'py, PyAny>,
        reverse: bool,
        sync: Option<&[u8]>,
        budget: Option<(Option<u64>, [u64; 6])>,
        tables: memlog::Tables<'py>,
    ) -> PyResult<materialize_w1::Answer<'py>> {
        let forced = self.forced.take();
        let outcome = self.w1.canonical(py, &mut self.inner, frame_faces, cycles, reverse, sync, budget, &tables, forced);
        if outcome.as_ref().map_or(true, |answer| refusal::is_native_only(answer.1)) {
            self.reset_memory();
        }
        outcome
    }

    /// `mesh.station_values` of the clip stage (`clip.cut_domain`: the new vertices with `chords` and `anchors`): the answer of `w1_exact_mesh` with
    /// `(facts or None, tally items)` as the result.
    #[allow(clippy::too_many_arguments)]
    fn w1_chord_stations<'py>(
        &mut self,
        py: Python<'py>,
        frame_faces: &Bound<'py, PyAny>,
        regions: &Bound<'py, PyAny>,
        lists: &Bound<'py, PyAny>,
        chords: &Bound<'py, PyAny>,
        anchors: &Bound<'py, PyAny>,
        table: &Bound<'py, PyAny>,
        sync: Option<&[u8]>,
        budget: Option<(Option<u64>, [u64; 6])>,
        tables: memlog::Tables<'py>,
    ) -> PyResult<materialize_w1::Answer<'py>> {
        let forced = self.forced.take();
        let outcome = self.w1.chord_stations(py, &mut self.inner, frame_faces, regions, lists, chords, anchors, table, sync, budget, &tables, forced);
        if outcome.as_ref().map_or(true, |answer| refusal::is_native_only(answer.1)) {
            self.reset_memory();
        }
        outcome
    }

    /// `clip.piece_triangles(polygons, points, budget)` (CLIP_STAGE_NATIVE_V1): the answer of `w1_exact_mesh` with the list of key triples as the result.
    fn w1_piece_triangles<'py>(
        &mut self,
        py: Python<'py>,
        polygons: &Bound<'py, PyAny>,
        points: &Bound<'py, PyAny>,
        sync: Option<&[u8]>,
        budget: Option<(Option<u64>, [u64; 6])>,
        tables: memlog::Tables<'py>,
    ) -> PyResult<materialize_w1::Answer<'py>> {
        let forced = self.forced.take();
        let outcome = self.w1.piece_triangles(py, &mut self.inner, polygons, points, sync, budget, &tables, forced);
        if outcome.as_ref().map_or(true, |answer| refusal::is_native_only(answer.1)) {
            self.reset_memory();
        }
        outcome
    }

    /// `clip.seam_edges` (CLIP_STAGE_NATIVE_V1) with the layout region of every face: the oracle's frozenset, or `None` (declined).
    fn w1_seam_edges<'py>(&self, py: Python<'py>, polygons: &Bound<'py, PyAny>, regions: &Bound<'py, PyAny>, facts: &Bound<'py, PyAny>, lattice_alpha: &Bound<'py, PyAny>) -> PyResult<Option<Bound<'py, PyAny>>> {
        self.w1.seam_edges(py, polygons, regions, facts, lattice_alpha)
    }

    /// Test-only seam of the tessellation of ONE contour (`kind` 0: `mesh._contour_polygons`, 1: `mesh._fan_faces`): the same answer as `w1_exact_mesh` with `(polygons, tally items)` as the result.
    #[allow(clippy::too_many_arguments)]
    fn w1_seam<'py>(
        &mut self,
        py: Python<'py>,
        kind: u8,
        keys: &Bound<'py, PyAny>,
        points: &Bound<'py, PyAny>,
        uv: &Bound<'py, PyAny>,
        area: &Bound<'py, PyAny>,
        owner: &Bound<'py, PyAny>,
        reverse: bool,
        exact_plane: bool,
        unit: &Bound<'py, PyAny>,
        in_flow: bool,
        partition: bool,
        affine_known: bool,
        sync: Option<&[u8]>,
        budget: Option<(Option<u64>, [u64; 6])>,
        tables: memlog::Tables<'py>,
    ) -> PyResult<materialize_w1::Answer<'py>> {
        let outcome = self.w1.seam(py, &mut self.inner, kind, keys, points, uv, area, owner, reverse, exact_plane, unit, in_flow, partition, affine_known, sync, budget, &tables);
        if outcome.as_ref().map_or(true, |answer| refusal::is_native_only(answer.1)) {
            self.reset_memory();
        }
        outcome
    }

    /// Hands the kernel classes to the SILHOUETTE entry points: `SqrtSumV1`, `Fraction`, `LocalPoint3V1`.
    fn bind_hot(&mut self, py: Python<'_>, sqrt_sum: &Bound<'_, PyAny>, fraction: &Bound<'_, PyAny>, local_point: &Bound<'_, PyAny>) -> PyResult<()> {
        self.hot.bind(py, sqrt_sum, fraction, local_point, self.slots)
    }

    /// `silhouette.apply_silhouette` whole (see `materialize_hot.rs`): the answer of `w1_exact_mesh` with the structured result of the pass. `budget` is `(cap, six articles)` of the
    /// budget the pass runs on (the shim makes the inner one), `tables` the real memory tables the memory log is replayed on. Any error resets the session, and so does a status that is a
    /// refusal of the port.
    #[allow(clippy::too_many_arguments)]
    fn hot_silhouette<'py>(
        &mut self,
        py: Python<'py>,
        polygons: &Bound<'py, PyAny>,
        cycles: &Bound<'py, PyAny>,
        positions: &Bound<'py, PyAny>,
        points: &Bound<'py, PyAny>,
        facts: &Bound<'py, PyAny>,
        regions: &Bound<'py, PyAny>,
        cut_pairs: &Bound<'py, PyAny>,
        mark: &str,
        lattice_alpha: &Bound<'py, PyAny>,
        uv_slide: &Bound<'py, PyAny>,
        chord: &Bound<'py, PyAny>,
        reverse: bool,
        free: &Bound<'py, PyAny>,
        sync: Option<&[u8]>,
        budget: Option<(Option<u64>, [u64; 6])>,
        tables: memlog::Tables<'py>,
    ) -> PyResult<materialize_hot::Answer<'py>> {
        let args = materialize_hot::SilhouetteArgs { polygons, cycles, positions, points, facts, regions, cut_pairs, mark, lattice_alpha, uv_slide, chord, reverse, free };
        let outcome = self.hot.silhouette(py, &mut self.inner, &args, sync, budget, &tables);
        if outcome.as_ref().map_or(true, |answer| refusal::is_native_only(answer.1)) {
            self.reset_memory();
        }
        outcome
    }

    /// SHAPED_TAIL_NATIVE_V1 (see `shaped_tail.rs`): the silhouette pass, `map_straight_uv`, the frozen pass and the records of `assemble_batch` in one call, the
    /// answer of `hot_silhouette` with the articles of both passes and their kinds. Any error resets the session, and so does a status that is a refusal of the port.
    /// `handle` (BATCH_HANDLE_NATIVE_V1, `batch_handle.rs`) answers the batch as a native handle; omitted, the records, as a shim of an older schema asks. `readers`
    /// (TAIL_READERS_NATIVE_V1, with `handle`) answers `(handle, BatchHandle::facts)`.
    #[allow(clippy::too_many_arguments)]
    #[pyo3(signature = (
        polygons, cycles, vertex_cycles, positions, points, facts, regions, cut_pairs, mark, lattice_alpha, uv_slide, chord, reverse, free, fans, runs, canonical,
        lattice, scale, hold_source, iterations, guard_rounds, zero, names, frames, edge_faces, material, capture_mesh, capture_uv, sync, budget, tables,
        handle=false, readers=false,
    ))]
    fn hot_shaped_tail<'py>(
        &mut self,
        py: Python<'py>,
        polygons: &Bound<'py, PyAny>,
        cycles: &Bound<'py, PyAny>,
        vertex_cycles: &Bound<'py, PyAny>,
        positions: &Bound<'py, PyAny>,
        points: &Bound<'py, PyAny>,
        facts: &Bound<'py, PyAny>,
        regions: &Bound<'py, PyAny>,
        cut_pairs: &Bound<'py, PyAny>,
        mark: &str,
        lattice_alpha: &Bound<'py, PyAny>,
        uv_slide: &Bound<'py, PyAny>,
        chord: &Bound<'py, PyAny>,
        reverse: bool,
        free: &Bound<'py, PyAny>,
        fans: &Bound<'py, PyAny>,
        runs: &Bound<'py, PyAny>,
        canonical: &Bound<'py, PyAny>,
        lattice: &Bound<'py, PyAny>,
        scale: &Bound<'py, PyAny>,
        hold_source: bool,
        iterations: usize,
        guard_rounds: usize,
        zero: &Bound<'py, PyAny>,
        names: &Bound<'py, PyAny>,
        frames: &Bound<'py, PyAny>,
        edge_faces: &Bound<'py, PyAny>,
        material: &Bound<'py, PyAny>,
        capture_mesh: bool,
        capture_uv: bool,
        sync: Option<&[u8]>,
        budget: (Option<u64>, [u64; 6]),
        tables: memlog::Tables<'py>,
        handle: bool,
        readers: bool,
    ) -> PyResult<shaped_tail::TailAnswer<'py>> {
        let silhouette = materialize_hot::SilhouetteArgs { polygons, cycles, positions, points, facts, regions, cut_pairs, mark, lattice_alpha, uv_slide, chord, reverse, free };
        let args = shaped_tail::TailArgs {
            silhouette, vertex_cycles, fans, runs, canonical, lattice, scale, hold_source, iterations, guard_rounds, zero, names, frames, edge_faces, material,
            capture_mesh, capture_uv, handle, readers: handle && readers,
        };
        let outcome = self.hot.shaped_tail(py, &mut self.inner, &args, sync, budget, &tables);
        if outcome.as_ref().map_or(true, |answer| refusal::is_native_only(answer.1)) {
            self.reset_memory();
        }
        outcome
    }

    /// `source_lift.lift_source_vertices` then `source_lift.settle_emitted_faces` (see `materialize_hot.rs`): the answer of `w1_exact_mesh` with `(lift, faces)` as the result.
    #[allow(clippy::too_many_arguments)]
    fn hot_source_lift<'py>(
        &mut self,
        py: Python<'py>,
        positions: &Bound<'py, PyAny>,
        triangles: &Bound<'py, PyAny>,
        host_positions: &Bound<'py, PyAny>,
        step: &Bound<'py, PyAny>,
        mark: &str,
        polygons: &Bound<'py, PyAny>,
        points: &Bound<'py, PyAny>,
        reverse: bool,
        sync: Option<&[u8]>,
        budget: Option<(Option<u64>, [u64; 6])>,
        tables: memlog::Tables<'py>,
    ) -> PyResult<materialize_hot::Answer<'py>> {
        let args = materialize_hot::SourceLiftArgs { positions, triangles, host_positions, step, mark, polygons, points, reverse };
        let outcome = self.hot.source_lift(py, &mut self.inner, &args, sync, budget, &tables);
        if outcome.as_ref().map_or(true, |answer| refusal::is_native_only(answer.1)) {
            self.reset_memory();
        }
        outcome
    }

    /// `verify_silhouette` of the Rust law on a result in the native form (see `materialize_hot.rs`): a tuple of violation names, or `None` (not carried).
    #[allow(clippy::too_many_arguments)]
    fn hot_verify<'py>(
        &mut self,
        py: Python<'py>,
        polygons: &Bound<'py, PyAny>,
        cycles: &Bound<'py, PyAny>,
        positions: &Bound<'py, PyAny>,
        points: &Bound<'py, PyAny>,
        facts: &Bound<'py, PyAny>,
        regions: &Bound<'py, PyAny>,
        cut_pairs: &Bound<'py, PyAny>,
        mark: &str,
        lattice_alpha: &Bound<'py, PyAny>,
        uv_slide: &Bound<'py, PyAny>,
        chord: &Bound<'py, PyAny>,
        reverse: bool,
        free: &Bound<'py, PyAny>,
        result: &Bound<'py, PyAny>,
    ) -> PyResult<Option<Vec<&'static str>>> {
        let args = materialize_hot::SilhouetteArgs { polygons, cycles, positions, points, facts, regions, cut_pairs, mark, lattice_alpha, uv_slide, chord, reverse, free };
        self.hot.verify(py, &args, result)
    }

    /// Binds `ids.OpaqueId`, `enum.Enum`, `decimal.Decimal` and the shim's plan of a record class (`canonical_json.rs`).
    fn bind_canonical(&mut self, py: Python<'_>, opaque: &Bound<'_, pyo3::types::PyType>, enumeration: &Bound<'_, pyo3::types::PyType>, decimal: &Bound<'_, pyo3::types::PyType>, plan: &Bound<'_, PyAny>) {
        self.canonical.bind(py, opaque, enumeration, decimal, plan)
    }

    /// `codec.canonical_json_bytes(value)` under a Decimal context of `precision` digits: `(True, bytes)` or `(False, why the port declined)`.
    fn canonical_json<'py>(&mut self, py: Python<'py>, value: &Bound<'py, PyAny>, precision: usize) -> PyResult<(bool, Bound<'py, PyAny>)> {
        self.canonical.encode(py, value, precision)
    }

    /// `parametric._side_inputs` (`side_cut.rs`, SIDE_CUT_NATIVE_V1): `(points, cycles, facts)` of a side cut of the drag certificate, or `None` (declined).
    #[allow(clippy::too_many_arguments)]
    fn side_inputs<'py>(
        &self,
        py: Python<'py>,
        points_before: &Bound<'py, PyAny>,
        cycles_before: &Bound<'py, PyAny>,
        facts_before: &Bound<'py, PyAny>,
        key_slope: &Bound<'py, PyAny>,
        fact_slope: &Bound<'py, PyAny>,
        shift: &Bound<'py, PyAny>,
    ) -> PyResult<Option<Bound<'py, PyTuple>>> {
        self.hot.side_inputs(py, points_before, cycles_before, facts_before, key_slope, fact_slope, shift)
    }

    /// `parametric._clip_slope_values` (`side_cut.rs`, SIDE_CUT_NATIVE_V1) on the `points` and `snapped` of the three cuts: `(status, point_slopes, fact_slopes)`, or
    /// `None` (declined); status 1 and 2 are the oracle's refusals `PARAM_CLIP_NODE` and `PARAM_CLIP_FACT`.
    #[allow(clippy::too_many_arguments)]
    fn clip_slope_values<'py>(
        &self,
        py: Python<'py>,
        cut_points: &Bound<'py, PyAny>,
        up_points: &Bound<'py, PyAny>,
        down_points: &Bound<'py, PyAny>,
        cut_snapped: &Bound<'py, PyAny>,
        up_snapped: &Bound<'py, PyAny>,
        down_snapped: &Bound<'py, PyAny>,
        facts_before: &Bound<'py, PyAny>,
        facts_after: &Bound<'py, PyAny>,
        facts_up: &Bound<'py, PyAny>,
        facts_down: &Bound<'py, PyAny>,
        delta: &Bound<'py, PyAny>,
    ) -> PyResult<Option<side_cut::Slopes<'py>>> {
        self.hot.clip_slope_values(py, [cut_points, up_points, down_points, cut_snapped, up_snapped, down_snapped], facts_before, facts_after, facts_up, facts_down, delta)
    }

    /// The side cuts of the drag certificate in one call (`certificate.rs`, CERTIFICATE_SIDE_CUTS_NATIVE_V1): `(status, detail, point slopes, fact slopes, sign-counter deltas,
    /// changed-tables bits, (read, compute, build, memory log) nanoseconds, attempts)`. Status 12 is a decline of the port: nothing of the call is applied and the session's
    /// mirror is reset, so the caller runs the Python chain on the same state. Needs `bind_clip`, `bind_w1` and `bind_hot`.
    #[allow(clippy::too_many_arguments)]
    fn certificate_side_slopes<'py>(
        &mut self,
        py: Python<'py>,
        triangles: &Bound<'py, PyAny>,
        points_before: &Bound<'py, PyAny>,
        cycles: &Bound<'py, PyAny>,
        facts_before: &Bound<'py, PyAny>,
        key_slope: &Bound<'py, PyAny>,
        fact_slope: &Bound<'py, PyAny>,
        frame_faces: &Bound<'py, PyAny>,
        regions: &Bound<'py, PyAny>,
        fans: &Bound<'py, PyAny>,
        flows: &Bound<'py, PyAny>,
        polygons: &Bound<'py, PyAny>,
        law: u8,
        by_faces: bool,
        inert: &Bound<'py, PyAny>,
        table: &Bound<'py, PyAny>,
        lattice_alpha: &Bound<'py, PyAny>,
        scale: &Bound<'py, PyAny>,
        step: &Bound<'py, PyAny>,
        attempts: u32,
        cut: &Bound<'py, PyAny>,
        facts_after: &Bound<'py, PyAny>,
        chord: Option<&Bound<'py, PyAny>>,
        sync: Option<&[u8]>,
        tables: memlog::Tables<'py>,
    ) -> PyResult<certificate::Answer<'py>> {
        let forced = self.forced.take();
        let args = certificate::SideArgs {
            triangles, points_before, cycles, facts_before, key_slope, fact_slope, frame_faces, regions, fans, flows, polygons, law, by_faces, inert, table, lattice_alpha, scale, step,
            attempts, cut, facts_after, chord,
        };
        let outcome = certificate::side_slopes(py, &mut self.inner, &mut self.clip, &mut self.w1, &args, sync, &tables, forced);
        if outcome.as_ref().map_or(true, |answer| answer.0 == certificate::STATUS_DECLINED) {
            self.reset_memory();
        }
        outcome
    }
    /// The certificate after the slopes of the facts in one call (`certificate.rs`, CERTIFICATE_CORE_NATIVE_V1): the side cuts when `side` is given (the arguments of
    /// `certificate_side_slopes` from `points_before` to `facts_after`, as a tuple), then the arrays of the batch. `(status, detail, (position slopes, loop slopes, limits, floors)
    /// float64 bytes, normal rate, (vertices, loops, moving, clip node slopes, clip fact slopes), sign-counter deltas, changed-tables bits, nanoseconds, attempts, clip nodes)`;
    /// status 12 is a decline of the port (nothing applied, the session's mirror reset). `clip nodes` (CERTIFICATE_SURFACE_MEMO_V1): with `nodes`, `{vertex key: (slope x,
    /// slope y)}` of the clip as `SqrtSumV1` once the slopes were reached (the shim keeps the slope source as the oracle's positions loop does), else `None`.
    #[allow(clippy::too_many_arguments)]
    fn certificate_core<'py>(
        &mut self,
        py: Python<'py>,
        triangles: &Bound<'py, PyAny>,
        side: Option<Bound<'py, PyTuple>>,
        vertices: &Bound<'py, PyAny>,
        faces: &Bound<'py, PyAny>,
        points_after: &Bound<'py, PyAny>,
        key_slope: &Bound<'py, PyAny>,
        lifted_names: &Bound<'py, PyAny>,
        reach: &Bound<'py, PyAny>,
        window: (f64, f64),
        developable: bool,
        scale: &Bound<'py, PyAny>,
        fact_floats: &Bound<'py, PyAny>,
        sync: Option<&[u8]>,
        tables: memlog::Tables<'py>,
        nodes: bool,
    ) -> PyResult<certificate::CoreAnswer<'py>> {
        let forced = self.forced.take();
        let items: Option<Vec<Bound<'py, PyAny>>> = match &side {
            Some(tuple) if tuple.len() == 20 || tuple.len() == 21 => Some(tuple.iter().collect()),
            Some(_) => return Err(PyValueError::new_err("certificate_core: `side` is the 20 arguments of the side cuts and the optional chord budget")),
            None => None,
        };
        let side_args = match &items {
            Some(item) => Some(certificate::SideArgs {
                triangles,
                points_before: &item[0],
                cycles: &item[1],
                facts_before: &item[2],
                key_slope: &item[3],
                fact_slope: &item[4],
                frame_faces: &item[5],
                regions: &item[6],
                fans: &item[7],
                flows: &item[8],
                polygons: &item[9],
                law: item[10].extract::<u8>()?,
                by_faces: item[11].extract::<bool>()?,
                inert: &item[12],
                table: &item[13],
                lattice_alpha: &item[14],
                scale: &item[15],
                step: &item[16],
                attempts: item[17].extract::<u32>()?,
                cut: &item[18],
                facts_after: &item[19],
                chord: item.get(20),
            }),
            None => None,
        };
        let handle = vertices.cast::<batch_handle::BatchHandle>().ok().map(|found| found.get());
        let array_args = certificate::ArrayArgs { vertices, faces, handle, points_after, key_slope, lifted_names, reach, window, developable, scale, fact_floats };
        let outcome = certificate::core(py, &mut self.inner, &mut self.clip, &mut self.w1, triangles, side_args.as_ref(), &array_args, sync, &tables, forced, nodes);
        if outcome.as_ref().map_or(true, |answer| answer.0 == certificate::STATUS_DECLINED) {
            self.reset_memory();
        }
        outcome
    }
    /// The certificate of a flat domain after the slopes of the facts (`certificate.rs`, CERTIFICATE_FLAT_NATIVE_V1): the arrays of the batch with the position slopes of the
    /// exact plane (`basis_a`, `basis_b`: three `Fraction` each). The answer has the shape of `certificate_core`'s; nothing touches the memory, so there is no sync and a decline
    /// (status 12) leaves the session as it was.
    #[allow(clippy::too_many_arguments)]
    fn certificate_flat<'py>(
        &mut self,
        py: Python<'py>,
        basis_a: &Bound<'py, PyAny>,
        basis_b: &Bound<'py, PyAny>,
        vertices: &Bound<'py, PyAny>,
        faces: &Bound<'py, PyAny>,
        points_after: &Bound<'py, PyAny>,
        key_slope: &Bound<'py, PyAny>,
        reach: &Bound<'py, PyAny>,
        window: (f64, f64),
        scale: &Bound<'py, PyAny>,
        fact_floats: &Bound<'py, PyAny>,
    ) -> PyResult<certificate::CoreAnswer<'py>> {
        let forced = self.forced.take();
        let lifted_names = PyDict::new(py);
        let handle = vertices.cast::<batch_handle::BatchHandle>().ok().map(|found| found.get());
        let array_args = certificate::ArrayArgs { vertices, faces, handle, points_after, key_slope, lifted_names: lifted_names.as_any(), reach, window, developable: false, scale, fact_floats };
        certificate::flat(py, self.clip.pool()?, basis_a, basis_b, &array_args, forced)
    }
    /// Binds `fractions.Fraction`, `enum.Enum` and the shim's function of the field names of a dataclass (`memo_key.rs`).
    fn bind_memo_key(&mut self, py: Python<'_>, fraction: &Bound<'_, pyo3::types::PyType>, enumeration: &Bound<'_, pyo3::types::PyType>, fields: &Bound<'_, PyAny>) {
        self.memo_key.bind(py, fraction, enumeration, fields)
    }

    /// `clip_memo.clip_key`: `(True, hexdigest)` of `prefix` and the records of `policy`, `triangles` and every argument in `inputs`, or `(False, why the port declined)`.
    fn clip_memo_key<'py>(&mut self, py: Python<'py>, prefix: &str, policy: &Bound<'py, PyAny>, triangles: &Bound<'py, PyAny>, inputs: &Bound<'py, pyo3::types::PyDict>) -> PyResult<(bool, Bound<'py, PyAny>)> {
        self.memo_key.key(py, prefix, policy, triangles, inputs)
    }

    /// Hands the class table of the ASSEMBLE entry point over (`(name, class, field names)` rows, `decimal.Decimal`, the default metric space of `LocalCoordinateV1`).
    fn bind_assemble(&mut self, py: Python<'_>, table: &Bound<'_, PyAny>, decimal: &Bound<'_, PyAny>, metric_space: &Bound<'_, PyAny>) -> PyResult<()> {
        self.hot.bind_assemble(py, table, decimal, metric_space, self.slots)
    }

    /// `assemble.assemble_batch` but its diagnostics, contract versions and the batch itself (see `assemble_hot.rs`): `(True, records)` or `(False, why the port declined)`.
    #[allow(clippy::too_many_arguments)]
    fn hot_assemble<'py>(
        &self,
        py: Python<'py>,
        frames: &Bound<'py, PyAny>,
        edge_faces: &Bound<'py, PyAny>,
        cycles: &Bound<'py, PyAny>,
        vertex_cycles: &Bound<'py, PyAny>,
        positions: &Bound<'py, PyAny>,
        polygons: &Bound<'py, PyAny>,
        facts: &Bound<'py, PyAny>,
        merged: &Bound<'py, PyAny>,
        chains: &Bound<'py, PyAny>,
        cut_pairs: &Bound<'py, PyAny>,
        mark: &str,
        lattice_alpha: &Bound<'py, PyAny>,
        scale: &Bound<'py, PyAny>,
        material: &Bound<'py, PyAny>,
        capture_mesh: bool,
    ) -> PyResult<(bool, Bound<'py, PyAny>)> {
        let args = assemble_hot::AssembleArgs { frames, edge_faces, cycles, vertex_cycles, positions, polygons, facts, merged, chains, cut_pairs, mark, lattice_alpha, scale, material, capture_mesh };
        Ok(match self.hot.assemble(py, &args)? {
            Ok(records) => (true, records),
            Err(why) => (false, PyString::new(py, &why).into_any()),
        })
    }

    /// `coverage_template.instantiate` past its checks and before its price (see `materialize_hot.rs`): `(True, (faces, total))` or `(False, why the port declined)`.
    #[allow(clippy::too_many_arguments)]
    fn hot_instantiate<'py>(
        &mut self,
        py: Python<'py>,
        template: &Bound<'py, PyAny>,
        partition: &Bound<'py, PyAny>,
        alpha: &Bound<'py, PyAny>,
        behind: &Bound<'py, PyAny>,
        ahead: &Bound<'py, PyAny>,
        cut: &Bound<'py, PyAny>,
    ) -> PyResult<(bool, Bound<'py, PyAny>)> {
        Ok(match self.hot.instantiate(py, &mut self.inner.products, template, partition, alpha, [behind, ahead, cut])? {
            Ok(found) => (true, found.into_any()),
            Err(why) => (false, PyString::new(py, &why).into_any()),
        })
    }

    /// `parametric.key_slopes_of` past its region loop (see `materialize_hot.rs`): `(True, {key: slope or None})` or `(False, why the port declined)`.
    fn hot_key_slopes<'py>(&self, py: Python<'py>, pairs: &Bound<'py, PyAny>, points: &Bound<'py, PyAny>, cut: &Bound<'py, PyAny>) -> PyResult<(bool, Bound<'py, PyAny>)> {
        Ok(match self.hot.key_slopes(py, pairs, points, cut)? {
            Ok(found) => (true, found.into_any()),
            Err(why) => (false, PyString::new(py, &why).into_any()),
        })
    }

    /// `{key: PlaneLiftV1(origin, basis_a, basis_b, scale).lift(point)}` of a dict of chart points; `None`: the port does not carry the input (the shim runs the oracle).
    fn hot_plane_lift<'py>(&self, py: Python<'py>, points: &Bound<'py, PyAny>, origin: &Bound<'py, PyAny>, basis_a: &Bound<'py, PyAny>, basis_b: &Bound<'py, PyAny>, scale: &Bound<'py, PyAny>) -> PyResult<Option<Bound<'py, PyDict>>> {
        self.hot.plane_lift(py, points, origin, basis_a, basis_b, scale)
    }

    /// `uv_straighten.map_straight_uv` whole (STRAIGHT_UV_NATIVE_V1, see `straight_uv.rs`): `(True, (values, forms, counters))` or `(False, why the port declined)`.
    #[allow(clippy::too_many_arguments)]
    fn hot_straight_uv<'py>(
        &self,
        py: Python<'py>,
        regions: &Bound<'py, PyAny>,
        fans: &Bound<'py, PyAny>,
        runs: &Bound<'py, PyAny>,
        canonical: &Bound<'py, PyAny>,
        rings: &Bound<'py, PyAny>,
        points: &Bound<'py, PyAny>,
        facts: &Bound<'py, PyAny>,
        final_facts: &Bound<'py, PyAny>,
        positions: &Bound<'py, PyAny>,
        scale: &Bound<'py, PyAny>,
        hold_source: bool,
        iterations: usize,
        guard_rounds: usize,
        zero: &Bound<'py, PyAny>,
        names: &Bound<'py, PyAny>,
    ) -> PyResult<(bool, Bound<'py, PyAny>)> {
        let args = straight_uv::StraightArgs {
            regions, fans, runs, canonical, rings, points, facts, final_facts, positions, scale, hold_source, iterations, guard_rounds, zero, names,
        };
        Ok(match self.hot.straight_uv(py, &args)? {
            Ok(found) => (true, found.into_any()),
            Err(why) => (false, PyString::new(py, &why).into_any()),
        })
    }

    /// `parametric._fact_slopes_of` with `_fact_floats` (FACT_SLOPES_NATIVE_V1, see `fact_slopes.rs`): `(0, (found, floats))`, `(1, (kind, region, key))` of the
    /// reference's refusal, or `(2, why the port declined)`.
    #[allow(clippy::too_many_arguments)]
    fn hot_fact_slopes<'py>(
        &self,
        py: Python<'py>,
        regions: &Bound<'py, PyAny>,
        fans: &Bound<'py, PyAny>,
        run_ids: &Bound<'py, PyAny>,
        run_objects: &Bound<'py, PyAny>,
        line_objects: &Bound<'py, PyAny>,
        root_numbers: &Bound<'py, PyAny>,
        runs: &Bound<'py, PyAny>,
        lines: &Bound<'py, PyAny>,
        roots: &Bound<'py, PyAny>,
        cycles: &Bound<'py, PyAny>,
        key_slope: &Bound<'py, PyAny>,
        rungs: &Bound<'py, PyAny>,
        zero: &Bound<'py, PyAny>,
        zero_pair: &Bound<'py, PyAny>,
    ) -> PyResult<(u8, Bound<'py, PyAny>)> {
        let args = fact_slopes::FactArgs { regions, fans, run_ids, run_objects, line_objects, root_numbers, runs, lines, roots, cycles, key_slope, rungs, zero, zero_pair };
        Ok(match self.hot.fact_slopes(py, &args)? {
            Ok(Ok(found)) => (0, found.into_any()),
            Ok(Err((kind, region, key))) => (1, (kind, region, key).into_pyobject(py)?.into_any()),
            Err(why) => (2, PyString::new(py, &why).into_any()),
        })
    }

    /// `materialize.interval._build_table` (EVENT_TABLE_NATIVE_V1, see `event_table.rs`): `(0, number of the reference's refusal)`,
    /// `(1, (lo, hi, running_hi, vertex_events, clip_events, arrival_lo, arrival_hi, arrival_running_hi))`, or `(2, why the port declined)`.
    fn hot_event_table<'py>(&mut self, py: Python<'py>, regions: &Bound<'py, PyAny>, triangles: &Bound<'py, PyAny>, scale: &Bound<'py, PyAny>) -> PyResult<(u8, Bound<'py, PyAny>)> {
        Ok(match event_table::event_table(&mut self.coverage, py, regions, triangles, scale) {
            Ok(event_table::Answer::Refused(reason)) => (0, (reason as u8).into_pyobject(py)?.into_any()),
            Ok(event_table::Answer::Table(arrays)) => (1, arrays.into_any()),
            Err(why) => (2, PyString::new(py, &why).into_any()),
        })
    }

    /// Tables the W1 side keeps converted.
    fn w1_cache(&self) -> usize {
        self.w1.cache_size()
    }

    /// `(hits, conversions, evictions, kept, limit)` of the identity caches of the session, in this order: coverage partitions, coverage store records, W1 tables, clip planes
    /// (CACHE_LIMITS_BY_SCENE_V1, `identity_cache.rs`; counted over the life of the session).
    fn identity_cache_stats(&self) -> Vec<(u64, u64, u64, usize, usize)> {
        let [partitions, records] = self.coverage.identity_stats();
        vec![partitions, records, self.w1.identity_stats(), self.clip.identity_stats()]
    }

    /// How many W1 tables stay converted: one per preparation the process holds, so the host sizes it by the preparations its worker store holds
    /// (CACHE_LIMITS_BY_SCENE_V1). A cache has no answer to change; tables over a lowered limit go now, least recently used first.
    fn set_w1_table_limit(&mut self, limit: usize) {
        self.w1.set_table_limit(limit);
    }

    /// Drops every converted table of the W1 side.
    fn forget_w1(&mut self) {
        self.w1.forget();
    }

    /// Test-only: arms ONE refusal of the port (`unsupported` (a clip), `invalid_input`, `diverged`, `internal`, `panic`; `None` disarms) that the next whole operation
    /// takes AFTER it computed, instead of its own outcome: the call then has real effects (articles, counters, memory log, normal writes, store record, traces) that a refusal
    /// must not let reach the host. Consumed by the first `coverage_at` or `clip_geometry` that reaches its computation.
    fn force_refusal(&mut self, kind: Option<&str>) -> PyResult<()> {
        self.forced = kind.map(refusal::Forced::parse).transpose()?;
        Ok(())
    }

    /// `{slot class: raw access engaged}` of the two bound entry points (a debugging view: a layout the probe did not confirm is read through the
    /// attribute protocol, which is slower, not wrong).
    fn raw_layouts(&self) -> Vec<(&'static str, bool)> {
        let mut found = Vec::new();
        if let Some((fraction, sqrt_sum, face)) = self.coverage.raw_layouts() {
            found.extend([("coverage Fraction", fraction), ("coverage SqrtSumV1", sqrt_sum), ("FaceCoverageV1", face)]);
        }
        if let Some((fraction, sqrt_sum, point)) = self.clip.raw_layouts() {
            found.extend([("clip Fraction", fraction), ("clip SqrtSumV1", sqrt_sum), ("LocalPoint3V1", point)]);
        }
        if let Some((fraction, sqrt_sum)) = self.w1.raw_layouts() {
            found.extend([("W1 Fraction", fraction), ("W1 SqrtSumV1", sqrt_sum)]);
        }
        found
    }

    /// `{result class: raw access engaged}` of `build_skeleton` (a layout the probe did not confirm is built through the attribute protocol, which is slower, not wrong).
    fn skeleton_raw_layouts(&self) -> Vec<(&'static str, bool)> {
        match self.skeleton.raw_layouts() {
            Some([skeleton, node, time, point, obligation]) => vec![("SkeletonV1", skeleton), ("SkeletonNodeV1", node), ("EventTimeV1", time), ("EventPointV1", point), ("ProofObligationV1", obligation)],
            None => Vec::new(),
        }
    }

    /// Test-only: every slot of the result classes and of the inputs through the attribute protocol (the fallback of the raw access); the session's mode becomes `attr`.
    fn disable_raw(&mut self) {
        self.slots = pyobj::SlotMode::Attr;
        self.coverage.disable_raw();
        self.clip.disable_raw();
        self.skeleton.disable_raw();
        self.w1.disable_raw();
        self.hot.disable_raw();
        self.hot.disable_assemble_raw();
    }

    /// `raw`, `attr` or `auto`: how this session reads and writes the slots of the bound classes.
    fn slot_mode(&self) -> &'static str {
        self.slots.name()
    }

    /// Test-only: a `Fraction` (`sum` false) or a `SqrtSumV1` (`sum` true) through the conversions of the boundary and back (needs `bind_coverage`).
    fn round_trip<'py>(&self, py: Python<'py>, value: &Bound<'py, PyAny>, sum: bool) -> PyResult<Bound<'py, PyAny>> {
        self.coverage.round_trip(py, value, sum)
    }

    /// Planes the clip side keeps converted.
    fn clip_cache(&self) -> usize {
        self.clip.cache_size()
    }

    /// Drops every converted plane and every cross-call result.
    fn forget_clip(&mut self) {
        self.clip.forget();
    }

    /// Switches the clip's cross-call cache on or off (a harness knob: the answers and the cost do not depend on it).
    fn set_clip_warm_enabled(&mut self, enabled: bool) {
        self.clip.set_warm_enabled(enabled);
    }

    /// Drops the clip's cross-call results; the converted planes stay.
    fn clear_clip_warm(&mut self) {
        self.clip.clear_warm();
    }

    /// Test knob: the size at which the clip's cross-call cache drops everything.
    fn set_clip_warm_limit(&mut self, limit: usize) {
        self.clip.set_warm_limit(limit);
    }

    /// `(crossing hits, crossings stored, crossing entries, value hits, lift hits)` of the clip's cross-call cache of exact results.
    fn clip_warm_stats(&self) -> (u64, u64, usize, u64, u64) {
        self.clip.warm_stats()
    }

    /// Lengths of the mirrored tables: registry, factorizations, squarefree splits, supports.
    fn lengths(&self) -> (usize, usize, usize, usize) {
        self.inner.memory.lengths()
    }

    /// Back to the empty session (the host reloads its tables on the next call).
    fn clear(&mut self) {
        self.reset_memory();
    }

    /// Whether the host's four tables are, entry by entry and in order, the very objects the session's mirror saw after the last call (`view.rs`); `false` is "not
    /// provably unchanged": the shim then compares the tables with `view_lists` as it always did.
    fn view_matches(&self, primes: &Bound<'_, PyList>, factorization: &Bound<'_, PyDict>, squarefree: &Bound<'_, PyDict>, support: &Bound<'_, PyDict>) -> bool {
        self.view.matches(primes, [factorization, squarefree, support])
    }

    /// Takes the view of the tables in `mask` (1 registry, 2 factorizations, 4 squarefree splits, 8 supports) from the host's tables as they are now.
    fn view_capture(&mut self, py: Python<'_>, primes: &Bound<'_, PyList>, factorization: &Bound<'_, PyDict>, squarefree: &Bound<'_, PyDict>, support: &Bound<'_, PyDict>, mask: u8) {
        self.view.capture(py, primes, [factorization, squarefree, support], mask);
    }

    /// The view as lists: `(primes, (factorization keys, values), (squarefree keys, values), (support keys, values))`.
    fn view_lists<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyTuple>> {
        self.view.lists(py)
    }
}

impl Session {
    /// The mirror and the view of the host's tables forgotten together: the host reloads its tables on the next call.
    fn reset_memory(&mut self) {
        self.inner = cftuv_core::session::Session::new();
        self.view = view::View::default();
    }
}

pub(crate) fn panic_message(panic: &Box<dyn std::any::Any + Send>) -> String {
    if let Some(text) = panic.downcast_ref::<&str>() {
        (*text).to_string()
    } else if let Some(text) = panic.downcast_ref::<String>() {
        text.clone()
    } else {
        "non-text panic payload".to_string()
    }
}

#[pymodule]
fn _core(module: &Bound<'_, PyModule>) -> PyResult<()> {
    module.add_function(wrap_pyfunction!(bevel::bevel_faces_v1, module)?)?;
    module.add_function(wrap_pyfunction!(hotspot::strip_groups_v1, module)?)?;
    module.add_function(wrap_pyfunction!(hotspot::corner_plan_v1, module)?)?;
    module.add("DOMAIN_SOURCE_PLAN_SCHEMA", 2)?;
    module.add("DOMAIN_PREPARATION_SCHEMA", 1)?;
    module.add("REGION_BRIDGE_SCHEMA", 1)?;
    module.add("FACE_PARTITION_SCHEMA", 1)?;
    module.add_class::<region_bridge::OwnedRegionBridge>()?;
    module.add("EVALUATION_GEOMETRY_SCHEMA", 1)?;
    module.add("SUPPORT_DIRECTIONS_SCHEMA", 1)?;
    module.add("ANGULAR_FAN_SCHEMA", 1)?;
    // 2: a strict evaluation subturn-count lift carries its turn witness (EVALUATION_SUBTURN_LIFT_NATIVE_V1); 1 knows no `lift` field.
    module.add("BINDING_REASONS_SCHEMA", 2)?;
    module.add("ARRIVAL_LAWS_SCHEMA", 1)?;
    module.add("RESIDENT_FAN_SCHEMA", 1)?;
    // DENSITY_BINDINGS_NATIVE_V1: `OwnedAngularFan.density_bindings` answers the Density binding check of a principal fan or names why the reference decides
    // schema 2: it yields where a square root of the reference's projection meets SymPy's Fermat step (a wheel of schema 1 does not, and is not asked)
    module.add("DENSITY_BINDINGS_SCHEMA", 2)?;
    module.add_function(wrap_pyfunction!(domain_preparation::synthetic_principal_fan, module)?)?;
    // RESOLVE_ALPHAS_NATIVE_V1: `OwnedDomain.resolve_alphas` answers the owner path of the effective-alpha resolver whole
    module.add("RESOLVE_ALPHAS_SCHEMA", 1)?;
    // TEMPLATE_RECORD_NATIVE_V1, schema 2: `recorded_template(partition, alpha, after)` reads only a record of a call after the serial `after`
    module.add("TEMPLATE_RECORD_SCHEMA", 2)?;
    // CERTIFICATE_FLAT_NATIVE_V1: `Session.certificate_flat` answers the drag certificate of a flat domain (`PlaneLiftV1`) after the slopes of the facts
    module.add("CERTIFICATE_FLAT_SCHEMA", 1)?;
    // CERTIFICATE_SURFACE_MEMO_V1: `certificate_core(..., nodes=true)` also returns the clip nodes' slopes, so a bound surface leads its slope source as the oracle's loop
    module.add("CERTIFICATE_SURFACE_MEMO_SCHEMA", 1)?;
    // STRAIGHT_UV_NATIVE_V1: `Session.hot_straight_uv` answers `uv_straighten.map_straight_uv` whole (the unknowns, the unfold, the numerators, the measures)
    module.add("STRAIGHT_UV_SCHEMA", 1)?;
    // SHAPED_TAIL_NATIVE_V1: `Session.hot_shaped_tail` answers the tail of `domain._assemble` (`_staged_tail`: the silhouette pass, the straight UV, the frozen
    // pass, the records) in one call
    module.add("SHAPED_TAIL_SCHEMA", 1)?;
    // FACT_SLOPES_NATIVE_V1: `Session.hot_fact_slopes` answers `parametric._fact_slopes_of` with `_fact_floats` (the slopes of the facts before the cut)
    module.add("FACT_SLOPES_SCHEMA", 1)?;
    module.add("EVENT_TABLE_SCHEMA", 1)?;
    // COVERED_REGIONS_NATIVE_V1: `Session.w1_covered_regions` answers `domain._covered_regions` (the match, the merge of one chain on one line, the area check) whole
    module.add("COVERED_REGIONS_SCHEMA", 1)?;
    // STATION_FLOWS_NATIVE_V1: `Session.w1_station_flows` answers `stations._flow_tables` (the order of the edges, the steps, the radicals, the runs and records) whole
    module.add("STATION_FLOWS_SCHEMA", 1)?;
    // STATION_RADICALS_NATIVE_V1: a cost script that stops at its first failure (`OPTION_STOP_AT_FAILURE`), read by `cftuv_native.radicals`
    module.add("STATION_RADICALS_SCHEMA", 1)?;
    module.add_class::<domain_preparation::OwnedAngularFan>()?;
    module.add("DENSITY_CORNER_SCHEMA", 1)?;
    module.add_class::<domain_preparation::OwnedDensityCorner>()?;
    module.add_class::<domain_preparation::OwnedSources>()?;
    module.add_class::<domain_preparation::OwnedDomain>()?;
    module.add_function(wrap_pyfunction!(domain_preparation::prepare_domain_sources_v1, module)?)?;
    module.add_function(wrap_pyfunction!(domain_preparation::resolve_alphas_unit_covector, module)?)?;
    // DENSITY_TURN_CERTIFIED_V1: the angle certificate of a Density-bounded domain (`density_turn_certified`) proves its two signs or names why the reference decides
    module.add("DENSITY_TURN_SCHEMA", 1)?;
    module.add_function(wrap_pyfunction!(domain_preparation::density_turn_certified, module)?)?;
    // the slot mode is read ONCE, here: an unknown `CFTUV_NATIVE_SLOTS` is a named refusal and the extension does not import
    pyobj::init_process_mode()?;
    module.add_function(wrap_pyfunction!(cold_reply::pack_cold_reply_v1, module)?)?;
    module.add_function(wrap_pyfunction!(cold_reply::unpack_cold_reply_v1, module)?)?;
    // PREPARED_DOMAIN_WIRE_V1: the worker encodes one prepared domain (`cftuv-prepared`), Rust decodes it with no Python object; schema 2 writes the
    // MATERIALIZE section (PREPARED_DOMAIN_WIRE_MATERIALIZE_V1), and a host of another schema finds no wire module (`PREPARED_WIRE_NATIVE_UNAVAILABLE`)
    // 5: the surface lift in the MATERIALIZE section (SURFACE_LIFT_ON_WIRE_V1), 6: its notes, 7: the station table's memory (STATIONS_MEMORY_ON_WIRE_V1)
    // 8: the refusal wire of a preparation PREPARE refused (PREPARED_WIRE_REFUSAL_V1)
    // 9: the opposition judge's facts in the MATERIALIZE section, schema 8 (OPPOSITION_FACTS_ON_WIRE_V1)
    module.add("PREPARED_WIRE_SCHEMA", 9)?;
    module.add_class::<prepared_wire::PreparedWire>()?;
    module.add_function(wrap_pyfunction!(prepared_wire::prepared_wire_encode_v1, module)?)?;
    module.add_function(wrap_pyfunction!(prepared_wire::prepared_wire_refusal_encode_v1, module)?)?;
    module.add_function(wrap_pyfunction!(prepared_wire::prepared_wire_refusal_decode_v1, module)?)?;
    module.add_function(wrap_pyfunction!(prepared_wire::prepared_wire_decode_v1, module)?)?;
    module.add_function(wrap_pyfunction!(prepared_wire::prepared_wire_decode_all_v1, module)?)?;
    // the admission judges over a MATERIALIZE admission row and the names they read (test seams of PREPARED_DOMAIN_WIRE_MATERIALIZE_V1)
    module.add_function(wrap_pyfunction!(tick_admit::tick_admit_v1, module)?)?;
    module.add_function(wrap_pyfunction!(tick_admit::tick_admit_known_values, module)?)?;
    module.add_function(wrap_pyfunction!(tick_admit::tick_opposition_judge_v1, module)?)?;
    // TICK_DOMAIN_NATIVE_V1: one domain's drag tick as one crossing over its wire (cftuv-tick); a decline hands the domain to the reference
    module.add("TICK_DOMAIN_SCHEMA", tick_domain::TICK_DOMAIN_SCHEMA)?;
    module.add("ENGINE_SESSION_SCHEMA", 1)?;
    module.add_class::<engine_session::EngineSessionV1>()?;
    module.add_class::<playback::PlaybackV1>()?;
    module.add_class::<commit_store::CommitRecordV1>()?;
    module.add_class::<tick_domain::TickDomain>()?;
    module.add_function(wrap_pyfunction!(tick_domain::tick_domain_open_v1, module)?)?;
    module.add_function(wrap_pyfunction!(tick_domain::tick_domain_known_values, module)?)?;
    module.add_function(wrap_pyfunction!(tick_domain::tick_certificate_ordered_v1, module)?)?;
    module.add_function(wrap_pyfunction!(tick_domain::tick_certificate_order_v1, module)?)?;
    // TICK_BATCH_THREADS_V1: the ticks of every domain of a frame as one crossing, on a dedicated pool of threads
    module.add("TICK_BATCH_SCHEMA", tick_batch::TICK_BATCH_SCHEMA)?;
    module.add_function(wrap_pyfunction!(tick_batch::tick_batch_v1, module)?)?;
    module.add_function(wrap_pyfunction!(tick_batch::tick_commit_batch_v1, module)?)?;
    module.add_function(wrap_pyfunction!(tick_batch::tick_coverage_batch_v1, module)?)?;
    // THREAD-1a2: the run's cancel flag read without the GIL; the run's policy declined before anything is opened
    module.add_class::<tick_batch::TickCancelV1>()?;
    module.add_function(wrap_pyfunction!(tick_batch::tick_policy_decline_v1, module)?)?;
    // TICK_ANSWERS_KEPT_V1 (THREAD-1b, slice 1b-2): a frame's tick answers kept in Rust under the frame's tag
    module.add("TICK_FRAME_SCHEMA", tick_frame::TICK_FRAME_SCHEMA)?;
    module.add_class::<tick_frame::TickFrameV1>()?;
    module.add_class::<tick_frame::TickAnswerV1>()?;
    // TICK_SETTLE_NATIVE_V1 (DRAG-FULL, part 1): the lean results of a frame's kept answers read in one call (`envelope_tick_domain._read_answer`)
    module.add("TICK_SETTLE_SCHEMA", tick_settle::TICK_SETTLE_SCHEMA)?;
    module.add_function(wrap_pyfunction!(tick_settle::tick_settle_v1, module)?)?;
    // DRAG_FRAME_FAST_LANE_V1 (DRAG-FULL part 2b): a steady lean frame's batch and settle over the handles the frame holds, in one call
    module.add("DRAG_FRAME_SCHEMA", drag_frame::DRAG_FRAME_SCHEMA)?;
    module.add_class::<drag_frame::DragFrameV1>()?;
    // FRAME_TALLY_NATIVE_V1 (DRAG-FULL, part 1): the tail's walks over a frame's results (`_record_lean_counters`, `backend_summary`)
    module.add("FRAME_TALLY_SCHEMA", frame_tally::FRAME_TALLY_SCHEMA)?;
    module.add_function(wrap_pyfunction!(frame_tally::lean_counter_totals_v1, module)?)?;
    module.add_function(wrap_pyfunction!(frame_tally::backend_groups_v1, module)?)?;
    // RUN_TALLY_NATIVE_V1 (DRAG-FULL part 2c): the run's counters over its results (`_record_run_counters`) in one pass
    module.add_function(wrap_pyfunction!(frame_tally::run_counter_totals_v1, module)?)?;
    module.add_function(wrap_pyfunction!(version, module)?)?;
    module.add_function(wrap_pyfunction!(process_slot_mode, module)?)?;
    module.add_function(wrap_pyfunction!(slot_counters, module)?)?;
    module.add_function(wrap_pyfunction!(reset_slot_counters, module)?)?;
    module.add_function(wrap_pyfunction!(run_number_ops, module)?)?;
    module.add_function(wrap_pyfunction!(build_domain_topology_v1, module)?)?;
    module.add_function(wrap_pyfunction!(compile_domain_sources_v1, module)?)?;
    module.add_function(wrap_pyfunction!(number_op_table, module)?)?;
    module.add_function(wrap_pyfunction!(int_round_trip, module)?)?;
    module.add_function(wrap_pyfunction!(source_digest, module)?)?;
    module.add_function(wrap_pyfunction!(tree_digest, module)?)?;
    module.add_function(wrap_pyfunction!(reference_digest, module)?)?;
    module.add_function(wrap_pyfunction!(tree_reference_digest, module)?)?;
    module.add_function(wrap_pyfunction!(refusal::oracle_statuses, module)?)?;
    module.add_function(wrap_pyfunction!(skeleton::skeleton_oracle_statuses, module)?)?;
    module.add_class::<Session>()?;
    module.add_function(wrap_pyfunction!(embedding::snap_embedding, module)?)?;
    module.add_class::<effective_alpha::AlphaFrame>()?;
    module.add_class::<snapshot_check::SnapshotCheck>()?;
    module.add_class::<chain_station::ChainStation>()?;
    module.add_class::<frame::FrameOp>()?;
    module.add_function(wrap_pyfunction!(effective_alpha::alpha_frame, module)?)?;
    module.add_function(wrap_pyfunction!(radical_v2::radical_v2_eval, module)?)?;
    module.add_function(wrap_pyfunction!(angular::angular_patch, module)?)?;
    module.add_function(wrap_pyfunction!(density::density_compute, module)?)?;
    module.add_function(wrap_pyfunction!(density::density_compute_with_memo, module)?)?;
    module.add_function(wrap_pyfunction!(density::density_last_timings, module)?)?;
    #[cfg(feature = "density-profile")]
    module.add_function(wrap_pyfunction!(density::density_phase_timings, module)?)?;
    module.add_function(wrap_pyfunction!(clip_seams::clip_seam_run, module)?)?;
    module.add_function(wrap_pyfunction!(clip_seams::clip_seam_table, module)?)?;
    module.add_function(wrap_pyfunction!(skeleton_seams::skeleton_seam_run, module)?)?;
    module.add_function(wrap_pyfunction!(skeleton_seams::skeleton_seam_table, module)?)?;
    module.add_function(wrap_pyfunction!(mesh_assembly::mesh_off_plane, module)?)?;
    module.add_function(wrap_pyfunction!(mesh_assembly::mesh_cross_seams, module)?)?;
    module.add_function(wrap_pyfunction!(mesh_assembly::mesh_half_edges, module)?)?;
    module.add_function(wrap_pyfunction!(mesh_assembly::mesh_weld, module)?)?;
    module.add_function(wrap_pyfunction!(mesh_assembly::mesh_reports, module)?)?;
    module.add_function(wrap_pyfunction!(mesh_assembly::mesh_assemble, module)?)?;
    // FRAME_MESH_V1 (THREAD-1b): the frame's mesh from tick answers (TICK_BUFFERS_V1, the view read in place) and views in one call
    module.add_function(wrap_pyfunction!(frame_mesh::frame_mesh_v1, module)?)?;
    module.add("FRAME_MESH_SCHEMA", frame_mesh::FRAME_MESH_SCHEMA)?;
    module.add_function(wrap_pyfunction!(splice::mesh_splice_weld, module)?)?;
    module.add_function(wrap_pyfunction!(splice::mesh_splice_rebuilt, module)?)?;
    module.add_function(wrap_pyfunction!(preview_model::preview_model_build, module)?)?;
    module.add_function(wrap_pyfunction!(preview_deviation::preview_deviation_errors, module)?)?;
    // PREVIEW_SAMPLE_ROWS_NATIVE_V1 (DRAG-FULL part 2d): the domain rows and origins of a preview sample in one call
    module.add("SAMPLE_ROWS_SCHEMA", sample_rows::SAMPLE_ROWS_SCHEMA)?;
    module.add_function(wrap_pyfunction!(sample_rows::preview_sample_rows_v1, module)?)?;
    // REBASED_VIEW_BYTES_V1 (DRAG-FULL part 2e): the served views of an incremental refresh moved by their certificates as bytes in one call
    module.add("REBASE_VIEWS_SCHEMA", rebase_views::REBASE_VIEWS_SCHEMA)?;
    module.add_function(wrap_pyfunction!(rebase_views::rebase_view_bytes, module)?)?;
    module.add("MESH_MATERIALIZATION_SCHEMA", 1)?;
    // BATCH_HANDLE_NATIVE_V1: Session.hot_shaped_tail(..., handle) answers a BatchHandle; batch_checks, domain_view_bytes and the certificate's arrays read its rows
    module.add("BATCH_HANDLE_SCHEMA", 1)?;
    // TAIL_READERS_NATIVE_V1: Session.hot_shaped_tail(..., handle, facts) answers (handle, facts): the counts, shape counters, sorted keys and mesh in the tail's crossing
    module.add("TAIL_READERS_SCHEMA", 1)?;
    module.add_class::<batch_handle::BatchHandle>()?;
    module.add_function(wrap_pyfunction!(domain_view::domain_view_bytes, module)?)?;
    module.add_function(wrap_pyfunction!(batch_checks::batch_checks, module)?)?;
    module.add_function(wrap_pyfunction!(graph_pack::graph_pack, module)?)?;
    module.add_function(wrap_pyfunction!(graph_pack::graph_unpack, module)?)?;
    module.add_function(wrap_pyfunction!(graph_facts::graph_facts, module)?)?;
    module.add("GRAPH_FACTS_SCHEMA", graph_facts::GRAPH_FACTS_SCHEMA)?;
    module.add_function(wrap_pyfunction!(content_key::content_key_digest, module)?)?;
    module.add("CONTENT_KEY_NATIVE_SCHEMA", content_key::CONTENT_KEY_NATIVE_SCHEMA)?;
    module.add_function(wrap_pyfunction!(unfold::unfold_u, module)?)?;
    module.add_function(wrap_pyfunction!(unfold::unfold_constants, module)?)?;
    Ok(())
}
