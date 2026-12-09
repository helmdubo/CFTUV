//! SHAPED_TAIL_NATIVE_V1: the tail of `domain._assemble` under `SILHOUETTE_TOPOLOGY_V1` and `UV_DIRECT_STRIP_V1` (`domain._staged_tail`) in ONE call:
//! the silhouette pass (`apply_silhouette`), `map_straight_uv` on the faces it leaves, the frozen pass that samples that UV on them (`_uniform_shaped`) and
//! the records of the batch (`assemble_batch`). Every table is read once and handed from stage to stage in native form: the keys, the facts and the chart
//! points of the pass are the ones the unfold reads, its exact UV numerators are the ones the frozen pass and the assembly read, and the faces, contours,
//! positions and facts the pass leaves (`SilhouetteV1`) are never built as Python objects.
//!
//! SHAPED_TAIL_CORE_V1 (TICK-1 B3f): the tail itself is the pyo3-free core `cftuv_tick::shaped::tail`; this file reads the shim's arguments, hands the core
//! the session's memory and the call's budget, the tables of the UV law the pass does not hold (the lattice positions and the runs, read from the reference's
//! objects, [`PyTail`]) and the lifted positions, and builds the payload from the core's rows.
//!
//! The answer is `(payload or None, status, detail, counts, articles of the pass, articles of the frozen pass, (kind of the pass, kind of the frozen pass),
//! changed tables, nanoseconds)`. The payload is `(records, counters, note, UV counters, values or None, forms or None)`: the records of `assemble_batch`,
//! the counters and note `_uniform_shaped` leaves on the shaped mesh, the counters of `map_straight_uv` and its dicts when the caller captures them. The
//! frozen pass runs on the budget the staged path would give it (the cap left after the pass's price is replayed, or the articles the pass settled); the
//! shim replays or settles the two prices in the order of the staged path.
//!
//! Anything a stage declines, a violation of the law (the staged path raises the oracle's refusal with its effects) or an input the stages would not carry
//! is status 12: nothing is applied, the session forgets its mirror, and the caller runs the staged path on the same state.

use std::collections::HashMap;
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::sync::Arc;
use std::time::Instant;

use pyo3::exceptions::{PyRuntimeError, PyValueError};
use pyo3::prelude::*;
use pyo3::types::{PyDict, PyString, PyTuple};
use pyo3::IntoPyObjectExt;

use cftuv_canon::fxhash::FxBuild;
use cftuv_core::codec::Reader;
use cftuv_core::exact::ExactCtx;
use cftuv_core::num::IBig;
use cftuv_core::session::{CostRun, Session};
use cftuv_core::sqrt_sum::SignCounts;
use cftuv_silhouette::silhouette::{Key, SilInput};
use cftuv_tick::shaped::{tail as tail_core, Shaped, TailEdge, TailInput};
use cftuv_tick::straight_uv::{Knobs, Resident, Scale, Slot, Straight};

use crate::assemble_hot::{read_cycles, read_frames, records_of, AssembleClasses, BatchObjects, Frame, PyPositions};
use crate::batch_handle::BatchHandle;
use crate::domain_view::MaterializedMesh;
use crate::materialize_hot::{exact_dict, nanos, read_silhouette, sequence, unsupported, Classes, Fail, Host, Kept, Keys, Read, SilhouetteArgs};
use crate::memlog::{apply_log, Tables as MemoryTables};
use crate::pyobj::ibig_from_int;
use crate::straight_uv::{counter_names, frame_rows, rings_of, scale_of, straight_counters, straight_dicts, FactSource, FrameRows, PyTables};

const STATUS_UNSUPPORTED: u8 = 12;

/// What the shim hands over: the pass's `SilhouetteInputV1` read as for `apply_silhouette`, the vertex contours, what `map_straight_uv` reads besides the
/// pass's tables, and the frame rows of `assemble_batch`.
pub struct TailArgs<'r, 'py> {
    pub silhouette: SilhouetteArgs<'r, 'py>,
    pub vertex_cycles: &'r Bound<'py, PyAny>,
    pub fans: &'r Bound<'py, PyAny>,
    pub runs: &'r Bound<'py, PyAny>,
    pub canonical: &'r Bound<'py, PyAny>,
    pub lattice: &'r Bound<'py, PyAny>,
    pub scale: &'r Bound<'py, PyAny>,
    pub hold_source: bool,
    pub iterations: usize,
    pub guard_rounds: usize,
    pub zero: &'r Bound<'py, PyAny>,
    pub names: &'r Bound<'py, PyAny>,
    pub compensated: bool,
    pub frames: &'r Bound<'py, PyAny>,
    pub edge_faces: &'r Bound<'py, PyAny>,
    pub material: &'r Bound<'py, PyAny>,
    pub capture_mesh: bool,
    pub capture_uv: bool,
    /// BATCH_HANDLE_NATIVE_V1: the records stay native rows behind a BatchHandle (built in Python when something asks), not the records tuple.
    pub handle: bool,
    /// TAIL_READERS_NATIVE_V1 (with `handle`): the batch is `(handle, its facts)` (`BatchHandle::facts`), the readers' other answers out of this crossing.
    pub readers: bool,
}

/// `(payload, status, detail, counts, articles of the pass, articles of the frozen pass, kinds, changed, nanoseconds)`.
pub type TailAnswer<'py> = (Option<Bound<'py, PyAny>>, u8, Option<Bound<'py, PyTuple>>, [u64; 5], [u64; 6], [u64; 6], (u8, u8), u8, [u64; 8]);

fn declined<'py>(py: Python<'py>, text: &str) -> PyResult<TailAnswer<'py>> {
    Ok((None, STATUS_UNSUPPORTED, Some(PyTuple::new(py, [PyString::new(py, text)])?), [0; 5], [0; 6], [0; 6], (0, 0), 0, [0; 8]))
}

/// Everything read before any exact work: a decline here costs nothing.
struct Inputs<'r, 'py> {
    input: SilInput,
    kept: Kept<'py>,
    frames: Vec<Frame>,
    station_models: Vec<Py<PyAny>>,
    vertex_cycles: Option<Vec<Vec<Key>>>,
    frame: FrameRows<'py>,
    canonical: Vec<Vec<Vec<Key>>>,
    lattice: &'r Bound<'py, PyDict>,
    names: Vec<Bound<'py, PyAny>>,
    scale: Scale,
    scale_int: IBig,
}

fn read_tail<'r, 'a, 'py>(py: Python<'py>, classes: &Classes, args: &'r TailArgs<'r, 'py>, keys: &mut Keys<'py>) -> Read<Inputs<'r, 'py>> {
    let mut kept = Kept::new();
    let input = read_silhouette(py, classes, &args.silhouette, keys, Some(&mut kept))?;
    if !kept.cycle_pairs {
        return unsupported("a contour item is not (key, point) (the assembly unpacks two)");
    }
    let (frames, station_models) = read_frames(args.frames, args.edge_faces)?;
    if input.cycles.len() != frames.len() {
        return unsupported("cycles and frame faces of different lengths");
    }
    let vertex_cycles = if args.vertex_cycles.is_none() { None } else { Some(read_cycles(py, args.vertex_cycles, keys)?) };
    let scale = scale_of(args.scale)?;
    let scale_int = ibig_from_int(args.scale)?;
    let frame = frame_rows(args.silhouette.regions, args.fans, args.runs)?;
    let canonical_faces = sequence(args.canonical, "canonical")?;
    let faces = frame.regions.len();
    if frame.fans.len() != faces || frame.run_numbers.len() != faces || canonical_faces.len() != faces || input.polygons.len() != faces {
        return unsupported("the frame faces, canonical triangles and rings are not parallel");
    }
    let mut canonical = Vec::with_capacity(faces);
    for triangles in &canonical_faces {
        canonical.push(rings_of(py, triangles, keys, "canonical triangles")?);
    }
    let lattice = exact_dict(args.lattice, "positions")?;
    let names = counter_names(args.names)?;
    Ok(Inputs { input, kept, frames, station_models, vertex_cycles, frame, canonical, lattice, names, scale, scale_int })
}

/// The tail's edge: the tables of the UV law the pass does not hold (the lattice positions and the runs, read from the reference's objects; the facts of
/// the pass by the objects the read kept), and the dicts of `map_straight_uv` when the caller captures them.
struct PyTail<'r, 'py> {
    py: Python<'py>,
    classes: &'r Classes,
    keys: &'r Keys<'py>,
    objects: &'r HashMap<Slot, Bound<'py, PyTuple>, FxBuild>,
    lattice: &'r Bound<'py, PyDict>,
    runs: &'r [Bound<'py, PyAny>],
    zero: &'r Bound<'py, PyAny>,
    capture_uv: bool,
}

impl<'py> TailEdge for PyTail<'_, 'py> {
    type Error = Fail;
    type Tables<'t>
        = PyTables<'t, 'py>
    where
        Self: 't;
    type Captured = Option<(Bound<'py, PyDict>, Bound<'py, PyDict>)>;

    fn tables<'t>(&'t self, pass: Resident<'t>) -> PyTables<'t, 'py> {
        let source = FactSource::Resident { resident: pass, objects: self.objects };
        PyTables::new(self.py, self.classes, self.keys, source, self.lattice, self.runs)
    }

    fn straightened(&self, tables: PyTables<'_, 'py>, found: &Straight) -> Read<Self::Captured> {
        if self.capture_uv {
            Ok(Some(straight_dicts(&tables, found, self.zero)?))
        } else {
            Ok(None)
        }
    }
}

/// What `tail` answers: `(payload, counts, articles of the pass, articles of the frozen pass, kinds, timings)`.
type TailOutcome<'py> = (Bound<'py, PyAny>, [u64; 5], [u64; 6], [u64; 6], (u8, u8), [u64; 5]);

/// The tail after the reads (`TailOutcome`): the core on the session's memory and the call's budget, then the payload from its rows.
#[allow(clippy::too_many_arguments)]
fn tail<'py>(
    py: Python<'py>,
    classes: &Classes,
    assemble: &Arc<AssembleClasses>,
    session: &mut Session,
    run: &mut CostRun,
    args: &TailArgs<'_, 'py>,
    keys: &Keys<'py>,
    inputs: Inputs<'_, 'py>,
    budget: (Option<u64>, [u64; 6]),
) -> Read<TailOutcome<'py>> {
    let Inputs { input, kept, frames, station_models, vertex_cycles, frame, canonical, lattice, names, scale, scale_int } = inputs;
    let Kept { positions, fact_order, fact_objects, .. } = kept;
    let edge = PyTail { py, classes, keys, objects: &fact_objects, lattice, runs: &frame.runs, zero: args.zero, capture_uv: args.capture_uv };
    let source = TailInput {
        source: input,
        frames,
        vertex_cycles,
        fact_order,
        faces: frame.frame(),
        canonical: &canonical,
        knobs: Knobs { hold_source: args.hold_source, iterations: args.iterations, guard_rounds: args.guard_rounds, compensated: args.compensated },
        scale: &scale,
        scale_int: &scale_int,
        mark: args.silhouette.mark,
        capture_mesh: args.capture_mesh,
    };
    let mut counts = SignCounts::default();
    let mut lifted = PyPositions { rows: &positions };
    let mut ctx = ExactCtx { memory: &mut session.memory, budget: run.budget_mut(), counts: &mut counts, products: &mut session.products };
    let shaped = tail_core(&mut ctx, &keys.table, &edge, &mut lifted, source, budget)?;
    let Shaped { rows, mesh, gone, captured, uv_counters, counters, note, articles, kinds, nanos: times } = shaped;

    // the records of `assemble_batch`, built from the rows (the lifted positions of the keys the pass left, in the order of their dict)
    let assembling = Instant::now();
    let objects = BatchObjects {
        positions: positions.iter().filter(|(key, _)| !gone.get(*key as usize).copied().unwrap_or(false)).map(|(_, position)| position.clone().unbind()).collect(),
        station_models,
        material: args.material.clone().unbind(),
        given: None,
    };
    let mesh = mesh.map(MaterializedMesh::from);
    let built = if args.handle {
        let mesh = match mesh {
            Some(mesh) => Some(Py::new(py, mesh)?),
            None => None,
        };
        let handle = Py::new(py, BatchHandle::new(rows, objects, Arc::clone(assemble), mesh))?.into_bound(py);
        if args.readers {
            let facts = handle.get().facts(py)?;
            (handle, facts).into_bound_py_any(py)?
        } else {
            handle.into_any()
        }
    } else {
        records_of(py, assemble, &rows, &objects, mesh)?
    };
    let assemble_ns = times[3].saturating_add(nanos(assembling));

    // what `_uniform_shaped` leaves on the shaped mesh, the counters of `map_straight_uv` and its dicts
    let counters = PyTuple::new(py, counters)?;
    let uv_counters = straight_counters(py, &uv_counters, &names)?;
    let (values, forms) = match captured {
        Some((values, forms)) => (values.into_any(), forms.into_any()),
        None => (py.None().into_bound(py), py.None().into_bound(py)),
    };
    let payload = (built, counters, note.as_str(), uv_counters, values, forms).into_bound_py_any(py)?;
    Ok((payload, counts.as_array(), articles[0], articles[1], kinds, [times[0], times[1], times[2], assemble_ns, 0]))
}

impl Host {
    /// One fused tail: see the module note. `budget` is `(cap, six articles)` of the budget the pass runs on (the shim makes the inner one).
    pub fn shaped_tail<'py>(
        &mut self,
        py: Python<'py>,
        session: &mut Session,
        args: &TailArgs<'_, 'py>,
        sync: Option<&[u8]>,
        budget: (Option<u64>, [u64; 6]),
        tables: &MemoryTables<'py>,
    ) -> PyResult<TailAnswer<'py>> {
        let started = Instant::now();
        let classes = self.classes()?;
        let Some(assemble) = self.assemble.as_ref() else {
            return Err(PyRuntimeError::new_err("cftuv_native: the assemble classes were not bound (`bind_assemble`)"));
        };
        let mut keys = Keys::new();
        let inputs = match read_tail(py, classes, args, &mut keys) {
            Ok(inputs) => inputs,
            Err(Fail::Py(error)) => return Err(error),
            Err(Fail::Unsupported(text)) => return declined(py, &text),
        };
        let read_ns = nanos(started);
        let sync_value = match sync {
            Some(bytes) => Some(Reader::new(bytes, true).get_value().map_err(|error| PyValueError::new_err(format!("the memory sync is not in the wire format: {error}")))?),
            None => None,
        };
        let mut run = CostRun::begin_parts(session, sync_value.as_ref(), budget.0, Some(budget.1)).map_err(|error| PyValueError::new_err(error.to_string()))?;
        let outcome = catch_unwind(AssertUnwindSafe(|| tail(py, classes, assemble, session, &mut run, args, &keys, inputs, budget)));
        let (payload, counts, first, second, kinds, times) = match outcome {
            Ok(Ok(found)) => found,
            Ok(Err(Fail::Py(error))) => return Err(error),
            Ok(Err(Fail::Unsupported(text))) => return declined(py, &text),
            Err(panic) => return Err(PyRuntimeError::new_err(format!("Session.shaped_tail: native panic: {}", crate::panic_message(&panic)))),
        };
        let applying = Instant::now();
        let log = session.memory.take_log();
        let changed = apply_log(py, &classes.pool, &classes.insort, tables, log)?;
        let log_ns = nanos(applying);
        Ok((Some(payload), 0, None, counts, first, second, kinds, changed, [read_ns, times[0], times[1], times[2], times[3], log_ns, nanos(started), 0]))
    }
}
