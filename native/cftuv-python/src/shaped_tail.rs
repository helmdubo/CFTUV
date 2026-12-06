//! SHAPED_TAIL_NATIVE_V1: the tail of `domain._assemble` under `SILHOUETTE_TOPOLOGY_V1` and `UV_DIRECT_STRIP_V1` (`domain._staged_tail`) in ONE call:
//! the silhouette pass (`apply_silhouette`), `map_straight_uv` on the faces it leaves, the frozen pass that samples that UV on them (`_uniform_shaped`) and
//! the records of the batch (`assemble_batch`). Every table is read once and handed from stage to stage in native form: the keys, the facts and the chart
//! points of the pass are the ones the unfold reads, its exact UV numerators are the ones the frozen pass and the assembly read, and the faces, contours,
//! positions and facts the pass leaves (`SilhouetteV1`) are never built as Python objects.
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
use pyo3::types::{PyString, PyTuple};
use pyo3::IntoPyObjectExt;

use cftuv_canon::fxhash::FxBuild;
use cftuv_canon::WorkBudget;
use cftuv_core::codec::Reader;
use cftuv_core::exact::ExactCtx;
use cftuv_core::num::IBig;
use cftuv_core::rat::Rat;
use cftuv_core::session::{CostRun, Session};
use cftuv_core::sqrt_sum::SignCounts;
use cftuv_silhouette::silhouette::{apply_silhouette, Key, SilError, SilInput, SilOutput, CONTINUOUS_INTERFACE_EDGES};

use crate::assemble_hot::{chains_of, collect, read_cycles, read_frames, records, AssembleClasses, Assembly, Chains, FactMap, Frame};
use crate::batch_handle::BatchHandle;
use crate::materialize_hot::{exact_dict, nanos, read_silhouette, sequence, unsupported, Classes, Fail, Host, Kept, Keys, Read, SilhouetteArgs};
use crate::memlog::{apply_log, Tables as MemoryTables};
use crate::pyobj::ibig_from_int;
use crate::straight_uv::{counter_names, frame_rows, rings_of, scale_of, straight_core, straight_counters, straight_dicts, Knobs, Source, Tables};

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
    vertex_cycles: Option<Vec<Vec<Key>>>,
    regions: Vec<u32>,
    fans: Vec<bool>,
    runs: Vec<Bound<'py, PyAny>>,
    canonical: Vec<Vec<Vec<Key>>>,
    lattice: &'r Bound<'py, pyo3::types::PyDict>,
    names: Vec<Bound<'py, PyAny>>,
    scale: (Rat, Rat, f64),
    scale_int: IBig,
}

fn read_tail<'r, 'a, 'py>(py: Python<'py>, classes: &Classes, args: &'r TailArgs<'r, 'py>, keys: &mut Keys<'a, 'py>) -> Read<Inputs<'r, 'py>> {
    let mut kept = Kept::new();
    let input = read_silhouette(py, classes, &args.silhouette, keys, Some(&mut kept))?;
    if !kept.cycle_pairs {
        return unsupported("a contour item is not (key, point) (the assembly unpacks two)");
    }
    let frames = read_frames(args.frames, args.edge_faces)?;
    if input.cycles.len() != frames.len() {
        return unsupported("cycles and frame faces of different lengths");
    }
    let vertex_cycles = if args.vertex_cycles.is_none() { None } else { Some(read_cycles(py, args.vertex_cycles, keys)?) };
    let scale = scale_of(args.scale)?;
    let scale_int = ibig_from_int(args.scale)?;
    let (regions, fans, runs) = frame_rows(args.silhouette.regions, args.fans, args.runs)?;
    let canonical_faces = sequence(args.canonical, "canonical")?;
    let faces = regions.len();
    if fans.len() != faces || runs.len() != faces || canonical_faces.len() != faces || input.polygons.len() != faces {
        return unsupported("the frame faces, canonical triangles and rings are not parallel");
    }
    let mut canonical = Vec::with_capacity(faces);
    for triangles in &canonical_faces {
        canonical.push(rings_of(py, triangles, keys, "canonical triangles")?);
    }
    let lattice = exact_dict(args.lattice, "positions")?;
    let names = counter_names(args.names)?;
    Ok(Inputs { input, kept, frames, vertex_cycles, regions, fans, runs, canonical, lattice, names, scale, scale_int })
}

fn pass_failed<T>(error: SilError) -> Read<T> {
    match error {
        SilError::Exhausted => unsupported("an exhaustion outside the pass"),
        SilError::HalfEdgeShared(..) => unsupported("HALF_EDGE_SHARED_IN_ONE_DIRECTION: the oracle names it"),
        SilError::Unsupported(text) => unsupported(text),
    }
}

/// One silhouette pass on the run's budget, the signs counted into `counts`; a violation of the law is declined (the staged path raises the refusal).
fn pass(session: &mut Session, run: &mut CostRun, counts: &mut SignCounts, input: &SilInput, which: &str) -> Read<(SilOutput, [u64; 6])> {
    let mut ctx = ExactCtx { memory: &mut session.memory, budget: run.budget_mut(), counts, products: &mut session.products };
    let out = match apply_silhouette(&mut ctx, input) {
        Ok(out) => out,
        Err(error) => return pass_failed(error),
    };
    if !out.problems.is_empty() {
        return unsupported(format!("the {which} violates the law ({}): the staged path raises the oracle's refusal", out.problems.join(",")));
    }
    let articles = run.budget_mut().articles();
    Ok((out, articles))
}

/// What `tail` answers: `(payload, counts, articles of the pass, articles of the frozen pass, kinds, timings)`.
type TailOutcome<'py> = (Bound<'py, PyAny>, [u64; 5], [u64; 6], [u64; 6], (u8, u8), [u64; 5]);

/// The tail after the reads (`TailOutcome`).
#[allow(clippy::too_many_arguments)]
fn tail<'py>(
    py: Python<'py>,
    classes: &Classes,
    assemble: &Arc<AssembleClasses>,
    session: &mut Session,
    run: &mut CostRun,
    args: &TailArgs<'_, 'py>,
    keys: &mut Keys<'_, 'py>,
    inputs: Inputs<'_, 'py>,
    (cap, given): (Option<u64>, [u64; 6]),
) -> Read<TailOutcome<'py>> {
    let Inputs { mut input, kept, frames, vertex_cycles, regions, fans, runs, canonical, lattice, names, scale, scale_int } = inputs;
    let mark = args.silhouette.mark.as_bytes();
    let mut counts = SignCounts::default();

    // the pass (`_shaped`)
    let started = Instant::now();
    let (first, articles_first) = pass(session, run, &mut counts, &input, "silhouette pass")?;
    let pass_ns = nanos(started);
    let count = keys.bytes.len();
    let mut gone = vec![false; count];
    let mut merged: HashMap<(u32, Vec<Key>), Vec<usize>, FxBuild> = HashMap::default();
    let polygons = if first.kind == 0 {
        for key in &first.gone {
            gone[*key as usize] = true;
        }
        let mut polygons: Vec<Vec<Vec<Key>>> = vec![Vec::new(); input.polygons.len()];
        for face in &first.faces {
            polygons[face.index as usize].push(face.ring.clone());
            if !face.others.is_empty() {
                let mut others = Vec::with_capacity(face.others.len());
                for other in &face.others {
                    if *other as usize >= frames.len() {
                        return unsupported("a merged face beyond the frame faces (the oracle raises IndexError)");
                    }
                    others.push(*other as usize);
                }
                merged.insert((face.index, face.ring.clone()), others);
            }
        }
        polygons
    } else {
        std::mem::take(&mut input.polygons)
    };

    // `map_straight_uv(frame_faces, layout, canonical, shaped.polygons, points, facts, shaped.facts, lattice, scale)`
    let straightening = Instant::now();
    let (scale_rat, inverse_scale, unit) = scale;
    let source = Source::Resident { points: &input.points, facts: &input.facts, objects: &kept.fact_objects, gone: &gone };
    let mut tables = Tables::new(py, classes, source, std::mem::replace(keys, Keys::new()), inverse_scale);
    let knobs = Knobs { hold_source: args.hold_source, iterations: args.iterations, guard_rounds: args.guard_rounds, zero: args.zero, compensated: args.compensated };
    let straightened = straight_core(&mut tables, &knobs, (&regions, &fans, &runs), &canonical, &polygons, lattice, (&scale_rat, unit));
    let found = match straightened {
        Ok(found) => found,
        Err(error) => {
            *keys = tables.keys;
            return Err(error);
        }
    };
    let uv_counters = straight_counters(py, &found, &names);
    let dicts = if args.capture_uv { Some(straight_dicts(&tables, &found)) } else { None };
    *keys = tables.keys;
    let uv_counters = uv_counters?;
    let dicts = dicts.transpose()?;
    let uv: FactMap = found.values.into_iter().map(|(slot, item)| (slot, item.exact)).collect();
    let straight_ns = nanos(straightening);

    // the frozen pass (`_uniform_shaped`): the shaped faces, contours, positions and facts, the same points, the UV numerators, no free vertices
    let freezing = Instant::now();
    let count = keys.bytes.len();
    let SilInput { mut rank, mut place, cycles, regions: pass_regions, cut_pairs, mut positions, mut points, facts, front, inverse_alpha, uv_slide, chord_budget, reverse, .. } = input;
    if rank.len() != count {
        rank = keys.ranks();
        place = keys.places(mark);
    }
    positions.resize(count, None);
    points.resize(count, None);
    for (key, removed) in gone.iter().enumerate() {
        if *removed {
            positions[key] = None;
        }
    }
    let kept_key = |key: &Key| !gone.get(*key as usize).copied().unwrap_or(false);
    let cycles: Vec<Vec<Key>> = cycles.into_iter().map(|cycle| cycle.into_iter().filter(kept_key).collect()).collect();
    let facts: FactMap = facts.into_iter().filter(|((_, key), _)| kept_key(key)).collect();
    let frozen = SilInput {
        rank,
        place,
        polygons,
        cycles,
        regions: pass_regions,
        cut_pairs,
        positions,
        points,
        facts,
        uv_facts: Some(uv),
        freeze_geometry: true,
        front,
        inverse_alpha,
        uv_slide,
        chord_budget,
        reverse,
        free: vec![false; count],
        free_any: false,
    };
    let budget = match cap {
        Some(cap) => WorkBudget::bounded(if first.kind == 0 { cap.saturating_sub(articles_first.iter().sum()) } else { cap }),
        None => {
            let mut budget = WorkBudget::unlimited();
            budget.set_articles(if first.kind == 0 { articles_first } else { given });
            budget
        }
    };
    *run.budget_mut() = budget;
    let (second, articles_second) = pass(session, run, &mut counts, &frozen, "frozen pass")?;
    let frozen_ns = nanos(freezing);

    // `assemble_batch` on the shaped mesh
    let assembling = Instant::now();
    let vertex_cycles = vertex_cycles.map(|cycles| cycles.into_iter().map(|cycle| cycle.into_iter().filter(kept_key).collect::<Vec<Key>>()).collect::<Vec<_>>());
    let positions: Vec<(Key, Bound<'py, PyAny>)> = kept.positions.into_iter().filter(|(key, _)| kept_key(key)).collect();
    let fact_order: Vec<(u32, Key)> = kept.fact_order.into_iter().filter(|(_, key)| kept_key(key)).collect();
    let chains = match second.chains {
        Some((boundary, interface)) => Chains::Rows(boundary, interface),
        None => Chains::Compute(Box::new(|| chains_of(&frozen))),
    };
    let assembly = Assembly {
        frames,
        cycles: &frozen.cycles,
        vertex_cycles: vertex_cycles.as_deref(),
        polygons: &frozen.polygons,
        positions: &positions,
        fact_order: &fact_order,
        facts: &frozen.facts,
        uv: frozen.uv_facts.as_ref(),
        merged: &merged,
        inverse_alpha: &frozen.inverse_alpha,
        scale: &scale_int,
        mark,
        material: args.material,
        capture_mesh: args.capture_mesh,
    };
    let built = if args.handle {
        let (rows, mesh) = collect(keys, assembly, chains)?;
        let mesh = match mesh {
            Some(mesh) => Some(Py::new(py, mesh)?),
            None => None,
        };
        let handle = Py::new(py, BatchHandle::new(rows, Arc::clone(assemble), mesh))?.into_bound(py);
        if args.readers {
            let facts = handle.get().facts(py)?;
            (handle, facts).into_bound_py_any(py)?
        } else {
            handle.into_any()
        }
    } else {
        records(py, assemble, keys, assembly, chains)?
    };
    let assemble_ns = nanos(assembling);

    // what `_uniform_shaped` leaves on the shaped mesh
    let pairs: Vec<(&str, u64)> = first.counters.iter().filter(|(name, _)| *name != CONTINUOUS_INTERFACE_EDGES).chain(second.counters.iter()).map(|(name, value)| (*name, *value)).collect();
    let counters = PyTuple::new(py, pairs)?;
    let note = format!("{} {}", if first.kind == 0 { first.note.as_str() } else { "" }, second.note);
    let (values, forms) = match dicts {
        Some((values, forms)) => (values.into_any(), forms.into_any()),
        None => (py.None().into_bound(py), py.None().into_bound(py)),
    };
    let payload = (built, counters, note.trim(), uv_counters, values, forms).into_bound_py_any(py)?;
    Ok((payload, counts.as_array(), articles_first, articles_second, (first.kind, second.kind), [pass_ns, straight_ns, frozen_ns, assemble_ns, 0]))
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
        let outcome = catch_unwind(AssertUnwindSafe(|| tail(py, classes, assemble, session, &mut run, args, &mut keys, inputs, budget)));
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
