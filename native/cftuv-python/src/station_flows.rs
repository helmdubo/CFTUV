//! `stations._flow_tables` behind the persistent session (STATION_FLOWS_NATIVE_V1): the runs and the edge records of every flow of the chain station table
//! of a domain, read from what `chain_station_table` collected before it (the loop edges by use, the flows, the uses, the context and the Gram matrix).
//! The order of the edges of each `ChainUse`, its steps, the radicals of the lengths and the runs are `cftuv_mesh::flows` (no Python); this layer reads
//! the inputs and builds the records.
//!
//! The port answers only a call on which the reference answers. It DECLINES by name, with nothing applied, everything on which the reference raises (a
//! closed flow whose first use is not in the snapshot, a chain the context does not hold, a use without loop edges or without an ordered edge, a closed
//! chain without vertices) and every input it does not read (a value that is not of the exact class the reference builds); the reference then runs on the
//! same state and raises or answers itself, with its own effects. The exceptions of the radicals are the ORACLE's outcomes (STATION_FLOWS_ORACLE_OUTCOMES_V1):
//! an exhausted budget, a negative length or a failed reconstruction stops the radicals where the reference's loop stops, the effects up to it (articles,
//! sign counts, the memory log) are applied, and the shim raises the reference's exception (`OpResult.raise_for`), as the list op of the radicals does.
//!
//! The texts of the reference that the records carry are its own constants, handed over live by the shim (`OPENING_FRAME_SUFFIX` and the three
//! `SKIP_*` a use can meet): the skip reasons are those very objects, the frame key of an opening is the suffix appended to the flow key.
//!
//! What the result reuses: every input object the reference's records hold (the use ids of the flows, the chain use id values, the lineage values, the
//! chain ids, edge ids, vertex names, region ids, keys and nodes of the loop edges, the physical chain id value of a cut). New, as in the reference: the run
//! ids, the flow and frame keys, the lineage tuples, the vectors, the covectors, the lengths (one `SqrtSumV1` object per length, a zero too, so the runs
//! share their `s_origin` objects as the reference's do; the coefficient `Fraction`s inside the lengths are fresh, where the reference's sums may share
//! some, which no reader observes: the pickle of a batch is byte-identical), the records, the dicts and the lists of what the reference appends (`skips`,
//! `unnamed`, `cuts`) and adds (`restarted`), in its order.
//!
//! The answer is the one of `w1_exact_mesh` with `(runs, edges, restarted, flow_of_run, frame_of_run, joins, skips, unnamed, cuts)` as the result. The
//! radicals of the lengths (the only exact work, on the session's memory and budget) run with the GIL released; reading the inputs and building the records
//! hold it. The shim holds `NATIVE_LOCK` around the whole call, so no other call reaches the session while the GIL is away.

use std::panic::{catch_unwind, AssertUnwindSafe};

use pyo3::exceptions::{PyRuntimeError, PyValueError};
use pyo3::prelude::*;
use pyo3::types::{PyBool, PyDict, PyList, PyString, PyTuple};

use cftuv_core::codec::Reader;
use cftuv_core::exact::{ExactCtx, ExactError};
use cftuv_core::num::IBig;
use cftuv_core::rat::Rat;
use cftuv_core::session::{CostRun, Session};
use cftuv_core::sqrt_sum::{SignCounts, SqrtSum};
use cftuv_mesh::flows::{self, FlowEdge, Skip, Step};

use crate::coverage::exact_status;
use crate::materialize_w1::{Answer, Host};
use crate::memlog::{apply_log, Tables};
use crate::pyobj::{alloc, fraction_from_rat, fresh_sqrt_sum_to_py, ibig_from_int, int_from_ibig, is_exactly, rat_from_number, set_slot, Pool};
use crate::refusal::{is_native_only, Forced};

const STATUS_DIVERGED: u8 = 6;
const STATUS_UNSUPPORTED: u8 = 12;

/// The reference's texts, read live from `stations` by the shim: `OPENING_FRAME_SUFFIX` (as Rust text) and the skip reasons a use can meet, the
/// objects themselves, in the order of [`Skip::index`].
struct Texts<'py> {
    opening: String,
    skips: [Bound<'py, PyAny>; 3],
}

fn texts<'py>(given: &Bound<'py, PyAny>) -> Read<Texts<'py>> {
    let Ok(given) = given.cast_exact::<PyTuple>() else {
        return decline("the texts of the reference must be a tuple");
    };
    if given.len() != 4 {
        return decline("the texts of the reference must be (OPENING_FRAME_SUFFIX, SKIP_USE_NOT_IN_SNAPSHOT, SKIP_USE_EDGE_VERTEX_UNNAMED, SKIP_USE_EDGE_PAIR_UNRESOLVED)");
    }
    let items: Vec<Bound<'py, PyAny>> = given.iter().collect();
    for item in &items {
        if !item.is_exact_instance_of::<PyString>() {
            return decline("a text of the reference must be a str");
        }
    }
    Ok(Texts { opening: items[0].extract::<String>()?, skips: [items[1].clone(), items[2].clone(), items[3].clone()] })
}

/// Why the port declines (never an answer): the text of the refusal.
struct Decline(String);

impl From<PyErr> for Decline {
    fn from(error: PyErr) -> Decline {
        Decline(format!("reading the inputs raised: {error}"))
    }
}

type Read<T> = Result<T, Decline>;

fn decline<T>(text: impl Into<String>) -> Read<T> {
    Err(Decline(text.into()))
}

/// The objects of one `_LoopEdge` the records hold (its values are the `FlowEdge` of the same number).
struct LoopEdge<'py> {
    region_id: Bound<'py, PyAny>,
    key: Bound<'py, PyAny>,
    start: Bound<'py, PyAny>,
    end: Bound<'py, PyAny>,
    start_vertex: Bound<'py, PyAny>,
    end_vertex: Bound<'py, PyAny>,
    chain_id: Bound<'py, PyAny>,
    physical_edge_id: Bound<'py, PyAny>,
}

/// One use of a flow with an order: its id value (and its text), its loop edges, steps, restart and lineage tuple.
struct UsePlan<'py> {
    use_id: Bound<'py, PyAny>,
    use_text: String,
    edges: Vec<LoopEdge<'py>>,
    steps: Vec<Step>,
    restart: bool,
    lineage: Bound<'py, PyAny>,
}

/// One flow as `_planned_flows` reads it: the first and the last use id, its length, closed, the chain of the cut (a closed flow) and its uses (`None`: the
/// reference skipped the use).
struct FlowPlan<'py> {
    first: Bound<'py, PyAny>,
    first_text: String,
    last: Bound<'py, PyAny>,
    size: usize,
    closed: bool,
    cut_chain: Option<Bound<'py, PyAny>>,
    uses: Vec<Option<UsePlan<'py>>>,
}

/// Everything the planning read: the flows, the skips and the unnamed chains in the reference's order, and the radicands in the order of its radicals.
type Planned<'py> = (Vec<FlowPlan<'py>>, Vec<(Bound<'py, PyAny>, Skip)>, Vec<Bound<'py, PyAny>>, Vec<Rat>);

fn exact_text(item: &Bound<'_, PyAny>, what: &str) -> Read<String> {
    match item.cast_exact::<PyString>() {
        Ok(text) => Ok(text.to_str()?.to_string()),
        Err(_) => decline(format!("{what} must be a str, not {}", item.get_type().name()?)),
    }
}

fn optional_text(item: &Bound<'_, PyAny>, what: &str) -> Read<Option<String>> {
    if item.is_none() {
        Ok(None)
    } else {
        exact_text(item, what).map(Some)
    }
}

fn exact_int(pool: &Pool, item: &Bound<'_, PyAny>, what: &str) -> Read<IBig> {
    if !is_exactly(item, &pool.int_type) {
        return decline(format!("{what} must be an int, not {}", item.get_type().name()?));
    }
    Ok(ibig_from_int(item)?)
}

/// The two ints of a lattice node (exactly a tuple of two exact ints).
fn node_of(pool: &Pool, item: &Bound<'_, PyAny>) -> Read<[IBig; 2]> {
    let Ok(pair) = item.cast_exact::<PyTuple>() else {
        return decline("a lattice node must be a tuple of two ints");
    };
    if pair.len() != 2 {
        return decline("a lattice node must be a tuple of two ints");
    }
    Ok([exact_int(pool, &pair.get_item(0)?, "a lattice coordinate")?, exact_int(pool, &pair.get_item(1)?, "a lattice coordinate")?])
}

fn loop_edge<'py>(py: Python<'py>, pool: &Pool, edge: &Bound<'py, PyAny>) -> Read<(LoopEdge<'py>, FlowEdge)> {
    let region_id = edge.getattr(pyo3::intern!(py, "region_id"))?;
    let key = edge.getattr(pyo3::intern!(py, "key"))?;
    let start = edge.getattr(pyo3::intern!(py, "start"))?;
    let end = edge.getattr(pyo3::intern!(py, "end"))?;
    let start_vertex = edge.getattr(pyo3::intern!(py, "start_vertex_id"))?;
    let end_vertex = edge.getattr(pyo3::intern!(py, "end_vertex_id"))?;
    let values = FlowEdge {
        start: node_of(pool, &start)?,
        end: node_of(pool, &end)?,
        start_name: optional_text(&start_vertex, "a vertex id of a loop edge")?,
        end_name: optional_text(&end_vertex, "a vertex id of a loop edge")?,
    };
    let chain_id = edge.getattr(pyo3::intern!(py, "chain_id"))?;
    let physical_edge_id = edge.getattr(pyo3::intern!(py, "physical_edge_id"))?;
    Ok((LoopEdge { region_id, key, start, end, start_vertex, end_vertex, chain_id, physical_edge_id }, values))
}

/// `_planned_flows` without its radicals: every use of every flow read and ordered, the skips and the unnamed chains in the reference's order, the radicands.
fn plan_flows<'py>(
    py: Python<'py>,
    pool: &Pool,
    context: &Bound<'py, PyAny>,
    uses: &Bound<'py, PyDict>,
    by_use: &Bound<'py, PyDict>,
    flows: &Bound<'py, PyAny>,
    gram: &[Rat; 3],
) -> Read<Planned<'py>> {
    let chains = context.getattr(pyo3::intern!(py, "chains_by_id"))?;
    let Ok(chains) = chains.cast_into_exact::<PyDict>() else {
        return decline("context.chains_by_id must be a dict");
    };
    let Ok(flows) = flows.cast_exact::<PyList>() else {
        return decline("the flows must be a list");
    };
    let mut plans = Vec::with_capacity(flows.len());
    let mut skips = Vec::new();
    let mut unnamed = Vec::new();
    let mut radicands = Vec::new();
    for item in flows.iter() {
        let Ok(pair) = item.cast_exact::<PyTuple>() else {
            return decline("a flow must be a (uses, closed) tuple");
        };
        if pair.len() != 2 {
            return decline("a flow must be a (uses, closed) tuple");
        }
        let Ok(flow) = pair.get_item(0)?.cast_into_exact::<PyList>() else {
            return decline("the uses of a flow must be a list");
        };
        let closed = pair.get_item(1)?;
        if !closed.is_exact_instance_of::<PyBool>() {
            return decline("the closed flag of a flow must be a bool");
        }
        let closed = closed.is_truthy()?;
        if flow.is_empty() {
            return decline("an empty flow (the reference raises IndexError)");
        }
        let first = flow.get_item(0)?;
        let first_text = exact_text(&first, "a use id of a flow")?;
        let last = flow.get_item(flow.len() - 1)?;
        let mut cut_chain = None;
        if closed {
            let Some(found) = uses.get_item(&first)? else {
                return decline("a closed flow whose first use is not in the snapshot (the reference raises KeyError)");
            };
            cut_chain = Some(found.getattr(pyo3::intern!(py, "physical_chain_id"))?.getattr(pyo3::intern!(py, "value"))?);
        }
        let mut plan = FlowPlan { first, first_text, last, size: flow.len(), closed, cut_chain, uses: Vec::with_capacity(flow.len()) };
        for use_id in flow.iter() {
            exact_text(&use_id, "a use id of a flow")?;
            let Some(loop_edges) = by_use.get_item(&use_id)? else {
                return decline("a use of a flow without loop edges (the reference raises KeyError)");
            };
            let Ok(loop_edges) = loop_edges.cast_into_exact::<PyList>() else {
                return decline("the loop edges of a use must be a list");
            };
            let mut edges = Vec::with_capacity(loop_edges.len());
            let mut values = Vec::with_capacity(loop_edges.len());
            for edge in loop_edges.iter() {
                let (objects, value) = loop_edge(py, pool, &edge)?;
                edges.push(objects);
                values.push(value);
            }
            // `_use_order`: the use, then `_order_or_reason` (the chain, its vertices, the pair index)
            let chain_use = uses.get_item(&use_id)?;
            let found = match &chain_use {
                None => Err(Skip::UseNotInSnapshot),
                Some(chain_use) => {
                    let Some(chain) = chains.get_item(chain_use.getattr(pyo3::intern!(py, "physical_chain_id"))?)? else {
                        return decline("a use whose chain the context does not hold (the reference raises KeyError)");
                    };
                    let vertices = context.call_method1(pyo3::intern!(py, "directed_chain_vertices"), (chain_use,))?;
                    let mut names = Vec::new();
                    for vertex in vertices.try_iter()? {
                        names.push(exact_text(&vertex?.getattr(pyo3::intern!(py, "value"))?, "a vertex id value")?);
                    }
                    let closed_chain = chain.getattr(pyo3::intern!(py, "is_closed"))?.is_truthy()?;
                    if closed_chain && names.is_empty() {
                        return decline("a closed chain without vertices (the reference raises IndexError)");
                    }
                    flows::order_or_reason(&names, closed_chain, &values).map(|ordered| (chain, ordered))
                }
            };
            let (chain, ordered) = match found {
                Ok(found) => found,
                Err(reason) => {
                    unnamed.extend(edges.iter().map(|edge| edge.chain_id.clone()));
                    skips.push((use_id.clone(), reason));
                    plan.uses.push(None);
                    continue;
                }
            };
            let Some(chain_use) = chain_use else {
                return decline("a use went away");
            };
            let Some(head) = ordered.first() else {
                return decline("a use without an ordered edge (the reference raises IndexError)");
            };
            let restart = ordered[1..].iter().any(|item| item.restart) || head.restart;
            // `_use_steps`: `tuple(sorted(item.value for item in chain.source_lineage))`, then the use id
            let mut lineage: Vec<(String, Bound<'py, PyAny>)> = Vec::new();
            for item in chain.getattr(pyo3::intern!(py, "source_lineage"))?.try_iter()? {
                let value = item?.getattr(pyo3::intern!(py, "value"))?;
                lineage.push((exact_text(&value, "a lineage id value")?, value));
            }
            lineage.sort_by(|left, right| left.0.cmp(&right.0));
            let lineage = PyTuple::new(py, lineage.into_iter().map(|(_, value)| value))?.into_any();
            let use_value = chain_use.getattr(pyo3::intern!(py, "chain_use_id"))?.getattr(pyo3::intern!(py, "value"))?;
            let use_text = exact_text(&use_value, "a chain use id value")?;
            let steps = flows::use_steps(&values, &ordered, gram, &mut radicands);
            plan.uses.push(Some(UsePlan { use_id: use_value, use_text, edges, steps, restart, lineage }));
        }
        plans.push(plan);
    }
    Ok((plans, skips, unnamed, radicands))
}

/// The record slots, in the order of the fields (`materialize_w1_op` checks the classes against them).
const EDGE_SLOTS: [&str; 9] = ["run_id", "chain_id", "chain_use_id", "physical_edge_id", "start", "end", "start_vertex_id", "end_vertex_id", "along_chain_use"];
const RUN_SLOTS: [&str; 11] =
    ["run_id", "chain_id", "chain_use_id", "run_index", "origin", "direction", "s_origin", "inverse_length", "covector", "physical_edge_ids", "lineage_ids"];

fn record<'py, const N: usize>(py: Python<'py>, class: &Py<PyAny>, slots: &[Py<PyString>; N], values: [Bound<'py, PyAny>; N]) -> PyResult<Bound<'py, PyAny>> {
    let object = alloc(py, class)?;
    for (name, value) in slots.iter().zip(values.iter()) {
        set_slot(&object, name, value)?;
    }
    Ok(object)
}

fn declined<'py>(py: Python<'py>, text: &str, given: [u64; 6]) -> PyResult<Answer<'py>> {
    Ok((None, STATUS_UNSUPPORTED, Some(PyTuple::new(py, [PyString::new(py, text)])?), [0; 5], given, 0, [0; 8]))
}

impl Host {
    /// One `_flow_tables(context, uses, by_use, flows, gram, budget, skips, unnamed, cuts)` without its in-place appends (see the module note): `classes`
    /// are `(StationRunV1, StationEdgeV1)`, `reference_texts` the reference's constants (see [`Texts`]).
    #[allow(clippy::too_many_arguments)]
    pub fn station_flows<'py>(
        &mut self,
        py: Python<'py>,
        session: &mut Session,
        context: &Bound<'py, PyAny>,
        uses: &Bound<'py, PyAny>,
        by_use: &Bound<'py, PyAny>,
        flows: &Bound<'py, PyAny>,
        gram: &Bound<'py, PyAny>,
        classes: (&Bound<'py, PyAny>, &Bound<'py, PyAny>),
        reference_texts: &Bound<'py, PyAny>,
        sync: Option<&[u8]>,
        budget: Option<(Option<u64>, [u64; 6])>,
        tables: &Tables<'py>,
        forced: Option<Forced>,
    ) -> PyResult<Answer<'py>> {
        let given = budget.map_or([0; 6], |(_, articles)| articles);
        let (pool, insort) = self.bound()?;
        let texts = match texts(reference_texts) {
            Ok(texts) => texts,
            Err(Decline(text)) => return declined(py, &format!("station_flows: {text}"), given),
        };
        let read = (|| -> Read<Planned<'py>> {
            let Ok(uses) = uses.cast_exact::<PyDict>() else {
                return decline("the uses must be a dict");
            };
            let Ok(by_use) = by_use.cast_exact::<PyDict>() else {
                return decline("the loop edges by use must be a dict");
            };
            let Ok(gram) = gram.cast_exact::<PyTuple>() else {
                return decline("the Gram matrix must be a tuple of three Fractions");
            };
            if gram.len() != 3 {
                return decline("the Gram matrix must be a tuple of three Fractions");
            }
            let mut entries = Vec::with_capacity(3);
            for item in gram.iter() {
                if !is_exactly(&item, &pool.fraction) {
                    return decline(format!("a Gram entry must be a Fraction, not {}", item.get_type().name()?));
                }
                entries.push(rat_from_number(pool, &item)?);
            }
            let gram = [entries[0].clone(), entries[1].clone(), entries[2].clone()];
            plan_flows(py, pool, context, uses, by_use, flows, &gram)
        })();
        let (plans, skips, unnamed, radicands) = match read {
            Ok(read) => read,
            Err(Decline(text)) => return declined(py, &format!("station_flows: {text}"), given),
        };
        let sync_value = match sync {
            Some(bytes) => Some(Reader::new(bytes, true).get_value().map_err(|error| PyValueError::new_err(format!("the memory sync is not in the wire format: {error}")))?),
            None => None,
        };
        let (cap, articles) = match budget {
            Some((cap, articles)) => (cap, Some(articles)),
            None => (None, None),
        };
        let mut run = CostRun::begin_parts(session, sync_value.as_ref(), cap, articles).map_err(|error| PyValueError::new_err(error.to_string()))?;
        // the radicals touch only the session (memory, budget, products): the GIL is released while they run
        let outcome = py.detach(|| {
            catch_unwind(AssertUnwindSafe(|| {
                let mut counts = SignCounts::default();
                let mut ctx = ExactCtx { memory: &mut session.memory, budget: run.budget_mut(), counts: &mut counts, products: &mut session.products };
                let mut result = flows::radicals(&mut ctx, &radicands);
                if let Some(knob) = forced {
                    assert!(!knob.panics(), "forced by the test knob");
                    if let Some(error) = knob.exact_error() {
                        result = Err(error);
                    } else if knob == Forced::Unsupported {
                        result = Err(ExactError::Internal("forced by the test knob"));
                    }
                }
                let articles = run.budget_mut().articles();
                (result, counts, articles, session.memory.take_log())
            }))
        });
        let (result, counts, articles, log) = match outcome {
            Ok(done) => done,
            Err(panic) => return Err(PyRuntimeError::new_err(format!("Session.station_flows: native panic: {}", crate::panic_message(&panic)))),
        };
        let radicals = match result {
            Ok(radicals) => radicals,
            Err(ExactError::Diverged) => return Ok((None, STATUS_DIVERGED, None, [0; 5], given, 0, [0; 8])),
            Err(error) => {
                let (status, detail) = exact_status(py, pool, &error)?;
                if is_native_only(status) {
                    return declined(py, &format!("station_flows: the exact layer refused ({error:?}); the reference raises it with its own effects"), given);
                }
                // STATION_FLOWS_ORACLE_OUTCOMES_V1: the reference's loop stops here with the effects before it and of itself; the shim raises its exception
                let changed = apply_log(py, pool, insort, tables, log)?;
                return Ok((None, status, detail, counts.as_array(), articles, changed, [0; 8]));
            }
        };
        let built = build(py, pool, classes, &plans, radicals, &skips, &unnamed, &texts)?;
        let changed = apply_log(py, pool, insort, tables, log)?;
        Ok((Some(built), 0, None, counts.as_array(), articles, changed, [0; 8]))
    }
}

/// The objects of the lengths of the call (`flows::use_runs` numbers them): one object per length, made when the reference would hand it out.
struct Lengths<'py> {
    values: Vec<SqrtSum>,
    objects: Vec<Option<Bound<'py, PyAny>>>,
}

impl<'py> Lengths<'py> {
    fn object(&mut self, py: Python<'py>, pool: &Pool, number: usize) -> PyResult<Bound<'py, PyAny>> {
        if self.objects.len() < self.values.len() {
            self.objects.resize(self.values.len(), None);
        }
        if let Some(object) = &self.objects[number] {
            return Ok(object.clone());
        }
        let object = fresh_sqrt_sum_to_py(py, pool, &self.values[number])?;
        self.objects[number] = Some(object.clone());
        Ok(object)
    }
}

/// The tables of the flow loop of the reference (`_flow_tables` after `_planned_flows`), from the plans and the radicals in their order.
#[allow(clippy::too_many_arguments)]
fn build<'py>(
    py: Python<'py>,
    pool: &Pool,
    classes: (&Bound<'py, PyAny>, &Bound<'py, PyAny>),
    plans: &[FlowPlan<'py>],
    radicals: Vec<SqrtSum>,
    skips: &[(Bound<'py, PyAny>, Skip)],
    unnamed: &[Bound<'py, PyAny>],
    texts: &Texts<'py>,
) -> PyResult<Bound<'py, PyAny>> {
    let run_class = classes.0.clone().unbind();
    let edge_class = classes.1.clone().unbind();
    let edge_slots: [Py<PyString>; 9] = EDGE_SLOTS.map(|name| PyString::intern(py, name).unbind());
    let run_slots: [Py<PyString>; 11] = RUN_SLOTS.map(|name| PyString::intern(py, name).unbind());
    let runs = PyDict::new(py);
    let edges = PyDict::new(py);
    let restarted = PyList::empty(py);
    let flow_of_run = PyDict::new(py);
    let frame_of_run = PyDict::new(py);
    let joins = PyDict::new(py);
    let cuts = PyList::empty(py);
    let mut radicals = radicals.into_iter();
    let mut lengths = Lengths { values: Vec::new(), objects: Vec::new() };
    for plan in plans {
        let flow_text = format!("flow:{}", plan.first_text);
        if let Some(chain) = &plan.cut_chain {
            cuts.append(PyTuple::new(py, [PyString::new(py, &flow_text).into_any(), plan.last.clone(), plan.first.clone(), chain.clone()])?)?;
        }
        let flow_key = PyString::new(py, &flow_text).into_any();
        let mut accumulated: Option<usize> = None;
        let mut previous_run: Option<Bound<'py, PyAny>> = None;
        for (position, entry) in plan.uses.iter().enumerate() {
            let Some(entry) = entry else {
                accumulated = None;
                previous_run = None;
                continue;
            };
            let chain_id = &entry.edges[entry.steps[0].edge].chain_id;
            if entry.restart {
                restarted.append(chain_id)?;
            }
            // `_use_runs_built(ordered, plan, radicals, accumulated)`
            let (use_runs, end) = flows::use_runs(&entry.steps, &mut radicals, &mut lengths.values, accumulated)
                .ok_or_else(|| PyRuntimeError::new_err("cftuv_native: the station radicals ran out"))?;
            accumulated = Some(end);
            // `(run id, s_origin)` of every run of the use, the runs in the table
            let mut made: Vec<(Bound<'py, PyAny>, Bound<'py, PyAny>)> = Vec::with_capacity(use_runs.len());
            for (number, run) in use_runs.iter().enumerate() {
                let step = &entry.steps[run.step];
                let edge = &entry.edges[step.edge];
                let covector = step.covector.as_ref().ok_or_else(|| PyRuntimeError::new_err("cftuv_native: a run without a covector"))?;
                let run_id = PyString::new(py, &format!("{}#run{}", entry.use_text, number)).into_any();
                let s_origin = lengths.object(py, pool, run.s_origin)?;
                let names = run.edges.iter().map(|index| entry.edges[*index].physical_edge_id.clone());
                let object = record(
                    py,
                    &run_class,
                    &run_slots,
                    [
                        run_id.clone(),
                        chain_id.clone(),
                        entry.use_id.clone(),
                        int_from_ibig(py, pool, &IBig::from(number))?,
                        if step.along { edge.start.clone() } else { edge.end.clone() },
                        PyTuple::new(py, [int_from_ibig(py, pool, &step.vector[0])?, int_from_ibig(py, pool, &step.vector[1])?])?.into_any(),
                        s_origin.clone(),
                        fresh_sqrt_sum_to_py(py, pool, &run.inverse)?,
                        PyTuple::new(py, [fraction_from_rat(py, pool, &covector[0])?, fraction_from_rat(py, pool, &covector[1])?])?.into_any(),
                        PyTuple::new(py, names)?.into_any(),
                        entry.lineage.clone(),
                    ],
                )?;
                runs.set_item(&run_id, object)?;
                made.push((run_id, s_origin));
            }
            for step in &entry.steps {
                let edge = &entry.edges[step.edge];
                let record = record(
                    py,
                    &edge_class,
                    &edge_slots,
                    [
                        PyString::new(py, &format!("{}#run{}", entry.use_text, step.run)).into_any(),
                        edge.chain_id.clone(),
                        entry.use_id.clone(),
                        edge.physical_edge_id.clone(),
                        edge.start.clone(),
                        edge.end.clone(),
                        edge.start_vertex.clone(),
                        edge.end_vertex.clone(),
                        PyBool::new(py, step.along).to_owned().into_any(),
                    ],
                )?;
                edges.set_item(PyTuple::new(py, [edge.region_id.clone(), edge.key.clone()])?, record)?;
            }
            if plan.size > 1 {
                let frame = if plan.closed && position == 0 { PyString::new(py, &format!("{flow_text}{}", texts.opening)).into_any() } else { flow_key.clone() };
                for (run_id, _) in &made {
                    flow_of_run.set_item(run_id, &flow_key)?;
                }
                for (run_id, _) in &made {
                    frame_of_run.set_item(run_id, &frame)?;
                }
            }
            let (Some((first_id, first_s)), Some((last_id, _))) = (made.first(), made.last()) else {
                return Err(PyRuntimeError::new_err("cftuv_native: a use without a run"));
            };
            if let Some(previous) = &previous_run {
                if !entry.steps[0].restart {
                    joins.set_item(PyTuple::new(py, [previous.clone(), first_id.clone()])?, first_s)?;
                }
            }
            previous_run = Some(last_id.clone());
        }
    }
    // the reason is the module's constant itself (`stations.SKIP_*`, handed over live), as the reference appends it
    let skips = PyList::new(
        py,
        skips.iter().map(|(use_id, reason)| PyTuple::new(py, [use_id.clone(), texts.skips[reason.index()].clone()])).collect::<PyResult<Vec<_>>>()?,
    )?;
    let unnamed = PyList::new(py, unnamed.iter().cloned())?;
    Ok(PyTuple::new(
        py,
        [runs.into_any(), edges.into_any(), restarted.into_any(), flow_of_run.into_any(), frame_of_run.into_any(), joins.into_any(), skips.into_any(), unnamed.into_any(), cuts.into_any()],
    )?
    .into_any())
}
