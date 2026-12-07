//! The flow tables of the chain station table (`stations._flow_tables`, STATION_FLOWS_NATIVE_V1) on plain values: the order of the edges of one
//! `ChainUse` (`_order_or_reason` with `_pair_index`), its steps (`_use_steps`: the vector in the direction of the use, `|d|_G^2`, the covector of a
//! new run, the radicands in the oracle's order), the radicals (`station_radicals_compute`) and the runs of a use (`_use_runs_built`), the lengths
//! by number so that runs which share one length in the oracle share it here too.
//!
//! No Python here: the PyO3 layer (`cftuv-python/src/station_flows.rs`) reads the loop edges, the uses and the flows and builds the records, and a
//! tick that keeps its domain resident can call the same functions. The radicals are the only exact work (`squarefree_split` on the session's
//! memory and budget, in the oracle's order, the first failure the last).

use std::collections::{BTreeMap, HashMap};

use cftuv_core::exact::{radical, ExactCtx, ExactError};
use cftuv_core::num::IBig;
use cftuv_core::rat::Rat;
use cftuv_core::sqrt_sum::SqrtSum;

use crate::coalesce::integer_line_class;

/// Why the oracle skips a use (`stations.SKIP_*`). The texts are not here: the caller holds the oracle's own constants, read live, and
/// [`Skip::index`] picks one (`SKIP_USE_NOT_IN_SNAPSHOT`, `SKIP_USE_EDGE_VERTEX_UNNAMED`, `SKIP_USE_EDGE_PAIR_UNRESOLVED`, in that order).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Skip {
    UseNotInSnapshot,
    EdgeVertexUnnamed,
    EdgePairUnresolved,
}

impl Skip {
    /// The position of the reason among the oracle's constants the caller holds.
    pub fn index(self) -> usize {
        match self {
            Skip::UseNotInSnapshot => 0,
            Skip::EdgeVertexUnnamed => 1,
            Skip::EdgePairUnresolved => 2,
        }
    }
}

/// One loop edge as the order and the steps read it: its lattice nodes in the direction of the loop and the names of its two map vertices.
pub struct FlowEdge {
    pub start: [IBig; 2],
    pub end: [IBig; 2],
    pub start_name: Option<String>,
    pub end_name: Option<String>,
}

/// One item of the order of a use: the loop edge, `along` (the loop runs the way the use does) and the restart flag.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Ordered {
    pub edge: usize,
    pub along: bool,
    pub restart: bool,
}

/// `_pair_index(vertices, closed)`: `(start, end) -> (position, forward)`, a pair met twice taken out (`None`), in the oracle's order of writes.
fn pair_index(names: &[String], closed: bool) -> HashMap<(&str, &str), Option<(usize, bool)>> {
    let mut pairs: Vec<(&str, &str)> = names.windows(2).map(|pair| (pair[0].as_str(), pair[1].as_str())).collect();
    if closed {
        if let (Some(last), Some(first)) = (names.last(), names.first()) {
            pairs.push((last.as_str(), first.as_str()));
        }
    }
    let mut index: HashMap<(&str, &str), Option<(usize, bool)>> = HashMap::with_capacity(2 * pairs.len());
    for (position, (first, second)) in pairs.into_iter().enumerate() {
        for (key, forward) in [((first, second), true), ((second, first), false)] {
            let value = if index.contains_key(&key) { None } else { Some((position, forward)) };
            index.insert(key, value);
        }
    }
    index
}

/// `_order_or_reason(context, chain_use, edges)` once the directed vertices of the use are read (`names`; the caller refuses a closed chain without
/// vertices, on which the oracle raises): the edges in the order of the use, or why the use is skipped.
pub fn order_or_reason(names: &[String], closed: bool, edges: &[FlowEdge]) -> Result<Vec<Ordered>, Skip> {
    let index = pair_index(names, closed);
    let mut placed: BTreeMap<usize, (usize, bool)> = BTreeMap::new();
    for (at, edge) in edges.iter().enumerate() {
        let (Some(start), Some(end)) = (edge.start_name.as_deref(), edge.end_name.as_deref()) else {
            return Err(Skip::EdgeVertexUnnamed);
        };
        let Some((position, forward)) = index.get(&(start, end)).copied().flatten() else {
            return Err(Skip::EdgePairUnresolved);
        };
        if placed.insert(position, (at, forward)).is_some() {
            return Err(Skip::EdgePairUnresolved);
        }
    }
    let mut previous: Option<usize> = None;
    Ok(placed
        .into_iter()
        .map(|(position, (edge, along))| {
            // `position != previous + 1` with `previous = -1` at the start
            let restart = previous.map_or(position != 0, |previous| position != previous + 1);
            previous = Some(position);
            Ordered { edge, along, restart }
        })
        .collect())
}

/// `length_squared_g(gram, vector)`: `g00 dx dx + 2 g01 dx dy + g11 dy dy` (exact: the order of the operations cannot change the value).
pub fn length_squared(gram: &[Rat; 3], vector: &[IBig; 2]) -> Rat {
    let dx = Rat::from_int(vector[0].clone());
    let dy = Rat::from_int(vector[1].clone());
    gram[0].mul(&dx).mul(&dx).add(&Rat::from_i64(2).mul(&gram[1]).mul(&dx).mul(&dy)).add(&gram[2].mul(&dy).mul(&dy))
}

/// One step of `_use_steps` without its record: the edge, its direction and restart, the vector in the direction of the use, `|d|_G^2`, the
/// covector of a new run (`None`: the edge continues the run) and the number of the run of the edge.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Step {
    pub edge: usize,
    pub along: bool,
    pub restart: bool,
    pub vector: [IBig; 2],
    pub squared: Rat,
    pub covector: Option<[Rat; 2]>,
    pub run: usize,
}

/// `_use_steps(chain_use, chain, ordered, gram, radicands)` without the records: the steps of a non-empty order, and the radicands appended where
/// the oracle appends them (`1/|d|^2` of a new run, then `|d|^2` of the edge, each only when the length is not zero).
pub fn use_steps(edges: &[FlowEdge], ordered: &[Ordered], gram: &[Rat; 3], radicands: &mut Vec<Rat>) -> Vec<Step> {
    let mut steps = Vec::with_capacity(ordered.len());
    let mut previous: Option<(Rat, Rat, Rat)> = None;
    let mut runs = 0usize;
    for item in ordered {
        if item.restart {
            previous = None;
        }
        let edge = &edges[item.edge];
        let (from, to) = if item.along { (&edge.start, &edge.end) } else { (&edge.end, &edge.start) };
        let vector = [&to[0] - &from[0], &to[1] - &from[1]];
        let line = integer_line_class(&[from[0].clone(), from[1].clone(), to[0].clone(), to[1].clone()]);
        let squared = length_squared(gram, &vector);
        // `line is None or line != previous_class` (a class never equals `None`)
        let fresh = match (&line, &previous) {
            (Some(line), Some(before)) => line != before,
            _ => true,
        };
        let mut covector = None;
        if fresh {
            if let Ok(inverse) = Rat::one().div(&squared) {
                radicands.push(inverse);
            }
            let x = Rat::from_int(vector[0].clone());
            let y = Rat::from_int(vector[1].clone());
            covector = Some([gram[0].mul(&x).add(&gram[1].mul(&y)), gram[1].mul(&x).add(&gram[2].mul(&y))]);
            runs += 1;
            previous = line;
        }
        if !squared.is_zero() {
            radicands.push(squared.clone());
        }
        steps.push(Step { edge: item.edge, along: item.along, restart: item.restart, vector, squared, covector, run: runs - 1 });
    }
    steps
}

/// `station_radicals_compute(radicands, budget)`: `SqrtSumV1.radical(1, value, budget)` of every radicand in order; the first failure stops the
/// count (the radicals before it are paid, as in the oracle's loop).
pub fn radicals(ctx: &mut ExactCtx<'_>, radicands: &[Rat]) -> Result<Vec<SqrtSum>, ExactError> {
    let one = Rat::one();
    radicands.iter().map(|value| radical(ctx, &one, value)).collect()
}

/// One run of a use: its first step, its `s_origin` by number in the lengths of the call, `1 / |direction|_G` and the loop edges of the run.
#[derive(Debug, Clone)]
pub struct Run {
    pub step: usize,
    pub s_origin: usize,
    pub inverse: SqrtSum,
    pub edges: Vec<usize>,
}

/// `_use_runs_built(ordered, plan, radicals, accumulated)`: the runs of one use, its radicals taken in order from `radicals`; `accumulated` is the
/// length (by number in `lengths`) the use starts from, `None` a new zero. A new length is a new number: a zero at the start and at every restart, a
/// sum after every edge whose length is not zero. Returns the runs and the length at the end of the use; `None` if the radicals ran out.
pub fn use_runs(steps: &[Step], radicals: &mut impl Iterator<Item = SqrtSum>, lengths: &mut Vec<SqrtSum>, accumulated: Option<usize>) -> Option<(Vec<Run>, usize)> {
    let fresh = |lengths: &mut Vec<SqrtSum>, value: SqrtSum| {
        lengths.push(value);
        lengths.len() - 1
    };
    let mut current = match accumulated {
        Some(number) => number,
        None => fresh(lengths, SqrtSum::zero()),
    };
    let mut runs: Vec<Run> = Vec::new();
    for (index, step) in steps.iter().enumerate() {
        if step.restart {
            current = fresh(lengths, SqrtSum::zero());
        }
        if step.covector.is_some() {
            let inverse = if step.squared.is_zero() { SqrtSum::zero() } else { radicals.next()? };
            runs.push(Run { step: index, s_origin: current, inverse, edges: Vec::new() });
        }
        if let Some(run) = runs.last_mut() {
            run.edges.push(step.edge);
        }
        if !step.squared.is_zero() {
            let sum = lengths[current].add(&radicals.next()?);
            current = fresh(lengths, sum);
        }
    }
    Some((runs, current))
}
