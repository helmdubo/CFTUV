//! Exact station runs. Each path starts at zero, with one explicit cut for a closed path.
use std::collections::{BTreeSet, HashMap};

use cftuv_canon::{CanonMemory, WorkBudget};
use cftuv_core::{
    exact::ExactCtx,
    num::IBig,
    products::ProductMemo,
    sqrt_sum::{SignCounts, SqrtSum},
};
use cftuv_mesh::flows::{order_or_reason, radicals, use_runs, use_steps, Skip};
use cftuv_prepared::{Name, Node, StationEdge, StationRun, StationTable, StationsMemory, FLOW_KEY_PREFIX};

use super::joins::Successors;
use super::stations::{key, skip, Counters, Uses};
use crate::Decline;

fn ordered_flows(uses: &Uses, links: Successors) -> Vec<(Vec<Name>, bool)> {
    let mut seen = BTreeSet::new();
    let mut paths = Vec::new();
    for closed in [false, true] {
        for start in uses.keys() {
            if seen.contains(start) || (!closed && links.previous.contains(start)) {
                continue;
            }
            let mut path = Vec::new();
            let mut cursor = start;
            while seen.insert(cursor.clone()) {
                path.push(cursor.clone());
                let Some(next) = links.next.get(cursor) else { break };
                cursor = next;
            }
            paths.push((path, closed));
        }
    }
    paths
}

fn node([x, y]: &[IBig; 2]) -> Result<Node, Decline> {
    let small = |v: &IBig| i64::try_from(v).map_err(|_| Decline::Input("STATIONS_LATTICE_RANGE".into()));
    Ok((small(x)?, small(y)?))
}

#[derive(Default)]
struct Built {
    unnamed: BTreeSet<Name>,
    restarted: BTreeSet<Name>,
    edge_index: HashMap<[i64; 4], usize>,
}

impl Built {
    fn flow(
        &mut self,
        ctx: &mut ExactCtx<'_>,
        table: &mut StationTable,
        region: &Name,
        uses: &Uses,
        path: &[Name],
        closed: bool,
    ) -> Result<(), Decline> {
        let flow: Name = format!("{FLOW_KEY_PREFIX}{}", path[0]).into();
        if closed {
            table.cuts.push([
                flow.clone(),
                path[path.len() - 1].clone(),
                path[0].clone(),
                uses[&path[0]].chain.clone(),
            ]);
        }
        let mut previous: Option<Name> = None;
        let mut accumulated: Option<SqrtSum> = None;
        for (position, id) in path.iter().enumerate() {
            let usage = &uses[id];
            let ordered = usage
                .vertices
                .as_deref()
                .ok_or(Skip::UseNotInSnapshot)
                .and_then(|vertices| order_or_reason(vertices, usage.closed, &usage.edges));
            let ordered = match ordered {
                Ok(ordered) => ordered,
                Err(reason) => {
                    let text = match reason {
                        Skip::UseNotInSnapshot => "CHAIN_USE_NOT_IN_SNAPSHOT",
                        Skip::EdgeVertexUnnamed => "USE_EDGE_VERTEX_UNNAMED",
                        Skip::EdgePairUnresolved => "USE_EDGE_PAIR_UNRESOLVED",
                    };
                    skip(table, id, text);
                    self.unnamed.insert(usage.chain.clone());
                    accumulated = None;
                    previous = None;
                    continue;
                }
            };
            if ordered.iter().any(|item| item.restart) {
                self.restarted.insert(usage.chain.clone());
            }
            let mut values = Vec::new();
            let steps = use_steps(&usage.edges, &ordered, &table.gram, &mut values);
            let mut roots = radicals(ctx, &values)
                .map_err(|error| Decline::Input(format!("STATIONS_RADICAL: {error:?}")))?
                .into_iter();
            let mut lengths: Vec<_> = accumulated.take().into_iter().collect();
            let current = (!lengths.is_empty()).then_some(0);
            let (runs, end) = use_runs(&steps, &mut roots, &mut lengths, current)
                .ok_or_else(|| Decline::Internal("STATIONS_RADICAL_COUNT".into()))?;
            if runs.is_empty() || roots.next().is_some() {
                return Err(Decline::Internal("STATIONS_STEP_COUNT".into()));
            }
            let frame: Name = if closed && position == 0 {
                format!("{flow}@opening").into()
            } else {
                flow.clone()
            };
            let offset = table.runs.len();
            for run in runs {
                let step = &steps[run.step];
                let edge = &usage.edges[step.edge];
                let [x, y] = step
                    .covector
                    .as_ref()
                    .ok_or_else(|| Decline::Internal("STATIONS_COVECTOR".into()))?;
                let run_id: Name = format!("{id}#run{}", step.run).into();
                if path.len() > 1 {
                    table.flow_of_run.push((run_id.clone(), flow.clone()));
                    table.frame_of_run.push((run_id.clone(), frame.clone()));
                }
                table.runs.push(StationRun {
                    run_id,
                    run_index: step.run as i64,
                    chain_id: usage.chain.clone(),
                    chain_use_id: id.clone(),
                    origin: node(if step.along { &edge.start } else { &edge.end })?,
                    direction: node(&step.vector)?,
                    s_origin: lengths[run.s_origin].clone(),
                    inverse_length: run.inverse,
                    covector: (x.clone(), y.clone()),
                    physical_edge_ids: run.edges.iter().map(|&at| usage.physical_edges[at].clone()).collect(),
                    lineage_ids: usage.lineage.clone(),
                });
            }
            for step in &steps {
                let edge = &usage.edges[step.edge];
                let (start, end) = (node(&edge.start)?, node(&edge.end)?);
                let key = key(start, end);
                let record = StationEdge {
                    region_id: region.clone(),
                    key,
                    run_id: table.runs[offset + step.run].run_id.clone(),
                    chain_id: usage.chain.clone(),
                    chain_use_id: id.clone(),
                    physical_edge_id: usage.physical_edges[step.edge].clone(),
                    start,
                    end,
                    along_chain_use: step.along,
                    start_vertex_id: edge.start_name.as_deref().map(Name::from),
                    end_vertex_id: edge.end_name.as_deref().map(Name::from),
                };
                let slot = *self.edge_index.entry(key).or_insert(table.edges.len());
                if slot == table.edges.len() {
                    table.edges.push(record);
                } else {
                    table.edges[slot] = record;
                }
            }
            if let Some(before) = previous.filter(|_| !steps[0].restart) {
                let first = &table.runs[offset];
                table
                    .joins
                    .push(((before, first.run_id.clone()), first.s_origin.clone()));
            }
            previous = table.runs.last().map(|run| run.run_id.clone());
            accumulated = Some(lengths.swap_remove(end));
        }
        Ok(())
    }
}

pub(super) fn build(
    table: &mut StationTable,
    region: &Name,
    uses: &Uses,
    links: Successors,
    counts: &mut Counters,
) -> Result<(StationsMemory, [u64; 6]), Decline> {
    // This is the isolated cold count used to price a memo hit. The tick charges this price to its own bounded budget.
    let mut budget = WorkBudget::unlimited();
    budget.stage = "MATERIALIZE".into();
    let mut memory = CanonMemory::new();
    let mut signs = SignCounts::default();
    let mut products = ProductMemo::default();
    let mut ctx = ExactCtx {
        memory: &mut memory,
        budget: &mut budget,
        counts: &mut signs,
        products: &mut products,
    };
    let mut built = Built::default();
    for (path, closed) in ordered_flows(uses, links) {
        counts.flows += usize::from(path.len() > 1);
        built.flow(&mut ctx, table, region, uses, &path, closed)?;
    }
    table.unnamed_chain_ids = built.unnamed.into_iter().collect();
    table.restart_chain_ids = built.restarted.into_iter().collect();
    let state = memory.export_state();
    Ok((
        StationsMemory {
            factorizations: state.factorization,
            squarefree: state.squarefree,
            supports: state.support,
            primes: state.known_primes,
        },
        budget.articles(),
    ))
}
