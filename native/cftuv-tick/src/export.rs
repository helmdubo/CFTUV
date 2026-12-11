//! Exact preparation of a complete patch from the typed bridge produced by the source compiler.
mod channels;
pub mod metric;
mod region;
pub mod snapshot;
#[cfg(test)]
mod tests;
mod walls;

use crate::{
    planar::Exact,
    prepare::{bridge_failure, compile, CompiledDomain, DomainFacts, TopologyFacts},
    Decline, OpenedWire,
};
use cftuv_canon::budget::WorkBudget;
use cftuv_core::rat::Rat;
use cftuv_domain_topology::{ArrivalFan, ArrivalLaw, RegionBridge};
use cftuv_prepared::{Identity, Law, Region, SnapshotFacts, StationLaw};
use num_bigint::BigInt;
use num_rational::BigRational;

use region::AttemptFailure;
pub use region::{preparation_budget, prepare_region, RegionFailure, DOMAIN_WORK_CAP};

type Coord = [BigRational; 2];

/// Pre-metric input of one complete request on the owner patch.
pub struct SnapshotInput {
    pub identity: Identity,
    pub snapshot: SnapshotFacts,
    pub station_law: StationLaw,
    pub laws: Vec<(String, Law)>,
    pub topology: TopologyFacts,
}

pub fn prepare_snapshot(
    input: SnapshotInput,
    report: &mut RetryReport,
) -> Result<OpenedWire, metric::MetricFailure> {
    *report = RetryReport::default();
    let metric = metric::resolve(&input.identity, &input.snapshot, &input.topology.triangles)?;
    prepare_resolved(input, metric, report)
}

/// After metric-dependent angular decisions, reuse the same chart without another snap.
pub fn prepare_resolved(
    input: SnapshotInput,
    metric: metric::Metric,
    report: &mut RetryReport,
) -> Result<OpenedWire, metric::MetricFailure> {
    let SnapshotInput {
        identity,
        snapshot,
        station_law,
        laws,
        mut topology,
    } = input;
    topology.base_scale = metric.base_scale;
    topology.metric_id = metric.metric_id;
    topology.band = metric.band;
    topology.chart_ends = metric.chart_ends;
    topology.chart_cycles = metric.chart_cycles;
    let facts = DomainFacts {
        identity,
        snapshot,
        frame: metric.frame,
        admission: metric.admission,
        grid: metric.grid,
        station_law,
        laws,
        surface: metric.lift_refusal,
        opposed: metric.opposed,
    };
    Ok(prepare_with_lift(facts, topology, report, metric.recipe)?)
}

/// Diagnostics of the retry that supplied the answer. The work budget includes every attempt.
#[derive(Debug, Default, PartialEq, Eq)]
pub struct RetryReport {
    pub plan_counters: Vec<(String, i64)>,
    pub creeping_walls: u64,
    pub notches: u64,
    pub refused_notches: u64,
    pub max_error_microdeg: u64,
    pub channels: u64,
    pub refused_channels: u64,
    pub min_distance_micro: u64,
}

impl RetryReport {
    pub fn counters(&self) -> impl Iterator<Item = (&'static str, u64)> {
        [
            ("CONVEYOR_WALL_CREEP_V1_WALLS", self.creeping_walls),
            ("CONVEYOR_WALL_CREEP_V1_T_NOTCHES", self.notches),
            (
                "CONVEYOR_WALL_CREEP_V1_T_NOTCHES_REFUSED",
                self.refused_notches,
            ),
            (
                "CONVEYOR_WALL_CREEP_V1_T_NOTCH_MAX_ERROR_MICRODEG",
                self.max_error_microdeg,
            ),
            ("CONVEYOR_HOLE_CHANNEL_V1_CHANNELS", self.channels),
            ("CONVEYOR_HOLE_CHANNEL_V1_REFUSED", self.refused_channels),
            (
                "CONVEYOR_HOLE_CHANNEL_V1_MIN_DISTANCE_MICRO",
                self.min_distance_micro,
            ),
        ]
        .into_iter()
        .filter(|(_, v)| *v != 0)
    }
}

/// Unsnapped input of the same domain, retained so that only a failed propagation changes its walls.
pub struct RegionInput<'a> {
    pub id: &'a str,
    pub bridge: &'a RegionBridge,
    pub contours: &'a [Vec<Coord>],
    pub laws: &'a [ArrivalLaw],
    pub fans: &'a [ArrivalFan],
    pub scale: &'a BigInt,
    pub inverse_gram: &'a [Rat; 4],
}

pub fn prepare_compiled(
    domain: &CompiledDomain,
    budget: &mut WorkBudget,
    report: &mut RetryReport,
) -> Result<Region, RegionFailure> {
    let (contours, laws, fans, scale) = domain.retry_inputs();
    RegionInput {
        id: &domain.region_id,
        bridge: &domain.bridge,
        contours,
        laws,
        fans,
        scale,
        inverse_gram: &domain.facts.frame.inverse_gram,
    }
    .prepare(budget, report)
}

/// One native invocation per request and domain. No intermediate wire or host-owned geometry.
pub fn prepare_domain(
    facts: DomainFacts,
    topology: TopologyFacts,
    report: &mut RetryReport,
) -> Result<OpenedWire, Decline> {
    prepare_with_lift(facts, topology, report, None)
}

fn prepare_with_lift(
    facts: DomainFacts,
    topology: TopologyFacts,
    report: &mut RetryReport,
    recipe: Option<metric::Recipe>,
) -> Result<OpenedWire, Decline> {
    *report = RetryReport::default();
    let mut budget = preparation_budget(&facts.identity.patch_domain_id);
    let prepared = compile(facts, topology).and_then(|mut domain| {
        let region = prepare_compiled(&domain, &mut budget, report);
        report.plan_counters = std::mem::take(&mut domain.counters);
        let region = region?;
        if let Some(recipe) = recipe {
            let scale = i64::try_from(domain.retry_inputs().3)
                .map_err(|_| Decline::Input("SURFACE_SCALE_RANGE".into()))?;
            domain.facts.surface = Some(recipe.surface(scale));
        }
        domain
            .finish(region, budget)
            .map_err(RegionFailure::Declined)
    });
    match prepared {
        Ok(answer) => Ok(answer),
        Err(RegionFailure::Refused(refusal)) => Ok(OpenedWire::Refused(refusal)),
        Err(RegionFailure::Declined(error)) => Err(error),
    }
}

impl RegionInput<'_> {
    pub fn prepare(
        &self,
        budget: &mut WorkBudget,
        report: &mut RetryReport,
    ) -> Result<Region, RegionFailure> {
        *report = RetryReport::default();
        let mut state = Exact::default();
        let mut ctx = state.ctx(budget);
        match region::run(self.id, self.bridge, self.bridge, &mut ctx) {
            Err(AttemptFailure::Incomplete(_)) if !self.bridge.walls().is_empty() => {}
            first => return first.map_err(AttemptFailure::finish),
        }
        let moving = walls::creep(
            self.bridge,
            self.contours,
            self.laws,
            self.inverse_gram,
            report,
        )?;
        match region::run(self.id, &moving, self.bridge, &mut ctx) {
            Err(AttemptFailure::Incomplete(_))
                if report.creeping_walls > 0 && self.contours.len() > 1 => {}
            second => return second.map_err(AttemptFailure::finish),
        }
        *report = RetryReport::default();
        let contours = channels::channel_holes(self, report)?;
        let source = RegionBridge::build(&contours, self.scale.clone(), self.laws, self.fans)
            .map_err(|message| bridge_failure(self.id, message))?;
        let cut = walls::creep(&source, &contours, self.laws, self.inverse_gram, report)?;
        region::run(self.id, &cut, &source, &mut ctx).map_err(AttemptFailure::finish)
    }
}
