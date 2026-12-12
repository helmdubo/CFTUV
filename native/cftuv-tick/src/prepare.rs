//! Compile one request on one patch. The graph and the materializer share the original chart.
mod angles;
mod compiler;
mod density;
pub(crate) use compiler::bridge_failure;
pub use compiler::{compile, CompiledDomain};
mod flows;
mod graph;
mod joins;
mod stations;
#[cfg(test)]
mod tests;

use crate::export::RegionFailure;
use crate::{Decline, OpenedWire, PreparedDomain};
use cftuv_canon::budget::{BudgetMode, WorkBudget};
use cftuv_core::rat::Rat;
use cftuv_domain_topology::{
    ArrivalFan, ArrivalLaw, Failure, Metric, PreparedSupports, RegionBridge, SourcePreparation,
};
use cftuv_prepared::{
    ChordBinding, MaterializeFacts, PlanFacts, PreparationRefusalV1, PreparedDomainV1, Region, ReplayedProgram,
};
use num_bigint::BigInt;
use num_rational::BigRational;
use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;

use cftuv_domain_topology::{AngularSector, Band, Constraint, Corner, Declaration, Junction, Terminal};
use cftuv_prepared::{Admission, Frame, Grid, Identity, Law, OpposedTriangle, SnapshotFacts, StationLaw, SurfaceLift};

/// The immutable host facts, evaluated metric, and request laws supplied by EXPORT.
pub struct DomainFacts {
    pub identity: Identity,
    pub snapshot: SnapshotFacts,
    pub frame: Frame,
    pub admission: Admission,
    pub grid: Grid,
    pub station_law: StationLaw,
    pub surface: Option<SurfaceLift>,
    pub opposed: Vec<OpposedTriangle>,
    pub laws: Vec<(String, Law)>,
}

/// Additional analysis and policy facts. The graph takes all selected uses of the patch together.
#[derive(Default)]
pub struct TopologyFacts {
    pub base_scale: i64,
    pub metric_id: String,
    pub selected: BTreeSet<String>,
    pub sectors: Vec<[String; 2]>,
    pub launches: BTreeMap<String, String>,
    pub profile_policy: String,
    pub max_subturn: String,
    pub source_lineage: BTreeMap<String, BTreeSet<String>>,
    pub record_lineage: BTreeMap<String, BTreeSet<String>>,
    pub corners: Vec<Corner>,
    pub section_vertices: BTreeSet<String>,
    pub angular_sectors: BTreeMap<String, AngularSector>,
    /// Owner-side rotation sign by sector.
    pub turns: BTreeMap<String, i8>,
    pub junctions: Vec<Junction>,
    pub terminals: Vec<Terminal>,
    pub constraints: Vec<Constraint>,
    /// Triangle id, source face id, and the three vertices in the original snapshot.
    pub triangles: Vec<(String, String, [String; 3])>,
    pub band: Option<Band>,
    pub chart_ends: Vec<[String; 4]>,
    /// Only the face cycles changed by a chart cut.
    pub chart_cycles: BTreeMap<String, Vec<String>>,
    pub declarations: BTreeMap<String, Vec<Declaration>>,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Treatment {
    Join,
    FoldMiter,
    SectionMiter,
    ZeroMiter,
    SharpBevel,
    UnprovenBevel,
    Angular,
}

struct CornerDecision {
    vertex: String,
    incoming: String,
    outgoing: String,
    treatment: Treatment,
}

#[derive(Default)]
struct Relations {
    records: BTreeMap<String, BTreeSet<String>>,
    reflex: BTreeMap<String, BTreeSet<String>>,
    corners: BTreeMap<String, CornerDecision>,
}

impl Relations {
    fn shared(&self, owner: &str, a: &str, b: &str) -> bool {
        let (Some(first), Some(second)) = (self.records.get(a), self.records.get(b)) else {
            return false;
        };
        let prefix = format!("chain-source:{owner}:");
        first.intersection(second).any(|record| record.starts_with(&prefix))
    }
}

struct DensityInput<'a> {
    supports: &'a PreparedSupports,
    facts: &'a DomainFacts,
    relation: &'a Corner,
    first: &'a str,
    last: &'a str,
    orientation: i8,
    spec_id: &'a str,
    selection_id: &'a str,
    q: u8,
    bucket: u8,
    hidden: u8,
    deviation: Option<[String; 2]>,
    base_scale: i64,
    scale: i64,
    refinement: Option<u32>,
}

#[derive(Default)]
struct DensityChoice {
    count: i32,
    canonical: Option<(String, String)>,
    rays: Option<Vec<(i64, i64)>>,
    bound: Vec<(i32, [BigInt; 2])>,
    bound_count: usize,
    noise_refused: bool,
    band_refused: bool,
    exact_limit_lifted: bool,
    rays_refused: bool,
}
