//! The coverage of a domain at the width (TICK_DOMAIN_NATIVE_V1, slice B3a): `wavefront.conveyor.conveyor_coverage` on the prepared wire.
//!
//! The steps are the reference's, on values only:
//!
//! 1. the strip instance names at the width: the Rust resolver of the replayed program (`DomainPreparation::resolve_alphas`,
//!    RESOLVE_ALPHAS_NATIVE_V1) over the strips of the wire (`PlanFacts::strips`); its `Defer` is a decline by name;
//! 2. per region, `_coverage_at(partition, alpha * lattice scale, budget, store)` (`cftuv_core::coverage::coverage_at`) on a FRESH canonicalization
//!    memory (the reference's `isolated_factorization_memory`), every region on the ONE budget forked from the wire's PREPARE budget (stage
//!    `COVERAGE`); no universe store: under RUST_DOMAIN_WORK_BUDGET_V1 a store hit pays the price the miss paid on an empty memory, which is what
//!    computing on the fresh memory pays, so the store is a speed-up for later, not a different answer;
//! 3. the faces named by their owner spec (`face_spec_ids`, else `owner_by_edge`) and the strip instance of that spec.
//!
//! The band chart's reach wall (`_coverage_refusal`) is not read here: a reach-limited band chart writes no wire (`PREPARED_WIRE_REACH_LIMITED`,
//! `cftuv/envelope_prepared_wire.py`), so its domain stays on the reference for the whole drag.
//!
//! What this module declines is named, and every decline but the resolver's `Defer` is a fact of the wire, not of the width.

use std::collections::BTreeMap;
use std::sync::Arc;

use cftuv_canon::budget::WorkBudget;
use cftuv_canon::CanonError;
use cftuv_core::coverage::{self, Answer, Area, Clipped, CoverageError, Partition, Point, Refusal, Vertex};
use cftuv_core::coverage_template::{record_template, TemplateFace, Yield};
use cftuv_core::exact::{ExactCtx, ExactError, UniverseStore};
use cftuv_core::num::IBig;
use cftuv_core::products::ProductMemo;
use cftuv_core::rat::Rat;
use cftuv_core::sqrt_sum::{SignCounts, SqrtSum};
use cftuv_domain_topology::{AlphaSpec, Resolution};
use cftuv_prepared::{EdgeKey, ReplayedProgram};

use crate::domain::PreparedDomain;
use crate::Decline;

/// `ConveyorOutcome` values the coverage of a prepared domain can end with here.
pub const CONVEYOR_EXACT: &str = "EXACT";
pub const CONVEYOR_DID_NOT_CLOSE: &str = "COVERAGE_DID_NOT_CLOSE";
pub const CONVEYOR_EXHAUSTED: &str = "EXACT_CANONICALIZATION_WORK_BUDGET_EXHAUSTED";
/// `CoverageOutcome` values.
pub const COVERAGE_EXACT: &str = "EXACT";
pub const COVERAGE_PARTITION_NOT_EXACT: &str = "PARTITION_IS_NOT_EXACT";
pub const COVERAGE_ALPHA_NEGATIVE: &str = "ALPHA_IS_NEGATIVE";
/// The budget law the exhaustion detail names.
pub const BUDGET_LAW: &str = "RUST_DOMAIN_WORK_BUDGET_V1";

/// One covered face (`ConveyorFaceCoverageV1` with its contour, `FaceCoverageV1.points`).
#[derive(Debug, Clone, PartialEq)]
pub struct CoveredFace {
    pub owner: EdgeKey,
    pub spec_id: String,
    pub instance_id: Option<String>,
    pub points: Vec<Point>,
    pub doubled_area: SqrtSum,
}

/// `ConveyorRegionCoverageV1`: `region` is the index of the region on the wire.
#[derive(Debug, Clone, PartialEq)]
pub struct RegionCoverage {
    pub region: usize,
    pub outcome: &'static str,
    pub detail: String,
    pub faces: Vec<CoveredFace>,
    pub doubled_area: SqrtSum,
    pub polygon_doubled_area: IBig,
}

/// `ConveyorCoverageV1` of a prepared domain at one width.
#[derive(Debug, Clone)]
pub struct DomainCoverage {
    pub outcome: &'static str,
    pub detail: String,
    /// The width in metres and in lattice units.
    pub alpha: Rat,
    pub lattice_alpha: Rat,
    pub regions: Vec<RegionCoverage>,
    pub doubled_area: SqrtSum,
    pub polygon_doubled_area: IBig,
    /// The budget after the coverage (`None`: the preparation ran without one).
    pub budget: Option<WorkBudget>,
}

/// What the coverage of one domain keeps between widths: the partitions in the native form (their per-face caches are pure functions of the
/// partition, `cftuv_core::coverage::Face`) and the product memory (a pure cache).
#[derive(Default)]
pub struct CoverageMemo {
    partitions: Option<Vec<Option<Arc<Partition>>>>,
    products: ProductMemo,
}

impl CoverageMemo {
    /// The partitions of the wire's regions in the native form, converted once (`None`: a region without a partition).
    pub(crate) fn partitions(&mut self, prepared: &PreparedDomain) -> &[Option<Arc<Partition>>] {
        self.partitions.get_or_insert_with(|| {
            prepared.wire().regions.iter().map(|region| region.partition.as_ref().map(|partition| Arc::new(partition.to_core()))).collect()
        })
    }
}

fn unsupported(text: impl Into<String>) -> Decline {
    Decline::Unsupported(text.into())
}

/// `ExactScalar.from_value(Fraction)`: the srepr of a rational.
pub fn exact_scalar_text(value: &Rat) -> String {
    if *value.denominator() == cftuv_core::num::UBig::ONE {
        format!("Integer({})", value.numerator())
    } else {
        format!("Rational({}, {})", value.numerator(), value.denominator())
    }
}

/// The strip specs of the resolver (`resident_resolution`): one front component per ChainUse, the use of this domain and owner. A spec with
/// two components, a use of another domain or a missing chain is the reference's own path: declined (a fact of the wire).
pub fn alpha_specs(prepared: &PreparedDomain) -> Result<Vec<AlphaSpec>, Decline> {
    let wire = prepared.wire();
    let mut specs: Vec<AlphaSpec> = Vec::with_capacity(wire.plan.strips.len());
    for (spec, use_id, component) in &wire.plan.strips {
        if specs.last().is_some_and(|last| last.spec == *spec) {
            return Err(unsupported(format!("RESOLVE_ALPHAS:SPEC_COMPONENTS: {spec:.80}")));
        }
        let usage = wire.snapshot.uses.binary_search_by(|item| item.use_id.as_str().cmp(use_id)).ok().map(|at| &wire.snapshot.uses[at]);
        let Some(usage) = usage else {
            return Err(unsupported(format!("RESOLVE_ALPHAS:USE_MISSING: {use_id:.80}")));
        };
        if usage.patch_domain_id != wire.identity.patch_domain_id || usage.owner_patch_id != wire.identity.owner_patch_id {
            return Err(unsupported(format!("RESOLVE_ALPHAS:USE_OF_ANOTHER_DOMAIN: {use_id:.80}")));
        }
        if wire.snapshot.chains.binary_search_by(|item| item.chain_id.as_str().cmp(&usage.chain_id)).is_err() {
            return Err(unsupported(format!("RESOLVE_ALPHAS:CHAIN_MISSING: {:.80}", usage.chain_id)));
        }
        specs.push(AlphaSpec { spec: spec.clone(), use_id: use_id.clone(), component: component.clone() });
    }
    Ok(specs)
}

/// The strip instance names at the width (`_instance_ids_by_spec`): spec id -> instance id.
pub fn instance_names(program: &ReplayedProgram, specs: &[AlphaSpec], alpha: &Rat) -> Result<BTreeMap<String, String>, Decline> {
    if specs.is_empty() {
        // no strip: either resolver names nothing
        return Ok(BTreeMap::new());
    }
    let Some(supports) = program.supports.as_ref() else {
        return Err(unsupported("RESOLVE_ALPHAS:NO_SUPPORTS"));
    };
    match program.domain.resolve_alphas(supports, specs, alpha, &exact_scalar_text(alpha)) {
        Resolution::Names { names, .. } => Ok(names),
        // the resolver defers by the width (only contacts with a non-positive side reach its checks, `alphas.rs`): the domain leaves the tick
        // at this width, a named one-way transition (`Decline::AtWidth`), never a fact of the wire
        Resolution::Defer(why) => Err(Decline::AtWidth(unsupported(format!("RESOLVE_ALPHAS:DEFER: {why:.120}")).reason())),
    }
}

fn exhausted_detail(budget: &WorkBudget, error: &cftuv_canon::Exhausted) -> String {
    format!(
        "{BUDGET_LAW}: the exact work budget of {} ({}) is exhausted by {} on radicand {} ({} of {})",
        budget.stage,
        budget.domain_id,
        error.operation.as_str(),
        error.radicand,
        budget.spent(),
        budget.cap.map_or_else(|| "no cap".to_owned(), |cap| cap.to_string())
    )
}

/// The coverage of the domain at `alpha` (metres). `budget` is the tick's budget (forked from the wire's PREPARE budget by the caller).
pub fn domain_coverage(
    prepared: &PreparedDomain,
    program: &ReplayedProgram,
    memo: &mut CoverageMemo,
    alpha: &Rat,
    budget: Option<WorkBudget>,
) -> Result<DomainCoverage, Decline> {
    Ok(coverage_of(prepared, program, memo, alpha, budget, false)?.0)
}

/// What the recorder of a step width made of one region (TICK_CERTIFICATE_FLAT_V1): the template of its partition
/// (`cftuv_core::coverage_template::record_template` on the memory and the traces of the region's own call), or why the native recorder yields.
pub type Recorded = Result<Vec<TemplateFace>, Yield>;

/// [`domain_coverage`] of a recording width (`step._Recorder`): the same coverage (the trace only records: the budget and the answer are the same) and,
/// per region of the wire, the template recorded on its EXACT coverage (`None`: the region's coverage is not EXACT, the recorder records nothing).
pub fn recorded_coverage(
    prepared: &PreparedDomain,
    program: &ReplayedProgram,
    memo: &mut CoverageMemo,
    alpha: &Rat,
    budget: Option<WorkBudget>,
) -> Result<(DomainCoverage, Vec<Option<Recorded>>), Decline> {
    coverage_of(prepared, program, memo, alpha, budget, true)
}

fn coverage_of(
    prepared: &PreparedDomain,
    program: &ReplayedProgram,
    memo: &mut CoverageMemo,
    alpha: &Rat,
    budget: Option<WorkBudget>,
    record: bool,
) -> Result<(DomainCoverage, Vec<Option<Recorded>>), Decline> {
    let wire = prepared.wire();
    let scale = wire.frame.lattice_scale.clone().unwrap_or_else(|| Rat::from_int(IBig::ONE));
    let lattice_alpha = alpha.mul(&scale);
    let specs = alpha_specs(prepared)?;
    let names = instance_names(program, &specs, alpha)?;
    let budgeted = budget.is_some();
    let mut budget = budget.map(|mut budget| {
        budget.stage = "COVERAGE".to_owned();
        budget
    });
    let mut unbudgeted = WorkBudget::unlimited();
    let partitions: Vec<Option<Arc<Partition>>> = memo.partitions(prepared).to_vec();
    let mut regions = Vec::with_capacity(wire.regions.len());
    let mut templates = Vec::with_capacity(if record { wire.regions.len() } else { 0 });
    for (index, (region, partition)) in wire.regions.iter().zip(partitions).enumerate() {
        let (Some(facts), Some(partition)) = (region.partition.as_ref(), partition) else {
            return Err(Decline::Input(format!("REGION_WITHOUT_PARTITION: {:.80}", region.region_id)));
        };
        // `isolated_factorization_memory`: every region on a cold memory
        let mut memory = cftuv_canon::CanonMemory::new();
        let mut counts = SignCounts::default();
        let run = {
            let budget = budget.as_mut().unwrap_or(&mut unbudgeted);
            let mut ctx = ExactCtx { memory: &mut memory, budget, counts: &mut counts, products: &mut memo.products };
            coverage::coverage_at(&mut ctx, &partition, &lattice_alpha, UniverseStore::Absent, budgeted, record)
        };
        if record {
            // `_Recorder.coverage`: a template of an EXACT coverage only, on the memory and the universe this call left
            templates.push(match &run.outcome {
                Ok(answer @ Answer::Exact { .. }) => {
                    Some(record_template(&memory, &mut memo.products, &partition, &lattice_alpha, &run.universe, answer, &run.traces))
                }
                _ => None,
            });
        }
        let answer = match run.outcome {
            Ok(answer) => answer,
            Err(CoverageError::Exact(ExactError::Canon(CanonError::Exhausted(error)))) => {
                let detail = exhausted_detail(budget.as_ref().unwrap_or(&unbudgeted), &error);
                return Ok((refused(CONVEYOR_EXHAUSTED, detail, alpha, lattice_alpha, budget), templates));
            }
            // `_line_of` raises on a face without a support line at every width: a fact of the partition
            Err(CoverageError::MissingLine { face }) => {
                return Err(Decline::Input(format!("FACE_WITHOUT_LINE: face {face} of {:.80}", region.region_id)));
            }
            Err(error) => return Err(Decline::Internal(format!("COVERAGE: {error:?}").chars().take(200).collect())),
        };
        let polygon_doubled_area = facts.polygon_doubled_area.clone();
        let coverage = match answer {
            Answer::Refused(Refusal::PartitionNotExact) => RegionCoverage {
                region: index,
                outcome: COVERAGE_PARTITION_NOT_EXACT,
                detail: facts.outcome.clone(),
                faces: Vec::new(),
                doubled_area: SqrtSum::zero(),
                polygon_doubled_area,
            },
            Answer::Refused(Refusal::AlphaNegative) => RegionCoverage {
                region: index,
                outcome: COVERAGE_ALPHA_NEGATIVE,
                detail: String::new(),
                faces: Vec::new(),
                doubled_area: SqrtSum::zero(),
                polygon_doubled_area,
            },
            Answer::Exact { faces, total } => {
                let owners = spec_ids(region, facts.faces.len())?;
                let mut covered = Vec::with_capacity(faces.len());
                for ((out, face), (spec_id, core)) in faces.into_iter().zip(&facts.faces).zip(owners.into_iter().zip(partition.faces())) {
                    let points = match out.clipped {
                        Clipped::Unchanged => face.points.clone(),
                        Clipped::Empty => Vec::new(),
                        Clipped::Polygon(vertices) => vertices
                            .into_iter()
                            .map(|vertex| match vertex {
                                Vertex::Kept(at) => face.points[at].clone(),
                                Vertex::Cut(point) => *point,
                            })
                            .collect(),
                    };
                    let doubled_area = match out.area {
                        Area::Original => core.original_area(&mut memo.products).clone(),
                        Area::Fresh(value) => value,
                    };
                    let instance_id = names.get(&spec_id).cloned();
                    covered.push(CoveredFace { owner: face.owner.clone(), spec_id, instance_id, points, doubled_area });
                }
                RegionCoverage { region: index, outcome: COVERAGE_EXACT, detail: String::new(), faces: covered, doubled_area: total, polygon_doubled_area }
            }
        };
        regions.push(coverage);
    }
    let mut total = SqrtSum::zero();
    let mut polygon = IBig::ZERO;
    for region in &regions {
        total = total.add(&region.doubled_area);
        polygon += &region.polygon_doubled_area;
    }
    let refused = regions.iter().find(|region| region.outcome != COVERAGE_EXACT);
    let (outcome, detail) = match refused {
        None => (CONVEYOR_EXACT, String::new()),
        Some(region) => (CONVEYOR_DID_NOT_CLOSE, region.outcome.to_owned()),
    };
    Ok((DomainCoverage { outcome, detail, alpha: alpha.clone(), lattice_alpha, regions, doubled_area: total, polygon_doubled_area: polygon, budget }, templates))
}

fn refused(outcome: &'static str, detail: String, alpha: &Rat, lattice_alpha: Rat, budget: Option<WorkBudget>) -> DomainCoverage {
    DomainCoverage {
        outcome,
        detail,
        alpha: alpha.clone(),
        lattice_alpha,
        regions: Vec::new(),
        doubled_area: SqrtSum::zero(),
        polygon_doubled_area: IBig::ZERO,
        budget,
    }
}

/// The owner spec of every face: `face_spec_ids`, else the spec `owner_by_edge` names for the face's owner (`""` when none).
fn spec_ids(region: &cftuv_prepared::Region, faces: usize) -> Result<Vec<String>, Decline> {
    if let Some(ids) = &region.face_spec_ids {
        return Ok(ids.clone());
    }
    let Some(partition) = &region.partition else {
        return Err(Decline::Input(format!("REGION_WITHOUT_PARTITION: {:.80}", region.region_id)));
    };
    let owners: BTreeMap<&EdgeKey, &String> = region.owner_by_edge.iter().map(|(key, spec)| (key, spec)).collect();
    let found: Vec<String> = partition.faces.iter().map(|face| owners.get(&face.owner).map(|spec| (*spec).clone()).unwrap_or_default()).collect();
    debug_assert_eq!(found.len(), faces);
    Ok(found)
}

/// A canonical text of an exact sum (`radicand:numerator/denominator` per term, in the sum's order): what the parity seams compare.
pub fn sum_text(value: &SqrtSum) -> String {
    let terms: Vec<String> = value
        .terms()
        .iter()
        .map(|term| {
            let coef = term.coef.value();
            format!("{}:{}/{}", term.radicand, coef.numerator(), coef.denominator())
        })
        .collect();
    terms.join(" ")
}
