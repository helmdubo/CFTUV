//! Project an analyzer slice and one complete selection into the resident preparation graph.
//! Chain order within each loop is the normalized order of the full mesh (including the opposite seam).
#[derive(Clone, Debug, Default)]
pub struct PatchFacts {
    pub id: i64,
    /// Virtual points on active straight rails, including the adjacent panel.
    pub section_vertices: Vec<i64>,
    /// Original face normals at active rail midpoints introduced by strip sections.
    pub section_normals: std::collections::BTreeMap<i64, [f64; 3]>,
    pub vertices: Vec<(i64, [f64; 3])>,
    pub edges: Vec<(i64, [i64; 2])>,
    pub faces: Vec<Face>,
    pub triangles: Vec<Triangle>,
    pub loops: Vec<Loop>,
    pub neighbours: Vec<Neighbour>,
    pub selected: Vec<i64>,
}

#[derive(Clone, Debug)]
pub struct Face {
    pub id: i64,
    pub vertices: Vec<i64>,
    pub edges: Vec<i64>,
    pub normal: [f64; 3],
    pub triangles: Vec<i64>,
}

#[derive(Clone, Debug)]
pub struct Triangle {
    pub id: i64,
    pub face: i64,
    pub vertices: [i64; 3],
    /// Analyzer order (before the triangle-edge rotation in PatchSurfaceIR).
    pub edges: [Option<i64>; 3],
    pub normal: [f64; 3],
}

#[derive(Clone, Debug)]
pub struct Loop {
    pub kind: String,
    /// Previous and next source chain index, then the anchor vertex.
    pub corners: Vec<[i64; 3]>,
    pub chains: Vec<Chain>,
}

#[derive(Clone, Debug)]
pub struct Chain {
    pub source: i64,
    pub source_closed: bool,
    pub neighbour: String,
    pub closed: bool,
    pub vertices: Vec<i64>,
    pub edges: Vec<i64>,
}

#[derive(Clone, Debug)]
pub struct Neighbour {
    pub id: i64,
    pub patch: i64,
    pub vertices: Vec<i64>,
    pub positions: Vec<[f64; 3]>,
}

#[derive(Clone, Debug, Default)]
pub struct Request {
    pub revision: String,
    pub request_id: Option<String>,
    pub code_identity: String,
    pub orders: Vec<String>,
    /// Decimal spelling of the host width.
    pub alpha: String,
    pub density: Option<u8>,
    pub stretch: Option<[i64; 2]>,
    pub reach: Option<[i64; 2]>,
    pub slide: Option<[i64; 2]>,
}

pub mod analyzer;
mod angular;
mod chains;
mod contacts;
mod measure;
mod policy;
mod surface;
mod token;
use super::{
    metric::{self, Metric, MetricFailure, ScaleLaw},
    prepare_resolved, RetryReport, SnapshotInput,
};
use crate::{covered::format_g6, OpenedWire};
pub use angular::angles;
use cftuv_core::{pyfloat::rat_to_f64, rat::Rat};
use cftuv_prepared::{Identity, StationLaw};

type Result<T> = std::result::Result<T, MetricFailure>;
fn refused(outcome: &str, detail: impl Into<String>) -> MetricFailure {
    MetricFailure::Refused {
        outcome: outcome.into(),
        detail: detail.into(),
    }
}
fn invalid(detail: impl Into<String>) -> MetricFailure {
    refused("ENVELOPE_DEBUG_ANALYSIS_SNAPSHOT_INVALID", detail)
}

pub fn domain_id(revision: &str, patch: i64) -> String {
    token::typed("patch-domain", revision, &[token::Part::N(patch)])
}

fn project(patch: &PatchFacts, request: &Request) -> Result<(SnapshotInput, policy::Parameters)> {
    let revision = &request.revision;
    if revision.trim().is_empty() {
        return Err(invalid(
            "AnalysisBundle SourceRevision requires non-empty source_name and digest",
        ));
    }
    let mut input = SnapshotInput {
        identity: Identity {
            patch_domain_id: domain_id(revision, patch.id),
            owner_patch_id: format!("host-patch:{revision}:{}", patch.id),
            source_revision: revision.clone(),
            code_identity: request.code_identity.clone(),
            orders: request.orders.clone(),
            ..Default::default()
        },
        station_law: StationLaw {
            bend: Rat::reduced(1745.into(), 1_000_000u32.into()),
            ..Default::default()
        },
        snapshot: Default::default(),
        topology: Default::default(),
        laws: Vec::new(),
    };
    let source = surface::project(patch, revision, &mut input)?;
    input.topology.section_vertices = patch.section_vertices.iter()
        .map(|id| format!("host-vertex:{revision}:{id}"))
        .collect();
    let selected = chains::project(patch, &source, &mut input)?;
    let parameters = policy::Parameters::read(request)?;
    parameters.apply(&mut input, request, selected);
    Ok((input, parameters))
}

/// Host identities and whole-use selection before metric admission. Run angles on the admitted chart.
pub fn build(patch: &PatchFacts, request: &Request) -> Result<SnapshotInput> {
    project(patch, request).map(|(input, _)| input)
}

/// The metric and the graph passed to PREPARE share one snap. The worker has no band
/// policy. A full request can retry a rejected band once at its actual propagation reach.
pub fn resolve(
    patch: &PatchFacts,
    request: &Request,
    scale_law: ScaleLaw,
    allow_band: bool,
) -> Result<(SnapshotInput, Metric)> {
    let (mut input, parameters) = project(patch, request)?;
    let mut policy = metric::Policy {
        scale_law,
        stretch_budget: parameters.stretch,
        selected_chain_use_ids: input.topology.selected.clone(),
        reach_cap: allow_band.then_some(parameters.reach.clone()),
        tightened_after: None,
    };
    let solve = |policy: &metric::Policy| {
        metric::resolve_sections(
            &input.identity,
            &input.snapshot,
            &input.topology.triangles,
            policy,
            patch
                .section_normals
                .iter()
                .map(|(id, &normal)| (format!("host-vertex:{}:{id}", request.revision), normal))
                .collect(),
        )
    };
    let metric = match solve(&policy) {
        Err(MetricFailure::Refused { outcome, detail })
            if allow_band
                && matches!(
                    outcome.as_str(),
                    "PERIODIC_CUT_SEAM_RESIDUAL_EXCEEDED" | "DEVELOPABLE_STRETCH_BUDGET_EXCEEDED"
                ) =>
        {
            let cap = parameters
                .alpha
                .mul(&Rat::one().add(&policy.stretch_budget));
            if cap.signum() <= 0 || cap >= parameters.reach {
                return Err(MetricFailure::Refused { outcome, detail });
            }
            policy.reach_cap = Some(cap);
            policy.tightened_after = Some((parameters.reach, outcome));
            solve(&policy).map_err(|error| match error {
                MetricFailure::Refused { outcome, detail } => {
                    let (asked, after) = policy.tightened_after.as_ref().expect("set above");
                    let shown = |v: &Rat| format_g6(rat_to_f64(v).expect("bounded policy"));
                    let cap = policy.reach_cap.as_ref().expect("tightened reach");
                    refused(
                        &outcome,
                        format!(
                            "[tightened: reach cap {} m -> {} m after {after}] {detail}",
                            shown(asked),
                            shown(cap)
                        ),
                    )
                }
                declined => declined,
            })?
        }
        result => result?,
    };
    angles(&mut input, patch, &metric)?;
    if metric.band_is_reach_limited {
        let cap = metric
            .band_reach_cap
            .as_ref()
            .ok_or_else(|| invalid("limited chart without reach cap"))?;
        if &parameters.alpha > cap {
            let value = format_g6(rat_to_f64(&parameters.alpha).unwrap_or(f64::INFINITY));
            let cap = format_g6(rat_to_f64(cap).map_err(|_| invalid("invalid reach cap"))?);
            return Err(refused("REQUEST_ALPHA_EXCEEDS_CHART_REACH",format!(
                "alpha={value} m is beyond the chart reach cap {cap} m of the band chart: the whole Patch does not unfold, and the band around the selected chains is valid up to the cap"
            )));
        }
    }
    Ok((input, metric))
}

pub fn prepare_with(
    patch: &PatchFacts,
    request: &Request,
    scale_law: ScaleLaw,
    allow_band: bool,
    report: &mut RetryReport,
) -> Result<OpenedWire> {
    *report = RetryReport::default();
    let (input, metric) = resolve(patch, request, scale_law, allow_band)?;
    prepare_resolved(input, metric, report)
}

pub fn prepare(
    patch: &PatchFacts,
    request: &Request,
    report: &mut RetryReport,
) -> Result<OpenedWire> {
    prepare_with(patch, request, ScaleLaw::FirstAngleRestoring, true, report)
}
#[cfg(test)]
mod tests;
