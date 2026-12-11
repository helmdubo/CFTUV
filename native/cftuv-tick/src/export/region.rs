//! One wavefront and its exact face partition share the same arithmetic memory and budget.
use crate::{
    coverage::{CONVEYOR_EXACT, CONVEYOR_EXHAUSTED},
    planar::Exact,
    Decline,
};
use cftuv_canon::{budget::WorkBudget, CanonError, Exhausted};
use cftuv_core::{
    exact::{ExactCtx, ExactError},
    num::bit_length,
    rat::Rat,
};
use cftuv_domain_topology::RegionBridge;
use cftuv_prepared::{Face, Line, Partition, PreparationRefusalV1, Region};
use cftuv_skeleton::{
    builder::{level_budget, BuilderOptions},
    error::SkelError,
    faces::{build_faces, Faces},
    skeleton::SkeletonOutcome,
    transaction::build_skeleton,
};

pub const DOMAIN_WORK_CAP: u64 = 1 << 23;

pub fn preparation_budget(domain_id: &str) -> WorkBudget {
    let mut budget = WorkBudget::bounded(DOMAIN_WORK_CAP);
    budget.stage = "PREPARE".into();
    budget.domain_id = domain_id.into();
    budget
}

/// A refusal is a final domain answer. An unimplemented input or defect is never a geometric answer.
#[derive(Debug, PartialEq, Eq)]
pub enum RegionFailure {
    Refused(PreparationRefusalV1),
    Declined(Decline),
}

impl From<PreparationRefusalV1> for RegionFailure {
    fn from(reason: PreparationRefusalV1) -> Self {
        Self::Refused(reason)
    }
}

impl From<Decline> for RegionFailure {
    fn from(reason: Decline) -> Self {
        Self::Declined(reason)
    }
}

fn refused(outcome: &str, detail: String) -> RegionFailure {
    RegionFailure::Refused(PreparationRefusalV1 {
        outcome: outcome.into(),
        detail,
    })
}

fn exhaustion(budget: &WorkBudget, error: Exhausted) -> RegionFailure {
    let cap = budget.cap.map_or_else(|| "None".into(), |n| n.to_string());
    let detail = format!(
        "{CONVEYOR_EXHAUSTED} stage={} operation={} radicand_bits={} cap={cap} spent={} \
         modular_squarings={} gcd_operations={} miller_rabin_rounds={} pollard_attempts={} \
         radical_materializations={} exact_position_hydrations={} domain={} superlevel={}",
        budget.stage,
        error.operation.as_str(),
        bit_length(&error.radicand),
        budget.spent(),
        budget.modular_squarings,
        budget.gcd_operations,
        budget.miller_rabin_rounds,
        budget.pollard_attempts,
        budget.radical_materializations,
        budget.exact_position_hydrations,
        budget.domain_id,
        budget.superlevel,
    );
    refused(CONVEYOR_EXHAUSTED, detail)
}

fn stage_error(budget: &WorkBudget, error: SkelError) -> RegionFailure {
    match error {
        SkelError::Exact(ExactError::Canon(CanonError::Exhausted(error))) => {
            exhaustion(budget, error)
        }
        SkelError::Unsupported(reason) => RegionFailure::Declined(Decline::Unsupported(reason)),
        error => RegionFailure::Declined(Decline::Internal(format!("PREPARE: {error:?}"))),
    }
}

fn face_failure(id: &str, budget: &WorkBudget, error: SkelError) -> RegionFailure {
    let SkelError::Unsupported(text) = &error else {
        return stage_error(budget, error);
    };
    let Some(reason) = text.strip_prefix("FACE_PARTITION_REFERENCE_REQUIRED: ") else {
        return stage_error(budget, error);
    };
    let outcome = match reason {
        "FACE_CHAIN_ENDPOINTS"
        | "FACE_CHAIN_BRANCH"
        | "CROWDED_NO_ADMISSIBLE_PATH"
        | "CROWDED_NO_ADMISSIBLE_COMBINATION" => "FACE_CHAIN_DOES_NOT_CLOSE",
        "CROWDED_STEP_CAP" | "CROWDED_PATH_CAP" | "CROWDED_COMBINATION_CAP" => {
            "FACE_CHAIN_AMBIGUOUS"
        }
        "FACE_CHAIN_AMBIGUOUS"
        | "FACE_CHAIN_DOES_NOT_CLOSE"
        | "FACE_HAS_NO_SKELETON_NODE"
        | "FACE_CONTOUR_IS_NOT_SIMPLE"
        | "FACE_IS_NOT_POSITIVE"
        | "FACE_AREA_DOES_NOT_REPRODUCE_POLYGON"
        | "TWO_EDGES_SHARE_ONE_SPAN" => reason,
        _ => return stage_error(budget, error),
    };
    refused(
        "FACES_DID_NOT_ASSEMBLE",
        format!("{id}: FaceOutcome.{outcome}; {reason}"),
    )
}

fn partition(bridge: &RegionBridge, built: Faces) -> (Partition, Vec<String>) {
    let mut names = Vec::with_capacity(built.faces.len());
    let faces = built
        .faces
        .into_iter()
        .map(|face| {
            names.push(bridge.owner_spec(&face.owner).unwrap_or("").to_owned());
            let line = face.line;
            Face {
                owner: face.owner,
                source_start: face.start,
                source_end: face.end,
                points: face.points,
                doubled_area: face.doubled_area,
                line: Some(Line {
                    a: Rat::from_i64(line.a),
                    b: Rat::from_i64(line.b),
                    c: Rat::from_int(line.c.into()),
                    q: line.q,
                }),
            }
        })
        .collect();
    (
        Partition {
            outcome: CONVEYOR_EXACT.into(),
            faces,
            doubled_area: built.doubled_area,
            polygon_doubled_area: built.polygon_doubled_area,
            detail: String::new(),
        },
        names,
    )
}

pub(super) enum AttemptFailure {
    Incomplete(RegionFailure),
    Terminal(RegionFailure),
}

impl AttemptFailure {
    pub(super) fn finish(self) -> RegionFailure {
        match self {
            Self::Incomplete(why) | Self::Terminal(why) => why,
        }
    }
}

pub(super) fn run(
    id: &str,
    bridge: &RegionBridge,
    before_notches: &RegionBridge,
    ctx: &mut ExactCtx<'_>,
) -> Result<Region, AttemptFailure> {
    let options = BuilderOptions {
        budgeted: true,
        ..BuilderOptions::default()
    };
    let limit = level_budget(&bridge.polygon);
    let skeleton = build_skeleton(ctx, bridge.polygon.clone(), options, limit)
        .map_err(|error| AttemptFailure::Terminal(stage_error(ctx.budget, error)))?;
    if skeleton.outcome != SkeletonOutcome::Exact {
        let why = refused(
            "SKELETON_DID_NOT_CLOSE",
            format!("{id}: SkeletonOutcome.{}", skeleton.outcome.value()),
        );
        return Err(
            if skeleton.outcome == SkeletonOutcome::LevelBudgetExhausted {
                AttemptFailure::Terminal(why)
            } else {
                AttemptFailure::Incomplete(why)
            },
        );
    }
    let mut faces = build_faces(ctx, &bridge.polygon, &skeleton).map_err(|error| {
        let why = face_failure(id, ctx.budget, error);
        match &why {
            RegionFailure::Refused(reason) if reason.outcome == "FACES_DID_NOT_ASSEMBLE" => {
                AttemptFailure::Incomplete(why)
            }
            _ => AttemptFailure::Terminal(why),
        }
    })?;
    bridge.drop_creeping_faces(&mut faces);
    let crowded = faces.crowded.map(|count| count as u64);
    let (partition, names) = partition(bridge, faces);
    let ambiguous = before_notches
        .diagnostics()
        .map(|d| d.ambiguous.iter().cloned().collect())
        .unwrap_or_default();
    Ok(Region {
        region_id: id.into(),
        bridge_outcome: CONVEYOR_EXACT.into(),
        skeleton_outcome: Some(CONVEYOR_EXACT.into()),
        face_outcome: Some(CONVEYOR_EXACT.into()),
        owner_by_edge: bridge
            .owners()
            .iter()
            .map(|(edge, name)| (edge.clone(), name.clone()))
            .collect(),
        wall_spans: bridge.walls().iter().cloned().collect(),
        wall_edge_count: before_notches.walls().len() as u64,
        ambiguous_owner_spans: ambiguous,
        degraded_miter_corners: vec![],
        crowded_chains: Some(crowded),
        face_spec_ids: Some(names),
        partition: Some(partition),
    })
}

/// First pass only. A caller with the original arrival laws can also retry incomplete waves at walls.
pub fn prepare_region(
    id: &str,
    bridge: &RegionBridge,
    budget: &mut WorkBudget,
) -> Result<Region, RegionFailure> {
    run(id, bridge, bridge, &mut Exact::default().ctx(budget)).map_err(AttemptFailure::finish)
}
