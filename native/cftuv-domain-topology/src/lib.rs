//! Sparse domain construction from snapshot topology and certified chart coordinates.
//! Face cycles are not inputs: only the boundary authority and explicit barriers cut the domain.

mod alphas;
pub use alphas::{sympy_sqrt_class, unit_covector, AlphaSpec, Resolution};
mod binding;
mod chart;
mod bridge;
pub use bridge::RegionBridge;
mod owned;
pub use owned::{BoundGeometry, DomainPreparation, SourcePreparation, StripInstances};
mod plan;
mod supports;
pub use supports::{
    pi_rational_ray, principal_subturn_feasible, principal_turn_over_pi, DensityCorner, FanSupport, PreparedSupports, Ray,
    ResidentFan, SupportText,
};
mod profile;
mod topology;

pub use plan::compile_json;
use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};
use std::collections::{BTreeMap, BTreeSet};

type Ids = BTreeSet<String>;
type Index<T> = BTreeMap<String, T>;
type Result<T> = std::result::Result<T, Failure>;

fn stable_id(kind: &str, parts: &[&str]) -> String {
    let mut hash = Sha256::new();
    hash.update(kind.as_bytes());
    for part in parts {
        hash.update([0x1f]);
        hash.update(part.as_bytes());
    }
    format!("{kind}:{:.24}", format!("{:x}", hash.finalize()))
}

#[derive(Deserialize)]
struct Input {
    domain: String,
    owner_patch: String,
    points: Option<Index<[String; 2]>>,
    edges: std::sync::Arc<Index<[String; 2]>>,
    chains: std::sync::Arc<Index<Chain>>,
    uses: Index<ChainUse>,
    loops: Index<BoundaryLoop>,
    constraints: Vec<Constraint>,
    faces: std::sync::Arc<Vec<[String; 2]>>,
    triangles: Vec<[String; 2]>,
    band: Option<Band>,
}

#[derive(Deserialize)]
struct Chain {
    vertices: Vec<String>,
    edges: Vec<String>,
    closed: bool,
    lineage: Ids,
}

#[derive(Deserialize)]
struct ChainUse {
    chain: String,
    domain: String,
    loop_id: Option<String>,
    reverse: bool,
}

#[derive(Copy, Clone, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "UPPERCASE")]
enum LoopKind {
    Outer,
    Hole,
}

#[derive(Deserialize)]
struct BoundaryLoop {
    domain: String,
    kind: LoopKind,
    uses: Vec<String>,
}

#[derive(Deserialize)]
#[serde(rename_all = "UPPERCASE")]
enum TargetKind {
    Edges,
    Use,
    Loop,
    Other,
}

#[derive(Deserialize)]
struct Constraint {
    id: String,
    domain: String,
    barrier: bool,
    kind: TargetKind,
    ids: Vec<String>,
}

#[derive(Deserialize)]
struct Band {
    support: Ids,
    sides: Vec<BandSide>,
}

#[derive(Deserialize)]
struct BandSide {
    edge: String,
    start: String,
    end: String,
    role: BandRole,
    use_id: Option<String>,
}

#[derive(Deserialize)]
#[serde(rename_all = "SCREAMING_SNAKE_CASE")]
enum BandRole {
    Rim,
    OriginalBoundary,
    ReachWall,
    CutLeft,
    CutRight,
}

impl BandRole {
    fn wall(&self) -> Option<&'static str> {
        match self {
            Self::ReachWall => Some("REACH_WALL"),
            Self::CutLeft => Some("CUT_LEFT"),
            Self::CutRight => Some("CUT_RIGHT"),
            Self::Rim | Self::OriginalBoundary => None,
        }
    }
}

#[derive(Debug, Serialize)]
struct Segment {
    id: String,
    support: String,
    start: String,
    end: String,
    edge: String,
    chains: Ids,
    loops: Ids,
    uses: Ids,
    constraints: Ids,
    lineage: Ids,
}

#[derive(Debug, Serialize)]
struct OrientedLoop {
    id: String,
    segments: Vec<Segment>,
    concave: Ids,
}

#[derive(Debug, Default, Serialize)]
struct Geometry {
    outer: Vec<OrientedLoop>,
    holes: Vec<OrientedLoop>,
    barriers: Vec<Segment>,
    contributors: Ids,
}

#[derive(Clone, Debug, Serialize)]
struct Failure {
    outcome: &'static str,
    detail: String,
}

fn invalid(detail: impl Into<String>) -> Failure {
    Failure {
        outcome: "REFERENCE_INPUT_CONTRACT_INVALID",
        detail: detail.into(),
    }
}

#[derive(Serialize)]
struct Success<'a> {
    outcome: &'static str,
    geometry: &'a Geometry,
}

pub fn build_json(input: &[u8]) -> std::result::Result<Vec<u8>, String> {
    let request = serde_json::from_slice::<Input>(input)
        .map_err(|e| invalid(format!("invalid sparse domain input: {e}")));
    match request.and_then(|facts| facts.build()) {
        Ok(geometry) => serde_json::to_vec(&Success {
            outcome: "EXACT",
            geometry: &geometry,
        }),
        Err(failure) => serde_json::to_vec(&failure),
    }
    .map_err(|e| e.to_string())
}
