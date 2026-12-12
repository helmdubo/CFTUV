//! `PreparedDomainV1` (PREPARED_DOMAIN_WIRE_V1): the alpha-independent data of ONE prepared domain as plain Rust values, and its versioned wire.
//!
//! A pool worker writes the wire after PREPARE, the Blender parent keeps it as bytes, and Rust decodes it with no Python object and no GIL
//! ([`decode`]). The data is what the domain tick reads (the TICK-1 continuation builds its `PreparedDomain` from [`PreparedDomainV1`]):
//!
//! * [`Identity`]: the execution key and the code identity the preparation was built under;
//! * [`CoverageProgram`]: the four facts byte strings the native coverage program was built from (the existing byte form of
//!   `SourcePreparation`/`BoundGeometry`/`PreparedSupports`/`DomainPreparation`), replayed by [`CoverageProgram::replay`];
//! * [`Region`]: every prepared region with its face partition (exact `SqrtSum` contours, support lines, owners);
//! * [`Frame`]: the affine chart, its orientation, the lattice scale, the plane and source normals, the chart coordinates of the vertices;
//! * [`PlanFacts`]: the request laws and the compiled plan facts the tick reads (strip specs, FREE station vertices, inert face pairs,
//!   Density shell facts);
//! * [`SnapshotFacts`]: the snapshot facts the tick reads (vertices with host positions, edges, source faces, chains, uses, loops);
//! * [`Recovery`] (optional): the canonical snapshot and request bytes, the recipe the Python reference re-prepares from;
//! * [`MaterializeFacts`] (optional, PREPARED_DOMAIN_WIRE_MATERIALIZE_V1): the planarity certificate facts `admit_domain` judges and the
//!   priced chain station table, the alpha-independent part of the materializer the tick reads; an older wire has none.
//!
//! Not on the wire: the skeleton, the bridge report, and the rest of the plan memo (step certificates, coverage templates, the clip memo):
//! those are caches of pure functions of this data and the width, rebuilt by the first tick. The priced station entry rides in MATERIALIZE. The PREPARE work budget IS on
//! the wire ([`Identity::budget`]): coverage forks it.
//!
//! PREPARED_WIRE_REFUSAL_V1: a preparation PREPARE refused (its outcome is not EXACT: no compilation, no regions, no frame) has a wire of its
//! own, [`PreparationRefusalV1`] in the one section `PREPARATION_REFUSED` ([`encode_refusal`]): the refusal's outcome and detail, all the
//! domain's answer reads (`admit_domain` refuses such a preparation at every width, before any work). [`decode_wire`] reads either kind as a
//! [`Wire`]; [`decode`] reads the prepared domain only and names a refusal wire `PREPARED_WIRE_PREPARATION_REFUSED`. A reader older than the
//! section refuses it by name too (`PREPARED_WIRE_SECTION_UNKNOWN`: the section is REQUIRED).
//!
//! A wire that is truncated, of another version, missing a required section, corrupt or malformed is a named [`Refusal`], never a partial
//! value (AGENTS rule 4: no silent disappearance). The table checksum is proven before any section is decompressed; counts are bounded by
//! the bytes left, and the raw sections by a per-section and a total cap. The other names a reader meets are outside the container:
//! `PREPARED_WIRE_PROGRAM_REFUSED` ([`CoverageProgram::replay`]) and `PREPARED_WIRE_LAW_UNSUPPORTED` (the Python rows of a [`Law::Value`]
//! that is not None/bool/int/fraction/float, `cftuv-python`).
//!
//! [`decode`] checks STRUCTURE only. It does not validate semantics: the length of `orders`, `face_spec_ids` against the face count, the
//! outcome and enum strings and the ids are read as written; their consumer checks them (and names what it refuses).

mod container;
mod materialize;
mod program;
mod rows;
mod sections;
#[cfg(test)]
mod tests;

pub use container::{decode, decode_wire, encode, encode_refusal, Refusal, SectionTag, MAGIC, VERSION};
pub use materialize::{
    chart_twice_area, Admission, ChordAssignment, ChordBinding, ChordChain, Grid, MaterializeFacts, Name, NeighbourFace, Node, OpposedTriangle,
    OppositionLine, StationCorner, StationEdge, StationLaw, StationRun, StationTable, Stations, StationsMemory, Stretch, SurfaceFacts, SurfaceLift,
    SurfaceNotes, SurfaceTriangle, Width, FLOW_KEY_PREFIX,
    MATERIALIZE_SCHEMA, MAX_REFINEMENT_POWER, PLANARITY_KINDS, SAME_CHAIN_JOIN_KINDS, SURFACE_KINDS,
};
pub use program::{ProgramRefusal, ReplayedProgram};

use cftuv_core::codec::Value;
use cftuv_core::num::IBig;
use cftuv_core::rat::Rat;
use cftuv_core::sqrt_sum::SqrtSum;

/// The whole prepared domain.
#[derive(Debug, Clone, PartialEq)]
pub struct PreparedDomainV1<P = CoverageProgram> {
    pub identity: Identity,
    pub program: P,
    pub regions: Vec<Region>,
    pub frame: Frame,
    pub plan: PlanFacts,
    pub snapshot: SnapshotFacts,
    pub recovery: Option<Recovery>,
    /// The MATERIALIZE section (`None` on an older wire).
    pub materialize: Option<MaterializeFacts>,
}

impl<P> PreparedDomainV1<P> {
    /// Move the domain without copying its geometry. Only the byte-backed variant is serializable.
    pub fn map_program<R>(self, convert: impl FnOnce(P) -> R) -> PreparedDomainV1<R> {
        let Self { identity, program, regions, frame, plan, snapshot, recovery, materialize } = self;
        PreparedDomainV1 { identity, program: convert(program), regions, frame, plan, snapshot, recovery, materialize }
    }
}

impl MaterializeFacts {
    /// Apply the same structural checks to a typed preparation as the wire reader does.
    pub fn validate(&self) -> Result<(), String> {
        materialize::check(self)
    }
}

/// PREPARED_WIRE_REFUSAL_V1: a preparation PREPARE refused, as the domain's answer reads it (`admit_domain(prepared, None, None)`).
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct PreparationRefusalV1 {
    /// `prepared.outcome.value` (a `ConveyorOutcome` other than `EXACT`).
    pub outcome: String,
    /// `prepared.detail` as text, empty when the preparation has none.
    pub detail: String,
}

/// What a wire carries: the prepared domain, or the refusal of its preparation ([`decode_wire`]).
#[derive(Debug, Clone, PartialEq)]
pub enum Wire {
    Prepared(Box<PreparedDomainV1>),
    Refused(PreparationRefusalV1),
}

/// The execution key `(DecalRequestId, PatchDomainId)` and what the preparation was built under.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct Identity {
    pub patch_domain_id: String,
    pub owner_patch_id: String,
    pub source_revision: String,
    pub decal_request_id: String,
    /// The host's code identity of the preparation (`envelope_native_preparation._identity`): a consumer under another identity re-prepares.
    pub code_identity: String,
    /// The stage orders `(master, skeleton, embedding, density)` the preparation ran under.
    pub orders: Vec<String>,
    /// The exact work budget as PREPARE left it (`ConveyorPreparationV1.work_budget`): every coverage forks it, so its cap and its spent
    /// articles decide the budget refusals of the tick.
    pub budget: Option<WorkBudget>,
}

/// `ExactWorkBudgetV1`: its mode, cap, stage, identity and the six spent articles (`spent_by_article` order).
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct WorkBudget {
    /// `ExactWorkBudgetModeV1` name.
    pub mode: String,
    pub cap: Option<u64>,
    pub stage: String,
    pub domain_id: String,
    pub superlevel: String,
    pub spent: [u64; 6],
}

/// Which handle bound the domain topology (`OwnedSources`, `OwnedGeometry` or `OwnedSupports`.`bind_topology`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TopologyOperand {
    Sources = 0,
    Geometry = 1,
    Supports = 2,
}

/// The native coverage program as the facts it was built from (JSON bytes, exactly as the kernel passed them).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CoverageProgram {
    pub sources: Vec<u8>,
    pub geometry: Option<Vec<u8>>,
    /// The support facts of the resident chart the strip resolver reads (`SupportView.owner`).
    pub supports: Option<Vec<u8>>,
    pub topology: Vec<u8>,
    pub operand: TopologyOperand,
}

/// `EdgeKey`: the integer key of a lattice edge (`cftuv_skeleton::proof::EdgeKey`).
pub type EdgeKey = Vec<i64>;

/// `SupportLineV1`: `a*x + b*y = c + t*sqrt(q)`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Line {
    pub a: Rat,
    pub b: Rat,
    pub c: Rat,
    pub q: Rat,
}

/// `FaceV1`: one face of a partition.
#[derive(Debug, Clone, PartialEq)]
pub struct Face {
    pub owner: EdgeKey,
    pub source_start: (i64, i64),
    pub source_end: (i64, i64),
    pub points: Vec<(SqrtSum, SqrtSum)>,
    pub doubled_area: SqrtSum,
    pub line: Option<Line>,
}

/// `FacePartitionV1`.
#[derive(Debug, Clone, PartialEq)]
pub struct Partition {
    /// `FaceOutcome` name.
    pub outcome: String,
    pub faces: Vec<Face>,
    pub doubled_area: SqrtSum,
    pub polygon_doubled_area: IBig,
    pub detail: String,
}

impl Partition {
    /// `FaceOutcome.EXACT`.
    pub fn is_exact(&self) -> bool {
        self.outcome == "EXACT"
    }

    /// The partition the native coverage evaluates (`cftuv_core::coverage::Partition`, what `bind_domain_partitions` builds from the
    /// Python partition): the contours and support lines, in face order.
    pub fn to_core(&self) -> cftuv_core::coverage::Partition {
        let faces = self
            .faces
            .iter()
            .map(|face| {
                let line = face.line.as_ref().map(|line| cftuv_core::coverage::Line { a: line.a.clone(), b: line.b.clone(), c: line.c.clone(), q: line.q.clone() });
                cftuv_core::coverage::Face::new(face.points.clone(), line)
            })
            .collect();
        cftuv_core::coverage::Partition::new(self.is_exact(), faces)
    }
}

/// `DegradedMiterCornerV1`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct MiterCorner {
    pub envelope_spec_id: String,
    pub corner_relation_id: String,
    pub anchor: Option<(Rat, Rat)>,
    pub reason: String,
}

/// `PreparedRegionV1` without its skeleton and bridge report (production reads only their outcomes).
#[derive(Debug, Clone, PartialEq)]
pub struct Region {
    pub region_id: String,
    pub bridge_outcome: String,
    pub skeleton_outcome: Option<String>,
    pub face_outcome: Option<String>,
    pub owner_by_edge: Vec<(EdgeKey, String)>,
    pub wall_spans: Vec<EdgeKey>,
    pub wall_edge_count: u64,
    pub ambiguous_owner_spans: Vec<EdgeKey>,
    pub degraded_miter_corners: Vec<MiterCorner>,
    /// `CrowdedChainsV1` `(faces, paths, combinations, selected)`.
    pub crowded_chains: Option<[u64; 4]>,
    /// `PreparedRegionV1.face_spec_ids` (the owner spec of every face, in face order).
    pub face_spec_ids: Option<Vec<String>>,
    pub partition: Option<Partition>,
}

/// The affine chart of the domain (`RationalAffinePlanarMetricV2`) and the facts the tick derives from it once.
#[derive(Debug, Clone, PartialEq)]
pub struct Frame {
    /// The frame contract's class name.
    pub kind: String,
    /// `AffineChartOrientationV1` name.
    pub chart_orientation: String,
    pub origin: [Rat; 3],
    pub basis_a: [Rat; 3],
    pub basis_b: [Rat; 3],
    /// Row-major.
    pub gram: [Rat; 4],
    pub inverse_gram: [Rat; 4],
    /// `materialize.lift.plane_normal_binary64` (`None`: an unfolded chart, which has no plane).
    pub plane_normal: Option<[f64; 3]>,
    /// The polygon normal of the owner patch's first source face (by id), if any.
    pub source_normal: Option<[f64; 3]>,
    /// `prepared.lattice.scale`.
    pub lattice_scale: Option<Rat>,
    /// `context.points_by_id`: the chart coordinates of the source vertices, sorted by id.
    pub coordinates: Vec<(String, Rat, Rat)>,
}

/// The request laws and the compiled plan facts the tick reads.
#[derive(Debug, Clone, PartialEq)]
pub struct PlanFacts {
    /// `(name, value)` of the request policy fields the tick reads, exact (`Fraction`, `int`, `bool`, `None`, or a string under `Str`).
    pub laws: Vec<(String, Law)>,
    /// `(envelope spec, ChainUse, front component)` of every strip, in the resolver's order (RESOLVE_ALPHAS_NATIVE_V1).
    pub strips: Vec<(String, String, String)>,
    /// `free_vertices(chain_station_plans)`, sorted.
    pub free_vertices: Vec<String>,
    /// `inert_face_pairs(chain_station_plans)`, sorted.
    pub inert_face_pairs: Vec<(String, String)>,
    /// `density_shell_materialization_facts(diagnostics)`: counters and lines.
    pub shell_counters: Vec<(String, i64)>,
    pub shell_lines: Vec<String>,
}

/// One request law: an exact value of the boundary codec, or a name.
#[derive(Debug, Clone, PartialEq)]
pub enum Law {
    Value(Value),
    Str(String),
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SourceFace {
    pub face_id: String,
    pub patch_id: String,
    pub vertex_cycle: Vec<String>,
    pub edge_cycle: Vec<String>,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Chain {
    pub chain_id: String,
    pub closed: bool,
    pub vertices: Vec<String>,
    pub edges: Vec<String>,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ChainUse {
    pub use_id: String,
    pub chain_id: String,
    pub owner_patch_id: String,
    pub patch_domain_id: String,
    pub loop_id: Option<String>,
    /// `ChainUseOrientation` name (`B_START_TO_END` reverses the chain).
    pub orientation: String,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct BoundaryLoop {
    pub loop_id: String,
    pub patch_domain_id: String,
    pub kind: String,
    pub uses: Vec<String>,
}

/// The snapshot facts the tick reads, each list sorted by id.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct SnapshotFacts {
    /// `(vertex id, host position)`: the binary64 position the source lift and `src:` names read (`None`: the snapshot has none).
    pub vertices: Vec<(String, Option<[f64; 3]>)>,
    /// `(edge id, vertex a, vertex b)`.
    pub edges: Vec<(String, String, String)>,
    /// Source faces with their normals.
    pub faces: Vec<(SourceFace, [f64; 3])>,
    pub chains: Vec<Chain>,
    pub uses: Vec<ChainUse>,
    pub loops: Vec<BoundaryLoop>,
}

/// The canonical snapshot and request bytes (`AnalysisSnapshotCodecV1`, `DecalRequestCodecV1`): the recipe of the Python reference.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Recovery {
    pub snapshot: Vec<u8>,
    pub request: Vec<u8>,
}
