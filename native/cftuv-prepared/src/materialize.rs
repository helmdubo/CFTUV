//! MATERIALIZE_FACTS (PREPARED_DOMAIN_WIRE_MATERIALIZE_V1): what the materializer reads of the preparation before the width enters, as a
//! section with its own schema number ([`MATERIALIZE_SCHEMA`]). A wire may lack the section (an older writer: its consumer names that,
//! `PREPARED_WIRE_SCHEMA`); a section of a schema this reader does not know refuses the whole wire, as any malformed section does.
//!
//! * [`Admission`]: the planarity certificate of the frame as `admit_domain` reads it: the kind and every value of its judges as exact
//!   rationals (the stretch record of a developable chart, the width-distortion record of a near-planar one), so the tick judges and names
//!   the refusal itself; the band and the threshold are the judge's, derived from the budget, and are not on the wire.
//! * [`Stations`]: the chain station table (`chain_station_table`, alpha-independent: the reference keeps it in the plan memo, priced) and
//!   `source_chain_by_span`, as data in the order of their dicts, with the price the reference recorded at its miss (RUST_DOMAIN_WORK_BUDGET_V1:
//!   the six articles on cold memory and the nested priced values, none for the table) so the tick charges it as a priced memo hit. Every
//!   section carries it (schema 2): a worker that cannot compute it writes no wire (`PREPARED_WIRE_FAILED`), so an admitted domain never
//!   meets a wire without its table. With the price goes what the count left in the canonicalization memory ([`StationsMemory`], schema 7),
//!   which a priced hit replays as well.
//! * [`Grid`] and [`ChordBinding`] (schema 3): the window step of the frame's source grid with the notes of the scale law, and what the
//!   chord stations (`station_chord_vertices`) read of the straight-chain binding - the tick builds the exact mesh from them.
//! * [`StationLaw`] (schema 4): what the chain station law reads of the snapshot, so the tick plans the stations under a request chord.
//! * [`SurfaceLift`] (schema 5, SURFACE_LIFT_ON_WIRE_V1): the lift of a frame that is not the exact plane onto its source triangles, built at
//!   PREPARE at the reference offset (or the name of why it was not), so the tick lifts and clips a near-planar or developable domain itself.
//!   Schema 8 (OPPOSITION_FACTS_ON_WIRE_V1): the one part of the lift that depends on the request's offset - the judge of the offset normals'
//!   opposition - is carried as its facts ([`OpposedTriangle`]), and the lift is built where every bounded opposition is tolerated, so the tick
//!   judges it, counts it and names it at any offset.
//!
//! The ids of the table (run, chain, use, region, vertex, edge) are [`Name`]s: one shared allocation per distinct id however often the rows
//! repeat it (STATION_NAMES_SHARED_V1).
//!
//! Unlike the other sections, this one is validated when it is read ([`check`], which the encoder runs too, so a worker never writes a
//! section its reader would refuse): every reference inside it (the run of an edge, of a join, of a flow and of a frame) is to a run of the
//! table, every dict key is unique as in the dict it comes from, the redundant fields agree (an edge's key with its ends, a corner with its
//! dict key and its two loop edges, a run's covector and inverse length with its direction and the gram), the gram is positive definite, the
//! names of the planarity kinds are known, and the price fits a `u64`; a violation is `PREPARED_WIRE_SECTION_MALFORMED` naming the field.
//! What the table shares with other sections (the scale and the gram of the frame, the region, chain and use ids) is checked by its
//! consumer, which reads both (`cftuv-tick`'s `PreparedDomain::checked`).

use std::collections::HashSet;
use std::sync::Arc;

use cftuv_core::num::{IBig, UBig};
use cftuv_core::rat::Rat;
use cftuv_core::sqrt_sum::SqrtSum;

use crate::rows::{Read, RowReader, RowWriter, RESERVE_AHEAD};

/// The schema of the section this reader knows: 8 carries the facts of the opposition judge ([`OpposedTriangle`]) instead of the oppositions
/// tolerated at the reference offset, to 7, which adds what the station table's count left in the canonicalization memory
/// ([`StationsMemory`]) to 6, which adds the diagnostics of the frame's certificate to the lift ([`SurfaceNotes`]) to 5, which
/// adds the lift onto the source triangles ([`SurfaceLift`]) to 4, which adds the inputs of the
/// chain station law ([`StationLaw`]) to 3, which adds the source grid and the chord binding to 2, which carries the station table always (1
/// marked it optional).
pub const MATERIALIZE_SCHEMA: u64 = 8;

/// `PlanarityKind` names (`materialize/admit.py`).
pub const PLANARITY_KINDS: [&str; 3] = ["PLANAR_EXACT", "NEAR_PLANAR", "DEVELOPABLE_UNFOLDED"];

/// The kinds of a same-chain join (`CORNER_JOIN_SAME_PCHAIN_V1`, `stations.py`).
pub const SAME_CHAIN_JOIN_KINDS: [&str; 2] = ["COLLINEAR", "CONVEX"];

/// The prefix of a flow key (`flow:<the use that opens the flow>`).
pub const FLOW_KEY_PREFIX: &str = "flow:";

/// An id of the station table, shared by every row that names it.
pub type Name = Arc<str>;

#[derive(Debug, Clone, PartialEq)]
pub struct MaterializeFacts {
    pub admission: Admission,
    pub stations: Stations,
    /// The source grid of the frame (schema 3).
    pub grid: Grid,
    /// The straight-chain binding the chord stations read (schema 3); `None`: the compilation has another binding or none.
    pub chords: Option<ChordBinding>,
    /// What the chain station law reads of the snapshot beyond the snapshot section (schema 4).
    pub station_law: StationLaw,
    /// The lift onto the source triangles of a frame that is not the exact plane (schema 5, SURFACE_LIFT_ON_WIRE_V1); `None` for a frame the
    /// reference lifts onto its plane (or never lifts: not admitted).
    pub surface: Option<SurfaceLift>,
    /// OPPOSITION_FACTS_ON_WIRE_V1 (schema 8): the owned source triangles the opposition judge of the lift's offset normals reaches, in its
    /// order; empty without offset normals (a near-planar frame), when no corner opposes its triangle, or when the lift refuses before the judge.
    pub opposed: Vec<OpposedTriangle>,
}

/// OPPOSITION_FACTS_ON_WIRE_V1: what `offset_normal._judge_opposition` reads of one owned source triangle whose vertex offset normal opposes its
/// normal at a corner (`not n_v . n_T > 0`), so the tick judges the opposition at the request's offset itself: the first opposing vertex, the
/// worst cosine `min n_i . n_T` and the floor `min n_i . u` of `opposition_bound` (binary64, as the reference computes them). `floor: None` - no
/// bound (the three normals sum to zero, or the floor is not positive): the judge refuses there at every offset, and the list ends with it.
#[derive(Debug, Clone, PartialEq)]
pub struct OpposedTriangle {
    pub triangle: Name,
    pub vertex: Name,
    pub worst: f64,
    pub floor: Option<f64>,
}

/// `envelope_prepared_wire.surface_row` (SURFACE_LIFT_ON_WIRE_V1): `lift_surface.surface_lift_of(frame, snapshot, owner, table.scale)` at the
/// reference offset, built at PREPARE (alpha does not enter it; the reference keeps it in the plan memo, unpriced). What the writer could not
/// build is named, never dropped: the reference's own refusal of the lift (a `MaterializationRefusal`: its outcome and detail, the domain's
/// answer at every width that reaches the lift) or the name of any other failure (the tick declines the lift by name then).
#[derive(Debug, Clone, PartialEq)]
pub enum SurfaceLift {
    Lift(SurfaceFacts),
    Refused { outcome: String, detail: String },
    Unavailable(String),
}

/// `SurfaceLiftV1` field by field: the triangles by name (degenerate projections are not among them, `from_triangles` counts them), the scale
/// of the lattice their charts are in, and the records the lift's counters and notes read. Its `opposition` (the tolerated oppositions: what
/// depends on the offset) is not here: the tick judges it at the request's offset from [`MaterializeFacts::opposed`] (schema 8).
#[derive(Debug, Clone, PartialEq)]
pub struct SurfaceFacts {
    pub scale: i64,
    pub triangles: Vec<SurfaceTriangle>,
    pub degenerate: u64,
    pub snapped: u64,
    /// `snap_residual` (lattice cells, exact).
    pub residual: Rat,
    pub collapsed: u64,
    /// SURFACE_NOTES_ON_WIRE_V1 (schema 6): the texts of the domain's diagnostics the frame's certificate writes.
    pub notes: SurfaceNotes,
}

/// The diagnostics `domain._diagnostics` writes from the frame's planarity certificate (numbers the wire does not carry), rendered by the writer
/// with the reference's own functions under the product's lift law (`SOURCE_FACES_CLIPPED_V1`, onto the surface).
#[derive(Debug, Clone, PartialEq, Default)]
pub struct SurfaceNotes {
    /// The planarity diagnostic: its outcome and its text WITHOUT the lift's note (`_near_planar_numbers` / `_developable_numbers` with
    /// `lift_note=""`, so the text ends where `plane.note()` goes); the reader appends the note of its own lift.
    pub head: [String; 2],
    /// The diagnostics after it, `(outcome, token, text)` in their order: the offset gap and the band chart's (`_developable_diagnostics`);
    /// none on a near-planar domain. The tolerated opposition's line is not among them (its text depends on the offset, schema 8).
    pub after: Vec<[String; 3]>,
    /// Where the line of the tolerated oppositions goes among `after` and its `(outcome, token)` (schema 8): the reader renders its text at the
    /// offset it judges at and writes it there when an opposition is tolerated; `None` - nothing to tolerate (a near-planar frame, or no
    /// bounded opposition among [`MaterializeFacts::opposed`]).
    pub opposition: Option<OppositionLine>,
}

/// The place of the tolerated opposition's diagnostic (`SURFACE_OFFSET_OPPOSITION_TOLERATED`) among [`SurfaceNotes::after`].
#[derive(Debug, Clone, PartialEq, Default)]
pub struct OppositionLine {
    /// The index in `after` the line is inserted at (`0..=after.len()`).
    pub at: u64,
    pub outcome: String,
    pub token: String,
}

/// `LiftTriangleV1` without its derived fields (`twice_area`, `box`: functions of the chart).
#[derive(Debug, Clone, PartialEq)]
pub struct SurfaceTriangle {
    pub name: Name,
    /// The projection in lattice units.
    pub chart: [(Rat, Rat); 3],
    /// The snapped 3D corners (metres, exact).
    pub corners: [[Rat; 3]; 3],
    /// The unit offset normals of the corners (a developable chart), or none.
    pub normals: Option<[[f64; 3]; 3]>,
    /// The source face the triangle comes from (empty: unknown).
    pub face: Name,
}

/// The names of the surface row's kinds (`surface_row`).
pub const SURFACE_KINDS: [&str; 3] = ["LIFT", "REFUSED", "UNAVAILABLE"];

/// `station_law_row` (TICK_CHORD_OFFSET_V1): what `chain_station_plans(snapshot, patch_domain_id, budget=chord)` reads of the snapshot that the
/// snapshot section does not carry, so the tick plans the stations under a request chord that is not the compilation's: the payload mode, the
/// law's bend limit, the kind of every physical chain (in the snapshot section's order, by id), the vertices of the corner and junction
/// relations and the seam neighbour faces. Nothing here is judged by the reader beyond its structure: a value the law would refuse is the
/// tick's named decline at a request chord, never a refusal of the wire (the reference chord does not read it).
#[derive(Debug, Clone, PartialEq)]
pub struct StationLaw {
    /// `surface_ir.payload_mode is FULL_HOST_SURFACE`.
    pub full: bool,
    /// `_chain_station.BEND_LIMIT`.
    pub bend: Rat,
    /// `PhysicalChainKind` member name of every physical chain, sorted by chain id.
    pub kinds: Vec<Name>,
    /// `source_vertex_id` of every corner and junction relation, a sorted set.
    pub corners: Vec<Name>,
    /// `seam_neighbour_faces`, sorted (by face id first).
    pub neighbours: Vec<NeighbourFace>,
}

impl Default for StationLaw {
    /// A snapshot without relations, neighbour faces or chains, of the full payload, with the bend limit 1 (a lawful structure; the writer
    /// always writes the law's own limit).
    fn default() -> StationLaw {
        StationLaw { full: true, bend: Rat::one(), kinds: Vec::new(), corners: Vec::new(), neighbours: Vec::new() }
    }
}

/// `SeamNeighbourFaceV1` as the law reads it.
#[derive(Debug, Clone, PartialEq)]
pub struct NeighbourFace {
    pub face_id: Name,
    pub patch_id: Name,
    pub vertices: Vec<Name>,
    /// `None`: a position that is not a `LocalPoint3V1`.
    pub positions: Vec<Option<[f64; 3]>>,
}

/// `grid_row`: the window step of the frame's source grid (`source_step_of`, metres; `None` without a source grid) and the notes of the
/// scale law (`snap_scale_notes`) a materialized answer appends to its diagnostics.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Grid {
    pub window_step: Option<Rat>,
    pub snap_notes: Vec<String>,
}

/// `chord_row`: what `station_chord_vertices` (`chord_station._plan`) reads of a `ChainStraightEvaluationGeometryBindingV2`.
#[derive(Debug, Clone, PartialEq)]
pub struct ChordBinding {
    /// The anchor of a chain is its base start node times `1 << refinement_power`.
    pub refinement_power: u32,
    /// By chain id, strictly increasing.
    pub chains: Vec<ChordChain>,
}

/// `ChainStraightPhysicalChainBindingV2` as the plan reads it.
#[derive(Debug, Clone, PartialEq)]
pub struct ChordChain {
    pub chain_id: Name,
    /// `refined_endpoint_span_k`.
    pub refined_span: i64,
    /// `base_start_node`.
    pub base_start: Node,
    /// `primitive_direction`.
    pub direction: Node,
    /// By ordinal, strictly increasing.
    pub assignments: Vec<ChordAssignment>,
}

/// `ChainStraightInternalAssignmentV2` as the plan reads it.
#[derive(Debug, Clone, PartialEq)]
pub struct ChordAssignment {
    pub ordinal: i64,
    pub vertex_id: Name,
    /// `projection_k_gram`: the station of the vertex along the chord in steps of its primitive vector.
    pub projection: Rat,
    /// `selected_k`.
    pub selected: i64,
    /// `assigned_refined_node`.
    pub node: Node,
}

/// The largest refinement power whose factor `1 << power` is an `i64`.
pub const MAX_REFINEMENT_POWER: u32 = 62;

/// What `admit_domain` reads of the frame past the coverage and the offset.
#[derive(Debug, Clone, PartialEq)]
pub struct Admission {
    /// `isinstance(context.frame, RationalAffinePlanarMetricV2)` (else `DOMAIN_IS_NOT_PLANAR_ADMITTED` with the frame's class name).
    pub planar_metric: bool,
    /// `type(frame.planarity_certificate).__name__`.
    pub certificate: String,
    /// The `PlanarityKind` the kernel's own checks give the certificate, `None` when none (`DOMAIN_IS_NOT_PLANAR_ADMITTED`).
    pub planarity: Option<String>,
    /// `certificate.stretch` of a developable chart.
    pub stretch: Option<Stretch>,
    /// `certificate.chart_boundary_overlap_count` of a developable chart.
    pub boundary_overlaps: u64,
    /// `certificate.width_distortion` of a near-planar frame (`None`: the certificate carries none).
    pub width: Option<Width>,
}

/// `DevelopableStretchCertificateV1`: the judge derives the band from the budget (`band_bounds`).
#[derive(Debug, Clone, PartialEq)]
pub struct Stretch {
    pub law: String,
    pub budget: Rat,
    pub measured: u64,
    pub outside: u64,
    pub first_outside: Option<String>,
    pub worst: Option<String>,
    pub worst_band_squared_upper: Rat,
    pub degenerate: u64,
    pub flipped: u64,
    pub first_flipped: Option<String>,
}

/// `NearPlanarWidthDistortionCertificateV1`: the judge derives the threshold from the budget (`width_distortion_threshold`).
#[derive(Debug, Clone, PartialEq)]
pub struct Width {
    pub law: String,
    pub budget: Rat,
    pub min_cos_squared: Rat,
    pub measured: u64,
    /// `(triangle, face)` of the worst triangle.
    pub worst: Option<(String, String)>,
    pub degenerate: u64,
    pub first_degenerate: Option<String>,
    pub folded: u64,
    /// `(triangle, face)` of the first folded triangle.
    pub first_folded: Option<(String, String)>,
}

/// A lattice node `(x, y)`.
pub type Node = (i64, i64);

/// The chain station table, the span map and the price of both.
#[derive(Debug, Clone, PartialEq)]
pub struct Stations {
    /// The six articles (`spent_by_article` order) the reference spent computing the table on cold memory.
    pub price: [u64; 6],
    /// The nested priced values the price includes (empty for the table).
    pub nested: Vec<String>,
    pub table: StationTable,
    /// `source_chain_by_span`: region -> (undirected lattice span `(x0, y0, x1, y1)` -> physical chain id), in dict order.
    pub spans: Vec<(Name, Vec<([i64; 4], Name)>)>,
    /// What the count left in the canonicalization memory (schema 7, STATIONS_MEMORY_ON_WIRE_V1).
    pub memory: StationsMemory,
}

/// STATIONS_MEMORY_ON_WIRE_V1 (schema 7): `FactorizationMemoryDeltaV1` of the table's count on cold memory - the entries the priced memo
/// entry `("stations",)` records beside the price. A priced hit of the reference replays them (`replay_factorization_memory`) into the memory
/// the materialization reset, BEFORE the exact mesh: a radicand of a later stage that shares a prime with them is factored by division there,
/// where a cold memory runs Pollard-Brent on the whole radicand and pays for it (or runs out of budget). The tick replays them the same way.
/// Each table in its insertion order; integers are naturals.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct StationsMemory {
    /// `_FACTORIZATION_MEMO`: `n -> ((prime, power), ...)`, primes ascending, the product `n`.
    pub factorizations: Vec<(UBig, Vec<(UBig, u64)>)>,
    /// `_SQUAREFREE_MEMO`: `n -> (outside, inside)` with `n = outside^2 * inside`.
    pub squarefree: Vec<(UBig, (UBig, UBig))>,
    /// `_PRIME_SUPPORT_MEMO`: `radicand -> primes ascending`, each dividing the radicand.
    pub supports: Vec<(UBig, Vec<UBig>)>,
    /// The primes the count proved, ascending (the registry's order).
    pub primes: Vec<UBig>,
}

/// `StationRunV1`.
#[derive(Debug, Clone, PartialEq)]
pub struct StationRun {
    pub run_id: Name,
    pub chain_id: Name,
    pub chain_use_id: Name,
    pub run_index: i64,
    pub origin: Node,
    pub direction: Node,
    pub s_origin: SqrtSum,
    pub inverse_length: SqrtSum,
    pub covector: (Rat, Rat),
    pub physical_edge_ids: Vec<Name>,
    pub lineage_ids: Vec<Name>,
}

/// `StationEdgeV1`, keyed by `(region, (x0, y0, x1, y1))`: the key is the edge's ends in the direction of the loop.
#[derive(Debug, Clone, PartialEq)]
pub struct StationEdge {
    pub region_id: Name,
    pub key: [i64; 4],
    pub run_id: Name,
    pub chain_id: Name,
    pub chain_use_id: Name,
    pub physical_edge_id: Name,
    pub start: Node,
    pub end: Node,
    pub start_vertex_id: Option<Name>,
    pub end_vertex_id: Option<Name>,
    pub along_chain_use: bool,
}

/// `StationCornerV1`: the keys of the loop edges into and out of the node (an edge of a wall names no `ChainUse` and has no row in
/// [`StationTable::edges`], so these are loop edges, not necessarily edges of the table).
#[derive(Debug, Clone, PartialEq)]
pub struct StationCorner {
    pub region_id: Name,
    pub node: Node,
    pub vertex_id: Option<Name>,
    pub incoming: [i64; 4],
    pub outgoing: [i64; 4],
}

/// `ChainStationTableV1`, every dict as its items in order.
#[derive(Debug, Clone, PartialEq)]
pub struct StationTable {
    pub scale: i64,
    /// `(g00, g01, g11)` of the frame's gram.
    pub gram: [Rat; 3],
    pub runs: Vec<StationRun>,
    pub edges: Vec<StationEdge>,
    /// `(region, node) -> corners`.
    pub corners: Vec<((Name, Node), Vec<StationCorner>)>,
    /// `(region, node) -> vertex id or None`.
    pub node_vertex_ids: Vec<((Name, Node), Option<Name>)>,
    /// Sorted.
    pub unnamed_chain_ids: Vec<Name>,
    /// Sorted.
    pub restart_chain_ids: Vec<Name>,
    pub counters: Vec<(Name, i64)>,
    pub skips: Vec<(Name, Name)>,
    pub flow_of_run: Vec<(Name, Name)>,
    pub joins: Vec<((Name, Name), SqrtSum)>,
    pub frame_of_run: Vec<(Name, Name)>,
    /// `(flow key, closing use, opening use, chain of the opener)`.
    pub cuts: Vec<[Name; 4]>,
    /// `(vertex, use before, use after, kind)`.
    pub same_chain_joins: Vec<[Name; 4]>,
    /// `(vertex, use before, use after)`.
    pub plan_joins: Vec<[Name; 3]>,
    pub fold_miters: Vec<Name>,
    pub density_zero_miters: Vec<Name>,
}

impl StationTable {
    /// Every `(region, ...)` the table names: of its edges, corners and nodes.
    pub fn region_ids(&self) -> impl Iterator<Item = &Name> {
        let edges = self.edges.iter().map(|edge| &edge.region_id);
        let corners = self.corners.iter().map(|((region, _), _)| region);
        let nodes = self.node_vertex_ids.iter().map(|((region, _), _)| region);
        edges.chain(corners).chain(nodes)
    }

    /// Every physical chain the table names: of its runs and edges and the opener of every cut.
    pub fn chain_ids(&self) -> impl Iterator<Item = &Name> {
        let runs = self.runs.iter().map(|run| &run.chain_id);
        let edges = self.edges.iter().map(|edge| &edge.chain_id);
        runs.chain(edges).chain(self.cuts.iter().map(|cut| &cut[3]))
    }

    /// Every chain use the table names: of its runs and edges, both uses of every cut and of every join.
    pub fn use_ids(&self) -> impl Iterator<Item = &Name> {
        let runs = self.runs.iter().map(|run| &run.chain_use_id);
        let edges = self.edges.iter().map(|edge| &edge.chain_use_id);
        let cuts = self.cuts.iter().flat_map(|cut| &cut[1..3]);
        let same_chain = self.same_chain_joins.iter().flat_map(|join| &join[1..3]);
        let plan = self.plan_joins.iter().flat_map(|join| &join[1..3]);
        runs.chain(edges).chain(cuts).chain(same_chain).chain(plan)
    }
}

// ---- writer -----------------------------------------------------------------------------------------------------

fn node(out: &mut RowWriter, value: &Node) {
    out.i64(value.0);
    out.i64(value.1);
}

fn quad(out: &mut RowWriter, value: &[i64; 4]) {
    for item in value {
        out.i64(*item);
    }
}

fn opt_pair(out: &mut RowWriter, value: &Option<(String, String)>) {
    out.bool(value.is_some());
    if let Some((first, second)) = value {
        out.str(first);
        out.str(second);
    }
}

fn texts<const N: usize>(out: &mut RowWriter, rows: &[[Name; N]]) {
    out.count(rows.len());
    for row in rows {
        for item in row {
            out.str(item);
        }
    }
}

fn pairs(out: &mut RowWriter, rows: &[(Name, Name)]) {
    out.count(rows.len());
    for (first, second) in rows {
        out.str(first);
        out.str(second);
    }
}

fn admission(out: &mut RowWriter, value: &Admission) {
    out.bool(value.planar_metric);
    out.str(&value.certificate);
    out.opt_str(value.planarity.as_deref());
    out.bool(value.stretch.is_some());
    if let Some(item) = &value.stretch {
        out.str(&item.law);
        out.rat(&item.budget);
        out.uint(item.measured);
        out.uint(item.outside);
        out.opt_str(item.first_outside.as_deref());
        out.opt_str(item.worst.as_deref());
        out.rat(&item.worst_band_squared_upper);
        out.uint(item.degenerate);
        out.uint(item.flipped);
        out.opt_str(item.first_flipped.as_deref());
    }
    out.uint(value.boundary_overlaps);
    out.bool(value.width.is_some());
    if let Some(item) = &value.width {
        out.str(&item.law);
        out.rat(&item.budget);
        out.rat(&item.min_cos_squared);
        out.uint(item.measured);
        opt_pair(out, &item.worst);
        out.uint(item.degenerate);
        out.opt_str(item.first_degenerate.as_deref());
        out.uint(item.folded);
        opt_pair(out, &item.first_folded);
    }
}

fn table(out: &mut RowWriter, value: &StationTable) {
    out.i64(value.scale);
    for rat in &value.gram {
        out.rat(rat);
    }
    out.count(value.runs.len());
    for run in &value.runs {
        for text in [&run.run_id, &run.chain_id, &run.chain_use_id] {
            out.str(text);
        }
        out.i64(run.run_index);
        node(out, &run.origin);
        node(out, &run.direction);
        out.sum(&run.s_origin);
        out.sum(&run.inverse_length);
        out.rat(&run.covector.0);
        out.rat(&run.covector.1);
        out.strs(&run.physical_edge_ids);
        out.strs(&run.lineage_ids);
    }
    out.count(value.edges.len());
    for edge in &value.edges {
        out.str(&edge.region_id);
        quad(out, &edge.key);
        for text in [&edge.run_id, &edge.chain_id, &edge.chain_use_id, &edge.physical_edge_id] {
            out.str(text);
        }
        node(out, &edge.start);
        node(out, &edge.end);
        out.opt_str(edge.start_vertex_id.as_deref());
        out.opt_str(edge.end_vertex_id.as_deref());
        out.bool(edge.along_chain_use);
    }
    out.count(value.corners.len());
    for ((region, at), corners) in &value.corners {
        out.str(region);
        node(out, at);
        out.count(corners.len());
        for corner in corners {
            out.str(&corner.region_id);
            node(out, &corner.node);
            out.opt_str(corner.vertex_id.as_deref());
            quad(out, &corner.incoming);
            quad(out, &corner.outgoing);
        }
    }
    out.count(value.node_vertex_ids.len());
    for ((region, at), vertex) in &value.node_vertex_ids {
        out.str(region);
        node(out, at);
        out.opt_str(vertex.as_deref());
    }
    out.strs(&value.unnamed_chain_ids);
    out.strs(&value.restart_chain_ids);
    out.count(value.counters.len());
    for (name, count) in &value.counters {
        out.str(name);
        out.i64(*count);
    }
    pairs(out, &value.skips);
    pairs(out, &value.flow_of_run);
    out.count(value.joins.len());
    for ((first, second), station) in &value.joins {
        out.str(first);
        out.str(second);
        out.sum(station);
    }
    pairs(out, &value.frame_of_run);
    texts(out, &value.cuts);
    texts(out, &value.same_chain_joins);
    texts(out, &value.plan_joins);
    out.strs(&value.fold_miters);
    out.strs(&value.density_zero_miters);
}

pub(crate) fn materialize(value: &MaterializeFacts) -> Vec<u8> {
    let mut out = RowWriter::default();
    out.uint(MATERIALIZE_SCHEMA);
    admission(&mut out, &value.admission);
    let stations = &value.stations;
    for article in stations.price {
        out.uint(article);
    }
    out.strs(&stations.nested);
    table(&mut out, &stations.table);
    out.count(stations.spans.len());
    for (region, spans) in &stations.spans {
        out.str(region);
        out.count(spans.len());
        for (span, chain) in spans {
            out.key(span);
            out.str(chain);
        }
    }
    stations_memory(&mut out, &stations.memory);
    grid(&mut out, &value.grid);
    chords(&mut out, value.chords.as_ref());
    station_law(&mut out, &value.station_law);
    surface(&mut out, value.surface.as_ref(), &value.opposed);
    out.finish()
}

fn natural(out: &mut RowWriter, value: &UBig) {
    out.int(&IBig::from(value.clone()));
}

fn naturals(out: &mut RowWriter, values: &[UBig]) {
    out.count(values.len());
    for value in values {
        natural(out, value);
    }
}

fn stations_memory(out: &mut RowWriter, memory: &StationsMemory) {
    out.count(memory.factorizations.len());
    for (key, pairs) in &memory.factorizations {
        natural(out, key);
        out.count(pairs.len());
        for (prime, power) in pairs {
            natural(out, prime);
            out.uint(*power);
        }
    }
    out.count(memory.squarefree.len());
    for (key, (outside, inside)) in &memory.squarefree {
        natural(out, key);
        natural(out, outside);
        natural(out, inside);
    }
    out.count(memory.supports.len());
    for (key, primes) in &memory.supports {
        natural(out, key);
        naturals(out, primes);
    }
    naturals(out, &memory.primes);
}

fn surface(out: &mut RowWriter, value: Option<&SurfaceLift>, opposed: &[OpposedTriangle]) {
    out.bool(value.is_some());
    let Some(value) = value else {
        return;
    };
    out.count(opposed.len());
    for item in opposed {
        out.str(&item.triangle);
        out.str(&item.vertex);
        out.f64(item.worst);
        out.bool(item.floor.is_some());
        if let Some(floor) = item.floor {
            out.f64(floor);
        }
    }
    match value {
        SurfaceLift::Lift(facts) => {
            out.str(SURFACE_KINDS[0]);
            out.i64(facts.scale);
            out.count(facts.triangles.len());
            for triangle in &facts.triangles {
                out.str(&triangle.name);
                for (x, y) in &triangle.chart {
                    out.rat(x);
                    out.rat(y);
                }
                for corner in &triangle.corners {
                    for axis in corner {
                        out.rat(axis);
                    }
                }
                out.bool(triangle.normals.is_some());
                for normal in triangle.normals.iter().flatten() {
                    for axis in normal {
                        out.f64(*axis);
                    }
                }
                out.str(&triangle.face);
            }
            out.uint(facts.degenerate);
            out.uint(facts.snapped);
            out.rat(&facts.residual);
            out.uint(facts.collapsed);
            for text in &facts.notes.head {
                out.str(text);
            }
            out.count(facts.notes.after.len());
            for line in &facts.notes.after {
                for text in line {
                    out.str(text);
                }
            }
            out.bool(facts.notes.opposition.is_some());
            if let Some(line) = &facts.notes.opposition {
                out.uint(line.at);
                out.str(&line.outcome);
                out.str(&line.token);
            }
        }
        SurfaceLift::Refused { outcome, detail } => {
            out.str(SURFACE_KINDS[1]);
            out.str(outcome);
            out.str(detail);
        }
        SurfaceLift::Unavailable(name) => {
            out.str(SURFACE_KINDS[2]);
            out.str(name);
        }
    }
}

fn station_law(out: &mut RowWriter, value: &StationLaw) {
    out.bool(value.full);
    out.rat(&value.bend);
    out.strs(&value.kinds);
    out.strs(&value.corners);
    out.count(value.neighbours.len());
    for face in &value.neighbours {
        out.str(&face.face_id);
        out.str(&face.patch_id);
        out.strs(&face.vertices);
        out.count(face.positions.len());
        for position in &face.positions {
            out.bool(position.is_some());
            if let Some(point) = position {
                for axis in point {
                    out.f64(*axis);
                }
            }
        }
    }
}

fn grid(out: &mut RowWriter, value: &Grid) {
    out.bool(value.window_step.is_some());
    if let Some(step) = &value.window_step {
        out.rat(step);
    }
    out.strs(&value.snap_notes);
}

fn chords(out: &mut RowWriter, value: Option<&ChordBinding>) {
    out.bool(value.is_some());
    let Some(binding) = value else {
        return;
    };
    out.uint(u64::from(binding.refinement_power));
    out.count(binding.chains.len());
    for chain in &binding.chains {
        out.str(&chain.chain_id);
        out.i64(chain.refined_span);
        node(out, &chain.base_start);
        node(out, &chain.direction);
        out.count(chain.assignments.len());
        for item in &chain.assignments {
            out.i64(item.ordinal);
            out.str(&item.vertex_id);
            out.rat(&item.projection);
            out.i64(item.selected);
            node(out, &item.node);
        }
    }
}

// ---- reader -----------------------------------------------------------------------------------------------------

fn many<T>(input: &mut RowReader<'_>, mut item: impl FnMut(&mut RowReader<'_>) -> Read<T>) -> Read<Vec<T>> {
    let count = input.count()?;
    let mut out = Vec::with_capacity(count.min(RESERVE_AHEAD));
    for _ in 0..count {
        out.push(item(input)?);
    }
    Ok(out)
}

fn read_node(input: &mut RowReader<'_>) -> Read<Node> {
    Ok((input.i64()?, input.i64()?))
}

fn read_quad(input: &mut RowReader<'_>) -> Read<[i64; 4]> {
    Ok([input.i64()?, input.i64()?, input.i64()?, input.i64()?])
}

fn read_opt_pair(input: &mut RowReader<'_>) -> Read<Option<(String, String)>> {
    Ok(if input.bool()? { Some((input.str()?, input.str()?)) } else { None })
}

fn read_texts<const N: usize>(input: &mut RowReader<'_>) -> Read<Vec<[Name; N]>> {
    many(input, |input| {
        let row: Vec<Name> = (0..N).map(|_| input.name()).collect::<Read<_>>()?;
        row.try_into().map_err(|_| format!("a row of {N} names"))
    })
}

fn read_pairs(input: &mut RowReader<'_>) -> Read<Vec<(Name, Name)>> {
    many(input, |input| Ok((input.name()?, input.name()?)))
}

fn read_admission(input: &mut RowReader<'_>) -> Read<Admission> {
    let planar_metric = input.bool()?;
    let certificate = input.str()?;
    let planarity = input.opt_str()?;
    let stretch = if input.bool()? {
        Some(Stretch {
            law: input.str()?,
            budget: input.rat()?,
            measured: input.uint()?,
            outside: input.uint()?,
            first_outside: input.opt_str()?,
            worst: input.opt_str()?,
            worst_band_squared_upper: input.rat()?,
            degenerate: input.uint()?,
            flipped: input.uint()?,
            first_flipped: input.opt_str()?,
        })
    } else {
        None
    };
    let boundary_overlaps = input.uint()?;
    let width = if input.bool()? {
        Some(Width {
            law: input.str()?,
            budget: input.rat()?,
            min_cos_squared: input.rat()?,
            measured: input.uint()?,
            worst: read_opt_pair(input)?,
            degenerate: input.uint()?,
            first_degenerate: input.opt_str()?,
            folded: input.uint()?,
            first_folded: read_opt_pair(input)?,
        })
    } else {
        None
    };
    Ok(Admission { planar_metric, certificate, planarity, stretch, boundary_overlaps, width })
}

/// The planarity kind is known, the judge records are those of the kind, and no judge budget is negative.
fn check_admission(admission: &Admission) -> Read<()> {
    if let Some(kind) = &admission.planarity {
        if !PLANARITY_KINDS.contains(&kind.as_str()) {
            return Err(format!("admission planarity {kind:.60} is not a PlanarityKind"));
        }
    }
    // the judges divide by `1 + budget` (`band_bounds`, `width_distortion_threshold`): a budget is never negative
    let negative = |budget: &Rat| budget.signum() < 0;
    if admission.stretch.as_ref().is_some_and(|item| negative(&item.budget)) || admission.width.as_ref().is_some_and(|item| negative(&item.budget)) {
        return Err("admission: a negative judge budget".to_owned());
    }
    match admission.planarity.as_deref() {
        Some("DEVELOPABLE_UNFOLDED") if admission.stretch.is_none() => Err("admission: a developable chart without its stretch record".to_owned()),
        Some(kind) if kind != "DEVELOPABLE_UNFOLDED" && (admission.stretch.is_some() || admission.boundary_overlaps != 0) => {
            Err(format!("admission: a stretch record on a {kind} frame"))
        }
        Some(kind) if kind != "NEAR_PLANAR" && admission.width.is_some() => Err(format!("admission: a width-distortion record on a {kind} frame")),
        None if admission.stretch.is_some() || admission.width.is_some() || admission.boundary_overlaps != 0 => {
            Err("admission: judge records without a planarity kind".to_owned())
        }
        _ => Ok(()),
    }
}

fn read_table(input: &mut RowReader<'_>) -> Read<StationTable> {
    let scale = input.i64()?;
    let gram = [input.rat()?, input.rat()?, input.rat()?];
    let runs = many(input, |input| {
        Ok(StationRun {
            run_id: input.name()?,
            chain_id: input.name()?,
            chain_use_id: input.name()?,
            run_index: input.i64()?,
            origin: read_node(input)?,
            direction: read_node(input)?,
            s_origin: input.sum()?,
            inverse_length: input.sum()?,
            covector: (input.rat()?, input.rat()?),
            physical_edge_ids: input.names()?,
            lineage_ids: input.names()?,
        })
    })?;
    let edges = many(input, |input| {
        Ok(StationEdge {
            region_id: input.name()?,
            key: read_quad(input)?,
            run_id: input.name()?,
            chain_id: input.name()?,
            chain_use_id: input.name()?,
            physical_edge_id: input.name()?,
            start: read_node(input)?,
            end: read_node(input)?,
            start_vertex_id: input.opt_name()?,
            end_vertex_id: input.opt_name()?,
            along_chain_use: input.bool()?,
        })
    })?;
    let corners = many(input, |input| {
        let key = (input.name()?, read_node(input)?);
        let items = many(input, |input| {
            Ok(StationCorner {
                region_id: input.name()?,
                node: read_node(input)?,
                vertex_id: input.opt_name()?,
                incoming: read_quad(input)?,
                outgoing: read_quad(input)?,
            })
        })?;
        Ok((key, items))
    })?;
    let node_vertex_ids = many(input, |input| Ok(((input.name()?, read_node(input)?), input.opt_name()?)))?;
    let unnamed_chain_ids = input.names()?;
    let restart_chain_ids = input.names()?;
    let counters = many(input, |input| Ok((input.name()?, input.i64()?)))?;
    let skips = read_pairs(input)?;
    let flow_of_run = read_pairs(input)?;
    let joins = many(input, |input| Ok(((input.name()?, input.name()?), input.sum()?)))?;
    let frame_of_run = read_pairs(input)?;
    Ok(StationTable {
        scale,
        gram,
        runs,
        edges,
        corners,
        node_vertex_ids,
        unnamed_chain_ids,
        restart_chain_ids,
        counters,
        skips,
        flow_of_run,
        joins,
        frame_of_run,
        cuts: read_texts(input)?,
        same_chain_joins: read_texts(input)?,
        plan_joins: read_texts(input)?,
        fold_miters: input.names()?,
        density_zero_miters: input.names()?,
    })
}

/// Every key of `keys` once (`what` names the dict in the refusal).
fn unique<K: std::hash::Hash + Eq + std::fmt::Debug>(keys: impl Iterator<Item = K>, what: &str) -> Read<()> {
    let mut seen = HashSet::new();
    for key in keys {
        if let Some(twice) = seen.replace(key) {
            return Err(format!("stations: the {what} key {:.120} twice", format!("{twice:?}")));
        }
    }
    Ok(())
}

/// Strictly increasing (a sorted set).
fn sorted_set(items: &[Name], what: &str) -> Read<()> {
    match items.windows(2).find(|pair| pair[0] >= pair[1]) {
        Some(pair) => Err(format!("stations: the {what} are not a sorted set at {:.80}", pair[1])),
        None => Ok(()),
    }
}

fn ends(node: &Node, other: &Node) -> [i64; 4] {
    [node.0, node.1, other.0, other.1]
}

/// `G * direction` (`gram` is `(g00, g01, g11)`).
fn covector_of(gram: &[Rat; 3], direction: &Node) -> (Rat, Rat) {
    let (x, y) = (Rat::from_i64(direction.0), Rat::from_i64(direction.1));
    (gram[0].mul(&x).add(&gram[1].mul(&y)), gram[1].mul(&x).add(&gram[2].mul(&y)))
}

/// The runs: unique ids, the redundant covector and inverse length agree with the direction (`covector = G d`; the inverse length is zero
/// exactly when the direction is, as the reference sets it for an edge of zero length).
fn check_runs(table: &StationTable) -> Read<HashSet<&str>> {
    let mut runs = HashSet::with_capacity(table.runs.len());
    for run in &table.runs {
        if !runs.insert(&*run.run_id) {
            return Err(format!("stations: the run {:.80} twice", run.run_id));
        }
        if run.covector != covector_of(&table.gram, &run.direction) {
            return Err(format!("stations: the covector of the run {:.80} is not the gram times its direction", run.run_id));
        }
        if (run.direction == (0, 0)) != run.inverse_length.is_zero() {
            return Err(format!("stations: the inverse length of the run {:.80} does not match its direction {:?}", run.run_id, run.direction));
        }
    }
    Ok(runs)
}

/// The edges and corners: an edge's key is its two ends, a corner sits under its own `(region, node)` between a loop edge that ends at the
/// node and one that starts there.
fn check_loops(table: &StationTable) -> Read<()> {
    for edge in &table.edges {
        if edge.key != ends(&edge.start, &edge.end) {
            return Err(format!("stations: the edge {:?} of {:.80} runs from {:?} to {:?}", edge.key, edge.region_id, edge.start, edge.end));
        }
    }
    for ((region, at), corners) in &table.corners {
        for corner in corners {
            if corner.region_id != *region || corner.node != *at {
                return Err(format!("stations: a corner of ({:.80}, {:?}) under the key ({:.80}, {at:?})", corner.region_id, corner.node, region));
            }
            if corner.incoming[2..] != [at.0, at.1] || corner.outgoing[..2] != [at.0, at.1] {
                return Err(format!("stations: the corner ({region:.80}, {at:?}) is not between {:?} and {:?}", corner.incoming, corner.outgoing));
            }
        }
    }
    Ok(())
}

/// The references inside the table: every run id is unique, every edge, join, flow and frame names a run of the table, the dict keys are
/// unique as the dicts they come from, the redundant fields agree, and the gram is positive definite.
fn check_table(table: &StationTable) -> Read<()> {
    if table.scale <= 0 {
        return Err(format!("stations: the scale {} is not positive", table.scale));
    }
    let [g00, g01, g11] = &table.gram;
    if g00.signum() <= 0 || g00.mul(g11).sub(&g01.mul(g01)).signum() <= 0 {
        return Err("stations: the gram is not positive definite".to_owned());
    }
    let runs = check_runs(table)?;
    let known = |run: &str, what: &str| -> Read<()> {
        if runs.contains(run) {
            Ok(())
        } else {
            Err(format!("stations: {what} names the run {run:.80}, which the table does not hold"))
        }
    };
    for edge in &table.edges {
        known(&edge.run_id, "an edge")?;
    }
    for ((first, second), _) in &table.joins {
        known(first, "a join")?;
        known(second, "a join")?;
    }
    for (run, _) in &table.flow_of_run {
        known(run, "a flow")?;
    }
    for (run, _) in &table.frame_of_run {
        known(run, "a frame")?;
    }
    unique(table.edges.iter().map(|edge| (&*edge.region_id, edge.key)), "edge")?;
    unique(table.corners.iter().map(|((region, at), _)| (&**region, *at)), "corner")?;
    unique(table.node_vertex_ids.iter().map(|((region, at), _)| (&**region, *at)), "node")?;
    unique(table.counters.iter().map(|(name, _)| &**name), "counter")?;
    unique(table.flow_of_run.iter().map(|(run, _)| &**run), "flow")?;
    unique(table.joins.iter().map(|((first, second), _)| (&**first, &**second)), "join")?;
    unique(table.frame_of_run.iter().map(|(run, _)| &**run), "frame")?;
    sorted_set(&table.unnamed_chain_ids, "unnamed chains")?;
    sorted_set(&table.restart_chain_ids, "restarted chains")?;
    check_loops(table)?;
    for cut in &table.cuts {
        if cut[0].strip_prefix(FLOW_KEY_PREFIX) != Some(&*cut[2]) {
            return Err(format!("stations: the cut of the flow {:.80} is not opened by {:.80}", cut[0], cut[2]));
        }
    }
    if let Some(join) = table.same_chain_joins.iter().find(|join| !SAME_CHAIN_JOIN_KINDS.contains(&&*join[3])) {
        return Err(format!("stations: a same-chain join of the kind {:.40}", join[3]));
    }
    Ok(())
}

/// The price fits a `u64`, its nested values are named once each, the table holds ([`check_table`]), and the span map names every region
/// once and every span of a region once.
fn check_stations(stations: &Stations) -> Read<()> {
    if stations.price.iter().try_fold(0u64, |sum, item| sum.checked_add(*item)).is_none() {
        return Err("stations: the price does not fit a u64".to_owned());
    }
    if stations.nested.iter().any(|name| name.is_empty() || name == "stations") {
        return Err("stations: a nested priced value without a name or named as the table".to_owned());
    }
    unique(stations.nested.iter(), "nested priced value")?;
    check_table(&stations.table)?;
    let mut regions = HashSet::with_capacity(stations.spans.len());
    for (region, spans) in &stations.spans {
        if !regions.insert(&**region) {
            return Err(format!("stations: the span map of {region:.80} twice"));
        }
        unique(spans.iter().map(|(span, _)| *span), "span")?;
    }
    check_memory(&stations.memory)
}

/// Primes strictly ascending, at least 2 and each one prime (`what` names the list in the refusal). The proof is the canon's own
/// `is_prime` (PRIMALITY_BPSW_V1, deterministic) under an unlimited budget, run once per distinct value (`known` holds the ones it already
/// passed): a memory that names a composite as a prime would send a later squarefree split to a different canonical form.
fn ascending_primes(primes: &[UBig], what: &str, known: &mut HashSet<UBig>) -> Read<()> {
    if primes.first().is_some_and(|prime| *prime < UBig::from(2u8)) || primes.windows(2).any(|pair| pair[0] >= pair[1]) {
        return Err(format!("stations: the memory's {what} are not primes ascending"));
    }
    for prime in primes {
        if known.contains(prime) {
            continue;
        }
        if !cftuv_canon::factor::is_prime(prime, &mut cftuv_canon::WorkBudget::unlimited()).unwrap_or(false) {
            return Err(format!("stations: the memory's {what} name {prime}, which is not a prime"));
        }
        known.insert(prime.clone());
    }
    Ok(())
}

/// What the memory replays must be what the count could have written: every key once per table and at least 2 (the tables never hold 0
/// or 1), a factorization by ascending primes with positive powers whose product is its key, a squarefree split `outside^2 * inside` equal to
/// its key, a support of ascending primes that divide its key and leave nothing of it, and the proven primes ascending. Every prime the
/// memory names (in a factorization, a support or the proven list) is proven prime by [`ascending_primes`].
fn check_memory(memory: &StationsMemory) -> Read<()> {
    let mut known = HashSet::new();
    let two = UBig::from(2u8);
    let small = |key: &UBig, what: &str| if *key < two { Err(format!("stations: the memory's {what} key {key} is below 2")) } else { Ok(()) };
    unique(memory.factorizations.iter().map(|(key, _)| key), "memory factorization")?;
    for (key, pairs) in &memory.factorizations {
        small(key, "factorization")?;
        let primes: Vec<UBig> = pairs.iter().map(|(prime, _)| prime.clone()).collect();
        ascending_primes(&primes, "factorization primes", &mut known)?;
        let product = pairs.iter().try_fold(UBig::ONE, |total, (prime, power)| match usize::try_from(*power) {
            Ok(power) if power > 0 => Ok(total * prime.pow(power)),
            _ => Err(format!("stations: the memory's factorization of {key} has the power {power}")),
        })?;
        if product != *key {
            return Err(format!("stations: the memory's factorization of {key} does not multiply back to it"));
        }
    }
    unique(memory.squarefree.iter().map(|(key, _)| key), "memory squarefree split")?;
    for (key, (outside, inside)) in &memory.squarefree {
        small(key, "squarefree split")?;
        if outside * outside * inside != *key {
            return Err(format!("stations: the memory's squarefree split of {key} does not multiply back to it"));
        }
    }
    unique(memory.supports.iter().map(|(key, _)| key), "memory support")?;
    for (key, primes) in &memory.supports {
        small(key, "support")?;
        ascending_primes(primes, "support primes", &mut known)?;
        // every prime divides the key, and dividing them all out leaves nothing
        let mut remainder = key.clone();
        for prime in primes {
            if &remainder % prime != UBig::ZERO {
                return Err(format!("stations: the memory's support of {key} is not the set of its prime divisors"));
            }
            while &remainder % prime == UBig::ZERO {
                remainder /= prime;
            }
        }
        if remainder != UBig::ONE {
            return Err(format!("stations: the memory's support of {key} is not the set of its prime divisors"));
        }
    }
    ascending_primes(&memory.primes, "proven primes", &mut known)
}

/// A window step is positive; a snap note is a text.
fn check_grid(grid: &Grid) -> Read<()> {
    if grid.window_step.as_ref().is_some_and(|step| step.signum() <= 0) {
        return Err("grid: the window step is not positive".to_owned());
    }
    if grid.snap_notes.iter().any(String::is_empty) {
        return Err("grid: an empty snap note".to_owned());
    }
    Ok(())
}

/// The factor `1 << power` is an `i64`, the chains are by id and the assignments of a chain by ordinal (strictly: the plan sorts them, so a
/// repeated key would leave the order to the writer's set), and every anchor `base start * factor` is an `i64`.
fn check_chords(binding: &ChordBinding) -> Read<()> {
    if binding.refinement_power > MAX_REFINEMENT_POWER {
        return Err(format!("chords: the refinement power {} is beyond {MAX_REFINEMENT_POWER}", binding.refinement_power));
    }
    let factor = 1i64 << binding.refinement_power;
    for (index, chain) in binding.chains.iter().enumerate() {
        if index > 0 && binding.chains[index - 1].chain_id >= chain.chain_id {
            return Err(format!("chords: the chain {:.80} is not after {:.80}", chain.chain_id, binding.chains[index - 1].chain_id));
        }
        if chain.base_start.0.checked_mul(factor).is_none() || chain.base_start.1.checked_mul(factor).is_none() {
            return Err(format!("chords: the anchor of the chain {:.80} overflows an i64", chain.chain_id));
        }
        if chain.assignments.windows(2).any(|pair| pair[0].ordinal >= pair[1].ordinal) {
            return Err(format!("chords: the assignments of the chain {:.80} are not by ordinal", chain.chain_id));
        }
    }
    Ok(())
}

/// The structure of the station law's inputs: a positive bend limit, kind names that are texts, the corners a sorted set, the neighbour faces
/// by face id (a repeated id is kept: which of them the law reads is the tick's decision, by name).
fn check_station_law(law: &StationLaw) -> Read<()> {
    if law.bend.signum() <= 0 {
        return Err("station law: the bend limit is not positive".to_owned());
    }
    if law.kinds.iter().any(|kind| kind.is_empty()) {
        return Err("station law: an empty chain kind".to_owned());
    }
    if let Some(pair) = law.corners.windows(2).find(|pair| pair[0] >= pair[1]) {
        return Err(format!("station law: the corner vertices are not a sorted set at {:.80}", pair[1]));
    }
    if let Some(pair) = law.neighbours.windows(2).find(|pair| pair[0].face_id > pair[1].face_id) {
        return Err(format!("station law: the neighbour faces are not by face id at {:.80}", pair[1].face_id));
    }
    Ok(())
}

/// Everything the reader validates. The encoder refuses the same facts (`PREPARED_WIRE_SECTION_MALFORMED`), so a worker never writes a wire
/// its reader would refuse.
pub(crate) fn check(facts: &MaterializeFacts) -> Read<()> {
    check_admission(&facts.admission)?;
    check_stations(&facts.stations)?;
    check_grid(&facts.grid)?;
    facts.chords.as_ref().map_or(Ok(()), check_chords)?;
    check_station_law(&facts.station_law)?;
    facts.surface.as_ref().map_or(Ok(()), check_surface)?;
    check_opposed(facts.surface.as_ref(), &facts.opposed)
}

/// `(b - a) x (c - a)` of a chart: `_triangle`'s twice area (zero is a degenerate projection, which the lift never keeps).
pub fn chart_twice_area(chart: &[(Rat, Rat); 3]) -> Rat {
    let [(ax, ay), (bx, by), (cx, cy)] = chart;
    bx.sub(ax).mul(&cy.sub(ay)).sub(&by.sub(ay).mul(&cx.sub(ax)))
}

/// The structure of the lift: a positive scale, the triangles strictly by name (`from_triangles` sorts them; a name is a triangle id) with a
/// projection of non-zero area, finite normals; a residual that is not negative; finite opposition records judged at a positive offset; a
/// refusal or a failure that names itself.
fn check_surface(lift: &SurfaceLift) -> Read<()> {
    let facts = match lift {
        SurfaceLift::Lift(facts) => facts,
        SurfaceLift::Refused { outcome, .. } if outcome.is_empty() => return Err("surface: a refusal without its outcome".to_owned()),
        SurfaceLift::Unavailable(name) if name.is_empty() => return Err("surface: a failure without its name".to_owned()),
        _ => return Ok(()),
    };
    if facts.scale <= 0 {
        return Err(format!("surface: the scale {} is not positive", facts.scale));
    }
    for (index, triangle) in facts.triangles.iter().enumerate() {
        if index > 0 && facts.triangles[index - 1].name >= triangle.name {
            return Err(format!("surface: the triangle {:.80} is not after {:.80}", triangle.name, facts.triangles[index - 1].name));
        }
        if chart_twice_area(&triangle.chart).signum() == 0 {
            return Err(format!("surface: the projection of the triangle {:.80} has no area", triangle.name));
        }
        if triangle.normals.iter().flatten().flatten().any(|axis| !axis.is_finite()) {
            return Err(format!("surface: a normal of the triangle {:.80} is not finite", triangle.name));
        }
    }
    if facts.notes.head[0].is_empty() || facts.notes.after.iter().any(|line| line[0].is_empty()) {
        return Err("surface: a diagnostic of the notes without its outcome".to_owned());
    }
    if facts.residual.signum() < 0 {
        return Err("surface: the snap residual is negative".to_owned());
    }
    if let Some(line) = &facts.notes.opposition {
        if line.outcome.is_empty() || line.at > facts.notes.after.len() as u64 {
            return Err(format!("surface: the opposition line at {} of {} lines, or without its outcome", line.at, facts.notes.after.len()));
        }
    }
    Ok(())
}

/// The judge facts (schema 8): only under a lift that the judge can reach (a lift or its refusal, not a failure), the triangles strictly by
/// name (the judge's order), each opposing (a finite worst cosine that is not positive) with a positive finite floor, but the last, which may
/// have no bound - and then the judge refuses at every offset, so the row is the reference's refusal.
fn check_opposed(surface: Option<&SurfaceLift>, opposed: &[OpposedTriangle]) -> Read<()> {
    if opposed.is_empty() {
        return Ok(());
    }
    if !matches!(surface, Some(SurfaceLift::Lift(_) | SurfaceLift::Refused { .. })) {
        return Err("surface: opposition facts without a lift the judge reaches".to_owned());
    }
    for (index, item) in opposed.iter().enumerate() {
        if index > 0 && opposed[index - 1].triangle >= item.triangle {
            return Err(format!("surface: the opposed triangle {:.80} is not after {:.80}", item.triangle, opposed[index - 1].triangle));
        }
        if !(item.worst.is_finite() && item.worst <= 0.0) {
            return Err(format!("surface: the opposed triangle {:.80} has the worst cosine {}", item.triangle, item.worst));
        }
        match item.floor {
            Some(floor) if !(floor.is_finite() && floor > 0.0) => {
                return Err(format!("surface: the opposed triangle {:.80} has the floor {floor}", item.triangle));
            }
            None if index + 1 != opposed.len() => {
                return Err(format!("surface: the unbounded triangle {:.80} is not the last the judge reaches", item.triangle));
            }
            None if !matches!(surface, Some(SurfaceLift::Refused { .. })) => {
                return Err(format!("surface: the unbounded triangle {:.80} under a lift, not its refusal", item.triangle));
            }
            _ => {}
        }
    }
    Ok(())
}

fn read_surface(input: &mut RowReader<'_>) -> Read<(Option<SurfaceLift>, Vec<OpposedTriangle>)> {
    if !input.bool()? {
        return Ok((None, Vec::new()));
    }
    let opposed = many(input, |input| {
        let (triangle, vertex, worst) = (input.name()?, input.name()?, input.f64()?);
        Ok(OpposedTriangle { triangle, vertex, worst, floor: if input.bool()? { Some(input.f64()?) } else { None } })
    })?;
    let kind = input.str()?;
    let lift = match kind.as_str() {
        "LIFT" => {
            let scale = input.i64()?;
            let triangles = many(input, |input| {
                let name = input.name()?;
                let mut chart = [(Rat::zero(), Rat::zero()), (Rat::zero(), Rat::zero()), (Rat::zero(), Rat::zero())];
                for point in &mut chart {
                    *point = (input.rat()?, input.rat()?);
                }
                let mut corners = [[Rat::zero(), Rat::zero(), Rat::zero()], [Rat::zero(), Rat::zero(), Rat::zero()], [Rat::zero(), Rat::zero(), Rat::zero()]];
                for corner in &mut corners {
                    for axis in corner.iter_mut() {
                        *axis = input.rat()?;
                    }
                }
                let normals = if input.bool()? {
                    let mut rows = [[0.0; 3]; 3];
                    for row in &mut rows {
                        for axis in row.iter_mut() {
                            *axis = input.f64()?;
                        }
                    }
                    Some(rows)
                } else {
                    None
                };
                Ok(SurfaceTriangle { name, chart, corners, normals, face: input.name()? })
            })?;
            let degenerate = input.uint()?;
            let snapped = input.uint()?;
            let residual = input.rat()?;
            let collapsed = input.uint()?;
            let head = [input.str()?, input.str()?];
            let after = many(input, |input| Ok([input.str()?, input.str()?, input.str()?]))?;
            let opposition = if input.bool()? { Some(OppositionLine { at: input.uint()?, outcome: input.str()?, token: input.str()? }) } else { None };
            SurfaceLift::Lift(SurfaceFacts { scale, triangles, degenerate, snapped, residual, collapsed, notes: SurfaceNotes { head, after, opposition } })
        }
        "REFUSED" => SurfaceLift::Refused { outcome: input.str()?, detail: input.str()? },
        "UNAVAILABLE" => SurfaceLift::Unavailable(input.str()?),
        other => return Err(format!("surface: the kind {other:.40} is not one of {SURFACE_KINDS:?}")),
    };
    Ok((Some(lift), opposed))
}

fn read_station_law(input: &mut RowReader<'_>) -> Read<StationLaw> {
    let full = input.bool()?;
    let bend = input.rat()?;
    let kinds = input.names()?;
    let corners = input.names()?;
    let neighbours = many(input, |input| {
        let face_id = input.name()?;
        let patch_id = input.name()?;
        let vertices = input.names()?;
        let positions = many(input, |input| Ok(if input.bool()? { Some([input.f64()?, input.f64()?, input.f64()?]) } else { None }))?;
        Ok(NeighbourFace { face_id, patch_id, vertices, positions })
    })?;
    Ok(StationLaw { full, bend, kinds, corners, neighbours })
}

fn read_natural(input: &mut RowReader<'_>) -> Read<UBig> {
    UBig::try_from(input.int()?).map_err(|_| "stations: a negative integer in the memory".to_owned())
}

fn read_stations_memory(input: &mut RowReader<'_>) -> Read<StationsMemory> {
    let factorizations = many(input, |input| {
        let key = read_natural(input)?;
        Ok((key, many(input, |input| Ok((read_natural(input)?, input.uint()?)))?))
    })?;
    let squarefree = many(input, |input| Ok((read_natural(input)?, (read_natural(input)?, read_natural(input)?))))?;
    let supports = many(input, |input| Ok((read_natural(input)?, many(input, read_natural)?)))?;
    let primes = many(input, read_natural)?;
    Ok(StationsMemory { factorizations, squarefree, supports, primes })
}

fn read_grid(input: &mut RowReader<'_>) -> Read<Grid> {
    let window_step = if input.bool()? { Some(input.rat()?) } else { None };
    Ok(Grid { window_step, snap_notes: input.strs()? })
}

fn read_chords(input: &mut RowReader<'_>) -> Read<Option<ChordBinding>> {
    if !input.bool()? {
        return Ok(None);
    }
    let power = input.uint()?;
    let refinement_power = u32::try_from(power).map_err(|_| format!("chords: the refinement power {power} is beyond {MAX_REFINEMENT_POWER}"))?;
    let chains = many(input, |input| {
        Ok(ChordChain {
            chain_id: input.name()?,
            refined_span: input.i64()?,
            base_start: read_node(input)?,
            direction: read_node(input)?,
            assignments: many(input, |input| {
                Ok(ChordAssignment { ordinal: input.i64()?, vertex_id: input.name()?, projection: input.rat()?, selected: input.i64()?, node: read_node(input)? })
            })?,
        })
    })?;
    Ok(Some(ChordBinding { refinement_power, chains }))
}

pub(crate) fn read_materialize(bytes: &[u8]) -> Read<MaterializeFacts> {
    let mut input = RowReader::new(bytes)?;
    let schema = input.uint()?;
    if schema != MATERIALIZE_SCHEMA {
        return Err(format!("schema {schema}, this reader knows {MATERIALIZE_SCHEMA}"));
    }
    let admission = read_admission(&mut input)?;
    let mut price = [0u64; 6];
    for article in &mut price {
        *article = input.uint()?;
    }
    let nested = input.strs()?;
    let table = read_table(&mut input)?;
    let spans = many(&mut input, |input| Ok((input.name()?, many(input, |input| Ok((input.quad_key()?, input.name()?)))?)))?;
    let memory = read_stations_memory(&mut input)?;
    let grid = read_grid(&mut input)?;
    let chords = read_chords(&mut input)?;
    let station_law = read_station_law(&mut input)?;
    let (surface, opposed) = read_surface(&mut input)?;
    input.finish()?;
    let facts =
        MaterializeFacts { admission, stations: Stations { price, nested, table, spans, memory }, grid, chords, station_law, surface, opposed };
    check(&facts)?;
    Ok(facts)
}
