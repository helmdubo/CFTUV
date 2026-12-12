//! The domain tick over the prepared wire (TICK_DOMAIN_NATIVE_V1, slice B2): `tick_domain(&PreparedDomain, &mut DomainMemo, ...)`.
//!
//! [`PreparedDomain`] is the decoded `PreparedDomainV1` (`cftuv-prepared`, PREPARED_DOMAIN_WIRE_V1) after the checks of every field the tick
//! consumes: `decode` checks structure only, so the semantics it leaves (the stage orders, the budget mode, the face owners against the faces,
//! the outcome and orientation names) are checked here and a violation is a named [`Decline::Input`]. [`DomainMemo`] is what the ticks of one
//! domain keep between widths: the coverage program replayed ONCE (`CoverageProgram::replay`), and nothing else yet.
//!
//! RUST_DOMAIN_WORK_BUDGET_V1: every tick starts from a fresh copy of the wire's PREPARE budget ([`PreparedDomain::fresh_budget`]); nothing a
//! tick spends is carried to the next one.
//!
//! Ported: the coverage at the width (`coverage`, slice B3a); `admit_domain` whole (a coverage that is not EXACT, an exhausted budget among
//! them, an offset outside the law, and the planar metric with the judges of its certificate, `admit`, over the MATERIALIZE section of the
//! wire, slice B3w); the chain station table read off the wire and charged as a priced memo hit ([`Paid`]; a price that does not fit is
//! declined by name, [`STATIONS_PRICE_UNPAID`], as the reference would recompute the table then); the materialization of a PLANAR_EXACT domain
//! at the request's chord and its alpha interval (`planar`, `interval`, TICK_PLANAR_ANSWER_V1; a chord that is not the reference's reads the
//! chain station plans under it, `chord`, TICK_CHORD_OFFSET_V1), with its drag certificate and the step memo that gives it its templates
//! (`certificate`, TICK_CERTIFICATE_FLAT_V1); the materialization of a domain lifted onto its source triangles from the lift on the wire
//! (`surface`, TICK_SURFACE_ANSWER_V1), its offset normals' opposition judged at the request's offset from the facts on the wire (`opposition`,
//! OPPOSITION_FACTS_ON_WIRE_V1), with its drag certificate and the same step memo (`certificate_surface`, TICK_CERTIFICATE_SURFACE_V1; an input
//! of its side cuts the port does not carry is [`NOT_PORTED_CERTIFICATE_SURFACE`]`:<why>`). Not ported yet: the verification of a step hit; a
//! tick that reaches it declines by name ([`NOT_PORTED_CERTIFICATE`]; a judge the wire's numbers do not carry is
//! [`NOT_PORTED_SURFACE_LIFT_OFFSET`]), as do plans the tick does not compute at a request chord
//! (`chord::CHORD_PLANS_DECLINED`): the whole domain stays on the Python reference. A wire without the MATERIALIZE section of this schema (an
//! older writer) is declined when it is opened (`INPUT:PREPARED_WIRE_SCHEMA`).
//!
//! Scope of a decline ([`Decline`]): a fact of the wire is kept; a decline that depends on the width is kept as the ONE-WAY transition of the
//! domain to the reference (`AT_WIDTH:`, and every decline after a width the tick answered is that transition); a width or an offset the tick
//! does not read is a decline of the run, that call only.

use std::sync::Arc;

use cftuv_canon::budget::{BudgetMode, WorkBudget};
use cftuv_core::rat::Rat;
use cftuv_prepared::{
    decode, decode_wire, CoverageProgram, MaterializeFacts, PreparationRefusalV1, PreparedDomainV1, ProgramRefusal, ReplayedProgram, StationLaw, SurfaceFacts,
    SurfaceLift, Wire,
};

use crate::admit::{admit, Verdict, PRODUCT_LIFT_LAW};
use crate::opposition::Judged;
use crate::buffers::DomainTickBuffers;
use crate::certificate::{recorded_templates, StepMemo, StepPlan, StepPut};
use crate::chord::ChordPlans;
use crate::coverage::{domain_coverage, recorded_coverage, CoverageMemo, DomainCoverage, Recorded, BUDGET_LAW};
use crate::Decline;

/// The UV policy the tick ports (`UV_DIRECT_STRIP_V1`, the product default). Every other policy is declined by its own name.
pub const UV_DIRECT_STRIP: &str = "UV_DIRECT_STRIP_V1";
/// TICK_CERTIFICATE_FLAT_V1: the decline of a PLANAR_EXACT width at the reference chord while the run orders the drag certificate under a law the
/// tick does not port (`CFTUV_INTERVAL_VERIFY` on: the reference checks a hit against the full path): declined before any work of the
/// materialization.
pub const NOT_PORTED_CERTIFICATE: &str = "NOT_PORTED:CERTIFICATE";
/// `parametric.ENVIRONMENT_SWITCH`: the process environment switch of the drag certificate.
pub const CERTIFICATE_SWITCH: &str = "CFTUV_PARAMETRIC";
/// `step.ENVIRONMENT_SWITCH`, `memo.ENVIRONMENT_SWITCH`, `parametric.MEMO_SWITCH` (read as [`certificate_ordered_by`] reads its switch) and
/// `step.ENVIRONMENT_VERIFY` (read as [`verify_ordered_by`]).
pub const STEP_SWITCH: &str = "CFTUV_INTERVAL_STEP";
pub const MEMO_SWITCH: &str = "CFTUV_MATERIALIZE_MEMO";
pub const SLOPE_MEMO_SWITCH: &str = "CFTUV_PARAMETRIC_MEMO";
pub const VERIFY_SWITCH: &str = "CFTUV_INTERVAL_VERIFY";
/// The values of the switch `parametric_enabled()` reads as OFF (after `strip().lower()`).
pub const CERTIFICATE_OFF: [&str; 4] = ["0", "off", "false", "no"];
/// The values `step.verify_enabled()` reads as ON (after `strip().lower()`; unset is `"0"`).
pub const VERIFY_ON: [&str; 4] = ["1", "on", "true", "yes"];

/// TICK_CERTIFICATE_FLAT_V1: how the run orders the drag certificate, read by the edge from the process's switches (`cftuv-python`,
/// `tick_domain::certificate_order`): `ordered` is `parametric_enabled()`, `stepped` is `memo_enabled() and step_enabled()` (else the reference's
/// `_full`: no certificate), `slope_memo` is `parametric_memo_enabled()` (the label `OFF` when not), `verify` is `verify_enabled()`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CertificateOrder {
    pub ordered: bool,
    pub stepped: bool,
    pub slope_memo: bool,
    pub verify: bool,
}

impl CertificateOrder {
    /// The product's environment: every switch unset.
    pub const DEFAULT: CertificateOrder = CertificateOrder { ordered: true, stepped: true, slope_memo: true, verify: false };
    /// `CFTUV_PARAMETRIC=0`: no certificate.
    pub const OFF: CertificateOrder = CertificateOrder { ordered: false, stepped: true, slope_memo: true, verify: false };

    /// The answer of a width carries a certificate (`_step_domain` with `ordered` and the step memo on).
    pub fn certifies(&self) -> bool {
        self.ordered && self.stepped
    }
}

/// `step.verify_enabled()` of a value of [`VERIFY_SWITCH`] (`None`: unset, Python's default `"0"`).
pub fn verify_ordered_by(value: Option<&str>) -> bool {
    let Some(value) = value else { return false };
    let lowered = value.trim_matches(|c: char| c.is_whitespace() || ('\u{1c}'..='\u{1f}').contains(&c)).to_lowercase();
    VERIFY_ON.contains(&lowered.as_str())
}

/// TICK_CERTIFICATE_ORDER_V1: `parametric_enabled()` of a value of the switch [`CERTIFICATE_SWITCH`] (`None`: unset, Python's default `"1"`):
/// the certificate is ordered unless the value, stripped and lowered, is one of [`CERTIFICATE_OFF`]. The tick is pure: the edge that builds the
/// policy reads the process environment (`cftuv-python`, `tick_domain::certificate_ordered`; a value that is not Unicode is ordered, as in Python).
pub fn certificate_ordered_by(value: Option<&str>) -> bool {
    let Some(value) = value else { return true };
    // `str.strip()` strips what `str.isspace()` calls space: Unicode White_Space and the four separators U+001C..U+001F
    let lowered = value.trim_matches(|c: char| c.is_whitespace() || ('\u{1c}'..='\u{1f}').contains(&c)).to_lowercase();
    !CERTIFICATE_OFF.contains(&lowered.as_str())
}
/// MATERIALIZE_SUB_SLICES_V1: an admitted domain lifted onto its source triangles whose lift the wire does not carry (no surface row, or the
/// writer's named reason it has none).
pub const NOT_PORTED_SURFACE_LIFT: &str = "NOT_PORTED:SURFACE_LIFT";
/// OPPOSITION_FACTS_ON_WIRE_V1: the opposition judge at the request's offset over numbers the reference would not reach as the wire carries them
/// (an offset beyond binary64, a value that is not finite; the wire's reader refuses the latter already).
pub const NOT_PORTED_SURFACE_LIFT_OFFSET: &str = "NOT_PORTED:SURFACE_LIFT_OFFSET";
/// TICK_CERTIFICATE_SURFACE_V1: the prefix of the declines of the drag certificate of a domain lifted onto its source triangles
/// (`certificate_surface`, `<prefix>:<why>: <detail>`): an input or an outcome of its side cuts the port does not carry.
pub const NOT_PORTED_CERTIFICATE_SURFACE: &str = "NOT_PORTED:CERTIFICATE_SURFACE";
/// `offset_normal.OPPOSES`: the refusal of a lift whose offset normal opposes a source triangle deeper than the tolerance at the judged offset.
pub const SURFACE_OFFSET_NORMAL_OPPOSES_TRIANGLE: &str = "SURFACE_OFFSET_NORMAL_OPPOSES_TRIANGLE";
/// The `PlanarityKind` the tick materializes first.
pub const PLANAR_EXACT: &str = "PLANAR_EXACT";
/// `DEFAULT_DECAL_OFFSET` (metres): its chord budget is the reference's `CLIP_DIAGONAL_CHORD_BUDGET`.
pub const DEFAULT_DECAL_OFFSET: (u32, u32) = (1, 50);
/// `MaterializationOutcome` values the tick answers today (`admit_domain`): a coverage that is not EXACT (its outcome in the detail, as
/// `coverage:<outcome>`), and an offset outside the law.
pub const COVERAGE_IS_NOT_EXACT: &str = "COVERAGE_IS_NOT_EXACT";
pub const DECAL_OFFSET_OUT_OF_RANGE: &str = "DECAL_OFFSET_OUT_OF_RANGE";
/// The decline of a wire without the MATERIALIZE section (written before PREPARED_DOMAIN_WIRE_MATERIALIZE_V1).
pub const WIRE_SCHEMA: &str = "PREPARED_WIRE_SCHEMA";
/// The priced memo key of the chain station table (`memo.priced(("stations",), ...)`).
pub const STATIONS_PRICED: &str = "stations";
/// The decline of a width whose budget cannot pay the recorded price of the station table (STATIONS_PRICE_UNPAID_DECLINED_V1): the reference
/// recomputes the table then (`memo.priced`), the tick does not yet. It depends on the width (the coverage spends first): `AT_WIDTH:`.
pub const STATIONS_PRICE_UNPAID: &str = "STATIONS_PRICE_UNPAID";
/// `MAX_DECAL_OFFSET` (`contracts/metric.py`): a lawful offset is in `(0, 1/2]` metres.
pub const MAX_DECAL_OFFSET: (u32, u32) = (1, 2);
/// `FaceOutcome` values (`wavefront/faces.py`): the partition outcome the coverage reads (`Partition::is_exact`).
pub const FACE_OUTCOMES: [&str; 10] = [
    "EXACT",
    "SKELETON_IS_NOT_EXACT",
    "MULTIWAY_NODE_INCIDENCE_UNAVAILABLE",
    "TWO_EDGES_SHARE_ONE_SPAN",
    "FACE_HAS_NO_SKELETON_NODE",
    "FACE_CHAIN_DOES_NOT_CLOSE",
    "FACE_CHAIN_AMBIGUOUS",
    "FACE_CONTOUR_IS_NOT_SIMPLE",
    "FACE_AREA_DOES_NOT_REPRODUCE_POLYGON",
    "FACE_IS_NOT_POSITIVE",
];
/// The frame class `admit_domain` admits (`isinstance(frame, RationalAffinePlanarMetricV2)`; the class has no subclass).
pub const PLANAR_METRIC: &str = "RationalAffinePlanarMetricV2";
/// `AffineChartOrientationV1` values (`contracts/metric.py`): the chirality the assembly reads.
pub const CHART_ORIENTATIONS: [&str; 2] = ["COORDINATE_CCW_MATCHES_OWNER_PATCH", "COORDINATE_CW_MATCHES_OWNER_PATCH"];
/// `ExactWorkBudgetModeV1` names (`exact_sqrt_sum.py`).
pub const BUDGET_MODES: [&str; 2] = ["BOUNDED", "UNLIMITED_REFERENCE"];
/// The stage orders a preparation records: `(master, skeleton, embedding, density)`.
pub const ORDERS: usize = 4;

/// The laws of one tick that are not on the wire: they come with the run (`produce_domain`'s arguments).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct TickPolicy {
    pub uv_policy_id: String,
    pub topology_law: String,
    /// `NearPlanarLiftLawV1` of the run (the host's `HOST_NEAR_PLANAR_LIFT_POLICY`): the tick ports [`PRODUCT_LIFT_LAW`] only.
    pub lift_law: String,
    /// CHORD_BUDGET_FROM_OFFSET_V1: the decal offset as decimal text, empty for the reference offset.
    pub decal_offset: String,
    /// TICK_CERTIFICATE_ORDER_V1, TICK_CERTIFICATE_FLAT_V1: how the run orders the drag certificate (the edge reads the switches where it builds
    /// the policy).
    pub certificate: CertificateOrder,
    /// COMMIT validates and audits every materialized batch. Drag samples those checks.
    pub full_checks: bool,
}

/// The decline of a run whose near-planar lift law the tick does not port (`LIFT_LAW:<law>`).
pub const LIFT_LAW: &str = "LIFT_LAW";
/// TICK_TOPOLOGY_LAW_DECLINED_V1: the decline of a run whose decal topology law the tick does not port (`TOPOLOGY_LAW:<law>`).
pub const TOPOLOGY_LAW: &str = "TOPOLOGY_LAW";
/// The decal topology law the tick ports (`DecalTopologyLawV1.SILHOUETTE_TOPOLOGY_V1`, the product's `HOST_DECAL_TOPOLOGY_POLICY`): the
/// materialization runs the silhouette pass and its fused tail (`planar`, `shaped`); the reference runs another law's own assembly.
pub const SILHOUETTE_TOPOLOGY: &str = "SILHOUETTE_TOPOLOGY_V1";

impl TickPolicy {
    /// The policy the tick does not port, by name (the same for every width, so the domain stays on the reference for the whole drag): the
    /// UV policy, then the lift law, then the topology law (TICK_TOPOLOGY_LAW_DECLINED_V1).
    pub fn unsupported(&self) -> Option<Decline> {
        if self.uv_policy_id != UV_DIRECT_STRIP {
            return Some(Decline::Unsupported(self.uv_policy_id.clone()));
        }
        if self.lift_law != PRODUCT_LIFT_LAW {
            return Some(Decline::Unsupported(format!("{LIFT_LAW}:{:.60}", self.lift_law)));
        }
        if self.topology_law != SILHOUETTE_TOPOLOGY {
            return Some(Decline::Unsupported(format!("{TOPOLOGY_LAW}:{:.60}", self.topology_law)));
        }
        None
    }
}

/// A typed PREPARE hands its program to every reader, including independent COMMIT memos.
pub enum Program {
    Encoded(CoverageProgram),
    Resident(Arc<ReplayedProgram>),
}

impl std::fmt::Debug for Program {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Encoded(program) => program.fmt(f),
            Self::Resident(_) => f.write_str("Resident"),
        }
    }
}

/// The immutable preparation after checking the fields the tick consumes.
#[derive(Debug)]
pub struct PreparedDomain {
    wire: PreparedDomainV1<Program>,
}

fn input(text: impl Into<String>) -> Decline {
    Decline::Input(text.into())
}

impl PreparedDomain {
    /// Decodes and checks the wire: a wire `decode` refuses is `INPUT:PREPARED_WIRE_*`, a consumed field that is not what the tick reads is
    /// `INPUT:<field>`.
    pub fn from_wire(bytes: &[u8]) -> Result<PreparedDomain, Decline> {
        let wire = decode(bytes).map_err(|refusal| input(refusal.to_string()))?;
        PreparedDomain::checked(wire)
    }

    /// Checks a decoded wire (the consumed fields only; `decode` has checked the structure).
    pub fn checked(wire: PreparedDomainV1) -> Result<PreparedDomain, Decline> {
        Self::validate(wire.map_program(Program::Encoded))
    }

    /// Accept a domain directly from the compiler. No wire sections are constructed or replayed.
    pub(crate) fn resident(domain: PreparedDomainV1<ReplayedProgram>) -> Result<PreparedDomain, Decline> {
        if let Some(facts) = &domain.materialize {
            facts.validate().map_err(input)?;
        }
        Self::validate(domain.map_program(|program| Program::Resident(Arc::new(program))))
    }

    fn validate(wire: PreparedDomainV1<Program>) -> Result<PreparedDomain, Decline> {
        if wire.materialize.is_none() {
            return Err(input(format!("{WIRE_SCHEMA}: the wire carries no MATERIALIZE section (an older writer)")));
        }
        let identity = &wire.identity;
        if identity.orders.len() != ORDERS {
            return Err(input(format!("ORDERS: {} stage orders, not {ORDERS}", identity.orders.len())));
        }
        if let Some(budget) = &identity.budget {
            let fresh = budget_of(budget)?;
            if let Some(cap) = fresh.cap {
                if fresh.spent() > cap {
                    return Err(input(format!("BUDGET_SPENT: the PREPARE budget spent {} of the cap {cap}", fresh.spent())));
                }
            }
        }
        if !CHART_ORIENTATIONS.contains(&wire.frame.chart_orientation.as_str()) {
            return Err(input(format!("CHART_ORIENTATION: {:.60}", wire.frame.chart_orientation)));
        }
        if let Some(scale) = &wire.frame.lattice_scale {
            if scale.signum() <= 0 {
                return Err(input(format!("LATTICE_SCALE: {}/{} is not positive", scale.numerator(), scale.denominator())));
            }
        }
        // the coverage finds uses and chains by binary search: the wire writes them sorted by id, strictly (ids are unique)
        if !wire.snapshot.uses.windows(2).all(|pair| pair[0].use_id < pair[1].use_id) {
            return Err(input("SNAPSHOT_USES_ORDER: the chain uses are not sorted by id"));
        }
        if !wire.snapshot.chains.windows(2).all(|pair| pair[0].chain_id < pair[1].chain_id) {
            return Err(input("SNAPSHOT_CHAINS_ORDER: the physical chains are not sorted by id"));
        }
        // the chord law finds a repeated vertex or face id by adjacency (`chord.rs`), so both are sorted by id (a repeated id stays: the law
        // names it); the neighbour faces of the station law are checked the same way when the wire is decoded
        if !wire.snapshot.vertices.windows(2).all(|pair| pair[0].0 <= pair[1].0) {
            return Err(input("SNAPSHOT_VERTICES_ORDER: the source vertices are not sorted by id"));
        }
        if !wire.snapshot.faces.windows(2).all(|pair| pair[0].0.face_id <= pair[1].0.face_id) {
            return Err(input("SNAPSHOT_FACES_ORDER: the source faces are not sorted by id"));
        }
        for region in &wire.regions {
            let Some(partition) = &region.partition else { continue };
            if !FACE_OUTCOMES.contains(&partition.outcome.as_str()) {
                return Err(input(format!("FACE_OUTCOME: {:.60} in {:.80}", partition.outcome, region.region_id)));
            }
            if let Some(owners) = &region.face_spec_ids {
                if owners.len() != partition.faces.len() {
                    return Err(input(format!(
                        "FACE_SPEC_IDS: {} owners for {} faces in {:.80}",
                        owners.len(),
                        partition.faces.len(),
                        region.region_id
                    )));
                }
            }
        }
        check_repeated_facts(&wire)?;
        Ok(PreparedDomain { wire })
    }

    pub fn wire(&self) -> &PreparedDomainV1<Program> {
        &self.wire
    }

    /// The MATERIALIZE section (`checked` has proven it is there).
    pub fn materialize(&self) -> Result<&MaterializeFacts, Decline> {
        self.wire.materialize.as_ref().ok_or_else(|| Decline::Internal("a checked wire without its MATERIALIZE section".to_owned()))
    }

    /// RUST_DOMAIN_WORK_BUDGET_V1: the budget a tick starts from, a fresh copy of the wire's PREPARE budget (mode, cap, the six articles);
    /// `None` when the preparation ran without one (the reference's coverage then has none either).
    pub fn fresh_budget(&self) -> Option<WorkBudget> {
        let budget = self.wire.identity.budget.as_ref()?;
        // `checked` has proven the mode and the cap
        budget_of(budget).ok()
    }
}

/// PREPARED_WIRE_REFUSAL_V1: what the tick opens a wire as - the prepared domain it answers width by width, or a preparation PREPARE refused,
/// whose answer is one refusal at every width ([`refused_answer`]).
#[derive(Debug)]
pub enum OpenedWire {
    Prepared(PreparedDomain),
    Refused(PreparationRefusalV1),
}

impl OpenedWire {
    /// Decodes either kind of wire; a prepared domain is checked as [`PreparedDomain::checked`] checks it. A wire `decode_wire` refuses is
    /// `INPUT:PREPARED_WIRE_*`.
    pub fn from_wire(bytes: &[u8]) -> Result<OpenedWire, Decline> {
        match decode_wire(bytes).map_err(|refusal| input(refusal.to_string()))? {
            Wire::Prepared(wire) => PreparedDomain::checked(*wire).map(OpenedWire::Prepared),
            Wire::Refused(refused) => Ok(OpenedWire::Refused(refused)),
        }
    }
}

/// Cold build and COMMIT use the same audit and a fresh certificate history.
pub fn full_audit(opened: &OpenedWire, alpha_text: &str, policy: &TickPolicy) -> Result<DomainTickBuffers, Decline> {
    let mut full = policy.clone();
    full.full_checks = true;
    tick_opened(opened, &mut DomainMemo::new(), alpha_text, &full)
}

/// One tick of an opened wire: [`tick_domain`] of a prepared domain; the refusal of a preparation PREPARE refused, after the run's laws the
/// tick does not port (declined by name, as for every domain).
pub fn tick_opened(opened: &OpenedWire, memo: &mut DomainMemo, alpha_text: &str, policy: &TickPolicy) -> Result<DomainTickBuffers, Decline> {
    let refused = match opened {
        OpenedWire::Prepared(prepared) => return tick_domain(prepared, memo, alpha_text, policy),
        OpenedWire::Refused(refused) => refused,
    };
    memo.ticks += 1;
    if let Some(decline) = policy.unsupported() {
        return Err(decline);
    }
    memo.answered += 1;
    Ok(refused_answer(refused))
}

/// `produce_domain` of a preparation PREPARE refused: `admit_domain(prepared, None, None)` refuses it before any work and before the width is
/// read - `COVERAGE_IS_NOT_EXACT` with `preparation:<outcome>`, then `: <detail>` when the preparation has one. The width and the offset of
/// the run do not enter it.
pub fn refused_answer(refused: &PreparationRefusalV1) -> DomainTickBuffers {
    let inner = if refused.detail.is_empty() { String::new() } else { format!(": {}", refused.detail) };
    refusal(COVERAGE_IS_NOT_EXACT, format!("preparation:{}{inner}", refused.outcome))
}

/// What the MATERIALIZE section repeats of the other sections is the same there (the section's own reader checks the section alone): the
/// admission's planar metric is the frame's class, the station table's scale and gram are the frame's, and every region, chain and use the
/// table names is one of the wire. `checked` has proven the uses and chains sorted by id.
fn check_repeated_facts(wire: &PreparedDomainV1<Program>) -> Result<(), Decline> {
    let Some(facts) = &wire.materialize else { return Ok(()) };
    let frame = &wire.frame;
    if facts.admission.planar_metric != (frame.kind == PLANAR_METRIC) {
        return Err(input(format!("ADMISSION_PLANAR_METRIC: {} for a frame of the class {:.60}", facts.admission.planar_metric, frame.kind)));
    }
    let table = &facts.stations.table;
    // `chain_station_table`: the lattice's scale, one without a lattice
    let scale = frame.lattice_scale.clone().unwrap_or_else(Rat::one);
    if Rat::from_i64(table.scale) != scale {
        return Err(input(format!(
            "STATIONS_SCALE: the table's scale {} is not the frame's {}/{}",
            table.scale,
            scale.numerator(),
            scale.denominator()
        )));
    }
    let [g00, g01, _, g11] = &frame.gram;
    if table.gram[0] != *g00 || table.gram[1] != *g01 || table.gram[2] != *g11 {
        return Err(input("STATIONS_GRAM: the table's gram is not the frame's"));
    }
    let regions: std::collections::HashSet<&str> = wire.regions.iter().map(|region| region.region_id.as_str()).collect();
    let spans = facts.stations.spans.iter().map(|(region, _)| region);
    if let Some(region) = table.region_ids().chain(spans).find(|region| !regions.contains(&***region)) {
        return Err(input(format!("STATIONS_REGION: the table names the region {region:.80}, which the wire does not hold")));
    }
    let chains = &wire.snapshot.chains;
    if let Some(chain) = table.chain_ids().find(|id| chains.binary_search_by(|chain| chain.chain_id.as_str().cmp(id)).is_err()) {
        return Err(input(format!("STATIONS_CHAIN: the table names the chain {chain:.80}, which the snapshot does not hold")));
    }
    let uses = &wire.snapshot.uses;
    if let Some(found) = table.use_ids().find(|id| uses.binary_search_by(|item| item.use_id.as_str().cmp(id)).is_err()) {
        return Err(input(format!("STATIONS_USE: the table names the chain use {found:.80}, which the snapshot does not hold")));
    }
    Ok(())
}

fn budget_of(budget: &cftuv_prepared::WorkBudget) -> Result<WorkBudget, Decline> {
    let mode = match budget.mode.as_str() {
        "BOUNDED" => BudgetMode::Bounded,
        "UNLIMITED_REFERENCE" => BudgetMode::UnlimitedReference,
        other => return Err(input(format!("BUDGET_MODE: {other:.60}"))),
    };
    let mut fresh = WorkBudget::new(mode, budget.cap, "MATERIALIZE", &budget.domain_id, &budget.superlevel)
        .map_err(|why| input(format!("BUDGET: {why:?}")))?;
    fresh.set_articles(budget.spent);
    Ok(fresh)
}

/// RUST_DOMAIN_WORK_BUDGET_V1, the per-tick paid set: a priced value read as a memo hit (off the wire) pays the price recorded at its miss on
/// cold memory, once per tick, together with its nested priced values not yet paid in this tick. A price that does not fit pays nothing:
/// the reference then recomputes the value on the budget (the miss path of `memo.priced`), which the tick does not port yet
/// ([`STATIONS_PRICE_UNPAID`]). Fresh for every tick, so what a tick pays does not depend on the ticks before it.
#[derive(Debug, Default)]
pub struct Paid {
    ids: Vec<String>,
}

impl Paid {
    /// Pays the recorded `price` of the value `id` on `budget`, unless this tick has paid it: `Ok(false)` when it does not fit (nothing is
    /// paid then). Nested priced values are not ported yet: a price that names some is declined by name.
    pub fn charge(&mut self, budget: &mut WorkBudget, id: &str, price: [u64; 6], nested: &[String]) -> Result<bool, Decline> {
        if self.ids.iter().any(|paid| paid == id) {
            return Ok(true);
        }
        if !nested.is_empty() {
            return Err(Decline::Unsupported(format!("PRICED_NESTED: the price of {id} includes {} nested priced values", nested.len())));
        }
        if !budget.replay(price) {
            return Ok(false);
        }
        self.ids.push(id.to_owned());
        Ok(true)
    }

    /// The ids this tick has paid, in order.
    pub fn ids(&self) -> &[String] {
        &self.ids
    }
}

/// What the ticks of one domain keep between widths. One per domain (THREAD-1 owns one per domain, so it needs no lock).
#[derive(Default)]
pub struct DomainMemo {
    program: Option<Result<Arc<ReplayedProgram>, ProgramRefusal>>,
    coverage: CoverageMemo,
    replays: u32,
    ticks: u64,
    /// Widths the tick answered: a domain decline after one of them is the transition at a width (`Decline::AtWidth`).
    answered: u64,
    /// The alpha event table of the domain (`interval.event_table`, a value of the preparation), computed on the first answer that reads it.
    events: Option<crate::interval::Events>,
    /// The step memos of the drag certificate (`step._step_domain`, TICK_CERTIFICATE_FLAT_V1), one per `(lift law, topology law)` as the
    /// reference keys them (`("step", near_planar_lift_law, decal_topology_law)`).
    step: Vec<(String, String, StepMemo)>,
    /// TICK_CHORD_OFFSET_V1: the chain station plans under the last request chord that is not the reference's (`_station_plans`: the
    /// reference keeps them in ONE replaceable slot of its memo, `slots["station_plans"]`, outside the entries), a decline kept as well.
    plans: Option<(Rat, Result<Arc<ChordPlans>, Decline>)>,
    /// MEMO_ENTRY_LIMIT_MIRRORED_V1: the entries of the reference's `MaterializeMemoV1.entries` these values stand for, oldest first.
    entries: Vec<MemoEntry>,
}

/// `memo.MEMO_ENTRY_LIMIT`: the reference's memo of a preparation keeps at most this many entries and evicts the oldest first (`_store`).
pub const MEMO_ENTRY_LIMIT: usize = 12;

/// An entry of the reference's memo (`MaterializeMemoV1.entries`) that a tick of a planar domain writes: the station table (`("stations",)`,
/// `memo.priced`), the alpha event table (`("alpha_events", lift, scale, triangles)`, `memo.remembered`) and the step entries of a pair of laws
/// (`("step", lift, topology)` and its `"attempts"`, `memo.put`), and the lift of a domain lifted onto its source triangles at the reference
/// offset (`("surface_lift", scale)`, `memo.remembered`, TICK_SURFACE_ANSWER_V1). The replaceable slots (`memo.slots`: the plans and the lift of
/// a request chord) are not entries and are not counted.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum MemoEntry {
    Stations,
    Events,
    SurfaceLift,
    Step(String, String, StepPut),
}

impl DomainMemo {
    pub fn new() -> DomainMemo {
        DomainMemo::default()
    }

    /// The coverage program, replayed on the first call only (a refusal is kept too: the next tick does not replay again).
    pub fn program(&mut self, prepared: &PreparedDomain) -> Result<&ReplayedProgram, Decline> {
        if self.program.is_none() {
            self.program = Some(match &prepared.wire.program {
                Program::Resident(program) => Ok(Arc::clone(program)),
                Program::Encoded(facts) => {
                    self.replays += 1;
                    facts.replay().map(Arc::new)
                }
            });
        }
        match self.program.as_ref() {
            Some(Ok(program)) => Ok(program),
            Some(Err(refusal)) => Err(input(refusal.to_string())),
            None => Err(Decline::Internal("the program memo is empty after its replay".to_owned())),
        }
    }

    /// The coverage of the domain at `alpha` (metres) on a fresh budget of the tick ([`PreparedDomain::fresh_budget`]).
    pub fn coverage_at(&mut self, prepared: &PreparedDomain, alpha: &Rat) -> Result<DomainCoverage, Decline> {
        self.program(prepared)?;
        let Some(Ok(program)) = self.program.as_ref() else {
            return Err(Decline::Internal("the program memo is empty after its replay".to_owned()));
        };
        domain_coverage(prepared, program, &mut self.coverage, alpha, prepared.fresh_budget())
    }

    /// [`DomainMemo::coverage_at`] of a recording width: the same coverage and the template of every region (`coverage::recorded_coverage`).
    pub fn recorded_coverage_at(&mut self, prepared: &PreparedDomain, alpha: &Rat) -> Result<(DomainCoverage, Vec<Option<Recorded>>), Decline> {
        self.program(prepared)?;
        let Some(Ok(program)) = self.program.as_ref() else {
            return Err(Decline::Internal("the program memo is empty after its replay".to_owned()));
        };
        recorded_coverage(prepared, program, &mut self.coverage, alpha, prepared.fresh_budget())
    }

    /// `_store`: an entry already kept stays where it is; else the oldest entries go while the memo is full (an evicted step entry is forgotten
    /// by its step memo: the reference's `memo.fetch` no longer finds it), and the entry is the newest.
    pub(crate) fn store_entry(&mut self, entry: MemoEntry) {
        if self.entries.contains(&entry) {
            return;
        }
        while self.entries.len() >= MEMO_ENTRY_LIMIT {
            if let MemoEntry::Step(lift, topology, put) = self.entries.remove(0) {
                if let Some((_, _, step)) = self.step.iter_mut().find(|(kept_lift, kept_topology, _)| *kept_lift == lift && *kept_topology == topology) {
                    step.forget(put);
                }
            }
        }
        self.entries.push(entry);
    }

    /// `memo.put`: the entry is replaced, so it is the newest whether or not it was kept.
    pub(crate) fn put_entry(&mut self, entry: MemoEntry) {
        self.entries.retain(|kept| *kept != entry);
        self.store_entry(entry);
    }

    /// The entries the reference's memo would keep, oldest first.
    pub fn entries(&self) -> &[MemoEntry] {
        &self.entries
    }

    /// The step memo of a policy's laws (made on its first width).
    pub(crate) fn step_of(&mut self, policy: &TickPolicy) -> &mut StepMemo {
        let at = match self.step.iter().position(|(lift, topology, _)| *lift == policy.lift_law && *topology == policy.topology_law) {
            Some(at) => at,
            None => {
                self.step.push((policy.lift_law.clone(), policy.topology_law.clone(), StepMemo::default()));
                self.step.len() - 1
            }
        };
        &mut self.step[at].2
    }

    /// The chain station plans of the domain under a request chord (`chord::station_plans_at`): the slot's when it holds this chord, else
    /// computed and put in the slot (another chord's are replaced).
    pub fn plans_at(&mut self, prepared: &PreparedDomain, law: &StationLaw, chord: &Rat) -> Result<Arc<ChordPlans>, Decline> {
        if let Some((kept, found)) = self.plans.as_ref() {
            if kept == chord {
                return found.clone();
            }
        }
        let found = crate::chord::station_plans_at(&prepared.wire, law, chord).map(Arc::new);
        self.plans = Some((chord.clone(), found.clone()));
        found
    }

    /// The request chord whose plans the slot holds.
    pub fn chord_kept(&self) -> Option<&Rat> {
        self.plans.as_ref().map(|(chord, _)| chord)
    }

    /// The step memos' certificates and attempts, summed.
    pub fn step_sizes(&self) -> (usize, u32) {
        self.step.iter().fold((0, 0), |(kept, tried), (_, _, step)| (kept + step.sizes().0, tried + step.sizes().1))
    }

    /// The alpha event table of the domain, computed on the first call.
    fn events(&mut self, prepared: &PreparedDomain) -> Result<&crate::interval::Events, Decline> {
        if self.events.is_none() {
            let scale = prepared.wire.frame.lattice_scale.as_ref().map_or_else(|| cftuv_core::num::IBig::from(1u8), |scale| scale.numerator().clone());
            // a domain clipped onto its source triangles (`alpha_interval(prepared, alpha, plane.triangles, ...)`): the charts of the wire's lift
            let charts: Option<Vec<cftuv_core::event_table::Chart>> = match prepared.materialize()?.surface.as_ref() {
                Some(cftuv_prepared::SurfaceLift::Lift(lift)) => Some(lift.triangles.iter().map(|triangle| triangle.chart.to_vec()).collect()),
                _ => None,
            };
            self.events = Some(crate::interval::event_table(prepared, &mut self.coverage, &scale, charts.as_deref()));
        }
        // `memo.remembered`: a hit leaves the entry where it is, a miss (the first read, or one after an eviction) stores it as the newest
        self.store_entry(MemoEntry::Events);
        self.events.as_ref().ok_or_else(|| Decline::Internal("the event table memo is empty after its computation".to_owned()))
    }

    /// `alpha_interval(prepared, alpha)` of a domain without a cut, on the event table computed once per domain.
    pub fn interval_at(&mut self, prepared: &PreparedDomain, alpha: &Rat) -> Result<crate::buffers::AlphaInterval, Decline> {
        crate::interval::alpha_interval(self.events(prepared)?, alpha)
    }

    /// `coverage_interval(prepared, alpha)` (the step memo's bounds) on the same table.
    pub fn bounds_at(&mut self, prepared: &PreparedDomain, alpha: &Rat) -> Result<crate::buffers::AlphaInterval, Decline> {
        crate::interval::coverage_bounds(self.events(prepared)?, alpha)
    }

    /// How many times the program was replayed (one per domain).
    pub fn replays(&self) -> u32 {
        self.replays
    }

    /// Ticks asked of this memo.
    pub fn ticks(&self) -> u64 {
        self.ticks
    }

    /// Widths the tick answered.
    pub fn answered(&self) -> u64 {
        self.answered
    }
}

/// The width of a tick: the decimal text of the run (`requested_alpha_fraction`), exact; positive. A width the tick does not read is a decline
/// of the RUN (`Decline::Run`): that call only, the domain stays the tick's.
pub fn alpha_of(text: &str) -> Result<Rat, Decline> {
    let parsed = decimal(text).ok_or_else(|| Decline::Run(format!("ALPHA: {text:.40} is not a decimal number")))?;
    if parsed.signum() <= 0 {
        return Err(Decline::Run(format!("ALPHA: {text:.40} is not positive")));
    }
    Ok(parsed)
}

/// The decal offset of the run (CHORD_BUDGET_FROM_OFFSET_V1) as `Fraction(text)` reads the host's text: `p/q` (`decal_offset_text`, the
/// host's form) or a decimal; `None` for the reference offset (empty text). A text the tick does not read is a decline of the RUN.
pub fn offset_of(text: &str) -> Result<Option<Rat>, Decline> {
    if text.is_empty() {
        return Ok(None);
    }
    let unread = || Decline::Run(format!("DECAL_OFFSET: {text:.40} is not a rational number"));
    let trimmed = text.trim();
    let Some((numerator, denominator)) = trimmed.split_once('/') else {
        return decimal(trimmed).map(Some).ok_or_else(unread);
    };
    // `Fraction`'s form: whitespace around the whole text only, a signed numerator, an unsigned denominator
    let integer = |part: &str, signed: bool| -> Option<cftuv_core::num::IBig> {
        let (negative, digits) = match part.as_bytes().first() {
            Some(b'-') if signed => (true, &part[1..]),
            Some(b'+') if signed => (false, &part[1..]),
            _ => (false, part),
        };
        if digits.is_empty() || digits.len() > 128 || !digits.bytes().all(|b| b.is_ascii_digit()) {
            return None;
        }
        let magnitude = cftuv_core::num::UBig::from_str_radix(digits, 10).ok()?;
        Some(cftuv_core::num::from_sign_magnitude(negative, magnitude))
    };
    let (Some(numerator), Some(denominator)) = (integer(numerator, true), integer(denominator, false)) else {
        return Err(unread());
    };
    Rat::new(numerator, denominator).map(Some).map_err(|_| unread())
}

/// `decal_offset_is_lawful`: `0 < offset <= 1/2` metres.
fn offset_is_lawful(offset: &Rat) -> bool {
    let (numerator, denominator) = MAX_DECAL_OFFSET;
    offset.signum() > 0 && *offset <= Rat::reduced(numerator.into(), denominator.into())
}

/// `[+-]digits[.digits][(e|E)[+-]digits]` (or `.digits`) as an exact fraction: `0.1` is 1/10, not the binary64 ratio.
fn decimal(text: &str) -> Option<Rat> {
    use cftuv_core::num::{self, UBig};
    if text.is_empty() || text.len() > 128 || !text.is_ascii() {
        return None;
    }
    let (negative, body) = match text.as_bytes()[0] {
        b'-' => (true, &text[1..]),
        b'+' => (false, &text[1..]),
        _ => (false, text),
    };
    let (mantissa, exponent) = match body.find(['e', 'E']) {
        Some(at) => (&body[..at], Some(&body[at + 1..])),
        None => (body, None),
    };
    let exponent: i32 = match exponent {
        Some(raw) => {
            let digits = raw.strip_prefix(['+', '-']).unwrap_or(raw);
            if digits.is_empty() || digits.len() > 4 || !digits.bytes().all(|b| b.is_ascii_digit()) {
                return None;
            }
            let value: i32 = digits.parse().ok()?;
            if raw.starts_with('-') { -value } else { value }
        }
        None => 0,
    };
    let (whole, fraction) = match mantissa.split_once('.') {
        Some((whole, fraction)) => (whole, fraction),
        None => (mantissa, ""),
    };
    if (whole.is_empty() && fraction.is_empty()) || !whole.bytes().chain(fraction.bytes()).all(|b| b.is_ascii_digit()) {
        return None;
    }
    let digits = format!("{whole}{fraction}");
    let scale = exponent - i32::try_from(fraction.len()).ok()?;
    if scale.unsigned_abs() > 1024 {
        return None;
    }
    let magnitude = UBig::from_str_radix(&digits, 10).ok()?;
    let ten = |power: u32| (0..power).fold(UBig::ONE, |value, _| value * UBig::from(10u8));
    let (numerator, denominator) =
        if scale >= 0 { (magnitude * ten(scale.unsigned_abs()), UBig::ONE) } else { (magnitude, ten(scale.unsigned_abs())) };
    Some(Rat::reduced(num::from_sign_magnitude(negative, numerator), denominator))
}

/// One domain's tick at one width: the answer of the lean product path as TICK_BUFFERS_V1, or the decline that hands the whole domain to the
/// Python reference.
pub fn tick_domain(
    prepared: &PreparedDomain,
    memo: &mut DomainMemo,
    alpha_text: &str,
    policy: &TickPolicy,
) -> Result<DomainTickBuffers, Decline> {
    memo.ticks += 1;
    if let Some(decline) = policy.unsupported() {
        return Err(decline);
    }
    let answer = answer_at(prepared, memo, alpha_text, policy);
    match answer {
        Ok(buffers) => {
            memo.answered += 1;
            Ok(buffers)
        }
        // a domain the tick answered at an earlier width leaves it at this one: the one-way transition, named (TICK_DOMAIN_DECLINED_AT_WIDTH)
        Err(decline) if memo.answered > 0 => Err(decline.at_width()),
        Err(decline) => Err(decline),
    }
}

/// The lean product path of the reference up to the part not ported: coverage, then `admit_domain` in its order (the coverage outcome, the
/// offset, the planar metric and the judges of its certificate), then the chain station table charged on the tick's budget, then the
/// sub-slices (MATERIALIZE_SUB_SLICES_V1) and the certificate's order (TICK_CERTIFICATE_ORDER_V1), then the materialization of a PLANAR_EXACT
/// domain at the reference chord (TICK_PLANAR_ANSWER_V1).
fn answer_at(prepared: &PreparedDomain, memo: &mut DomainMemo, alpha_text: &str, policy: &TickPolicy) -> Result<DomainTickBuffers, Decline> {
    let alpha = alpha_of(alpha_text)?;
    let offset = offset_of(&policy.decal_offset)?;
    // TICK_CERTIFICATE_FLAT_V1: `_step_domain` - a hit reads a certificate's templates, a miss records its own on the same coverage (the trace
    // changes neither the budget nor the answer), and after the attempts are spent the width goes without a certificate (`_full`)
    let order = policy.certificate;
    let plan = if order.certifies() && !order.verify { Some(memo.step_of(policy).plan(&alpha)) } else { None };
    let recording = matches!(plan, Some(StepPlan::Record));
    let (coverage, recorded) = match plan {
        Some(StepPlan::Record) => {
            let (coverage, recorded) = memo.recorded_coverage_at(prepared, &alpha)?;
            (coverage, Some(recorded))
        }
        _ => (memo.coverage_at(prepared, &alpha)?, None),
    };
    if coverage.outcome != crate::coverage::CONVEYOR_EXACT {
        // `admit_domain`: a coverage that is not EXACT (an exhausted budget among them) is the domain's named outcome at this width
        return Ok(refusal(COVERAGE_IS_NOT_EXACT, format!("coverage:{}", coverage.outcome)));
    }
    if let Some(offset) = offset.as_ref().filter(|offset| !offset_is_lawful(offset)) {
        return Ok(refusal(
            DECAL_OFFSET_OUT_OF_RANGE,
            format!("decal_offset {}/{} m outside (0, 1/2] m", offset.numerator(), offset.denominator()),
        ));
    }
    let facts = prepared.materialize()?;
    let admitted = match admit(&prepared.wire.frame.kind, &facts.admission)? {
        Verdict::Refused(outcome, detail) => return Ok(refusal(outcome, detail)),
        Verdict::Admitted(admitted) => admitted,
    };
    let stations = &facts.stations;
    // step._materialize calls materialize_domain without a work_budget. A full
    // COMMIT therefore starts that transaction at zero with exact_work_budget's
    // default cap, even when PREPARE and COVERAGE used a different cap.
    let materialize_budget = if policy.full_checks {
        let mut budget = WorkBudget::bounded(1 << 23);
        budget.domain_id = prepared.wire.identity.patch_domain_id.clone();
        Some(budget)
    } else {
        coverage.budget.clone()
    };
    let mut paid = Paid::default();
    let mut tick_budget = None;
    if let Some(mut budget) = materialize_budget {
        budget.stage = "MATERIALIZE".to_owned();
        if !paid.charge(&mut budget, STATIONS_PRICED, stations.price, &stations.nested)? {
            // STATIONS_PRICE_UNPAID_DECLINED_V1: the reference's `memo.priced` takes a hit whose price does not fit as a miss and recomputes
            // the table on the same budget; the tick does not recompute it yet, so the reference answers this width, named
            let price = stations.price.iter().fold(0u64, |total, article| total.saturating_add(*article));
            let cap = budget.cap.map_or_else(|| "no cap".to_owned(), |cap| cap.to_string());
            return Err(Decline::Unsupported(format!(
                "{STATIONS_PRICE_UNPAID}: {BUDGET_LAW}: the exact work budget of {} ({}) cannot pay the recorded price {price} of the chain station \
                 table ({} of {cap})",
                budget.stage,
                budget.domain_id,
                budget.spent(),
            ))
            .at_width());
        }
        tick_budget = Some(budget);
    }
    // MEMO_ENTRY_LIMIT_MIRRORED_V1: `memo.priced(("stations",), ...)` - a hit stays where it is, a miss (after an eviction) is the newest entry
    memo.store_entry(MemoEntry::Stations);
    // TICK_SURFACE_ANSWER_V1: a domain lifted onto its source triangles has the lift the wire carries (at the reference offset); its drag
    // certificate is the tick's too (TICK_CERTIFICATE_SURFACE_V1, `certificate_surface`)
    let surface = if admitted.planarity == PLANAR_EXACT { None } else { Some(surface_lift(facts, offset.as_ref())?) };
    // TICK_CERTIFICATE_FLAT_V1: the certificate is ported; the verification of a hit against the full path is not (declined before any work)
    if order.certifies() && order.verify {
        return Err(Decline::Unsupported(NOT_PORTED_CERTIFICATE.to_owned()));
    }
    // TICK_CHORD_OFFSET_V1: the request's chord (`chord_budget(offset)`); off the reference chord the plans under it, once per chord, with the
    // inert face pairs of those plans (`_inert_pairs`, read by the clip of a surface domain)
    let held: Arc<ChordPlans>;
    let (chord, inert) = match offset.as_ref().filter(|offset| !is_reference_offset(offset)) {
        None => {
            let (numerator, denominator) = crate::planar::CHORD_BUDGET;
            let budget = Rat::reduced(numerator.into(), denominator.into());
            (crate::planar::Chord { budget, free: &prepared.wire.plan.free_vertices, counters: Vec::new() }, prepared.wire.plan.inert_face_pairs.as_slice())
        }
        Some(offset) => {
            let budget = crate::chord::chord_of(offset);
            held = memo.plans_at(prepared, &facts.station_law, &budget)?;
            (crate::planar::Chord { counters: crate::chord::chord_counters(&budget, held.plans)?, free: &held.free, budget }, held.inert.as_slice())
        }
    };
    let budget = tick_budget.unwrap_or_else(WorkBudget::unlimited);
    let lift = match surface {
        None => None,
        Some(Surface::Refused(outcome, detail)) => {
            // `_lift_of` raises after the exact mesh: no memo entry, no interval, nothing recorded by the step (the width did not materialize)
            crate::surface::refused_answer(&prepared.wire, facts, &coverage, budget)?;
            return Ok(refusal(outcome, detail));
        }
        Some(Surface::Lift(lift, judged, remembered)) => {
            // `memo.remembered(("surface_lift", scale), ...)` at the reference offset; below it the lift is a replaceable slot
            if remembered {
                memo.store_entry(MemoEntry::SurfaceLift);
            }
            Some((lift, judged))
        }
    };
    let templates = match (plan, recorded) {
        (Some(StepPlan::Hit(templates)), _) => Some(templates),
        (Some(StepPlan::Record), Some(recorded)) => Some(recorded_templates(recorded)?),
        (Some(StepPlan::Record), None) => return Err(Decline::Internal("a recording width without its record".to_owned())),
        (Some(StepPlan::Full) | None, _) => None,
    };
    // TICK_PLANAR_ANSWER_V1, TICK_SURFACE_ANSWER_V1: the materialization and the answer, with the certificate the step ordered
    let interval = memo.interval_at(prepared, &alpha)?;
    let run = crate::planar::Run { alpha: &alpha, alpha_text, topology_law: &policy.topology_law, uv_policy_id: &policy.uv_policy_id, full_checks: policy.full_checks, lift_law: &policy.lift_law, decal_offset: &policy.decal_offset };
    let certify = templates.as_ref().map(|templates| crate::planar::Certify { templates: templates.as_slice(), slope_memo: order.slope_memo });
    let answer = match lift {
        None => crate::planar::planar_answer(&prepared.wire, facts, &coverage, budget, interval, &run, &chord, certify.as_ref())?,
        Some((lift, judged)) => {
            let cut = crate::surface::Cut { chord: &chord, inert };
            match crate::surface::surface_answer(&prepared.wire, facts, lift, &judged, &coverage, budget, interval, &run, &cut, certify.as_ref())? {
                crate::surface::Surfaced::Answer(answer) => answer,
                crate::surface::Surfaced::Refused(outcome, detail) => refusal(outcome, detail),
            }
        }
    };
    if let (Some(templates), true) = (templates.as_ref(), recording) {
        // `_recorded`: a materialized width (its batch, an empty one too) keeps its certificate or spends an attempt; a refusal changes nothing
        let materialized = answer.outcome == crate::buffers::MATERIALIZED_OUTCOME || answer.outcome == crate::materialized::PRODUCTION_EMPTY_BATCH;
        let bounds = if materialized { Some(memo.bounds_at(prepared, &alpha)?) } else { None };
        if let Some(put) = memo.step_of(policy).recorded(materialized, bounds.as_ref(), templates)? {
            memo.put_entry(MemoEntry::Step(policy.lift_law.clone(), policy.topology_law.clone(), put));
        }
    }
    Ok(answer)
}

/// The lift of a domain lifted onto its source triangles at the request's offset, as the wire carries it (TICK_SURFACE_ANSWER_V1).
pub(crate) enum Surface<'f> {
    /// The lift, its offset normals' opposition judged at the request's offset, and whether the reference remembers it as a memo entry (at the
    /// reference offset or above it: `("surface_lift", scale)`).
    Lift(&'f SurfaceFacts, Judged, bool),
    /// The lift's refusal (`_lift_of` raises inside `_assemble`): the domain's refused answer.
    Refused(&'f str, String),
}

/// `_lift_of(prepared, admission, scale, budget, offset)` off the wire: the opposition of the offset normals is judged at the smaller of the
/// request's offset and the reference (OPPOSITION_FACTS_ON_WIRE_V1) - a refusal of the judge is the lift's refusal, else the row the wire
/// carries where every bounded opposition is tolerated (the lift, or a refusal after the judge), with the oppositions tolerated at this offset.
/// A refusal before the judge (no opposition facts) is the row's at every offset.
pub(crate) fn surface_lift<'f>(facts: &'f MaterializeFacts, offset: Option<&Rat>) -> Result<Surface<'f>, Decline> {
    let (numerator, denominator) = DEFAULT_DECAL_OFFSET;
    let reference = Rat::reduced(numerator.into(), denominator.into());
    let below = offset.is_some_and(|offset| offset.sub(&reference).signum() < 0);
    let row = match facts.surface.as_ref() {
        None => return Err(Decline::Unsupported(format!("{NOT_PORTED_SURFACE_LIFT}: the wire has no surface row"))),
        Some(SurfaceLift::Unavailable(name)) => return Err(Decline::Unsupported(format!("{NOT_PORTED_SURFACE_LIFT}: {name:.200}"))),
        Some(row) => row,
    };
    let judged = match judged_at(&facts.opposed, offset) {
        Ok(crate::opposition::Verdict::Tolerated(judged)) => judged,
        Ok(crate::opposition::Verdict::Refused(detail)) => return Ok(Surface::Refused(SURFACE_OFFSET_NORMAL_OPPOSES_TRIANGLE, detail)),
        Err(why) => return Err(Decline::Unsupported(format!("{NOT_PORTED_SURFACE_LIFT_OFFSET}: {why:.200}"))),
    };
    match row {
        SurfaceLift::Lift(lift) => Ok(Surface::Lift(lift, judged, !below)),
        SurfaceLift::Refused { outcome, detail } => Ok(Surface::Refused(outcome, detail.clone())),
        SurfaceLift::Unavailable(_) => Err(Decline::Internal("an unavailable surface row past its decline".to_owned())),
    }
}

/// The judge of the opposition facts at the offset `domain._lift_of` judges at: the smaller of the request's offset and the reference's (the
/// wire's facts are the reference's own; `None` is the reference offset). The wording of the judge's texts follows whether that is the reference.
pub fn judged_at(opposed: &[cftuv_prepared::OpposedTriangle], offset: Option<&Rat>) -> Result<crate::opposition::Verdict, String> {
    let (numerator, denominator) = DEFAULT_DECAL_OFFSET;
    let reference = Rat::reduced(numerator.into(), denominator.into());
    let below = offset.is_some_and(|offset| offset.sub(&reference).signum() < 0);
    let at = match offset {
        Some(offset) if below => offset.clone(),
        _ => reference,
    };
    crate::opposition::judge(opposed, &at, !below)
}

/// `chord_budget(offset) is CLIP_DIAGONAL_CHORD_BUDGET`: the offset is the default decal offset (`DEFAULT_DECAL_OFFSET`, 1/50 m).
fn is_reference_offset(offset: &Rat) -> bool {
    let (numerator, denominator) = DEFAULT_DECAL_OFFSET;
    *offset == Rat::reduced(numerator.into(), denominator.into())
}

/// The answer of a refused domain (`_refusal`: the outcome and its detail, nothing else).
pub(crate) fn refusal(outcome: &str, detail: String) -> DomainTickBuffers {
    DomainTickBuffers { outcome: outcome.to_owned(), detail, ..DomainTickBuffers::default() }
}
