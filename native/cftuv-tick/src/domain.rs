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
//! Ported: the coverage at the width (`coverage`, slice B3a) and the first checks of `admit_domain` (a coverage that is not EXACT, an exhausted
//! budget among them, and an offset outside the law are the domain's named outcomes). Not ported yet: the materialization and the certificate.
//! A tick that reaches them declines by name ([`NOT_PORTED`]): the whole domain stays on the Python reference.
//!
//! Scope of a decline ([`Decline`]): a fact of the wire is kept; a decline that depends on the width is kept as the ONE-WAY transition of the
//! domain to the reference (`AT_WIDTH:`, and every decline after a width the tick answered is that transition); a width or an offset the tick
//! does not read is a decline of the run, that call only.

use cftuv_canon::budget::{BudgetMode, WorkBudget};
use cftuv_core::rat::Rat;
use cftuv_prepared::{decode, PreparedDomainV1, ProgramRefusal, ReplayedProgram};

use crate::buffers::DomainTickBuffers;
use crate::coverage::{domain_coverage, CoverageMemo, DomainCoverage};
use crate::Decline;

/// The UV policy the tick ports (`UV_DIRECT_STRIP_V1`, the product default). Every other policy is declined by its own name.
pub const UV_DIRECT_STRIP: &str = "UV_DIRECT_STRIP_V1";
/// The decline of a tick that reaches the part of the value model not ported yet.
pub const NOT_PORTED: &str = "NOT_PORTED:MATERIALIZE";
/// `MaterializationOutcome` values the tick answers today (`admit_domain`): a coverage that is not EXACT (its outcome in the detail, as
/// `coverage:<outcome>`), and an offset outside the law.
pub const COVERAGE_IS_NOT_EXACT: &str = "COVERAGE_IS_NOT_EXACT";
pub const DECAL_OFFSET_OUT_OF_RANGE: &str = "DECAL_OFFSET_OUT_OF_RANGE";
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
    /// CHORD_BUDGET_FROM_OFFSET_V1: the decal offset as decimal text, empty for the reference offset.
    pub decal_offset: String,
    /// The run carries a UV context (`uv_context`, Uniform trim only).
    pub uv_context: bool,
}

impl TickPolicy {
    /// The policy the tick does not port, by name (the same for every width, so the domain stays on the reference for the whole drag).
    pub fn unsupported(&self) -> Option<Decline> {
        if self.uv_policy_id != UV_DIRECT_STRIP {
            return Some(Decline::Unsupported(self.uv_policy_id.clone()));
        }
        if self.uv_context {
            return Some(Decline::Unsupported("UV_CONTEXT".to_owned()));
        }
        None
    }
}

/// The decoded wire after the checks of what the tick consumes.
#[derive(Debug)]
pub struct PreparedDomain {
    wire: PreparedDomainV1,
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
        Ok(PreparedDomain { wire })
    }

    pub fn wire(&self) -> &PreparedDomainV1 {
        &self.wire
    }

    /// RUST_DOMAIN_WORK_BUDGET_V1: the budget a tick starts from, a fresh copy of the wire's PREPARE budget (mode, cap, the six articles);
    /// `None` when the preparation ran without one (the reference's coverage then has none either).
    pub fn fresh_budget(&self) -> Option<WorkBudget> {
        let budget = self.wire.identity.budget.as_ref()?;
        // `checked` has proven the mode and the cap
        budget_of(budget).ok()
    }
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

/// What the ticks of one domain keep between widths. One per domain (THREAD-1 owns one per domain, so it needs no lock).
#[derive(Default)]
pub struct DomainMemo {
    program: Option<Result<ReplayedProgram, ProgramRefusal>>,
    coverage: CoverageMemo,
    replays: u32,
    ticks: u64,
    /// Widths the tick answered: a domain decline after one of them is the transition at a width (`Decline::AtWidth`).
    answered: u64,
}

impl DomainMemo {
    pub fn new() -> DomainMemo {
        DomainMemo::default()
    }

    /// The coverage program, replayed on the first call only (a refusal is kept too: the next tick does not replay again).
    pub fn program(&mut self, prepared: &PreparedDomain) -> Result<&ReplayedProgram, Decline> {
        if self.program.is_none() {
            self.replays += 1;
            self.program = Some(prepared.wire.program.replay());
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
/// offset), then the decline [`NOT_PORTED`].
fn answer_at(prepared: &PreparedDomain, memo: &mut DomainMemo, alpha_text: &str, policy: &TickPolicy) -> Result<DomainTickBuffers, Decline> {
    let alpha = alpha_of(alpha_text)?;
    let offset = offset_of(&policy.decal_offset)?;
    let coverage = memo.coverage_at(prepared, &alpha)?;
    if coverage.outcome != crate::coverage::CONVEYOR_EXACT {
        // `admit_domain`: a coverage that is not EXACT (an exhausted budget among them) is the domain's named outcome at this width
        return Ok(refusal(COVERAGE_IS_NOT_EXACT, format!("coverage:{}", coverage.outcome)));
    }
    if let Some(offset) = offset.filter(|offset| !offset_is_lawful(offset)) {
        return Ok(refusal(
            DECAL_OFFSET_OUT_OF_RANGE,
            format!("decal_offset {}/{} m outside (0, 1/2] m", offset.numerator(), offset.denominator()),
        ));
    }
    Err(Decline::Unsupported(NOT_PORTED.to_owned()))
}

/// The answer of a refused domain (`_refusal`: the outcome and its detail, nothing else).
fn refusal(outcome: &str, detail: String) -> DomainTickBuffers {
    DomainTickBuffers { outcome: outcome.to_owned(), detail, ..DomainTickBuffers::default() }
}
