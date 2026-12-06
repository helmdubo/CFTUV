//! The binding reasons of the evaluation geometry, decided on the two resident charts (`EVALUATION_BINDING_REASONS_NATIVE_V1`).
//!
//! The Python reference (`reference.angular._verify_evaluation_binding_reasons`) builds a second, unbound `GeometryContext`,
//! re-derives every ideal Density fan on it in SymPy and asks the radical field whether each hidden ray is rational. The same
//! answers follow from the exact numbers this crate already holds: the fan of a resident chart is the incoming unit normal
//! rotated by `turn * theta` in the Gram-orthonormal basis `(I, L)`, `cos^2(theta)` is rational, and `|L|^2 / |I|^2 = det G`.
//!
//! RATIONALITY. The covector of a hidden ray is a non-degenerate Moebius image of `tau = tan(phi) / sqrt(det G)` with rational
//! coefficients (`G x` and `G J G x` are independent), so its direction is rational exactly when `tau` is rational or infinite.
//! The reference does not decide that number: it decides what SymPy makes of `cos(turn * atan2(...))`. SymPy evaluates the
//! angle only when it is a rational multiple of pi, which for a rational `cos^2(theta)` happens exactly for
//! `cos^2 in {0, 1/4, 1/2, 3/4}` (Niven); there `tan^2(phi)` is rational exactly when `phi / pi` has denominator 1, 2, 3, 4 or
//! 6, and those values land in the field of square roots, where the reference decides exactly. Every other ray is outside the
//! field for the reference (`None`, so not proven rational), and its answer is "not rational" for both sides.
//!
//! A FILTER THAT PROVES OR YIELDS. Each spec is either CERTIFIED (every check of the reference passes, its source fan computes
//! and its source-geometry subturn law agrees) or DEFERRED with a named reason. A deferred spec runs the frozen reference
//! unchanged, so a refusal keeps its name, its detail and its order. A strict sign the reference reads from a 160-bit interval
//! is accepted here only with a margin far above that interval's width; an exact tie is accepted only where the reference
//! reads it in the field of square roots.
use super::{fan::AngularFan, PreparedSupports, Unit};
use crate::chart::ratio;
use crate::Result;
use num_bigint::BigInt;
use num_rational::BigRational as Rat;
use num_traits::{One, Signed, ToPrimitive, Zero};
use serde::Deserialize;
use serde_json::json;

/// Relative width under which a strict sign is not accepted here: the reference decides it with 160-bit intervals
/// (`_density_exact_sign`, `density_residual`), around `2^-140`; this margin is fifty orders of magnitude wider.
const MARGIN: f64 = 1e-9;

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct SpecFacts {
    first: String,
    last: String,
    anchor: String,
    orientation: i8,
    count: i32,
    q: Option<u8>,
    source_authority: bool,
    source_restoration: bool,
    bound_canonical: Option<[String; 2]>,
    count_law: Option<CountLaw>,
    reasons: Reasons,
    /// The turn witness of a strict evaluation subturn-count lift (`BINDING_REASONS_SCHEMA` 2), whose record checks the caller has run.
    #[serde(default)]
    lift: Option<LiftWitness>,
}

/// `evaluation_turn_sign` and `evaluation_turn_cosine_squared` of an `EvaluationGeometrySubturnCountLiftV1`, as the record writes them.
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct LiftWitness {
    sign: i8,
    cosine_squared: [String; 2],
}

/// The last check of `_verify_evaluation_subturn_count_lift` (EVALUATION_SUBTURN_LIFT_NATIVE_V1): the bound chart's turn between the
/// incident supports has the recorded sign and `cos^2`. The reference compares `ExactRatioV1(p, q)` of the reduced SymPy rational
/// with the record field by field, so a record in other terms is false there and is compared here as written. A right angle defers:
/// there the reference reads an exact zero sign through its interval path. A turn whose `|cos|` is within `MARGIN` of a right angle
/// defers too: the reference reads the sign of its dot from a 160-bit interval and, where that does not decide and the dot is not a
/// square-root number, refuses `REFERENCE_CERTIFIED_PREDICATE_UNDECIDABLE` (`_density_exact_sign`).
fn lift_witness_holds(cosine_squared: &Rat, dot_sign: i8, lift: &LiftWitness) -> std::result::Result<(), &'static str> {
    if dot_sign == 0 || lift.sign == 0 {
        return Err("LIFT_TURN_RIGHT_ANGLE");
    }
    if !cosine_squared.to_f64().is_some_and(|c2| c2.sqrt() > MARGIN) {
        return Err("LIFT_TURN_SIGN_WITHIN_MARGIN");
    }
    let [numerator, denominator] = &lift.cosine_squared;
    if lift.sign != dot_sign || *numerator != cosine_squared.numer().to_string() || *denominator != cosine_squared.denom().to_string() {
        return Err("LIFT_TURN_WITNESS_FALSE");
    }
    Ok(())
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct CountLaw {
    canonical: [String; 2],
    count: i32,
}

#[derive(Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
enum Reasons {
    /// An `AdaptiveDensityAngularEnvelopeSpecV2` with a `CanonicalRationalRotationFanAuthorityV1`: no reasons to read.
    CanonicalRays,
    /// An adaptive minimal fan: one reason (or none) per ordinal.
    Adaptive { reasons: Vec<Option<String>> },
    /// A non-adaptive spec: the reasons of its certified-bound supports by ordinal.
    Plain { bound: Vec<(i32, String)> },
}

const SOURCE_IRRATIONAL: &str = "SOURCE_DIRECTION_IRRATIONAL";
const UNBINDS: &str = "EVALUATION_GEOMETRY_UNBINDS_SOURCE_RATIONAL";

/// What the reference answers for `has_rational_density_support_direction` on one hidden ray.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Ray {
    Rational,
    NotRational,
    Defer,
}

impl Ray {
    fn wire(self) -> &'static str {
        match self {
            Ray::Rational => "RATIONAL",
            Ray::NotRational => "NOT_RATIONAL",
            Ray::Defer => "DEFER",
        }
    }
}

/// `theta / pi` when SymPy reads the principal turn as a rational multiple of pi, from `cos^2(theta)` and the sign of `cos`.
pub fn principal_turn_over_pi(cosine_squared: &Rat, dot_sign: i8) -> Option<Rat> {
    let r = |n: i64, d: i64| Rat::new(n.into(), d.into());
    let positive = dot_sign > 0;
    if cosine_squared.is_zero() {
        return (dot_sign == 0).then(|| r(1, 2));
    }
    if dot_sign == 0 {
        return None;
    }
    let pick = |a: (i64, i64), b: (i64, i64)| Some(if positive { r(a.0, a.1) } else { r(b.0, b.1) });
    if *cosine_squared == r(1, 4) {
        pick((1, 3), (2, 3))
    } else if *cosine_squared == r(1, 2) {
        pick((1, 4), (3, 4))
    } else if *cosine_squared == r(3, 4) {
        pick((1, 6), (5, 6))
    } else {
        None
    }
}

fn is_integer(value: &Rat) -> bool {
    value.denom().is_one()
}

fn is_rational_square(value: &Rat) -> bool {
    if value.is_negative() {
        return false;
    }
    let square = |n: &BigInt| {
        let root = n.sqrt();
        &root * &root == *n
    };
    square(value.numer()) && square(value.denom())
}

/// The reference's rationality of the ray at angle `phi = s * pi` (`0 < s < 1`) in a chart with `det G = left_ratio`:
/// `Some(true)` / `Some(false)` exactly, decided in the field of square roots when `tan^2(phi)` is rational; `None` when the
/// ray is not rational for the reference but its sign must still be read from an interval (the numeric margin decides).
pub fn pi_rational_ray(s: &Rat, left_ratio: &Rat) -> Option<bool> {
    let half = Rat::new(1.into(), 2.into());
    if *s == half {
        return Some(true);
    }
    let four = Rat::from_integer(4.into()) * s;
    let six = Rat::from_integer(6.into()) * s;
    let tangent_squared = if is_integer(&four) {
        Rat::one()
    } else if is_integer(&six) {
        if is_integer(&(Rat::from_integer(3.into()) * s)) {
            Rat::from_integer(3.into())
        } else {
            Rat::new(1.into(), 3.into())
        }
    } else {
        return None;
    };
    Some(is_rational_square(&(tangent_squared / left_ratio)))
}

/// `cos(k pi / m)` as `(sign, cos^2)` for the closed Density turn set, `q <= 6`; `cos^2` of `pi/5` multiples is irrational and
/// is returned as `None` (only its float is used, and an exact tie with a rational `cos^2` is impossible).
fn cosine_of_turn(turn: &Rat) -> Option<(i8, Option<Rat>, f64)> {
    let r = |n: i64, d: i64| Rat::new(n.into(), d.into());
    let value = (turn.to_f64()? * std::f64::consts::PI).cos();
    let exact = if *turn == r(1, 2) {
        Some(Rat::zero())
    } else if *turn == r(1, 3) || *turn == r(2, 3) {
        Some(r(1, 4))
    } else if *turn == r(1, 4) || *turn == r(3, 4) {
        Some(r(1, 2))
    } else if *turn == r(1, 6) || *turn == r(5, 6) {
        Some(r(3, 4))
    } else if turn.denom() == &BigInt::from(5) {
        None
    } else {
        return None;
    };
    let sign = if *turn == r(1, 2) {
        0
    } else if *turn < r(1, 2) {
        1
    } else {
        -1
    };
    Some((sign, exact, value))
}

/// `_density_ideal_is_subturn_feasible` of an equal-subturn principal fan: `theta / (H + 1) <= pi / q`.
/// `Some(answer)` when the reference decides it the same way, `None` when this side yields.
pub fn principal_subturn_feasible(cosine_squared: &Rat, dot_sign: i8, count: i32, q: u8) -> Option<bool> {
    if count < 1 || !(2..=6).contains(&q) {
        return None;
    }
    let turn = Rat::new((count + 1).into(), i64::from(q).into());
    let c2 = cosine_squared.to_f64()?;
    let cosine = f64::from(dot_sign) * c2.sqrt();
    if turn >= Rat::one() {
        // theta < pi strictly; a turn at the very end of (0, pi) is a sign the reference reads near zero.
        return (turn > Rat::one() || cosine > -1.0 + MARGIN).then_some(true);
    }
    let (target_sign, target_square, target) = cosine_of_turn(&turn)?;
    if (cosine - target).abs() <= MARGIN {
        // An exact tie is read in the field of square roots only for q = 3, 4, 6 (cos(pi/q) is a square-root value).
        let tie = match &target_square {
            Some(square) => dot_sign == target_sign && cosine_squared == square,
            None => false,
        };
        return (tie && matches!(q, 3 | 4 | 6)).then_some(true);
    }
    Some(cosine >= target)
}

pub(super) fn float_vector(v: &[Rat; 2], squared: &Rat) -> Option<[f64; 2]> {
    let n = squared.to_f64()?.sqrt();
    Some([v[0].to_f64()? / n, v[1].to_f64()? / n])
}

/// The float covector `G n` of the ray `n = cos(phi) I + orientation sin(phi) L` of a fan.
pub(super) fn float_covector(incoming: &Unit, left: &Unit, gram: &[Rat; 4], phi: f64, orientation: i8) -> Option<[f64; 2]> {
    let i = float_vector(&incoming.vector, &incoming.squared)?;
    let l = float_vector(&left.vector, &left.squared)?;
    let g: Vec<f64> = gram.iter().map(|v| v.to_f64()).collect::<Option<_>>()?;
    let (c, s) = (phi.cos(), f64::from(orientation) * phi.sin());
    let n = [c * i[0] + s * l[0], c * i[1] + s * l[1]];
    Some([g[0] * n[0] + g[1] * n[1], g[2] * n[0] + g[3] * n[1]])
}

/// `|c_x| / (|c_x| + |c_y|)` of the covector `G n` of the ray `cos(phi) I + orientation sin(phi) L`.
fn covector_x_share(incoming: &Unit, left: &Unit, gram: &[Rat; 4], phi: f64, orientation: i8) -> Option<f64> {
    let [x, y] = float_covector(incoming, left, gram, phi, orientation)?;
    let total = x.abs() + y.abs();
    (total.is_finite() && total > 0.0).then(|| x.abs() / total)
}

/// `theta / pi` of a principal or canonical fan when SymPy reads it as a rational multiple of pi, and the float `theta`.
pub(super) fn fan_turn(fan: &AngularFan) -> Option<(Option<Rat>, f64)> {
    if fan.mode == "canonical" {
        return Some((Some(Rat::one()), std::f64::consts::PI));
    }
    if fan.mode != "principal" {
        return None;
    }
    let c2 = fan.exact.cosine_squared.as_ref()?;
    let c = c2.to_f64().unwrap_or(f64::NAN).sqrt() * f64::from(fan.dot_sign);
    let theta = (1.0 - c * c).max(0.0).sqrt().atan2(c);
    Some((principal_turn_over_pi(c2, fan.dot_sign), theta))
}

/// The reference's `has_rational_density_support_direction` for every hidden ray of a principal or canonical fan.
pub(super) fn ray_rationality(fan: &AngularFan, gram: &[Rat; 4]) -> Vec<Ray> {
    let (Some(left), Some(left_ratio)) = (&fan.left, &fan.exact.left_ratio) else {
        return vec![Ray::Defer; fan.exact.turns.len()];
    };
    // theta / pi, or the float theta when SymPy keeps `atan2` unevaluated.
    let Some((over_pi, theta)) = fan_turn(fan) else {
        return vec![Ray::Defer; fan.exact.turns.len()];
    };
    fan.exact
        .turns
        .iter()
        .map(|turn| {
            let exact = over_pi.as_ref().and_then(|r| pi_rational_ray(&(turn * r), left_ratio));
            match exact {
                Some(true) => Ray::Rational,
                Some(false) | None => {
                    // Not rational for the reference: its covector x component is a non-zero sign it reads from an interval.
                    let phi = turn.to_f64().unwrap_or(f64::NAN) * theta;
                    match covector_x_share(&fan.incoming, left, gram, phi, fan.orientation) {
                        Some(share) if share > MARGIN => Ray::NotRational,
                        _ => Ray::Defer,
                    }
                }
            }
        })
        .collect()
}

impl PreparedSupports {
    /// The reference's `has_rational_density_support_direction` for every hidden ray of a principal or canonical fan.
    fn rays(&self, fan: &AngularFan) -> Vec<Ray> {
        match self.geometry.support_inputs() {
            Ok((_, binding)) => ray_rationality(fan, &binding.gram),
            Err(_) => vec![Ray::Defer; fan.exact.turns.len()],
        }
    }

    /// `_density_ideal_is_subturn_feasible` of the principal fan of one chart: `Some(answer)`, or `None` when this side yields.
    pub fn subturn_feasible(
        &self,
        first: &str,
        last: &str,
        anchor: &str,
        source: bool,
        count: i32,
        orientation: i8,
        q: u8,
    ) -> Option<bool> {
        let fan = self.fan(first, last, anchor, source, count, orientation, None, None).ok()?;
        principal_subturn_feasible(fan.exact.cosine_squared.as_ref()?, fan.dot_sign, count, q)
    }

    /// One spec: `CERTIFIED` when every binding-reason check of the reference passes on this spec, else `DEFER` and why.
    pub fn binding_reasons(&self, packet: &[u8]) -> std::result::Result<Vec<u8>, String> {
        let facts: SpecFacts =
            serde_json::from_slice(packet).map_err(|e| format!("invalid binding reason facts: {e}"))?;
        let mut diagnostics = json!({});
        let verdict = self.certify(&facts, &mut diagnostics);
        let value = match verdict {
            Ok(()) => json!({"outcome": "CERTIFIED", "why": null, "rays": diagnostics}),
            Err(why) => json!({"outcome": "DEFER", "why": why, "rays": diagnostics}),
        };
        serde_json::to_vec(&value).map_err(|e| e.to_string())
    }

    fn spec_fan(&self, f: &SpecFacts, source: bool, count: i32, canonical: Option<&[String; 2]>) -> Result<AngularFan> {
        self.fan(
            &f.first,
            &f.last,
            &f.anchor,
            source,
            count,
            f.orientation,
            canonical.map(|[n, d]| (n.as_str(), d.as_str())),
            None,
        )
    }

    fn certify(&self, f: &SpecFacts, diagnostics: &mut serde_json::Value) -> std::result::Result<(), &'static str> {
        // 1. `_verify_canonical_count_law`: the canonical fan at the exact limit has only rational rays.
        if let Some(law) = &f.count_law {
            if !matches!(f.q, Some(3 | 4 | 6)) || law.count < 1 {
                return Err("COUNT_LAW_OUTSIDE_THE_SQUARE_ROOT_FIELD");
            }
            let canonical = ratio(&law.canonical[0], &law.canonical[1]).ok_or("COUNT_LAW_CANONICAL_INVALID")?;
            let q = Rat::from_integer(f.q.unwrap_or(0).into());
            if canonical * q != Rat::from_integer((law.count + 1).into()) {
                return Err("COUNT_LAW_NOT_TIGHT");
            }
            let fan = self
                .spec_fan(f, false, law.count, Some(&law.canonical))
                .map_err(|_| "COUNT_LAW_FAN_REFUSED")?;
            let rays = self.rays(&fan);
            diagnostics["count_law"] = rays.iter().map(|r| r.wire()).collect();
            if rays.iter().any(|r| *r == Ray::Defer) {
                return Err("COUNT_LAW_RAY_UNDECIDED");
            }
            if rays.iter().any(|r| *r != Ray::Rational) {
                return Err("COUNT_LAW_ERROR");
            }
        }
        // 2. The source ideal of `_ideal_angular_support_data(source_context, spec)`: its fan computes and the subturn law
        //    `_canonical_subturn_fan_or_source` keeps the principal fan without a refusal.
        let source = self.spec_fan(f, true, f.count, None).map_err(|_| "SOURCE_FAN_REFUSED")?;
        if let (Some(q), true) = (f.q, f.count >= 1) {
            let c2 = source.exact.cosine_squared.as_ref().ok_or("SOURCE_FAN_INCOMPLETE")?;
            let feasible =
                principal_subturn_feasible(c2, source.dot_sign, f.count, q).ok_or("SOURCE_SUBTURN_UNDECIDED")?;
            diagnostics["source_feasible"] = json!(feasible);
            if f.source_authority {
                return Err("SOURCE_CANONICAL_AUTHORITY");
            }
            if !feasible && f.source_restoration {
                return Err("SOURCE_CANONICAL_RESTORATION");
            }
        }
        // 3. `_verify_evaluation_subturn_count_lift` of a strict lift: the caller ran the checks of the record alone (its tags, the
        //    feasibility of the lifted count, the minimality witnesses); the turn witness is the bound chart's.
        let mut lifted = None;
        if let Some(lift) = &f.lift {
            let fan = self
                .spec_fan(f, false, f.count, f.bound_canonical.as_ref())
                .map_err(|_| "LIFT_BOUND_FAN_REFUSED")?;
            let c2 = fan.exact.cosine_squared.as_ref().ok_or("LIFT_TURN_INCOMPLETE")?;
            lift_witness_holds(c2, fan.dot_sign, lift)?;
            diagnostics["lift"] = json!("WITNESS_HOLDS");
            lifted = Some(fan);
        }
        let needs_rays = match &f.reasons {
            Reasons::CanonicalRays => false,
            Reasons::Adaptive { .. } => true,
            Reasons::Plain { bound } => !bound.is_empty(),
        };
        if !needs_rays {
            return Ok(());
        }
        let source_rays = self.rays(&source);
        let bound = match lifted {
            Some(fan) => fan,
            None => self
                .spec_fan(f, false, f.count, f.bound_canonical.as_ref())
                .map_err(|_| "BOUND_FAN_REFUSED")?,
        };
        let bound_rays = self.rays(&bound);
        diagnostics["source"] = source_rays.iter().map(|r| r.wire()).collect();
        diagnostics["bound"] = bound_rays.iter().map(|r| r.wire()).collect();
        let at = |rays: &[Ray], ordinal: i32| -> std::result::Result<bool, &'static str> {
            let index = usize::try_from(ordinal - 1).map_err(|_| "REASON_ORDINAL_INVALID")?;
            match rays.get(index) {
                Some(Ray::Rational) => Ok(true),
                Some(Ray::NotRational) => Ok(false),
                Some(Ray::Defer) => Err("RAY_UNDECIDED"),
                None => Err("REASON_ORDINAL_INVALID"),
            }
        };
        match &f.reasons {
            Reasons::CanonicalRays => Ok(()),
            Reasons::Adaptive { reasons } => {
                if reasons.len() != usize::try_from(f.count).unwrap_or(usize::MAX) {
                    return Err("REASON_COUNT_MISMATCH");
                }
                for (ordinal, reason) in (1..).zip(reasons) {
                    let (s, b) = (at(&source_rays, ordinal)?, at(&bound_rays, ordinal)?);
                    let matches = match reason.as_deref() {
                        None => s && b,
                        Some(SOURCE_IRRATIONAL) => !s,
                        Some(UNBINDS) => s && !b,
                        Some(_) => false,
                    };
                    if !matches {
                        return Err("REASON_FALSE");
                    }
                }
                Ok(())
            }
            Reasons::Plain { bound: supports } => {
                for (ordinal, reason) in supports {
                    let (s, b) = (at(&source_rays, *ordinal)?, at(&bound_rays, *ordinal)?);
                    let matches = match reason.as_str() {
                        SOURCE_IRRATIONAL => !s,
                        UNBINDS => s && !b,
                        _ => false,
                    };
                    if !matches {
                        return Err("REASON_FALSE");
                    }
                }
                Ok(())
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn r(n: i64, d: i64) -> Rat {
        Rat::new(n.into(), d.into())
    }

    #[test]
    fn sympy_reads_exactly_the_niven_turns_as_multiples_of_pi() {
        assert_eq!(principal_turn_over_pi(&r(0, 1), 0), Some(r(1, 2)));
        assert_eq!(principal_turn_over_pi(&r(1, 4), 1), Some(r(1, 3)));
        assert_eq!(principal_turn_over_pi(&r(1, 4), -1), Some(r(2, 3)));
        assert_eq!(principal_turn_over_pi(&r(1, 2), -1), Some(r(3, 4)));
        assert_eq!(principal_turn_over_pi(&r(3, 4), 1), Some(r(1, 6)));
        assert_eq!(principal_turn_over_pi(&r(9, 25), 1), None);
        assert_eq!(principal_turn_over_pi(&r(0, 1), 1), None);
    }

    #[test]
    fn a_ray_is_rational_when_tan_over_sqrt_det_is_rational() {
        // pi/4 in an isotropic chart: (1, 1); with det G = 2 the ray is irrational.
        assert_eq!(pi_rational_ray(&r(1, 4), &r(1, 1)), Some(true));
        assert_eq!(pi_rational_ray(&r(1, 4), &r(2, 1)), Some(false));
        assert_eq!(pi_rational_ray(&r(1, 4), &r(9, 4)), Some(true));
        // pi/6 and pi/3: tan^2 = 1/3 and 3, rational only when 3 det G is a square.
        assert_eq!(pi_rational_ray(&r(1, 6), &r(1, 3)), Some(true));
        assert_eq!(pi_rational_ray(&r(1, 3), &r(3, 1)), Some(true));
        assert_eq!(pi_rational_ray(&r(2, 3), &r(1, 1)), Some(false));
        // a quarter turn is the left support itself.
        assert_eq!(pi_rational_ray(&r(1, 2), &r(2, 1)), Some(true));
        // pi/8, pi/12, pi/5: tan^2 is irrational, the reference never proves the ray rational.
        assert_eq!(pi_rational_ray(&r(1, 8), &r(1, 1)), None);
        assert_eq!(pi_rational_ray(&r(1, 12), &r(1, 1)), None);
        assert_eq!(pi_rational_ray(&r(1, 5), &r(1, 1)), None);
    }

    #[test]
    fn subturn_ties_are_accepted_only_in_the_square_root_field() {
        // right angle, H = 1, q = 4: exactly pi/4, decided in the field.
        assert_eq!(principal_subturn_feasible(&r(0, 1), 0, 1, 4), Some(true));
        // right angle, H = 1, q = 6: pi/4 > pi/6.
        assert_eq!(principal_subturn_feasible(&r(0, 1), 0, 1, 6), Some(false));
        // 120 degrees, H = 1, q = 3: exactly pi/3.
        assert_eq!(principal_subturn_feasible(&r(1, 4), -1, 1, 3), Some(true));
        // 120 degrees, H = 2, q = 5: 2pi/3 vs 3pi/5, strictly infeasible, never a tie.
        assert_eq!(principal_subturn_feasible(&r(1, 4), -1, 2, 5), Some(false));
        // a turn wider than the limit times the count is feasible outright.
        assert_eq!(principal_subturn_feasible(&r(1, 4), -1, 1, 2), Some(true));
        // just past the limit by less than the margin: yield.
        assert_eq!(principal_subturn_feasible(&r(1, 1_000_000_000_000), 1, 1, 4), Some(true));
        assert_eq!(principal_subturn_feasible(&Rat::new(1.into(), BigInt::from(10).pow(30)), 1, 1, 4), None);
        assert_eq!(principal_subturn_feasible(&r(1, 2), 1, 0, 4), None);
    }

    #[test]
    fn a_lift_witness_holds_only_as_the_record_writes_the_reduced_turn() {
        let lift = |sign: i8, n: &str, d: &str| LiftWitness { sign, cosine_squared: [n.into(), d.into()] };
        // an obtuse turn with cos^2 = 9/25
        assert_eq!(lift_witness_holds(&r(9, 25), -1, &lift(-1, "9", "25")), Ok(()));
        // the reference compares ExactRatioV1 field by field: other terms of the same rational are false there
        assert_eq!(lift_witness_holds(&r(9, 25), -1, &lift(-1, "18", "50")), Err("LIFT_TURN_WITNESS_FALSE"));
        assert_eq!(lift_witness_holds(&r(9, 25), -1, &lift(1, "9", "25")), Err("LIFT_TURN_WITNESS_FALSE"));
        assert_eq!(lift_witness_holds(&r(9, 25), -1, &lift(-1, "16", "25")), Err("LIFT_TURN_WITNESS_FALSE"));
        // a right angle is read by the reference through its interval sign: yielded
        assert_eq!(lift_witness_holds(&r(0, 1), 0, &lift(0, "0", "1")), Err("LIFT_TURN_RIGHT_ANGLE"));
        assert_eq!(lift_witness_holds(&r(1, 4), 1, &lift(0, "1", "4")), Err("LIFT_TURN_RIGHT_ANGLE"));
    }

    #[test]
    fn a_lift_turn_within_the_margin_of_a_right_angle_defers_by_name() {
        let lift = |sign: i8, n: &str, d: &str| LiftWitness { sign, cosine_squared: [n.into(), d.into()] };
        let big = |n: i64, exponent: u32| Rat::new(n.into(), BigInt::from(10).pow(exponent));
        // |cos| = 1e-15 and 1e-30: the reference may read the dot's sign as undecidable; yielded even where the record is right
        let tiny = big(1, 30);
        let text = |v: &Rat| (v.numer().to_string(), v.denom().to_string());
        let (n, d) = text(&tiny);
        assert_eq!(lift_witness_holds(&tiny, 1, &lift(1, &n, &d)), Err("LIFT_TURN_SIGN_WITHIN_MARGIN"));
        assert_eq!(lift_witness_holds(&tiny, -1, &lift(-1, &n, &d)), Err("LIFT_TURN_SIGN_WITHIN_MARGIN"));
        let below = big(1, 60);
        let (n, d) = text(&below);
        assert_eq!(lift_witness_holds(&below, -1, &lift(-1, &n, &d)), Err("LIFT_TURN_SIGN_WITHIN_MARGIN"));
        // |cos| ~ 3.2e-10, under the margin, yields; a cos^2 too small for a float yields
        let at = big(1, 19);
        let (n, d) = text(&at);
        assert_eq!(lift_witness_holds(&at, 1, &lift(1, &n, &d)), Err("LIFT_TURN_SIGN_WITHIN_MARGIN"));
        let under = Rat::new(1.into(), BigInt::from(10).pow(400));
        let (n, d) = text(&under);
        assert_eq!(lift_witness_holds(&under, 1, &lift(1, &n, &d)), Err("LIFT_TURN_SIGN_WITHIN_MARGIN"));
        // just outside the margin (|cos| = 1e-8) the witness is compared, true or false
        let outside = big(1, 16);
        let (n, d) = text(&outside);
        assert_eq!(lift_witness_holds(&outside, 1, &lift(1, &n, &d)), Ok(()));
        assert_eq!(lift_witness_holds(&outside, 1, &lift(-1, &n, &d)), Err("LIFT_TURN_WITNESS_FALSE"));
    }

    #[test]
    fn rational_squares_are_read_on_both_terms() {
        assert!(is_rational_square(&r(9, 4)));
        assert!(is_rational_square(&r(0, 1)));
        assert!(!is_rational_square(&r(2, 1)));
        assert!(!is_rational_square(&r(-1, 1)));
        assert!(!is_rational_square(&r(1, 3)));
    }
}
