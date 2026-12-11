//! A resident Density fan: the exact fan of `angular_fan`, kept in Rust and asked directly by its consumers
//! (RESIDENT_FAN_NATIVE_V1).
//!
//! The reference projects every fan into SymPy (`angular_fan_native._project_fan`) and reads its rays back: whether the
//! hidden directions are rational, whether each canonical sector stays within `pi/q`, whether ray `k` is exactly the
//! dual-metric rotation of ray `k - 1`, and the arrival law of every hidden support. The answers follow from the exact
//! numbers this fan already holds, so a consumer asks the handle and the rays stay unprojected.
//!
//! THE QUARTER-TURN SET. A hidden ray of a principal or canonical fan is `cos(a pi) I + o sin(a pi) L` with `I = v / sqrt(q_v)`
//! and `L = l / sqrt(q_l)`, `q_l = q_v det G`. When `a` is a multiple of `1/4` and, for `a = 1/4, 3/4`, `det G` is the square
//! of a rational `r`, the ray is `d / sqrt(s)` with a rational `d`: `o l / sqrt(q_l)` at a quarter turn and
//! `(+-v + o l / r) / sqrt(2 q_v)` at an eighth. SymPy writes such a ray as ONE radical times rationals (it multiplies square
//! roots of rationals into one and collects equal radicals), so every predicate the reference reads on it - a cross that
//! collects to zero, the sign of a dot, the radicand of an arrival law - is decided exactly and equals the value read here.
//! Outside the set the handle answers `None` (or names why) and the reference decides on the projected rays, unchanged.
use super::{
    arrival::{integer_normal, rational_sqrt, read_law},
    covector,
    fan::AngularFan,
    reasons::{fan_turn, ray_rationality, Ray},
    PreparedSupports, Vector,
};
use crate::{chart::ratio, invalid};
use num_bigint::BigInt;
use num_rational::BigRational as Rat;
use num_traits::{One, ToPrimitive, Zero};

/// One exact fan of a resident chart, with the Gram it was computed in.
pub struct ResidentFan {
    pub(super) fan: AngularFan,
    pub(super) gram: [Rat; 4],
    /// The owner orientation sign of the chart the fan was computed on (`metric.owner_orientation_sign`).
    pub(super) owner: i8,
}

/// The integer support `(a, b, q)` of one hidden ray (`conveyor._integer_normal`) and whether its law was rescaled.
#[derive(Clone)]
pub struct FanSupport {
    pub a: BigInt,
    pub b: BigInt,
    pub q: Rat,
    pub rescaled: bool,
}

impl PreparedSupports {
    /// The fan of `angular_fan`, kept: `Err` carries the same refusal code and detail as the wire.
    #[allow(clippy::too_many_arguments)]
    pub fn resident_fan(
        &self,
        first_use: &str,
        last_use: &str,
        anchor: &str,
        source: bool,
        count: i32,
        orientation: i8,
        canonical: Option<(&str, &str)>,
        rays: Option<&[(i64, i64)]>,
    ) -> std::result::Result<ResidentFan, (&'static str, String)> {
        let fan = self
            .fan(
                first_use,
                last_use,
                anchor,
                source,
                count,
                orientation,
                canonical,
                rays,
            )
            .map_err(|f| (f.outcome, f.detail))?;
        let (_, binding) = self
            .geometry
            .support_inputs()
            .map_err(invalid)
            .map_err(|f| (f.outcome, f.detail))?;
        Ok(ResidentFan {
            fan,
            gram: binding.gram.clone(),
            owner: self.facts.orientation_sign,
        })
    }
}

fn r(n: i64, d: i64) -> Rat {
    Rat::new(n.into(), d.into())
}

impl ResidentFan {
    /// The principal fan of `count` hidden rays between two support normals of a Density chart `gram` (owner orientation `owner`), a face
    /// normal's with the square of its tangent, assembled as `PreparedSupports::resident_fan` assembles a prepared domain's. For the
    /// differential tests of the fan's consumers on charts no fixture has; `Err` carries the wire's refusal.
    pub fn synthetic_principal(
        gram: [Rat; 4],
        owner: i8,
        normals: [[Rat; 2]; 2],
        tangent_squared: [Option<Rat>; 2],
        count: i32,
        orientation: i8,
    ) -> std::result::Result<ResidentFan, (&'static str, String)> {
        use super::{fan::Endpoint, norm_of, Unit};
        let [incoming, outgoing] = normals;
        let unit = |vector: [Rat; 2]| -> std::result::Result<Unit, (&'static str, String)> {
            let squared = norm_of(&gram, &vector, true).map_err(|f| (f.outcome, f.detail))?;
            Ok(Unit { vector, squared })
        };
        let (incoming, outgoing) = (unit(incoming)?, unit(outgoing)?);
        let ends = [
            Endpoint {
                support: "incoming",
                normal: &incoming,
                tangent_squared: tangent_squared[0].as_ref(),
            },
            Endpoint {
                support: "outgoing",
                normal: &outgoing,
                tangent_squared: tangent_squared[1].as_ref(),
            },
        ];
        let fan = AngularFan::assemble(&gram, owner, true, ends, count, orientation, None, None)
            .map_err(|f| (f.outcome, f.detail))?;
        Ok(ResidentFan { fan, gram, owner })
    }

    /// The `angular_fan` wire of this fan, for a consumer that still projects it into SymPy.
    pub fn reply(&self) -> std::result::Result<Vec<u8>, String> {
        serde_json::to_vec(&self.fan).map_err(|e| e.to_string())
    }

    pub fn support_ids(&self) -> (&str, &str) {
        (&self.fan.support_ids[0], &self.fan.support_ids[1])
    }

    /// The boundary turn of a zero-support JOIN or fold miter is at most pi/2.
    /// The assembly already proved its orientation on this chart.
    pub fn within_quarter_turn(&self) -> bool {
        super::dot(
            &self.gram,
            &self.fan.incoming.vector,
            &self.fan.outgoing.vector,
        ) >= Rat::zero()
    }

    pub fn hidden_count(&self) -> usize {
        self.fan.turns.len()
    }

    /// `(sign of n_in·G·n_out, cos^2)` of the turn between the two boundary supports; `None` without hidden rays.
    pub fn turn_witness(&self) -> Option<(i8, &Rat)> {
        self.fan
            .exact
            .cosine_squared
            .as_ref()
            .map(|c2| (self.fan.dot_sign, c2))
    }

    /// `all(has_rational_density_support_direction(ray) for ray in hidden)`, in the reference's order: `None` when a ray
    /// Rust cannot decide comes before the answer.
    pub fn rays_rational(&self) -> Option<bool> {
        if !matches!(self.fan.mode, "principal" | "canonical")
            || self.fan.exact.turns.len() != self.fan.turns.len()
        {
            return None;
        }
        for ray in ray_rationality(&self.fan, &self.gram) {
            match ray {
                Ray::Rational => {}
                Ray::NotRational => return Some(false),
                Ray::Defer => return None,
            }
        }
        Some(true)
    }

    /// Ray `k` (1-based) as `(d, s)` with the ray `= d / sqrt(s)`, when it is in the quarter-turn set.
    pub(super) fn quarter_ray(&self, k: usize) -> Option<(Vector, Rat)> {
        let (over_pi, _) = fan_turn(&self.fan)?;
        let angle = self.fan.exact.turns.get(k.checked_sub(1)?)? * over_pi?;
        let quarters = &angle * r(4, 1);
        if !quarters.is_integer() {
            return None;
        }
        let left = self.fan.left.as_ref()?;
        let o = Rat::from_integer(self.fan.orientation.into());
        let v = &self.fan.incoming.vector;
        match quarters.to_integer().to_i64()? {
            2 => Some((
                [&o * &left.vector[0], &o * &left.vector[1]],
                left.squared.clone(),
            )),
            quarter @ (1 | 3) => {
                let root = rational_sqrt(self.fan.exact.left_ratio.as_ref()?)?;
                if root.is_zero() {
                    return None;
                }
                let c = if quarter == 1 {
                    Rat::one()
                } else {
                    -Rat::one()
                };
                let d = [
                    &c * &v[0] + &o * &left.vector[0] / &root,
                    &c * &v[1] + &o * &left.vector[1] / &root,
                ];
                Some((d, &self.fan.incoming.squared * r(2, 1)))
            }
            _ => None,
        }
    }

    /// Every hidden ray is in the quarter-turn set.
    fn in_quarter_set(&self) -> bool {
        (1..=self.fan.exact.turns.len()).all(|k| self.quarter_ray(k).is_some())
            && self.fan.exact.turns.len() == self.fan.turns.len()
    }

    /// `canonical_sectors_hold`: every sector of a canonical fan but the last is within `pi/q`.
    pub fn sectors_hold(&self, q: u8) -> Option<bool> {
        if self.fan.mode != "canonical" || !(2..=6).contains(&q) || !self.in_quarter_set() {
            return None;
        }
        // All sectors before the last are the exact step `canonical / (H + 1)` (the first turn).
        let Some(step) = self.fan.exact.turns.first() else {
            return Some(true);
        };
        let limit = r(1, i64::from(q));
        if *step != limit {
            return Some(*step < limit);
        }
        // A tie inside the set is a quarter (q = 4) or a half (q = 2) turn, decided exactly by the reference.
        matches!(q, 2 | 4).then_some(true)
    }

    /// `_verify_canonical_subturn_fan`'s ordinal loop: ray `k` is the dual-metric rotation of ray `k - 1` by
    /// `pi / denominator` with orientation `expected`. `Some(true)` when proven; otherwise `None` (the reference decides).
    pub fn rotation_holds(&self, expected: i8, denominator: u8) -> Option<bool> {
        if self.fan.mode != "canonical" || !matches!(expected, -1 | 1) {
            return None;
        }
        let Some(step) = self.fan.exact.turns.first() else {
            return Some(true);
        };
        if step * Rat::from_integer(denominator.into()) != Rat::one()
            || !matches!(denominator, 2 | 4)
            || !self.in_quarter_set()
        {
            return None;
        }
        // ROTATION_HOLDS_EXACT_V1, no float margin. Inside the quarter set ray `k` is the incoming ray turned by `k pi / denominator`
        // (the turns of a canonical fan are in units of pi) with the fan's orientation `o`: `left = s J (G x)` and the Gram identity
        // `G J G = det(G) J` give `G R(n) = cos G n + o s sin sqrt(det G) J n`, so the reference's dual-metric rotation with orientation
        // `expected` holds exactly when `expected == o` (the owner sign `s` cancels). The other direction is left to the reference.
        let uniform = self
            .fan
            .exact
            .turns
            .iter()
            .enumerate()
            .all(|(index, turn)| {
                turn * Rat::from_integer(denominator.into())
                    == Rat::from_integer(BigInt::from(index + 1))
            });
        (uniform && expected == self.fan.orientation).then_some(true)
    }

    /// The integer supports of every hidden ray at `point`: a bound ordinal reads its integer covector `w / sqrt(w G^-1 w)`,
    /// an unbound one its quarter-turn ray. `inverse` is the reference's inverse Gram; it must invert the resident one.
    pub fn arrival_supports(
        &self,
        point: &[Rat; 2],
        inverse: &[Rat; 4],
        bound: &[(i32, [BigInt; 2])],
    ) -> std::result::Result<Vec<FanSupport>, &'static str> {
        let g = &self.gram;
        let product = [
            &g[0] * &inverse[0] + &g[1] * &inverse[2],
            &g[0] * &inverse[1] + &g[1] * &inverse[3],
            &g[2] * &inverse[0] + &g[3] * &inverse[2],
            &g[2] * &inverse[1] + &g[3] * &inverse[3],
        ];
        if !(product[0].is_one()
            && product[1].is_zero()
            && product[2].is_zero()
            && product[3].is_one())
        {
            return Err("INVERSE_GRAM_MISMATCH");
        }
        if self.fan.exact.turns.len() != self.fan.turns.len() && bound.len() != self.fan.turns.len()
        {
            return Err("TABLE_FAN_IS_NOT_BOUND");
        }
        let mut supports = Vec::with_capacity(self.fan.turns.len());
        for ordinal in 1..=self.fan.turns.len() {
            let mut matching = bound
                .iter()
                .filter(|(o, _)| usize::try_from(*o).ok() == Some(ordinal));
            let (w, s) = match (matching.next(), matching.next()) {
                (Some((_, [x, y])), None) => {
                    let w: Vector = [Rat::from_integer(x.clone()), Rat::from_integer(y.clone())];
                    let s = &w[0] * (&inverse[0] * &w[0] + &inverse[1] * &w[1])
                        + &w[1] * (&inverse[2] * &w[0] + &inverse[3] * &w[1]);
                    (w, s)
                }
                (None, _) => {
                    let (d, s) = self
                        .quarter_ray(ordinal)
                        .ok_or("RAY_OUTSIDE_THE_QUARTER_TURN_SET")?;
                    (covector(g, &d), s)
                }
                _ => return Err("RAY_BOUND_TWICE"),
            };
            let (plain, law) = read_law(&w, &s, point).ok_or("DEGENERATE_SUPPORT_VECTOR")?;
            let (a, b, q) = integer_normal(&law);
            supports.push(FanSupport {
                a,
                b,
                q,
                rescaled: !plain,
            });
        }
        Ok(supports)
    }
}

/// A support of `arrival_supports_text`: `(a, b, q numerator, q denominator, rescaled)` in decimal text.
pub type SupportText = (String, String, String, String, bool);

impl ResidentFan {
    /// `synthetic_principal` on decimal text operands (`gram` row-major, the two normals, a face normal's tangent square).
    pub fn synthetic_principal_text(
        gram: &[(String, String)],
        owner: i8,
        normals: &[[(String, String); 2]; 2],
        tangent_squared: &[Option<(String, String)>; 2],
        count: i32,
        orientation: i8,
    ) -> std::result::Result<ResidentFan, (&'static str, String)> {
        let invalid = || {
            (
                "INVALID_OPERANDS",
                "a synthetic fan operand is not a rational".to_owned(),
            )
        };
        let read = |(n, d): &(String, String)| ratio(n, d).ok_or_else(invalid);
        let gram = <&[_; 4]>::try_from(gram).map_err(|_| invalid())?;
        let gram = [
            read(&gram[0])?,
            read(&gram[1])?,
            read(&gram[2])?,
            read(&gram[3])?,
        ];
        let normal = |pair: &[(String, String); 2]| -> std::result::Result<[Rat; 2], (&'static str, String)> { Ok([read(&pair[0])?, read(&pair[1])?]) };
        let tangent = |value: &Option<(String, String)>| value.as_ref().map(read).transpose();
        ResidentFan::synthetic_principal(
            gram,
            owner,
            [normal(&normals[0])?, normal(&normals[1])?],
            [tangent(&tangent_squared[0])?, tangent(&tangent_squared[1])?],
            count,
            orientation,
        )
    }

    /// `turn_witness` with `cos^2` as decimal text.
    pub fn turn_witness_text(&self) -> Option<(i8, String, String)> {
        self.turn_witness()
            .map(|(sign, c2)| (sign, c2.numer().to_string(), c2.denom().to_string()))
    }

    /// `arrival_supports` on decimal text operands; an operand that does not parse is a named deferral.
    pub fn arrival_supports_text(
        &self,
        point: &[(String, String)],
        inverse: &[(String, String)],
        bound: &[(i32, String, String)],
    ) -> std::result::Result<Vec<SupportText>, &'static str> {
        let read = |(n, d): &(String, String)| ratio(n, d).ok_or("INVALID_RATIONAL");
        let integer = |text: &String| text.parse::<BigInt>().map_err(|_| "INVALID_INTEGER");
        let (Ok(point), Ok(inverse)) = (<&[_; 2]>::try_from(point), <&[_; 4]>::try_from(inverse))
        else {
            return Err("INVALID_OPERANDS");
        };
        let point = [read(&point[0])?, read(&point[1])?];
        let inverse = [
            read(&inverse[0])?,
            read(&inverse[1])?,
            read(&inverse[2])?,
            read(&inverse[3])?,
        ];
        let bound = bound
            .iter()
            .map(|(ordinal, x, y)| Ok((*ordinal, [integer(x)?, integer(y)?])))
            .collect::<std::result::Result<Vec<_>, &'static str>>()?;
        Ok(self
            .arrival_supports(&point, &inverse, &bound)?
            .into_iter()
            .map(|s| {
                (
                    s.a.to_string(),
                    s.b.to_string(),
                    s.q.numer().to_string(),
                    s.q.denom().to_string(),
                    s.rescaled,
                )
            })
            .collect())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::supports::{fan::FanExact, Unit};

    fn unit(v: [Rat; 2], g: &[Rat; 4]) -> Unit {
        let c = covector(g, &v);
        let squared = &c[0] * &v[0] + &c[1] * &v[1];
        Unit { vector: v, squared }
    }

    /// An isotropic chart `G = 4 I`, incoming normal `(1, 0)`, CCW owner: `l = J G v = (0, 4)`, `det G = 16`.
    fn canonical_fan(count: usize, canonical: Rat, orientation: i8) -> ResidentFan {
        let gram = [r(4, 1), r(0, 1), r(0, 1), r(4, 1)];
        let incoming = unit([r(1, 1), r(0, 1)], &gram);
        let left = unit([r(0, 1), r(4, 1)], &gram);
        let left_ratio = &left.squared / &incoming.squared;
        let turns: Vec<Rat> = (1..=count)
            .map(|k| Rat::new((k as i64).into(), (count as i64 + 1).into()) * &canonical)
            .collect();
        let fan = AngularFan::for_tests(
            "canonical",
            orientation,
            incoming.clone(),
            incoming,
            Some(left),
            FanExact {
                cosine_squared: Some(r(0, 1)),
                turns,
                left_ratio: Some(left_ratio),
                ..FanExact::default()
            },
        );
        ResidentFan {
            fan,
            gram,
            owner: 1,
        }
    }

    #[test]
    fn a_quarter_turn_ray_is_one_radical() {
        let fan = canonical_fan(1, r(1, 2), 1);
        // the eighth turn: (v + l / 4) / sqrt(2 q_v) = (1, 1) / sqrt(8)
        let (d, s) = fan.quarter_ray(1).unwrap();
        assert_eq!(d, [r(1, 1), r(1, 1)]);
        assert_eq!(s, r(8, 1));
        let fan = canonical_fan(2, r(3, 4), 1);
        let (d, s) = fan.quarter_ray(2).unwrap();
        assert_eq!((d, s), ([r(0, 1), r(4, 1)], r(64, 1)));
        // a third of a turn is outside the set
        assert!(canonical_fan(1, r(2, 3), 1).quarter_ray(1).is_none());
    }

    #[test]
    fn canonical_sectors_and_rotations_are_read_exactly() {
        let fan = canonical_fan(1, r(1, 2), 1);
        assert_eq!(fan.sectors_hold(4), Some(true));
        assert_eq!(fan.sectors_hold(3), Some(true));
        assert_eq!(fan.sectors_hold(5), Some(false));
        assert_eq!(fan.rotation_holds(1, 4), Some(true));
        assert_eq!(fan.rotation_holds(-1, 4), None);
        assert_eq!(fan.rotation_holds(1, 3), None);
        assert_eq!(canonical_fan(1, r(2, 3), 1).sectors_hold(4), None);
        let clockwise = canonical_fan(2, r(3, 4), -1);
        assert_eq!(clockwise.rotation_holds(-1, 4), Some(true));
        assert_eq!(clockwise.rotation_holds(1, 4), None);
    }

    #[test]
    fn a_rotation_is_exact_only_on_uniform_turns() {
        // ROTATION_HOLDS_EXACT_V1: the second ray is not two steps of pi/4 from the incoming one, so the identity does not hold
        let mut fan = canonical_fan(2, r(3, 4), 1);
        fan.fan.exact.turns = vec![r(1, 4), r(3, 4)];
        assert_eq!(fan.rotation_holds(1, 4), None);
        // an anisotropic chart: `G J G = det(G) J`, which makes the answer `expected == orientation`, holds for any symmetric G
        let g = [r(4, 1), r(1, 1), r(1, 1), r(2, 1)];
        let det = &g[0] * &g[3] - &g[1] * &g[2];
        let v = [r(3, 1), r(-5, 1)];
        let c = covector(&g, &v);
        let left = [-c[1].clone(), c[0].clone()];
        assert_eq!(covector(&g, &left), [-(&det * &v[1]), &det * &v[0]]);
    }

    #[test]
    fn an_unbound_eighth_turn_reads_as_its_radical() {
        let fan = canonical_fan(1, r(1, 2), 1);
        let inverse = [r(1, 4), r(0, 1), r(0, 1), r(1, 4)];
        let supports = fan
            .arrival_supports(&[r(1, 1), r(2, 1)], &inverse, &[])
            .unwrap();
        // covector G (1, 1) / sqrt(8) = (4, 4) / sqrt(8): rescaled by 4, (1, 1), q = 8 / 16.
        assert_eq!(supports.len(), 1);
        let s = &supports[0];
        assert_eq!(
            (s.a.clone(), s.b.clone(), s.q.clone(), s.rescaled),
            (BigInt::from(1), BigInt::from(1), r(1, 2), true)
        );
        let bound = [(1, [BigInt::from(3), BigInt::from(4)])];
        let supports = fan
            .arrival_supports(&[r(0, 1), r(0, 1)], &inverse, &bound)
            .unwrap();
        // w = (3, 4), s = 25 / 4: plain, (3, 4) / (5/2) on integers is (3, 4) with q = 4 / 25 * 25 / 4 ... scaled
        assert!(!supports[0].rescaled);
        assert_eq!(
            (supports[0].a.clone(), supports[0].b.clone()),
            (BigInt::from(3), BigInt::from(4))
        );
        assert_eq!(
            fan.arrival_supports(
                &[r(0, 1), r(0, 1)],
                &[r(1, 1), r(0, 1), r(0, 1), r(1, 1)],
                &[]
            )
            .err(),
            Some("INVERSE_GRAM_MISMATCH")
        );
    }

    #[test]
    fn rationality_is_answered_in_the_reference_order() {
        // the eighth turn of an isotropic chart is (1, 1): rational
        assert_eq!(canonical_fan(1, r(1, 2), 1).rays_rational(), Some(true));
        // pi/3 with det G = 16: tan^2 / det G = 3/16 is not a square
        assert_eq!(canonical_fan(1, r(2, 3), 1).rays_rational(), Some(false));
    }
}
