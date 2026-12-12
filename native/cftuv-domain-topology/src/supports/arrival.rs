//! Arrival laws of the strip supports and of the bound fan rays, read on the resident charts (ARRIVAL_LAWS_NATIVE_V1).
//!
//! The reference (`wavefront.conveyor._arrival_laws` and `_one_fan` over `interactions.arrival._density_support_line`) writes
//! the law `n·p = c + t·s` of a G-unit support normal in SymPy and reads it back in exact fractions: as it is when all four
//! numbers are `Rational`, else divided by the absolute value of the first non-zero covector component.
//!
//! WHY THE STRUCTURE IS THE VALUE HERE. A strip support's unit normal is `v / sqrt(q)` with a rational `v` and `q = v·G·v`;
//! a bound fan ray is `G^-1 w / sqrt(s)` with a primitive integer covector `w` and `s = w·G^-1·w`. In both cases every
//! number of the law is a rational multiple of ONE SymPy radical (`sqrt(q)` or `sqrt(s)`), so SymPy's term collection is
//! exact: the law is plain exactly when the radicand is a rational square, and otherwise the rescaled record is
//! `w / |w_i|`, `(w·p) / |w_i|`, `s / w_i^2` for the covector direction `w` (`G v` for a strip) and its first non-zero `i`.
//! Rays of a principal or canonical fan are sums of different radicals; they are not read here (`DEFER`).
use super::{covector, PreparedSupports, WireRatio};
use crate::{chart::ratio, invalid, Result};
use num_bigint::BigInt;
use num_integer::Integer;
use num_rational::BigRational as Rat;
use num_traits::{One, Signed, Zero};
use serde::{Deserialize, Serialize};
use serde_json::json;

type Vector = [Rat; 2];

fn wire(v: &Rat) -> WireRatio {
    [v.numer().to_string(), v.denom().to_string()]
}

/// `Some(r)` with `r >= 0` and `r^2 = value` when `value` is the square of a rational.
pub(super) fn rational_sqrt(value: &Rat) -> Option<Rat> {
    if value.is_negative() {
        return None;
    }
    let root = |n: &BigInt| {
        let r = n.sqrt();
        (&r * &r == *n).then_some(r)
    };
    Some(Rat::new(root(value.numer())?, root(value.denom())?))
}

/// The reference's record of the law of covector `w / sqrt(s)` through `point`, unit speed: `(plain, [n_x, n_y, c, s^2])`.
pub(super) fn read_law(w: &Vector, s: &Rat, point: &Vector) -> Option<(bool, [Rat; 4])> {
    if !s.is_positive() || (w[0].is_zero() && w[1].is_zero()) {
        return None;
    }
    let along = &w[0] * &point[0] + &w[1] * &point[1];
    if let Some(root) = rational_sqrt(s) {
        return Some((
            true,
            [&w[0] / &root, &w[1] / &root, along / &root, Rat::one()],
        ));
    }
    // `_positive_common_factor`: the first component whose exact sign is non-zero, made positive.
    let first = if w[0].is_zero() { &w[1] } else { &w[0] };
    let scale = first.abs();
    let law = [
        &w[0] / &scale,
        &w[1] / &scale,
        along / &scale,
        s / (first * first),
    ];
    Some((false, law))
}

/// `conveyor._integer_normal`: the law's normal on integers, `(a, b)` primitive, and `q` scaled by the same factor squared.
pub(super) fn integer_normal(law: &[Rat; 4]) -> (BigInt, BigInt, Rat) {
    let (dx, dy) = (law[0].denom(), law[1].denom());
    let scale = dx * dy / dx.gcd(dy);
    let a = (&law[0] * Rat::from_integer(scale.clone())).to_integer();
    let b = (&law[1] * Rat::from_integer(scale.clone())).to_integer();
    let mut common = a.abs().gcd(&b.abs());
    if common.is_zero() {
        common = BigInt::one();
    }
    let factor = Rat::new(scale, common.clone());
    (&a / &common, &b / &common, &law[3] * &factor * &factor)
}

#[derive(Serialize)]
struct StripLaw {
    plain: bool,
    law: [WireRatio; 4],
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct FanFacts {
    count: i32,
    point: [WireRatio; 2],
    inverse_gram: [WireRatio; 4],
    bound: Vec<(i32, [i64; 2])>,
}

impl PreparedSupports {
    /// Retain the exact ray arithmetic through the final conversion to a polygon support.
    pub fn fan_arrival(
        &self,
        fan: &super::ResidentFan,
        name: &str,
        vertex: &str,
        inverse: &[cftuv_core::rat::Rat; 4],
        bound: &[(i32, [BigInt; 2])],
    ) -> std::result::Result<crate::ArrivalFan, &'static str> {
        let (_, binding) = self.geometry.support_inputs()?;
        let point = binding
            .chart
            .point(vertex)
            .map_err(|_| "ANGULAR_ANCHOR_MISSING")?;
        let mut supports =
            fan.arrival_supports(point, &inverse.each_ref().map(crate::binding::big), bound)?;
        if self.facts.orientation_sign < 0 {
            supports.reverse();
        }
        Ok(crate::ArrivalFan {
            name: name.into(),
            point: point.clone(),
            supports,
        })
    }

    /// Arrival laws in envelope-spec order, with extents for partial line classes.
    pub fn strip_arrivals(&self, strips: &[crate::AlphaSpec]) -> Result<Vec<crate::ArrivalLaw>> {
        let (_, binding) = self.geometry.support_inputs().map_err(invalid)?;
        let mut laws = Vec::new();
        for spec in strips {
            for row in self.rows(&spec.use_id, false)? {
                let start = binding.chart.point(&row.chart_start)?;
                let end = binding.chart.point(&row.chart_end)?;
                let w = covector(&binding.gram, &row.normal.vector);
                let (plain, [x, y, c, speed]) = read_law(&w, &row.normal.squared, start)
                    .ok_or_else(|| invalid("degenerate strip support normal"))?;
                let ratio = speed / (&x * &x + &y * &y);
                laws.push(crate::ArrivalLaw {
                    name: spec.spec.clone(),
                    n: [x, y],
                    c,
                    ratio,
                    span: Some([start.clone(), end.clone()]),
                    rescaled: !plain,
                });
            }
        }
        Ok(laws)
    }

    fn strip_rows(&self, use_id: &str, source: bool) -> Result<Vec<StripLaw>> {
        let (_, binding) = self.geometry.support_inputs().map_err(invalid)?;
        let chart = if source {
            &binding.source
        } else {
            &binding.chart
        };
        let rows = self.rows(use_id, source)?;
        rows.iter()
            .map(|row| {
                let start = chart.point(&row.chart_start)?;
                let w = covector(&binding.gram, &row.normal.vector);
                let (plain, law) = read_law(&w, &row.normal.squared, start)
                    .ok_or_else(|| invalid("degenerate strip support normal"))?;
                Ok(StripLaw {
                    plain,
                    law: law.each_ref().map(wire),
                })
            })
            .collect()
    }

    /// The strip arrival law of every support segment of one ChainUse, in the order of `segments`.
    pub fn strip_laws(&self, use_id: &str, source: bool) -> std::result::Result<Vec<u8>, String> {
        let value = match self.strip_rows(use_id, source) {
            Ok(laws) => json!({"outcome":"EXACT","laws":laws}),
            Err(f) => json!({"outcome":"REFUSED","code":f.outcome,"detail":f.detail}),
        };
        serde_json::to_vec(&value).map_err(|e| e.to_string())
    }

    /// `strip_laws` as typed rows `(plain, [n_x, n_y, c, s^2] as numerator/denominator text)`, or the refusal code and detail.
    #[allow(clippy::type_complexity)]
    pub fn strip_law_rows(
        &self,
        use_id: &str,
        source: bool,
    ) -> std::result::Result<Vec<(bool, [String; 8])>, (&'static str, String)> {
        let laws = self
            .strip_rows(use_id, source)
            .map_err(|f| (f.outcome, f.detail))?;
        Ok(laws
            .into_iter()
            .map(
                |StripLaw {
                     plain,
                     law: [[a, b], [c, d], [e, f], [g, h]],
                 }| (plain, [a, b, c, d, e, f, g, h]),
            )
            .collect())
    }

    fn fan_supports(
        &self,
        facts: &FanFacts,
    ) -> std::result::Result<Vec<serde_json::Value>, &'static str> {
        let (_, binding) = self
            .geometry
            .support_inputs()
            .map_err(|_| "NO_RESIDENT_CHART")?;
        let read = |w: &WireRatio| ratio(&w[0], &w[1]).ok_or("INVALID_RATIONAL");
        let point = [read(&facts.point[0])?, read(&facts.point[1])?];
        let inverse = [
            read(&facts.inverse_gram[0])?,
            read(&facts.inverse_gram[1])?,
            read(&facts.inverse_gram[2])?,
            read(&facts.inverse_gram[3])?,
        ];
        let g = &binding.gram;
        // The reference normalizes with the declared inverse; it is used only where it is the inverse of the resident Gram.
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
        let mut supports = Vec::new();
        for ordinal in 1..=facts.count {
            let mut bound = facts.bound.iter().filter(|(o, _)| *o == ordinal);
            let (Some((_, [x, y])), None) = (bound.next(), bound.next()) else {
                return Err("RAY_IS_NOT_BOUND");
            };
            let w: Vector = [
                Rat::from_integer((*x).into()),
                Rat::from_integer((*y).into()),
            ];
            let s = &w[0] * (&inverse[0] * &w[0] + &inverse[1] * &w[1])
                + &w[1] * (&inverse[2] * &w[0] + &inverse[3] * &w[1]);
            let (plain, law) = read_law(&w, &s, &point).ok_or("DEGENERATE_BOUND_VECTOR")?;
            let (a, b, q) = integer_normal(&law);
            supports.push(
                json!({"a": a.to_string(), "b": b.to_string(), "q": wire(&q), "rescaled": !plain}),
            );
        }
        Ok(supports)
    }

    /// The integer supports of one fan whose hidden rays are all bound integer covectors: `EXACT`, or `DEFER` and why.
    pub fn fan_laws(&self, packet: &[u8]) -> std::result::Result<Vec<u8>, String> {
        let facts: FanFacts =
            serde_json::from_slice(packet).map_err(|e| format!("invalid fan law facts: {e}"))?;
        let value = match self.fan_supports(&facts) {
            Ok(supports) => json!({"outcome": "EXACT", "supports": supports}),
            Err(why) => json!({"outcome": "DEFER", "why": why}),
        };
        serde_json::to_vec(&value).map_err(|e| e.to_string())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn r(n: i64, d: i64) -> Rat {
        Rat::new(n.into(), d.into())
    }

    #[test]
    fn a_square_radicand_is_read_as_is() {
        // w = (3, 4), s = 25: the covector (3/5, 4/5) and its constant at (1, 2) are rational.
        let (plain, law) = read_law(&[r(3, 1), r(4, 1)], &r(25, 1), &[r(1, 1), r(2, 1)]).unwrap();
        assert!(plain);
        assert_eq!(law, [r(3, 5), r(4, 5), r(11, 5), r(1, 1)]);
    }

    #[test]
    fn another_radicand_is_divided_by_the_first_non_zero_component() {
        let (plain, law) = read_law(&[r(-2, 1), r(1, 3)], &r(2, 1), &[r(1, 2), r(3, 1)]).unwrap();
        assert!(!plain);
        assert_eq!(law, [r(-1, 1), r(1, 6), r(0, 1), r(1, 2)]);
        let (_, law) = read_law(&[r(0, 1), r(-3, 1)], &r(5, 1), &[r(1, 1), r(1, 1)]).unwrap();
        assert_eq!(law, [r(0, 1), r(-1, 1), r(-1, 1), r(5, 9)]);
    }

    #[test]
    fn the_integer_normal_is_primitive_and_scales_q_by_the_square() {
        let (a, b, q) = integer_normal(&[r(-1, 2), r(3, 4), r(0, 1), r(5, 1)]);
        assert_eq!((a, b, q), (BigInt::from(-2), BigInt::from(3), r(80, 1)));
        let (a, b, q) = integer_normal(&[r(0, 1), r(-1, 1), r(0, 1), r(5, 9)]);
        assert_eq!((a, b, q), (BigInt::from(0), BigInt::from(-1), r(5, 9)));
    }

    #[test]
    fn degenerate_laws_are_not_read() {
        assert!(read_law(&[r(0, 1), r(0, 1)], &r(1, 1), &[r(0, 1), r(0, 1)]).is_none());
        assert!(read_law(&[r(1, 1), r(0, 1)], &r(0, 1), &[r(0, 1), r(0, 1)]).is_none());
    }
}
