//! OPPOSITION_FACTS_ON_WIRE_V1: the judge of the offset normals' opposition (`offset_normal._judge_opposition` with `opposition_bound`), its
//! counters (`opposition_totals`) and its note (`opposition_note`), at the offset the tick judges at, over the facts the wire carries
//! ([`OpposedTriangle`]: the first opposing vertex, the worst cosine and the floor of each triangle the judge reaches, in its order).
//!
//! The judge runs at `min(request's offset, reference)` as `domain._lift_of` does: the triangles in order; one without a bound refuses, one
//! whose depth bound `offset * reach / floor` is beyond the tolerance (the EXACT comparison `offset * reach <= tolerance * floor` of the two
//! binary64 as fractions) refuses with that depth, the others are tolerated and recorded. Every number is the reference's binary64 arithmetic
//! in its order; every text is the reference's format (`.6g`, `g`, `.9g`, `.0f`).

use cftuv_core::num::{self, IBig, UBig};
use cftuv_core::pyfloat::rat_to_f64;
use cftuv_core::rat::Rat;
use cftuv_prepared::OpposedTriangle;

use crate::covered::{format_g, format_g6};

/// `OFFSET_OPPOSITION_DEPTH_TOLERANCE` (metres, `SURFACE_OFFSET_OPPOSITION_DEPTH_V1`).
pub const TOLERANCE: (u32, u32) = (1, 10_000);
/// `MaterializationOutcome.SURFACE_OFFSET_NORMAL_OPPOSES_TRIANGLE`: the judge's refusal.
pub const OPPOSES: &str = "SURFACE_OFFSET_NORMAL_OPPOSES_TRIANGLE";
/// `offset_normal.OPPOSITION_TOLERATED`, `OPPOSITION_WORST_DEPTH` (`opposition_totals`).
pub const COUNTERS: [&str; 2] = ["MATERIALIZE_OFFSET_OPPOSITIONS_TOLERATED", "MATERIALIZE_OFFSET_OPPOSITION_WORST_DEPTH_NANOMETRES"];

/// `OppositionV1`: a tolerated opposition at the judged offset.
#[derive(Debug, Clone, PartialEq)]
pub struct Tolerated {
    pub triangle: String,
    pub vertex: String,
    pub cosine: f64,
    pub depth: f64,
}

/// The tolerated oppositions and the offset they were judged at.
#[derive(Debug, Clone, PartialEq)]
pub struct Judged {
    pub tolerated: Vec<Tolerated>,
    /// The offset (metres) the depth was judged at.
    pub offset: Rat,
    /// The offset is the reference's (`_offset_name`: `reference`, else `request's`).
    pub reference: bool,
}

/// What the judge answers: every opposition tolerated, or the refusal's detail.
#[derive(Debug, Clone, PartialEq)]
pub enum Verdict {
    Tolerated(Judged),
    Refused(String),
}

/// The exact rational of a finite binary64 (`Fraction(x)`); `None` for a value that is not finite.
pub fn exact(value: f64) -> Option<Rat> {
    if !value.is_finite() {
        return None;
    }
    let bits = value.to_bits();
    let negative = bits >> 63 == 1;
    let biased = ((bits >> 52) & 0x7ff) as i64;
    let fraction = bits & ((1u64 << 52) - 1);
    let (mantissa, exponent) = if biased == 0 { (fraction, -1074) } else { (fraction | (1u64 << 52), biased - 1075) };
    let magnitude = UBig::from(mantissa);
    Some(if exponent >= 0 {
        Rat::from_int(num::from_sign_magnitude(negative, magnitude << (exponent as usize)))
    } else {
        Rat::reduced(num::from_sign_magnitude(negative, magnitude), UBig::ONE << ((-exponent) as usize))
    })
}

fn tolerance() -> Rat {
    Rat::reduced(IBig::from(TOLERANCE.0), UBig::from(TOLERANCE.1))
}

/// `float(OFFSET_OPPOSITION_DEPTH_TOLERANCE)`.
fn tolerance_float() -> f64 {
    f64::from(TOLERANCE.0) / f64::from(TOLERANCE.1)
}

fn offset_name(reference: bool) -> &'static str {
    if reference {
        "reference"
    } else {
        "request's"
    }
}

/// `_judge_opposition` over every triangle the judge reaches, at `offset` (`reference`: the offset is `OFFSET_REFERENCE_METRES`). `Err` - a
/// number the reference would not reach as the wire says (a value that is not finite, an offset beyond binary64): the caller declines.
pub fn judge(opposed: &[OpposedTriangle], offset: &Rat, reference: bool) -> Result<Verdict, String> {
    let metres = rat_to_f64(offset).map_err(|_| "the judged offset has no binary64".to_owned())?;
    let scale = tolerance();
    let mut tolerated = Vec::new();
    for item in opposed {
        let Some(floor) = item.floor else {
            return Ok(Verdict::Refused(format!("the offset normal of vertex {} opposes the normal of its triangle {}", item.vertex, item.triangle)));
        };
        // `max(0.0, -worst)`: the first of equal values, so a zero (of either sign) is the positive zero
        let reach = if -item.worst > 0.0 { -item.worst } else { 0.0 };
        let (Some(exact_reach), Some(exact_floor)) = (exact(reach), exact(floor)) else {
            return Err(format!("the opposition of the triangle {} is not finite", item.triangle));
        };
        let within = offset.mul(&exact_reach) <= scale.mul(&exact_floor);
        let depth = metres * reach / floor;
        if !within {
            return Ok(Verdict::Refused(format!(
                "the offset normal of vertex {} opposes the normal of its triangle {} (depth bound {} m at the {} offset {} m against the tolerance {} m)",
                item.vertex,
                item.triangle,
                format_g6(depth),
                offset_name(reference),
                format_g6(metres),
                format_g6(tolerance_float()),
            )));
        }
        tolerated.push(Tolerated { triangle: item.triangle.to_string(), vertex: item.vertex.to_string(), cosine: item.worst, depth });
    }
    Ok(Verdict::Tolerated(Judged { tolerated, offset: offset.clone(), reference }))
}

impl Judged {
    /// `opposition_totals`: the count and the worst depth in nanometres (`math.ceil`), none when nothing was tolerated.
    pub fn counters(&self) -> Vec<(String, i64)> {
        if self.tolerated.is_empty() {
            return Vec::new();
        }
        let worst = self.tolerated.iter().map(|item| item.depth).fold(f64::NEG_INFINITY, f64::max);
        vec![(COUNTERS[0].to_owned(), self.tolerated.len() as i64), (COUNTERS[1].to_owned(), (worst * 1e9).ceil() as i64)]
    }

    /// `opposition_note`: the worst by `(depth, triangle)` (the first of equals), empty when nothing was tolerated.
    pub fn note(&self) -> Result<String, String> {
        let Some(first) = self.tolerated.first() else {
            return Ok(String::new());
        };
        let mut worst = first;
        for item in &self.tolerated[1..] {
            let order = item.depth.partial_cmp(&worst.depth).ok_or_else(|| "a tolerated depth that is not a number".to_owned())?;
            if order.then_with(|| item.triangle.cmp(&worst.triangle)) == std::cmp::Ordering::Greater {
                worst = item;
            }
        }
        let metres = rat_to_f64(&self.offset).map_err(|_| "the judged offset has no binary64".to_owned())?;
        Ok(format!(
            "{} source triangles tolerated: the vertex offset normal opposes the triangle at a corner, so the offset surface dips below its plane by \
             offset * |cosine|; worst depth {:.0} nm at the {} offset {} m (triangle {}, vertex {}, cosine {}; depth scales linearly with the host \
             offset), within the tolerance {} m",
            self.tolerated.len(),
            worst.depth * 1e9,
            offset_name(self.reference),
            format_g6(metres),
            worst.triangle,
            worst.vertex,
            format_g(worst.cosine, 9),
            format_g6(tolerance_float()),
        ))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn opposed(triangle: &str, worst: f64, floor: Option<f64>) -> OpposedTriangle {
        OpposedTriangle { triangle: triangle.into(), vertex: format!("v:{triangle}").into(), worst, floor }
    }

    fn rat(numerator: i64, denominator: u64) -> Rat {
        Rat::reduced(IBig::from(numerator), UBig::from(denominator))
    }

    #[test]
    fn a_binary64_is_its_exact_fraction() {
        assert_eq!(exact(0.5), Some(rat(1, 2)));
        assert_eq!(exact(-3.0), Some(rat(-3, 1)));
        assert_eq!(exact(0.1), Some(Rat::reduced(IBig::from(3602879701896397i64), UBig::ONE << 55)));
        assert_eq!(exact(-0.0), Some(Rat::zero()));
        assert_eq!(exact(f64::from_bits(1)), Some(Rat::reduced(IBig::ONE, UBig::ONE << 1074)));
        assert_eq!(exact(2f64.powi(60)), Some(Rat::from_int(IBig::ONE << 60)));
        assert_eq!(exact(f64::NAN), None);
        assert_eq!(exact(f64::INFINITY), None);
    }

    /// The tolerance compares exactly: at the offset where `offset * reach == tolerance * floor` the opposition is tolerated, a hair above it is
    /// refused with its depth; a triangle without a bound refuses at every offset; the judge stops at the first refusal.
    #[test]
    fn the_judge_tolerates_up_to_the_exact_bound_and_refuses_by_name() {
        let at = rat(1, 200);
        let facts = [opposed("t:1", -0.25, Some(0.5)), opposed("t:2", -0.0, Some(0.75))];
        let Verdict::Tolerated(judged) = judge(&facts[..1], &rat(1, 5000), false).unwrap() else { panic!("tolerated at the bound") };
        assert_eq!(judged.tolerated[0].depth, 0.0002 * 0.25 / 0.5);
        let refused = judge(&facts, &at, false).unwrap();
        assert_eq!(
            refused,
            Verdict::Refused(
                "the offset normal of vertex v:t:1 opposes the normal of its triangle t:1 (depth bound 0.0025 m at the request's offset 0.005 m against \
                 the tolerance 0.0001 m)"
                    .to_owned()
            )
        );
        let Verdict::Tolerated(judged) = judge(&facts[1..], &rat(1, 50), true).unwrap() else { panic!("a zero reach is within") };
        assert_eq!((judged.tolerated[0].depth.to_bits(), judged.counters()), (0.0f64.to_bits(), vec![(COUNTERS[0].to_owned(), 1), (COUNTERS[1].to_owned(), 0)]));
        let unbounded = judge(&[opposed("t:0", -0.5, None)], &at, false).unwrap();
        assert_eq!(unbounded, Verdict::Refused("the offset normal of vertex v:t:0 opposes the normal of its triangle t:0".to_owned()));
        assert!(judge(&[opposed("t:0", -0.5, Some(f64::INFINITY))], &at, false).is_err());
    }

    #[test]
    fn the_note_names_the_worst_by_depth_then_triangle() {
        let judged = Judged {
            tolerated: vec![
                Tolerated { triangle: "t:2".into(), vertex: "v:2".into(), cosine: -3.08e-4, depth: 2f64.powi(-22) },
                Tolerated { triangle: "t:9".into(), vertex: "v:9".into(), cosine: -1e-5, depth: 2f64.powi(-22) },
                Tolerated { triangle: "t:1".into(), vertex: "v:1".into(), cosine: -0.5, depth: 2f64.powi(-23) },
            ],
            offset: rat(1, 200),
            reference: false,
        };
        assert_eq!(
            judged.note().unwrap(),
            "3 source triangles tolerated: the vertex offset normal opposes the triangle at a corner, so the offset surface dips below its plane by \
             offset * |cosine|; worst depth 238 nm at the request's offset 0.005 m (triangle t:9, vertex v:9, cosine -1e-05; depth scales linearly \
             with the host offset), within the tolerance 0.0001 m"
        );
        // 2^-22 m is 238.4185791015625 nm exactly: the note rounds it, the counter takes its ceiling
        assert_eq!(judged.counters(), vec![(COUNTERS[0].to_owned(), 3), (COUNTERS[1].to_owned(), 239)]);
        assert_eq!(Judged { tolerated: Vec::new(), offset: rat(1, 50), reference: true }.note().unwrap(), "");
        // `.9g` of CPython: nine significant digits, the fixed form for exponents in [-4, 9)
        let shown: Vec<String> = [-0.12345678912, 123456789012.0, 0.9999999996, -3.08e-4].iter().map(|value| format_g(*value, 9)).collect();
        assert_eq!(shown, ["-0.123456789", "1.23456789e+11", "1", "-0.000308"]);
    }
}
