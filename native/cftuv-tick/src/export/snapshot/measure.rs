//! The host encloses phi/pi outwards to 28 significant digits, then subtracts one.
//! Guess the two adjacent decimal grid points and prove both bounds on the exact supports.
use super::{angular::unavailable, Result};
use cftuv_angular::Reflex;
use cftuv_core::{
    num::{isqrt, magnitude, IBig, UBig},
    rat::Rat,
};
use cftuv_domain_topology::{Angle, Endpoint};
use cftuv_snapshot::enclosure::cos_pi_enclosure;
use std::{cmp::Ordering, sync::OnceLock};

const BITS: usize = 192;

fn atan(x: &IBig) -> IBig {
    let square = (x * x) >> BITS;
    let mut power = x.clone();
    let mut sum = IBig::ZERO;
    let mut denominator = 1;
    while !power.is_zero() {
        sum += &power / IBig::from(denominator);
        power = -((power * &square) >> BITS);
        denominator += 2;
    }
    sum
}

fn pi() -> &'static IBig {
    static PI: OnceLock<IBig> = OnceLock::new();
    PI.get_or_init(|| {
        let unit = IBig::ONE << BITS;
        atan(&(&unit / IBig::from(5))) * IBig::from(16)
            - atan(&(&unit / IBig::from(239))) * IBig::from(4)
    })
}

/// The angle is in (0, pi). Fold into the first octant so the series only sees |x| <= 1/2.
fn candidate(sine_sq: &Rat, cosine_sq: &Rat, negative: bool) -> IBig {
    let inverse = sine_sq > cosine_sq;
    let (small, large) = if inverse {
        (cosine_sq, sine_sq)
    } else {
        (sine_sq, cosine_sq)
    };
    let q = small.div(large).expect("positive squared magnitude");
    let t = IBig::from(isqrt(
        &((magnitude(q.numerator()) << (2 * BITS)) / q.denominator()),
    ));
    let unit = IBig::ONE << BITS;
    let pi = pi();
    let mut angle = if t > (&unit >> 1usize) {
        (pi >> 2usize) - atan(&(((&unit - &t) << BITS) / (&unit + &t)))
    } else {
        atan(&t)
    };
    if inverse {
        angle = (pi >> 1usize) - angle;
    }
    if negative {
        pi - angle
    } else {
        angle
    }
}

pub(super) fn pair(q: &Rat) -> [String; 2] {
    [q.numerator().to_string(), q.denominator().to_string()]
}

fn interval(a: &Rat, b: &Rat) -> Angle {
    Angle {
        lower: pair(a),
        upper: pair(b),
        lower_kind: Endpoint::Closed,
        upper_kind: Endpoint::Closed,
    }
}

pub(super) fn certify(r: &Reflex) -> Result<Angle> {
    let norm = r.norm_left.mul(&r.norm_right);
    let cos2 = r.dot.mul(&r.dot);
    let sin2 = norm.sub(&cos2);
    if sin2.signum() <= 0
        || r.owner_cross.signum() != r.turn_orientation
        || sin2 != r.owner_cross.mul(&r.owner_cross).mul(&r.gram_det)
    {
        return Err(unavailable(
            "affine supports do not realize the oriented owner-sector turn",
        ));
    }
    // The only finite decimal turns with rational squared cosine in (0, pi).
    if r.dot.is_zero() || cos2 == sin2 {
        let n = match r.dot.signum() {
            1 => 1,
            0 => 2,
            _ => 3,
        };
        let q = Rat::reduced(n.into(), 4u32.into());
        return Ok(interval(&q, &q));
    }
    let scale = UBig::from(10u32).pow(27);
    let units = candidate(&sin2, &cos2, r.dot.signum() < 0) * IBig::from(scale.clone()) / pi();
    let lo = Rat::reduced(units.clone(), scale.clone());
    let hi = Rat::reduced(units + IBig::ONE, scale);
    if lo.signum() <= 0 || hi >= Rat::one() {
        return Err(unavailable(
            "canonical phi enclosure does not prove pi < phi < 2*pi",
        ));
    }
    // cos is decreasing here. Compare dot / sqrt(norm) with the more restrictive end of
    // each certified cosine box, squaring only after accounting for the signs.
    let compare = |q: Rat| {
        r.dot.signum().cmp(&q.signum()).then_with(|| {
            let magnitude = cos2.cmp(&q.mul(&q).mul(&norm));
            if q.signum() < 0 {
                magnitude.reverse()
            } else {
                magnitude
            }
        })
    };
    if compare(cos_pi_enclosure(lo.numerator(), lo.denominator()).0) != Ordering::Less
        || compare(cos_pi_enclosure(hi.numerator(), hi.denominator()).1) != Ordering::Greater
    {
        return Err(unavailable(
            "angular ratio has no certified interval enclosure",
        ));
    }
    Ok(interval(&lo, &hi))
}
