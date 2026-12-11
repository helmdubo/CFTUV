//! WALL_CREEP_V1. Walls all move at the same rational normal speed on a retry.
//! The T test reads chart coordinates before snap, the clearance test the lattice polygon.
use super::{Coord, RegionFailure, RetryReport};
use crate::Decline;
use cftuv_core::{
    num::{bit_length, isqrt, magnitude, magnitude_le_bytes, to_sign_le_bytes, UBig},
    rat::Rat,
};
use cftuv_domain_topology::{ArrivalLaw, RegionBridge};
use cftuv_skeleton::polygon::{
    orient2d, unit_speed_squared, Loop, Point, Polygon, COORDINATE_LIMIT,
};
use num_bigint::{BigInt, Sign};
use num_rational::BigRational as Q;
use num_traits::{Signed, ToPrimitive};
use std::collections::BTreeSet;

const CREEP_ROOT_BITS: i64 = 24;
const EPSILON_SHIFT: usize = 20;
const T_NOTCH_MAX_STEP: i64 = 256;

fn ratio(v: &Rat) -> Q {
    let (neg, bytes) = to_sign_le_bytes(v.numerator());
    Q::new_raw(
        BigInt::from_bytes_le(if neg { Sign::Minus } else { Sign::Plus }, &bytes),
        BigInt::from_bytes_le(Sign::Plus, &magnitude_le_bytes(v.denominator())),
    )
}

fn creep_ratio(base: &Rat) -> Rat {
    let n = magnitude(base.numerator());
    let d = base.denominator();
    let (a, b) = (isqrt(&n), isqrt(d));
    let root = if &a * &a == n && &b * &b == *d {
        Rat::reduced(a.into(), b << EPSILON_SHIFT)
    } else {
        let gap = bit_length(&n) as i64 - bit_length(d) as i64;
        let shift = (CREEP_ROOT_BITS - gap.div_euclid(2)).max(0) as usize;
        let r = isqrt(&((n << (2 * shift)) / d));
        Rat::reduced(r.into(), UBig::ONE << (shift + EPSILON_SHIFT))
    };
    root.mul(&root)
}

fn least_source(p: &Polygon) -> Result<Rat, Decline> {
    p.edges()
        .into_iter()
        .filter(|(_, _, q)| !q.is_zero())
        .map(|(a, b, q)| {
            q.div(&unit_speed_squared(a, b))
                .map_err(|_| Decline::Input("WALL_CREEP_ZERO_EDGE".into()))
        })
        .try_fold(None, |min: Option<Rat>, next| {
            let q = next?;
            Ok::<_, Decline>(Some(match min {
                Some(m) => m.min(q),
                None => q,
            }))
        })?
        .ok_or_else(|| Decline::Input("WALL_CREEP_MISSING_SOURCE".into()))
}

fn t_junction(a: &Coord, b: &Coord, c: &Coord) -> bool {
    let (x, y) = (&b[0] - &a[0], &b[1] - &a[1]);
    let (u, v) = (&c[0] - &b[0], &c[1] - &b[1]);
    let dot = &x * &u + &y * &v;
    dot.is_positive() && (&x * &v - &y * &u).abs() * BigInt::from(2) <= dot
}

fn crosses((p, q): (Point, Point), (a, b): (Point, Point)) -> bool {
    let s1 = orient2d(p, q, a);
    let s2 = orient2d(p, q, b);
    let s3 = orient2d(a, b, p);
    let s4 = orient2d(a, b, q);
    if s1 * s2 < 0 && s3 * s4 < 0 {
        return true;
    }
    [(a, p, q, s1), (b, p, q, s2), (p, a, b, s3), (q, a, b, s4)]
        .into_iter()
        .any(|(pt, x, y, s)| {
            s == 0
                && pt != x
                && pt != y
                && (x.0.min(y.0)..=x.0.max(y.0)).contains(&pt.0)
                && (x.1.min(y.1)..=x.1.max(y.1)).contains(&pt.1)
        })
}

fn clear(p: &Polygon, s: Point, notch: Point, e: Point) -> bool {
    p.edges().into_iter().all(|(a, b, _)| {
        (s, e) == (a, b)
            || (e, s) == (a, b)
            || (!crosses((s, notch), (a, b)) && !crosses((notch, e), (a, b)))
    })
}

fn integer_step(x: f64, y: f64) -> (Point, f64) {
    let angle = y.atan2(x);
    let (sin, cos) = angle.sin_cos();
    let mut best = ((0, 0), f64::INFINITY);
    for k in 1..=T_NOTCH_MAX_STEP {
        let step = if cos.abs() >= sin.abs() {
            (
                if cos > 0.0 { k } else { -k },
                (k as f64 * sin / cos.abs()).round_ties_even() as i64,
            )
        } else {
            (
                (k as f64 * cos / sin.abs()).round_ties_even() as i64,
                if sin > 0.0 { k } else { -k },
            )
        };
        let delta = ((step.1 as f64).atan2(step.0 as f64) - angle).abs();
        let error = delta.min(std::f64::consts::TAU - delta);
        if error < best.1 {
            best = (step, error);
        }
        if error == 0.0 {
            break;
        }
    }
    best
}

// Read G^-1 n at the physical unit speed, independent of the rescaling used by the arrival law.
fn motion(n: &Coord, inverse: &[Q; 4]) -> Option<(f64, f64)> {
    let [a, b, c, d] = inverse;
    let [x, y] = n;
    let u = a * x + b * y;
    let v = c * x + d * y;
    let squared = &u * x + &v * y;
    if !squared.is_positive() {
        return None;
    }
    let unit = |z: &Q| {
        let result = (z * z / &squared).to_f64()?.sqrt();
        result
            .is_finite()
            .then_some(if z.is_negative() { -result } else { result })
    };
    Some((unit(&u)?, unit(&v)?))
}

fn notch(
    polygon: &Polygon,
    lp: &Loop,
    chart: &[Coord],
    i: usize,
    laws: &[ArrivalLaw],
    inverse: &[Q; 4],
) -> Option<(Point, f64)> {
    let count = lp.points.len();
    let prev = (i + count - 1) % count;
    let next = (i + 1) % count;
    let incoming = !lp.speeds[prev].is_zero();
    let (s, e) = if incoming { (prev, i) } else { (i, next) };
    let (a, b) = (&chart[s], &chart[e]);
    let on_line = |law: &&ArrivalLaw| {
        [a, b]
            .into_iter()
            .all(|p| &law.n[0] * &p[0] + &law.n[1] * &p[1] == law.c)
    };
    let law = laws.iter().rev().find(on_line)?;
    let (x, y) = motion(&law.n, inverse)?;
    let (start, end) = (lp.points[s], lp.points[e]);
    let left = (start.1 - end.1, end.0 - start.0);
    let sign = if x * left.0 as f64 + y * left.1 as f64 > 0.0 {
        1.0
    } else {
        -1.0
    };
    let (step, error) = integer_step(-sign * x, -sign * y);
    let point = (lp.points[i].0 + step.0, lp.points[i].1 + step.1);
    let (s, e) = if incoming { (i, next) } else { (prev, i) };
    if point.0.abs() >= COORDINATE_LIMIT
        || point.1.abs() >= COORDINATE_LIMIT
        || lp.points.contains(&point)
        || !clear(polygon, lp.points[s], point, lp.points[e])
    {
        return None;
    }
    Some((point, error))
}

fn add_notches(
    polygon: &Polygon,
    lp: &Loop,
    chart: &[Coord],
    laws: &[ArrivalLaw],
    inv: &[Q; 4],
    report: &mut RetryReport,
) -> Loop {
    let n = lp.points.len();
    let mut points = Vec::with_capacity(n);
    let mut speeds = Vec::with_capacity(n);
    for i in 0..n {
        let prev = (i + n - 1) % n;
        let next = (i + 1) % n;
        let q = &lp.speeds[i];
        let point = lp.points[i];
        if q.is_zero() != lp.speeds[prev].is_zero()
            && polygon.fan_at(point).is_none()
            && t_junction(&chart[prev], &chart[i], &chart[next])
        {
            if let Some((cut, error)) = notch(polygon, lp, chart, i, laws, inv) {
                report.notches += 1;
                report.max_error_microdeg = report
                    .max_error_microdeg
                    .max((error.to_degrees() * 1e6).round_ties_even() as u64);
                if q.is_zero() {
                    points.extend([point, cut]);
                } else {
                    points.extend([cut, point]);
                }
                speeds.extend([Rat::zero(), q.clone()]);
                continue;
            }
            report.refused_notches += 1;
        }
        points.push(point);
        speeds.push(q.clone());
    }
    Loop { points, speeds }
}

pub(super) fn creep(
    bridge: &RegionBridge,
    contours: &[Vec<Coord>],
    laws: &[ArrivalLaw],
    inverse_gram: &[Rat; 4],
    report: &mut RetryReport,
) -> Result<RegionBridge, RegionFailure> {
    let polygon = &bridge.polygon;
    if polygon.loops.len() != contours.len()
        || polygon
            .loops
            .iter()
            .zip(contours)
            .any(|(lp, chart)| lp.points.len() != chart.len())
    {
        return Err(Decline::Input("WALL_CREEP_CONTOUR_MISMATCH".into()).into());
    }
    let inv = inverse_gram.each_ref().map(ratio);
    let scale = creep_ratio(&least_source(polygon)?);
    let mut walls = BTreeSet::new();
    let mut loops = Vec::with_capacity(contours.len());
    for (lp, chart) in polygon.loops.iter().zip(contours) {
        let mut built = add_notches(polygon, lp, chart, laws, &inv, report);
        for (index, speed) in built.speeds.iter_mut().enumerate() {
            if !speed.is_zero() {
                continue;
            }
            let a = built.points[index];
            let b = built.points[(index + 1) % built.points.len()];
            *speed = scale.mul(&unit_speed_squared(a, b));
            walls.insert(vec![a.0, a.1, b.0, b.1]);
        }
        loops.push(built);
    }
    report.creeping_walls = walls.len() as u64;
    let polygon = Polygon::new(loops, polygon.fans.clone())
        .map_err(|e| Decline::Unsupported(format!("WALL_CREEP: {e:?}")))?;
    Ok(RegionBridge::for_retry(
        polygon,
        bridge.owners().clone(),
        walls,
    ))
}
