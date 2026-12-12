//! HOLE_CHANNEL_V1. Only the third pass may open a channel in the shadow of a source.
//! All choices of anchor, ray, hit, and segment intersection are in pre-snap chart fractions.
use super::{Coord as P, RegionInput, RetryReport};
use crate::Decline;
use num_bigint::BigInt;
use num_rational::BigRational as Q;
use num_traits::{One, Signed, ToPrimitive, Zero};
use std::cmp::Reverse;
use std::collections::BTreeSet;

const HALF_WIDTH_CELLS: i64 = 8;
const DENOMINATOR_LIMIT: u32 = 1 << 24;
type Ring = Vec<P>;
type Span = [P; 2];

fn edges(ring: &[P]) -> impl Iterator<Item = (&P, &P)> {
    ring.iter().zip(ring.iter().cycle().skip(1))
}
fn diff(a: &P, b: &P) -> P {
    [&a[0] - &b[0], &a[1] - &b[1]]
}
fn dot(a: &P, b: &P) -> Q {
    &a[0] * &b[0] + &a[1] * &b[1]
}
fn cross(a: &P, b: &P) -> Q {
    &a[0] * &b[1] - &a[1] * &b[0]
}
fn distance(a: &P, b: &P) -> Q {
    let d = diff(a, b);
    dot(&d, &d)
}
fn along(p: &P, vector: &P, t: &Q) -> P {
    [&p[0] + &vector[0] * t, &p[1] + &vector[1] * t]
}
fn area_positive(ring: &[P]) -> bool {
    edges(ring)
        .map(|(a, b)| cross(a, b))
        .sum::<Q>()
        .is_positive()
}
fn separated(p: &P, q: &P, a: &P, b: &P) -> bool {
    let v = diff(q, p);
    let left = cross(&v, &diff(a, p));
    let right = cross(&v, &diff(b, p));
    !left.is_zero() && !right.is_zero() && left.is_positive() != right.is_positive()
}
fn crosses(p: &P, q: &P, a: &P, b: &P) -> bool {
    separated(p, q, a, b) && separated(a, b, p, q)
}

fn on_source(a: &P, b: &P, sources: &[&Span]) -> bool {
    sources.iter().any(|[p, q]| {
        let v = diff(q, p);
        let length = dot(&v, &v);
        [a, b].into_iter().all(|x| {
            let u = diff(x, p);
            let t = dot(&u, &v);
            cross(&v, &u).is_zero() && !t.is_negative() && t <= length
        })
    })
}

fn nearest(point: &P, [a, b]: &Span) -> P {
    let v = diff(b, a);
    let length = dot(&v, &v);
    if length.is_zero() {
        return a.clone();
    }
    along(
        a,
        &v,
        &(dot(&diff(point, a), &v) / length).clamp(Q::zero(), Q::one()),
    )
}

fn ray(v: &P, direction: &P, a: &P, b: &P) -> Option<Q> {
    let edge = diff(b, a);
    let denominator = cross(direction, &edge);
    if denominator.is_zero() {
        return None;
    }
    let av = diff(a, v);
    let t = cross(&av, &edge) / &denominator;
    if !t.is_positive() {
        return None;
    }
    let s = cross(&av, direction) / denominator;
    (!s.is_negative() && s <= Q::one()).then_some(t)
}

// Fraction(length / distance).limit_denominator(2**24) on the binary quotient.
fn bounded(value: Q) -> Q {
    let limit = BigInt::from(DENOMINATOR_LIMIT);
    if value.denom() <= &limit {
        return value;
    }
    let (mut n, mut d) = value.clone().into_raw();
    let (mut p0, mut q0) = (BigInt::zero(), BigInt::one());
    let (mut p1, mut q1) = (BigInt::one(), BigInt::zero());
    loop {
        let a = &n / &d;
        let q2 = &q0 + &a * &q1;
        if q2 > limit {
            break;
        }
        (p0, p1) = (p1.clone(), p0 + &a * &p1);
        (q0, q1) = (q1, q2);
        (n, d) = (d.clone(), n - a * d);
    }
    let k = (&limit - &q0) / &q1;
    let first = Q::new(&p0 + &k * &p1, &q0 + &k * &q1);
    let second = Q::new(p1, q1);
    if (&second - &value).abs() <= (&first - &value).abs() {
        second
    } else {
        first
    }
}

fn finite(value: &Q) -> Result<f64, Decline> {
    value
        .to_f64()
        .filter(|x| x.is_finite())
        .ok_or_else(|| Decline::Unsupported("HOLE_CHANNEL_FLOAT_RANGE".into()))
}

fn toward(p: &P, q: &P, width: f64) -> Result<P, Decline> {
    let v = diff(q, p);
    let distance = finite(&v[0])?.hypot(finite(&v[1])?);
    if distance <= 3.0 * width {
        return Ok(q.clone());
    }
    let s = Q::from_float(width / distance)
        .ok_or_else(|| Decline::Unsupported("HOLE_CHANNEL_WIDTH".into()))?;
    Ok(along(p, &v, &bounded(s)))
}

struct Splice {
    ring: Ring,
    sides: [(P, P); 2],
}

fn splice(
    target: &[P],
    edge: usize,
    hole: &[P],
    site: usize,
    hit: &P,
    width: f64,
) -> Result<Option<Splice>, Decline> {
    let a = &target[edge];
    let b = &target[(edge + 1) % target.len()];
    let n = hole.len();
    let step = if area_positive(target) == area_positive(hole) {
        n - 1
    } else {
        1
    };
    let v = &hole[site];
    let x1 = toward(hit, a, width)?;
    let x2 = toward(hit, b, width)?;
    let h1 = toward(v, &hole[(site + step) % n], width)?;
    let h2 = toward(v, &hole[(site + n - step) % n], width)?;
    if x1 == x2 || h1 == h2 || crosses(&x1, &h1, &h2, &x2) {
        return Ok(None);
    }
    let mut ring = Vec::with_capacity(target.len() + n + 3);
    ring.extend_from_slice(&target[..=edge]);
    ring.extend([x1.clone(), h1.clone()]);
    ring.extend((1..n).map(|j| hole[(site + j * step) % n].clone()));
    ring.extend([h2.clone(), x2.clone()]);
    ring.extend_from_slice(&target[edge + 1..]);
    if ring.first() == ring.last() {
        ring.remove(0);
    }
    ring.dedup();
    Ok(Some(Splice {
        ring,
        sides: [(x1, h1), (h2, x2)],
    }))
}

fn channel_one(
    loops: &[Ring],
    h: usize,
    spans: &[&Span],
    avoid: &BTreeSet<&P>,
    width: f64,
) -> Result<Option<(usize, Ring, f64)>, Decline> {
    let hole = &loops[h];
    if edges(hole).any(|(a, b)| on_source(a, b, spans)) {
        return Ok(None);
    }
    let anchor = spans
        .iter()
        .flat_map(|span| hole.iter().map(move |p| nearest(p, span)))
        .min_by_key(|q| hole.iter().map(|p| distance(q, p)).min())
        .ok_or_else(|| Decline::Input("HOLE_CHANNEL_MISSING_ANCHOR".into()))?;
    let mut order: Vec<_> = (0..hole.len()).collect();
    order.sort_by_cached_key(|&i| Reverse(distance(&hole[i], &anchor)));
    for site in order {
        let v = &hole[site];
        if avoid.contains(v) {
            continue;
        }
        let direction = diff(v, &anchor);
        let mut closest: Option<(Q, usize, usize)> = None;
        for (which, ring) in loops.iter().enumerate().filter(|(i, _)| *i != h) {
            for (edge, (a, b)) in edges(ring).enumerate() {
                let Some(t) = ray(v, &direction, a, b) else {
                    continue;
                };
                if closest.as_ref().is_none_or(|(prior, _, _)| &t < prior) {
                    closest = Some((t, which, edge));
                }
            }
        }
        let Some((t, which, edge)) = closest else {
            continue;
        };
        let target = &loops[which];
        if on_source(&target[edge], &target[(edge + 1) % target.len()], spans) {
            continue;
        }
        let hit = along(v, &direction, &t);
        let Some(cut) = splice(target, edge, hole, site, &hit, width)? else {
            continue;
        };
        let blocked = loops.iter().enumerate().any(|(r, ring)| {
            r != h
                && edges(ring).enumerate().any(|(j, (a, b))| {
                    (r != which || j != edge) && cut.sides.iter().any(|(p, q)| crosses(p, q, a, b))
                })
        });
        if !blocked {
            return Ok(Some((
                which,
                cut.ring,
                finite(&distance(v, &anchor))?.sqrt(),
            )));
        }
    }
    Ok(None)
}

pub(super) fn channel_holes(
    input: &RegionInput<'_>,
    report: &mut RetryReport,
) -> Result<Vec<Ring>, Decline> {
    let mut loops = input.contours.to_vec();
    let spans: Vec<_> = input.laws.iter().filter_map(|l| l.span.as_ref()).collect();
    if spans.is_empty() || spans.len() != input.laws.len() {
        return Ok(loops);
    }
    if !input.scale.is_positive() {
        return Err(Decline::Input("HOLE_CHANNEL_LATTICE".into()));
    }
    let width = finite(&Q::new(HALF_WIDTH_CELLS.into(), input.scale.clone()))?;
    let avoid = input.fans.iter().map(|fan| &fan.point).collect();
    let mut skipped = BTreeSet::new();
    let mut nearest_channel = f64::INFINITY;
    loop {
        let candidate = loops
            .iter()
            .enumerate()
            .skip(1)
            .filter(|(_, ring)| !skipped.contains(*ring))
            .min_by_key(|(_, ring)| {
                Reverse(
                    ring.iter()
                        .map(|p| spans.iter().map(|s| distance(p, &nearest(p, s))).min())
                        .max(),
                )
            });
        let Some((h, ring)) = candidate else { break };
        let Some((which, joined, distance)) = channel_one(&loops, h, &spans, &avoid, width)? else {
            skipped.insert(ring.clone());
            report.refused_channels += 1;
            continue;
        };
        loops[which] = joined;
        loops.remove(h);
        report.channels += 1;
        nearest_channel = nearest_channel.min(distance);
    }
    if nearest_channel.is_finite() {
        report.min_distance_micro = (nearest_channel * 1e6).round_ties_even() as u64;
    }
    Ok(loops)
}
