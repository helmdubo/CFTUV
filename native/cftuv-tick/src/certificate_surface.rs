//! The drag certificate of a domain lifted onto its source triangles (TICK_CERTIFICATE_SURFACE_V1): what `parametric._certificate_tail` adds to
//! the flat certificate (`crate::certificate`) when the domain has a cut, on the tick's rows. `cftuv-python`'s `certificate.rs` (`side_cut`,
//! `same_shape`, `slope_values`, `attempt_loop`, `arrays`) is the template, the reference's native backend.
//!
//! The slopes of the clip (`_clip_slopes`): the step of `_step_for` (a power of two at most a sixteenth of the reach to the nearer end of the
//! certified window), then up to [`STEP_ATTEMPTS`] pairs of side cuts at `+-step` metres (`_side_cut`: the points and the facts before the cut
//! moved along their slopes, `cut_domain` on them by [`crate::surface::cut_at`], the domain's own cut function) with the step halved after a
//! refused side cut ([`PARAM_CLIP_REFUSED`], the outcome's name) or a side cut of another structure ([`PARAM_CLIP_STRUCTURE_CHANGED`]); then
//! the exact second differences over the cut's nodes and its snapped points ([`PARAM_CLIP_NODE`]) and over the facts the clip added
//! ([`PARAM_CLIP_FACT`]). Then per moving vertex: its source triangle (`lifted_names`, [`PARAM_LIFT_UNSUPPORTED`] without one), whether it leaves an
//! edge of it ([`PARAM_LIFT_ON_EDGE`]), the slope of its lifted position (`_triangle_slope` read as `_float`) and, on a developable domain, the
//! rate of its offset normal (`_normal_rate`, binary64 in the reference's order).
//!
//! The side cuts run on an unlimited budget of their own and on the materialization's canonicalization memory after the answer's counters were
//! taken, as the reference runs them (`unlimited_reference_budget`, the process memory reset per materialization): nothing of them reaches the
//! answer but the certificate. What the side cuts leave that no answer reads is not reproduced (the offset normals of the side lifts, the
//! throwaway tally). An input or an outcome the port does not carry is a decline by name ([`CERTIFICATE_SURFACE_DECLINE`]`:<why>`), never an
//! answer.

use std::collections::{HashMap, HashSet};
use std::rc::Rc;

use cftuv_canon::fxhash::FxBuild;
use cftuv_clip::emit::{Clipped, KeyedPoint};
use cftuv_clip::plane::{Plane as LiftPlane, Triangle};
use cftuv_clip::surface::vertex_facts;
use cftuv_clip::warm::Warm;
use cftuv_core::coverage::Point;
use cftuv_core::exact::ExactCtx;
use cftuv_core::pyfloat::rat_to_f64;
use cftuv_core::rat::Rat;
use cftuv_core::sqrt_sum::SqrtSum;
use cftuv_mesh::stations::Value;
use cftuv_mesh::tally::Tally;
use cftuv_silhouette::pymath::rat_of_float;

use crate::buffers::AlphaInterval;
use crate::interval::CERTIFIED;
use crate::keys::{Key, KeyTable};
use crate::prefix::Prefix;
use crate::surface::{cut_at, CutDone, CutFail, CutFrame};
use crate::Decline;

/// The names of the refusals only a certificate with a cut gives (`parametric.PARAM_*`).
pub const PARAM_CLIP_NODE: &str = "PARAM_NON_AFFINE_CLIP_NODE";
pub const PARAM_CLIP_FACT: &str = "PARAM_NON_AFFINE_CLIP_FACT";
pub const PARAM_CLIP_STRUCTURE_CHANGED: &str = "PARAM_CLIP_STRUCTURE_CHANGED";
pub const PARAM_CLIP_REFUSED: &str = "PARAM_CLIP_REFUSED";
pub const PARAM_LIFT_ON_EDGE: &str = "PARAM_NON_AFFINE_LIFT_ON_EDGE";
pub const PARAM_LIFT_UNSUPPORTED: &str = "PARAM_LIFT_UNSUPPORTED";
/// `parametric.PARAM_DEVELOPABLE_OFFSET`: the marker of a developable domain's certificate (its offset follows a normal that is not rational).
pub const PARAM_DEVELOPABLE_OFFSET: &str = "PARAM_NON_AFFINE_DEVELOPABLE_OFFSET";
/// `parametric._STEP_FRACTION`, `_STEP_ATTEMPTS`.
pub const STEP_FRACTION: i64 = 16;
pub const STEP_ATTEMPTS: u32 = 3;
/// `MaterializationOutcome.BATCH_DID_NOT_VALIDATE`: `cut_domain`'s refusal of a second `(s, r)` answer of a vertex after the clip.
pub const BATCH_DID_NOT_VALIDATE: &str = "BATCH_DID_NOT_VALIDATE";
/// The prefix of the declines of this module (TICK_CERTIFICATE_SURFACE_V1): `<prefix>:<why>: <detail>`.
pub use crate::domain::NOT_PORTED_CERTIFICATE_SURFACE as CERTIFICATE_SURFACE_DECLINE;

/// A slope `(x, y)` or `(s, r)`.
pub type Pair = (SqrtSum, SqrtSum);
/// A refusal of the reference: `(name, detail)`.
pub type Refused = (&'static str, String);

fn decline(why: &str, detail: impl std::fmt::Display) -> Decline {
    Decline::Unsupported(format!("{CERTIFICATE_SURFACE_DECLINE}:{why}: {detail}").chars().take(300).collect())
}

/// What the surface path leaves to its certificate (`ParametricInputsV1` of a domain with a cut): the lift, the inputs of `cut_domain`, the
/// points and the facts before the cut, the domain's own cut with its keys and the facts after it, the chart point and the source triangle of
/// every key (`points_after`, `lifted_names`).
pub(crate) struct SideCuts<'a> {
    pub plane: &'a LiftPlane,
    /// The warm state of the domain's clip (a cache of the plane: it changes no answer).
    pub warm: Warm,
    pub frame: CutFrame<'a>,
    /// `points_before` in the mesh's key order (the key is the place).
    pub points_before: Vec<(String, Point)>,
    /// `facts_before` in the order of their dict.
    pub facts_before: Vec<((u32, Key), Value)>,
    /// `inputs.cut`: the domain's own cut, its keys (the mesh's, then the snapped and lifted ones of the cut), the facts after it.
    pub base: CutDone,
    /// `points_after[key]` by key (`None`: not a key of the dict).
    pub chart: Vec<Option<Point>>,
    /// `triangles.get(lifted_names[key][0])` by key: the place in the lift of the source triangle named for the key (the last of a name, as
    /// the reference's dict keeps it), resolved once (`None`: no name, or a name the lift does not have).
    pub triangles: Vec<Option<usize>>,
}

/// The place in the lift of every triangle name (`{item.name: item for item in plane.triangles}`: the last of a name).
pub(crate) fn triangle_places(plane: &LiftPlane) -> HashMap<&str, usize, FxBuild> {
    let mut found: HashMap<&str, usize, FxBuild> = HashMap::default();
    for (at, triangle) in plane.triangles.iter().enumerate() {
        found.insert(triangle.name.as_str(), at);
    }
    found
}

impl SideCuts<'_> {
    /// `inputs.points_after[key]` of a vertex of the batch named `name` (a key that is not one is the reference's `KeyError`, declined): the
    /// reference reads it at the top of its loop, for every vertex.
    pub(crate) fn point_after(&self, key: Key, name: &str) -> Result<&Point, Decline> {
        let found = self.chart.get(key as usize).and_then(Option::as_ref).filter(|_| self.base.keys.name(key).is_ok_and(|kept| kept == name));
        found.ok_or_else(|| decline("POINT_AFTER", format!("the batch vertex {name:.80} is not a point after the cut (KeyError in the reference)")))
    }

    /// The place of the source triangle of `key` in the lift (`triangles.get(lifted_names.get(key, (None, None))[0])`; the last of a name).
    fn triangle_of(&self, key: Key) -> Option<usize> {
        self.triangles.get(key as usize).copied().flatten()
    }
}

/// The slopes of the clip: of its nodes and snapped points by key (only the nonzero ones), of the facts it added by slot.
#[derive(Default)]
pub(crate) struct ClipSlopes {
    pub points: HashMap<Key, Pair, FxBuild>,
    pub facts: HashMap<(u32, Key), Pair, FxBuild>,
}

/// `_step_for(alpha, interval)`: the step of the side cuts in metres, `None` without a certified window or a reach. An end without an exact
/// value is the reference's `OverflowError`, declined.
pub(crate) fn step_for(alpha: &Rat, interval: &AlphaInterval) -> Result<Option<Rat>, Decline> {
    if interval.status != CERTIFIED {
        return Ok(None);
    }
    let exact = |value: f64| rat_of_float(value).ok_or_else(|| decline("WINDOW_END", "an end of the window has no exact value (OverflowError in the reference)"));
    let mut reach = alpha.sub(&exact(interval.low)?);
    if let Some(high) = interval.high {
        let above = exact(high)?.sub(alpha);
        if above < reach {
            reach = above;
        }
    }
    if reach.signum() <= 0 {
        return Ok(None);
    }
    let two = Rat::from_i64(2);
    let limit = reach.div(&Rat::from_i64(STEP_FRACTION)).map_err(|_| decline("STEP", "the step fraction is zero"))?;
    let mut step = Rat::one();
    while step > limit {
        step = step.div(&two).map_err(|_| decline("STEP", "two is zero"))?;
    }
    while step.mul(&two) <= limit {
        step = step.mul(&two);
    }
    Ok(Some(step))
}

fn shifted(point: &Point, slope: &Pair, shift: &Rat) -> Point {
    (point.0.add(&slope.0.scaled(shift)), point.1.add(&slope.1.scaled(shift)))
}

/// Why a side cut has no answer: the reference's `MaterializationRefusal` (the outcome's name), or a decline.
enum SideFail {
    Refused(&'static str),
    Declined(Decline),
}

/// `_side_cut(inputs, delta, key_slope, fact_slope)` at `shift = delta * scale` lattice units: `cut_domain` on the points and facts before the cut
/// moved along their slopes, at the lattice alpha moved by the shift, past the clip memory, on a throwaway tally.
fn side_cut(
    ctx: &mut ExactCtx<'_>,
    sides: &mut SideCuts<'_>,
    prefix: &Prefix,
    shift: &Rat,
    (key_slope, fact_slope): (&[Option<&Pair>], &HashMap<(u32, Key), Pair, FxBuild>),
    lattice_alpha: &Rat,
) -> Result<CutDone, SideFail> {
    // `_side_inputs`: the points by their key slopes, the facts by their nonzero fact slopes
    let points: Vec<(String, Point)> = sides
        .points_before
        .iter()
        .enumerate()
        .map(|(at, (name, point))| (name.clone(), match key_slope.get(at).copied().flatten() {
            Some(slope) => shifted(point, slope, shift),
            None => point.clone(),
        }))
        .collect();
    let facts: Vec<((u32, Key), Value)> = sides
        .facts_before
        .iter()
        .map(|(slot, value)| (*slot, match fact_slope.get(slot).filter(|slope| !(slope.0.is_zero() && slope.1.is_zero())) {
            Some(slope) => Rc::new(shifted(value, slope, shift)),
            None => value.clone(),
        }))
        .collect();
    let keys: KeyTable = sides.base.keys.clone();
    let ran = cut_at(ctx, &mut sides.warm, sides.plane, prefix, &sides.frame, &points, &facts, &lattice_alpha.add(shift), Some(keys), &mut Tally::new(), None);
    match ran {
        Ok(done) => Ok(done),
        Err(CutFail::Refused(outcome, _detail)) => Err(SideFail::Refused(outcome)),
        Err(CutFail::Conflict(_)) => Err(SideFail::Refused(BATCH_DID_NOT_VALIDATE)),
        Err(CutFail::Declined(inner)) => Err(SideFail::Declined(decline("SIDE_CUT", inner.reason()))),
    }
}

fn same_lists(left: &[Vec<KeyedPoint>], right: &[Vec<KeyedPoint>]) -> bool {
    left.len() == right.len() && left.iter().zip(right).all(|(a, b)| a.len() == b.len() && a.iter().zip(b).all(|((x, _), (y, _))| x == y))
}

/// Keys in dict order (the first position of each, as `dict(...)` of the entries keeps them).
fn dict_keys<'a>(entries: impl Iterator<Item = &'a str>) -> Vec<&'a str> {
    let mut seen: HashSet<&str, FxBuild> = HashSet::default();
    entries.filter(|key| seen.insert(key)).collect()
}

/// `_shape(left) == _shape(right)`: the polygons, the keys of the cycles, vertex lists and extra lists, the keys of the points and the snapped.
fn same_shape(left: &Clipped, right: &Clipped) -> bool {
    left.polygons == right.polygons
        && same_lists(&left.cycles, &right.cycles)
        && same_lists(&left.vertex_lists, &right.vertex_lists)
        && same_lists(&left.extra_lists, &right.extra_lists)
        && dict_keys(left.points.iter().map(|(key, _)| &**key)) == dict_keys(right.points.iter().map(|(key, _)| &**key))
        && dict_keys(left.snapped.iter().map(|(key, _)| key.as_str())) == dict_keys(right.snapped.iter().map(|(key, _)| key.as_str()))
}

/// `_second_difference_slope`: the slope, `None` when the second difference is not exactly zero.
fn second_difference(low: &SqrtSum, middle: &SqrtSum, high: &SqrtSum, inverse: &Rat) -> Option<SqrtSum> {
    let up = high.sub(middle);
    let down = middle.sub(low);
    (up == down).then(|| up.scaled(inverse))
}

/// `dict(entries)`: the last value of every key.
fn last_values<'a>(entries: impl Iterator<Item = (&'a str, &'a Point)>) -> HashMap<&'a str, &'a Point, FxBuild> {
    entries.collect()
}

/// `_clip_slope_values(cut, up, down, facts_before, facts_after, facts_up, facts_down, delta)` with `delta` in lattice units.
fn slope_values(sides: &SideCuts<'_>, up: &CutDone, down: &CutDone, delta: &Rat) -> Result<Result<ClipSlopes, Refused>, Decline> {
    let inverse = Rat::one().div(delta).map_err(|_| decline("SIDE_SLOPES", "the shift is zero (ZeroDivisionError in the reference)"))?;
    let missing = || decline("SIDE_SLOPES", "a node of the cut is missing from a side cut (KeyError in the reference)");
    let mut found = ClipSlopes::default();
    let base = &sides.base.clipped;
    fn nodes(clipped: &Clipped) -> HashMap<&str, &Point, FxBuild> {
        last_values(clipped.points.iter().map(|(key, point)| (&**key, &**point)))
    }
    fn snapped(clipped: &Clipped) -> HashMap<&str, &Point, FxBuild> {
        last_values(clipped.snapped.iter().map(|(key, point)| (key.as_str(), point)))
    }
    for (middle, high, low) in [(nodes(base), nodes(&up.clipped), nodes(&down.clipped)), (snapped(base), snapped(&up.clipped), snapped(&down.clipped))] {
        for (name, point) in &middle {
            let (Some(high), Some(low)) = (high.get(name), low.get(name)) else {
                return Err(missing());
            };
            let (Some(x), Some(y)) = (second_difference(&low.0, &point.0, &high.0, &inverse), second_difference(&low.1, &point.1, &high.1, &inverse)) else {
                return Ok(Err((PARAM_CLIP_NODE, String::new())));
            };
            if !(x.is_zero() && y.is_zero()) {
                let key = sides.base.keys.find(name).ok_or_else(|| decline("SIDE_SLOPES", format!("the cut's node {name:.80} has no key")))?;
                found.points.insert(key, (x, y));
            }
        }
    }
    let before: HashSet<(u32, Key), FxBuild> = sides.facts_before.iter().map(|(slot, _)| *slot).collect();
    fn fact_of<'d>(side: &'d CutDone, slot: &(u32, Key)) -> Option<&'d Point> {
        side.fact_index.get(slot).map(|at| &side.facts[*at].1)
    }
    for (slot, middle) in &sides.base.facts {
        if before.contains(slot) {
            continue;
        }
        let (Some(high), Some(low)) = (fact_of(up, slot), fact_of(down, slot)) else {
            return Err(decline("SIDE_SLOPES", "a fact of the clip is missing from a side cut (KeyError in the reference)"));
        };
        let (Some(s), Some(r)) = (second_difference(&low.0, &middle.0, &high.0, &inverse), second_difference(&low.1, &middle.1, &high.1, &inverse)) else {
            return Ok(Err((PARAM_CLIP_FACT, String::new())));
        };
        found.facts.insert(*slot, (s, r));
    }
    Ok(Ok(found))
}

/// `_clip_slopes(inputs, interval, key_slope, fact_slope)`: the slopes of the clip, or the reference's refusal (module note). `key_slope` is the
/// slope of every key before the cut by its place, `scale` is `int(table.scale)`.
#[allow(clippy::too_many_arguments)]
pub(crate) fn clip_slopes(
    ctx: &mut ExactCtx<'_>,
    sides: &mut SideCuts<'_>,
    prefix: &Prefix,
    (alpha, interval, scale): (&Rat, &AlphaInterval, i64),
    key_slope: &[Option<&Pair>],
    fact_slope: &HashMap<(u32, Key), Pair, FxBuild>,
    lattice_alpha: &Rat,
) -> Result<Result<ClipSlopes, Refused>, Decline> {
    let Some(mut step) = step_for(alpha, interval)? else {
        return Ok(Err((crate::certificate::PARAM_WINDOW_NOT_CERTIFIED, String::new())));
    };
    let scale = Rat::from_i64(scale);
    let two = Rat::from_i64(2);
    let mut last: Option<Refused> = None;
    for _attempt in 0..STEP_ATTEMPTS {
        let shift = step.mul(&scale);
        let mut sided = |shift: &Rat| side_cut(ctx, sides, prefix, shift, (key_slope, fact_slope), lattice_alpha);
        let pair = match sided(&shift) {
            Ok(up) => sided(&shift.neg()).map(|down| (up, down)),
            Err(fail) => Err(fail),
        };
        let (up, down) = match pair {
            Ok(pair) => pair,
            Err(SideFail::Declined(why)) => return Err(why),
            Err(SideFail::Refused(outcome)) => {
                last = Some((PARAM_CLIP_REFUSED, outcome.to_owned()));
                step = step.div(&two).map_err(|_| decline("STEP", "two is zero"))?;
                continue;
            }
        };
        if !same_shape(&up.clipped, &sides.base.clipped) || !same_shape(&down.clipped, &sides.base.clipped) {
            last = Some((PARAM_CLIP_STRUCTURE_CHANGED, String::new()));
            step = step.div(&two).map_err(|_| decline("STEP", "two is zero"))?;
            continue;
        }
        return slope_values(sides, &up, &down, &shift);
    }
    Ok(Err(last.unwrap_or((PARAM_CLIP_STRUCTURE_CHANGED, String::new()))))
}

/// `_triangle_slope(triangle, slope, scale)`: the slope of the lifted position in the source triangle (metres per metre of width), exact.
pub(crate) fn triangle_slope(triangle: &Triangle, slope: &Pair, scale: &Rat) -> Result<[SqrtSum; 3], Decline> {
    let (x1, y1) = slope;
    let weight = |edge: usize| {
        let (start, end) = (&triangle.chart[edge], &triangle.chart[(edge + 1) % 3]);
        y1.scaled(&end.0.sub(&start.0)).sub(&x1.scaled(&end.1.sub(&start.1)))
    };
    let ordered = [weight(1), weight(2), weight(0)];
    let mut found = [SqrtSum::zero(), SqrtSum::zero(), SqrtSum::zero()];
    for (axis, total) in found.iter_mut().enumerate() {
        for (item, corner) in ordered.iter().zip(&triangle.corners) {
            let factor = corner[axis].mul(scale).div(&triangle.twice_area).map_err(|_| decline("TRIANGLE_SLOPE", "a triangle of zero area (ZeroDivisionError in the reference)"))?;
            *total = total.add(&item.scaled(&factor));
        }
    }
    Ok(found)
}

/// `_normal_rate(triangle, numbers, scale)`: the binary64 operations of the reference in its order (`left_fold_sum` is a left fold from zero).
pub(crate) fn normal_rate(triangle: &Triangle, numbers: &([f64; 3], [f64; 3]), scale: f64) -> Result<f64, Decline> {
    let Some(normals) = &triangle.normals else {
        return Ok(0.0);
    };
    let divisor = rat_to_f64(&triangle.twice_area).map_err(|_| decline("NORMAL_RATE", "the doubled area overflows a float"))?;
    let (values, slopes) = numbers;
    let order = [1usize, 2, 0];
    let weights = order.map(|index| values[index] / divisor);
    let rates = order.map(|index| slopes[index] * scale / divisor);
    let blend = |factors: &[f64; 3], axis: usize| {
        let mut total = 0.0f64;
        for (factor, normal) in factors.iter().zip(normals) {
            total += factor * normal[axis];
        }
        total
    };
    let mixed = [blend(&weights, 0), blend(&weights, 1), blend(&weights, 2)];
    let moved = [blend(&rates, 0), blend(&rates, 1), blend(&rates, 2)];
    let mut squares = 0.0f64;
    for item in &mixed {
        squares += item * item;
    }
    let length = squares.sqrt();
    if !(length > 0.0) {
        return Ok(f64::INFINITY);
    }
    let unit = mixed.map(|item| item / length);
    let mut along = 0.0f64;
    for (a, b) in unit.iter().zip(&moved) {
        along += a * b;
    }
    let mut rest = 0.0f64;
    for (m, u) in moved.iter().zip(&unit) {
        let item = m - u * along;
        rest += item * item;
    }
    Ok(rest.sqrt() / length)
}

/// The facts of one moving vertex in its source triangle (`_surface_vertex_facts`): whether it leaves an edge, and the numbers of its normal rate.
pub(crate) type VertexFacts = (bool, Option<([f64; 3], [f64; 3])>);

/// `_moving_surface_facts(inputs, vertices, point_slope, plane, triangles, developable)`: the facts of the moving vertices in order, up to the
/// first without a source triangle (the loop refuses there). `slope_of` is `point_slope` (the clip node's slope, else the key's).
pub(crate) fn moving_facts<'s>(
    sides: &SideCuts<'_>,
    vertices: &[(&str, Key)],
    slope_of: impl Fn(Key) -> Option<&'s Pair>,
    developable: bool,
) -> Result<Vec<VertexFacts>, Decline> {
    let mut found = Vec::new();
    for (name, key) in vertices {
        let Some(slope) = slope_of(*key) else { continue };
        let Some(index) = sides.triangle_of(*key) else { break };
        let point = sides.point_after(*key, name)?;
        let facts = vertex_facts(sides.plane, index, point, slope, developable).map_err(|error| decline("VERTEX_FACTS", format!("{error:?}")))?;
        found.push(facts);
    }
    Ok(found)
}

/// One moving vertex of the loop of `_certificate_tail` on the surface: the refusal of a vertex without a source triangle or leaving an edge
/// of it, else the three floats of its position slope (pushed) and, on a developable domain, its normal rate in `rate` (`max`, the first of equals).
#[allow(clippy::too_many_arguments)]
pub(crate) fn surface_position(
    sides: &SideCuts<'_>,
    (name, key): (&str, Key),
    slope: &Pair,
    facts: Option<&VertexFacts>,
    (scale, scale_float): (&Rat, f64),
    developable: bool,
    rate: &mut f64,
    positions: &mut Vec<f64>,
) -> Result<Option<Refused>, Decline> {
    let Some(index) = sides.triangle_of(key) else {
        return Ok(Some((PARAM_LIFT_UNSUPPORTED, format!("vertex {name}: no source triangle"))));
    };
    let Some((leaves, numbers)) = facts else {
        return Err(decline("VERTEX_FACTS", "a moving vertex with a triangle has no facts"));
    };
    if *leaves {
        return Ok(Some((PARAM_LIFT_ON_EDGE, format!("vertex {name}"))));
    }
    let triangle = &sides.plane.triangles[index];
    for value in triangle_slope(triangle, slope, scale)? {
        positions.push(crate::fact_slopes::binary64(&value)?);
    }
    if developable {
        let numbers = numbers.as_ref().ok_or_else(|| decline("VERTEX_FACTS", "the floats of a developable vertex are missing"))?;
        let found = normal_rate(triangle, numbers, scale_float)?;
        if found > *rate {
            *rate = found;
        }
    }
    Ok(None)
}

#[cfg(test)]
mod tests {
    use super::*;
    use cftuv_core::num::IBig;

    fn rat(numerator: i64, denominator: i64) -> Rat {
        Rat::reduced(IBig::from(numerator), cftuv_core::num::UBig::from(denominator as u64))
    }

    fn window(status: &str, low: f64, high: Option<f64>) -> AlphaInterval {
        AlphaInterval { status: status.to_owned(), reason: String::new(), alpha: low, low, high, events: 0, clip_events: 0 }
    }

    #[test]
    fn the_step_is_the_largest_power_of_two_within_a_sixteenth_of_the_nearer_end() {
        // reach 1/4 to the lower end, 3/4 to the upper: a sixteenth of 1/4 is 1/64, a power of two itself
        assert_eq!(step_for(&rat(1, 2), &window(CERTIFIED, 0.25, Some(1.25))).unwrap(), Some(rat(1, 64)));
        // the upper end nearer: reach 3/8, limit 3/128, the step 1/64 (1/32 is above the limit)
        assert_eq!(step_for(&rat(5, 8), &window(CERTIFIED, 0.0, Some(1.0))).unwrap(), Some(rat(1, 64)));
        // a large reach grows the step above one
        assert_eq!(step_for(&rat(100, 1), &window(CERTIFIED, 0.0, None)).unwrap(), Some(rat(4, 1)));
        // no window, no reach
        assert_eq!(step_for(&rat(1, 2), &window("AT_EVENT", 0.25, Some(1.0))).unwrap(), None);
        assert_eq!(step_for(&rat(1, 4), &window(CERTIFIED, 0.25, Some(1.0))).unwrap(), None);
        // an end without an exact value is named
        assert!(step_for(&rat(1, 2), &window(CERTIFIED, f64::NEG_INFINITY, None)).is_err());
    }

    #[test]
    fn a_second_difference_is_a_slope_only_when_it_is_exactly_zero() {
        let value = |n: i64| SqrtSum::rational(&Rat::from_i64(n));
        let inverse = rat(1, 2);
        assert_eq!(second_difference(&value(1), &value(3), &value(5), &inverse), Some(value(1)));
        assert_eq!(second_difference(&value(1), &value(3), &value(6), &inverse), None);
        // a node that does not move has the zero slope (the reference keeps only the nonzero ones)
        assert_eq!(second_difference(&value(2), &value(2), &value(2), &inverse), Some(SqrtSum::zero()));
    }

    #[test]
    fn the_normal_rate_is_zero_without_normals_and_infinite_for_a_zero_blend() {
        let triangle = |normals: Option<[[f64; 3]; 3]>| Triangle {
            name: "t".into(),
            chart: [(Rat::from_i64(0), Rat::from_i64(0)), (Rat::from_i64(1), Rat::from_i64(0)), (Rat::from_i64(0), Rat::from_i64(1))],
            corners: [[Rat::from_i64(0), Rat::from_i64(0), Rat::from_i64(0)], [Rat::from_i64(1), Rat::from_i64(0), Rat::from_i64(0)], [Rat::from_i64(0), Rat::from_i64(1), Rat::from_i64(0)]],
            twice_area: Rat::from_i64(1),
            bbox: [0.0, 1.0, 0.0, 1.0],
            normals,
            face: "f".into(),
        };
        let numbers = ([0.25, 0.25, 0.5], [1.0, -1.0, 0.0]);
        assert_eq!(normal_rate(&triangle(None), &numbers, 1.0).unwrap(), 0.0);
        let up = [0.0, 0.0, 1.0];
        // one normal everywhere: the blend turns nowhere
        assert_eq!(normal_rate(&triangle(Some([up, up, up])), &numbers, 1.0).unwrap(), 0.0);
        assert_eq!(normal_rate(&triangle(Some([up, up, up])), &([0.0, 0.0, 0.0], [1.0, 0.0, 0.0]), 1.0).unwrap(), f64::INFINITY);
        // two normals: the weights move from one to the other, so the blend turns
        let rate = normal_rate(&triangle(Some([[1.0, 0.0, 0.0], up, up])), &numbers, 2.0).unwrap();
        assert!(rate > 0.0 && rate.is_finite(), "{rate}");
        // the position slope of a moving chart point: x1 along the first edge moves the lift along the second corner's direction
        let slope = (SqrtSum::rational(&Rat::from_i64(1)), SqrtSum::zero());
        let found = triangle_slope(&triangle(None), &slope, &Rat::from_i64(1)).unwrap();
        assert_eq!(found, [SqrtSum::rational(&Rat::from_i64(1)), SqrtSum::zero(), SqrtSum::zero()]);
    }
}
