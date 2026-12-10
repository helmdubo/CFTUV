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
use crate::fact_slopes::same;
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

/// [`SideCuts::point_after`] on its two tables: the chart point of every key, and the names of the keys kept for the certificate.
fn point_after_of<'c>(chart: &'c [Option<Point>], keys: &KeyTable, key: Key, name: &str) -> Result<&'c Point, Decline> {
    let Some(point) = chart.get(key as usize).and_then(Option::as_ref) else {
        return Err(decline("POINT_AFTER", format!("the batch vertex {name:.80} is not a point after the cut (KeyError in the reference)")));
    };
    // the key is a point after the cut, but another vertex has it in the table kept for the certificate: the key tables of the rows and of
    // the certificate went apart, a defect of the port and not the reference's `KeyError`
    match keys.name(key) {
        Ok(kept) if kept == name => Ok(point),
        Ok(kept) => Err(Decline::Internal(format!("CERTIFICATE_SURFACE:POINT_AFTER: the key {key} is {kept:.80} in the certificate's table and {name:.80} in the batch"))),
        Err(error) => Err(error),
    }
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
        point_after_of(&self.chart, &self.base.keys, key, name)
    }
    /// The place of the source triangle of `key` in the lift (`triangles.get(lifted_names.get(key, (None, None))[0])`; the last of a name).
    pub(crate) fn triangle_of(&self, key: Key) -> Option<usize> {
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
    ran.map_err(side_fail_of)
}

/// What a side cut that failed is for the certificate: the reference's `_clip_slopes_at` catches every `MaterializationRefusal` of `cut_domain`
/// (the clip's, and a second `(s, r)` answer of a vertex - `STATION_VALUE_CONFLICT`, outcome `BATCH_DID_NOT_VALIDATE` - whether the chord
/// stations or the merge into the facts raise it) as `PARAM_CLIP_REFUSED` and halves the step; an input the port does not carry is a decline.
fn side_fail_of(failed: CutFail) -> SideFail {
    match failed {
        CutFail::Refused(outcome, _detail) => SideFail::Refused(outcome),
        CutFail::Conflict(_) => SideFail::Refused(BATCH_DID_NOT_VALIDATE),
        CutFail::Declined(inner) => SideFail::Declined(decline("SIDE_CUT", inner.reason())),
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
    // `up != down` of the oracle compares by value: an `int` coefficient equals the same `Fraction` (a term only on one side keeps its type)
    same(&up, &down).then(|| up.scaled(inverse))
}

/// `dict(entries)`: the last value of every key.
fn last_values<'a>(entries: impl Iterator<Item = (&'a str, &'a Point)>) -> HashMap<&'a str, &'a Point, FxBuild> {
    entries.collect()
}

/// `_clip_slope_values(cut, up, down, facts_before, facts_after, facts_up, facts_down, delta)` with `delta` in lattice units.
fn slope_values(base: &CutDone, facts_before: &[((u32, Key), Value)], up: &CutDone, down: &CutDone, delta: &Rat) -> Result<Result<ClipSlopes, Refused>, Decline> {
    let inverse = Rat::one().div(delta).map_err(|_| decline("SIDE_SLOPES", "the shift is zero (ZeroDivisionError in the reference)"))?;
    let missing = || decline("SIDE_SLOPES", "a node of the cut is missing from a side cut (KeyError in the reference)");
    let mut found = ClipSlopes::default();
    let middle_cut = &base.clipped;
    fn nodes(clipped: &Clipped) -> HashMap<&str, &Point, FxBuild> {
        last_values(clipped.points.iter().map(|(key, point)| (&**key, &**point)))
    }
    fn snapped(clipped: &Clipped) -> HashMap<&str, &Point, FxBuild> {
        last_values(clipped.snapped.iter().map(|(key, point)| (key.as_str(), point)))
    }
    for (middle, high, low) in [(nodes(middle_cut), nodes(&up.clipped), nodes(&down.clipped)), (snapped(middle_cut), snapped(&up.clipped), snapped(&down.clipped))] {
        for (name, point) in &middle {
            let (Some(high), Some(low)) = (high.get(name), low.get(name)) else {
                return Err(missing());
            };
            let (Some(x), Some(y)) = (second_difference(&low.0, &point.0, &high.0, &inverse), second_difference(&low.1, &point.1, &high.1, &inverse)) else {
                return Ok(Err((PARAM_CLIP_NODE, String::new())));
            };
            if !(x.is_zero() && y.is_zero()) {
                let key = base.keys.find(name).ok_or_else(|| decline("SIDE_SLOPES", format!("the cut's node {name:.80} has no key")))?;
                found.points.insert(key, (x, y));
            }
        }
    }
    let before: HashSet<(u32, Key), FxBuild> = facts_before.iter().map(|(slot, _)| *slot).collect();
    fn fact_of<'d>(side: &'d CutDone, slot: &(u32, Key)) -> Option<&'d Point> {
        side.fact_index.get(slot).map(|at| &side.facts[*at].1)
    }
    for (slot, middle) in &base.facts {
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

/// What the tries of `_clip_slopes_at` (at most [`STEP_ATTEMPTS`]) came to: what the first try that kept the structure of the domain's cut made, with its
/// shift in lattice units, or the refusal of the last try.
pub(crate) type Attempts<P> = Result<(P, Rat), Refused>;

/// The loop of `_clip_slopes_at` from the step on. `pair(shift)` is one try at `+-shift` lattice units: the pair of side cuts, `None` when a side cut has
/// another structure than the domain's (`PARAM_CLIP_STRUCTURE_CHANGED`) or `Err` of a refused one (`PARAM_CLIP_REFUSED`, the outcome's name); both halve the
/// step, and the refusal that survives the tries is the last one's.
fn attempts_of<P>(mut step: Rat, scale: i64, mut pair: impl FnMut(&Rat) -> Result<Option<P>, SideFail>) -> Result<Attempts<P>, Decline> {
    let scale = Rat::from_i64(scale);
    let two = Rat::from_i64(2);
    let mut last: Option<Refused> = None;
    for _attempt in 0..STEP_ATTEMPTS {
        let shift = step.mul(&scale);
        match pair(&shift) {
            Ok(Some(found)) => return Ok(Ok((found, shift))),
            Ok(None) => last = Some((PARAM_CLIP_STRUCTURE_CHANGED, String::new())),
            Err(SideFail::Declined(why)) => return Err(why),
            Err(SideFail::Refused(outcome)) => last = Some((PARAM_CLIP_REFUSED, outcome.to_owned())),
        }
        step = step.div(&two).map_err(|_| decline("STEP", "two is zero"))?;
    }
    Ok(Err(last.unwrap_or((PARAM_CLIP_STRUCTURE_CHANGED, String::new()))))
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
    let Some(step) = step_for(alpha, interval)? else {
        return Ok(Err((crate::certificate::PARAM_WINDOW_NOT_CERTIFIED, String::new())));
    };
    let tried = attempts_of(step, scale, |shift| {
        let up = side_cut(ctx, sides, prefix, shift, (key_slope, fact_slope), lattice_alpha)?;
        let down = side_cut(ctx, sides, prefix, &shift.neg(), (key_slope, fact_slope), lattice_alpha)?;
        let kept = same_shape(&up.clipped, &sides.base.clipped) && same_shape(&down.clipped, &sides.base.clipped);
        Ok(kept.then_some((up, down)))
    })?;
    match tried {
        Ok(((up, down), shift)) => slope_values(&sides.base, &sides.facts_before, &up, &down, &shift),
        Err(refused) => Ok(Err(refused)),
    }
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
    triangle: Option<&Triangle>,
    name: &str,
    slope: &Pair,
    facts: Option<&VertexFacts>,
    (scale, scale_float): (&Rat, f64),
    developable: bool,
    rate: &mut f64,
    positions: &mut Vec<f64>,
) -> Result<Option<Refused>, Decline> {
    let Some(triangle) = triangle else {
        return Ok(Some((PARAM_LIFT_UNSUPPORTED, format!("vertex {name}: no source triangle"))));
    };
    let Some((leaves, numbers)) = facts else {
        return Err(decline("VERTEX_FACTS", "a moving vertex with a triangle has no facts"));
    };
    if *leaves {
        return Ok(Some((PARAM_LIFT_ON_EDGE, format!("vertex {name}"))));
    }
    for value in triangle_slope(triangle, slope, scale)? {
        // `_float` of the slope: a value with no binary64 is the reference's `OverflowError` (named in this module's family, not `INPUT`)
        positions.push(crate::fact_slopes::binary64(&value).map_err(|error| decline("FLOAT", error.reason()))?);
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
    use cftuv_core::num::{IBig, UBig};
    use cftuv_core::rat::Coef;
    use cftuv_core::sqrt_sum::Term;
    use std::sync::Arc;

    fn rat(numerator: i64, denominator: i64) -> Rat {
        Rat::reduced(IBig::from(numerator), UBig::from(denominator as u64))
    }

    fn window(status: &str, low: f64, high: Option<f64>) -> AlphaInterval {
        AlphaInterval { status: status.to_owned(), reason: String::new(), alpha: low, low, high, events: 0, clip_events: 0 }
    }

    /// `SqrtSumV1.rational(Fraction(n))`: the coefficient is a `Fraction`.
    fn fraction(n: i64) -> SqrtSum {
        SqrtSum::rational(&Rat::from_i64(n))
    }

    /// The same value with the coefficient a Python `int` (`COEF_INT`): what the exact stages hand over where nothing was divided.
    fn integer(n: i64) -> SqrtSum {
        SqrtSum::from_terms_unchecked(vec![Term { radicand: UBig::ONE, coef: Coef::int(IBig::from(n)) }])
    }

    fn pair(x: SqrtSum, y: SqrtSum) -> Pair {
        (x, y)
    }

    fn corner_triangle(normals: Option<[[f64; 3]; 3]>, twice_area: Rat) -> Triangle {
        Triangle {
            name: "t".into(),
            chart: [(Rat::from_i64(0), Rat::from_i64(0)), (Rat::from_i64(1), Rat::from_i64(0)), (Rat::from_i64(0), Rat::from_i64(1))],
            corners: [[Rat::from_i64(0), Rat::from_i64(0), Rat::from_i64(0)], [Rat::from_i64(1), Rat::from_i64(0), Rat::from_i64(0)], [Rat::from_i64(0), Rat::from_i64(1), Rat::from_i64(0)]],
            twice_area,
            bbox: [0.0, 1.0, 0.0, 1.0],
            normals,
            face: "f".into(),
        }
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
        let inverse = rat(1, 2);
        assert_eq!(second_difference(&fraction(1), &fraction(3), &fraction(5), &inverse), Some(fraction(1)));
        assert_eq!(second_difference(&fraction(1), &fraction(3), &fraction(6), &inverse), None);
        // a node that does not move has the zero slope (the reference keeps only the nonzero ones)
        assert_eq!(second_difference(&fraction(2), &fraction(2), &fraction(2), &inverse), Some(SqrtSum::zero()));
    }

    #[test]
    fn a_second_difference_compares_by_value_as_the_oracle_does() {
        // `up != down` of `_second_difference_slope`: `SqrtSumV1` terms compare by value, an `int` 2 is the `Fraction` 2. `high - middle` has
        // int terms where both are int, `middle - low` is a `Fraction` where one is: the derived `==` of the port tells them apart.
        let inverse = rat(1, 2);
        let (low, middle, high) = (fraction(1), integer(3), integer(5));
        let (up, down) = (high.sub(&middle), middle.sub(&low));
        assert_ne!(up, down, "the fixture must differ typed, or it proves nothing");
        assert!(same(&up, &down));
        assert_eq!(second_difference(&low, &middle, &high, &inverse), Some(fraction(1)));
        // and the other way round, and a difference of value still refuses
        assert_eq!(second_difference(&integer(1), &fraction(3), &integer(5), &inverse), Some(fraction(1)));
        assert_eq!(second_difference(&integer(1), &fraction(3), &integer(6), &inverse), None);
    }

    /// `(twice_area, normals, values, slopes, scale, `_normal_rate(...)`)` as the reference computes them, every float as its bits (`float.hex` of Python 3.12):
    /// the cases where a left fold from zero, a compensated sum (`sum` of floats since 3.12, `math.fsum`), a fused multiply-add and a reversed fold each
    /// answer something else than the reference. The expected bits come from `parametric._normal_rate`, not from this port.
    #[allow(clippy::type_complexity)]
    const NORMAL_RATES: [((i64, i64), [[u64; 3]; 3], [u64; 3], [u64; 3], i64, u64); 6] = [
        // left_fold_vs_compensated: 0.75
        ((1, 1), [[0x3ff0000000000000, 0x0000000000000000, 0x0000000000000000], [0x3ff0000000000000, 0x3ff0000000000000, 0x0000000000000000], [0x3ff0000000000000, 0x0000000000000000, 0x0000000000000000]], [0xc340000000000000, 0x4340000000000000, 0x3ff0000000000000], [0x3fd0000000000000, 0x0000000000000000, 0x3fe0000000000000], 1, 0x3fe8000000000000),
        // mul_add_vs_mul_then_add: 0.0
        ((1, 1), [[0x0000000000000000, 0x3ff0000000000000, 0x0000000000000000], [0xbff0000000000000, 0x0000000000000000, 0x0000000000000000], [0x3feffffffc000000, 0x0000000000000000, 0x0000000000000000]], [0x0000000000000000, 0x3ff0000000000000, 0x0000000000000000], [0x3ff0000002000000, 0x0000000000000000, 0x3ff0000000000000], 1, 0x0000000000000000),
        // random_0: 353.92165028625413
        ((43, 46), [[0x3fe541121c6e8474, 0xbfd97f85a840dde4, 0xbfae1984603f26a0], [0x3fd7f6acb25b0e44, 0xbfc5624d9619f700, 0xbfdb86643e4206b0], [0x3fe3451b1ae4e230, 0x3fb615e9edef0270, 0xbfe7aceb3aeebe54]], [0x3fe943a172a56e38, 0xbfc9fc049d008240, 0x3ff162e91c9bbd24], [0xc005327fe0faa7ce, 0x3fd569e2a8885c30, 0x4006f6bbf1edd3fa], 517, 0x40761ebf145edcf8),
        // random_1: 4092.88342430518
        ((26, 3), [[0xbfe04df4985a5314, 0xbfb0b65bf9359440, 0xbfd4e292e9d95314], [0xbfa851b10d1716a0, 0xbfef998bece7eb0a, 0x3fc14d8b0c54c6d0], [0xbfd6cd2da9209d44, 0xbfdc7ccda96349a0, 0xbfd6a4ddc6c308b0]], [0xbfe3351cc34d0120, 0xbfdf8d948cf6b6f0, 0x3fff8dff81ca4ba4], [0x3ffdf6544e61325c, 0x40046052a8b3feb4, 0xbfc63252064a08d0], 2839, 0x40aff9c45030c67b),
        // random_2: 675.1923546342663
        ((18, 7), [[0xbfe977027de0698a, 0xbfe6ad37d0fce402, 0xbfbf706d7efa1280], [0xbfcb2220f0e05e78, 0xbfc110a352d57ee8, 0xbfb33ccbb37f5d10], [0xbfe49232cfd9ce2a, 0xbfe7c9ef6a1a5404, 0xbfe6cc392c0c1cae]], [0xbf7a6ea714a9d400, 0x3ff33386329c05f8, 0xbffcb6c2385c5928], [0xbfc62000ba9eac00, 0x3fa131a968670a40, 0xc003a80fe23d5b66], 1703, 0x40851989f139fb43),
        // random_3: 2609.282752640087
        ((17, 20), [[0xbfd43839771a3c9c, 0xbfe74c1e421a77d6, 0xbfbad756865609e0], [0xbfeedb07115b7558, 0x3fe2ab2ab9f38820, 0xbfe68f106e25276a], [0x3fe84d65d58eb966, 0xbfe71f4e9406037e, 0xbfe8a1583edc7668]], [0x3ffe2ad9bbaa2e22, 0x3fe6cb139b6d4120, 0x3ffb839c4991c7a4], [0xc007c9d88c9f4a1b, 0x3fee20fb90b4f088, 0xbff3366038ba8eb9], 4048, 0x40a46290c4f43c10),
    ];

    fn floats3(bits: [u64; 3]) -> [f64; 3] {
        bits.map(f64::from_bits)
    }

    fn normal_triangle(area: (i64, i64), normals: &[[u64; 3]; 3]) -> Triangle {
        corner_triangle(Some(normals.map(floats3)), rat(area.0, area.1))
    }

    #[test]
    fn the_normal_rate_has_the_bits_of_the_reference() {
        for (at, (area, normals, values, slopes, scale, expected)) in NORMAL_RATES.iter().enumerate() {
            let triangle = normal_triangle(*area, normals);
            let found = normal_rate(&triangle, &(floats3(*values), floats3(*slopes)), *scale as f64).unwrap();
            assert_eq!(found.to_bits(), *expected, "case {at}: {found:?} against {:?}", f64::from_bits(*expected));
        }
    }

    #[test]
    fn the_normal_rate_is_zero_without_normals_and_infinite_for_a_zero_blend() {
        let numbers = ([0.25, 0.25, 0.5], [1.0, -1.0, 0.0]);
        assert_eq!(normal_rate(&corner_triangle(None, Rat::from_i64(1)), &numbers, 1.0).unwrap(), 0.0);
        let up = [0.0, 0.0, 1.0];
        let triangle = |normals: [[f64; 3]; 3]| corner_triangle(Some(normals), Rat::from_i64(1));
        // one normal everywhere: the blend turns nowhere
        assert_eq!(normal_rate(&triangle([up, up, up]), &numbers, 1.0).unwrap(), 0.0);
        assert_eq!(normal_rate(&triangle([up, up, up]), &([0.0, 0.0, 0.0], [1.0, 0.0, 0.0]), 1.0).unwrap(), f64::INFINITY);
        // a doubled area beyond a float is named
        let huge = Rat::from_int(IBig::from(10).pow(400));
        assert!(matches!(normal_rate(&corner_triangle(Some([up, up, up]), huge), &numbers, 1.0), Err(Decline::Unsupported(text)) if text.contains("NORMAL_RATE")));
    }

    #[test]
    fn the_slope_of_a_position_follows_the_chart_slope_by_the_corners() {
        // x1 along the first edge moves the lift along the second corner's direction (hand-computed from `_triangle_slope`: weights (0, -1, 1) in the order e1, e2, e0)
        let slope = (fraction(1), SqrtSum::zero());
        let found = triangle_slope(&corner_triangle(None, Rat::from_i64(1)), &slope, &Rat::from_i64(1)).unwrap();
        assert_eq!(found, [fraction(1), SqrtSum::zero(), SqrtSum::zero()]);
        let found = triangle_slope(&corner_triangle(None, Rat::from_i64(1)), &slope, &Rat::from_i64(3)).unwrap();
        assert_eq!(found, [fraction(3), SqrtSum::zero(), SqrtSum::zero()]);
        // a triangle of no area is the reference's ZeroDivisionError, declined by name
        let flat = corner_triangle(None, Rat::from_i64(0));
        assert!(matches!(triangle_slope(&flat, &slope, &Rat::from_i64(1)), Err(Decline::Unsupported(text)) if text.contains("TRIANGLE_SLOPE")));
    }

    // ---- surface_position: the loop's refusals --------------------------------------------------------------------------

    #[test]
    fn a_vertex_without_a_source_triangle_is_the_lift_unsupported_refusal() {
        let (mut rate, mut positions) = (0.0, Vec::new());
        let found = surface_position(None, "v7", &pair(fraction(1), fraction(0)), None, (&Rat::from_i64(1), 1.0), false, &mut rate, &mut positions).unwrap();
        // `ParametricRefusal(PARAM_LIFT_UNSUPPORTED, f"vertex {key}: no source triangle")`
        assert_eq!(found, Some((PARAM_LIFT_UNSUPPORTED, "vertex v7: no source triangle".to_owned())));
        assert!(positions.is_empty());
    }

    #[test]
    fn a_vertex_that_leaves_an_edge_is_the_lift_on_edge_refusal() {
        let triangle = corner_triangle(None, Rat::from_i64(1));
        let (mut rate, mut positions) = (0.0, Vec::new());
        let facts: VertexFacts = (true, None);
        let found = surface_position(Some(&triangle), "v7", &pair(fraction(1), fraction(0)), Some(&facts), (&Rat::from_i64(1), 1.0), false, &mut rate, &mut positions).unwrap();
        assert_eq!(found, Some((PARAM_LIFT_ON_EDGE, "vertex v7".to_owned())));
        assert!(positions.is_empty());
        // a moving vertex with a triangle and without facts is the port's own decline, not an answer
        let missing = surface_position(Some(&triangle), "v7", &pair(fraction(1), fraction(0)), None, (&Rat::from_i64(1), 1.0), false, &mut rate, &mut positions);
        assert!(matches!(missing, Err(Decline::Unsupported(text)) if text.contains("VERTEX_FACTS")));
    }

    #[test]
    fn a_moving_vertex_pushes_its_position_slope_and_the_largest_normal_rate_first_of_equals() {
        let (area, normals, values, slopes, scale, expected) = &NORMAL_RATES[0];
        let triangle = normal_triangle(*area, normals);
        let facts: VertexFacts = (false, Some((floats3(*values), floats3(*slopes))));
        let (mut rate, mut positions) = (0.0, Vec::new());
        let slope = pair(fraction(1), fraction(0));
        let none = surface_position(Some(&triangle), "a", &slope, Some(&facts), (&Rat::from_i64(*scale), *scale as f64), true, &mut rate, &mut positions).unwrap();
        assert_eq!(none, None);
        assert_eq!(positions, vec![*scale as f64, 0.0, 0.0]);
        assert_eq!(rate.to_bits(), *expected);
        // a smaller rate keeps the larger; not developable, the rate is not read at all
        let flat = corner_triangle(Some([[0.0, 0.0, 1.0]; 3]), Rat::from_i64(1));
        let small: VertexFacts = (false, Some(([0.25, 0.25, 0.5], [1.0, -1.0, 0.0])));
        surface_position(Some(&flat), "b", &slope, Some(&small), (&Rat::from_i64(1), 1.0), true, &mut rate, &mut positions).unwrap();
        assert_eq!(rate.to_bits(), *expected);
        assert_eq!(positions.len(), 6);
        let mut untouched = 0.0;
        surface_position(Some(&triangle), "c", &slope, Some(&facts), (&Rat::from_i64(1), 1.0), false, &mut untouched, &mut positions).unwrap();
        assert_eq!(untouched, 0.0);
    }

    #[test]
    fn a_position_slope_without_a_binary64_is_named_in_the_certificate_family() {
        let triangle = corner_triangle(None, Rat::from_i64(1));
        let huge = SqrtSum::rational(&Rat::from_int(IBig::from(10).pow(400)));
        let facts: VertexFacts = (false, None);
        let (mut rate, mut positions) = (0.0, Vec::new());
        let found = surface_position(Some(&triangle), "v", &pair(huge, fraction(0)), Some(&facts), (&Rat::from_i64(1), 1.0), false, &mut rate, &mut positions);
        let Err(Decline::Unsupported(text)) = found else { panic!("a slope beyond a float must decline by name") };
        assert!(text.starts_with(&format!("{CERTIFICATE_SURFACE_DECLINE}:FLOAT:")), "{text}");
    }

    #[test]
    fn a_key_the_two_tables_name_differently_is_an_internal_decline() {
        let mut keys = KeyTable::new();
        let a = keys.key("a").unwrap();
        let chart: Vec<Option<Point>> = vec![Some((fraction(1), fraction(2))), None];
        assert_eq!(point_after_of(&chart, &keys, a, "a").unwrap(), &(fraction(1), fraction(2)));
        // not a point after the cut: the reference's `KeyError`, declined (the handle's own answer is the oracle)
        assert!(matches!(point_after_of(&chart, &keys, 1, "b"), Err(Decline::Unsupported(text)) if text.contains("POINT_AFTER")));
        assert!(matches!(point_after_of(&chart, &keys, 5, "b"), Err(Decline::Unsupported(_))));
        // the tables went apart: a defect of the port, named
        assert!(matches!(point_after_of(&chart, &keys, a, "other"), Err(Decline::Internal(text)) if text.contains("CERTIFICATE_SURFACE:POINT_AFTER")));
    }

    // ---- the tries: `_clip_slopes_at` -----------------------------------------------------------------------------------

    /// One run of [`attempts_of`] on a script of results (`Ok(true)`: the structure kept), the shifts it asked, in order.
    fn tried(script: Vec<Result<bool, SideFail>>, step: Rat, scale: i64) -> (Result<Attempts<usize>, Decline>, Vec<Rat>) {
        let mut asked = Vec::new();
        let mut script = script.into_iter();
        let found = attempts_of(step, scale, |shift| {
            asked.push(shift.clone());
            match script.next().expect("a try beyond the script") {
                Ok(true) => Ok(Some(asked.len())),
                Ok(false) => Ok(None),
                Err(fail) => Err(fail),
            }
        });
        (found, asked)
    }

    #[test]
    fn the_first_try_that_keeps_the_structure_is_the_answer_at_its_own_shift() {
        // `step * scale` lattice units of the try that stood, the step untouched on the first
        let (found, asked) = tried(vec![Ok(true)], rat(1, 8), 4);
        assert_eq!(found.unwrap().unwrap(), (1, rat(1, 2)));
        assert_eq!(asked, vec![rat(1, 2)]);
    }

    #[test]
    fn a_refused_cut_or_a_changed_structure_halves_the_step_and_tries_again() {
        // refused, then another structure, then kept: three tries at 1, 1/2, 1/4 of the first shift, the third is the answer
        let (found, asked) = tried(vec![Err(SideFail::Refused("CLIP_PIECE_LEFT_ITS_TRIANGLE")), Ok(false), Ok(true)], Rat::one(), 2);
        assert_eq!(found.unwrap().unwrap(), (3, rat(1, 2)));
        assert_eq!(asked, vec![rat(2, 1), rat(1, 1), rat(1, 2)]);
    }

    #[test]
    fn the_refusal_that_survives_three_tries_is_the_last_ones() {
        let refused = |name: &'static str| Err(SideFail::Refused(name));
        // refused throughout: the outcome of the last
        let (found, asked) = tried(vec![refused("A"), refused("B"), refused("TESSELLATION_DID_NOT_CLOSE")], Rat::one(), 1);
        assert_eq!(found.unwrap().unwrap_err(), (PARAM_CLIP_REFUSED, "TESSELLATION_DID_NOT_CLOSE".to_owned()));
        assert_eq!(asked.len() as u32, STEP_ATTEMPTS);
        // the last try a changed structure after refusals: the structure refusal, without detail
        let (found, _) = tried(vec![refused("A"), refused("B"), Ok(false)], Rat::one(), 1);
        assert_eq!(found.unwrap().unwrap_err(), (PARAM_CLIP_STRUCTURE_CHANGED, String::new()));
        // the last try a refusal after a changed structure: the refusal
        let (found, _) = tried(vec![Ok(false), Ok(false), refused("BATCH_DID_NOT_VALIDATE")], Rat::one(), 1);
        assert_eq!(found.unwrap().unwrap_err(), (PARAM_CLIP_REFUSED, "BATCH_DID_NOT_VALIDATE".to_owned()));
    }

    #[test]
    fn a_decline_of_a_side_cut_ends_the_tries_at_once() {
        let why = Decline::Unsupported("NOT_PORTED:CERTIFICATE_SURFACE:SIDE_CUT: x".to_owned());
        let (found, asked) = tried(vec![Err(SideFail::Refused("A")), Err(SideFail::Declined(why))], Rat::one(), 1);
        assert!(matches!(found, Err(Decline::Unsupported(text)) if text.contains("SIDE_CUT")));
        assert_eq!(asked.len(), 2);
    }

    #[test]
    fn a_conflict_of_a_side_cut_is_the_reference_refusal_and_not_a_decline() {
        // `MaterializationRefusal(BATCH_DID_NOT_VALIDATE)` of `cut_domain` is caught by `_clip_slopes_at`: refused, the step halves
        let conflict = side_fail_of(CutFail::Conflict(Decline::Unsupported("STATION_VALUE_CONFLICT".to_owned())));
        assert!(matches!(conflict, SideFail::Refused(BATCH_DID_NOT_VALIDATE)));
        assert!(matches!(side_fail_of(CutFail::Refused("TESSELLATION_DID_NOT_CLOSE", String::new())), SideFail::Refused("TESSELLATION_DID_NOT_CLOSE")));
        assert!(matches!(side_fail_of(CutFail::Declined(Decline::Input("x".to_owned()))), SideFail::Declined(Decline::Unsupported(text)) if text.contains("SIDE_CUT")));
        let (found, asked) = tried(vec![Err(conflict), Ok(true)], Rat::one(), 1);
        assert_eq!(found.unwrap().unwrap(), (2, rat(1, 2)));
        assert_eq!(asked, vec![rat(1, 1), rat(1, 2)]);
    }

    // ---- the structure and the slopes of hand-built cuts -----------------------------------------------------------------

    fn names(items: &[&str]) -> Vec<Rc<str>> {
        items.iter().map(|name| Rc::from(*name)).collect()
    }

    fn keyed(items: &[(&str, i64, i64)]) -> Vec<KeyedPoint> {
        items.iter().map(|(name, x, y)| (Rc::from(*name), Arc::new((fraction(*x), fraction(*y))))).collect()
    }

    fn clipped(polygons: Vec<Vec<Vec<Rc<str>>>>, points: &[(&str, i64, i64)], snapped: &[(&str, i64, i64)]) -> Clipped {
        Clipped {
            polygons,
            cycles: vec![keyed(points)],
            vertex_lists: vec![keyed(points)],
            extra_lists: vec![Vec::new()],
            points: keyed(points),
            snapped: snapped.iter().map(|(name, x, y)| ((*name).to_owned(), (fraction(*x), fraction(*y)))).collect(),
            lifted: Vec::new(),
            counters: Vec::new(),
            note: String::new(),
            origins: Vec::new(),
        }
    }

    #[test]
    fn the_shape_of_a_cut_is_its_keys_and_polygons_and_not_its_values() {
        let square = vec![vec![names(&["a", "b", "c"])]];
        let base = clipped(square.clone(), &[("a", 0, 0), ("b", 1, 0), ("c", 0, 1)], &[("s", 5, 5)]);
        // the values may move: that is what a side cut is for
        assert!(same_shape(&base, &clipped(square.clone(), &[("a", 7, 7), ("b", 1, 9), ("c", 0, 1)], &[("s", 6, 6)])));
        // a polygon of other keys, or in another order of its ring
        assert!(!same_shape(&base, &clipped(vec![vec![names(&["a", "c", "b"])]], &[("a", 0, 0), ("b", 1, 0), ("c", 0, 1)], &[("s", 5, 5)])));
        // the order of the points is the order of the dictionary of the reference (`tuple(clipped.points)`)
        assert!(!same_shape(&base, &clipped(square.clone(), &[("b", 1, 0), ("a", 0, 0), ("c", 0, 1)], &[("s", 5, 5)])));
        // a node more or less, a snapped point more or less or other
        assert!(!same_shape(&base, &clipped(square.clone(), &[("a", 0, 0), ("b", 1, 0)], &[("s", 5, 5)])));
        assert!(!same_shape(&base, &clipped(square.clone(), &[("a", 0, 0), ("b", 1, 0), ("c", 0, 1)], &[("t", 5, 5)])));
        assert!(!same_shape(&base, &clipped(square, &[("a", 0, 0), ("b", 1, 0), ("c", 0, 1)], &[])));
        // the keys of a cycle compared without their points
        let mut other = clipped(vec![vec![names(&["a", "b", "c"])]], &[("a", 0, 0), ("b", 1, 0), ("c", 0, 1)], &[("s", 5, 5)]);
        other.cycles = vec![keyed(&[("b", 1, 0), ("a", 0, 0), ("c", 0, 1)])];
        assert!(!same_shape(&base, &other));
    }

    fn done(points: &[(&str, i64, i64)], snapped: &[(&str, i64, i64)], facts: &[((u32, &str), (i64, i64))]) -> CutDone {
        let mut keys = KeyTable::new();
        for (name, ..) in points.iter().chain(snapped) {
            keys.key(name).unwrap();
        }
        let rows: Vec<((u32, Key), Point)> = facts.iter().map(|((region, name), (s, r))| ((*region, keys.key(name).unwrap()), (fraction(*s), fraction(*r)))).collect();
        let index = rows.iter().enumerate().map(|(at, (slot, _))| (*slot, at)).collect();
        CutDone { clipped: clipped(vec![vec![names(&["a"])]], points, snapped), keys, snapped: Vec::new(), lifted: Vec::new(), refined: Vec::new(), facts: rows, fact_index: index }
    }

    #[test]
    fn the_slopes_of_a_clip_are_the_second_differences_over_the_shift() {
        // delta 2 lattice units; `_second_difference_slope`: (high - middle == middle - low) * (1 / delta). x of a: 1, 3, 5 -> 1; y of a: 4, 4, 4 -> 0 (a slope of
        // zero is not kept); x of b: 0 throughout; snapped s: y 10, 12, 14 -> 1
        let base = done(&[("a", 3, 4), ("b", 0, 0)], &[("s", 0, 12)], &[]);
        let up = done(&[("a", 5, 4), ("b", 0, 0)], &[("s", 0, 14)], &[]);
        let down = done(&[("a", 1, 4), ("b", 0, 0)], &[("s", 0, 10)], &[]);
        let found = slope_values(&base, &[], &up, &down, &Rat::from_i64(2)).unwrap().unwrap();
        let (a, s) = (base.keys.find("a").unwrap(), base.keys.find("s").unwrap());
        assert_eq!(found.points.len(), 2);
        assert_eq!(found.points[&a], (fraction(1), SqrtSum::zero()));
        assert_eq!(found.points[&s], (SqrtSum::zero(), fraction(1)));
        assert!(found.facts.is_empty());
    }

    #[test]
    fn a_node_that_is_not_affine_in_the_shift_is_the_clip_node_refusal() {
        let base = done(&[("a", 3, 4)], &[], &[]);
        let up = done(&[("a", 6, 4)], &[], &[]);
        let down = done(&[("a", 1, 4)], &[], &[]);
        let found = slope_values(&base, &[], &up, &down, &Rat::from_i64(2)).unwrap();
        assert_eq!(found.err(), Some((PARAM_CLIP_NODE, String::new())));
        // a snapped point is read the same
        let (base, up, down) = (done(&[], &[("s", 0, 3)], &[]), done(&[], &[("s", 0, 6)], &[]), done(&[], &[("s", 0, 1)], &[]));
        assert_eq!(slope_values(&base, &[], &up, &down, &Rat::from_i64(2)).unwrap().err(), Some((PARAM_CLIP_NODE, String::new())));
    }

    #[test]
    fn a_node_the_side_cut_lacks_is_a_decline_not_an_answer() {
        let base = done(&[("a", 3, 4)], &[], &[]);
        let up = done(&[("z", 5, 4)], &[], &[]);
        let down = done(&[("a", 1, 4)], &[], &[]);
        assert!(matches!(slope_values(&base, &[], &up, &down, &Rat::from_i64(2)), Err(Decline::Unsupported(text)) if text.contains("SIDE_SLOPES")));
    }

    #[test]
    fn the_facts_a_clip_added_have_slopes_and_the_ones_it_found_are_skipped() {
        // the fact of slot (0, a) is the clip's own (not in `facts_before`): s 1, 3, 5 -> 1, r 2, 2, 2 -> 0 (kept as a pair, the reference keeps zero pairs of facts);
        // the fact of (0, b) was before the cut, its non-affine values are not read
        let before = done(&[("a", 0, 0), ("b", 0, 0)], &[], &[((0, "b"), (7, 7))]);
        let kept: Vec<((u32, Key), Value)> = before.facts.iter().map(|(slot, value)| (*slot, Rc::new(value.clone()))).collect();
        let base = done(&[("a", 0, 0), ("b", 0, 0)], &[], &[((0, "b"), (7, 7)), ((0, "a"), (3, 2))]);
        let up = done(&[("a", 0, 0), ("b", 0, 0)], &[], &[((0, "b"), (99, 7)), ((0, "a"), (5, 2))]);
        let down = done(&[("a", 0, 0), ("b", 0, 0)], &[], &[((0, "b"), (1, 7)), ((0, "a"), (1, 2))]);
        let found = slope_values(&base, &kept, &up, &down, &Rat::from_i64(2)).unwrap().unwrap();
        let slot = (0, base.keys.find("a").unwrap());
        assert_eq!(found.facts.len(), 1);
        assert_eq!(found.facts[&slot], (fraction(1), SqrtSum::zero()));
        assert!(found.points.is_empty());
    }

    #[test]
    fn a_fact_that_is_not_affine_is_the_clip_fact_refusal() {
        let base = done(&[("a", 0, 0)], &[], &[((0, "a"), (3, 2))]);
        let up = done(&[("a", 0, 0)], &[], &[((0, "a"), (5, 2))]);
        let down = done(&[("a", 0, 0)], &[], &[((0, "a"), (1, 3))]);
        assert_eq!(slope_values(&base, &[], &up, &down, &Rat::from_i64(2)).unwrap().err(), Some((PARAM_CLIP_FACT, String::new())));
        // a fact the side cut lacks is a decline
        let short = done(&[("a", 0, 0)], &[], &[]);
        assert!(matches!(slope_values(&base, &[], &short, &down, &Rat::from_i64(2)), Err(Decline::Unsupported(text)) if text.contains("SIDE_SLOPES")));
        // the shift of zero is the reference's ZeroDivisionError
        assert!(matches!(slope_values(&base, &[], &up, &down, &Rat::from_i64(0)), Err(Decline::Unsupported(text)) if text.contains("SIDE_SLOPES")));
    }

    #[test]
    fn the_slopes_compare_by_value_across_the_int_and_the_fraction() {
        // a middle with `int` coefficients between two `Fraction` sides is a slope, as in the oracle (`up != down` on `SqrtSumV1` is by value)
        let mut base = done(&[("a", 3, 4)], &[], &[]);
        base.clipped.points = vec![(Rc::from("a"), Arc::new((integer(3), integer(4))))];
        let up = done(&[("a", 5, 4)], &[], &[]);
        let down = done(&[("a", 1, 4)], &[], &[]);
        let found = slope_values(&base, &[], &up, &down, &Rat::from_i64(2)).unwrap().unwrap();
        assert_eq!(found.points[&base.keys.find("a").unwrap()], (fraction(1), SqrtSum::zero()));
    }
}