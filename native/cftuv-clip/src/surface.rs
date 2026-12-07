//! `BoundSurfaceLiftV1.lift_named` for many points (`assemble.lift_vertices` on a bound surface, SURFACE_LIFT_NATIVE_V1) and the exact
//! facts of a moving vertex the drag certificate reads (`parametric._surface_vertex_facts`, the same law).
//!
//! The oracle is `materialize/lift_surface.py`: `locate` (the window, the box prefilter, `_inside` with its signs paid on the plane's
//! budget), `lift_known` (position, triangle name, offset normal) and the counters `LOCATIONS`, `CANDIDATES`, `PREDICATES`, `ON_EDGE`.
//! A point that lies in no triangle continues to `_nearest` (the nearest triangle by the exact square of the exit within
//! `EXTRAPOLATION_CELL_BOUND`, CHORD_BUDGET_FROM_OFFSET_V1 ported it with `_bounded_values` and the counters `EXTRAPOLATED`, `AMBIGUOUS`,
//! `EXACT_TIES` and `_max_outside`); a point beyond every continuation is the oracle's named refusal, which the operation leaves to the
//! oracle on the untouched state ([`ClipError::Unsupported`]). Nothing here writes a host object: the normal writes are returned in call
//! order with the positions.

use cftuv_core::exact::{self, ExactCtx};
use cftuv_core::num::IBig;
use cftuv_core::rat::Rat;
use cftuv_core::sqrt_sum::{SqrtSum, SIGN_FILTER_BITS};

use crate::error::{ClipError, ClipResult};
use crate::lift::{lift_known_with, sqrt_sum_binary64, Lifted};
use crate::numeric::{float_of, window, ENCLOSURE_BITS};
use crate::plane::{edge_value, Plane};
use crate::point::Point;

/// What one call adds to the plane's `_tally` (the counters `locate` and `_nearest` move) and the largest float exit of a continued
/// point (`_max_outside` becomes `max(_max_outside, max_outside)`; `None` when no point was continued).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct SurfaceTally {
    pub locations: u64,
    pub candidates: u64,
    pub predicates: u64,
    pub on_edge: u64,
    pub extrapolated: u64,
    pub ambiguous: u64,
    pub exact_ties: u64,
    pub max_outside: Option<f64>,
}

/// `lift_surface.EXTRAPOLATION_CELL_BOUND`: how far (in lattice cells) a point may lie outside its continuation triangle.
pub const EXTRAPOLATION_CELL_BOUND: i64 = 2;

/// The name of the refusal of a point beyond the continuation of every triangle (the oracle names its own refusal
/// `SURFACE_LIFT_POINT_OUTSIDE_PROJECTED_TRIANGULATION` with its counters).
pub const OUTSIDE_ALL_TRIANGLES: &str = "SURFACE_LIFT_NATIVE_V1: a point beyond the continuation of every triangle of the plane (the refusal is the oracle's)";

/// `_inside(triangle, point)`: the three orientation values when the point is in the closed triangle, else `None`. Each value's sign is paid
/// in the oracle's order and the scan stops at the first value on the wrong side, as the oracle's does.
fn inside(ctx: &mut ExactCtx<'_>, plane: &Plane, index: usize, x: &SqrtSum, y: &SqrtSum, tally: &mut SurfaceTally) -> ClipResult<Option<[SqrtSum; 3]>> {
    let triangle = &plane.triangles[index];
    let direction: i32 = if triangle.twice_area.signum() > 0 { 1 } else { -1 };
    let mut values: Vec<SqrtSum> = Vec::with_capacity(3);
    for edge in 0..3 {
        let value = edge_value(&triangle.chart[edge], &triangle.chart[(edge + 1) % 3], x, y);
        tally.predicates += 1;
        if i32::from(exact::sign(ctx, &value, SIGN_FILTER_BITS)?) * direction < 0 {
            return Ok(None);
        }
        values.push(value);
    }
    let [a, b, c]: [SqrtSum; 3] = values.try_into().map_err(|_| ClipError::Unsupported("three orientation values".into()))?;
    Ok(Some([a, b, c]))
}

/// `_bounded_values(triangle, point)`: the three orientation values and the exact square of the largest exit `e²/|edge|²` over the
/// edges the point violates, when every exit is within `EXTRAPOLATION_CELL_BOUND`, else `None`. Signs and predicates in the oracle's order.
fn bounded_values(ctx: &mut ExactCtx<'_>, plane: &Plane, index: usize, x: &SqrtSum, y: &SqrtSum, tally: &mut SurfaceTally) -> ClipResult<Option<([SqrtSum; 3], Option<SqrtSum>)>> {
    let triangle = &plane.triangles[index];
    let direction: i32 = if triangle.twice_area.signum() > 0 { 1 } else { -1 };
    let bound_square = Rat::from_int(IBig::from(EXTRAPOLATION_CELL_BOUND * EXTRAPOLATION_CELL_BOUND));
    let mut values: Vec<SqrtSum> = Vec::with_capacity(3);
    let mut outside: Option<SqrtSum> = None;
    for edge in 0..3 {
        let (start, end) = (&triangle.chart[edge], &triangle.chart[(edge + 1) % 3]);
        let value = edge_value(start, end, x, y);
        tally.predicates += 1;
        let violated = i32::from(exact::sign(ctx, &value, SIGN_FILTER_BITS)?) * direction < 0;
        values.push(value);
        if !violated {
            continue;
        }
        let value = &values[edge];
        // the distance to the edge's line `|e| / |edge|` is within B exactly when `e² <= B²·|edge|²`: exact, no root
        let (dx, dy) = (end.0.sub(&start.0), end.1.sub(&start.1));
        let length_squared = dx.mul(&dx).add(&dy.mul(&dy));
        let square = value.mul(value, ctx.products);
        let gap = SqrtSum::rational(&bound_square.mul(&length_squared)).sub(&square);
        tally.predicates += 1;
        if exact::sign(ctx, &gap, SIGN_FILTER_BITS)? < 0 {
            return Ok(None);
        }
        let inverse = Rat::one().div(&length_squared).map_err(|_| ClipError::Unsupported("SURFACE_LIFT_NATIVE_V1: an edge of length zero".into()))?;
        let distance = square.scaled(&inverse);
        let wider = match &outside {
            None => true,
            Some(widest) => {
                tally.predicates += 1;
                exact::sign(ctx, &distance.sub(widest), SIGN_FILTER_BITS)? > 0
            }
        };
        if wider {
            outside = Some(distance);
        }
    }
    let [a, b, c]: [SqrtSum; 3] = values.try_into().map_err(|_| ClipError::Unsupported("three orientation values".into()))?;
    Ok(Some(([a, b, c], outside)))
}

/// `_nearest(point)`: the triangle the point exceeds by at most `EXTRAPOLATION_CELL_BOUND`, the nearest by the EXACT square of the exit
/// (ties to the earlier triangle of the plane's order, which is the order of names), with its values, or `None`. The counters
/// `AMBIGUOUS` / `EXACT_TIES` and the float `sqrt(float(high))` of the winner's exit enclosure (`_max_outside`) are the oracle's.
fn nearest(ctx: &mut ExactCtx<'_>, plane: &Plane, x: &SqrtSum, y: &SqrtSum, tally: &mut SurfaceTally) -> ClipResult<Option<(usize, [SqrtSum; 3])>> {
    let [x_low, x_high, y_low, y_high] = window(x, y)?;
    let margin = EXTRAPOLATION_CELL_BOUND as f64;
    let mut best: Option<(Option<SqrtSum>, usize, [SqrtSum; 3])> = None;
    let mut admissible = 0u64;
    let mut tied = false;
    for (index, triangle) in plane.triangles.iter().enumerate() {
        let [x_min, x_max, y_min, y_max] = triangle.bbox;
        if x_high < x_min - margin || x_low > x_max + margin || y_high < y_min - margin || y_low > y_max + margin {
            continue;
        }
        tally.candidates += 1;
        let Some((values, outside)) = bounded_values(ctx, plane, index, x, y, tally)? else {
            continue;
        };
        admissible += 1;
        let Some((widest, _, _)) = &best else {
            best = Some((outside, index, values));
            continue;
        };
        tally.predicates += 1;
        // `(outside - best[0]).sign()`: `None` is the oracle's `None` exit, which only a point inside every edge has; such a point was located
        let order = match (&outside, widest) {
            (Some(here), Some(there)) => exact::sign(ctx, &here.sub(there), SIGN_FILTER_BITS)?,
            _ => return Err(ClipError::Unsupported("SURFACE_LIFT_NATIVE_V1: a continuation candidate without an exit".into())),
        };
        if order < 0 {
            best = Some((outside, index, values));
            tied = false;
        } else if order == 0 {
            tied = true;
        }
    }
    let Some((outside, index, values)) = best else {
        return Ok(None);
    };
    if admissible > 1 {
        tally.ambiguous += 1;
        tally.exact_ties += u64::from(tied);
    }
    let outside = outside.ok_or_else(|| ClipError::Unsupported("SURFACE_LIFT_NATIVE_V1: a continuation without an exit".into()))?;
    let (_, high) = outside.enclosure(ENCLOSURE_BITS);
    let root = float_of(&high)?.sqrt();
    tally.max_outside = Some(tally.max_outside.map_or(root, |seen| if root > seen { root } else { seen }));
    Ok(Some((index, values)))
}

/// `locate(point)`: the first triangle (in the plane's order) whose box meets the point's window and that holds the point, with its three
/// values; a point in no triangle continues to `_nearest` (counted `EXTRAPOLATED`), and a point beyond it is the oracle's named refusal,
/// which the port leaves to the oracle ([`OUTSIDE_ALL_TRIANGLES`]).
pub fn locate(ctx: &mut ExactCtx<'_>, plane: &Plane, x: &SqrtSum, y: &SqrtSum, tally: &mut SurfaceTally) -> ClipResult<(usize, [SqrtSum; 3])> {
    tally.locations += 1;
    let [x_low, x_high, y_low, y_high] = window(x, y)?;
    for (index, triangle) in plane.triangles.iter().enumerate() {
        let [x_min, x_max, y_min, y_max] = triangle.bbox;
        if x_high < x_min || x_low > x_max || y_high < y_min || y_low > y_max {
            continue;
        }
        tally.candidates += 1;
        if let Some(values) = inside(ctx, plane, index, x, y, tally)? {
            if values.iter().any(SqrtSum::is_zero) {
                tally.on_edge += 1;
            }
            return Ok((index, values));
        }
    }
    if let Some(found) = nearest(ctx, plane, x, y, tally)? {
        tally.extrapolated += 1;
        return Ok(found);
    }
    Err(ClipError::Unsupported(OUTSIDE_ALL_TRIANGLES.to_string()))
}

/// `{key: plane.lift_named(point)}` for every point in order: the lifts (position, triangle name, offset normal; the normal is also the
/// write `_normal_by_position[position] = normal` the caller applies in this order) and what the counters gained.
pub fn lift_points(ctx: &mut ExactCtx<'_>, plane: &Plane, points: &[(String, Point)]) -> ClipResult<(Vec<Lifted>, SurfaceTally)> {
    let mut tally = SurfaceTally::default();
    let mut lifted = Vec::with_capacity(points.len());
    for (_key, (x, y)) in points {
        let (index, values) = locate(ctx, plane, x, y, &mut tally)?;
        lifted.push(lift_known_with(&plane.triangles[index], plane.lift_factors(index)?, [&values[0], &values[1], &values[2]])?);
    }
    Ok((lifted, tally))
}

/// `parametric._surface_vertex_facts(triangle, point, slope, floats)`: whether the moving point lies on an edge of its triangle that it
/// leaves (`_leaves_edge`), and, when `floats`, the binary64 of the three orientation values (`values_in`) and of their three slopes
/// (`_edge_slope`), each the midpoint of its 64-bit enclosure (`parametric._float`). Exact arithmetic only: no sign, no budget, no memory.
pub fn vertex_facts(plane: &Plane, index: usize, point: &Point, slope: &Point, floats: bool) -> ClipResult<(bool, Option<([f64; 3], [f64; 3])>)> {
    let triangle = &plane.triangles[index];
    let (x1, y1) = slope;
    let mut leaves = false;
    let mut values = [0.0f64; 3];
    let mut slopes = [0.0f64; 3];
    for edge in 0..3 {
        let start = &triangle.chart[edge];
        let end = &triangle.chart[(edge + 1) % 3];
        let dx = end.0.sub(&start.0);
        let dy = end.1.sub(&start.1);
        // `_edge_slope`: `y1.scaled(dx) - x1.scaled(dy)`
        let moving = y1.scaled(&dx).sub(&x1.scaled(&dy));
        let value = edge_value(start, end, &point.0, &point.1);
        if !moving.is_zero() && value.is_zero() {
            leaves = true;
        }
        if floats {
            values[edge] = sqrt_sum_binary64(&value)?;
            slopes[edge] = sqrt_sum_binary64(&moving)?;
        }
    }
    Ok((leaves, floats.then_some((values, slopes))))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::plane::Triangle;

    fn rat(n: i64) -> Rat {
        Rat::from_int(IBig::from(n))
    }

    fn triangle(name: &str, chart: [(i64, i64); 3]) -> Triangle {
        let xs = chart.map(|point| point.0 as f64);
        let ys = chart.map(|point| point.1 as f64);
        let bbox = [xs.iter().cloned().fold(f64::INFINITY, f64::min), xs.iter().cloned().fold(f64::NEG_INFINITY, f64::max), ys.iter().cloned().fold(f64::INFINITY, f64::min), ys.iter().cloned().fold(f64::NEG_INFINITY, f64::max)];
        let chart = chart.map(|(x, y)| (rat(x), rat(y)));
        let twice_area = chart[1].0.sub(&chart[0].0).mul(&chart[2].1.sub(&chart[0].1)).sub(&chart[1].1.sub(&chart[0].1).mul(&chart[2].0.sub(&chart[0].0)));
        let corners = [[rat(0), rat(0), rat(0)], [rat(1), rat(0), rat(0)], [rat(0), rat(1), rat(0)]];
        Triangle { name: name.to_string(), chart, corners, twice_area, bbox, normals: None, face: String::new() }
    }

    fn located(plane: &Plane, x: i64, y: i64) -> (ClipResult<usize>, SurfaceTally) {
        use cftuv_canon::{CanonMemory, WorkBudget};
        use cftuv_core::products::ProductMemo;
        use cftuv_core::sqrt_sum::SignCounts;

        let (mut memory, mut budget, mut counts, mut products) = (CanonMemory::new(), WorkBudget::unlimited(), SignCounts::default(), ProductMemo::new());
        let mut ctx = ExactCtx { memory: &mut memory, budget: &mut budget, counts: &mut counts, products: &mut products };
        let mut tally = SurfaceTally::default();
        let found = locate(&mut ctx, plane, &SqrtSum::rational(&rat(x)), &SqrtSum::rational(&rat(y)), &mut tally).map(|(index, _)| index);
        (found, tally)
    }

    #[test]
    fn a_point_just_outside_is_continued_into_the_nearest_triangle_and_a_far_point_is_refused() {
        // two triangles sharing the diagonal of the square (0,0)-(4,4); (5, 1) is 1 cell right of the lower one and far from the upper one
        let plane = Plane::new(vec![triangle("a", [(0, 0), (4, 0), (4, 4)]), triangle("b", [(0, 0), (4, 4), (0, 4)])]);
        let (found, tally) = located(&plane, 5, 1);
        assert_eq!(found.unwrap(), 0);
        assert_eq!((tally.extrapolated, tally.ambiguous, tally.exact_ties), (1, 0, 0));
        assert_eq!(tally.max_outside, Some(1.0));
        // (2, -1) below the lower triangle and (-1, 2) left of the upper one: one candidate each
        assert_eq!(located(&plane, 2, -1).0.unwrap(), 0);
        assert_eq!(located(&plane, -1, 2).0.unwrap(), 1);
        // (5, 5) beyond the shared corner: 1 cell from `a` (x = 4) and from `b` (y = 4): an exact tie, the earlier triangle wins
        let (found, tally) = located(&plane, 5, 5);
        assert_eq!(found.unwrap(), 0);
        assert_eq!((tally.extrapolated, tally.ambiguous, tally.exact_ties), (1, 1, 1));
        // three cells out is beyond `EXTRAPOLATION_CELL_BOUND`: the oracle's refusal
        let (found, tally) = located(&plane, 7, 1);
        assert!(matches!(found, Err(ClipError::Unsupported(text)) if text == OUTSIDE_ALL_TRIANGLES));
        assert_eq!((tally.extrapolated, tally.max_outside), (0, None));
    }

    #[test]
    fn a_point_on_an_edge_it_does_not_leave_is_not_leaving() {
        let plane = Plane::new(vec![triangle("t", [(0, 0), (4, 0), (0, 4)])]);
        let on_bottom = (SqrtSum::rational(&rat(2)), SqrtSum::rational(&rat(0)));
        let along = (SqrtSum::rational(&rat(1)), SqrtSum::rational(&rat(0)));
        let up = (SqrtSum::rational(&rat(0)), SqrtSum::rational(&rat(1)));
        assert!(!vertex_facts(&plane, 0, &on_bottom, &along, false).unwrap().0);
        assert!(vertex_facts(&plane, 0, &on_bottom, &up, false).unwrap().0);
        let (_, floats) = vertex_facts(&plane, 0, &on_bottom, &up, true).unwrap();
        let (values, slopes) = floats.unwrap();
        assert_eq!(values[0], 0.0);
        assert_eq!(slopes[0], 4.0);
    }
}
