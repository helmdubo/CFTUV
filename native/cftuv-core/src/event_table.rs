//! `materialize.interval._build_table` (EVENT_TABLE_NATIVE_V1): the alpha events of one preparation under one lift law, float for float.
//!
//! The reference stays the oracle (`kernel/src/cftuv_envelope/materialize/interval.py`; the functions mirrored here are pinned by digest in
//! `materialize_hot_op.EVENT_TABLE_FUNCTIONS`). This is the same binary64 interval arithmetic in the same order: outward rounding by `next_down` /
//! `next_up` (`math.nextafter`), `min` and `max` folded as CPython folds them (the first item stays unless a later one compares below / above it),
//! the source lines in first-insertion order and the corners sorted, the same grids, the candidates of a grid query visited in ascending number
//! order (the reference sorts them too), and a stable sort by the low end. Wherever the reference raises (`float(int)` beyond binary64, a zero
//! divisor, the square root of a negative `q`, `floor` of a quotient that is not finite, `max` of an empty face) or computes what the port does
//! not carry (a line coefficient that is not an integer, a `nan` low end the sort would order by comparisons alone), the port declines by name
//! and the reference answers; it never answers where the reference would raise, because it walks the reference's order and declines at the
//! first statement that would.

use std::collections::{BTreeSet, HashMap, HashSet};

use crate::coverage::Face;
use crate::float_filter::{centre_and_bound, line_estimate, orientation_sign};
use crate::num::{self, IBig, UBig};
use crate::pyfloat::{int_to_f64, rat_to_f64};
use crate::rat::Rat;
use crate::sqrt_sum::SqrtSum;

/// `interval.PAIR_LIMIT`: more (face edge, source line) pairs than this and the table is refused.
pub const PAIR_LIMIT: u64 = 600_000;
/// `interval._COORDINATE_LIMIT`: integer source coordinates below it are exact in binary64.
const COORDINATE_LIMIT: u64 = 1 << 40;
/// `float(clip_snap.NODE_EDGE_SNAP_CELLS)`.
const SNAP_CELLS: f64 = 1.0;
/// `1.0 - 2.3e-16` and `1.0 + 2.3e-16` of `_sqrt_interval`, rounded as Python rounds them.
const ROOT_LOW: f64 = 1.0 - 2.3e-16;
const ROOT_HIGH: f64 = 1.0 + 2.3e-16;
/// The most grid cells one query box may walk before the port declines (the reference would walk them all, for as long as it takes).
const CELL_LIMIT: i128 = 1 << 22;
/// `interval.MAX_GRID_CELLS` (EVENT_GRID_CELL_LIMIT_V1): the boxes of one grid walking more cells than this together and the table is refused
/// (`Refusal::Grid`), before the box that crosses it is walked. Not above [`CELL_LIMIT`]: a box the port would decline is refused first.
pub const MAX_GRID_CELLS: i128 = 1 << 20;

/// `(low, high)` binary64 bounds.
pub type Interval = (f64, f64);

/// A decline of the port: the reference answers (it raises there, or computes what the port does not carry).
pub type Decline = String;

/// Why the reference refuses the table (`EventTableV1.refusal`), numbered as the shim maps them onto `interval.REASON_*`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Refusal {
    Partition = 0,
    Lines = 1,
    Face = 2,
    Pairs = 3,
    Grid = 4,
}

/// The arrays of an `EventTableV1` that was computed.
#[derive(Debug, Clone, PartialEq)]
pub struct EventTable {
    pub lo: Vec<f64>,
    pub hi: Vec<f64>,
    pub running_hi: Vec<f64>,
    pub vertex_events: usize,
    pub clip_events: usize,
    pub arrival_lo: Vec<f64>,
    pub arrival_hi: Vec<f64>,
    pub arrival_running_hi: Vec<f64>,
}

/// A source chart: the corners of one lift triangle (`triangle.chart`), rational as the reference holds them.
pub type Chart = Vec<(Rat, Rat)>;

// --------------------------------------------------------------------------
// binary64 intervals rounded outward
// --------------------------------------------------------------------------

fn down(value: f64) -> f64 {
    value.next_down()
}

fn up(value: f64) -> f64 {
    value.next_up()
}

/// `min(items)`: the first item stays unless a later one compares below it.
fn first_min(items: &[f64]) -> f64 {
    let mut best = items[0];
    for &item in &items[1..] {
        if item < best {
            best = item;
        }
    }
    best
}

/// `max(items)`: the first item stays unless a later one compares above it.
fn first_max(items: &[f64]) -> f64 {
    let mut best = items[0];
    for &item in &items[1..] {
        if item > best {
            best = item;
        }
    }
    best
}

fn add(first: Interval, second: Interval) -> Interval {
    (down(first.0 + second.0), up(first.1 + second.1))
}

fn sub(first: Interval, second: Interval) -> Interval {
    (down(first.0 - second.1), up(first.1 - second.0))
}

fn mul(first: Interval, second: Interval) -> Interval {
    let products = [first.0 * second.0, first.0 * second.1, first.1 * second.0, first.1 * second.1];
    (down(first_min(&products)), up(first_max(&products)))
}

/// `_div`: Python's float division raises `ZeroDivisionError` on a zero divisor (either sign); the port declines there.
fn div(first: Interval, second: Interval) -> Result<Interval, Decline> {
    if second.0 == 0.0 || second.1 == 0.0 {
        return Err("a zero divisor (the reference raises ZeroDivisionError)".to_string());
    }
    let quotients = [first.0 / second.0, first.0 / second.1, first.1 / second.0, first.1 / second.1];
    Ok((down(first_min(&quotients)), up(first_max(&quotients))))
}

/// `_const` of an integer: exact when binary64 holds it (`float(value) == value` compares exactly), else one step outward.
fn constant(value: &IBig) -> Result<Interval, Decline> {
    let number = int_to_f64(value).map_err(|_| "an integer beyond binary64 (the reference raises OverflowError)".to_string())?;
    Ok(if exact_integer(number) == *value { (number, number) } else { (down(number), up(number)) })
}

/// The integer a finite integral binary64 holds (every `float(int)` is one).
fn exact_integer(number: f64) -> IBig {
    let bits = number.to_bits();
    let negative = bits >> 63 == 1;
    let exponent = ((bits >> 52) & 0x7ff) as i64;
    if exponent == 0 {
        return IBig::ZERO;
    }
    let mantissa = (bits & ((1u64 << 52) - 1)) | (1u64 << 52);
    let shift = exponent - 1075;
    let magnitude = if shift >= 0 { UBig::from(mantissa) << (shift as usize) } else { UBig::from(mantissa >> ((-shift).min(63) as u32)) };
    num::from_sign_magnitude(negative, magnitude)
}

fn excludes_zero(interval: Interval) -> bool {
    interval.0 > 0.0 || interval.1 < 0.0
}

/// `_sqrt_interval(q)`: `math.sqrt(float(q))` widened by the two conversion errors.
fn sqrt_interval(value: &Rat) -> Result<Interval, Decline> {
    let number = rat_to_f64(value).map_err(|_| "a q beyond binary64 (the reference raises OverflowError)".to_string())?;
    if number < 0.0 {
        return Err("the square root of a negative q (the reference raises ValueError)".to_string());
    }
    let root = number.sqrt();
    Ok((down(root * ROOT_LOW), up(root * ROOT_HIGH)))
}

/// `_coordinate`: the interval of a sum of roots, or `None` when binary64 does not take it.
fn coordinate(value: &SqrtSum) -> Option<Interval> {
    centre_and_bound(value).map(|(centre, bound)| (down(centre - bound), up(centre + bound)))
}

// --------------------------------------------------------------------------
// the source: lines and corners of the lift triangles
// --------------------------------------------------------------------------

/// `_Line`: integer ends as binary64, the step, the ORIENTATION tolerance (`|edge| * NODE_EDGE_SNAP_CELLS`) and the integer box.
struct SourceLine {
    x0: f64,
    y0: f64,
    dx: f64,
    dy: f64,
    tolerance: f64,
    /// `(x_low, x_high, y_low, y_high)` as binary64 (exact: every coordinate is below `2^40`).
    bounds: [f64; 4],
}

/// The integer of a chart coordinate, or `None` (`_source_geometry` answers `None`) when it is not an integer below `2^40` in magnitude.
fn lattice_integer(value: &Rat) -> Option<i64> {
    if !value.denominator().is_one() || num::magnitude(value.numerator()) >= UBig::from(COORDINATE_LIMIT) {
        return None;
    }
    i64::try_from(value.numerator()).ok()
}

/// The source lines and the lattice corners of `_source_geometry`.
type Geometry = (Vec<SourceLine>, Vec<(i64, i64)>);

/// `_source_geometry(triangles)`: `(lines, corners)` or `None` when the charts are not an integer lattice inside binary64.
fn source_geometry(charts: &[Chart]) -> Option<Geometry> {
    let mut lines = Vec::new();
    let mut known: HashSet<[i64; 4]> = HashSet::new();
    let mut corners = BTreeSet::new();
    for chart in charts {
        let count = chart.len();
        for index in 0..count {
            let (x0, y0) = &chart[index];
            let (x1, y1) = &chart[(index + 1) % count];
            if ![x0, y0, x1, y1].iter().all(|value| value.denominator().is_one()) {
                return None;
            }
            let (ax, ay, bx, by) = (lattice_integer(x0)?, lattice_integer(y0)?, lattice_integer(x1)?, lattice_integer(y1)?);
            corners.insert((ax, ay));
            let key = if (ax, ay) <= (bx, by) { [ax, ay, bx, by] } else { [bx, by, ax, ay] };
            if known.insert(key) {
                let (step_x, step_y) = (key[2] - key[0], key[3] - key[1]);
                let squared = i128::from(step_x) * i128::from(step_x) + i128::from(step_y) * i128::from(step_y);
                let tolerance = up(up((squared as f64).sqrt()) * SNAP_CELLS);
                lines.push(SourceLine {
                    x0: key[0] as f64,
                    y0: key[1] as f64,
                    dx: step_x as f64,
                    dy: step_y as f64,
                    tolerance,
                    bounds: [key[0].min(key[2]) as f64, key[0].max(key[2]) as f64, key[1].min(key[3]) as f64, key[1].max(key[3]) as f64],
                });
            }
        }
    }
    Some((lines, corners.into_iter().collect()))
}

// --------------------------------------------------------------------------
// the grid
// --------------------------------------------------------------------------

/// `math.floor(value / step)` as a cell index; `floor` of `nan` raises `ValueError` and of an infinity `OverflowError`.
fn cell(value: f64, step: f64) -> Result<i64, Decline> {
    let quotient = (value / step).floor();
    if !quotient.is_finite() {
        return Err("a grid cell of a quotient that is not finite (the reference raises)".to_string());
    }
    if !(-9.0e18..=9.0e18).contains(&quotient) {
        return Err("a grid cell beyond 64 bits".to_string());
    }
    Ok(quotient as i64)
}

/// The cell ranges of a box, declined past [`CELL_LIMIT`] cells.
fn cell_ranges(x_low: f64, x_high: f64, y_low: f64, y_high: f64, step: f64) -> Result<(i64, i64, i64, i64), Decline> {
    let (i0, i1, j0, j1) = (cell(x_low, step)?, cell(x_high, step)?, cell(y_low, step)?, cell(y_high, step)?);
    let width = (i128::from(i1) - i128::from(i0) + 1).max(0);
    let height = (i128::from(j1) - i128::from(j0) + 1).max(0);
    if width * height > CELL_LIMIT {
        return Err("a box over more grid cells than the port walks".to_string());
    }
    Ok((i0, i1, j0, j1))
}

/// `_Grid`: `cell -> [numbers]` by boxes; a query answers every number whose box shares a cell with the rectangle, ascending.
struct Grid {
    step: f64,
    cells: HashMap<(i64, i64), Vec<u32>>,
}

impl Grid {
    /// `_Grid(boxes, step)`, or `Refusal::Grid` when the boxes walk more than [`MAX_GRID_CELLS`] cells together (`_GridCellLimit`, raised before the
    /// box that crosses it is walked: the four cells of a box are read first, as the reference reads them).
    fn new(boxes: impl Iterator<Item = [f64; 4]>, step: f64) -> Result<Result<Grid, Refusal>, Decline> {
        let mut cells: HashMap<(i64, i64), Vec<u32>> = HashMap::new();
        let mut walked: i128 = 0;
        for (number, [x_low, x_high, y_low, y_high]) in boxes.enumerate() {
            let (i0, i1, j0, j1) = (cell(x_low, step)?, cell(x_high, step)?, cell(y_low, step)?, cell(y_high, step)?);
            let width = (i128::from(i1) - i128::from(i0) + 1).max(0);
            let height = (i128::from(j1) - i128::from(j0) + 1).max(0);
            walked = walked.saturating_add(width.saturating_mul(height));
            if walked > MAX_GRID_CELLS {
                return Ok(Err(Refusal::Grid));
            }
            let number = u32::try_from(number).map_err(|_| "more boxes than 32 bits number".to_string())?;
            for i in i0..=i1 {
                for j in j0..=j1 {
                    cells.entry((i, j)).or_default().push(number);
                }
            }
        }
        Ok(Ok(Grid { step, cells }))
    }

    fn query(&self, x_low: f64, x_high: f64, y_low: f64, y_high: f64, found: &mut Vec<u32>) -> Result<(), Decline> {
        found.clear();
        let (i0, i1, j0, j1) = cell_ranges(x_low, x_high, y_low, y_high, self.step)?;
        for i in i0..=i1 {
            for j in j0..=j1 {
                if let Some(numbers) = self.cells.get(&(i, j)) {
                    found.extend_from_slice(numbers);
                }
            }
        }
        found.sort_unstable();
        found.dedup();
        Ok(())
    }
}

/// `_search_box`: the box of a face edge widened by the radius of the snap band (`_SNAP_REACH`), outward.
fn search_box(x_low: f64, x_high: f64, y_low: f64, y_high: f64) -> [f64; 4] {
    let reach = up(SNAP_CELLS);
    [down(x_low - reach), up(x_high + reach), down(y_low - reach), up(y_high + reach)]
}

/// `_grid_step(faces)`: about the mean side of a face, at least one lattice cell.
fn grid_step(faces: &[&Face]) -> Result<f64, Decline> {
    let mut sizes = Vec::new();
    for face in faces {
        let points = face.points();
        let mut xs = Vec::with_capacity(points.len());
        let mut ys = Vec::with_capacity(points.len());
        let mut readable = true;
        for (x, y) in points {
            for (coordinate, centres) in [(x, &mut xs), (y, &mut ys)] {
                match centre_and_bound(coordinate) {
                    Some((centre, _bound)) => centres.push(centre),
                    None => readable = false,
                }
            }
        }
        if !readable {
            continue;
        }
        if points.is_empty() {
            return Err("the size of a face without points (the reference raises ValueError)".to_string());
        }
        sizes.push(first_max(&[first_max(&xs) - first_min(&xs), first_max(&ys) - first_min(&ys)]));
    }
    // `left_fold_sum`: the left fold from the integer zero (`0 + x` is `0.0 + x`)
    let mean = if sizes.is_empty() { 1.0 } else { sizes.iter().fold(0.0f64, |total, size| total + size) / sizes.len() as f64 };
    Ok(first_max(&[1.0, mean]))
}

// --------------------------------------------------------------------------
// the table
// --------------------------------------------------------------------------

/// `_arrival`: the arrival time of a vertex in metres, or `None` (`REASON_FACE`) when binary64 does not take a coordinate.
fn arrival(point: &(SqrtSum, SqrtSum), law: &Law, scale: &IBig) -> Result<Option<Interval>, Decline> {
    let (Some(x), Some(y)) = (coordinate(&point.0), coordinate(&point.1)) else {
        return Ok(None);
    };
    let value = sub(add(mul(constant(&law.a)?, x), mul(constant(&law.b)?, y)), constant(&law.c)?);
    Ok(Some(div(div(value, law.root)?, constant(scale)?)?))
}

/// `(a, b, c, root)` of a face law.
struct Law {
    a: IBig,
    b: IBig,
    c: IBig,
    root: Interval,
}

/// The source the clip events read: lines, corners and their two grids.
struct Clip {
    lines: Vec<SourceLine>,
    corners: Vec<(i64, i64)>,
    corner_points: Vec<(SqrtSum, SqrtSum)>,
    grid_lines: Grid,
    grid_corners: Grid,
}

/// `_band_events`: the events of a node sliding along the face edge `PQ` against `line`: the zero and both tolerance levels.
fn band_events(first: Interval, last: Interval, line: &SourceLine, lines_u: Interval, lines_w: Interval, span: Interval, events: &mut Vec<Interval>) -> Result<(), Decline> {
    let tolerance = line.tolerance;
    if (lines_u.0 > tolerance && lines_w.0 > tolerance) || (lines_u.1 < -tolerance && lines_w.1 < -tolerance) {
        return Ok(());
    }
    let difference = sub(lines_w, lines_u);
    if !excludes_zero(difference) {
        if lines_u.0.abs() < tolerance && lines_u.1.abs() < tolerance && lines_w.0.abs() < tolerance && lines_w.1.abs() < tolerance {
            return Ok(());
        }
        events.push(span);
        return Ok(());
    }
    let delta_time = sub(last, first);
    for level in [0.0, tolerance, -tolerance] {
        let parameter = div(sub((level, level), lines_u), difference)?;
        if parameter.1 < 0.0 || parameter.0 > 1.0 {
            continue;
        }
        events.push(add(first, mul(parameter, delta_time)));
    }
    Ok(())
}

/// `_clip_events`: the face edges against the source lines and the source corners inside the face; the pairs counted so far, or `None` (the
/// reference's `-1`) when binary64 does not take a coordinate.
#[allow(clippy::too_many_arguments)]
fn clip_events(
    face: &Face,
    times: &[Interval],
    law: &Law,
    scale: &IBig,
    clip: &Clip,
    area_sign: &mut dyn FnMut() -> Result<Option<i8>, Decline>,
    events: &mut Vec<Interval>,
    mut pairs: u64,
) -> Result<Option<u64>, Decline> {
    let points = face.points();
    let count = points.len();
    let mut coordinates = Vec::with_capacity(count);
    for (x, y) in points {
        let (Some(x), Some(y)) = (coordinate(x), coordinate(y)) else {
            return Ok(None);
        };
        coordinates.push((x, y));
    }
    let orientation: i8 = match area_sign()? {
        Some(sign) if sign < 0 => -1,
        _ => 1,
    };
    let mut estimates: HashMap<(usize, u32), Option<Interval>> = HashMap::new();
    let mut estimate = |vertex: usize, number: u32| -> Option<Interval> {
        *estimates.entry((vertex, number)).or_insert_with(|| {
            let line = &clip.lines[number as usize];
            let (x, y) = &points[vertex];
            line_estimate((x, y), line.x0, line.y0, line.dx, line.dy).map(|(value, bound)| (down(value - bound), up(value + bound)))
        })
    };
    let reach = up(SNAP_CELLS);
    let mut candidates = Vec::new();
    for index in 0..count {
        let following = (index + 1) % count;
        let ((px, py), (qx, qy)) = (coordinates[index], coordinates[following]);
        let (x_low, x_high) = (first_min(&[px.0, qx.0]), first_max(&[px.1, qx.1]));
        let (y_low, y_high) = (first_min(&[py.0, qy.0]), first_max(&[py.1, qy.1]));
        let span = (first_min(&[times[index].0, times[following].0]), first_max(&[times[index].1, times[following].1]));
        let [qx_low, qx_high, qy_low, qy_high] = search_box(x_low, x_high, y_low, y_high);
        clip.grid_lines.query(qx_low, qx_high, qy_low, qy_high, &mut candidates)?;
        for &number in &candidates {
            let line = &clip.lines[number as usize];
            let bounds = line.bounds;
            let margin = first_max(&[line.tolerance, reach]);
            if bounds[1] + margin < x_low || bounds[0] - margin > x_high || bounds[3] + margin < y_low || bounds[2] - margin > y_high {
                continue;
            }
            pairs += 1;
            let (first, second) = (estimate(index, number), estimate(following, number));
            let (Some(first), Some(second)) = (first, second) else {
                events.push(span);
                continue;
            };
            band_events(times[index], times[following], line, first, second, span, events)?;
        }
    }
    let xs_low: Vec<f64> = coordinates.iter().map(|item| item.0 .0).collect();
    let xs_high: Vec<f64> = coordinates.iter().map(|item| item.0 .1).collect();
    let ys_low: Vec<f64> = coordinates.iter().map(|item| item.1 .0).collect();
    let ys_high: Vec<f64> = coordinates.iter().map(|item| item.1 .1).collect();
    let box_x = (first_min(&xs_low), first_max(&xs_high));
    let box_y = (first_min(&ys_low), first_max(&ys_high));
    clip.grid_corners.query(box_x.0, box_x.1, box_y.0, box_y.1, &mut candidates)?;
    for &number in &candidates {
        let (zx, zy) = clip.corners[number as usize];
        let (fx, fy) = (zx as f64, zy as f64);
        if fx < box_x.0 || fx > box_x.1 || fy < box_y.0 || fy > box_y.1 {
            continue;
        }
        pairs += 1;
        let (cx, cy) = &clip.corner_points[number as usize];
        let outside = (0..count).any(|index| {
            let (start, end) = (&points[index], &points[(index + 1) % count]);
            orientation_sign((&start.0, &start.1), (&end.0, &end.1), (cx, cy)) == Some(-orientation)
        });
        if outside {
            continue;
        }
        let value = &law.a * IBig::from(zx) + &law.b * IBig::from(zy) - &law.c;
        events.push(div(div(constant(&value)?, law.root)?, constant(scale)?)?);
    }
    Ok(Some(pairs))
}

/// `(lo, hi, running_hi)` of `_sorted_arrays`.
type Arrays = (Vec<f64>, Vec<f64>, Vec<f64>);

/// `_sorted_arrays(events)`: `(lo, hi, running_hi)` by `lo` ascending (a stable sort); a `nan` low end is declined (the reference orders it by
/// comparisons alone, which the port does not mirror).
fn sorted_arrays(mut events: Vec<Interval>) -> Result<Arrays, Decline> {
    if events.iter().any(|item| item.0.is_nan()) {
        return Err("an event whose low end is nan".to_string());
    }
    events.sort_by(|first, second| first.0.partial_cmp(&second.0).unwrap_or(std::cmp::Ordering::Equal));
    let lo = events.iter().map(|item| item.0).collect();
    let hi: Vec<f64> = events.iter().map(|item| item.1).collect();
    let mut best = f64::NEG_INFINITY;
    let running = hi
        .iter()
        .map(|&value| {
            if value > best {
                best = value;
            }
            best
        })
        .collect();
    Ok((lo, hi, running))
}

/// `_build_table(prepared, triangles, scale)` after its partition check (the caller's: it reads the regions), on the faces of the EXACT
/// partitions in order. `charts` is `None` for an empty `triangles`; `area_sign(i)` is `faces[i].doubled_area.certified_sign(64)` of the
/// reference's face (read where the reference reads it: once per clipped face, after its coordinates).
pub fn build_table(
    faces: &[&Face],
    charts: Option<&[Chart]>,
    scale: &IBig,
    area_sign: &mut dyn FnMut(usize) -> Result<Option<i8>, Decline>,
) -> Result<Result<EventTable, Refusal>, Decline> {
    let (lines, corners) = match charts {
        None => (Vec::new(), Vec::new()),
        Some(charts) => match source_geometry(charts) {
            Some(geometry) => geometry,
            None => return Ok(Err(Refusal::Lines)),
        },
    };
    let clip = if lines.is_empty() {
        None
    } else {
        let step = grid_step(faces)?;
        let grid_lines = match Grid::new(lines.iter().map(|line| line.bounds), step)? {
            Ok(grid) => grid,
            Err(refusal) => return Ok(Err(refusal)),
        };
        let grid_corners = match Grid::new(corners.iter().map(|&(x, y)| [x as f64, x as f64, y as f64, y as f64]), step)? {
            Ok(grid) => grid,
            Err(refusal) => return Ok(Err(refusal)),
        };
        let corner_points = corners.iter().map(|&(x, y)| (SqrtSum::rational(&Rat::from_i64(x)), SqrtSum::rational(&Rat::from_i64(y)))).collect();
        Some(Clip { lines, corners, corner_points, grid_lines, grid_corners })
    };
    let mut events: Vec<Interval> = Vec::new();
    let mut arrivals: Vec<Interval> = Vec::new();
    let mut vertex_events = 0usize;
    let mut pairs = 0u64;
    for (index, face) in faces.iter().enumerate() {
        let Some(line) = face.line() else {
            continue;
        };
        if line.q.is_zero() || face.points().len() < 3 {
            continue;
        }
        let integer = |value: &Rat| -> Result<IBig, Decline> {
            if value.denominator().is_one() {
                Ok(value.numerator().clone())
            } else {
                Err("a face law whose a, b or c is not an integer".to_string())
            }
        };
        let law = Law { a: integer(&line.a)?, b: integer(&line.b)?, c: integer(&line.c)?, root: sqrt_interval(&line.q)? };
        let mut times = Vec::with_capacity(face.points().len());
        for point in face.points() {
            match arrival(point, &law, scale)? {
                Some(time) => times.push(time),
                None => return Ok(Err(Refusal::Face)),
            }
        }
        events.extend_from_slice(&times);
        arrivals.extend_from_slice(&times);
        vertex_events += times.len();
        let Some(clip) = clip.as_ref() else {
            continue;
        };
        let mut sign = || area_sign(index);
        match clip_events(face, &times, &law, scale, clip, &mut sign, &mut events, pairs)? {
            Some(counted) if counted <= PAIR_LIMIT => pairs = counted,
            _ => return Ok(Err(Refusal::Pairs)),
        }
    }
    let clip_events = events.len() - vertex_events;
    let (lo, hi, running_hi) = sorted_arrays(events)?;
    let (arrival_lo, arrival_hi, arrival_running_hi) = sorted_arrays(arrivals)?;
    Ok(Ok(EventTable { lo, hi, running_hi, vertex_events, clip_events, arrival_lo, arrival_hi, arrival_running_hi }))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::coverage::Line;

    fn int(value: i64) -> IBig {
        IBig::from(value)
    }

    #[test]
    fn min_and_max_keep_the_first_of_equals_and_skip_nan_after_the_first() {
        assert_eq!(first_min(&[0.0, -0.0]).to_bits(), 0.0f64.to_bits());
        assert_eq!(first_max(&[-0.0, 0.0]).to_bits(), (-0.0f64).to_bits());
        assert_eq!(first_min(&[1.0, f64::NAN, 0.5]), 0.5);
        assert!(first_min(&[f64::NAN, 1.0]).is_nan());
    }

    #[test]
    fn a_constant_is_exact_where_binary64_holds_it() {
        assert_eq!(constant(&int(7)).unwrap(), (7.0, 7.0));
        let odd = (IBig::ONE << 60usize) + IBig::ONE;
        let (low, high) = constant(&odd).unwrap();
        assert!(low < high && low.next_up() == high.next_down());
        assert_eq!(constant(&-(IBig::ONE << 60usize)).unwrap(), (-(2f64.powi(60)), -(2f64.powi(60))));
        assert!(constant(&(IBig::ONE << 1100usize)).is_err());
    }

    #[test]
    fn a_zero_divisor_and_a_negative_q_are_declined() {
        assert!(div((1.0, 2.0), (0.0, 1.0)).is_err());
        assert!(div((1.0, 2.0), (-1.0, -0.0)).is_err());
        assert!(sqrt_interval(&Rat::from_i64(-4)).is_err());
        let (low, high) = sqrt_interval(&Rat::from_i64(4)).unwrap();
        assert!(low < 2.0 && 2.0 < high);
    }

    #[test]
    fn the_source_lines_keep_their_first_insertion_and_the_corners_sort() {
        let chart = |points: &[(i64, i64)]| points.iter().map(|&(x, y)| (Rat::from_i64(x), Rat::from_i64(y))).collect::<Chart>();
        let (lines, corners) = source_geometry(&[chart(&[(0, 0), (4, 0), (0, 3)]), chart(&[(4, 0), (0, 0), (4, 3)])]).unwrap();
        assert_eq!(lines.len(), 5);
        assert_eq!((lines[0].dx, lines[0].dy, lines[0].bounds), (4.0, 0.0, [0.0, 4.0, 0.0, 0.0]));
        assert_eq!(lines[1].tolerance, 5.0f64.next_up().next_up());
        assert_eq!(corners, vec![(0, 0), (0, 3), (4, 0), (4, 3)]);
        let half = vec![(Rat::new(int(1), int(2)).unwrap(), Rat::zero()), (Rat::one(), Rat::zero()), (Rat::zero(), Rat::one())];
        assert!(source_geometry(&[half]).is_none());
        let far = vec![(Rat::from_int(IBig::ONE << 40usize), Rat::zero()), (Rat::one(), Rat::zero()), (Rat::zero(), Rat::one())];
        assert!(source_geometry(&[far]).is_none());
    }

    #[test]
    fn a_grid_query_answers_ascending_numbers_once() {
        let grid = Grid::new([[0.0, 3.0, 0.0, 0.0], [-2.0, -1.0, -2.0, -1.0], [2.0, 2.0, 0.0, 5.0]].into_iter(), 1.0).unwrap().unwrap();
        let mut found = Vec::new();
        grid.query(-1.5, 2.5, -1.5, 0.5, &mut found).unwrap();
        assert_eq!(found, vec![0, 1, 2]);
        grid.query(10.0, 11.0, 10.0, 11.0, &mut found).unwrap();
        assert!(found.is_empty());
        assert!(grid.query(f64::NAN, 1.0, 0.0, 1.0, &mut found).is_err());
    }

    #[test]
    fn a_grid_past_its_cell_ceiling_is_refused_by_name_before_it_is_walked() {
        // EVENT_GRID_CELL_LIMIT_V1: 1024 x 1024 cells is the ceiling itself; one cell more over two boxes is the reference's `REASON_GRID`
        let side = 1023.0;
        assert!(Grid::new([[0.0, side, 0.0, side]].into_iter(), 1.0).unwrap().is_ok());
        assert_eq!(Grid::new([[0.0, side, 0.0, side], [5.0, 5.0, 5.0, 5.0]].into_iter(), 1.0).unwrap().err(), Some(Refusal::Grid));
        // a box the query walk would decline (past `CELL_LIMIT`) is refused, not declined
        assert_eq!(Grid::new([[0.0, 4096.0, 0.0, 4096.0]].into_iter(), 1.0).unwrap().err(), Some(Refusal::Grid));
        let face = square(4);
        let long = vec![vec![(Rat::from_i64(0), Rat::from_i64(0)), (Rat::from_i64(1 << 21), Rat::from_i64(1 << 21)), (Rat::from_i64(1), Rat::from_i64(0))]];
        assert_eq!(build_table(&[&face], Some(&long), &int(1), &mut |_| Ok(Some(1))).unwrap(), Err(Refusal::Grid));
    }

    fn square(size: i64) -> Face {
        let point = |x: i64, y: i64| (SqrtSum::rational(&Rat::from_i64(x)), SqrtSum::rational(&Rat::from_i64(y)));
        let line = Line { a: Rat::from_i64(0), b: Rat::from_i64(-1), c: Rat::from_i64(0), q: Rat::from_i64(1) };
        Face::new(vec![point(0, 0), point(size, 0), point(size, size), point(0, size)], Some(line))
    }

    #[test]
    fn a_face_without_clip_has_only_its_arrivals() {
        let face = square(4);
        let table = build_table(&[&face], None, &int(2), &mut |_| Ok(Some(1))).unwrap().unwrap();
        assert_eq!(table.vertex_events, 4);
        assert_eq!(table.clip_events, 0);
        assert_eq!(table.lo, table.arrival_lo);
        // `-y / 2` for y in (0, 0, 4, 4): sorted by the low end
        assert_eq!(table.lo.len(), 4);
        assert!(table.lo[0] < -1.9 && table.lo[3] < 0.0 && table.lo[3] > -1.0e-300);
        assert!(table.running_hi.windows(2).all(|pair| pair[0] <= pair[1]));
    }

    #[test]
    fn a_source_line_across_the_face_gives_clip_events_and_a_corner_inside() {
        let face = square(4);
        let charts = vec![vec![(Rat::from_i64(2), Rat::from_i64(-1)), (Rat::from_i64(2), Rat::from_i64(5)), (Rat::from_i64(3), Rat::from_i64(2))]];
        let mut asked = 0;
        let table = build_table(&[&face], Some(&charts), &int(1), &mut |index| {
            asked += 1;
            assert_eq!(index, 0);
            Ok(Some(1))
        })
        .unwrap()
        .unwrap();
        assert_eq!(asked, 1);
        assert!(table.clip_events > 0, "{table:?}");
        assert_eq!(table.lo.len(), table.vertex_events + table.clip_events);
        let line_charts = vec![vec![(Rat::new(int(1), int(3)).unwrap(), Rat::zero()), (Rat::one(), Rat::zero()), (Rat::zero(), Rat::one())]];
        assert_eq!(build_table(&[&face], Some(&line_charts), &int(1), &mut |_| Ok(None)).unwrap(), Err(Refusal::Lines));
    }
}
