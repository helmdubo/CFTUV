//! `uv_straighten.map_straight_uv` whole as rows (the TICK-1 value model, slice B3d, STRAIGHT_UV_ROWS_V1): the unknowns of `UNFOLD_ALONG_U_V1`
//! (`unfold_input`), the solve (`cftuv_unfold::unfold`), the UV numerators and forms of the emitted slots and the measures of the emitted faces
//! (`_emitted_measures`), with no Python object. Every float is the reference's bit for bit: `lift.sqrt_sum_binary64` is the midpoint of the strict
//! enclosure of `value * factor` divided as a correctly rounded `int / int`, `float(Fraction)` likewise, `min`/`max` keep the first of equals,
//! `math.hypot` is CPython 3.11's, and the builtin `sum` is the one of the running CPython (a left fold on 3.11, Neumaier-compensated on 3.12+).
//!
//! The tables are read through [`StraightTables`], one item at a time and only the items the reference reads: [`Resident`] is the tick's (rows over a
//! [`crate::keys::KeyTable`]); the reader of `cftuv-python` answers from the reference's dicts and keeps the objects the answer hands back (a held
//! slot's fact object, the final `r` object). The answer names, per emitted slot, its exact value, its numerators and its [`Form`]; the edge
//! rebuilds the reference's objects from it. An input the tables do not carry is a decline with the text the reader has always named.

use std::collections::HashMap;
use std::panic::{catch_unwind, AssertUnwindSafe};

use cftuv_canon::fxhash::FxBuild;
use cftuv_clip::numeric::ENCLOSURE_BITS;
use cftuv_core::num::IBig;
use cftuv_core::pyfloat::{rat_to_f64, ratio_to_f64};
use cftuv_core::rat::Rat;
use cftuv_core::sqrt_sum::SqrtSum;
use cftuv_silhouette::pymath::{hypot, py_max, py_min, rat_of_float};
use cftuv_unfold::{polyfill, unfold, UnfoldInput};

use crate::keys::Key;
use crate::Decline;

/// `(region, key)`.
pub type Slot = (u32, Key);
type Chart = (f64, f64);
/// An exact pair `(s, r)` of a fact, or `(x, y)` of a chart point.
pub type Exact = (SqrtSum, SqrtSum);

fn input<T, E: From<Decline>>(text: impl Into<String>) -> Result<T, E> {
    Err(Decline::Input(text.into()).into())
}

/// The exact numbers of a `run` (`_run_station` reads them).
#[derive(Clone, Debug)]
pub struct RunRow {
    pub inverse_length: SqrtSum,
    pub s_origin: SqrtSum,
    pub origin: [Rat; 2],
    pub covector: [Rat; 2],
}

/// What `map_straight_uv` reads, one item at a time. `Ok(None)` is an item the tables do not have (the reference raises `KeyError`); the error of an
/// item the reader cannot carry is the reader's.
pub trait StraightTables {
    type Error: From<Decline>;
    /// `facts[slot]`.
    fn fact(&mut self, slot: Slot) -> Result<Option<Exact>, Self::Error>;
    /// `points[key]`.
    fn point(&mut self, key: Key) -> Result<Option<Exact>, Self::Error>;
    /// `final_facts[slot][1]`.
    fn final_r(&mut self, slot: Slot) -> Result<Option<SqrtSum>, Self::Error>;
    /// `positions[key]` (the lattice position).
    fn position(&mut self, key: Key) -> Result<Option<[f64; 3]>, Self::Error>;
    /// The numbers of the run numbered `run` (the frame faces name a run by its number).
    fn run(&mut self, run: u32) -> Result<RunRow, Self::Error>;
}

/// The tick's tables: rows by key and by slot. `final_facts` is `facts` without the keys the silhouette pass dissolved (`gone`), as the pass makes it.
pub struct Resident<'r> {
    pub points: &'r [Option<Exact>],
    pub facts: &'r HashMap<Slot, Exact, FxBuild>,
    pub gone: &'r [bool],
    pub positions: &'r [Option<[f64; 3]>],
    pub runs: &'r [RunRow],
}

impl StraightTables for Resident<'_> {
    type Error = Decline;

    fn fact(&mut self, slot: Slot) -> Result<Option<Exact>, Decline> {
        Ok(self.facts.get(&slot).cloned())
    }

    fn point(&mut self, key: Key) -> Result<Option<Exact>, Decline> {
        Ok(self.points.get(key as usize).cloned().flatten())
    }

    fn final_r(&mut self, slot: Slot) -> Result<Option<SqrtSum>, Decline> {
        if self.gone.get(slot.1 as usize).copied().unwrap_or(false) {
            return Ok(None);
        }
        Ok(self.facts.get(&slot).map(|(_, r)| r.clone()))
    }

    fn position(&mut self, key: Key) -> Result<Option<[f64; 3]>, Decline> {
        Ok(self.positions.get(key as usize).copied().flatten())
    }

    fn run(&mut self, run: u32) -> Result<RunRow, Decline> {
        match self.runs.get(run as usize) {
            Some(found) => Ok(found.clone()),
            None => input(format!("a frame face names the run {run} of {}", self.runs.len())),
        }
    }
}

/// The scale (an exact positive `int`): `Fraction(scale)`, `Fraction(1, scale)` and `float(Fraction(1, scale))`.
#[derive(Clone, Debug)]
pub struct Scale {
    pub rat: Rat,
    pub inverse: Rat,
    pub unit: f64,
}

pub fn scale_of(scale: &IBig) -> Result<Scale, Decline> {
    if *scale <= IBig::ZERO {
        return input("the scale is not positive");
    }
    let rat = Rat::from_int(scale.clone());
    let inverse = Rat::one().div(&rat).map_err(|_| Decline::Input("a zero scale".into()))?;
    let unit = float_of_rat::<Decline>(&inverse)?;
    Ok(Scale { rat, inverse, unit })
}

/// The constants of one call that are not tables: `hold_source`, the unfold's rounds, which `sum` the running CPython has.
#[derive(Clone, Copy, Debug)]
pub struct Knobs {
    pub hold_source: bool,
    pub iterations: usize,
    pub guard_rounds: usize,
    pub compensated: bool,
}

/// The frame faces: the region, fan flag and run number of each.
#[derive(Clone, Copy, Debug)]
pub struct Frame<'f> {
    pub regions: &'f [u32],
    pub fans: &'f [bool],
    pub runs: &'f [u32],
}

/// How the value of an emitted slot was made: held (`facts[slot][0]`, form `(value, ZERO, ZERO, ZERO)`), or solved or interpolated
/// (`SqrtSumV1.rational(Fraction(u) * scale)`, form `(value, rational(gx), rational(gy), ZERO)`, the slopes exact).
#[derive(Clone, Debug, PartialEq)]
pub enum Form {
    Held,
    Moving { slope: (Rat, Rat) },
}

/// The UV value of an emitted slot: the exact `(value, r)` (the UV numerators the frozen silhouette pass and the assembly read), the numerators
/// `_emitted_measures` reads and the form.
#[derive(Clone, Debug)]
pub struct Emitted {
    pub exact: Exact,
    pub numerators: (f64, f64),
    pub form: Form,
}

/// What `map_straight_uv` computes before it builds its dicts.
#[derive(Clone, Debug)]
pub struct Straight {
    pub values: HashMap<Slot, Emitted, FxBuild>,
    /// The emitted slots in the order of the reference's dicts.
    pub order: Vec<Slot>,
    pub unfold_counters: Vec<(&'static str, i64)>,
    pub interpolated: i64,
    pub outside: i64,
    /// `(flipped triangles, their area in mm² rounded up, the largest n-gon centre gap in micrometres rounded up)`.
    pub measures: [i64; 3],
}

/// The counters of `map_straight_uv` (what its third answer names): the unfold's, the interpolated and outside counts, the three measures.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct UvCounters {
    pub unfold: Vec<(&'static str, i64)>,
    pub interpolated: i64,
    pub outside: i64,
    pub measures: [i64; 3],
}

impl Straight {
    pub fn counters(&self) -> UvCounters {
        UvCounters { unfold: self.unfold_counters.clone(), interpolated: self.interpolated, outside: self.outside, measures: self.measures }
    }
}

/// `lift.sqrt_sum_binary64(value, factor=factor)`.
fn binary64<E: From<Decline>>(value: &SqrtSum, factor: &Rat) -> Result<f64, E> {
    if value.is_zero() {
        return Ok(0.0);
    }
    let (low, high, denominator) = value.scaled(factor).enclosure_parts(ENCLOSURE_BITS);
    ratio_to_f64(&(low + high), &(denominator << 1usize)).or_else(|_| input("an exact value without a binary64 (OverflowError in the reference)"))
}

fn float_of_rat<E: From<Decline>>(value: &Rat) -> Result<f64, E> {
    rat_to_f64(value).or_else(|_| input("a Fraction without a binary64 (OverflowError in the reference)"))
}

/// `Fraction(number)` (the slopes of a form; `Fraction(u) * scale` for a value).
fn rat_of<E: From<Decline>>(number: f64) -> Result<Rat, E> {
    match rat_of_float(number) {
        Some(found) => Ok(found),
        None => input("a non-finite float has no Fraction (ValueError or OverflowError in the reference)"),
    }
}

/// The builtin `sum(items)` of floats from the `int` zero: `0 + x0` (a negative zero becomes a zero), then a left fold (CPython 3.11) or Neumaier's
/// compensated sum with the compensation added at the end when it is non-zero and finite (CPython 3.12+, `builtin_sum_impl`).
pub fn py_sum(items: impl IntoIterator<Item = f64>, compensated: bool) -> f64 {
    let mut items = items.into_iter();
    let Some(first) = items.next() else {
        return 0.0;
    };
    let mut total = 0.0 + first;
    let mut compensation = 0.0f64;
    for x in items {
        let next = total + x;
        if compensated {
            if total.abs() >= x.abs() {
                compensation += (total - next) + x;
            } else {
                compensation += (x - next) + total;
            }
        }
        total = next;
    }
    if compensation != 0.0 && compensation.is_finite() {
        total += compensation;
    }
    total
}

/// `min(weights)` of CPython: the first item, replaced by any later one strictly smaller.
fn least(weights: &[f64; 3]) -> f64 {
    py_min(py_min(weights[0], weights[1]), weights[2])
}

/// `uv_straighten._located`: `(index of the triangle, barycentric weights)` with the greatest least weight, the first of equals.
fn located(triangles: &[[Chart; 3]], target: Chart) -> Option<(usize, [f64; 3])> {
    let mut best: Option<(usize, [f64; 3])> = None;
    let (px, py) = target;
    for (index, [(ax, ay), (bx, by), (cx, cy)]) in triangles.iter().copied().enumerate() {
        let doubled = (bx - ax) * (cy - ay) - (cx - ax) * (by - ay);
        if doubled == 0.0 {
            continue;
        }
        let lb = ((px - ax) * (cy - ay) - (cx - ax) * (py - ay)) / doubled;
        let lc = ((bx - ax) * (py - ay) - (px - ax) * (by - ay)) / doubled;
        let weights = [1.0 - lb - lc, lb, lc];
        if best.as_ref().is_none_or(|(_, found)| least(&weights) > least(found)) {
            best = Some((index, weights));
        }
    }
    best
}

/// Value equality of two `SqrtSumV1`: the terms compared by value (an `int` coefficient equal to the same `Fraction`).
fn same_value(left: &SqrtSum, right: &SqrtSum) -> bool {
    let (left, right) = (left.terms(), right.terms());
    left.len() == right.len() && left.iter().zip(right).all(|(a, b)| a.radicand == b.radicand && a.coef.value() == b.coef.value())
}

/// The tables as the straightening reads them: each fact and chart read once, the charts of each region's canonical triangles computed once.
struct Reader<'t, T: StraightTables> {
    tables: &'t mut T,
    inverse_scale: Rat,
    facts: HashMap<Slot, Exact, FxBuild>,
    charts: HashMap<Key, Chart, FxBuild>,
    region_charts: HashMap<u32, Vec<[Chart; 3]>, FxBuild>,
}

impl<T: StraightTables> Reader<'_, T> {
    /// `facts[slot]`.
    fn fact(&mut self, slot: Slot) -> Result<&Exact, T::Error> {
        if !self.facts.contains_key(&slot) {
            let Some(found) = self.tables.fact(slot)? else {
                return input("a slot without its fact (KeyError in the reference)");
            };
            self.facts.insert(slot, found);
        }
        Ok(&self.facts[&slot])
    }

    /// `_chart(points, key, inverse_scale)`.
    fn chart(&mut self, key: Key) -> Result<Chart, T::Error> {
        if let Some(found) = self.charts.get(&key) {
            return Ok(*found);
        }
        let Some((x, y)) = self.tables.point(key)? else {
            return input("a vertex without its chart point (KeyError in the reference)");
        };
        let found = (binary64::<T::Error>(&x, &self.inverse_scale)?, binary64::<T::Error>(&y, &self.inverse_scale)?);
        self.charts.insert(key, found);
        Ok(found)
    }

    fn triangle_charts(&mut self, triangle: &[Key; 3]) -> Result<[Chart; 3], T::Error> {
        Ok([self.chart(triangle[0])?, self.chart(triangle[1])?, self.chart(triangle[2])?])
    }

    /// The charts of `triangles` (the canonical triangles of `region`), computed once per region.
    fn region_charts(&mut self, region: u32, triangles: &[[Key; 3]]) -> Result<&[[Chart; 3]], T::Error> {
        if !self.region_charts.contains_key(&region) {
            let mut charts = Vec::with_capacity(triangles.len());
            for triangle in triangles {
                charts.push(self.triangle_charts(triangle)?);
            }
            self.region_charts.insert(region, charts);
        }
        Ok(&self.region_charts[&region])
    }

    /// `final_facts[slot][1]`.
    fn final_r(&mut self, slot: Slot) -> Result<SqrtSum, T::Error> {
        match self.tables.final_r(slot)? {
            Some(found) => Ok(found),
            None => input("an emitted slot without its final fact (KeyError in the reference)"),
        }
    }

    /// `facts[left] == facts[right]`.
    fn same_fact(&mut self, left: Slot, right: Slot) -> Result<bool, T::Error> {
        let (s, r) = self.fact(left)?.clone();
        let other = self.fact(right)?;
        Ok(same_value(&s, &other.0) && same_value(&r, &other.1))
    }
}

/// `_run_station(run, inverse_scale)`: `(s0, x0, y0, cx, cy)`.
fn run_station<E: From<Decline>>(run: &RunRow, inverse_scale: &Rat, unit: f64) -> Result<[f64; 5], E> {
    let inverse = binary64::<E>(&run.inverse_length, &Rat::one())?;
    let s0 = binary64::<E>(&run.s_origin, inverse_scale)?;
    let [ox, oy] = &run.origin;
    let [kx, ky] = &run.covector;
    Ok([s0, float_of_rat::<E>(ox)? * unit, float_of_rat::<E>(oy)? * unit, float_of_rat::<E>(kx)? * inverse, float_of_rat::<E>(ky)? * inverse])
}

fn root(parent: &mut [usize], mut node: usize) -> usize {
    while parent[node] != node {
        parent[node] = parent[parent[node]];
        node = parent[node];
    }
    node
}

/// The slots of the canonical rings in order of first sight, one unknown per island of equal facts (strips with strips, fans with fans):
/// `(slots of each unknown, the unknown of each slot)`.
#[allow(clippy::type_complexity)]
fn islands<T: StraightTables>(reader: &mut Reader<'_, T>, frame: &Frame<'_>, canonical: &[Vec<Vec<Key>>]) -> Result<(Vec<Vec<Slot>>, HashMap<Slot, usize, FxBuild>), T::Error> {
    let mut order: HashMap<Slot, usize, FxBuild> = HashMap::default();
    let mut ordered: Vec<Slot> = Vec::new();
    for (face, region) in frame.regions.iter().enumerate() {
        for ring in &canonical[face] {
            for key in ring {
                order.entry((*region, *key)).or_insert_with(|| {
                    ordered.push((*region, *key));
                    ordered.len() - 1
                });
            }
        }
    }
    let mut parent: Vec<usize> = (0..ordered.len()).collect();
    let mut edges: HashMap<(Key, Key), Vec<(u32, Key, Key, bool)>, FxBuild> = HashMap::default();
    let mut edge_order: Vec<(Key, Key)> = Vec::new();
    for (face, region) in frame.regions.iter().enumerate() {
        for ring in &canonical[face] {
            let size = ring.len();
            for at in 0..size {
                let (a, b) = (ring[at], ring[(at + 1) % size]);
                let edge = (a.min(b), a.max(b));
                let entry = edges.entry(edge).or_insert_with(|| {
                    edge_order.push(edge);
                    Vec::new()
                });
                if !entry.iter().any(|item| item.0 == *region) {
                    entry.push((*region, a, b, frame.fans[face]));
                }
            }
        }
    }
    for edge in &edge_order {
        let mut items = edges[edge].clone();
        if items.len() < 2 {
            continue;
        }
        items.sort_by_key(|item| item.0);
        for pair in items.windows(2) {
            let ((region_a, a, b, fan_a), (region_b, _, _, fan_b)) = (pair[0], pair[1]);
            if fan_a != fan_b || !reader.same_fact((region_a, a), (region_b, a))? || !reader.same_fact((region_a, b), (region_b, b))? {
                continue;
            }
            for key in [a, b] {
                let first = root(&mut parent, order[&(region_a, key)]);
                let second = root(&mut parent, order[&(region_b, key)]);
                if first != second {
                    parent[first.max(second)] = first.min(second);
                }
            }
        }
    }
    let mut unknown_of: HashMap<usize, usize, FxBuild> = HashMap::default();
    let mut slots: Vec<Vec<Slot>> = Vec::new();
    let mut solved: HashMap<Slot, usize, FxBuild> = HashMap::default();
    for (number, slot) in ordered.iter().enumerate() {
        let top = root(&mut parent, number);
        let unknown = *unknown_of.entry(top).or_insert_with(|| {
            slots.push(Vec::new());
            slots.len() - 1
        });
        slots[unknown].push(*slot);
        solved.insert(*slot, unknown);
    }
    Ok((slots, solved))
}

/// `unfold_input` past its islands: the numbers of `UnfoldInputV1`.
fn unfold_numbers<T: StraightTables>(
    reader: &mut Reader<'_, T>,
    knobs: &Knobs,
    frame: &Frame<'_>,
    canonical: &[Vec<Vec<Key>>],
    (slots, solved): (&[Vec<Slot>], &HashMap<Slot, usize, FxBuild>),
    unit: f64,
) -> Result<UnfoldInput, T::Error> {
    let inverse_scale = reader.inverse_scale.clone();
    let (mut positions, mut chart_rows, mut r_rows, mut s_rows, mut source_rows) = (Vec::new(), Vec::new(), Vec::new(), Vec::new(), Vec::new());
    for members in slots {
        let (region, key) = members[0];
        let (s, r) = reader.fact((region, key))?;
        let (r_float, s_float, source) = (binary64::<T::Error>(r, &inverse_scale)?, binary64::<T::Error>(s, &inverse_scale)?, r.is_zero());
        let Some(position) = reader.tables.position(key)? else {
            return input("a vertex without its lattice position (KeyError in the reference)");
        };
        positions.extend(position);
        let (x, y) = reader.chart(key)?;
        chart_rows.extend([x, y]);
        r_rows.push(r_float);
        s_rows.push(s_float);
        source_rows.push(source);
    }
    let mut starts = vec![0usize];
    let (mut corners, mut stations) = (Vec::new(), Vec::new());
    let mut run_stations: HashMap<u32, [f64; 5], FxBuild> = HashMap::default();
    for (face, region) in frame.regions.iter().enumerate() {
        let run = frame.runs[face];
        let station = match run_stations.get(&run) {
            Some(found) => *found,
            None => {
                let row = reader.tables.run(run)?;
                let found = run_station::<T::Error>(&row, &inverse_scale, unit)?;
                run_stations.insert(run, found);
                found
            }
        };
        let [s0, x0, y0, cx, cy] = station;
        for ring in &canonical[face] {
            for key in ring {
                corners.push(solved[&(*region, *key)]);
                let (x, y) = reader.chart(*key)?;
                stations.push(s0 + (x - x0) * cx + (y - y0) * cy);
            }
            starts.push(corners.len());
        }
    }
    Ok(UnfoldInput {
        positions,
        chart: chart_rows,
        r: r_rows,
        s: s_rows,
        source: source_rows,
        ring_starts: starts,
        corners,
        corner_station: stations,
        hold_source: knobs.hold_source,
        iterations: knobs.iterations,
        guard_rounds: knobs.guard_rounds,
    })
}

/// The solve and the canonical triangles of each region, as `map_straight_uv` reads them after `unfold`.
struct Solve<'s> {
    u: &'s [f64],
    slope_x: &'s [f64],
    slope_y: &'s [f64],
    held: &'s [bool],
    solved: &'s HashMap<Slot, usize, FxBuild>,
    by_region: &'s HashMap<u32, Vec<[Key; 3]>, FxBuild>,
}

/// `map_straight_uv(frame_faces, layout, canonical, emitted rings, points, facts, final_facts, positions, scale)` on its tables: the islands, the
/// unfold, the emitted values and the measures. `canonical` and `emitted` are parallel to the frame faces.
pub fn straight<T: StraightTables>(
    tables: &mut T,
    knobs: &Knobs,
    frame: &Frame<'_>,
    canonical: &[Vec<Vec<Key>>],
    emitted: &[Vec<Vec<Key>>],
    scale: &Scale,
) -> Result<Straight, T::Error> {
    let faces = frame.regions.len();
    if frame.fans.len() != faces || frame.runs.len() != faces || canonical.len() != faces || emitted.len() != faces {
        return input("the frame faces, canonical triangles and rings are not parallel");
    }
    let mut reader = Reader { tables, inverse_scale: scale.inverse.clone(), facts: HashMap::default(), charts: HashMap::default(), region_charts: HashMap::default() };
    let (slots, solved) = islands(&mut reader, frame, canonical)?;
    let unfold_input = unfold_numbers(&mut reader, knobs, frame, canonical, (&slots[..], &solved), scale.unit)?;
    let result = match catch_unwind(AssertUnwindSafe(|| unfold(&unfold_input))) {
        Ok(Ok(result)) => result,
        Ok(Err(error)) => return input(format!("the unfold declines: {}", error.0)),
        Err(_) => return input("the unfold panicked"),
    };
    let mut by_region: HashMap<u32, Vec<[Key; 3]>, FxBuild> = HashMap::default();
    for (face, region) in frame.regions.iter().enumerate() {
        let list = by_region.entry(*region).or_default();
        for triangle in &canonical[face] {
            let [a, b, c] = triangle.as_slice() else {
                return input("a canonical triangle has not three corners");
            };
            list.push([*a, *b, *c]);
        }
    }
    let solve = Solve { u: &result.u, slope_x: &result.slope_x, slope_y: &result.slope_y, held: &result.held, solved: &solved, by_region: &by_region };
    let (values, order, interpolated, outside) = emitted_values(&mut reader, frame.regions, emitted, &solve, &scale.rat)?;
    let measures = emitted_measures(&mut reader, frame.regions, emitted, &solve, &values, knobs.compensated)?;
    Ok(Straight { values, order, unfold_counters: result.counters, interpolated, outside, measures })
}

/// A solved or interpolated slot: `SqrtSumV1.rational(Fraction(u) * scale)` with the slopes `Fraction(gx)`, `Fraction(gy)`.
fn moving<E: From<Decline>>(inverse_scale: &Rat, scale: &Rat, (r, r_float): (SqrtSum, f64), u: f64, slopes: (f64, f64)) -> Result<Emitted, E> {
    let value = SqrtSum::rational(&rat_of::<E>(u)?.mul(scale));
    let slope = (rat_of::<E>(slopes.0)?, rat_of::<E>(slopes.1)?);
    let numerators = (binary64::<E>(&value, inverse_scale)?, r_float);
    Ok(Emitted { exact: (value, r), numerators, form: Form::Moving { slope } })
}

/// A slot whose station stands still: `facts[slot][0]`.
fn held<T: StraightTables>(reader: &mut Reader<'_, T>, slot: Slot, (r, r_float): (SqrtSum, f64)) -> Result<Emitted, T::Error> {
    let inverse_scale = reader.inverse_scale.clone();
    let (s, _) = reader.fact(slot)?;
    let numerator = binary64::<T::Error>(s, &inverse_scale)?;
    Ok(Emitted { exact: (s.clone(), r), numerators: (numerator, r_float), form: Form::Held })
}

type Values = HashMap<Slot, Emitted, FxBuild>;

/// The loop of `map_straight_uv` over the emitted rings: `(values, their order, interpolated, outside)`.
fn emitted_values<T: StraightTables>(
    reader: &mut Reader<'_, T>,
    regions: &[u32],
    emitted: &[Vec<Vec<Key>>],
    solve: &Solve<'_>,
    scale: &Rat,
) -> Result<(Values, Vec<Slot>, i64, i64), T::Error> {
    let inverse_scale = reader.inverse_scale.clone();
    let mut values: Values = HashMap::default();
    let mut order: Vec<Slot> = Vec::new();
    let (mut interpolated, mut outside) = (0i64, 0i64);
    for (face, region) in regions.iter().enumerate() {
        for ring in &emitted[face] {
            for key in ring {
                let slot = (*region, *key);
                if values.contains_key(&slot) {
                    continue;
                }
                let r = reader.final_r(slot)?;
                let r_float = binary64::<T::Error>(&r, &inverse_scale)?;
                let r = (r, r_float);
                let found = if let Some(number) = solve.solved.get(&slot).copied() {
                    if solve.held[number] {
                        held(reader, slot, r)?
                    } else {
                        moving::<T::Error>(&inverse_scale, scale, r, solve.u[number], (solve.slope_x[number], solve.slope_y[number]))?
                    }
                } else {
                    interpolated += 1;
                    let Some(triangles) = solve.by_region.get(region) else {
                        return input("a region without canonical triangles (KeyError in the reference)");
                    };
                    let target = reader.chart(*key)?;
                    let charts = reader.region_charts(*region, triangles)?.to_vec();
                    match located(&charts, target) {
                        None => {
                            outside += 1;
                            held(reader, slot, r)?
                        }
                        Some((index, weights)) => {
                            if least(&weights) < 0.0 {
                                outside += 1;
                            }
                            let mut us = [0.0f64; 3];
                            for (at, item) in triangles[index].iter().enumerate() {
                                let Some(number) = solve.solved.get(&(*region, *item)) else {
                                    return input("a canonical corner without its unknown (KeyError in the reference)");
                                };
                                us[at] = solve.u[*number];
                            }
                            let u = weights[0] * us[0] + weights[1] * us[1] + weights[2] * us[2];
                            let [(ax, ay), (bx, by), (cx, cy)] = charts[index];
                            let doubled = (bx - ax) * (cy - ay) - (cx - ax) * (by - ay);
                            let gx = ((us[1] - us[0]) * (cy - ay) - (us[2] - us[0]) * (by - ay)) / doubled;
                            let gy = ((us[2] - us[0]) * (bx - ax) - (us[1] - us[0]) * (cx - ax)) / doubled;
                            moving::<T::Error>(&inverse_scale, scale, r, u, (gx, gy))?
                        }
                    }
                };
                values.insert(slot, found);
                order.push(slot);
            }
        }
    }
    Ok((values, order, interpolated, outside))
}

/// `_emitted_measures`: `(flipped triangles, their area in mm² rounded up, the largest n-gon centre gap in micrometres rounded up)`.
fn emitted_measures<T: StraightTables>(
    reader: &mut Reader<'_, T>,
    regions: &[u32],
    emitted: &[Vec<Vec<Key>>],
    solve: &Solve<'_>,
    values: &Values,
    compensated: bool,
) -> Result<[i64; 3], T::Error> {
    let mut signed: Vec<(u32, f64)> = Vec::new();
    let mut balance: HashMap<u32, f64, FxBuild> = HashMap::default();
    let mut gap = 0.0f64;
    for (face, region) in regions.iter().enumerate() {
        for ring in &emitted[face] {
            let size = ring.len();
            let mut points = Vec::with_capacity(size);
            for key in ring {
                points.push(reader.chart(*key)?);
            }
            let uv: Vec<(f64, f64)> = ring.iter().map(|key| values[&(*region, *key)].numerators).collect();
            let doubled = py_sum((0..size).map(|at| points[at].0 * points[(at + 1) % size].1 - points[(at + 1) % size].0 * points[at].1), compensated);
            let orient = if doubled >= 0.0 { 1.0 } else { -1.0 };
            let triangles = catch_unwind(AssertUnwindSafe(|| polyfill(&points))).or_else(|_| input("the polyfill panicked"))?;
            for [a, b, c] in triangles.iter().copied() {
                let area = orient * ((uv[b].0 - uv[a].0) * (uv[c].1 - uv[a].1) - (uv[c].0 - uv[a].0) * (uv[b].1 - uv[a].1));
                signed.push((*region, area));
                *balance.entry(*region).or_insert(0.0) += area;
            }
            if size < 4 || !ring.iter().all(|key| solve.solved.contains_key(&(*region, *key))) {
                continue;
            }
            let count = size as f64;
            let centre = (py_sum(points.iter().map(|point| point.0), compensated) / count, py_sum(points.iter().map(|point| point.1), compensated) / count);
            let Some(exact) = solved_at(reader, *region, centre, solve)? else {
                continue;
            };
            for [a, b, c] in triangles.iter().copied() {
                let Some((_, weights)) = located(&[[points[a], points[b], points[c]]], centre) else {
                    continue;
                };
                if least(&weights) < 0.0 {
                    continue;
                }
                let u_at = weights[0] * uv[a].0 + weights[1] * uv[b].0 + weights[2] * uv[c].0;
                let r_at = weights[0] * uv[a].1 + weights[1] * uv[b].1 + weights[2] * uv[c].1;
                let Some(distance) = hypot(u_at - exact.0, r_at - exact.1) else {
                    return input("a subnormal UV gap (CPython 3.11 rounds it by its own path)");
                };
                gap = py_max(gap, distance);
                break;
            }
        }
    }
    let (mut flipped, mut flipped_area) = (0i64, 0.0f64);
    for (region, area) in &signed {
        if *area != 0.0 && (*area > 0.0) != (balance[region] >= 0.0) {
            flipped += 1;
            flipped_area += area.abs() * 0.5;
        }
    }
    Ok([flipped, ceiling::<T::Error>(flipped_area * 1e6)?, ceiling::<T::Error>(gap * 1e6)?])
}

/// `int(ceil(value))`.
fn ceiling<E: From<Decline>>(value: f64) -> Result<i64, E> {
    let found = value.ceil();
    if !found.is_finite() || found.abs() >= 9.2e18 {
        return input("a measure without an int (ValueError or OverflowError in the reference)");
    }
    Ok(found as i64)
}

/// `solved_at(region, point)` of `_emitted_measures`: the solved `(u, r)` at a chart point inside a canonical triangle of the region, else `None`.
fn solved_at<T: StraightTables>(reader: &mut Reader<'_, T>, region: u32, point: Chart, solve: &Solve<'_>) -> Result<Option<(f64, f64)>, T::Error> {
    let Some(triangles) = solve.by_region.get(&region) else {
        return input("a region without canonical triangles (KeyError in the reference)");
    };
    let charts = reader.region_charts(region, triangles)?;
    let Some((index, weights)) = located(charts, point) else {
        return Ok(None);
    };
    if least(&weights) < 0.0 {
        return Ok(None);
    }
    let inverse_scale = reader.inverse_scale.clone();
    let (mut u_at, mut r_at) = (0.0f64, 0.0f64);
    for (key, weight) in triangles[index].iter().zip(weights) {
        let Some(number) = solve.solved.get(&(region, *key)) else {
            return input("a canonical corner without its unknown (KeyError in the reference)");
        };
        u_at += weight * solve.u[*number];
        let r = reader.fact((region, *key))?.1.clone();
        r_at += weight * binary64::<T::Error>(&r, &inverse_scale)?;
    }
    Ok(Some((u_at, r_at)))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_builtin_sum_is_a_left_fold_on_311_and_compensated_on_312() {
        let items = [1e16, 1.0, -1e16];
        assert_eq!(py_sum(items, false), 0.0);
        assert_eq!(py_sum(items, true), 1.0);
        assert_eq!(py_sum([-0.0], false).to_bits(), 0.0f64.to_bits());
        assert_eq!(py_sum(std::iter::empty(), true), 0.0);
    }

    fn rat(numerator: i64, denominator: u64) -> Rat {
        Rat::reduced(numerator.into(), denominator.into())
    }

    fn exact(x: i64, y: i64) -> Exact {
        (SqrtSum::rational(&rat(x, 1)), SqrtSum::rational(&rat(y, 1)))
    }

    /// One strip face of region 0 over a unit square (keys 0..4, two canonical triangles), every slot a source (`r` zero) held at its station.
    struct Square {
        points: Vec<Option<Exact>>,
        facts: HashMap<Slot, Exact, FxBuild>,
        gone: Vec<bool>,
        positions: Vec<Option<[f64; 3]>>,
        runs: Vec<RunRow>,
    }

    fn square() -> Square {
        let corners = [(0, 0), (1, 0), (1, 1), (0, 1)];
        Square {
            points: corners.iter().map(|(x, y)| Some(exact(*x, *y))).collect(),
            facts: corners.iter().enumerate().map(|(key, (x, _))| ((0, key as Key), exact(*x, 0))).collect(),
            gone: vec![false; 4],
            positions: corners.iter().map(|(x, y)| Some([*x as f64, *y as f64, 0.0])).collect(),
            runs: vec![RunRow { inverse_length: SqrtSum::rational(&rat(1, 1)), s_origin: SqrtSum::zero(), origin: [rat(0, 1), rat(0, 1)], covector: [rat(1, 1), rat(0, 1)] }],
        }
    }

    impl Square {
        fn resident(&self) -> Resident<'_> {
            Resident { points: &self.points, facts: &self.facts, gone: &self.gone, positions: &self.positions, runs: &self.runs }
        }
    }

    const KNOBS: Knobs = Knobs { hold_source: true, iterations: 8, guard_rounds: 2, compensated: false };

    #[test]
    fn a_held_square_keeps_its_facts_and_measures_nothing() {
        let data = square();
        let scale = scale_of(&IBig::from(1u8)).expect("a scale");
        let frame = Frame { regions: &[0], fans: &[false], runs: &[0] };
        let canonical = vec![vec![vec![0, 1, 2], vec![0, 2, 3]]];
        let emitted = vec![vec![vec![0, 1, 2, 3]]];
        let found = straight(&mut data.resident(), &KNOBS, &frame, &canonical, &emitted, &scale).expect("straightened");
        assert_eq!(found.order, [(0, 0), (0, 1), (0, 2), (0, 3)]);
        for (slot, (s, r)) in &data.facts {
            let item = &found.values[slot];
            assert!(same_value(&item.exact.1, r), "r is the final fact's");
            if item.form == Form::Held {
                assert!(same_value(&item.exact.0, s), "a held slot keeps its fact");
            }
        }
        assert_eq!(found.measures[0], 0, "nothing flipped");
    }

    #[test]
    fn what_the_tables_do_not_carry_is_named() {
        let mut data = square();
        let scale = scale_of(&IBig::from(1u8)).expect("a scale");
        let frame = Frame { regions: &[0], fans: &[false], runs: &[0] };
        let canonical = vec![vec![vec![0, 1, 2], vec![0, 2, 3]]];
        let emitted = vec![vec![vec![0, 1, 2, 3]]];
        data.gone[3] = true;
        let refused = straight(&mut data.resident(), &KNOBS, &frame, &canonical, &emitted, &scale).err();
        assert_eq!(refused, Some(Decline::Input("an emitted slot without its final fact (KeyError in the reference)".into())));
        data.gone[3] = false;
        data.positions[2] = None;
        let refused = straight(&mut data.resident(), &KNOBS, &frame, &canonical, &emitted, &scale).err();
        assert_eq!(refused, Some(Decline::Input("a vertex without its lattice position (KeyError in the reference)".into())));
        let uneven = straight(&mut square().resident(), &KNOBS, &frame, &canonical, &[], &scale).err();
        assert_eq!(uneven, Some(Decline::Input("the frame faces, canonical triangles and rings are not parallel".into())));
        assert_eq!(scale_of(&IBig::ZERO).err(), Some(Decline::Input("the scale is not positive".into())));
    }
}
