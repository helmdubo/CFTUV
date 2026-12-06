//! `uv_straighten.map_straight_uv` whole (STRAIGHT_UV_NATIVE_V1): the unknowns of `UNFOLD_ALONG_U_V1` (`unfold_input`), the solve (`cftuv_unfold::unfold`,
//! the port `unfold_u` the reference calls), the UV numerators and forms of the emitted slots and the measures of the emitted faces (`_emitted_measures`) in
//! ONE call. Every float is the reference's bit for bit: `lift.sqrt_sum_binary64` is the midpoint of the strict enclosure of `value * factor` divided as a
//! correctly rounded `int / int`, `float(Fraction)` likewise, `min`/`max` keep the first of equals, `math.hypot` is CPython 3.11's, and the builtin `sum` is
//! the one of the running CPython (a left fold on 3.11, Neumaier-compensated on 3.12+). The exact values of the answer are the reference's: a held or
//! unlocated slot keeps its fact's OBJECT, a solved one is a fresh `SqrtSumV1.rational(Fraction(u) * scale)` (zeros too), the `r` of a slot is the final
//! fact's object, the zero of a form is the module's `ZERO`.
//!
//! An input the port does not carry (a class, a missing key, a value the reference would raise on, a float it would not convert) is a decline
//! (`Err(why)`): nothing is applied, the shim names the refusal of the port and the reference answers.

use std::collections::HashMap;
use std::panic::{catch_unwind, AssertUnwindSafe};

use pyo3::prelude::*;
use pyo3::types::{PyDict, PyInt, PyTuple};

use cftuv_canon::fxhash::FxBuild;
use cftuv_clip::numeric::ENCLOSURE_BITS;
use cftuv_core::num::IBig;
use cftuv_core::pyfloat::{rat_to_f64, ratio_to_f64};
use cftuv_core::rat::Rat;
use cftuv_core::sqrt_sum::SqrtSum;
use cftuv_silhouette::pymath::{hypot, py_max, py_min, rat_of_float};
use cftuv_silhouette::silhouette::Key;
use cftuv_unfold::{polyfill, unfold, UnfoldInput};

use crate::materialize_hot::{carried, exact_dict, position_of, sequence, small_int, unsupported, Classes, Fail, Host, Keys, Read};
use crate::pyobj::{fresh_sqrt_sum_to_py, ibig_from_int, rat_from_number, sqrt_sum_from_py};

type Slot = (u32, Key);
type Chart = (f64, f64);

/// What the shim hands over for one `map_straight_uv`: the frame faces already read as their regions (`layout.region_of`), fan flags and runs.
pub struct StraightArgs<'r, 'py> {
    pub regions: &'r Bound<'py, PyAny>,
    pub fans: &'r Bound<'py, PyAny>,
    pub runs: &'r Bound<'py, PyAny>,
    pub canonical: &'r Bound<'py, PyAny>,
    pub rings: &'r Bound<'py, PyAny>,
    pub points: &'r Bound<'py, PyAny>,
    pub facts: &'r Bound<'py, PyAny>,
    pub final_facts: &'r Bound<'py, PyAny>,
    pub positions: &'r Bound<'py, PyAny>,
    pub scale: &'r Bound<'py, PyAny>,
    pub hold_source: bool,
    pub iterations: usize,
    pub guard_rounds: usize,
    pub zero: &'r Bound<'py, PyAny>,
    /// `(INTERPOLATED, INTERPOLATED_OUTSIDE, EMITTED_FLIPPED, EMITTED_FLIPPED_AREA, CENTROID_GAP)`.
    pub names: &'r Bound<'py, PyAny>,
    /// The builtin `sum` of floats is Neumaier-compensated on CPython 3.12+ and a plain left fold on 3.11 (Blender): the shim says which it runs on.
    pub compensated: bool,
}

impl Host {
    /// `(values, forms, counters)` of `map_straight_uv`, or `Err(why the port declined)`.
    pub fn straight_uv<'py>(&self, py: Python<'py>, args: &StraightArgs<'_, 'py>) -> PyResult<Result<Bound<'py, PyTuple>, String>> {
        let classes = self.classes()?;
        match straight(py, classes, args) {
            Ok(found) => Ok(Ok(found)),
            Err(Fail::Unsupported(why)) => Ok(Err(why)),
            Err(Fail::Py(error)) => Err(error),
        }
    }
}

/// `lift.sqrt_sum_binary64(value, factor=factor)`.
fn binary64(value: &SqrtSum, factor: &Rat) -> Read<f64> {
    if value.is_zero() {
        return Ok(0.0);
    }
    let (low, high, denominator) = value.scaled(factor).enclosure_parts(ENCLOSURE_BITS);
    ratio_to_f64(&(low + high), &(denominator << 1usize)).or_else(|_| unsupported("an exact value without a binary64 (OverflowError in the reference)"))
}

fn float_of_rat(value: &Rat) -> Read<f64> {
    rat_to_f64(value).or_else(|_| unsupported("a Fraction without a binary64 (OverflowError in the reference)"))
}

/// `SqrtSumV1.rational(Fraction(number) * factor)` as a fresh object.
fn rational_of<'py>(py: Python<'py>, classes: &Classes, number: f64, factor: &Rat) -> Read<(SqrtSum, Bound<'py, PyAny>)> {
    let Some(exact) = rat_of_float(number) else {
        return unsupported("a non-finite float has no Fraction (ValueError or OverflowError in the reference)");
    };
    let value = SqrtSum::rational(&exact.mul(factor));
    let object = fresh_sqrt_sum_to_py(py, &classes.pool, &value)?;
    Ok((value, object))
}

/// The builtin `sum(items)` of floats from the `int` zero: `0 + x0` (a negative zero becomes a zero), then a left fold (CPython 3.11) or Neumaier's
/// compensated sum with the compensation added at the end when it is non-zero and finite (CPython 3.12+, `builtin_sum_impl`).
fn py_sum(items: impl IntoIterator<Item = f64>, compensated: bool) -> f64 {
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

/// A fact `(s, r)` of the table: the pair object (its items are the objects the answer keeps) and its values.
pub(crate) struct Fact<'py> {
    pub(crate) object: Bound<'py, PyTuple>,
    pub(crate) s: SqrtSum,
    pub(crate) r: SqrtSum,
}

/// Where the tables read `facts`, `final_facts` and `points`: the reference's dicts (the call of `map_straight_uv`), or the tables the silhouette pass of
/// the same call already read (SHAPED_TAIL_NATIVE_V1): the facts by slot with their objects, the chart points by key, and `final_facts` as the pass makes it,
/// `facts` without the keys it dissolved (the same objects).
pub(crate) enum Source<'r, 'py> {
    Python { fact_table: &'r Bound<'py, PyDict>, final_table: &'r Bound<'py, PyDict>, point_table: &'r Bound<'py, PyDict> },
    Resident {
        points: &'r [Option<(SqrtSum, SqrtSum)>],
        facts: &'r HashMap<Slot, (SqrtSum, SqrtSum), FxBuild>,
        objects: &'r HashMap<Slot, Bound<'py, PyTuple>, FxBuild>,
        gone: &'r [bool],
    },
}

pub(crate) struct Tables<'r, 'a, 'py> {
    pub(crate) py: Python<'py>,
    pub(crate) classes: &'r Classes,
    pub(crate) source: Source<'r, 'py>,
    pub(crate) keys: Keys<'a, 'py>,
    pub(crate) inverse_scale: Rat,
    pub(crate) facts: HashMap<Slot, Fact<'py>, FxBuild>,
    charts: HashMap<Key, Chart, FxBuild>,
    /// The charts of the canonical triangles of each region, in their order: one per region, not one per interpolated slot or located n-gon.
    region_charts: HashMap<u32, Vec<[Chart; 3]>, FxBuild>,
}

impl<'r, 'a, 'py> Tables<'r, 'a, 'py> {
    pub(crate) fn new(py: Python<'py>, classes: &'r Classes, source: Source<'r, 'py>, keys: Keys<'a, 'py>, inverse_scale: Rat) -> Tables<'r, 'a, 'py> {
        Tables { py, classes, source, keys, inverse_scale, facts: HashMap::default(), charts: HashMap::default(), region_charts: HashMap::default() }
    }

    pub(crate) fn slot_object(&self, slot: Slot) -> PyResult<Bound<'py, PyTuple>> {
        PyTuple::new(self.py, [slot.0.into_pyobject(self.py)?.into_any(), self.keys.objects[slot.1 as usize].clone()])
    }

    /// `facts[slot]`.
    fn fact(&mut self, slot: Slot) -> Read<&Fact<'py>> {
        if !self.facts.contains_key(&slot) {
            let fact_table = match &self.source {
                Source::Python { fact_table, .. } => *fact_table,
                Source::Resident { facts, objects, .. } => {
                    let (Some((s, r)), Some(object)) = (facts.get(&slot), objects.get(&slot)) else {
                        return unsupported("a slot without its fact (KeyError in the reference)");
                    };
                    let fact = Fact { object: object.clone(), s: s.clone(), r: r.clone() };
                    self.facts.insert(slot, fact);
                    return Ok(&self.facts[&slot]);
                }
            };
            let Some(found) = fact_table.get_item(self.slot_object(slot)?)? else {
                return unsupported("a slot without its fact (KeyError in the reference)");
            };
            let Ok(object) = found.cast_exact::<PyTuple>().map(|item| item.clone()) else {
                return unsupported("a fact is not a tuple");
            };
            if object.len() != 2 {
                return unsupported("a fact is not an (s, r) pair");
            }
            let s = carried(sqrt_sum_from_py(&self.classes.pool, &object.get_item(0)?), "a fact's s")?;
            let r = carried(sqrt_sum_from_py(&self.classes.pool, &object.get_item(1)?), "a fact's r")?;
            self.facts.insert(slot, Fact { object, s, r });
        }
        Ok(&self.facts[&slot])
    }

    /// `_chart(points, key, inverse_scale)`.
    fn chart(&mut self, key: Key) -> Read<Chart> {
        if let Some(found) = self.charts.get(&key) {
            return Ok(*found);
        }
        let (x, y) = match &self.source {
            Source::Python { point_table, .. } => {
                let object = self.keys.objects[key as usize].clone();
                let Some(point) = point_table.get_item(object)? else {
                    return unsupported("a vertex without its chart point (KeyError in the reference)");
                };
                let Ok(pair) = point.cast_exact::<PyTuple>() else {
                    return unsupported("a chart point is not a tuple");
                };
                if pair.len() != 2 {
                    return unsupported("a chart point is not a pair");
                }
                (carried(sqrt_sum_from_py(&self.classes.pool, &pair.get_item(0)?), "a chart x")?, carried(sqrt_sum_from_py(&self.classes.pool, &pair.get_item(1)?), "a chart y")?)
            }
            Source::Resident { points, .. } => match points.get(key as usize) {
                Some(Some((x, y))) => (x.clone(), y.clone()),
                _ => return unsupported("a vertex without its chart point (KeyError in the reference)"),
            },
        };
        let found = (binary64(&x, &self.inverse_scale)?, binary64(&y, &self.inverse_scale)?);
        self.charts.insert(key, found);
        Ok(found)
    }

    fn triangle_charts(&mut self, triangle: &[Key; 3]) -> Read<[Chart; 3]> {
        Ok([self.chart(triangle[0])?, self.chart(triangle[1])?, self.chart(triangle[2])?])
    }

    /// The charts of `triangles` (the canonical triangles of `region`), computed once per region.
    fn region_charts(&mut self, region: u32, triangles: &[[Key; 3]]) -> Read<&[[Chart; 3]]> {
        if !self.region_charts.contains_key(&region) {
            let mut charts = Vec::with_capacity(triangles.len());
            for triangle in triangles {
                charts.push(self.triangle_charts(triangle)?);
            }
            self.region_charts.insert(region, charts);
        }
        Ok(&self.region_charts[&region])
    }

    /// `final_facts[slot][1]`: the object and its value.
    fn final_r(&mut self, slot: Slot) -> Read<(Bound<'py, PyAny>, SqrtSum)> {
        match &self.source {
            Source::Python { final_table, .. } => {
                let Some(found) = final_table.get_item(self.slot_object(slot)?)? else {
                    return unsupported("an emitted slot without its final fact (KeyError in the reference)");
                };
                let Ok(pair) = found.cast_exact::<PyTuple>() else {
                    return unsupported("a final fact is not a tuple");
                };
                if pair.len() != 2 {
                    return unsupported("a final fact is not an (s, r) pair");
                }
                let r = pair.get_item(1)?;
                let value = carried(sqrt_sum_from_py(&self.classes.pool, &r), "a final r")?;
                Ok((r, value))
            }
            Source::Resident { gone, .. } => {
                if gone.get(slot.1 as usize).copied().unwrap_or(false) {
                    return unsupported("an emitted slot without its final fact (KeyError in the reference)");
                }
                let fact = self.fact(slot).map_err(|_| Fail::Unsupported("an emitted slot without its final fact (KeyError in the reference)".into()))?;
                Ok((fact.object.get_item(1)?, fact.r.clone()))
            }
        }
    }
}

pub(crate) fn rings_of<'a, 'py>(py: Python<'py>, face: &Bound<'py, PyAny>, keys: &mut Keys<'a, 'py>, what: &str) -> Read<Vec<Vec<Key>>> {
    let mut found = Vec::new();
    for ring in sequence(face, what)? {
        let mut ids = Vec::new();
        for key in sequence(&ring, what)? {
            ids.push(keys.key(py, &key)?);
        }
        found.push(ids);
    }
    Ok(found)
}

/// `_run_station(run, inverse_scale)`: `(s0, x0, y0, cx, cy)`.
fn run_station(classes: &Classes, run: &Bound<'_, PyAny>, inverse_scale: &Rat, unit: f64) -> Read<[f64; 5]> {
    let pool = &classes.pool;
    let exact = |name: &str| -> Read<SqrtSum> { carried(sqrt_sum_from_py(pool, &carried(run.getattr(name), name)?), name) };
    let pair = |name: &str| -> Read<[Rat; 2]> {
        let items = sequence(&carried(run.getattr(name), name)?, name)?;
        if items.len() < 2 {
            return unsupported(format!("a run's {name} has fewer than two numbers"));
        }
        Ok([carried(rat_from_number(pool, &items[0]), name)?, carried(rat_from_number(pool, &items[1]), name)?])
    };
    let inverse = binary64(&exact("inverse_length")?, &Rat::one())?;
    let s0 = binary64(&exact("s_origin")?, inverse_scale)?;
    let [ox, oy] = pair("origin")?;
    let [kx, ky] = pair("covector")?;
    Ok([s0, float_of_rat(&ox)? * unit, float_of_rat(&oy)? * unit, float_of_rat(&kx)? * inverse, float_of_rat(&ky)? * inverse])
}

fn root(parent: &mut [usize], mut node: usize) -> usize {
    while parent[node] != node {
        parent[node] = parent[parent[node]];
        node = parent[node];
    }
    node
}

/// The UV value of an emitted slot: the objects of the answer, the numerators `_emitted_measures` reads and the exact `(value, r)` (the UV numerators the
/// frozen silhouette pass and the assembly read, SHAPED_TAIL_NATIVE_V1).
pub(crate) struct Emitted<'py> {
    pub(crate) value: Bound<'py, PyAny>,
    pub(crate) r: Bound<'py, PyAny>,
    pub(crate) form: Bound<'py, PyAny>,
    numerators: (f64, f64),
    pub(crate) exact: (SqrtSum, SqrtSum),
}

/// The slots of the canonical rings in order of first sight, one unknown per island of equal facts (strips with strips, fans with fans):
/// `(slots of each unknown, the unknown of each slot)`.
fn islands(tables: &mut Tables<'_, '_, '_>, regions: &[u32], fans: &[bool], canonical: &[Vec<Vec<Key>>]) -> Read<(Vec<Vec<Slot>>, HashMap<Slot, usize, FxBuild>)> {
    let mut order: HashMap<Slot, usize, FxBuild> = HashMap::default();
    let mut ordered: Vec<Slot> = Vec::new();
    for (face, region) in regions.iter().enumerate() {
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
    for (face, region) in regions.iter().enumerate() {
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
                    entry.push((*region, a, b, fans[face]));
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
            if fan_a != fan_b || !same_fact(tables, (region_a, a), (region_b, a))? || !same_fact(tables, (region_a, b), (region_b, b))? {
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

/// The constants of one call that are not tables: `hold_source`, the unfold's rounds, the module's `ZERO`, which `sum` the running CPython has.
pub(crate) struct Knobs<'r, 'py> {
    pub(crate) hold_source: bool,
    pub(crate) iterations: usize,
    pub(crate) guard_rounds: usize,
    pub(crate) zero: &'r Bound<'py, PyAny>,
    pub(crate) compensated: bool,
}

/// `unfold_input` past its islands: the numbers of `UnfoldInputV1`.
fn unfold_numbers(
    tables: &mut Tables<'_, '_, '_>,
    args: &Knobs<'_, '_>,
    position_table: &Bound<'_, PyDict>,
    (regions, runs, canonical): (&[u32], &[Bound<'_, PyAny>], &[Vec<Vec<Key>>]),
    (slots, solved): (&[Vec<Slot>], &HashMap<Slot, usize, FxBuild>),
    unit: f64,
) -> Read<UnfoldInput> {
    let inverse_scale = tables.inverse_scale.clone();
    let (mut positions, mut chart_rows, mut r_rows, mut s_rows, mut source_rows) = (Vec::new(), Vec::new(), Vec::new(), Vec::new(), Vec::new());
    for members in slots {
        let (region, key) = members[0];
        let fact = tables.fact((region, key))?;
        let (r_float, s_float, source) = (binary64(&fact.r, &inverse_scale)?, binary64(&fact.s, &inverse_scale)?, fact.r.is_zero());
        let Some(position) = position_table.get_item(tables.keys.objects[key as usize].clone())? else {
            return unsupported("a vertex without its lattice position (KeyError in the reference)");
        };
        positions.extend(position_of(tables.classes, &position)?);
        let (x, y) = tables.chart(key)?;
        chart_rows.extend([x, y]);
        r_rows.push(r_float);
        s_rows.push(s_float);
        source_rows.push(source);
    }
    let mut starts = vec![0usize];
    let (mut corners, mut stations) = (Vec::new(), Vec::new());
    let mut run_stations: HashMap<usize, [f64; 5], FxBuild> = HashMap::default();
    for (face, region) in regions.iter().enumerate() {
        let run = &runs[face];
        let station = match run_stations.get(&(run.as_ptr() as usize)) {
            Some(found) => *found,
            None => {
                let found = run_station(tables.classes, run, &inverse_scale, unit)?;
                run_stations.insert(run.as_ptr() as usize, found);
                found
            }
        };
        let [s0, x0, y0, cx, cy] = station;
        for ring in &canonical[face] {
            for key in ring {
                corners.push(solved[&(*region, *key)]);
                let (x, y) = tables.chart(*key)?;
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
        hold_source: args.hold_source,
        iterations: args.iterations,
        guard_rounds: args.guard_rounds,
    })
}

/// `scale` (an exact positive `int`): `(Fraction(scale), Fraction(1, scale), float(Fraction(1, scale)))`.
pub(crate) fn scale_of(scale: &Bound<'_, PyAny>) -> Read<(Rat, Rat, f64)> {
    if !scale.is_exact_instance_of::<PyInt>() {
        return unsupported("the scale is not an int");
    }
    let scale = carried(ibig_from_int(scale), "the scale")?;
    if scale <= IBig::ZERO {
        return unsupported("the scale is not positive");
    }
    let scale_rat = Rat::from_int(scale);
    let inverse_scale = Rat::one().div(&scale_rat).map_err(|_| Fail::Unsupported("a zero scale".into()))?;
    let unit = float_of_rat(&inverse_scale)?;
    Ok((scale_rat, inverse_scale, unit))
}

/// The frame faces as the port reads them: `(regions, fan flags, runs)`, parallel.
pub(crate) type FrameRows<'py> = (Vec<u32>, Vec<bool>, Vec<Bound<'py, PyAny>>);

/// The frame faces as the port reads them (`FrameRows`).
pub(crate) fn frame_rows<'py>(regions: &Bound<'py, PyAny>, fans: &Bound<'py, PyAny>, runs: &Bound<'py, PyAny>) -> Read<FrameRows<'py>> {
    let regions = sequence(regions, "regions")?.iter().map(|item| small_int(item, "a region")).collect::<Read<Vec<u32>>>()?;
    let fans = sequence(fans, "fans")?.iter().map(|item| carried(item.extract::<bool>(), "a fan flag")).collect::<Read<Vec<bool>>>()?;
    let runs = sequence(runs, "runs")?;
    Ok((regions, fans, runs))
}

/// What `map_straight_uv` computes before it builds its dicts: the values of the emitted slots in their order, the counters of the unfold, the
/// interpolated and outside counts and the three measures.
pub(crate) struct Straight<'py> {
    pub(crate) values: Values<'py>,
    pub(crate) order: Vec<Slot>,
    unfold_counters: Vec<(&'static str, i64)>,
    interpolated: i64,
    outside: i64,
    measures: [i64; 3],
}

/// `map_straight_uv` on its tables: the islands, the unfold, the emitted values and the measures.
#[allow(clippy::too_many_arguments)]
pub(crate) fn straight_core<'py>(
    tables: &mut Tables<'_, '_, 'py>,
    knobs: &Knobs<'_, 'py>,
    (regions, fans, runs): (&[u32], &[bool], &[Bound<'py, PyAny>]),
    canonical: &[Vec<Vec<Key>>],
    emitted: &[Vec<Vec<Key>>],
    position_table: &Bound<'py, PyDict>,
    (scale_rat, unit): (&Rat, f64),
) -> Read<Straight<'py>> {
    let (slots, solved) = islands(tables, regions, fans, canonical)?;
    let input = unfold_numbers(tables, knobs, position_table, (regions, runs, canonical), (&slots[..], &solved), unit)?;
    let result = match catch_unwind(AssertUnwindSafe(|| unfold(&input))) {
        Ok(Ok(result)) => result,
        Ok(Err(error)) => return unsupported(format!("the unfold declines: {}", error.0)),
        Err(_) => return unsupported("the unfold panicked"),
    };
    let mut by_region: HashMap<u32, Vec<[Key; 3]>, FxBuild> = HashMap::default();
    for (face, region) in regions.iter().enumerate() {
        let list = by_region.entry(*region).or_default();
        for triangle in &canonical[face] {
            let [a, b, c] = triangle.as_slice() else {
                return unsupported("a canonical triangle has not three corners");
            };
            list.push([*a, *b, *c]);
        }
    }
    let solve = Solve { u: &result.u, slope_x: &result.slope_x, slope_y: &result.slope_y, held: &result.held, solved: &solved, by_region: &by_region };
    let (values, order, interpolated, outside) = emitted_values(tables, knobs.zero, regions, emitted, &solve, scale_rat)?;
    let measures = emitted_measures(tables, regions, emitted, &solve, &values, knobs.compensated)?;
    Ok(Straight { values, order, unfold_counters: result.counters, interpolated, outside, measures })
}

/// `(values, forms)` of `map_straight_uv` as the reference builds them.
pub(crate) fn straight_dicts<'py>(tables: &Tables<'_, '_, 'py>, found: &Straight<'py>) -> Read<(Bound<'py, PyDict>, Bound<'py, PyDict>)> {
    let py = tables.py;
    let values_dict = PyDict::new(py);
    let forms_dict = PyDict::new(py);
    for slot in &found.order {
        let item = &found.values[slot];
        let key = tables.slot_object(*slot)?;
        values_dict.set_item(&key, PyTuple::new(py, [item.value.clone(), item.r.clone()])?)?;
        forms_dict.set_item(&key, PyTuple::new(py, [item.form.clone()])?)?;
    }
    Ok((values_dict, forms_dict))
}

/// The counter names (`INTERPOLATED, INTERPOLATED_OUTSIDE, EMITTED_FLIPPED, EMITTED_FLIPPED_AREA, CENTROID_GAP`), checked.
pub(crate) fn counter_names<'py>(names: &Bound<'py, PyAny>) -> Read<Vec<Bound<'py, PyAny>>> {
    let names = sequence(names, "the counter names")?;
    if names.len() != 5 {
        return unsupported("the counter names are not five");
    }
    Ok(names)
}

/// The counters of `map_straight_uv`: the unfold's, the interpolated and outside counts when not zero, the three measures.
pub(crate) fn straight_counters<'py>(py: Python<'py>, found: &Straight<'py>, names: &[Bound<'py, PyAny>]) -> Read<Bound<'py, PyTuple>> {
    let mut counters: Vec<Bound<'py, PyAny>> = Vec::new();
    for (name, value) in &found.unfold_counters {
        counters.push((*name, *value).into_pyobject(py)?.into_any());
    }
    for (name, value) in [(&names[0], found.interpolated), (&names[1], found.outside)] {
        if value != 0 {
            let Ok(number) = value.into_pyobject(py);
            counters.push(PyTuple::new(py, [name.clone(), number.into_any()])?.into_any());
        }
    }
    for (name, value) in names[2..].iter().zip(found.measures) {
        let Ok(number) = value.into_pyobject(py);
        counters.push(PyTuple::new(py, [name.clone(), number.into_any()])?.into_any());
    }
    Ok(PyTuple::new(py, counters)?)
}

fn straight<'py>(py: Python<'py>, classes: &Classes, args: &StraightArgs<'_, 'py>) -> Read<Bound<'py, PyTuple>> {
    let (scale_rat, inverse_scale, unit) = scale_of(args.scale)?;
    let (regions, fans, runs) = frame_rows(args.regions, args.fans, args.runs)?;
    let canonical_faces = sequence(args.canonical, "canonical")?;
    let ring_faces = sequence(args.rings, "rings")?;
    let faces = regions.len();
    if fans.len() != faces || runs.len() != faces || canonical_faces.len() != faces || ring_faces.len() != faces {
        return unsupported("the frame faces, canonical triangles and rings are not parallel");
    }
    let (fact_table, final_table, point_table, position_table) =
        (exact_dict(args.facts, "facts")?, exact_dict(args.final_facts, "final facts")?, exact_dict(args.points, "points")?, exact_dict(args.positions, "positions")?);
    let mut tables = Tables::new(py, classes, Source::Python { fact_table, final_table, point_table }, Keys::new(), inverse_scale);
    let mut canonical = Vec::with_capacity(faces);
    let mut emitted = Vec::with_capacity(faces);
    for (triangles, rings) in canonical_faces.iter().zip(&ring_faces) {
        canonical.push(rings_of(py, triangles, &mut tables.keys, "canonical triangles")?);
        emitted.push(rings_of(py, rings, &mut tables.keys, "emitted rings")?);
    }
    let knobs = Knobs { hold_source: args.hold_source, iterations: args.iterations, guard_rounds: args.guard_rounds, zero: args.zero, compensated: args.compensated };
    let names = counter_names(args.names)?;
    let found = straight_core(&mut tables, &knobs, (&regions, &fans, &runs), &canonical, &emitted, position_table, (&scale_rat, unit))?;
    let (values, forms) = straight_dicts(&tables, &found)?;
    let counters = straight_counters(py, &found, &names)?;
    Ok(PyTuple::new(py, [values.into_any(), forms.into_any(), counters.into_any()])?)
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

pub(crate) type Values<'py> = HashMap<Slot, Emitted<'py>, FxBuild>;

/// A solved or interpolated slot: `(SqrtSumV1.rational(Fraction(u) * scale), r)` with the form `((value, _exact(gx), _exact(gy), ZERO),)`.
fn moving<'py>(tables: &Tables<'_, '_, 'py>, zero: &Bound<'py, PyAny>, scale: &Rat, (r, r_value, r_float): (Bound<'py, PyAny>, SqrtSum, f64), u: f64, slopes: (f64, f64)) -> Read<Emitted<'py>> {
    let (py, classes) = (tables.py, tables.classes);
    let (value, object) = rational_of(py, classes, u, scale)?;
    let (_, slope_x) = rational_of(py, classes, slopes.0, &Rat::one())?;
    let (_, slope_y) = rational_of(py, classes, slopes.1, &Rat::one())?;
    let form = PyTuple::new(py, [object.clone(), slope_x, slope_y, zero.clone()])?.into_any();
    let numerators = (binary64(&value, &tables.inverse_scale)?, r_float);
    Ok(Emitted { value: object, r, form, numerators, exact: (value, r_value) })
}

/// The loop of `map_straight_uv` over the emitted rings: `(values, their order, interpolated, outside)`.
fn emitted_values<'py>(
    tables: &mut Tables<'_, '_, 'py>,
    zero: &Bound<'py, PyAny>,
    regions: &[u32],
    emitted: &[Vec<Vec<Key>>],
    solve: &Solve<'_>,
    scale: &Rat,
) -> Read<(Values<'py>, Vec<Slot>, i64, i64)> {
    let inverse_scale = tables.inverse_scale.clone();
    let mut values: Values<'py> = HashMap::default();
    let mut order: Vec<Slot> = Vec::new();
    let (mut interpolated, mut outside) = (0i64, 0i64);
    for (face, region) in regions.iter().enumerate() {
        for ring in &emitted[face] {
            for key in ring {
                let slot = (*region, *key);
                if values.contains_key(&slot) {
                    continue;
                }
                let (r, r_value) = tables.final_r(slot)?;
                let r_float = binary64(&r_value, &inverse_scale)?;
                let r = (r, r_value, r_float);
                let found = if let Some(number) = solve.solved.get(&slot).copied() {
                    if solve.held[number] {
                        held(tables, slot, zero, r)?
                    } else {
                        moving(tables, zero, scale, r, solve.u[number], (solve.slope_x[number], solve.slope_y[number]))?
                    }
                } else {
                    interpolated += 1;
                    let Some(triangles) = solve.by_region.get(region) else {
                        return unsupported("a region without canonical triangles (KeyError in the reference)");
                    };
                    let target = tables.chart(*key)?;
                    let charts = tables.region_charts(*region, triangles)?.to_vec();
                    match located(&charts, target) {
                        None => {
                            outside += 1;
                            held(tables, slot, zero, r)?
                        }
                        Some((index, weights)) => {
                            if least(&weights) < 0.0 {
                                outside += 1;
                            }
                            let mut us = [0.0f64; 3];
                            for (at, item) in triangles[index].iter().enumerate() {
                                let Some(number) = solve.solved.get(&(*region, *item)) else {
                                    return unsupported("a canonical corner without its unknown (KeyError in the reference)");
                                };
                                us[at] = solve.u[*number];
                            }
                            let u = weights[0] * us[0] + weights[1] * us[1] + weights[2] * us[2];
                            let [(ax, ay), (bx, by), (cx, cy)] = charts[index];
                            let doubled = (bx - ax) * (cy - ay) - (cx - ax) * (by - ay);
                            let gx = ((us[1] - us[0]) * (cy - ay) - (us[2] - us[0]) * (by - ay)) / doubled;
                            let gy = ((us[2] - us[0]) * (bx - ax) - (us[1] - us[0]) * (cx - ax)) / doubled;
                            moving(tables, zero, scale, r, u, (gx, gy))?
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

/// Value equality of two facts (`facts[a] == facts[b]`: the terms compared by value, an `int` coefficient equal to the same `Fraction`).
fn same_fact(tables: &mut Tables<'_, '_, '_>, left: Slot, right: Slot) -> Read<bool> {
    let (s, r) = {
        let fact = tables.fact(left)?;
        (fact.s.clone(), fact.r.clone())
    };
    let other = tables.fact(right)?;
    Ok(same_value(&s, &other.s) && same_value(&r, &other.r))
}

fn same_value(left: &SqrtSum, right: &SqrtSum) -> bool {
    let (left, right) = (left.terms(), right.terms());
    left.len() == right.len() && left.iter().zip(right).all(|(a, b)| a.radicand == b.radicand && a.coef.value() == b.coef.value())
}

/// A slot whose station stands still: `(facts[slot][0], r)` with the form `((facts[slot][0], ZERO, ZERO, ZERO),)`.
fn held<'py>(tables: &mut Tables<'_, '_, 'py>, slot: Slot, zero: &Bound<'py, PyAny>, (r, r_value, r_float): (Bound<'py, PyAny>, SqrtSum, f64)) -> Read<Emitted<'py>> {
    let (py, inverse_scale) = (tables.py, tables.inverse_scale.clone());
    let fact = tables.fact(slot)?;
    let value = fact.object.get_item(0)?;
    let numerator = binary64(&fact.s, &inverse_scale)?;
    let exact = (fact.s.clone(), r_value);
    let form = PyTuple::new(py, [value.clone(), zero.clone(), zero.clone(), zero.clone()])?.into_any();
    Ok(Emitted { value, r, form, numerators: (numerator, r_float), exact })
}

/// `_emitted_measures`: `(flipped triangles, their area in mm² rounded up, the largest n-gon centre gap in micrometres rounded up)`.
fn emitted_measures(
    tables: &mut Tables<'_, '_, '_>,
    regions: &[u32],
    emitted: &[Vec<Vec<Key>>],
    solve: &Solve<'_>,
    values: &Values<'_>,
    compensated: bool,
) -> Read<[i64; 3]> {
    let mut signed: Vec<(u32, f64)> = Vec::new();
    let mut balance: HashMap<u32, f64, FxBuild> = HashMap::default();
    let mut gap = 0.0f64;
    for (face, region) in regions.iter().enumerate() {
        for ring in &emitted[face] {
            let size = ring.len();
            let mut points = Vec::with_capacity(size);
            for key in ring {
                points.push(tables.chart(*key)?);
            }
            let uv: Vec<(f64, f64)> = ring.iter().map(|key| values[&(*region, *key)].numerators).collect();
            let doubled = py_sum((0..size).map(|at| points[at].0 * points[(at + 1) % size].1 - points[(at + 1) % size].0 * points[at].1), compensated);
            let orient = if doubled >= 0.0 { 1.0 } else { -1.0 };
            let triangles = catch_unwind(AssertUnwindSafe(|| polyfill(&points))).or_else(|_| unsupported("the polyfill panicked"))?;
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
            let Some(exact) = solved_at(tables, *region, centre, solve)? else {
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
                    return unsupported("a subnormal UV gap (CPython 3.11 rounds it by its own path)");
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
    Ok([flipped, ceiling(flipped_area * 1e6)?, ceiling(gap * 1e6)?])
}

/// `int(ceil(value))`.
fn ceiling(value: f64) -> Read<i64> {
    let found = value.ceil();
    if !found.is_finite() || found.abs() >= 9.2e18 {
        return unsupported("a measure without an int (ValueError or OverflowError in the reference)");
    }
    Ok(found as i64)
}

/// `solved_at(region, point)` of `_emitted_measures`: the solved `(u, r)` at a chart point inside a canonical triangle of the region, else `None`.
fn solved_at(tables: &mut Tables<'_, '_, '_>, region: u32, point: Chart, solve: &Solve<'_>) -> Read<Option<(f64, f64)>> {
    let Some(triangles) = solve.by_region.get(&region) else {
        return unsupported("a region without canonical triangles (KeyError in the reference)");
    };
    let charts = tables.region_charts(region, triangles)?;
    let Some((index, weights)) = located(charts, point) else {
        return Ok(None);
    };
    if least(&weights) < 0.0 {
        return Ok(None);
    }
    let inverse_scale = tables.inverse_scale.clone();
    let (mut u_at, mut r_at) = (0.0f64, 0.0f64);
    for (key, weight) in triangles[index].iter().zip(weights) {
        let Some(number) = solve.solved.get(&(region, *key)) else {
            return unsupported("a canonical corner without its unknown (KeyError in the reference)");
        };
        u_at += weight * solve.u[*number];
        let r = tables.fact((region, *key))?.r.clone();
        r_at += weight * binary64(&r, &inverse_scale)?;
    }
    Ok(Some((u_at, r_at)))
}

#[cfg(test)]
mod tests {
    use super::py_sum;

    #[test]
    fn the_builtin_sum_is_a_left_fold_on_311_and_compensated_on_312() {
        let items = [1e16, 1.0, -1e16];
        assert_eq!(py_sum(items, false), 0.0);
        assert_eq!(py_sum(items, true), 1.0);
        assert_eq!(py_sum([-0.0], false).to_bits(), 0.0f64.to_bits());
        assert_eq!(py_sum(std::iter::empty(), true), 0.0);
    }
}
