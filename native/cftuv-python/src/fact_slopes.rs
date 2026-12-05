//! `parametric._fact_slopes_of(...)` with `_fact_floats` of its answer (FACT_SLOPES_NATIVE_V1): the slopes `(s, r)` of the facts before the cut, by the
//! formulas of the faces (`run`, fan, line), checked at a rung and between equal answers, and their binary64s, in ONE call. The roots of the lines
//! (`transverse_root`, the only effect) are the reference's, computed in Python before the call (`_fact_roots`), so the port is a pure function.
//!
//! The answer is the reference's object for object: a station is computed once per `(run_id, key)` and a transverse once per `(line identity, key)`, and
//! every slot that reads it holds the SAME object; a fan's station and a rung's `s` are the module's `_ZERO`, a vertex without a slope holds `_ZERO_PAIR`; a
//! slot's pair is a fresh tuple. The identity of a line decides which formulas are one (`id(line)`, numbered by the shim), the equality of a run id which
//! stations are one: a copy of a line is another formula, as in the reference. A refusal (`ParametricRefusal(PARAM_IDENTITY_AT_POINT, ...)`) is returned as
//! `(kind, region, key)` of the first slot the reference refuses, and the shim raises it with the reference's text. An input the port does not carry is a
//! decline (`Err(why)`): nothing is applied, and the reference answers.

use std::collections::HashMap;

use pyo3::prelude::*;
use pyo3::types::{PyDict, PyString, PyTuple};

use cftuv_canon::fxhash::FxBuild;
use cftuv_clip::numeric::ENCLOSURE_BITS;
use cftuv_core::products::ProductMemo;
use cftuv_core::pyfloat::ratio_to_f64;
use cftuv_core::rat::Rat;
use cftuv_core::sqrt_sum::SqrtSum;
use cftuv_silhouette::silhouette::Key;

use crate::materialize_hot::{carried, exact_dict, pair_of, rat_of, sequence, small_int, unsupported, Classes, Fail, Host, Keys, Read};
use crate::pyobj::{fresh_sqrt_sum_to_py, sqrt_sum_from_py};

/// What the shim hands over: per frame face its region, fan flag, run (number by run id, index by identity), line (index by identity) and root (index by
/// `line.q`), then the runs `(covector x, covector y, inverse length)`, the lines `(a, b)`, the roots, the cycles, `key_slope`, the rungs and the zeros.
pub struct FactArgs<'r, 'py> {
    pub regions: &'r Bound<'py, PyAny>,
    pub fans: &'r Bound<'py, PyAny>,
    pub run_ids: &'r Bound<'py, PyAny>,
    pub run_objects: &'r Bound<'py, PyAny>,
    pub line_objects: &'r Bound<'py, PyAny>,
    pub root_numbers: &'r Bound<'py, PyAny>,
    pub runs: &'r Bound<'py, PyAny>,
    pub lines: &'r Bound<'py, PyAny>,
    pub roots: &'r Bound<'py, PyAny>,
    pub cycles: &'r Bound<'py, PyAny>,
    pub key_slope: &'r Bound<'py, PyAny>,
    pub rungs: &'r Bound<'py, PyAny>,
    pub zero: &'r Bound<'py, PyAny>,
    pub zero_pair: &'r Bound<'py, PyAny>,
}

/// `s` of a pair: the module's zero (a fan) or a computed station.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Station {
    Zero,
    At(usize),
}

/// One answer of a slot: `_ZERO_PAIR` (no slope) or `(station, transverse)`.
#[derive(Clone, Copy)]
enum Pair {
    ZeroPair,
    Computed(Station, usize),
}

/// A refusal of the reference: `(0` r slopes of a rung differ, `1` the station sum of a rung moves, `2` equal answers with different slopes`, slot)`.
pub type Refusal<'py> = (u8, u32, Bound<'py, PyAny>);

impl Host {
    /// `Ok(Ok((found, floats)))`, `Ok(Err(refusal))` or a decline (`Err(why)` inside the outer `Ok` of the session).
    pub fn fact_slopes<'py>(&self, py: Python<'py>, args: &FactArgs<'_, 'py>) -> PyResult<Result<Result<Bound<'py, PyTuple>, Refusal<'py>>, String>> {
        let classes = self.classes()?;
        match slopes(py, classes, args) {
            Ok(found) => Ok(Ok(found)),
            Err(Fail::Unsupported(why)) => Ok(Err(why)),
            Err(Fail::Py(error)) => Err(error),
        }
    }
}

fn ints(object: &Bound<'_, PyAny>, what: &str) -> Read<Vec<u32>> {
    sequence(object, what)?.iter().map(|item| small_int(item, what)).collect()
}

/// `_float(value)`: zero for no terms, else the midpoint of the enclosure as a correctly rounded `int / int`.
fn binary64(value: &SqrtSum) -> Read<f64> {
    if value.is_zero() {
        return Ok(0.0);
    }
    let (low, high, denominator) = value.enclosure_parts(ENCLOSURE_BITS);
    ratio_to_f64(&(low + high), &(denominator << 1usize)).or_else(|_| unsupported("a slope without a binary64 (OverflowError in the reference)"))
}

/// `a == b` of two `SqrtSumV1`: the same terms by value (an `int` coefficient equals the same `Fraction`).
fn same(a: &SqrtSum, b: &SqrtSum) -> bool {
    let (left, right) = (a.terms(), b.terms());
    left.len() == right.len() && left.iter().zip(right).all(|(x, y)| x.radicand == y.radicand && x.coef.value() == y.coef.value())
}

struct Values {
    zero: SqrtSum,
    stations: Vec<SqrtSum>,
    transverses: Vec<SqrtSum>,
}

impl Values {
    fn station(&self, station: Station) -> &SqrtSum {
        match station {
            Station::Zero => &self.zero,
            Station::At(index) => &self.stations[index],
        }
    }

    /// `(s, r)` of a pair.
    fn pair(&self, pair: Pair) -> (&SqrtSum, &SqrtSum) {
        match pair {
            Pair::ZeroPair => (&self.zero, &self.zero),
            Pair::Computed(station, transverse) => (self.station(station), &self.transverses[transverse]),
        }
    }

    fn same_pair(&self, a: Pair, b: Pair) -> bool {
        let ((sa, ra), (sb, rb)) = (self.pair(a), self.pair(b));
        same(sa, sb) && same(ra, rb)
    }
}

fn slopes<'py>(py: Python<'py>, classes: &Classes, args: &FactArgs<'_, 'py>) -> Read<Result<Bound<'py, PyTuple>, Refusal<'py>>> {
    let pool = &classes.pool;
    let regions = ints(args.regions, "regions")?;
    let fans = sequence(args.fans, "fans")?.iter().map(|item| carried(item.extract::<bool>(), "a fan flag")).collect::<Read<Vec<bool>>>()?;
    let (run_ids, run_objects, line_objects, root_numbers) =
        (ints(args.run_ids, "run ids")?, ints(args.run_objects, "runs")?, ints(args.line_objects, "lines")?, ints(args.root_numbers, "roots")?);
    let cycles = sequence(args.cycles, "cycles")?;
    let faces = regions.len();
    if [fans.len(), run_ids.len(), run_objects.len(), line_objects.len(), root_numbers.len(), cycles.len()].iter().any(|size| *size != faces) {
        return unsupported("the frame faces and their cycles are not parallel");
    }
    let mut runs: Vec<(Rat, Rat, SqrtSum)> = Vec::new();
    for run in sequence(args.runs, "runs")? {
        let items = sequence(&run, "a run")?;
        if items.len() != 3 {
            return unsupported("a run is not (covector x, covector y, inverse length)");
        }
        runs.push((rat_of(pool, &items[0], "a covector")?, rat_of(pool, &items[1], "a covector")?, carried(sqrt_sum_from_py(pool, &items[2]), "an inverse length")?));
    }
    let mut lines: Vec<(Rat, Rat)> = Vec::new();
    for line in sequence(args.lines, "lines")? {
        let items = sequence(&line, "a line")?;
        if items.len() != 2 {
            return unsupported("a line is not (a, b)");
        }
        lines.push((rat_of(pool, &items[0], "a line coefficient")?, rat_of(pool, &items[1], "a line coefficient")?));
    }
    let roots = sequence(args.roots, "roots")?.iter().map(|item| carried(sqrt_sum_from_py(pool, item), "a root")).collect::<Read<Vec<SqrtSum>>>()?;
    if run_objects.iter().any(|index| *index as usize >= runs.len())
        || line_objects.iter().any(|index| *index as usize >= lines.len())
        || root_numbers.iter().any(|index| *index as usize >= roots.len())
    {
        return unsupported("a face names a run, line or root that is not there");
    }
    let key_slope = exact_dict(args.key_slope, "key_slope")?;
    let mut keys = Keys::new();
    let mut slot_of: HashMap<(u32, Key), usize, FxBuild> = HashMap::default();
    let mut slots: Vec<(u32, Key)> = Vec::new();
    let mut given: Vec<Vec<((u32, bool, u32), Pair)>> = Vec::new();
    let mut slopes: HashMap<Key, Option<(SqrtSum, SqrtSum)>, FxBuild> = HashMap::default();
    let mut station_of: HashMap<(u32, Key), usize, FxBuild> = HashMap::default();
    let mut transverse_of: HashMap<(u32, Key), usize, FxBuild> = HashMap::default();
    let mut values = Values { zero: SqrtSum::zero(), stations: Vec::new(), transverses: Vec::new() };
    let mut memo = ProductMemo::default();
    for face in 0..faces {
        let (region, fan, line) = (regions[face], fans[face], line_objects[face]);
        let formula = (run_ids[face], fan, line);
        for item in sequence(&cycles[face], "a cycle")? {
            let Ok(pair) = item.cast_exact::<PyTuple>() else {
                return unsupported("a cycle item is not a (key, point) tuple");
            };
            if pair.len() != 2 {
                return unsupported("a cycle item is not a (key, point) pair");
            }
            let object = pair.get_item(0)?;
            let key = keys.key(py, &object)?;
            let slot = (region, key);
            let index = *slot_of.entry(slot).or_insert_with(|| {
                slots.push(slot);
                given.push(Vec::new());
                slots.len() - 1
            });
            if given[index].iter().any(|(seen, _)| *seen == formula) {
                continue;
            }
            if !slopes.contains_key(&key) {
                let found = match key_slope.get_item(&object)? {
                    Some(slope) if !slope.is_none() => Some(pair_of(pool, &slope, "a point slope")?),
                    _ => None,
                };
                slopes.insert(key, found);
            }
            let Some((x1, y1)) = &slopes[&key] else {
                given[index].push((formula, Pair::ZeroPair));
                continue;
            };
            let station = if fan {
                Station::Zero
            } else {
                let at = match station_of.get(&(run_ids[face], key)) {
                    Some(at) => *at,
                    None => {
                        let (cx, cy, inverse) = &runs[run_objects[face] as usize];
                        values.stations.push(x1.scaled(cx).add(&y1.scaled(cy)).mul(inverse, &mut memo));
                        station_of.insert((run_ids[face], key), values.stations.len() - 1);
                        values.stations.len() - 1
                    }
                };
                Station::At(at)
            };
            let transverse = match transverse_of.get(&(line, key)) {
                Some(at) => *at,
                None => {
                    let (a, b) = &lines[line as usize];
                    values.transverses.push(x1.scaled(a).add(&y1.scaled(b)).mul(&roots[root_numbers[face] as usize], &mut memo));
                    transverse_of.insert((line, key), values.transverses.len() - 1);
                    values.transverses.len() - 1
                }
            };
            given[index].push((formula, Pair::Computed(station, transverse)));
        }
    }
    let rungs = rung_slots(py, args.rungs, &mut keys)?;
    let mut chosen: Vec<(Pair, bool)> = Vec::with_capacity(slots.len());
    for (index, slot) in slots.iter().enumerate() {
        let answers = &given[index];
        let first = answers[0].1;
        if rungs.contains_key(slot) {
            let r = values.pair(first).1;
            if answers.iter().any(|(_, item)| !same(values.pair(*item).1, r)) {
                return Ok(Err((0, slot.0, keys.objects[slot.1 as usize].clone())));
            }
            if answers.len() == 2 && !values.pair(first).0.add(values.pair(answers[1].1).0).is_zero() {
                return Ok(Err((1, slot.0, keys.objects[slot.1 as usize].clone())));
            }
            chosen.push((first, true));
            continue;
        }
        if answers[1..].iter().any(|(_, item)| !values.same_pair(*item, first)) {
            return Ok(Err((2, slot.0, keys.objects[slot.1 as usize].clone())));
        }
        chosen.push((first, false));
    }
    emit(py, classes, args, &keys, &slots, &chosen, &values).map(Ok)
}

/// The rungs as `(region, key)` slots; an item that is not an `(int, str)` pair is a decline (the reference would compare it by value).
fn rung_slots<'py>(py: Python<'py>, rungs: &Bound<'py, PyAny>, keys: &mut Keys<'_, 'py>) -> Read<HashMap<(u32, Key), (), FxBuild>> {
    let mut found: HashMap<(u32, Key), (), FxBuild> = HashMap::default();
    let iterator = carried(rungs.try_iter(), "the rungs")?;
    for item in iterator {
        let item = item?;
        let Ok(pair) = item.cast_exact::<PyTuple>() else {
            return unsupported("a rung is not a tuple");
        };
        if pair.len() != 2 {
            return unsupported("a rung is not a (region, key) pair");
        }
        let region = small_int(&pair.get_item(0)?, "a rung region")?;
        let key = keys.key(py, &pair.get_item(1)?)?;
        found.insert((region, key), ());
    }
    Ok(found)
}

/// `(found, floats)` as the reference builds them: the slots in their order, shared station and transverse objects, fresh pair tuples.
fn emit<'py>(
    py: Python<'py>,
    classes: &Classes,
    args: &FactArgs<'_, 'py>,
    keys: &Keys<'_, 'py>,
    slots: &[(u32, Key)],
    chosen: &[(Pair, bool)],
    values: &Values,
) -> Read<Bound<'py, PyTuple>> {
    let pool = &classes.pool;
    let mut station_objects: Vec<Option<(Bound<'py, PyAny>, f64)>> = vec![None; values.stations.len()];
    let mut transverse_objects: Vec<Option<(Bound<'py, PyAny>, f64)>> = vec![None; values.transverses.len()];
    let mut station = |station: Station| -> Read<(Bound<'py, PyAny>, f64)> {
        match station {
            Station::Zero => Ok((args.zero.clone(), 0.0)),
            Station::At(index) => {
                if station_objects[index].is_none() {
                    station_objects[index] = Some((fresh_sqrt_sum_to_py(py, pool, &values.stations[index])?, binary64(&values.stations[index])?));
                }
                Ok(station_objects[index].clone().expect("set above"))
            }
        }
    };
    let mut transverse = |index: usize| -> Read<(Bound<'py, PyAny>, f64)> {
        if transverse_objects[index].is_none() {
            transverse_objects[index] = Some((fresh_sqrt_sum_to_py(py, pool, &values.transverses[index])?, binary64(&values.transverses[index])?));
        }
        Ok(transverse_objects[index].clone().expect("set above"))
    };
    let found = PyDict::new(py);
    let floats = PyDict::new(py);
    let mut names: HashMap<u32, Bound<'py, PyString>, FxBuild> = HashMap::default();
    for ((region, key), (pair, rung)) in slots.iter().zip(chosen) {
        let key_object = &keys.objects[*key as usize];
        let (object, s, r) = match (*pair, *rung) {
            (Pair::ZeroPair, false) => (args.zero_pair.clone(), 0.0, 0.0),
            (Pair::ZeroPair, true) => (PyTuple::new(py, [args.zero.clone(), args.zero.clone()])?.into_any(), 0.0, 0.0),
            (Pair::Computed(at, line), false) => {
                let ((s_object, s), (r_object, r)) = (station(at)?, transverse(line)?);
                (PyTuple::new(py, [s_object, r_object])?.into_any(), s, r)
            }
            (Pair::Computed(_, line), true) => {
                let (r_object, r) = transverse(line)?;
                (PyTuple::new(py, [args.zero.clone(), r_object])?.into_any(), 0.0, r)
            }
        };
        let region_object = region.into_pyobject(py).unwrap_or_else(|never| match never {}).into_any();
        found.set_item(PyTuple::new(py, [region_object, key_object.clone()])?, object)?;
        let name = match names.get(region) {
            Some(name) => name.clone(),
            None => {
                let name = PyString::new(py, &format!("region:{region}"));
                names.insert(*region, name.clone());
                name
            }
        };
        floats.set_item(PyTuple::new(py, [name.into_any(), key_object.clone()])?, (s, r))?;
    }
    Ok(PyTuple::new(py, [found.into_any(), floats.into_any()])?)
}
