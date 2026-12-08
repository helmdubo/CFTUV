//! `parametric._fact_slopes_of(...)` with `_fact_floats` of its answer (FACT_SLOPES_NATIVE_V1): the reader and the rebuild at the Python edge of the
//! pyo3-free core `cftuv_tick::fact_slopes` (FACT_SLOPES_ROWS_V1). The roots of the lines (`transverse_root`, the only effect) are the reference's,
//! computed in Python before the call (`_fact_roots`), so the port is a pure function.
//!
//! The answer is the reference's object for object: a station is computed once per `(run_id, key)` and a transverse once per `(line identity, key)`, and
//! every slot that reads it holds the SAME object; a fan's station and a rung's `s` are the module's `_ZERO`, a vertex without a slope holds `_ZERO_PAIR`; a
//! slot's pair is a fresh tuple. The identity of a line decides which formulas are one (`id(line)`, numbered by the shim), the equality of a run id which
//! stations are one: a copy of a line is another formula, as in the reference. A refusal (`ParametricRefusal(PARAM_IDENTITY_AT_POINT, ...)`) is returned as
//! `(kind, region, key)` of the first slot the reference refuses, and the shim raises it with the reference's text. An input the port does not carry is a
//! decline (`Err(why)`): nothing is applied, and the reference answers.

use std::collections::{HashMap, HashSet};

use pyo3::prelude::*;
use pyo3::types::{PyDict, PyString, PyTuple};

use cftuv_canon::fxhash::FxBuild;
use cftuv_core::sqrt_sum::SqrtSum;
use cftuv_silhouette::silhouette::Key;
use cftuv_tick::fact_slopes::{fact_slopes, FactFace, FactRows, FactSlopes, Pair, Station};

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

/// The rows of the core: the faces, runs, lines and roots as the shim numbered them; the cycle keys interned by first sight, each new key's
/// `key_slope.get(key)` read once (the reference reads it at the first sight of the key too); the rungs as `(region, key)` slots (an item that is not
/// an `(int, str)` pair is a decline: the reference would compare it by value).
fn read<'py>(py: Python<'py>, classes: &Classes, args: &FactArgs<'_, 'py>, keys: &mut Keys<'py>) -> Read<FactRows> {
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
    let mut rows = FactRows::default();
    for run in sequence(args.runs, "runs")? {
        let items = sequence(&run, "a run")?;
        if items.len() != 3 {
            return unsupported("a run is not (covector x, covector y, inverse length)");
        }
        rows.runs.push((rat_of(pool, &items[0], "a covector")?, rat_of(pool, &items[1], "a covector")?, carried(sqrt_sum_from_py(pool, &items[2]), "an inverse length")?));
    }
    for line in sequence(args.lines, "lines")? {
        let items = sequence(&line, "a line")?;
        if items.len() != 2 {
            return unsupported("a line is not (a, b)");
        }
        rows.lines.push((rat_of(pool, &items[0], "a line coefficient")?, rat_of(pool, &items[1], "a line coefficient")?));
    }
    rows.roots = sequence(args.roots, "roots")?.iter().map(|item| carried(sqrt_sum_from_py(pool, item), "a root")).collect::<Read<Vec<SqrtSum>>>()?;
    let key_slope = exact_dict(args.key_slope, "key_slope")?;
    for face in 0..faces {
        rows.faces.push(FactFace {
            region: regions[face],
            fan: fans[face],
            run_id: run_ids[face],
            run: run_objects[face],
            line: line_objects[face],
            root: root_numbers[face],
        });
        let mut cycle = Vec::new();
        for item in sequence(&cycles[face], "a cycle")? {
            let Ok(pair) = item.cast_exact::<PyTuple>() else {
                return unsupported("a cycle item is not a (key, point) tuple");
            };
            if pair.len() != 2 {
                return unsupported("a cycle item is not a (key, point) pair");
            }
            let object = pair.get_item(0)?;
            let key = keys.key(py, &object)?;
            if key as usize == rows.key_slope.len() {
                rows.key_slope.push(match key_slope.get_item(&object)? {
                    Some(slope) if !slope.is_none() => Some(pair_of(pool, &slope, "a point slope")?),
                    _ => None,
                });
            }
            cycle.push(key);
        }
        rows.cycles.push(cycle);
    }
    // the rungs come after the cycles: a rung key the cycles do not name is a new key without a slope entry (the core never reads one)
    let mut rungs: HashSet<(u32, Key), FxBuild> = HashSet::default();
    for item in carried(args.rungs.try_iter(), "the rungs")? {
        let item = item?;
        let Ok(pair) = item.cast_exact::<PyTuple>() else {
            return unsupported("a rung is not a tuple");
        };
        if pair.len() != 2 {
            return unsupported("a rung is not a (region, key) pair");
        }
        let region = small_int(&pair.get_item(0)?, "a rung region")?;
        rungs.insert((region, keys.key(py, &pair.get_item(1)?)?));
    }
    rows.rungs = rungs;
    Ok(rows)
}

fn slopes<'py>(py: Python<'py>, classes: &Classes, args: &FactArgs<'_, 'py>) -> Read<Result<Bound<'py, PyTuple>, Refusal<'py>>> {
    let mut keys = Keys::new();
    let rows = read(py, classes, args, &mut keys)?;
    match fact_slopes(&rows)? {
        Err(refusal) => Ok(Err((refusal.kind, refusal.slot.0, keys.objects[refusal.slot.1 as usize].clone()))),
        Ok(found) => emit(py, classes, args, &keys, &found).map(Ok),
    }
}

/// `(found, floats)` as the reference builds them: the slots in their order, shared station and transverse objects, fresh pair tuples.
fn emit<'py>(py: Python<'py>, classes: &Classes, args: &FactArgs<'_, 'py>, keys: &Keys<'py>, found: &FactSlopes) -> Read<Bound<'py, PyTuple>> {
    let pool = &classes.pool;
    let floats = found.floats()?;
    let mut station_objects: Vec<Option<Bound<'py, PyAny>>> = vec![None; found.stations.len()];
    let mut transverse_objects: Vec<Option<Bound<'py, PyAny>>> = vec![None; found.transverses.len()];
    let shared = |objects: &mut Vec<Option<Bound<'py, PyAny>>>, values: &[SqrtSum], index: usize| -> Read<Bound<'py, PyAny>> {
        if objects[index].is_none() {
            objects[index] = Some(fresh_sqrt_sum_to_py(py, pool, &values[index])?);
        }
        Ok(objects[index].clone().expect("set above"))
    };
    let answer = PyDict::new(py);
    let float_answer = PyDict::new(py);
    let mut names: HashMap<u32, Bound<'py, PyString>, FxBuild> = HashMap::default();
    for (slope, (s, r)) in found.slopes.iter().zip(floats) {
        let (region, key) = slope.slot;
        let key_object = &keys.objects[key as usize];
        let object = match (slope.pair, slope.rung) {
            (Pair::ZeroPair, false) => args.zero_pair.clone(),
            (Pair::ZeroPair, true) => PyTuple::new(py, [args.zero.clone(), args.zero.clone()])?.into_any(),
            (Pair::Computed(station, line), rung) => {
                let s_object = match (station, rung) {
                    (Station::At(index), false) => shared(&mut station_objects, &found.stations, index)?,
                    _ => args.zero.clone(),
                };
                let r_object = shared(&mut transverse_objects, &found.transverses, line)?;
                PyTuple::new(py, [s_object, r_object])?.into_any()
            }
        };
        let region_object = region.into_pyobject(py).unwrap_or_else(|never| match never {}).into_any();
        answer.set_item(PyTuple::new(py, [region_object, key_object.clone()])?, object)?;
        let name = match names.get(&region) {
            Some(name) => name.clone(),
            None => {
                let name = PyString::new(py, &format!("region:{region}"));
                names.insert(region, name.clone());
                name
            }
        };
        float_answer.set_item(PyTuple::new(py, [name.into_any(), key_object.clone()])?, (s, r))?;
    }
    Ok(PyTuple::new(py, [answer.into_any(), float_answer.into_any()])?)
}
