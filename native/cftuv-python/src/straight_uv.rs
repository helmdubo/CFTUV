//! `uv_straighten.map_straight_uv` whole (STRAIGHT_UV_NATIVE_V1): the reader and the rebuild at the Python edge of the pyo3-free core
//! `cftuv_tick::straight_uv` (STRAIGHT_UV_ROWS_V1). The core reads its tables through `StraightTables`; here they answer from the reference's dicts
//! (the call of `map_straight_uv`) or from the tables the silhouette pass of the same call already read (SHAPED_TAIL_NATIVE_V1), and keep the objects
//! the answer hands back. The exact values of the answer are the reference's: a held or unlocated slot keeps its fact's OBJECT, a solved one is a fresh
//! `SqrtSumV1.rational(Fraction(u) * scale)` (zeros too), the `r` of a slot is the final fact's object, the zero of a form is the module's `ZERO`.
//!
//! An input the port does not carry (a class, a missing key, a value the reference would raise on, a float it would not convert) is a decline
//! (`Err(why)`): nothing is applied, the shim names the refusal of the port and the reference answers.

use std::collections::HashMap;

use pyo3::prelude::*;
use pyo3::types::{PyDict, PyInt, PyTuple};

use cftuv_canon::fxhash::FxBuild;
use cftuv_core::sqrt_sum::SqrtSum;
use cftuv_silhouette::silhouette::Key;
use cftuv_tick::straight_uv::{self as core, Exact, Form, Frame, Knobs, Resident, RunRow, Scale, Slot, Straight, StraightTables, UvCounters};

use crate::materialize_hot::{carried, exact_dict, position_of, sequence, small_int, unsupported, Classes, Fail, Host, Keys, Read};
use crate::pyobj::{fresh_sqrt_sum_to_py, ibig_from_int, rat_from_number, sqrt_sum_from_py, Pool};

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

/// Where the facts, the final facts and the chart points come from: the reference's dicts, or the silhouette pass's tables with the fact objects it
/// read (`final_facts` is `facts` without the keys the pass dissolved, the same objects).
pub(crate) enum FactSource<'r, 'py> {
    Python { fact_table: &'r Bound<'py, PyDict>, final_table: &'r Bound<'py, PyDict>, point_table: &'r Bound<'py, PyDict> },
    Resident { resident: Resident<'r>, objects: &'r HashMap<Slot, Bound<'py, PyTuple>, FxBuild> },
}

/// The core's tables at the Python edge: the facts as [`FactSource`], the lattice positions and the runs from the reference's objects; the objects
/// the answer hands back are kept as they are read.
pub(crate) struct PyTables<'r, 'py> {
    py: Python<'py>,
    pool: &'r Pool,
    classes: &'r Classes,
    keys: &'r Keys<'py>,
    source: FactSource<'r, 'py>,
    positions: &'r Bound<'py, PyDict>,
    /// The runs, one per identity, in the order the frame faces first name them.
    runs: &'r [Bound<'py, PyAny>],
    fact_objects: HashMap<Slot, Bound<'py, PyTuple>, FxBuild>,
    final_objects: HashMap<Slot, Bound<'py, PyAny>, FxBuild>,
}

impl<'r, 'py> PyTables<'r, 'py> {
    pub(crate) fn new(
        py: Python<'py>,
        classes: &'r Classes,
        keys: &'r Keys<'py>,
        source: FactSource<'r, 'py>,
        positions: &'r Bound<'py, PyDict>,
        runs: &'r [Bound<'py, PyAny>],
    ) -> PyTables<'r, 'py> {
        PyTables { py, pool: &classes.pool, classes, keys, source, positions, runs, fact_objects: HashMap::default(), final_objects: HashMap::default() }
    }

    fn slot_object(&self, slot: Slot) -> PyResult<Bound<'py, PyTuple>> {
        slot_tuple(self.py, self.keys, slot)
    }

    /// The object of `facts[slot]` (read before: a held slot's fact).
    fn fact_object(&self, slot: Slot) -> Read<Bound<'py, PyTuple>> {
        let found = match &self.source {
            FactSource::Python { .. } => self.fact_objects.get(&slot),
            FactSource::Resident { objects, .. } => objects.get(&slot),
        };
        match found {
            Some(object) => Ok(object.clone()),
            None => unsupported("a held slot without its fact object"),
        }
    }

    /// The object of `final_facts[slot][1]` (read before).
    fn r_object(&self, slot: Slot) -> Read<Bound<'py, PyAny>> {
        match &self.source {
            FactSource::Python { .. } => match self.final_objects.get(&slot) {
                Some(object) => Ok(object.clone()),
                None => unsupported("an emitted slot without its final fact object"),
            },
            FactSource::Resident { objects, .. } => match objects.get(&slot) {
                Some(object) => Ok(object.get_item(1)?),
                None => unsupported("an emitted slot without its final fact object"),
            },
        }
    }
}

fn slot_tuple<'py>(py: Python<'py>, keys: &Keys<'py>, slot: Slot) -> PyResult<Bound<'py, PyTuple>> {
    PyTuple::new(py, [slot.0.into_pyobject(py)?.into_any(), keys.objects[slot.1 as usize].clone()])
}

impl StraightTables for PyTables<'_, '_> {
    type Error = Fail;

    fn fact(&mut self, slot: Slot) -> Read<Option<Exact>> {
        let fact_table = match &mut self.source {
            FactSource::Python { fact_table, .. } => *fact_table,
            FactSource::Resident { resident, objects } => {
                if !objects.contains_key(&slot) {
                    return Ok(None);
                }
                return Ok(resident.fact(slot)?);
            }
        };
        let Some(found) = fact_table.get_item(self.slot_object(slot)?)? else {
            return Ok(None);
        };
        let Ok(object) = found.cast_exact::<PyTuple>().map(|item| item.clone()) else {
            return unsupported("a fact is not a tuple");
        };
        if object.len() != 2 {
            return unsupported("a fact is not an (s, r) pair");
        }
        let s = carried(sqrt_sum_from_py(self.pool, &object.get_item(0)?), "a fact's s")?;
        let r = carried(sqrt_sum_from_py(self.pool, &object.get_item(1)?), "a fact's r")?;
        self.fact_objects.insert(slot, object);
        Ok(Some((s, r)))
    }

    fn point(&mut self, key: Key) -> Read<Option<Exact>> {
        let point_table = match &mut self.source {
            FactSource::Python { point_table, .. } => *point_table,
            FactSource::Resident { resident, .. } => return Ok(resident.point(key)?),
        };
        let Some(point) = point_table.get_item(self.keys.objects[key as usize].clone())? else {
            return Ok(None);
        };
        let Ok(pair) = point.cast_exact::<PyTuple>() else {
            return unsupported("a chart point is not a tuple");
        };
        if pair.len() != 2 {
            return unsupported("a chart point is not a pair");
        }
        Ok(Some((carried(sqrt_sum_from_py(self.pool, &pair.get_item(0)?), "a chart x")?, carried(sqrt_sum_from_py(self.pool, &pair.get_item(1)?), "a chart y")?)))
    }

    fn final_r(&mut self, slot: Slot) -> Read<Option<SqrtSum>> {
        let final_table = match &mut self.source {
            FactSource::Python { final_table, .. } => *final_table,
            FactSource::Resident { resident, objects } => {
                if !objects.contains_key(&slot) {
                    return Ok(None);
                }
                return Ok(resident.final_r(slot)?);
            }
        };
        let Some(found) = final_table.get_item(self.slot_object(slot)?)? else {
            return Ok(None);
        };
        let Ok(pair) = found.cast_exact::<PyTuple>() else {
            return unsupported("a final fact is not a tuple");
        };
        if pair.len() != 2 {
            return unsupported("a final fact is not an (s, r) pair");
        }
        let r = pair.get_item(1)?;
        let value = carried(sqrt_sum_from_py(self.pool, &r), "a final r")?;
        self.final_objects.insert(slot, r);
        Ok(Some(value))
    }

    fn position(&mut self, key: Key) -> Read<Option<[f64; 3]>> {
        match self.positions.get_item(self.keys.objects[key as usize].clone())? {
            Some(position) => Ok(Some(position_of(self.classes, &position)?)),
            None => Ok(None),
        }
    }

    fn run(&mut self, run: u32) -> Read<RunRow> {
        let Some(object) = self.runs.get(run as usize) else {
            return unsupported(format!("a frame face names the run {run} of {}", self.runs.len()));
        };
        let pool = self.pool;
        let exact = |name: &str| -> Read<SqrtSum> { carried(sqrt_sum_from_py(pool, &carried(object.getattr(name), name)?), name) };
        let pair = |name: &str| -> Read<[cftuv_core::rat::Rat; 2]> {
            let items = sequence(&carried(object.getattr(name), name)?, name)?;
            if items.len() < 2 {
                return unsupported(format!("a run's {name} has fewer than two numbers"));
            }
            Ok([carried(rat_from_number(pool, &items[0]), name)?, carried(rat_from_number(pool, &items[1]), name)?])
        };
        Ok(RunRow { inverse_length: exact("inverse_length")?, s_origin: exact("s_origin")?, origin: pair("origin")?, covector: pair("covector")? })
    }
}

pub(crate) fn rings_of<'py>(py: Python<'py>, face: &Bound<'py, PyAny>, keys: &mut Keys<'py>, what: &str) -> Read<Vec<Vec<Key>>> {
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

/// `scale` (an exact positive `int`) as the core reads it.
pub(crate) fn scale_of(scale: &Bound<'_, PyAny>) -> Read<Scale> {
    if !scale.is_exact_instance_of::<PyInt>() {
        return unsupported("the scale is not an int");
    }
    let scale = carried(ibig_from_int(scale), "the scale")?;
    Ok(core::scale_of(&scale)?)
}

/// The frame faces as the port reads them: regions, fan flags, the number of each face's run (by identity) and the runs, one per identity.
pub(crate) struct FrameRows<'py> {
    pub(crate) regions: Vec<u32>,
    pub(crate) fans: Vec<bool>,
    pub(crate) run_numbers: Vec<u32>,
    pub(crate) runs: Vec<Bound<'py, PyAny>>,
}

impl FrameRows<'_> {
    pub(crate) fn frame(&self) -> Frame<'_> {
        Frame { regions: &self.regions, fans: &self.fans, runs: &self.run_numbers }
    }
}

pub(crate) fn frame_rows<'py>(regions: &Bound<'py, PyAny>, fans: &Bound<'py, PyAny>, runs: &Bound<'py, PyAny>) -> Read<FrameRows<'py>> {
    let regions = sequence(regions, "regions")?.iter().map(|item| small_int(item, "a region")).collect::<Read<Vec<u32>>>()?;
    let fans = sequence(fans, "fans")?.iter().map(|item| carried(item.extract::<bool>(), "a fan flag")).collect::<Read<Vec<bool>>>()?;
    let mut number_of: HashMap<usize, u32, FxBuild> = HashMap::default();
    let mut unique = Vec::new();
    let mut run_numbers = Vec::new();
    for run in sequence(runs, "runs")? {
        let number = *number_of.entry(run.as_ptr() as usize).or_insert_with(|| {
            unique.push(run.clone());
            (unique.len() - 1) as u32
        });
        run_numbers.push(number);
    }
    Ok(FrameRows { regions, fans, run_numbers, runs: unique })
}

/// `(values, forms)` of `map_straight_uv` as the reference builds them: a held slot's value is its fact's object, a moving one a fresh object shared
/// by the value and its form.
pub(crate) fn straight_dicts<'py>(tables: &PyTables<'_, 'py>, found: &Straight, zero: &Bound<'py, PyAny>) -> Read<(Bound<'py, PyDict>, Bound<'py, PyDict>)> {
    let py = tables.py;
    let values_dict = PyDict::new(py);
    let forms_dict = PyDict::new(py);
    for slot in &found.order {
        let item = &found.values[slot];
        let r = tables.r_object(*slot)?;
        let (value, form) = match &item.form {
            Form::Held => {
                let value = tables.fact_object(*slot)?.get_item(0)?;
                let form = PyTuple::new(py, [value.clone(), zero.clone(), zero.clone(), zero.clone()])?;
                (value, form)
            }
            Form::Moving { slope } => {
                let value = fresh_sqrt_sum_to_py(py, tables.pool, &item.exact.0)?;
                let slope_x = fresh_sqrt_sum_to_py(py, tables.pool, &SqrtSum::rational(&slope.0))?;
                let slope_y = fresh_sqrt_sum_to_py(py, tables.pool, &SqrtSum::rational(&slope.1))?;
                let form = PyTuple::new(py, [value.clone(), slope_x, slope_y, zero.clone()])?;
                (value, form)
            }
        };
        let key = tables.slot_object(*slot)?;
        values_dict.set_item(&key, PyTuple::new(py, [value, r])?)?;
        forms_dict.set_item(&key, PyTuple::new(py, [form.into_any()])?)?;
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
pub(crate) fn straight_counters<'py>(py: Python<'py>, found: &UvCounters, names: &[Bound<'py, PyAny>]) -> Read<Bound<'py, PyTuple>> {
    let mut counters: Vec<Bound<'py, PyAny>> = Vec::new();
    for (name, value) in &found.unfold {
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
    let scale = scale_of(args.scale)?;
    let frame = frame_rows(args.regions, args.fans, args.runs)?;
    let canonical_faces = sequence(args.canonical, "canonical")?;
    let ring_faces = sequence(args.rings, "rings")?;
    let faces = frame.regions.len();
    if frame.fans.len() != faces || frame.run_numbers.len() != faces || canonical_faces.len() != faces || ring_faces.len() != faces {
        return unsupported("the frame faces, canonical triangles and rings are not parallel");
    }
    let (fact_table, final_table, point_table, position_table) =
        (exact_dict(args.facts, "facts")?, exact_dict(args.final_facts, "final facts")?, exact_dict(args.points, "points")?, exact_dict(args.positions, "positions")?);
    let mut keys = Keys::new();
    let mut canonical = Vec::with_capacity(faces);
    let mut emitted = Vec::with_capacity(faces);
    for (triangles, rings) in canonical_faces.iter().zip(&ring_faces) {
        canonical.push(rings_of(py, triangles, &mut keys, "canonical triangles")?);
        emitted.push(rings_of(py, rings, &mut keys, "emitted rings")?);
    }
    let knobs = Knobs { hold_source: args.hold_source, iterations: args.iterations, guard_rounds: args.guard_rounds, compensated: args.compensated };
    let names = counter_names(args.names)?;
    let source = FactSource::Python { fact_table, final_table, point_table };
    let mut tables = PyTables::new(py, classes, &keys, source, position_table, &frame.runs);
    let found = core::straight(&mut tables, &knobs, &frame.frame(), &canonical, &emitted, &scale)?;
    let (values, forms) = straight_dicts(&tables, &found, args.zero)?;
    let counters = straight_counters(py, &found.counters(), &names)?;
    Ok(PyTuple::new(py, [values.into_any(), forms.into_any(), counters.into_any()])?)
}
