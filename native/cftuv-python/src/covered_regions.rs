//! `domain._covered_regions` behind the persistent session (COVERED_REGIONS_NATIVE_V1): the merged faces of every region of a domain, read from
//! the coverage the conveyor answered, merged by `cftuv_mesh::coalesce` on the cost mirror, the `CoveredFaceV1` records built here.
//!
//! The port answers only a call on which the reference answers. It DECLINES by name, with nothing applied, a region of the coverage without a
//! prepared region, a prepared region without coverage, partition or contours (the reference would count the contours again on a budget of their
//! own), a face the match loses, an area that does not close, an owner without a line and an input it does not read (a value that is not of the exact
//! class the reference builds): the reference then runs on the same state and names its refusal or raises its exception itself, with its own effects.
//! An exception of the exact layer in a merge (an exhausted budget) is the ORACLE's outcome (COVERED_REGIONS_ORACLE_OUTCOMES_V1): the reference raises it
//! out of the merge at once (the refusals it collects come after), so the effects up to it are applied and the shim raises it (`OpResult.raise_for`);
//! only when a region merged before it is in doubt (the reference could raise there first) is it declined.
//!
//! What the result reuses: every object of the reference's answer that is an input object there (the region ids, the items of the owners, the point
//! tuples and pairs, the areas of the plain faces, the lines, the chain ids). New, as in the reference: the owner tuples, the records, the contours,
//! areas (a `SqrtSumV1` object per merged face, a zero too), merged owners and parts of the merged faces, the source key sets (`frozenset(...) |
//! frozenset(...)`, by the same two Python operations) and the items. The coefficient `Fraction`s inside the new areas are fresh where the reference's
//! sums may share some; no reader observes it (the pickle of a batch is byte-identical).
//!
//! The answer is the one of `w1_exact_mesh` with `(items, (separators, groups, unresolved), (faces_in, matched, empty), laps)` as the result.

use std::collections::HashMap;
use std::panic::{catch_unwind, AssertUnwindSafe};

use pyo3::exceptions::{PyRuntimeError, PyValueError};
use pyo3::prelude::*;
use pyo3::types::{PyDict, PyFrozenSet, PyList, PyString, PyTuple};

use cftuv_clip::point::{point_key, Point, PointKey};
use cftuv_core::codec::Reader;
use cftuv_core::exact::{ExactCtx, ExactError};
use cftuv_core::num::IBig;
use cftuv_core::rat::Rat;
use cftuv_core::session::{CostRun, Session};
use cftuv_core::sqrt_sum::{SignCounts, SqrtSum};
use cftuv_mesh::coalesce::{integer_line_class, merge_same_chain_faces, CoalesceFace, MergePlan};
use cftuv_mesh::error::MeshError;

use crate::materialize_w1::{Answer, Host};
use crate::memlog::{apply_log, Tables};
use crate::coverage::exact_status;
use crate::pyobj::{alloc, fresh_sqrt_sum_to_py, ibig_from_int, int_from_ibig, is_exactly, set_slot, sqrt_sum_from_py, Pool};
use crate::refusal::{is_native_only, Forced};

const STATUS_DIVERGED: u8 = 6;
const STATUS_UNSUPPORTED: u8 = 12;

/// Why the port declines (never an answer): the text of the refusal.
struct Decline(String);

impl From<PyErr> for Decline {
    fn from(error: PyErr) -> Decline {
        Decline(format!("reading the inputs raised: {error}"))
    }
}

type Read<T> = Result<T, Decline>;

fn decline<T>(text: impl Into<String>) -> Read<T> {
    Err(Decline(text.into()))
}

/// The merge key of `_merge_key`: region, line class, chain, spec, instance (by value: the strings and the rationals).
type MergeKey = (String, (Rat, Rat, Rat), String, String, Option<String>);

/// One face of the match (`match_region_faces`) with a contour of three points or more.
struct FaceRead<'py> {
    named: Bound<'py, PyAny>,
    owner_items: Bound<'py, PyTuple>,
    owner: Vec<IBig>,
    points: Bound<'py, PyTuple>,
    area: SqrtSum,
    chain: Bound<'py, PyAny>,
    group: Option<u32>,
    keys: Vec<u32>,
    natives: Vec<Point>,
}

/// One prepared region with everything the reference reads of it.
struct RegionRead<'py> {
    region_id: Bound<'py, PyAny>,
    faces: Vec<FaceRead<'py>>,
    covered_area: SqrtSum,
    lines: HashMap<Vec<IBig>, Bound<'py, PyAny>>,
    source_keys: Bound<'py, PyAny>,
    faces_in: usize,
    empty: usize,
}

fn exact_text(item: &Bound<'_, PyAny>, what: &str) -> Read<String> {
    match item.cast_exact::<PyString>() {
        Ok(text) => Ok(text.to_str()?.to_string()),
        Err(_) => decline(format!("{what} must be a str, not {}", item.get_type().name()?)),
    }
}

fn optional_text(item: &Bound<'_, PyAny>, what: &str) -> Read<Option<String>> {
    if item.is_none() {
        Ok(None)
    } else {
        exact_text(item, what).map(Some)
    }
}

fn exact_tuple<'py>(item: Bound<'py, PyAny>, what: &str) -> Read<Bound<'py, PyTuple>> {
    match item.cast_into_exact::<PyTuple>() {
        Ok(tuple) => Ok(tuple),
        Err(error) => decline(format!("{what} must be a tuple, not {}", error.into_inner().get_type().name()?)),
    }
}

/// The integer items of an owner tuple (each an exact `int`, so `int(item)` is the item itself).
fn owner_values(pool: &Pool, owner: &Bound<'_, PyTuple>) -> Read<Vec<IBig>> {
    let mut values = Vec::with_capacity(owner.len());
    for item in owner.iter() {
        if !is_exactly(&item, &pool.int_type) {
            return decline(format!("an owner item must be an int, not {}", item.get_type().name()?));
        }
        values.push(ibig_from_int(&item)?);
    }
    Ok(values)
}

fn sum_of(pool: &Pool, item: &Bound<'_, PyAny>, what: &str) -> Read<SqrtSum> {
    if !is_exactly(item, &pool.sqrt_sum) {
        return decline(format!("{what} must be a SqrtSumV1, not {}", item.get_type().name()?));
    }
    Ok(sqrt_sum_from_py(pool, item)?)
}

fn point_of(pool: &Pool, item: &Bound<'_, PyAny>) -> Read<Point> {
    let Ok(pair) = item.cast_exact::<PyTuple>() else {
        return decline("a contour point must be a tuple of two SqrtSumV1");
    };
    if pair.len() != 2 {
        return decline("a contour point must be a tuple of two SqrtSumV1");
    }
    Ok((sum_of(pool, &pair.get_item(0)?, "a point coordinate")?, sum_of(pool, &pair.get_item(1)?, "a point coordinate")?))
}

/// `spans.get(undirected_span(owner))`: the chain of the face (`None` included), the key built from the owner's own items as the reference builds it.
fn chain_of<'py>(py: Python<'py>, spans: &Bound<'py, PyDict>, owner: &[IBig], items: &Bound<'py, PyTuple>) -> Read<Bound<'py, PyAny>> {
    if owner.len() != 4 || (owner[0] == owner[2] && owner[1] == owner[3]) {
        return Ok(py.None().into_bound(py));
    }
    let start = PyTuple::new(py, [items.get_item(0)?, items.get_item(1)?])?;
    let end = PyTuple::new(py, [items.get_item(2)?, items.get_item(3)?])?;
    let key = if (&owner[0], &owner[1]) <= (&owner[2], &owner[3]) { PyTuple::new(py, [start, end])? } else { PyTuple::new(py, [end, start])? };
    let found = spans.get_item(key)?.unwrap_or_else(|| py.None().into_bound(py));
    if !found.is_none() && !found.is_exact_instance_of::<PyString>() {
        return decline(format!("a chain id must be a str, not {}", found.get_type().name()?));
    }
    Ok(found)
}

/// The region of the coverage, its partition, its contours, the match of its faces and what the merge needs of each: see the module note.
fn read_region<'py>(py: Python<'py>, pool: &Pool, region: &Bound<'py, PyAny>, covered: &Bound<'py, PyAny>, spans: &Bound<'py, PyDict>) -> Read<RegionRead<'py>> {
    let region_id = region.getattr(pyo3::intern!(py, "region_id"))?;
    let partition = region.getattr(pyo3::intern!(py, "partition"))?;
    if partition.is_none() {
        return decline("REGION_WITHOUT_PARTITION (the reference names it)");
    }
    let contours = covered.getattr(pyo3::intern!(py, "contours"))?;
    if contours.is_none() {
        return decline("a coverage record without contours (the reference counts them again on its own budget)");
    }
    let contours = exact_tuple(contours, "the contours")?;
    let named_faces = exact_tuple(covered.getattr(pyo3::intern!(py, "faces"))?, "the coverage faces")?;
    let region_spans = match spans.get_item(&region_id)? {
        None => PyDict::new(py),
        Some(found) => match found.cast_into_exact::<PyDict>() {
            Ok(found) => found,
            Err(_) => return decline("the chains by span of a region must be a dict"),
        },
    };
    let mut faces = Vec::with_capacity(named_faces.len());
    let mut empty = 0;
    for (index, named) in named_faces.iter().enumerate() {
        if index >= contours.len() {
            return decline("a face without a contour (CONTOUR_MISSING: the reference names it)");
        }
        let contour = contours.get_item(index)?;
        let owner_object = named.getattr(pyo3::intern!(py, "owner"))?;
        let contour_owner = contour.getattr(pyo3::intern!(py, "owner"))?;
        if !contour_owner.is(&owner_object) && contour_owner.ne(&owner_object)? {
            return decline("a contour of another owner (OWNER_MISMATCH: the reference names it)");
        }
        let points = exact_tuple(contour.getattr(pyo3::intern!(py, "points"))?, "the points of a contour")?;
        let area_object = named.getattr(pyo3::intern!(py, "doubled_area"))?;
        let area = sum_of(pool, &area_object, "the doubled area of a face")?;
        if points.len() < 3 {
            if area.is_zero() {
                empty += 1;
                continue;
            }
            return decline("a short contour with an area (SHORT_CONTOUR_WITH_AREA: the reference names it)");
        }
        let owner_items = exact_tuple(owner_object, "an owner")?;
        let owner = owner_values(pool, &owner_items)?;
        exact_text(&named.getattr(pyo3::intern!(py, "region_id"))?, "the region id of a face")?;
        exact_text(&named.getattr(pyo3::intern!(py, "envelope_spec_id"))?, "an envelope spec id")?;
        optional_text(&named.getattr(pyo3::intern!(py, "envelope_instance_id"))?, "an envelope instance id")?;
        let chain = chain_of(py, &region_spans, &owner, &owner_items)?;
        faces.push(FaceRead { named, owner_items, owner, points, area, chain, group: None, keys: Vec::new(), natives: Vec::new() });
    }
    for contour in contours.iter().skip(named_faces.len()) {
        if exact_tuple(contour.getattr(pyo3::intern!(py, "points"))?, "the points of a contour")?.len() >= 3 {
            return decline("a contour without a coverage face (CONTOUR_WITHOUT_COVERAGE_FACE: the reference names it)");
        }
    }
    let covered_area = sum_of(pool, &covered.getattr(pyo3::intern!(py, "doubled_area"))?, "the doubled area of a region")?;
    let mut lines = HashMap::new();
    for face in exact_tuple(partition.getattr(pyo3::intern!(py, "faces"))?, "the partition faces")?.iter() {
        let owner = exact_tuple(face.getattr(pyo3::intern!(py, "owner"))?, "a partition owner")?;
        lines.insert(owner_values(pool, &owner)?, face.getattr(pyo3::intern!(py, "line"))?);
    }
    let mut keys = Vec::new();
    for pair in exact_tuple(region.getattr(pyo3::intern!(py, "owner_by_edge"))?, "owner_by_edge")?.iter() {
        let pair = exact_tuple(pair, "an item of owner_by_edge")?;
        if pair.len() != 2 {
            return decline("an item of owner_by_edge must be (key, name)");
        }
        keys.push(pair.get_item(0)?);
    }
    let spans_left = PyFrozenSet::new(py, keys.iter())?;
    let spans_right = PyFrozenSet::new(py, exact_tuple(region.getattr(pyo3::intern!(py, "ambiguous_owner_spans"))?, "ambiguous_owner_spans")?.iter())?;
    let source_keys = spans_left.bitor(spans_right)?;
    Ok(RegionRead { region_id, faces, covered_area, lines, source_keys, faces_in: named_faces.len(), empty })
}

/// The groups of `_merge_key` (numbered in the order met) and the points of the faces that are in a group of two or more, numbered by `point_key`.
fn key_region(py: Python<'_>, pool: &Pool, region: &mut RegionRead<'_>) -> Read<()> {
    let mut groups: HashMap<MergeKey, u32> = HashMap::new();
    let mut sizes: Vec<usize> = Vec::new();
    for face in &mut region.faces {
        let Some(line) = integer_line_class(&face.owner) else {
            continue;
        };
        if face.chain.is_none() {
            continue;
        }
        let named = &face.named;
        let key = (
            exact_text(&named.getattr(pyo3::intern!(py, "region_id"))?, "the region id of a face")?,
            line,
            exact_text(&face.chain, "a chain id")?,
            exact_text(&named.getattr(pyo3::intern!(py, "envelope_spec_id"))?, "an envelope spec id")?,
            optional_text(&named.getattr(pyo3::intern!(py, "envelope_instance_id"))?, "an envelope instance id")?,
        );
        let next = u32::try_from(groups.len()).map_err(|_| Decline("more than 2^32 groups".to_string()))?;
        let group = *groups.entry(key).or_insert(next);
        if group as usize == sizes.len() {
            sizes.push(0);
        }
        sizes[group as usize] += 1;
        face.group = Some(group);
    }
    let mut numbers: HashMap<PointKey, u32> = HashMap::new();
    for face in &mut region.faces {
        if !face.group.is_some_and(|group| sizes[group as usize] >= 2) {
            continue;
        }
        for item in face.points.iter() {
            let point = point_of(pool, &item)?;
            let next = u32::try_from(numbers.len()).map_err(|_| Decline("more than 2^32 points".to_string()))?;
            face.keys.push(*numbers.entry(point_key(&point)).or_insert(next));
            face.natives.push(point);
        }
    }
    Ok(())
}

/// The final faces of a region (`merged` of the reference): `(plain face, None)` or `(primary face, Some(merge))`, and the area check.
fn final_faces(region: &RegionRead<'_>, plan: &MergePlan) -> Read<Vec<(usize, Option<usize>)>> {
    let by_position: HashMap<usize, usize> = plan.merged.iter().enumerate().map(|(index, (at, _))| (*at, index)).collect();
    let mut found = Vec::with_capacity(region.faces.len());
    let mut total = SqrtSum::zero();
    for index in 0..region.faces.len() {
        if plan.dropped[index] {
            continue;
        }
        match by_position.get(&index) {
            Some(merge) => {
                let merged = &plan.merged[*merge].1;
                for member in &merged.members {
                    total = total.add(&region.faces[*member].area);
                }
                found.push((merged.primary, Some(*merge)));
            }
            None => {
                total = total.add(&region.faces[index].area);
                found.push((index, None));
            }
        }
    }
    if !total.sub(&region.covered_area).is_zero() {
        return decline("AREA_DOES_NOT_CLOSE (the reference names it)");
    }
    for (face, _) in &found {
        if !region.lines.contains_key(&region.faces[*face].owner) {
            return decline("an owner without a line in its partition (the reference raises KeyError)");
        }
    }
    Ok(found)
}

/// The names of the `CoveredFaceV1` slots, in the order of its fields.
const SLOTS: [&str; 9] = ["region_id", "owner", "envelope_spec_id", "envelope_instance_id", "points", "doubled_area", "source_chain_id", "merged_owners", "parts"];

fn record<'py>(py: Python<'py>, class: &Py<PyAny>, slots: &[Py<PyString>], values: [Bound<'py, PyAny>; 9]) -> PyResult<Bound<'py, PyAny>> {
    let object = alloc(py, class)?;
    for (name, value) in slots.iter().zip(values.iter()) {
        set_slot(&object, name, value)?;
    }
    Ok(object)
}

/// The items of one region, in the order of the reference.
#[allow(clippy::too_many_arguments)]
fn build_region<'py>(py: Python<'py>, pool: &Pool, class: &Py<PyAny>, slots: &[Py<PyString>], region: &RegionRead<'py>, plan: &MergePlan, finals: &[(usize, Option<usize>)], items: &Bound<'py, PyList>) -> PyResult<()> {
    let empty = PyTuple::empty(py).into_any();
    let mut plain = Vec::with_capacity(region.faces.len());
    let mut owners = Vec::with_capacity(region.faces.len());
    for face in &region.faces {
        let named = &face.named;
        let owner = PyTuple::new(py, face.owner_items.iter())?.into_any();
        plain.push(record(
            py,
            class,
            slots,
            [
                named.getattr(pyo3::intern!(py, "region_id"))?,
                owner.clone(),
                named.getattr(pyo3::intern!(py, "envelope_spec_id"))?,
                named.getattr(pyo3::intern!(py, "envelope_instance_id"))?,
                face.points.clone().into_any(),
                named.getattr(pyo3::intern!(py, "doubled_area"))?,
                face.chain.clone(),
                empty.clone(),
                empty.clone(),
            ],
        )?);
        owners.push(owner);
    }
    for (face, merge) in finals {
        let object = match merge {
            None => plain[*face].clone(),
            Some(merge) => {
                let merged = &plan.merged[*merge].1;
                let primary = &plain[merged.primary];
                // `block[0].doubled_area + ...`: the first area as it is (an `int` coefficient stays one), the others added to it
                let mut total = region.faces[merged.members[0]].area.clone();
                for member in &merged.members[1..] {
                    total = total.add(&region.faces[*member].area);
                }
                let contour = PyTuple::new(py, merged.contour.iter().map(|(at, position)| region.faces[*at].points.get_item(*position)).collect::<PyResult<Vec<_>>>()?)?;
                record(
                    py,
                    class,
                    slots,
                    [
                        primary.getattr(pyo3::intern!(py, "region_id"))?,
                        owners[merged.primary].clone(),
                        primary.getattr(pyo3::intern!(py, "envelope_spec_id"))?,
                        primary.getattr(pyo3::intern!(py, "envelope_instance_id"))?,
                        contour.into_any(),
                        // the reference's sum is a new object, a zero too (`fresh`: never the pool's shared zero)
                        fresh_sqrt_sum_to_py(py, pool, &total)?,
                        primary.getattr(pyo3::intern!(py, "source_chain_id"))?,
                        PyTuple::new(py, merged.merged_owners.iter().map(|at| owners[*at].clone()))?.into_any(),
                        PyTuple::new(py, merged.members.iter().map(|at| plain[*at].clone()))?.into_any(),
                    ],
                )?
            }
        };
        let line = region.lines.get(&region.faces[*face].owner).ok_or_else(|| PyRuntimeError::new_err("cftuv_native: a final face lost its line"))?;
        items.append(PyTuple::new(py, [region.region_id.clone(), object, line.clone(), region.source_keys.clone()])?)?;
    }
    Ok(())
}

fn declined<'py>(py: Python<'py>, text: &str, given: [u64; 6]) -> PyResult<Answer<'py>> {
    Ok((None, STATUS_UNSUPPORTED, Some(PyTuple::new(py, [PyString::new(py, text)])?), [0; 5], given, 0, [0; 8]))
}

impl Host {
    /// One `_covered_regions(prepared, coverage, table, spans, budget, clock)` without its clock (see the module note): `regions` are `prepared.regions`,
    /// `coverage` is `coverage.regions`, `spans` the chains by span of `source_chain_by_span`, `class` the `CoveredFaceV1` the records are built of.
    #[allow(clippy::too_many_arguments)]
    pub fn covered_regions<'py>(
        &mut self,
        py: Python<'py>,
        session: &mut Session,
        regions: &Bound<'py, PyAny>,
        coverage: &Bound<'py, PyAny>,
        spans: &Bound<'py, PyAny>,
        class: &Bound<'py, PyAny>,
        sync: Option<&[u8]>,
        budget: Option<(Option<u64>, [u64; 6])>,
        tables: &Tables<'py>,
        forced: Option<Forced>,
    ) -> PyResult<Answer<'py>> {
        let given = budget.map_or([0; 6], |(_, articles)| articles);
        let (pool, insort) = self.bound()?;
        let read = (|| -> Read<Vec<RegionRead<'py>>> {
            let Ok(spans) = spans.cast_exact::<PyDict>() else {
                return decline("the chains by span must be a dict");
            };
            let mut covered: HashMap<String, Bound<'py, PyAny>> = HashMap::new();
            for item in exact_tuple(coverage.clone(), "the coverage regions")?.iter() {
                covered.insert(exact_text(&item.getattr(pyo3::intern!(py, "region_id"))?, "a coverage region id")?, item);
            }
            let regions = exact_tuple(regions.clone(), "the prepared regions")?;
            let mut prepared = std::collections::HashSet::new();
            for region in regions.iter() {
                prepared.insert(exact_text(&region.getattr(pyo3::intern!(py, "region_id"))?, "a prepared region id")?);
            }
            if covered.keys().any(|name| !prepared.contains(name)) {
                return decline("COVERAGE_REGION_NOT_PREPARED (the reference names it)");
            }
            let mut read = Vec::with_capacity(regions.len());
            for region in regions.iter() {
                let name = exact_text(&region.getattr(pyo3::intern!(py, "region_id"))?, "a prepared region id")?;
                let Some(found) = covered.get(&name) else {
                    return decline("REGION_WITHOUT_COVERAGE (the reference names it)");
                };
                let mut region = read_region(py, pool, &region, found, spans)?;
                key_region(py, pool, &mut region)?;
                read.push(region);
            }
            Ok(read)
        })();
        let read = match read {
            Ok(read) => read,
            Err(Decline(text)) => return declined(py, &format!("covered_regions: {text}"), given),
        };
        let sync_value = match sync {
            Some(bytes) => Some(Reader::new(bytes, true).get_value().map_err(|error| PyValueError::new_err(format!("the memory sync is not in the wire format: {error}")))?),
            None => None,
        };
        let (cap, articles) = match budget {
            Some((cap, articles)) => (cap, Some(articles)),
            None => (None, None),
        };
        let mut run = CostRun::begin_parts(session, sync_value.as_ref(), cap, articles).map_err(|error| PyValueError::new_err(error.to_string()))?;
        let outcome = catch_unwind(AssertUnwindSafe(|| {
            let mut counts = SignCounts::default();
            let mut ctx = ExactCtx { memory: &mut session.memory, budget: run.budget_mut(), counts: &mut counts, products: &mut session.products };
            let mut plans = Vec::with_capacity(read.len());
            let mut result = Ok(());
            for region in &read {
                let faces: Vec<CoalesceFace<'_>> =
                    region.faces.iter().map(|face| CoalesceFace { group: face.group, owner: &face.owner, keys: &face.keys, points: &face.natives }).collect();
                match merge_same_chain_faces(&mut ctx, &faces) {
                    Ok(plan) => plans.push(plan),
                    Err(error) => {
                        result = Err(error);
                        break;
                    }
                }
            }
            if let Some(knob) = forced {
                assert!(!knob.panics(), "forced by the test knob");
                if let Some(error) = knob.exact_error() {
                    result = Err(MeshError::Exact(error));
                } else if knob.clip_error().is_some() {
                    result = Err(MeshError::Unsupported("forced by the test knob".to_string()));
                }
            }
            let articles = run.budget_mut().articles();
            (result, plans, counts, articles, session.memory.take_log())
        }));
        let (result, plans, counts, articles, log) = match outcome {
            Ok(done) => done,
            Err(panic) => return Err(PyRuntimeError::new_err(format!("Session.covered_regions: native panic: {}", crate::panic_message(&panic)))),
        };
        match result {
            Ok(()) => {}
            Err(MeshError::Exact(ExactError::Diverged)) => return Ok((None, STATUS_DIVERGED, None, [0; 5], given, 0, [0; 8])),
            Err(MeshError::Exact(error)) => {
                let (status, detail) = exact_status(py, pool, &error)?;
                // the reference raises before this merge only out of a region merged before it (an owner without a line: `KeyError`): any doubt about
                // the regions already merged is a decline, and the reference answers
                let doubtful = read.iter().zip(&plans).any(|(region, plan)| final_faces(region, plan).is_err());
                if is_native_only(status) || doubtful {
                    return declined(py, &format!("covered_regions: the exact layer refused ({error:?}); the reference raises it with its own effects"), given);
                }
                // COVERED_REGIONS_ORACLE_OUTCOMES_V1: the reference's merge stops here with the effects before it and of itself; the shim raises its exception
                let changed = apply_log(py, pool, insort, tables, log)?;
                return Ok((None, status, detail, counts.as_array(), articles, changed, [0; 8]));
            }
            Err(error) => return declined(py, &format!("covered_regions: the exact layer refused ({error:?}); the reference raises it with its own effects"), given),
        }
        let mut finals = Vec::with_capacity(read.len());
        for (region, plan) in read.iter().zip(&plans) {
            match final_faces(region, plan) {
                Ok(found) => finals.push(found),
                Err(Decline(text)) => return declined(py, &format!("covered_regions: {text}"), given),
            }
        }
        let class_object = class.clone().unbind();
        let slots: Vec<Py<PyString>> = SLOTS.iter().map(|name| PyString::intern(py, name).unbind()).collect();
        let items = PyList::empty(py);
        let (mut separators, mut groups, mut unresolved, mut faces_in, mut matched, mut empty) = (0usize, 0usize, 0usize, 0usize, 0usize, 0usize);
        for ((region, plan), found) in read.iter().zip(&plans).zip(&finals) {
            build_region(py, pool, &class_object, &slots, region, plan, found, &items)?;
            separators += plan.separators;
            groups += plan.groups;
            unresolved += plan.unresolved;
            faces_in += region.faces_in;
            matched += region.faces.len();
            empty += region.empty;
        }
        let number = |value: usize| int_from_ibig(py, pool, &IBig::from(value));
        let result = PyTuple::new(
            py,
            [
                items.into_any(),
                PyTuple::new(py, [number(separators)?, number(groups)?, number(unresolved)?])?.into_any(),
                PyTuple::new(py, [number(faces_in)?, number(matched)?, number(empty)?])?.into_any(),
                number(read.len())?,
            ],
        )?;
        let changed = apply_log(py, pool, insort, tables, log)?;
        Ok((Some(result.into_any()), 0, None, counts.as_array(), articles, changed, [0; 8]))
    }
}
