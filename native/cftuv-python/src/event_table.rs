//! `materialize.interval._build_table` behind the session (EVENT_TABLE_NATIVE_V1).
//!
//! The faces are the partitions `coverage_at` keeps converted by identity (`coverage::Host::partition_core`: converted here only when the session
//! has not seen the object); the partition check, the source charts (`triangle.chart`) and the doubled area a clipped face orients by
//! (`face.doubled_area.certified_sign(64)`, read where the reference reads it) are read here, the arithmetic is `cftuv_core::event_table`. The
//! answer is the reference's refusal by number or the arrays of the table; an input the port does not carry, a place where the reference raises
//! and a panic are a decline by text. The call keeps nothing but the converted partitions the coverage already keeps.

use std::panic::{catch_unwind, AssertUnwindSafe};
use std::sync::Arc;

use pyo3::intern;
use pyo3::prelude::*;
use pyo3::types::{PyString, PyTuple};

use cftuv_core::coverage::{Face, Partition};
use cftuv_core::event_table::{build_table, Chart, Refusal};
use cftuv_core::num::IBig;

use crate::coverage::Host;
use crate::pyobj::{rat_from_number, sqrt_sum_from_py};

/// What the call answers: the reference's refusal, or the eight arrays and counts of the table.
pub(crate) enum Answer<'py> {
    Refused(Refusal),
    Table(Bound<'py, PyTuple>),
}

fn declined(error: PyErr) -> String {
    error.to_string()
}

/// `(lo, hi, running_hi, vertex_events, clip_events, arrival_lo, arrival_hi, arrival_running_hi)` of `_build_table(prepared, triangles, scale)`
/// for `regions` = `prepared.regions`, or `Refused` with the reference's reason, or the text of a decline.
pub(crate) fn event_table<'py>(coverage: &mut Host, py: Python<'py>, regions: &Bound<'py, PyAny>, triangles: &Bound<'py, PyAny>, scale: &Bound<'py, PyAny>) -> Result<Answer<'py>, String> {
    match catch_unwind(AssertUnwindSafe(|| compute(coverage, py, regions, triangles, scale))) {
        Ok(answer) => answer,
        Err(panic) => Err(format!("a native panic: {}", panic.downcast_ref::<&str>().map(|text| text.to_string()).or_else(|| panic.downcast_ref::<String>().cloned()).unwrap_or_default())),
    }
}

fn compute<'py>(coverage: &mut Host, py: Python<'py>, regions: &Bound<'py, PyAny>, triangles: &Bound<'py, PyAny>, scale: &Bound<'py, PyAny>) -> Result<Answer<'py>, String> {
    // the partitions: `partition is None or partition.outcome.value != "EXACT"` refuses the table
    let mut partitions = Vec::new();
    for region in regions.try_iter().map_err(declined)? {
        let partition = region.map_err(declined)?.getattr(intern!(py, "partition")).map_err(declined)?;
        if partition.is_none() {
            return Ok(Answer::Refused(Refusal::Partition));
        }
        let value = partition.getattr(intern!(py, "outcome")).and_then(|outcome| outcome.getattr(intern!(py, "value"))).map_err(declined)?;
        let text = value.cast::<PyString>().map_err(|_| "a partition outcome whose value is not a str".to_string())?;
        if text.to_str().map_err(declined)? != "EXACT" {
            return Ok(Answer::Refused(Refusal::Partition));
        }
        partitions.push(partition);
    }
    let mut cores: Vec<Arc<Partition>> = Vec::with_capacity(partitions.len());
    let mut objects = Vec::with_capacity(partitions.len());
    for partition in &partitions {
        let core = coverage.partition_core(py, partition).map_err(declined)?;
        let faces = partition.getattr(intern!(py, "faces")).map_err(declined)?.cast_into::<PyTuple>().map_err(|_| "partition faces that are not a tuple".to_string())?;
        if faces.len() != core.faces().len() {
            return Err("a converted partition whose faces are not the object's".to_string());
        }
        cores.push(core);
        objects.push(faces);
    }
    let pool = coverage.pool().map_err(declined)?;
    let triangles = triangles.cast::<PyTuple>().map_err(|_| "the triangles are not a tuple".to_string())?;
    let charts = if triangles.is_empty() {
        None
    } else {
        let mut charts: Vec<Chart> = Vec::with_capacity(triangles.len());
        for triangle in triangles.iter() {
            let chart = triangle.getattr(intern!(py, "chart")).map_err(declined)?;
            let mut points = Vec::new();
            for point in chart.try_iter().map_err(declined)? {
                let point = point.map_err(declined)?;
                let pair = point.cast::<PyTuple>().map_err(|_| "a chart point that is not a tuple".to_string())?;
                if pair.len() != 2 {
                    return Err("a chart point that is not a pair".to_string());
                }
                let x = rat_from_number(pool, &pair.get_item(0).map_err(declined)?).map_err(declined)?;
                let y = rat_from_number(pool, &pair.get_item(1).map_err(declined)?).map_err(declined)?;
                points.push((x, y));
            }
            charts.push(points);
        }
        Some(charts)
    };
    let scale = rat_from_number(pool, scale).map_err(declined)?;
    if !scale.denominator().is_one() {
        return Err("a lattice scale that is not an integer".to_string());
    }
    let scale: IBig = scale.numerator().clone();
    let mut owners = Vec::new();
    let mut faces: Vec<&Face> = Vec::new();
    for (owner, core) in cores.iter().enumerate() {
        for (slot, face) in core.faces().iter().enumerate() {
            owners.push((owner, slot));
            faces.push(face);
        }
    }
    let mut area_sign = |index: usize| -> Result<Option<i8>, String> {
        let (owner, slot) = owners[index];
        let face = objects[owner].get_item(slot).map_err(declined)?;
        let area = face.getattr(intern!(py, "doubled_area")).map_err(declined)?;
        Ok(sqrt_sum_from_py(pool, &area).map_err(declined)?.certified_sign(64))
    };
    match build_table(&faces, charts.as_deref(), &scale, &mut area_sign)? {
        Err(reason) => Ok(Answer::Refused(reason)),
        Ok(table) => {
            let arrays = (
                PyTuple::new(py, &table.lo).map_err(declined)?,
                PyTuple::new(py, &table.hi).map_err(declined)?,
                PyTuple::new(py, &table.running_hi).map_err(declined)?,
                table.vertex_events,
                table.clip_events,
                PyTuple::new(py, &table.arrival_lo).map_err(declined)?,
                PyTuple::new(py, &table.arrival_hi).map_err(declined)?,
                PyTuple::new(py, &table.arrival_running_hi).map_err(declined)?,
            );
            Ok(Answer::Table(arrays.into_pyobject(py).map_err(declined)?))
        }
    }
}
