//! Topology columns use native-endian integer arrays. Blender never supplies
//! geometry to the corner planner, only loop identities and a seam mask.
use cftuv_session::playback::{corner_plan, strip_groups};
use pyo3::exceptions::PyValueError;
use pyo3::prelude::*;
use pyo3::types::PyBytes;

use crate::mesh_assembly::bytes_of;

fn read<T, const N: usize>(raw: &[u8], decode: fn([u8; N]) -> T) -> Result<Vec<T>, String> {
    let (data, tail) = raw.as_chunks::<N>();
    if !tail.is_empty() {
        return Err("INPUT:HOTSPOT_COLUMN_SIZE".into());
    }
    Ok(data.iter().copied().map(decode).collect())
}

/// Reopen a stored decal without requiring a live session or source mesh.
#[pyfunction]
pub(crate) fn strip_groups_v1<'py>(
    py: Python<'py>,
    group: &[u8],
    totals: &[u8],
    loop_edge: &[u8],
    seams: &[u8],
) -> PyResult<Bound<'py, PyBytes>> {
    let ids = py
        .detach(|| {
            strip_groups::from_edges(
                &read(group, i64::from_ne_bytes)?,
                &read(totals, i32::from_ne_bytes)?,
                &read(loop_edge, i32::from_ne_bytes)?,
                seams,
            )
        })
        .map_err(PyValueError::new_err)?;
    bytes_of(py, ids.into_iter(), i64::to_ne_bytes)
}

#[pyfunction]
pub(crate) fn corner_plan_v1<'py>(
    py: Python<'py>,
    vertices: &[u8],
    groups: &[u8],
    seam: &[u8],
) -> PyResult<Bound<'py, PyAny>> {
    let plan = py
        .detach(|| {
            corner_plan::plan(
                &read(vertices, i64::from_ne_bytes)?,
                &read(groups, i64::from_ne_bytes)?,
                seam,
            )
        })
        .map_err(PyValueError::new_err)?;
    let column = |v: Vec<i64>| bytes_of(py, v.into_iter(), i64::to_ne_bytes);
    let levels = plan
        .levels
        .into_iter()
        .map(|row| row.into_iter().map(column).collect::<PyResult<Vec<_>>>())
        .collect::<PyResult<Vec<_>>>()?;
    let columns = [
        plan.groups,
        plan.loop_slot_group,
        plan.seam_loops,
        plan.seam_slot,
        plan.slot_group,
        plan.slot_vertex,
        plan.colour,
        plan.component,
    ]
    .into_iter()
    .map(column)
    .collect::<PyResult<Vec<_>>>()?;
    Ok((
        columns,
        levels,
        (plan.pairs, plan.unpaired, plan.not_two_sided),
    )
        .into_pyobject(py)?
        .into_any())
}
