//! A committed write uses the playback buffers. Exact binary64 data and model columns
//! can be inspected later without holding the engine or reopening any domain.
use std::sync::{Arc, OnceLock};

use cftuv_session::frame_mesh::{FrameSample, Layout};
use pyo3::exceptions::PyRuntimeError;
use pyo3::prelude::*;
use pyo3::types::{PyBytes, PyDict, PyTuple};

use super::{bytes_of, weld_numbers};

/// The startup override affects Blender's mesh edge order. Scene render settings do not.
fn blender_threads() -> usize {
    static THREADS: OnceLock<usize> = OnceLock::new();
    *THREADS.get_or_init(|| {
        let mut args = std::env::args_os().skip(1).take_while(|arg| arg != "--");
        let mut value = None;
        while let Some(arg) = args.next() {
            if arg == "--threads" || arg == "-t" {
                value = args.next().and_then(|n| n.to_str()?.parse::<usize>().ok());
            }
        }
        value.filter(|&n| n > 0).unwrap_or_else(|| std::thread::available_parallelism().map_or(1, usize::from))
    })
}

pub(crate) fn edge_buffers<'py>(
    py: Python<'py>, layout: &Layout, vertices: usize, strip_owners: Option<&[i32]>, summary: &Bound<'py, PyDict>,
) -> PyResult<Bound<'py, PyAny>> {
    let (edges, islands) = py.detach(|| {
        let edges = layout.edge_buffers(vertices, blender_threads())?;
        let islands = strip_owners.map(|owners| {
            cftuv_session::playback::strip_groups::with_edges(layout, owners, &edges)
        }).transpose()?;
        Ok::<_, String>((edges, islands))
    }).map_err(PyRuntimeError::new_err)?;
    if let Some(ids) = islands {
        summary.set_item("strip_groups", bytes_of(py, ids.into_iter(), i64::to_ne_bytes)?)?;
    }
    let pairs = bytes_of(py, edges.vertices.as_flattened().iter().copied(), i32::to_ne_bytes)?;
    let corners = bytes_of(py, edges.corners.into_iter(), i32::to_ne_bytes)?;
    Ok((pairs, corners, PyBytes::new(py, &edges.seams), edges.marked).into_pyobject(py)?.into_any())
}

#[pyclass(frozen, module = "cftuv_native._core")]
struct MeshColumnsV1 {
    sample: Arc<FrameSample>,
}

#[pymethods]
impl MeshColumnsV1 {
    fn exact_v1<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyAny>> {
        let positions = bytes_of(py, self.sample.positions.as_flattened().iter().copied(), f64::to_ne_bytes)?;
        let uvs = bytes_of(py, self.sample.uvs.as_flattened().iter().copied(), f64::to_ne_bytes)?;
        Ok((positions, uvs).into_pyobject(py)?.into_any())
    }

    fn domains_v1<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let rows = &self.sample.domains;
        let out = PyDict::new(py);
        let index = PyBytes::new_with(py, 4 * rows.iter().map(|d| d.vertices.len()).sum::<usize>(), |buffer| {
            for (slot, &vertex) in buffer.chunks_exact_mut(4).zip(rows.iter().flat_map(|d| &d.vertices)) {
                slot.copy_from_slice(&(vertex as u32).to_ne_bytes());
            }
            Ok(())
        })?;
        out.set_item("index", index)?;
        out.set_item("vertex_counts", PyTuple::new(py, rows.iter().map(|d| d.vertices.len()))?)?;
        out.set_item("domain_keys", PyTuple::new(py, rows.iter().map(|d| (d.patch_id, d.domain_id.as_str())))?)?;
        out.set_item("domain_loop_counts", PyTuple::new(py, rows.iter().map(|d| d.loop_count))?)?;
        out.set_item("domain_tokens", PyTuple::new(py, rows.iter().map(|d| d.token.as_str()))?)?;
        let partners = rows.iter().map(|d| PyTuple::new(py, d.partners.iter().copied())).collect::<PyResult<Vec<_>>>()?;
        out.set_item("domain_partners", PyTuple::new(py, partners)?)?;
        let splits = rows.iter().map(|d| PyTuple::new(py, d.wall_splits.iter().copied())).collect::<PyResult<Vec<_>>>()?;
        out.set_item("domain_wall_splits", PyTuple::new(py, splits)?)?;
        Ok(out)
    }
}

pub(crate) fn receipt<'py>(py: Python<'py>, sample: &Arc<FrameSample>) -> PyResult<Bound<'py, PyDict>> {
    let r = sample.receipt.as_ref().ok_or_else(|| PyRuntimeError::new_err("FRAME_REPORTS_MISSING"))?;
    let out = PyDict::new(py);
    out.set_item("columns", MeshColumnsV1 { sample: sample.clone() })?;
    out.set_item("domains", PyTuple::new(py, sample.domains.iter().map(|d| d.patch_id))?)?;
    out.set_item("skipped", PyTuple::new(py, r.skipped.iter().map(|(i, id, name, reason)| (*i, id, name, reason)))?)?;
    out.set_item("warnings", PyTuple::new(py, r.warnings.iter().copied())?)?;
    out.set_item("revision", &r.revision)?;
    out.set_item("topology_law", &r.topology_law)?;
    // Pairings and wall splits are model columns. The receipt only needs the number of placed splits.
    let numbers = weld_numbers(py, &r.weld, PyTuple::empty(py), PyTuple::empty(py), PyTuple::new(py, sample.means.iter().copied())?)?;
    out.set_item("weld", PyTuple::new(py, numbers)?)?;
    out.set_item("reports", r.reports)?;
    out.set_item("folds", r.folds)?;
    out.set_item("placed", r.placed)?;
    out.set_item("unplaced", r.unplaced)?;
    Ok(out)
}
