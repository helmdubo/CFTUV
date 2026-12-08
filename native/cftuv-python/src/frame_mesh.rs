//! FRAME_MESH_V1 (THREAD-1b): the mesh arrays of a lean drag frame in ONE call from the answers of its domains as they arrived.
//!
//! An entry is the TICK_BUFFERS_V1 of a domain the native tick answered (its view read in place, `tick_answer::read_tick_buffers`, no copy and no
//! Python decode) or the VIEW_BYTES_V1 of a domain the pool or the parent's reference answered. The assembly is `mesh_assemble`'s
//! (`mesh_assembly::assembled_answer`: parse, weld, glue, folds, reports, Blender buffers), so for the same views the answer is the same tuple by
//! construction. A tick answer without a view (a refusal) or bytes of neither kind decline the call by name, before anything is assembled (the
//! host then assembles as before).

use pyo3::prelude::*;

use crate::mesh_assembly::{assembled_answer, declined, exact_float, items, law_of, patch_ids_of, Decline, Law};
use crate::tick_answer::{read_tick_buffers, TICK_MAGIC};

/// Version of the frame entry the host's shim is written against (`cftuv_native.FRAME_MESH_SCHEMA`).
pub(crate) const FRAME_MESH_SCHEMA: u32 = 1;

/// The VIEW_BYTES_V1 of one entry: the bytes themselves, or the view inside a tick answer.
pub(crate) fn view_of(entry: &[u8]) -> Result<&[u8], Decline> {
    if !entry.starts_with(TICK_MAGIC) {
        return Ok(entry); // VIEW_BYTES_V1 (or not): `parse_view` names it
    }
    let answer = read_tick_buffers(entry).map_err(|reason| format!("a tick answer does not read: {reason}"))?;
    answer.view.ok_or_else(|| format!("a tick answer without a view (outcome {:?})", answer.texts[0].chars().take(60).collect::<String>()))
}

/// The buffers of `mesh_assemble` for a frame whose entries are tick answers or views, or the text of a decline.
#[pyfunction]
#[pyo3(signature = (entries, patch_ids, offset, law, reports, digest=true, blender_buffers=false))]
#[allow(clippy::too_many_arguments)]
pub fn frame_mesh_v1<'py>(
    py: Python<'py>,
    entries: &Bound<'py, PyAny>,
    patch_ids: &Bound<'py, PyAny>,
    offset: &Bound<'py, PyAny>,
    law: &Bound<'py, PyAny>,
    reports: bool,
    digest: bool,
    blender_buffers: bool,
) -> PyResult<Bound<'py, PyAny>> {
    let read = || -> Result<(Vec<Bound<'py, pyo3::types::PyBytes>>, Vec<i64>, f64, Law), Decline> {
        let law = law_of(law)?;
        let data = items(entries, "entries")?
            .into_iter()
            .map(|item| item.cast_into::<pyo3::types::PyBytes>().map_err(|_| "an entry is not bytes (a tick answer or a view travels as bytes)".to_string()))
            .collect::<Result<Vec<_>, Decline>>()?;
        let ids = patch_ids_of(patch_ids)?;
        if ids.len() != data.len() {
            return Err("one patch id per entry is expected".to_string());
        }
        Ok((data, ids, exact_float(offset, "the offset")?, law))
    };
    let (data, ids, offset, law) = match read() {
        Ok(found) => found,
        Err(reason) => return declined(py, reason),
    };
    let slices: Vec<&[u8]> = data.iter().map(|item| item.as_bytes()).collect();
    let views = match py.detach(|| slices.iter().map(|entry| view_of(entry)).collect::<Result<Vec<&[u8]>, Decline>>()) {
        Ok(found) => found,
        Err(reason) => return declined(py, reason),
    };
    assembled_answer(py, &views, &ids, offset, &law, reports, digest, blender_buffers)
}
