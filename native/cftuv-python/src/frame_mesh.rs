//! FRAME_MESH_V1 (THREAD-1b): the mesh arrays of a lean drag frame in ONE call from the answers of its domains as they arrived.
//!
//! An entry is the tick answer of a domain the native tick answered, kept in Rust (`tick_frame::TickAnswerV1`, TICK_ANSWERS_KEPT_V1) with its view
//! read in place (no copy and no Python decode), or the VIEW_BYTES_V1 of a domain the pool or the parent's reference answered. The assembly is
//! `mesh_assemble`'s (`mesh_assembly::assembled_answer`: parse, weld, glue, folds, reports, Blender buffers), so for the same views the answer is
//! the same tuple by construction. The call declines by name, before anything is assembled (the host then refuses the frame on a stale answer
//! and assembles as before on any other decline):
//! * `TICK_ANSWER_STALE` (TICK_ANSWER_STALE_NAMED_V1): kept answers without the frame's laws (`frame`), of another width or other laws than the
//!   frame's, or of two frames (`tick_frame::check_tags`);
//! * `TICK_ANSWER_UNTAGGED`: the raw TICK_BUFFERS_V1 bytes of a tick (they carry no tag) in an assembly with a frame - the frame takes its tick
//!   answers kept; raw bytes are read only without a frame (one tick's bytes: tests and tools);
//! * a tick answer without a view (a refusal), bytes that do not read, bytes of neither kind.

use pyo3::prelude::*;
use pyo3::types::PyBytes;

use crate::mesh_assembly::{assembled_answer, declined, exact_float, items, law_of, patch_ids_of, Decline, Law};
use crate::tick_answer::{read_tick_buffers, TICK_MAGIC};
use crate::tick_frame::{check_tags, FrameLaws, TickAnswerV1};

/// Version of the frame entry the host's shim is written against (`cftuv_native.FRAME_MESH_SCHEMA`). 2: an entry may be a kept answer
/// (`TickAnswerV1`), and `alpha_text` checks their tags (TICK_ANSWERS_KEPT_V1). 3: the frame's width and laws (`frame`) check them, raw tick
/// bytes decline with a frame (TICK_ANSWER_STALE_NAMED_V1).
pub(crate) const FRAME_MESH_SCHEMA: u32 = 3;
/// The decline of raw tick bytes where a frame is assembled: they carry no tag to check.
pub(crate) const UNTAGGED: &str = "TICK_ANSWER_UNTAGGED";

/// The VIEW_BYTES_V1 of raw bytes: the bytes themselves, or the view inside one tick's TICK_BUFFERS_V1 (read in place).
pub(crate) fn view_of(entry: &[u8]) -> Result<&[u8], Decline> {
    if !entry.starts_with(TICK_MAGIC) {
        return Ok(entry); // VIEW_BYTES_V1 (or not): `parse_view` names it
    }
    let answer = read_tick_buffers(entry).map_err(|reason| format!("a tick answer does not read: {reason}"))?;
    answer.view.ok_or_else(|| format!("a tick answer without a view (outcome {:?})", answer.texts[0].chars().take(60).collect::<String>()))
}

/// One entry of an assembly from the host: bytes (a view, or one tick's bytes without a frame) or a kept tick answer.
pub(crate) enum Entry<'py> {
    Bytes(Bound<'py, PyBytes>),
    Kept(Bound<'py, TickAnswerV1>),
}

impl<'py> Entry<'py> {
    /// `framed`: the assembly has a frame, raw tick bytes are declined (`UNTAGGED`).
    pub(crate) fn read(item: Bound<'py, PyAny>, framed: bool) -> Result<Entry<'py>, Decline> {
        if let Ok(bytes) = item.cast::<PyBytes>() {
            if framed && bytes.as_bytes().starts_with(TICK_MAGIC) {
                return Err(format!("{UNTAGGED}: the raw bytes of a tick in a framed assembly (a frame takes its tick answers kept)"));
            }
            return Ok(Entry::Bytes(bytes.clone()));
        }
        item.cast::<TickAnswerV1>()
            .map(|kept| Entry::Kept(kept.clone()))
            .map_err(|_| "an entry is neither bytes (a view or a tick answer) nor a kept tick answer".to_string())
    }

    /// The view of the entry: a kept answer's as it was located where it was kept, the bytes' read in place.
    pub(crate) fn view(&self) -> Result<&[u8], Decline> {
        match self {
            Entry::Bytes(bytes) => view_of(bytes.as_bytes()),
            Entry::Kept(kept) => kept.get().view(),
        }
    }

    pub(crate) fn kept(&self) -> Option<&TickAnswerV1> {
        match self {
            Entry::Kept(kept) => Some(kept.get()),
            Entry::Bytes(_) => None,
        }
    }
}

/// The frame's laws from the host (`None` - no frame), or the decline.
pub(crate) fn frame_of(frame: Option<&Bound<'_, PyAny>>) -> Result<Option<FrameLaws>, Decline> {
    frame.filter(|value| !value.is_none()).map(FrameLaws::read).transpose()
}

/// The buffers of `mesh_assemble` for a frame whose entries are tick answers or views, or the text of a decline.
#[pyfunction]
#[pyo3(signature = (entries, patch_ids, offset, law, reports, digest=true, blender_buffers=false, frame=None))]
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
    frame: Option<Bound<'py, PyAny>>,
) -> PyResult<Bound<'py, PyAny>> {
    let read = || -> Result<(Vec<Entry<'py>>, Vec<i64>, f64, Law), Decline> {
        let law = law_of(law)?;
        let expected = frame_of(frame.as_ref())?;
        let data = items(entries, "entries")?.into_iter().map(|item| Entry::read(item, expected.is_some())).collect::<Result<Vec<_>, Decline>>()?;
        check_tags(data.iter().filter_map(|entry| entry.kept().map(|kept| kept.tag.as_ref())), expected.as_ref())?;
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
    let views = match data.iter().map(Entry::view).collect::<Result<Vec<&[u8]>, Decline>>() {
        Ok(found) => found,
        Err(reason) => return declined(py, reason),
    };
    assembled_answer(py, &views, &ids, offset, &law, reports, digest, blender_buffers)
}
