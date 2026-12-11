//! COMPOSITE_SPLICE_NATIVE_V1: the composite sample of the stream tick (`cftuv/envelope_width_composite.py`) over the VIEW_BYTES_V1 of its group domains.
//!
//! * `mesh_splice_weld(views, rebases, alpha, offset, law)`: `weld_vertices` over the group views at the width of the tick - a served domain's view moved by
//!   its certificate first (`rebased_view`), a recomputed one as it is - for `_weld_into` and `_splice_group`;
//! * `mesh_splice_rebuilt(views, rebases, alpha, mappings, patch_ids)`: what `_splice_faces` and `_splice_seams` read from the views of the domains whose
//!   layout is rebuilt - face sizes, corners in the new numbering, view owners, view seams in the new numbering and the fold seams (`cross_domain_seams`).
//!
//! The oracle is the host's Python path on the same views (`rebased_view`, `weld_vertices`, the face and seam loops): the same binary64 operations in the
//! same order (`p + s * dt`, `uv + (l - uv) * (dt / alpha)`; Rust never contracts to FMA), a zero `dt` leaves the view as it is (bits, `-0.0` included).
//! What the port would not repeat exactly it declines by a text and the Python path answers: bytes that are not VIEW_BYTES_V1, slopes that are not one per
//! vertex or loop (numpy would broadcast or raise), a number that is not finite, a local vertex outside its mapping, a negative mesh vertex, an owner
//! outside `int32`.

use pyo3::prelude::*;
use pyo3::types::{PyBytes, PyTuple};

use cftuv_session::frame_mesh::{parse_view, rebase, rebuild, weld, weld_domains, ParsedView, Rebuilt};
use crate::frame_mesh::{frame_of, Entry};
use crate::mesh_assembly::{bytes_of, declined, exact_float, items, law_of, Decline};
use crate::tick_frame::check_group;

fn f64s(data: &[u8], what: &str) -> Result<Vec<f64>, Decline> {
    if data.len() % 8 != 0 {
        return Err(format!("the {what} are not whole float64 numbers"));
    }
    Ok(data.chunks_exact(8).map(|chunk| f64::from_le_bytes(chunk.try_into().unwrap())).collect())
}

/// The views and their rebases: `None` - the view as it is, `(position slopes, loop slopes, certificate alpha)` - moved to the tick. A view is
/// VIEW_BYTES_V1 or a kept tick answer (TICK_ANSWERS_KEPT_V1, its view read in place), whose width must be the one the view is taken at: the
/// certificate's for a moved view, the tick's for one as it is; its laws the frame's (`frame`, required with kept answers), the recomputed ones
/// of one frame (`tick_frame::check_group`: a stale answer is a named decline, never spliced). Raw tick bytes carry no tag: `UNTAGGED`.
#[allow(clippy::type_complexity)]
fn read_group<'py>(
    views: &Bound<'py, PyAny>,
    rebases: &Bound<'py, PyAny>,
    alpha: &Bound<'py, PyAny>,
    frame: Option<&Bound<'py, PyAny>>,
) -> Result<(Vec<Entry<'py>>, Vec<Option<(Bound<'py, PyBytes>, Bound<'py, PyBytes>, f64)>>, f64), Decline> {
    let expected = frame_of(frame)?;
    // the splice is always a frame's: raw tick bytes carry no tag and are declined with or without a frame (`UNTAGGED`)
    let data = items(views, "views")?
        .into_iter()
        .map(|item| {
            let bytes = item.cast::<PyBytes>().is_ok();
            Entry::read(item, true).map_err(|reason| if bytes { reason } else { "a view is neither bytes nor a kept tick answer (it travels as an object)".to_string() })
        })
        .collect::<Result<Vec<_>, Decline>>()?;
    let mut moves = Vec::with_capacity(data.len());
    for item in items(rebases, "rebases")? {
        if item.is_none() {
            moves.push(None);
            continue;
        }
        let parts = items(&item, "a rebase")?;
        if parts.len() != 3 {
            return Err("a rebase is not (position slopes, loop slopes, alpha)".to_string());
        }
        let slopes = |at: usize| parts[at].clone().cast_into::<PyBytes>().map_err(|_| "the slopes of a rebase are not bytes".to_string());
        moves.push(Some((slopes(0)?, slopes(1)?, exact_float(&parts[2], "the alpha of a certificate")?)));
    }
    if moves.len() != data.len() {
        return Err("one rebase per view is expected".to_string());
    }
    let alpha = exact_float(alpha, "the alpha of the tick")?;
    if alpha <= 0.0 {
        return Err("the alpha of the tick is not positive".to_string());
    }
    let kept = data.iter().zip(&moves).filter_map(|(entry, step)| {
        entry.kept().map(|kept| (kept.tag.as_ref(), step.as_ref().map_or(alpha, |(_, _, at)| *at), step.is_none()))
    });
    check_group(kept, expected.as_ref(), alpha)?;
    Ok((data, moves, alpha))
}

/// The parsed views of the group at the width of the tick (a tick answer's view read in place).
fn moved_views<'a>(slices: &[&'a [u8]], moves: &[Option<(&'a [u8], &'a [u8], f64)>], alpha: f64) -> Result<Vec<ParsedView<'a>>, Decline> {
    let mut parsed = Vec::with_capacity(slices.len());
    for (view, step) in slices.iter().zip(moves) {
        let mut view = parse_view(view)?;
        if let Some((positions, loops, at)) = step {
            if alpha != *at {
                let positions = f64s(positions, "position slopes")?;
                if positions.len() != 3 * view.positions.len() {
                    return Err("the position slopes are not one per vertex".to_string());
                }
                let loops = f64s(loops, "loop slopes")?;
                rebase(&mut view, &positions, &loops, *at, alpha)?;
            }
        }
        parsed.push(view);
    }
    Ok(parsed)
}

/// The views of the group read in place (a kept answer's as it was located where it was kept) and the slopes of their rebases.
#[allow(clippy::type_complexity)]
fn borrowed<'a>(data: &'a [Entry<'_>], moves: &'a [Option<(Bound<'_, PyBytes>, Bound<'_, PyBytes>, f64)>]) -> Result<(Vec<&'a [u8]>, Vec<Option<(&'a [u8], &'a [u8], f64)>>), Decline> {
    Ok((
        data.iter().map(Entry::view).collect::<Result<Vec<_>, Decline>>()?,
        moves.iter().map(|step| step.as_ref().map(|(positions, loops, at)| (positions.as_bytes(), loops.as_bytes(), *at))).collect(),
    ))
}

/// `(positions f64x3, index u32 (the local vertices of every domain in turn), vertex counts, partners, pairs of `WALL_NODE_MEAN_LEVEL_V1`)` of the weld of the group, or the text of a decline.
/// `frame` - the frame's `(width text, uv policy, topology law, lift law, decal offset)`, required with kept answers (`tick_frame::check_group`).
#[pyfunction]
#[pyo3(signature = (views, rebases, alpha, offset, law, frame=None))]
pub fn mesh_splice_weld<'py>(
    py: Python<'py>,
    views: &Bound<'py, PyAny>,
    rebases: &Bound<'py, PyAny>,
    alpha: &Bound<'py, PyAny>,
    offset: &Bound<'py, PyAny>,
    law: &Bound<'py, PyAny>,
    frame: Option<Bound<'py, PyAny>>,
) -> PyResult<Bound<'py, PyAny>> {
    let read = || -> Result<_, Decline> {
        let law = law_of(law)?;
        let (data, moves, alpha) = read_group(views, rebases, alpha, frame.as_ref())?;
        Ok((data, moves, alpha, exact_float(offset, "the offset")?, law))
    };
    let (data, moves, alpha, offset, law) = match read() {
        Ok(found) => found,
        Err(reason) => return declined(py, reason),
    };
    let (slices, steps) = match borrowed(&data, &moves) {
        Ok(found) => found,
        Err(reason) => return declined(py, reason),
    };
    let computed = py.detach(|| -> Result<_, Decline> {
        let parsed = moved_views(&slices, &steps, alpha)?;
        let answer = weld(&weld_domains(&parsed), offset, &law);
        if answer.positions.iter().flatten().any(|value| !value.is_finite()) {
            return Err("a welded position is not finite".to_string());
        }
        Ok(answer)
    });
    let answer = match computed {
        Ok(found) => found,
        Err(reason) => return declined(py, reason),
    };
    let flat: Vec<f64> = answer.positions.iter().flatten().copied().collect();
    let positions = bytes_of(py, flat.into_iter(), f64::to_le_bytes)?;
    let numbers: Vec<u32> = answer.index.iter().flatten().map(|item| *item as u32).collect();
    let index = bytes_of(py, numbers.into_iter(), u32::to_le_bytes)?;
    let counts = PyTuple::new(py, answer.index.iter().map(|mapping| mapping.len()))?;
    let partners = PyTuple::new(py, answer.partners.iter().copied())?;
    let means = PyTuple::new(py, answer.means.iter().copied())?;
    Ok(PyTuple::new(py, [positions.into_any(), index.into_any(), counts.into_any(), partners.into_any(), means.into_any()])?.into_any())
}

/// `(face counts, face sizes i64, corners i64, view owners i64, view seams i64x2, fold seams i64x2)` of the rebuilt domains, or the text of a decline;
/// `frame` as `mesh_splice_weld`'s.
#[pyfunction]
#[pyo3(signature = (views, rebases, alpha, mappings, patch_ids, frame=None))]
pub fn mesh_splice_rebuilt<'py>(
    py: Python<'py>,
    views: &Bound<'py, PyAny>,
    rebases: &Bound<'py, PyAny>,
    alpha: &Bound<'py, PyAny>,
    mappings: &Bound<'py, PyAny>,
    patch_ids: &Bound<'py, PyAny>,
    frame: Option<Bound<'py, PyAny>>,
) -> PyResult<Bound<'py, PyAny>> {
    let read = || -> Result<_, Decline> {
        let (data, moves, alpha) = read_group(views, rebases, alpha, frame.as_ref())?;
        let mut maps = Vec::with_capacity(data.len());
        for item in items(mappings, "mappings")? {
            let bytes = item.cast_into::<PyBytes>().map_err(|_| "a mapping is not bytes".to_string())?;
            let raw = bytes.as_bytes();
            if raw.len() % 8 != 0 {
                return Err("a mapping is not whole int64 numbers".to_string());
            }
            let values: Vec<i64> = raw.chunks_exact(8).map(|chunk| i64::from_le_bytes(chunk.try_into().unwrap())).collect();
            if values.iter().any(|value| *value < 0) {
                return Err("a mapping holds a negative mesh vertex".to_string());
            }
            maps.push(values);
        }
        let mut ids = Vec::new();
        for item in items(patch_ids, "patch_ids")? {
            if !item.is_exact_instance_of::<pyo3::types::PyInt>() {
                return Err("a patch id is not an exact int".to_string());
            }
            ids.push(item.extract::<i64>().map_err(|_| "a patch id is outside i64".to_string())?);
        }
        if maps.len() != data.len() || ids.len() != data.len() {
            return Err("one mapping and one patch id per view are expected".to_string());
        }
        Ok((data, moves, alpha, maps, ids))
    };
    let (data, moves, alpha, maps, ids) = match read() {
        Ok(found) => found,
        Err(reason) => return declined(py, reason),
    };
    let (slices, steps) = match borrowed(&data, &moves) {
        Ok(found) => found,
        Err(reason) => return declined(py, reason),
    };
    let computed = py.detach(|| -> Result<Rebuilt, Decline> { rebuild(&moved_views(&slices, &steps, alpha)?, &maps, &ids) });
    let found = match computed {
        Ok(found) => found,
        Err(reason) => return declined(py, reason),
    };
    let parts = [
        PyTuple::new(py, found.face_counts.iter().copied())?.into_any(),
        bytes_of(py, found.sizes.iter().copied(), i64::to_le_bytes)?.into_any(),
        bytes_of(py, found.corners.iter().copied(), i64::to_le_bytes)?.into_any(),
        bytes_of(py, found.owners.iter().copied(), i64::to_le_bytes)?.into_any(),
        bytes_of(py, found.seams.iter().copied(), i64::to_le_bytes)?.into_any(),
        bytes_of(py, found.folds.iter().copied(), i64::to_le_bytes)?.into_any(),
    ];
    Ok(PyTuple::new(py, parts)?.into_any())
}
