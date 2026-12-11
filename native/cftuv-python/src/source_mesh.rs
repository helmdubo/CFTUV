//! Borrow immutable Python bytes until detach returns. Only decoded host arrays
//! and owned analyzer data may enter the worker pool.
use cftuv_tick::export::metric::MetricFailure;
use cftuv_tick::export::snapshot::analyzer::{analyze_with_classifier, select, InvalidSource, Selection, SourceBuffers};
use pyo3::prelude::*;

pub(crate) type Buffers<'a> = (&'a [u8], &'a [u8], &'a [u8], &'a [u8], &'a [u8], &'a [u8]);

fn column<T>(data: &[u8], read: fn([u8; 4]) -> T) -> Result<Vec<T>, String> {
    let (rows, remainder) = data.as_chunks::<4>();
    if !remainder.is_empty() {
        return Err("SOURCE_BUFFERS_TRUNCATED".into());
    }
    Ok(rows.iter().copied().map(read).collect())
}

pub(crate) fn inputs(
    name: &str,
    data: Buffers<'_>,
    scope: Option<&[i32]>,
    selected: &[i64],
    classify: Option<Py<PyAny>>,
) -> Result<(Selection, String), String> {
    let (xyz, edges, seams, loops, starts, sizes) = data;
    let positions = column(xyz, f32::from_ne_bytes)?;
    let edge_vertices = column(edges, i32::from_ne_bytes)?;
    let loop_vertices = column(loops, i32::from_ne_bytes)?;
    let face_starts = column(starts, i32::from_ne_bytes)?;
    let face_sizes = column(sizes, i32::from_ne_bytes)?;
    let source = SourceBuffers {
        positions: &positions,
        edge_vertices: &edge_vertices,
        edge_seams: seams,
        loop_vertices: &loop_vertices,
        face_starts: &face_starts,
        face_sizes: &face_sizes,
    };
    // The synchronous callback runs on the thread that called from_mesh_v1, before Rayon starts.
    let mut error = None;
    let bundle = analyze_with_classifier(source, name, scope, |missing| {
        let id = missing[0].patch_id;
        let callback = classify.ok_or(InvalidSource::UnprovenLoopClassification(id))?;
        let pending: Vec<_> = missing
            .iter()
            .map(|p| {
                let rows: Vec<_> = p.loops.iter().map(|l| (&l.vert_indices, &l.edge_indices, &l.side_face_indices)).collect();
                (p.patch_id, p.face_indices, rows, p.basis_u, p.basis_v)
            })
            .collect();
        Python::attach(|py| callback.bind(py).call1((pending,))?.extract::<Vec<Vec<usize>>>()).map_err(|failure| {
            error = Some(format!("BLENDER_LOOP_CLASSIFICATION_FAILED:{failure}"));
            InvalidSource::InvalidLoopClassification(id)
        })
    })
    .map_err(|e| error.unwrap_or_else(|| format!("ANALYSIS_SOURCE_INVALID:{e:?}")))?;
    let selection = select(&bundle, selected).map_err(|e| match e {
        MetricFailure::Refused { outcome, detail } => format!("{outcome}: {detail}"),
        MetricFailure::Declined(reason) => reason.reason(),
    })?;
    Ok((selection, bundle.source_revision.digest))
}
