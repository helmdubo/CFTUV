//! Borrow immutable Python bytes until detach returns. Only decoded host arrays
//! and owned analyzer data may enter the worker pool.
use cftuv_tick::export::metric::MetricFailure;
use cftuv_tick::export::snapshot::analyzer::{select, select_rails, InvalidSource, Selection, SourceBuffers};
use pyo3::prelude::*;
use sha2::{Digest, Sha256};

use cftuv_analysis::strip_surface::{Section, StripSurface};
use cftuv_session::playback::rim::Turns;

pub(crate) type StripTurns = (Vec<usize>, Vec<Section>);
pub(crate) type FaceRequest = (String, Vec<usize>);
pub(crate) type CoverRetry = (usize, Vec<usize>);
pub(crate) type FaceMetadata = (Vec<i64>, Vec<(usize, Vec<usize>)>, Vec<(usize, usize)>);

fn face_revision(
    source: SourceBuffers<'_>,
    name: &str,
    scope: Option<&[i32]>,
    side: &str,
    cuts: &[usize],
    selected: &[i64],
) -> Result<String, String> {
    let scope = scope.ok_or("BEVEL_SCOPE_MISSING")?;
    let base_side = side.strip_suffix("_STRIP").unwrap_or(side);
    if !matches!(base_side, "BOTH" | "INWARD" | "OUTWARD") || scope.is_empty() || !cuts.windows(2).all(|p| p[0] < p[1]) {
        return Err("BEVEL_SCOPE_INVALID".into());
    }
    let base = source.source_revision(name, None).map_err(|e| format!("ANALYSIS_SOURCE_INVALID:{e:?}"))?;
    let scope = scope.iter().map(i32::to_string).collect::<Vec<_>>().join(",");
    let cuts = cuts.iter().map(usize::to_string).collect::<Vec<_>>().join(",");
    let mut text = format!("{}|BEVEL_FACES_SCOPE_V1|{side}|scope:{scope};cuts:{cuts};", base.digest);
    if base_side != side {
        if !selected.windows(2).all(|p| p[0] < p[1]) {
            return Err("BEVEL_RAILS_INVALID".into());
        }
        let rails = selected.iter().map(i64::to_string).collect::<Vec<_>>().join(",");
        text.push_str(&format!("rails:{rails};"));
    }
    Ok(format!("{:x}", Sha256::digest(text.as_bytes())))
}

pub(crate) type Buffers<'a> = (&'a [u8], &'a [u8], &'a [u8], &'a [u8], &'a [u8], &'a [u8]);

fn column<T>(data: &[u8], read: fn([u8; 4]) -> T) -> Result<Vec<T>, String> {
    let (rows, remainder) = data.as_chunks::<4>();
    if !remainder.is_empty() {
        return Err("SOURCE_BUFFERS_TRUNCATED".into());
    }
    Ok(rows.iter().copied().map(read).collect())
}

type MeshInputs = (Selection, String, Option<FaceMetadata>, Turns, Option<CoverRetry>);

#[allow(clippy::too_many_arguments)]
pub(crate) fn inputs(
    name: &str,
    data: Buffers<'_>,
    scope: Option<&[i32]>,
    selected: &[i64],
    classify: Option<Py<PyAny>>,
    mut face: Option<FaceRequest>,
    strip_turns: Option<StripTurns>,
    mut cover_cuts: Option<Py<PyAny>>,
) -> Result<MeshInputs, String> {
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
    let mut surface = None;
    let explicit_turns = strip_turns.is_some();
    let (opened, sections) = strip_turns.unwrap_or_default();
    if explicit_turns && !face.as_ref().is_some_and(|(side, _)| side == "STRIP_BOUNDARIES") {
        return Err("BEVEL_STRIP_BOUNDARIES_INVALID".into());
    }
    if let Some((side, cuts)) = &face {
        if side == "STRIP_BOUNDARIES" {
            if scope.is_some() || selected.is_empty() || !cuts.windows(2).all(|p| p[0] < p[1])
                || !selected.windows(2).all(|p| p[0] < p[1])
                || selected.iter().any(|&id| id < 0 || cuts.binary_search(&(id as usize)).is_err())
                || (!explicit_turns && selected.len() != cuts.len())
            {
                return Err("BEVEL_STRIP_BOUNDARIES_INVALID".into());
            }
            surface = Some(StripSurface::new(source, cuts, &opened, &sections)?);
        }
    }
    if !face.as_ref().is_some_and(|(side, _)| matches!(side.as_str(), "BOTH" | "BOTH_STRIP")) {
        cover_cuts = None;
    }
    // The synchronous callback runs on the thread that called from_mesh_v1, before Rayon starts.
    let host_face = |id| surface.as_ref().map_or(id, |s| s.original_face(id));
    let host_faces = |faces: &[usize]| {
        if surface.is_none() {
            return faces.to_vec();
        }
        let mut ids: Vec<_> = faces.iter().copied().map(host_face).collect();
        ids.sort_unstable();
        ids.dedup();
        ids
    };
    let active = surface.as_ref().map(|s| s.active_edges(selected)).unwrap_or_default();
    let mut retry = None;
    let (mut bundle, revision) = loop {
        // Each attempt starts with the unmodified mesh. Only the final cuts enter the scoped digest.
        let mut input = source;
        let mut flags;
        let mut revision = None;
        if let Some((side, cuts)) = face.as_ref().filter(|_| surface.is_none()) {
            revision = Some(face_revision(source, name, scope, side, cuts, selected)?);
            flags = seams.to_vec();
            for &id in cuts {
                *flags.get_mut(id).ok_or("BEVEL_CUT_EDGE_UNKNOWN")? = 1;
            }
            input.edge_seams = &flags;
        }
        let mut requested = Vec::new();
        let mut error = None;
        let classifier = |missing: &[cftuv_analysis::Unclassified<'_>]| {
            let id = missing[0].patch_id;
            let callback = classify.as_ref().ok_or(InvalidSource::UnprovenLoopClassification(id))?;
            if cover_cuts.is_some() {
                requested.extend(missing.iter().map(|p| (p.patch_id, p.face_indices.to_vec())));
            }
            let pending: Vec<_> = missing
                .iter()
                .map(|p| {
                    let rows = p.loops.iter().map(|l| match &surface {
                        Some(s) => s.host_loop(l),
                        None => Ok((l.vert_indices.clone(), l.edge_indices.clone(), l.side_face_indices.clone())),
                    }).collect::<Result<Vec<_>, _>>().map_err(|reason| {
                        error = Some(reason.to_owned());
                        InvalidSource::InvalidLoopClassification(p.patch_id)
                    })?;
                    Ok((p.patch_id, host_faces(p.face_indices), rows, p.basis_u, p.basis_v))
                })
                .collect::<Result<_, InvalidSource>>()?;
            Python::attach(|py| callback.bind(py).call1((pending,))?.extract::<Vec<Vec<usize>>>()).map_err(|failure| {
                error = Some(format!("BLENDER_LOOP_CLASSIFICATION_FAILED:{failure}"));
                InvalidSource::InvalidLoopClassification(id)
            })
        };
        let result = match &surface {
            Some(turns) => turns.analyze(name, &active, classifier),
            None => cftuv_analysis::analyze_with_classifier(input, name, scope, classifier),
        };
        // A failed host callback also aborts analysis. Only an actual validation failure
        // of returned depths can authorize the one synchronous passive seam request.
        if let Some(reason) = error {
            return Err(reason);
        }
        match (result, cover_cuts.take(), face.as_mut()) {
            (Ok(bundle), _, _) => break (bundle, revision),
            (Err(e @ InvalidSource::InvalidLoopClassification(patch)), Some(callback), Some((_, cuts))) => {
                let reason = format!("ANALYSIS_SOURCE_INVALID:{e:?}");
                let (_, faces) = requested.into_iter().find(|(id, _)| *id == patch).ok_or_else(|| reason.clone())?;
                let added = Python::attach(|py| callback.bind(py).call1((patch, faces))?.extract::<Vec<usize>>())
                    .map_err(|failure| format!("BEVEL_COVER_VIRTUAL_SEAMS_REFUSED after {reason}: {failure}"))?;
                if added.is_empty() {
                    return Err(reason);
                }
                if !added.windows(2).all(|p| p[0] < p[1]) || added.iter().any(|&id| {
                    id >= seams.len() || cuts.binary_search(&id).is_ok() || selected.contains(&(id as i64))
                }) {
                    return Err(format!("BEVEL_COVER_VIRTUAL_SEAMS_REFUSED after {reason}: invalid passive cuts"));
                }
                cuts.extend_from_slice(&added);
                cuts.sort_unstable();
                retry = Some((patch, added));
            }
            (Err(e), _, _) => return Err(format!("ANALYSIS_SOURCE_INVALID:{e:?}")),
        }
    };
    let mut sources = Vec::new();
    if let Some(digest) = revision {
        bundle.source_revision.digest = digest;
    }
    let chosen = if face.is_some() {
        if face.as_ref().is_some_and(|(side, _)| side == "INWARD") {
            for node in &bundle.patch_graph.nodes {
                for boundary in &node.boundary_loops {
                    sources.extend(boundary.chains.iter().flat_map(|chain| chain.edge_indices.iter().map(|&id| id as i64)));
                }
            }
            sources.sort_unstable();
            sources.dedup();
        } else {
            sources.extend_from_slice(selected);
        }
        if sources.is_empty() {
            return Err("BEVEL_FACES_NO_SOURCE".into());
        }
        sources.as_slice()
    } else {
        selected
    };
    let mut selection = if surface.is_some() {
        select_rails(&bundle, &active)
    } else if face.as_ref().is_some_and(|(side, _)| side.ends_with("_STRIP")) {
        select_rails(&bundle, chosen)
    } else {
        select(&bundle, chosen)
    }
    .map_err(|e| match e {
        MetricFailure::Refused { outcome, detail } => format!("{outcome}: {detail}"),
        MetricFailure::Declined(reason) => reason.reason(),
    })?;
    if let Some(strip) = &surface {
        let mut normals = strip.section_normals(&bundle.patch_surface, &active);
        for patch in &mut selection.patches {
            if let Some(group) = normals.remove(&patch.id) {
                patch.section_normals = group;
            }
        }
    }
    let turns = Turns {
        strip_borders: surface.is_some(),
        corners: cftuv_analysis::strip_surface::turn_uv::preferences(
            &bundle.patch_surface, &opened, &active, source.face_sizes,
        ),
        sections: selection.patches.iter().flat_map(|p| p.section_normals.keys().map(|&id| id as usize)).collect(),
    };
    if !turns.sections.is_empty() {
        for patch in &mut selection.patches {
            patch.section_vertices = patch.vertices.iter()
                .filter_map(|&(id, _)| turns.sections.contains(&(id as usize)).then_some(id))
                .collect();
        }
    }
    let metadata = face.map(|_| {
        let patches = bundle.patch_graph.nodes.into_iter().map(|node| (node.patch_id, host_faces(&node.face_indices))).collect();
        let triangles = bundle.patch_surface.triangles.iter().map(|t| (t.triangle_id, host_face(t.source_face_id))).collect();
        (sources, patches, triangles)
    });
    Ok((selection, bundle.source_revision.digest, metadata, turns, retry))
}
