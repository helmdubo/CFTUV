//! Optional display projection of a verified frame. The exact model, domain origins,
//! verification ledger and the next COMMIT always use the original geometry.
use super::Frame;
use crate::frame_mesh::{half_edges, off_plane, FrameSample, Layout};
use crate::frame_model::PreviewFrame;
use cftuv_tick::rim::{reduce_turns, Mesh};
use std::collections::{BTreeMap, HashMap, HashSet};
use std::sync::Arc;

mod section_uv;
mod turn_uv;

#[derive(Default)]
pub struct Turns {
    /// Patch -> original junction vertex -> preferred contact direction.
    pub corners: HashMap<i64, HashMap<usize, [f64; 3]>>,
    /// Virtual midpoints of active rails split between two junctions.
    pub sections: HashSet<usize>,
}

impl Turns {
    fn is_empty(&self) -> bool {
        self.corners.is_empty() && self.sections.is_empty()
    }
}
type Anchors = HashMap<(i64, usize), [f64; 3]>;

impl Frame {
    /// Bind only the cold frame, before it is shared with the worker pool.
    pub fn bind_turns(frame: &mut Arc<Self>, turns: Turns) -> Result<(), String> {
        if !turns.is_empty() {
            let f = Arc::get_mut(frame)
                .filter(|f| f.event == 0)
                .ok_or("BEVEL_TURNS_REQUIRE_COLD")?;
            Arc::make_mut(&mut f.playback).turns = Arc::new(turns);
        }
        Ok(())
    }
}

fn anchors(frame: &Frame) -> Result<(Anchors, HashSet<usize>), String> {
    let mut sections = HashSet::new();
    let mut ids = Anchors::new();
    if frame.playback.turns.is_empty() {
        return Ok((ids, sections));
    }
    let prefix = format!(
        "location:src:host-vertex:{}:",
        frame.session().source_revision()
    );
    for d in &frame.model.base.domains {
        let set = frame.playback.turns.corners.get(&d.patch_id);
        if set.is_none() && frame.playback.turns.sections.is_empty() {
            continue;
        }
        let view =
            crate::frame_mesh::parse_view(d.origin.view.as_deref().ok_or("BEVEL_TURN_VIEW")?)?;
        for (&r, &global) in view.refs.iter().zip(&d.vertices) {
            let Some(index) = r.checked_sub(1) else {
                continue;
            };
            let Some(id) = view.texts[index as usize]
                .strip_prefix(&prefix)
                .and_then(|v| v.parse::<usize>().ok())
            else {
                continue;
            };
            if frame.playback.turns.sections.contains(&id) {
                sections.insert(global);
            }
            if let Some(&direction) = set.and_then(|s| s.get(&id)) {
                ids.insert((d.patch_id, global), direction);
            }
        }
    }
    Ok((ids, sections))
}

#[derive(Default)]
pub struct Display {
    pub sample: Option<Arc<FrameSample>>,
    pub gather: Option<Arc<Gather>>,
    pub kept: BTreeMap<String, usize>,
    pub removed: usize,
    pub turns: usize,
    pub rim_enabled: bool,
    pub digest: String,
}

pub struct Gather {
    vertices: Vec<usize>,
    corners: Vec<usize>,
    joins: Vec<turn_uv::Join>,
    sections: Vec<section_uv::Arm>,
}

impl Gather {
    /// Until the next exact layout arrives, the pointer moves only the visible corners.
    pub fn preview(&self, frame: &mut PreviewFrame) -> Result<(), String> {
        if frame.positions.is_empty() && frame.uvs.is_empty() {
            return Ok(());
        }
        let positions = gather::<3>(&frame.positions, &self.vertices)?;
        let mut uvs = gather::<2>(&frame.uvs, &self.corners)?;
        turn_uv::apply(&self.joins, uvs.as_chunks_mut::<2>().0);
        section_uv::apply(&self.sections, uvs.as_chunks_mut::<2>().0);
        frame.positions = positions;
        frame.uvs = uvs;
        Ok(())
    }
}

fn gather<const N: usize>(input: &[f32], ids: &[usize]) -> Result<Vec<f32>, String> {
    let mut out = Vec::with_capacity(ids.len() * N);
    for &id in ids {
        let start = id * N;
        out.extend_from_slice(
            input
                .get(start..start + N)
                .ok_or("RIM_PREVIEW_LAYOUT_MISMATCH")?,
        );
    }
    Ok(out)
}

pub fn project(frame: &Frame, mode: Option<&str>) -> Result<Option<Display>, String> {
    let rim_enabled = !matches!(mode, None | Some("OFF"));
    if !rim_enabled && frame.playback.turns.is_empty() {
        return Ok(None);
    }
    let limits = match mode {
        None | Some("OFF") => [0., 0.],
        Some("STRICT") => [0.005, 0.00390625],
        Some("MODERATE") => [0.02, 0.01],
        Some("STRONG") => [0.05, 0.01],
        Some("LIMIT") => [0.2, 0.1],
        _ => return Err("INPUT:RIM_MODE".into()),
    };
    frame.session().check()?;
    let base = &frame.model.base;
    if frame.has_bevel() || (rim_enabled && base.receipt.is_none()) {
        return Err("INPUT:RIM_REQUIRES_EXACT_STRIP".into());
    }
    let (corners, stations) = anchors(frame)?;
    if !rim_enabled && corners.is_empty() && stations.is_empty() {
        return Ok(None);
    }
    let layout = &base.layout;
    let mut faces = Vec::with_capacity(layout.face_starts.len());
    let mut uvs = Vec::with_capacity(faces.capacity());
    // Measure exactly the single-precision geometry and UV that Blender would receive.
    let host = |x: f64| x as f32 as f64;
    for (i, &start) in layout.face_starts.iter().enumerate() {
        let end = layout
            .face_starts
            .get(i + 1)
            .map_or(layout.face_vertices.len(), |&n| n as usize);
        let range = start as usize..end;
        faces.push(
            layout.face_vertices[range.clone()]
                .iter()
                .map(|&v| v as usize)
                .collect(),
        );
        uvs.push(base.uvs[range].iter().map(|v| v.map(host)).collect());
    }
    let mesh = Mesh {
        w: base.alpha,
        v: base.positions.iter().map(|v| v.map(host)).collect(),
        f: faces,
        uv: uvs,
        seams: layout.seams.iter().map(|e| e.map(|v| v as usize)).collect(),
        domains: layout.face_domain.iter().map(|&i| i as i64).collect(),
        owners: base.face_owner.clone(),
    };
    let records = base
        .domains
        .iter()
        .filter(|d| d.wall_splits.is_empty() && d.alpha == base.alpha)
        .filter_map(|d| Some((d.patch_id, d.origin.commit_records.as_ref()?)))
        .collect::<Vec<_>>();
    let mut reduced = reduce_turns(
        mesh,
        &records,
        rim_enabled.then_some(limits),
        &corners.keys().copied().collect(),
    )?;
    let joins = turn_uv::plan(&mut reduced.mesh, &reduced.vertex_map, &corners);
    let sections = section_uv::plan(&mut reduced.mesh, &reduced.vertex_map, &stations, &corners);
    let mut result = Display {
        removed: reduced.removed,
        turns: reduced.turns,
        rim_enabled,
        kept: reduced.kept,
        ..Default::default()
    };
    if result.removed == 0 {
        if joins.is_empty() && sections.is_empty() {
            return Ok(Some(result));
        }
        // A direct triangle can already exist without any vertex reduction.
        reduced.vertex_map = (0..base.positions.len()).collect();
        reduced.loop_map = (0..base.uvs.len()).collect();
    }
    let mesh = reduced.mesh;
    let mut sample = base.as_ref().clone();
    let mut vertices = vec![None; base.positions.len()];
    for (index, &old) in reduced.vertex_map.iter().enumerate() {
        vertices[old] = Some(index);
    }
    sample.positions = reduced
        .vertex_map
        .iter()
        .map(|&i| base.positions[i])
        .collect();
    sample.uvs = reduced.loop_map.iter().map(|&i| base.uvs[i]).collect();
    turn_uv::apply(&joins, &mut sample.uvs);
    section_uv::apply(&sections, &mut sample.uvs);
    sample.face_owner = mesh.owners;
    let mut layout = Layout {
        face_starts: Vec::with_capacity(mesh.f.len()),
        face_vertices: Vec::with_capacity(sample.uvs.len()),
        face_domain: mesh.domains.iter().map(|&i| i as i32).collect(),
        seams: mesh.seams.iter().map(|e| e.map(|v| v as i32)).collect(),
    };
    let mut counts = HashMap::<i64, usize>::new();
    let mut rings = Vec::with_capacity(mesh.f.len());
    for (face, &domain) in mesh.f.iter().zip(&mesh.domains) {
        layout.face_starts.push(layout.face_vertices.len() as i32);
        layout.face_vertices.extend(face.iter().map(|&v| v as i32));
        *counts.entry(domain).or_default() += face.len();
        rings.push(face.iter().map(|&v| v as i64).collect::<Vec<_>>());
    }
    if layout.face_vertices.len() != sample.uvs.len()
        || sample.positions.len() + result.removed != base.positions.len()
    {
        return Err("RIM_COLUMN_COUNT".into());
    }
    result.digest = layout.digest(sample.positions.len());
    sample.layout = Arc::new(layout);
    let mut local = Vec::new();
    let mut cursor = 0;
    for d in &mut sample.domains {
        let mut index = Vec::with_capacity(d.vertices.len());
        let mut map = Vec::with_capacity(d.vertices.len());
        for &v in &d.vertices {
            map.push(vertices[v].map(|next| {
                index.push(next);
                index.len() - 1
            }));
        }
        local.push(map);
        d.vertices = index;
        d.loop_start = cursor;
        let n = counts.remove(&d.patch_id).unwrap_or(0);
        if n != d.loop_count {
            d.token.push_str(&format!(":rim:{}", result.digest));
        }
        d.loop_count = n;
        cursor += n;
    }
    if cursor != sample.uvs.len() {
        return Err("RIM_DOMAIN_LAYOUT".into());
    }
    for (a, u, b, v) in &mut sample.means {
        *u = local[*a][*u].ok_or("RIM_WELD_ANCHOR")?;
        *v = local[*b][*v].ok_or("RIM_WELD_ANCHOR")?;
    }
    if let Some(receipt) = sample.receipt.as_mut() {
        let receipt = Arc::make_mut(receipt);
        receipt.reports.1 = off_plane(&sample.positions, &rings)?;
        if half_edges(&rings) != receipt.reports.2 {
            return Err("RIM_WINDING_CONFLICT".into());
        }
    }
    result.sample = Some(Arc::new(sample));
    result.gather = Some(Arc::new(Gather {
        vertices: reduced.vertex_map,
        corners: reduced.loop_map,
        joins,
        sections,
    }));
    frame.session().check()?;
    Ok(Some(result))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn motion_uses_the_same_vertex_and_corner_maps_as_the_display() {
        let map = Gather {
            vertices: vec![0, 2],
            corners: vec![4, 0, 3],
            joins: Vec::new(),
            sections: Vec::new(),
        };
        let mut frame = PreviewFrame {
            positions: (0..9).map(|i| i as f32).collect(),
            uvs: (0..10).map(|i| i as f32).collect(),
            ..Default::default()
        };
        map.preview(&mut frame).unwrap();
        assert_eq!(frame.positions, [0., 1., 2., 6., 7., 8.]);
        assert_eq!(frame.uvs, [8., 9., 0., 1., 6., 7.]);
        assert_eq!(
            map.preview(&mut frame).unwrap_err(),
            "RIM_PREVIEW_LAYOUT_MISMATCH"
        );
    }
}
