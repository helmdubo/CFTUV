//! Blender numbers the closing edge of each polygon first. Above the small-mesh
//! threshold, this order is stable within each bucket of the smaller endpoint.
use std::collections::HashMap;

use super::Layout;

#[derive(Debug, PartialEq)]
pub struct EdgeBuffers {
    pub vertices: Vec<[i32; 2]>,
    pub corners: Vec<i32>,
    pub seams: Vec<u8>,
    pub marked: usize,
}

fn bucket_mask(faces: usize, blender_threads: usize) -> usize {
    if faces < 1000 {
        return 0;
    }
    match blender_threads {
        0 | 1 => 0,
        2 | 3 => 1,
        4..=7 => 3,
        _ => 7,
    }
}

impl Layout {
    /// Order depends on the Blender process, never on the number of workers evaluating the request.
    pub fn edge_buffers(&self, vertex_count: usize, blender_threads: usize) -> Result<EdgeBuffers, String> {
        let loops = self.face_vertices.len();
        let faces = self.face_starts.len();
        if faces != self.face_domain.len() || (faces == 0 && loops != 0) || self.face_starts.first().is_some_and(|&i| i != 0) {
            return Err("FRAME_FACE_OFFSETS_INVALID".into());
        }
        if i32::try_from(loops).is_err() || i32::try_from(vertex_count).is_err() {
            return Err("FRAME_INDEX_OVERFLOW".into());
        }
        let mask = bucket_mask(faces, blender_threads);
        let mut counts = [0usize; 8];
        let mut ids = HashMap::with_capacity(loops);
        let mut vertices = Vec::with_capacity(loops);
        let mut corners = vec![0; loops];
        for (i, &start) in self.face_starts.iter().enumerate() {
            let start = start as usize;
            let end = self.face_starts.get(i + 1).copied().unwrap_or(loops as i32) as usize;
            if end > loops || end.saturating_sub(start) < 3 {
                return Err(format!("FRAME_FACE_OFFSETS_INVALID:{i}"));
            }
            let mut previous = end - 1;
            for current in start..end {
                let a = self.face_vertices[previous];
                let b = self.face_vertices[current];
                let pair = [a.min(b), a.max(b)];
                if pair[0] < 0 || pair[1] as usize >= vertex_count || a == b {
                    return Err(format!("FRAME_EDGE_INVALID:{i}:{a}:{b}"));
                }
                let id = ids.entry(pair).or_insert_with(|| {
                    let ordinal = vertices.len() as i32;
                    vertices.push(pair);
                    counts[pair[0] as usize & mask] += 1;
                    ordinal
                });
                corners[previous] = *id;
                previous = current;
            }
        }
        let mut seams = vec![0; vertices.len()];
        let mut marked = 0;
        for pair in &self.seams {
            // A requested edge can be missing. The writer names that difference in the receipt.
            if let Some(&i) = ids.get(pair) {
                let slot = &mut seams[i as usize];
                marked += usize::from(*slot == 0);
                *slot = 1;
            }
        }
        drop(ids);
        if mask != 0 {
            let mut offsets = [0; 8];
            for i in 1..=mask {
                offsets[i] = offsets[i - 1] + counts[i - 1];
            }
            let mut ordered = vec![[0, 0]; vertices.len()];
            let mut flags = vec![0; vertices.len()];
            let mut remap = Vec::with_capacity(vertices.len());
            for (pair, flag) in vertices.into_iter().zip(seams) {
                let next = &mut offsets[pair[0] as usize & mask];
                ordered[*next] = pair;
                flags[*next] = flag;
                remap.push(*next as i32);
                *next += 1;
            }
            for id in &mut corners {
                *id = remap[*id as usize];
            }
            vertices = ordered;
            seams = flags;
        }
        Ok(EdgeBuffers { vertices, corners, seams, marked })
    }
}
