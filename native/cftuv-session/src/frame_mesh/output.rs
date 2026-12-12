//! Flat Blender buffers. A stable layout can be shared between independent published frames.
use std::sync::Arc;

use super::Assembled;
use cftuv_tick::blake2b::blake2b_hex;

#[derive(Debug, PartialEq, Eq)]
pub struct Layout {
    /// One per polygon, without the trailing corner count used in VIEW_BYTES_V1.
    pub face_starts: Vec<i32>,
    pub face_vertices: Vec<i32>,
    pub face_domain: Vec<i32>,
    pub seams: Vec<[i32; 2]>,
}

impl Layout {
    /// The host's layout_digest_of. Owners may change without changing the layout.
    pub fn digest(&self, vertex_count: usize) -> String {
        let mut bytes = format!("{vertex_count}:{}:{}", self.face_vertices.len(), self.face_starts.len()).into_bytes();
        for array in [&self.face_starts[..], &self.face_vertices, &self.face_domain, self.seams.as_flattened()] {
            bytes.reserve(array.len() * 4);
            for value in array {
                bytes.extend_from_slice(&value.to_le_bytes());
            }
        }
        blake2b_hex(&bytes, 16)
    }
}

#[derive(Debug, PartialEq)]
pub struct FrameBuffers {
    pub positions: Vec<f32>,
    pub uvs: Vec<f32>,
    pub face_owner: Vec<i32>,
    pub layout: Arc<Layout>,
}

impl Assembled {
    pub fn layout(&self) -> Layout {
        let mut face_starts = Vec::with_capacity(self.faces.len());
        let mut face_vertices = Vec::with_capacity(self.uvs.len());
        for face in &self.faces {
            face_starts.push(face_vertices.len() as i32);
            face_vertices.extend(face.iter().map(|index| *index as i32));
        }
        Layout {
            face_starts,
            face_vertices,
            face_domain: self.face_domain.iter().map(|x| *x as i32).collect(),
            seams: self.seams.iter().map(|&(a, b)| [a as i32, b as i32]).collect(),
        }
    }

    pub fn frame_buffers(&self) -> FrameBuffers {
        FrameBuffers {
            positions: self.weld.positions.as_flattened().iter().map(|x| *x as f32).collect(),
            uvs: self.uvs.as_flattened().iter().map(|x| *x as f32).collect(),
            face_owner: self.face_owner.iter().map(|x| *x as i32).collect(),
            layout: Arc::new(self.layout()),
        }
    }
}
