//! Differential test driver. JSON stays in this example, outside the analysis API.
use cftuv_analysis::SourceBuffers;
use serde::Deserialize;
use serde_json::json;
use std::io;

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Case {
    source_name: String,
    position_bits: Vec<u32>,
    edge_vertices: Vec<i32>,
    edge_seams: Vec<u8>,
    loop_vertices: Vec<i32>,
    face_starts: Vec<i32>,
    face_sizes: Vec<i32>,
    scopes: Vec<Option<Vec<i32>>>,
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let case: Case = serde_json::from_reader(io::stdin().lock())?;
    let positions: Vec<_> = case.position_bits.into_iter().map(f32::from_bits).collect();
    let mesh = SourceBuffers {
        positions: &positions,
        edge_vertices: &case.edge_vertices,
        edge_seams: &case.edge_seams,
        loop_vertices: &case.loop_vertices,
        face_starts: &case.face_starts,
        face_sizes: &case.face_sizes,
    };
    let mut revisions = Vec::with_capacity(case.scopes.len());
    for indices in case.scopes {
        let rev = mesh.source_revision(&case.source_name, indices.as_deref())?;
        revisions.push(json!({"source_name": rev.source_name, "digest": rev.digest}));
    }
    serde_json::to_writer(io::stdout().lock(), &revisions)?;
    Ok(())
}
