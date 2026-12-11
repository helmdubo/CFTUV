//! The prefix of `_assemble` for a domain on the exact plane at the reference chord (MATERIALIZE_PREFIX_TICK_V1), from the wire and the tick's
//! coverage up to the canonical triangles: `_covered_regions`, `station_chord_vertices`, `resolve_frame` of every item, `Layout`, `exact_mesh`
//! (`cftuv_mesh`, `PLANAR_POLYGONS_V1` as the materializer runs `SILHOUETTE_TOPOLOGY_V1`, `exact_plane` true, no cut), the numbers of
//! `settle_topology` and `canonical_triangles` (the chart's orientation reverses them) - [`exact_prefix`], which a domain clipped onto its source
//! triangles shares (`crate::surface`) - and on the exact plane `lift_vertices` on the plane (`PlaneLiftV1`: `cftuv_silhouette::plane_lift`,
//! [`planar_prefix`]). The source lift, the diagnostics, the fused tail and the answer come after it.
//!
//! An exception of the exact layer and a refusal of the mesh are declines by name: the reference answers the width. A station conflict is the one
//! the reference may answer by withdrawing a junction and building the domain again (`junction_to_withdraw`); the tick does not build that round,
//! so it declines at the width (WITHDRAWN_JUNCTION_RETRY).

use cftuv_clip::faces::Pt;
use cftuv_core::exact::ExactCtx;
use cftuv_core::num::IBig;
use cftuv_core::rat::Rat;
use cftuv_core::sqrt_sum::SqrtSum;
use cftuv_mesh::data::{Face, Law, MeshInput, MeshOutput, Table};
use cftuv_mesh::error::MeshError;
use cftuv_mesh::mesh::{canonical_triangles, exact_mesh};
use cftuv_mesh::tessellate::Faces;
use cftuv_prepared::{MaterializeFacts, PreparedDomainV1};
use cftuv_silhouette::plane_lift::Plane;

use crate::coverage::DomainCoverage;
use crate::covered::{covered_regions, station_chord_vertices, ChordStations, Covered};
use crate::frames::{chord_names, mesh_faces, mesh_runs, mesh_table, resolve_frames, FrameFace, Layout, TableIndex};
use crate::settle::planar_polygon_counters;
use crate::Decline;

/// The decline of a station conflict: the reference withdraws a junction and builds the domain again, the tick does not.
pub const WITHDRAWN_JUNCTION_RETRY: &str = "NOT_PORTED:WITHDRAWN_JUNCTION_RETRY";
/// The prefix of the other declines of the mesh.
pub const MESH_DECLINE: &str = "NOT_PORTED:EXACT_MESH";

/// What the prefix hands to the stages after it.
pub struct Prefix {
    pub covered: Covered,
    pub chords: ChordStations,
    pub frames: Vec<FrameFace>,
    pub layout: Layout,
    /// The coverage region id of every merged face.
    pub face_regions: Vec<String>,
    /// The merged faces as the mesh reads them.
    pub faces: Vec<Face>,
    /// The station table as the mesh reads it (the clip's chord stations read it again).
    pub table: Table,
    pub mesh: MeshOutput,
    /// The numbers of `settle_topology` (the polygons stay the mesh's).
    pub settle_counters: Vec<(String, i64)>,
    /// `canonical_triangles(frame_faces, cycles, budget, chart_cw)`: the triangles of every merged face by keys.
    pub canonical: Vec<Faces>,
}

fn mesh_declined(error: MeshError) -> Decline {
    match error {
        MeshError::StationConflict { .. } => Decline::Unsupported(format!("{WITHDRAWN_JUNCTION_RETRY}: {error:?}").chars().take(300).collect()).at_width(),
        other => Decline::Unsupported(format!("{MESH_DECLINE}: {other:?}").chars().take(300).collect()),
    }
}

/// The prefix of one domain on the exact plane: see the module note. `consumed_piece` is `request.uv_policy_id == UV_DIRECT_STRIP_V1`. The
/// positions are `lift_vertices(points, plane)`: the plane lift of every key of the mesh, in key order.
pub fn planar_prefix(
    ctx: &mut ExactCtx<'_>,
    wire: &PreparedDomainV1<impl Sized>,
    facts: &MaterializeFacts,
    coverage: &DomainCoverage,
    chart_cw: bool,
    consumed_piece: bool,
) -> Result<(Prefix, Vec<[f64; 3]>), Decline> {
    let prefix = exact_prefix(ctx, wire, facts, coverage, chart_cw, consumed_piece)?;
    let frame = &wire.frame;
    let Some(plane) = Plane::new(frame.origin.clone(), frame.basis_a.clone(), frame.basis_b.clone(), &Rat::from_int(IBig::from(facts.stations.table.scale))) else {
        return Err(Decline::Unsupported(format!("{MESH_DECLINE}: a zero lattice scale")));
    };
    let mut positions = Vec::with_capacity(prefix.mesh.keys.len());
    for key in &prefix.mesh.keys {
        let (x, y) = &prefix.faces[key.first.0 as usize].points[key.first.1 as usize];
        match plane.lift(x, y) {
            Some(position) => positions.push(position),
            None => return Err(Decline::Unsupported(format!("{MESH_DECLINE}: the plane lift of {} has no binary64", key.name))),
        }
    }
    Ok((prefix, positions))
}

/// The prefix without the lift of its vertices: what a domain on the exact plane and a domain clipped onto its source triangles share
/// (`exact_mesh` runs on the exact plane for both, `_assemble`'s `_on_exact_plane(admission) or clipped`).
pub fn exact_prefix(
    ctx: &mut ExactCtx<'_>,
    wire: &PreparedDomainV1<impl Sized>,
    facts: &MaterializeFacts,
    coverage: &DomainCoverage,
    chart_cw: bool,
    consumed_piece: bool,
) -> Result<Prefix, Decline> {
    let table = &facts.stations.table;
    let mut covered = covered_regions(ctx, &wire.regions, &coverage.regions, &facts.stations.spans)?;
    let region_ids: Vec<&str> = wire.regions.iter().map(|region| region.region_id.as_str()).collect();
    let chords = station_chord_vertices(facts.chords.as_ref(), table, &region_ids, &mut covered.items, &mut *ctx.products)?;
    let index = TableIndex::new(table);
    let runs = mesh_runs(table);
    let frames = resolve_frames(ctx, &index, &runs, &region_ids, &covered.items, &covered.source_keys)?;
    let layout = Layout::new(&frames);
    let faces = mesh_faces(&covered.items, &frames, &layout, &runs);
    let face_regions: Vec<String> = covered.items.iter().map(|item| region_ids[item.region].to_owned()).collect();
    let native_table = mesh_table(table);
    let names = chord_names(&chords, &region_ids);
    let input = MeshInput {
        faces: &faces,
        region_ids: &face_regions,
        table: &native_table,
        chords: &names,
        lattice_alpha: &coverage.lattice_alpha,
        chart_cw,
        law: Law::PlanarPolygons,
        exact_plane: true,
        consumed_piece,
    };
    let mut mesh = MeshOutput::default();
    exact_mesh(ctx, &input, &mut mesh).map_err(mesh_declined)?;
    let settle_counters = planar_polygon_counters(&mesh.tally);
    let contours: Vec<(Vec<u32>, Vec<Pt>)> = mesh
        .cycles
        .iter()
        .zip(&faces)
        .map(|(cycle, face)| (cycle.iter().map(|(key, _)| *key).collect(), cycle.iter().map(|(_, at)| (&face.points[*at as usize].0, &face.points[*at as usize].1)).collect()))
        .collect();
    let areas: Vec<&SqrtSum> = faces.iter().map(|face| &face.area).collect();
    let canonical = canonical_triangles(ctx, &contours, &areas, chart_cw).map_err(mesh_declined)?;
    Ok(Prefix { covered, chords, frames, layout, face_regions, faces, table: native_table, mesh, settle_counters, canonical })
}
