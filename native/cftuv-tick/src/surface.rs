//! The materialization of a domain lifted onto its source triangles inside the tick (TICK_SURFACE_ANSWER_V1): `_assemble` of the lean product path
//! for a NEAR_PLANAR or DEVELOPABLE_UNFOLDED domain under the product's lift law (`SOURCE_FACES_CLIPPED_V1`, the clip by source faces), in the
//! reference's order. The exact mesh on the exact plane ([`exact_prefix`]); the lift the wire carries (SURFACE_LIFT_ON_WIRE_V1, bound to the
//! tick's budget here: its own tally and offset normals; the oppositions tolerated at the request's offset, OPPOSITION_FACTS_ON_WIRE_V1, in its
//! counters and its notes); the seam edges, the clip
//! (`cftuv_clip::geometry::clip_geometry`, the chain station plan's inert face pairs, the request's chord) and the chord stations of its new
//! vertices merged into the facts (`cut_domain`); the lift of the vertices (`lift_points` over the points and the corner-snapped ones, then the
//! clip's own lifts); the ears of the emitted pieces (`piece_triangles`) with the canonical triangles, the source lift and the check of the
//! emitted faces ([`lift_at_host`]) with the offset normals following the vertices it moved (`rebind_offset_normals`); then the fused tail,
//! the counters (`plane.counters()` first) and the answer the exact plane has ([`crate::planar::finish`]), with the diagnostics of the
//! certificate the wire renders (SURFACE_NOTES_ON_WIRE_V1) and the offset normals of the batch.
//!
//! The clip runs on every width: the reference's clip memo (`clip_memo`) is a cache of a pure function, so the answer names its label `OFF`.
//! A refusal the reference raises inside `_assemble` (the clip's, a piece without ears) is the domain's refused answer at the width; an outcome
//! the port does not carry is a decline by name.

use std::collections::{HashMap, HashSet};

use cftuv_canon::budget::WorkBudget;
use cftuv_canon::fxhash::FxBuild;
use cftuv_clip::emit::Law as ClipLaw;
use cftuv_clip::error::ClipError;
use cftuv_clip::faces::Pt;
use cftuv_clip::geometry::{clip_geometry, ClipInput};
use cftuv_clip::plane::{Plane as LiftPlane, Triangle};
use cftuv_clip::surface::{lift_points, SurfaceTally};
use cftuv_clip::tessellate::triangulate_exact;
use cftuv_clip::warm::Warm;
use cftuv_core::coverage::Point;
use cftuv_core::pyfloat::rat_to_f64;
use cftuv_core::rat::Rat;
use cftuv_core::sqrt_sum::SqrtSum;
use cftuv_mesh::error::{MeshError, MeshResult};
use cftuv_mesh::stations::{chord_station_values, Chord as EdgeChord, Frame as StationFrame, Value};
use cftuv_prepared::{chart_twice_area, MaterializeFacts, PreparedDomainV1, SurfaceFacts, SurfaceNotes, SurfaceTriangle};

use crate::buffers::{AlphaInterval, DomainTickBuffers};
use crate::certificate_surface::SideCuts;
use crate::coverage::DomainCoverage;
use crate::covered::format_g6;
use crate::diagnostics::surface_diagnostics;
use crate::keys::{Key, KeyTable};
use crate::opposition::Judged;
use crate::planar::{chart_cw, check_source_normal, finish, host_positions, Certify, Chord, Exact, NormalTable, Run, Stage};
use crate::prefix::{exact_prefix, Prefix};
use crate::source::{lift_at_host, mesh_keys, HostLift};
use crate::Decline;

/// The prefix of the declines of this module.
pub const SURFACE_DECLINE: &str = "NOT_PORTED:SURFACE_ANSWER";
/// `clip_memo.OFF`: the label of a clip computed without the memo.
pub const CLIP_MEMO_OFF: &str = "OFF";
/// `MaterializationOutcome.TESSELLATION_DID_NOT_CLOSE`: an emitted piece without ears (`piece_triangles`).
pub const TESSELLATION_DID_NOT_CLOSE: &str = "TESSELLATION_DID_NOT_CLOSE";
/// `lift_surface.LOCATIONS` .. `EXACT_TIES`: the tally of the bound lift, in its dictionary's order.
pub const TALLY_COUNTERS: [&str; 7] = [
    "MATERIALIZE_SURFACE_LIFT_LOCATIONS",
    "MATERIALIZE_SURFACE_LIFT_CANDIDATE_TRIANGLES",
    "MATERIALIZE_SURFACE_LIFT_PREDICATES",
    "MATERIALIZE_SURFACE_LIFT_ON_EDGE_POINTS",
    "MATERIALIZE_SURFACE_LIFT_EXTRAPOLATED_POINTS",
    "MATERIALIZE_SURFACE_LIFT_CONTINUATION_AMBIGUOUS_CANDIDATES",
    "MATERIALIZE_SURFACE_LIFT_CONTINUATION_EXACT_TIES",
];
/// `lift_surface.TRIANGLES`, `DEGENERATE`, `COLLAPSED`, `CHART_SNAPPED`: the numbers of the lift itself.
pub const LIFT_COUNTERS: [&str; 4] = [
    "MATERIALIZE_SURFACE_LIFT_TRIANGLES",
    "MATERIALIZE_SURFACE_LIFT_DEGENERATE_PROJECTIONS",
    "MATERIALIZE_SURFACE_LIFT_COLLAPSED_BY_SNAPPING",
    "MATERIALIZE_SURFACE_LIFT_CHART_VERTICES_SNAPPED",
];
/// `offset_normal.OPPOSITION_TOLERATED`, `OPPOSITION_WORST_DEPTH` (`opposition_totals`).
pub const OPPOSITION_COUNTERS: [&str; 2] = crate::opposition::COUNTERS;

fn decline(text: impl std::fmt::Display) -> Decline {
    Decline::Unsupported(format!("{SURFACE_DECLINE}: {text}").chars().take(300).collect())
}

fn declined<T>(text: impl std::fmt::Display) -> Result<T, Decline> {
    Err(decline(text))
}

/// What the surface path answers: the materialized domain, or the refusal the reference raises inside `_assemble` (`_refusal(outcome, detail)`).
pub enum Surfaced {
    Answer(DomainTickBuffers),
    Refused(&'static str, String),
}

/// `LiftTriangleV1` of a wire triangle: the derived fields are functions of the chart (`twice_area`, `box` outward-rounded by one step).
fn lift_triangle(triangle: &SurfaceTriangle) -> Result<Triangle, Decline> {
    let float = |value: &Rat| rat_to_f64(value).or_else(|_| declined(format!("the chart of the triangle {} has no binary64", triangle.name)));
    let pick = |axis: usize, lower: bool| -> &Rat {
        let mut found = if axis == 0 { &triangle.chart[0].0 } else { &triangle.chart[0].1 };
        for point in &triangle.chart[1..] {
            let value = if axis == 0 { &point.0 } else { &point.1 };
            let sign = value.sub(found).signum();
            if (lower && sign < 0) || (!lower && sign > 0) {
                found = value;
            }
        }
        found
    };
    let bbox = [float(pick(0, true))?.next_down(), float(pick(0, false))?.next_up(), float(pick(1, true))?.next_down(), float(pick(1, false))?.next_up()];
    Ok(Triangle {
        name: triangle.name.to_string(),
        chart: triangle.chart.clone(),
        corners: triangle.corners.clone(),
        twice_area: chart_twice_area(&triangle.chart),
        bbox,
        normals: triangle.normals,
        face: triangle.face.to_string(),
    })
}

/// `plane.counters()` of the bound lift: its tally, the numbers of the lift, the oppositions tolerated at the judged offset when there are any.
fn plane_counters(lift: &SurfaceFacts, judged: &Judged, tally: &SurfaceTally) -> Vec<(String, i64)> {
    let counts = [tally.locations, tally.candidates, tally.predicates, tally.on_edge, tally.extrapolated, tally.ambiguous, tally.exact_ties];
    let mut found: Vec<(String, i64)> = TALLY_COUNTERS.iter().zip(counts).map(|(name, value)| ((*name).to_owned(), value as i64)).collect();
    let numbers = [lift.triangles.len() as u64, lift.degenerate, lift.collapsed, lift.snapped];
    found.extend(LIFT_COUNTERS.iter().zip(numbers).map(|(name, value)| ((*name).to_owned(), value as i64)));
    found.extend(judged.counters());
    found
}

/// The certificate's lines after the planarity's (`_developable_diagnostics`): the wire's, with the line of the oppositions tolerated at the
/// judged offset (`plane.opposition_note()`) where the wire places it, when one is tolerated (OPPOSITION_FACTS_ON_WIRE_V1).
fn certificate_lines(lift: &SurfaceFacts, judged: &Judged) -> Result<SurfaceNotes, Decline> {
    let mut notes = lift.notes.clone();
    let text = judged.note().or_else(declined)?;
    if text.is_empty() {
        return Ok(notes);
    }
    let Some(line) = notes.opposition.as_ref() else {
        return declined("an opposition is tolerated on a frame whose notes have no place for its line");
    };
    let at = usize::try_from(line.at).ok().filter(|at| *at <= notes.after.len());
    let Some(at) = at else {
        return declined("the opposition line is past the certificate's lines");
    };
    let entry = [line.outcome.clone(), line.token.clone(), text];
    notes.after.insert(at, entry);
    Ok(notes)
}

/// `plane.note()`: how much of the chart the lattice moved, and the continuations of the lift.
fn plane_note(lift: &SurfaceFacts, tally: &SurfaceTally) -> Result<String, Decline> {
    let residual = rat_to_f64(&lift.residual).or_else(|_| declined("the snap residual has no binary64"))?;
    Ok(format!(
        "chart_vertices_snapped={} snap_residual_cells={} source_triangles={} collapsed_by_snapping={} extrapolated_points={} max_outside_cells={} \
         continuation_ambiguous_points={} continuation_exact_ties={}",
        lift.snapped,
        format_g6(residual),
        lift.triangles.len(),
        lift.collapsed,
        tally.extrapolated,
        format_g6(tally.max_outside.unwrap_or(0.0)),
        tally.ambiguous,
        tally.exact_ties,
    ))
}

/// `clip.seam_edges(frame_faces, polygons, facts, layout, lattice_alpha)`: the boundary edges (one face's) whose kind is not a rim (`edge_kind`:
/// both `r` zero is a source edge, both the front a rim, else a wall), keyed by the face that met the edge last.
fn seam_edges(polygons: &[Vec<Vec<u32>>], regions: &[u32], facts: &HashMap<(u32, u32), Value, FxBuild>, front: &SqrtSum) -> Result<Vec<(u32, u32)>, Decline> {
    let mut slots: HashMap<(u32, u32), usize, FxBuild> = HashMap::default();
    let mut pairs: Vec<((u32, u32), u32, usize)> = Vec::new();
    for (index, face) in polygons.iter().enumerate() {
        for ring in face {
            for position in 0..ring.len() {
                let (a, b) = (ring[position], ring[(position + 1) % ring.len()]);
                match slots.get(&(a.min(b), a.max(b))) {
                    Some(at) => {
                        pairs[*at].1 += 1;
                        pairs[*at].2 = index;
                    }
                    None => {
                        slots.insert((a.min(b), a.max(b)), pairs.len());
                        pairs.push(((a, b), 1, index));
                    }
                }
            }
        }
    }
    let mut found = Vec::new();
    for ((a, b), count, owner) in pairs {
        if count != 1 || a == b {
            continue;
        }
        let Some(region) = regions.get(owner) else {
            return declined("more polygon lists than frame faces (IndexError in the reference)");
        };
        let r_of = |key: u32| facts.get(&(*region, key)).map(|fact| &fact.1);
        let (Some(ra), Some(rb)) = (r_of(a), r_of(b)) else {
            return declined("a vertex of a boundary edge without a fact (KeyError in the reference)");
        };
        let rim = !(ra.is_zero() && rb.is_zero()) && ra.sub(front).is_zero() && rb.sub(front).is_zero();
        if !rim {
            found.push((a, b));
        }
    }
    Ok(found)
}

/// `clip._chords_of(cycles, clipped.cycles)`: for every vertex of a refined contour that the contour before the clip does not have, the edge of
/// that contour it lies on (the nearest original vertices on both sides).
fn chords_of(before: &[Vec<Key>], refined: &[Vec<(Key, Point)>]) -> Vec<HashMap<u32, EdgeChord, FxBuild>> {
    let mut found = Vec::with_capacity(before.len());
    for (cycle, contour) in before.iter().zip(refined) {
        let original: HashSet<Key, FxBuild> = cycle.iter().copied().collect();
        let mut chords: HashMap<u32, EdgeChord, FxBuild> = HashMap::default();
        if contour.iter().any(|(key, _)| original.contains(key)) {
            let count = contour.len() as isize;
            let at = |position: isize| &contour[position.rem_euclid(count) as usize];
            for (position, (key, _)) in contour.iter().enumerate() {
                if original.contains(key) {
                    continue;
                }
                let (mut before, mut after) = (position as isize, position as isize);
                while !original.contains(&at(before).0) {
                    before -= 1;
                }
                while !original.contains(&at(after).0) {
                    after += 1;
                }
                let (first, last) = (at(before), at(after));
                chords.insert(*key, EdgeChord { u: first.0, v: last.0, u_point: first.1.clone(), v_point: last.1.clone() });
            }
        }
        found.push(chords);
    }
    found
}

/// The inputs of the surface path the domain gives besides the wire: the request's chord (its budget squared is the clip's chord) and the
/// inert face pairs of the chain station plan under it (`_inert_pairs`, sorted pairs).
pub struct Cut<'a> {
    pub chord: &'a Chord<'a>,
    pub inert: &'a [(String, String)],
}

/// The inputs of `cut_domain` that do not move with the width, so the domain's cut and the side cuts of its certificate read the same: the
/// regions, fans and flows of the merged faces, their contours and polygons before the cut by name, the frame faces of the chord stations, the
/// contour keys, the inert face pairs and the square of the request's chord.
pub(crate) struct CutFrame<'a> {
    regions: Vec<u32>,
    cycles: Vec<Vec<String>>,
    polygons: Vec<Vec<Vec<String>>>,
    fans: Vec<bool>,
    flows: Vec<bool>,
    frames: Vec<StationFrame>,
    before: Vec<Vec<Key>>,
    inert: &'a [(String, String)],
    chord_square: Rat,
}

impl<'a> CutFrame<'a> {
    pub(crate) fn of(prefix: &Prefix, names: &[&str], cut: &Cut<'a>) -> CutFrame<'a> {
        let mesh = &prefix.mesh;
        let named = |key: &u32| names[*key as usize].to_owned();
        CutFrame {
            regions: prefix.faces.iter().map(|face| face.region).collect(),
            cycles: mesh.cycles.iter().map(|cycle| cycle.iter().map(|(key, _)| named(key)).collect()).collect(),
            polygons: mesh.polygons.iter().map(|face| face.iter().map(|ring| ring.iter().map(named).collect()).collect()).collect(),
            fans: prefix.faces.iter().map(|face| face.fan_station.is_some()).collect(),
            flows: prefix.faces.iter().map(|face| face.in_flow).collect(),
            frames: prefix
                .faces
                .iter()
                .map(|face| StationFrame { region: face.region, line: face.line.clone(), run: face.run.clone(), fan_station: face.fan_station.clone() })
                .collect(),
            before: mesh.cycles.iter().map(|cycle| cycle.iter().map(|(key, _)| *key as Key).collect()).collect(),
            inert: cut.inert,
            chord_square: cut.chord.budget.mul(&cut.chord.budget),
        }
    }
}

/// Why a cut has no answer: the clip's refusal (`cut_domain` raises it), a second `(s, r)` answer of a vertex after the clip (the reference's
/// `STATION_VALUE_CONFLICT`, a `BATCH_DID_NOT_VALIDATE` refusal; the domain's own cut declines it, named), or an input the port does not carry.
#[derive(Debug)]
pub(crate) enum CutFail {
    Refused(&'static str, String),
    Conflict(Decline),
    Declined(Decline),
}

impl From<Decline> for CutFail {
    fn from(decline: Decline) -> CutFail {
        CutFail::Declined(decline)
    }
}

/// `cut_domain` at one set of points and facts before the cut: the clip, the keys (the given ones, then the clip's snapped and lifted points),
/// the key of every snapped point with whether it was new, the key of every lifted one, the refined contours and the facts after the cut in
/// the order of their dict.
pub(crate) struct CutDone {
    pub clipped: cftuv_clip::emit::Clipped,
    pub keys: crate::keys::KeyTable,
    pub snapped: Vec<(Key, bool)>,
    pub lifted: Vec<Key>,
    pub refined: Vec<Vec<(Key, Point)>>,
    pub facts: Vec<((u32, Key), Point)>,
    pub fact_index: HashMap<(u32, Key), usize, FxBuild>,
}

/// The decline of a second `(s, r)` answer of a vertex after the clip, named as the reference's `STATION_VALUE_CONFLICT` refusal.
fn conflict_of(keys: &KeyTable, key: Key, why: &str) -> Decline {
    match keys.name(key) {
        Ok(name) => decline(format!("STATION_VALUE_CONFLICT: the vertex {name} {why}")),
        Err(error) => error,
    }
}

/// An error of the chord stations of the clip's new vertices (`station_values` inside `cut_domain`): the reference raises its `STATION_VALUE_CONFLICT`
/// as a refusal (`BATCH_DID_NOT_VALIDATE`), so a second answer of a vertex is a conflict of the cut like the merge's (the domain's own cut declines it by
/// name, a side cut of the certificate is the refusal the reference's `_clip_slopes_at` catches); any other error is the port's decline.
pub(crate) fn chord_stations_failed(keys: &KeyTable, error: MeshError) -> CutFail {
    match error {
        MeshError::StationConflict { key, .. } => CutFail::Conflict(conflict_of(keys, key as Key, "has two (s, r) answers among the chord stations of the clip")),
        other => CutFail::Declined(decline(format!("the clip's chord stations: {other:?}"))),
    }
}

/// `facts.setdefault(slot, value)` of the stations the clip's chords answered: a slot already answered keeps its value, and a different one is the
/// reference's `STATION_VALUE_CONFLICT` (`known != value` compares by value, as the oracle's tuple of `SqrtSumV1` does: an `int` 3 is the `Fraction` 3).
pub(crate) fn merge_station(
    rows: &mut Vec<((u32, Key), Point)>,
    index: &mut HashMap<(u32, Key), usize, FxBuild>,
    keys: &KeyTable,
    slot: (u32, Key),
    value: &Point,
) -> Result<(), CutFail> {
    match index.get(&slot) {
        Some(at) if !crate::fact_slopes::same_pair(&rows[*at].1, value) => Err(CutFail::Conflict(conflict_of(keys, slot.1, "has two (s, r) answers after the clip"))),
        Some(_) => Ok(()),
        None => {
            index.insert(slot, rows.len());
            rows.push((slot, value.clone()));
            Ok(())
        }
    }
}

/// `cut_domain(plane, budget, frame_faces=..., cycles=..., points=points, polygons=..., facts=facts, ..., lattice_alpha=lattice_alpha, law=PLANAR,
/// by_faces=True, inert=..., chord=...)`: the seam edges, the clip by source faces, the chords of its new vertices and their stations merged
/// into the facts by `setdefault`. `keys` are the keys before the cut (`None`: the mesh's, made after the clip as the domain's cut makes them);
/// `normals` takes the offset normals the clip's lifts wrote, in its order.
#[allow(clippy::too_many_arguments)]
pub(crate) fn cut_at(
    ctx: &mut cftuv_core::exact::ExactCtx<'_>,
    warm: &mut Warm,
    plane: &LiftPlane,
    prefix: &Prefix,
    frame: &CutFrame<'_>,
    points: &[(String, Point)],
    facts: &[((u32, Key), Value)],
    lattice_alpha: &Rat,
    keys: Option<crate::keys::KeyTable>,
    tally: &mut cftuv_mesh::tally::Tally,
    normals: Option<&mut NormalTable>,
) -> Result<CutDone, CutFail> {
    let facts_by_slot: HashMap<(u32, u32), Value, FxBuild> = facts.iter().map(|(slot, value)| (*slot, value.clone())).collect();
    // `cut_domain`: the seam edges, then the clip by source faces
    let seam = seam_edges(&prefix.mesh.polygons, &frame.regions, &facts_by_slot, &SqrtSum::rational(lattice_alpha))?;
    let named = |key: u32| points.get(key as usize).map(|(name, _)| name.clone()).ok_or_else(|| Decline::Internal("a seam key is not a point".to_owned()));
    let seam: Vec<(String, String)> = seam.iter().map(|(a, b)| Ok((named(*a)?, named(*b)?))).collect::<Result<_, Decline>>()?;
    let input = ClipInput {
        points,
        cycles: &frame.cycles,
        polygons: &frame.polygons,
        law: ClipLaw::PlanarPolygons,
        seam: &seam,
        fans: Some(&frame.fans),
        flows: Some(&frame.flows),
        by_faces: true,
        inert: frame.inert,
        chord_square: frame.chord_square.clone(),
    };
    let ran = clip_geometry(ctx, warm, plane, &input);
    let clipped = match ran.result {
        Ok(clipped) => clipped,
        Err(ClipError::Refusal { outcome, detail }) => return Err(CutFail::Refused(outcome, detail)),
        Err(other) => return Err(decline(format!("the clip: {other:?}")).into()),
    };
    // the clip's lifts wrote their offset normals first (`lift_known`), in its order
    if let Some(normals) = normals {
        for write in &ran.writes {
            normals.put(&write.position, write.normal);
        }
    }
    if clipped.extra_lists.len() != prefix.faces.len() || clipped.cycles.len() != prefix.faces.len() {
        return Err(decline("the frame faces, the clip's cycles and its extra lists do not have one length").into());
    }

    // the keys in the order of the positions (`{**points, **cut.snapped}`, then `cut.lifted`)
    let mut keys = match keys {
        Some(keys) => keys,
        None => mesh_keys(prefix)?,
    };
    let mut snapped = Vec::with_capacity(clipped.snapped.len());
    for (name, _) in &clipped.snapped {
        snapped.push(keys.intern(name)?);
    }
    let mut lifted = Vec::with_capacity(clipped.lifted.len());
    for (name, _) in &clipped.lifted {
        lifted.push(keys.intern(name)?.0);
    }
    let key_of = |name: &str| keys.find(name).ok_or_else(|| decline(format!("the clip names {name:.80}, which has no lift")));

    // `station_values(frame_faces, clipped.extra_lists, ..., chords=_chords_of(cycles, clipped.cycles), anchors=facts)`, merged by `setdefault`
    let mut refined: Vec<Vec<(Key, Point)>> = Vec::with_capacity(clipped.cycles.len());
    for contour in &clipped.cycles {
        refined.push(contour.iter().map(|(name, point)| Ok((key_of(name)?, (**point).clone()))).collect::<Result<_, Decline>>()?);
    }
    let mut lists: Vec<Vec<(u32, Point)>> = Vec::with_capacity(clipped.extra_lists.len());
    for list in &clipped.extra_lists {
        lists.push(list.iter().map(|(name, point)| Ok((key_of(name)?, (**point).clone()))).collect::<Result<_, Decline>>()?);
    }
    let chords = chords_of(&frame.before, &refined);
    let mut anchors = |region: u32, key: u32| -> MeshResult<Option<Value>> { Ok(facts_by_slot.get(&(region, key)).cloned()) };
    let stations = match chord_station_values(ctx, &frame.frames, &lists, &chords, &mut anchors, &prefix.table, tally) {
        Ok(stations) => stations.slots.iter().copied().zip(stations.facts.iter().cloned()).collect::<Vec<((u32, u32), Value)>>(),
        Err(error) => return Err(chord_stations_failed(&keys, error)),
    };
    let mut rows: Vec<((u32, Key), Point)> = facts.iter().map(|(slot, value)| (*slot, (**value).clone())).collect();
    let mut index: HashMap<(u32, Key), usize, FxBuild> = rows.iter().enumerate().map(|(at, (slot, _))| (*slot, at)).collect();
    for ((region, key), value) in stations {
        merge_station(&mut rows, &mut index, &keys, (region, key as Key), &value)?;
    }
    Ok(CutDone { clipped, keys, snapped, lifted, refined, facts: rows, fact_index: index })
}

/// A domain whose lift the reference refuses (`_lift_of` raises inside `_assemble`, after the exact mesh): the exact mesh runs (a mesh the port
/// declines is the reference's to answer), then the refusal.
pub fn refused_answer(wire: &PreparedDomainV1<impl Sized>, facts: &MaterializeFacts, coverage: &DomainCoverage, mut budget: WorkBudget) -> Result<(), Decline> {
    check_source_normal(wire)?;
    let mut exact = Exact::after_stations(&facts.stations.memory);
    exact_prefix(&mut exact.ctx(&mut budget), wire, facts, coverage, chart_cw(wire), true)?;
    Ok(())
}

/// The answer of a domain lifted onto its source triangles at the request's chord: see the module note.
#[allow(clippy::too_many_arguments)]
pub fn surface_answer(
    wire: &PreparedDomainV1<impl Sized>,
    facts: &MaterializeFacts,
    lift: &SurfaceFacts,
    judged: &Judged,
    coverage: &DomainCoverage,
    mut budget: WorkBudget,
    interval: AlphaInterval,
    run: &Run<'_>,
    cut: &Cut<'_>,
    certify: Option<&Certify<'_>>,
) -> Result<Surfaced, Decline> {
    let chart_cw = chart_cw(wire);
    check_source_normal(wire)?;
    let mut exact = Exact::after_stations(&facts.stations.memory);
    let plane = LiftPlane::new(lift.triangles.iter().map(lift_triangle).collect::<Result<_, _>>()?);
    let mut normals = NormalTable::default();
    let mut warm = Warm::new();
    let built = {
        let mut ctx = exact.ctx(&mut budget);
        let prefix = exact_prefix(&mut ctx, wire, facts, coverage, chart_cw, true)?;
        let mesh = &prefix.mesh;
        let point_of = |key: &cftuv_mesh::data::Key| prefix.faces[key.first.0 as usize].points[key.first.1 as usize].clone();
        let mesh_points: Vec<Point> = mesh.keys.iter().map(point_of).collect();
        let names: Vec<&str> = mesh.keys.iter().map(|key| key.name.as_str()).collect();
        let points: Vec<(String, Point)> = names.iter().zip(&mesh_points).map(|(name, point)| ((*name).to_owned(), point.clone())).collect();
        let facts_before: Vec<((u32, Key), Value)> = mesh.facts.iter().map(|((region, key), value)| ((*region, *key as Key), value.clone())).collect();
        let frame = CutFrame::of(&prefix, &names, cut);
        let mut tally = mesh.tally.clone();

        // `cut_domain` (TICK_CERTIFICATE_SURFACE_V1: the one cut function, the side cuts of the certificate call it with moved inputs)
        let done = match cut_at(&mut ctx, &mut warm, &plane, &prefix, &frame, &points, &facts_before, &coverage.lattice_alpha, None, &mut tally, Some(&mut normals)) {
            Ok(done) => done,
            Err(CutFail::Refused(outcome, detail)) => return Ok(Surfaced::Refused(outcome, detail)),
            Err(CutFail::Conflict(why) | CutFail::Declined(why)) => return Err(why),
        };
        let CutDone { mut clipped, keys, snapped, lifted, refined, facts: fact_rows, fact_index } = done;
        // what the certificate reads of the cut's inputs (`points_before`, `facts_before`), kept only when it is ordered and the window is certified: at
        // any other width the certificate is `PARAM_WINDOW_NOT_CERTIFIED` before it reads one of them (`certificate_of`)
        let points_before = (certify.is_some() && interval.status == crate::interval::CERTIFIED).then(|| points.clone());

        // the keys in the order of the positions (`{**points, **cut.snapped}`, then `cut.lifted`): the lift's rows, then the clip's own lifts
        let mut rows: Vec<(String, Point)> = points;
        for ((name, point), (key, fresh)) in clipped.snapped.iter().zip(&snapped) {
            if *fresh {
                rows.push((name.clone(), point.clone()));
            } else {
                rows[*key as usize].1 = point.clone();
            }
        }
        let lifted_at: Vec<(Key, [f64; 3])> = lifted.iter().zip(&clipped.lifted).map(|(key, (_, item))| (*key, item.position)).collect();
        let key_of = |name: &str| keys.find(name).map_or_else(|| declined(format!("the clip names {name:.80}, which has no lift")), Ok);

        // `_lifted`: `lift_vertices` over the points with the snapped ones (one location per vertex), then the clip's own lifts
        let (located, surface_tally) = match lift_points(&mut ctx, &plane, &rows) {
            Ok(found) => found,
            Err(error) => return declined(format!("the lift of the vertices: {error:?}")),
        };
        let mut positions: Vec<[f64; 3]> = Vec::with_capacity(keys.len());
        for item in &located {
            if let Some(normal) = item.normal {
                normals.put(&item.position, normal);
            }
            positions.push(item.position);
        }
        for (key, position) in lifted_at {
            let at = key as usize;
            if at < positions.len() {
                positions[at] = position;
            } else if at == positions.len() {
                positions.push(position);
            } else {
                return Err(Decline::Internal("a lifted key out of the order of the positions".to_owned()));
            }
        }

        // `points = {**points, **cut.snapped, **cut.points}`: the chart of every key, in the dictionary's order
        let mut chart: Vec<Option<Point>> = rows.iter().map(|(_, point)| Some(point.clone())).collect();
        chart.resize(positions.len(), None);
        let mut order: Vec<Key> = (0..rows.len() as Key).collect();
        let mut seen: Vec<bool> = vec![false; positions.len()];
        seen[..rows.len()].iter_mut().for_each(|flag| *flag = true);
        for (name, point) in &clipped.points {
            let key = key_of(name)?;
            if key as usize >= positions.len() {
                return declined(format!("the clip's point {name:.80} has no position"));
            }
            chart[key as usize] = Some((**point).clone());
            if !seen[key as usize] {
                seen[key as usize] = true;
                order.push(key);
            }
        }
        let mut chart_rows: Vec<(Key, Point)> = Vec::with_capacity(order.len());
        for key in order {
            let Some(point) = chart[key as usize].clone() else {
                return Err(Decline::Internal("a key of the points without its chart point".to_owned()));
            };
            chart_rows.push((key, point));
        }

        // `piece_triangles(cut.polygons, points, budget)`: a triangle itself, else the ears of the exact triangulation of the chart
        let mut cut_polygons: Vec<Vec<Vec<Key>>> = Vec::with_capacity(clipped.polygons.len());
        for face in &clipped.polygons {
            cut_polygons.push(face.iter().map(|ring| ring.iter().map(|name| key_of(name)).collect::<Result<Vec<Key>, Decline>>()).collect::<Result<_, _>>()?);
        }
        let mut triangles: Vec<Vec<Key>> = prefix.canonical.iter().flatten().map(|triangle| triangle.iter().map(|key| *key as Key).collect()).collect();
        for ring in cut_polygons.iter().flatten() {
            if ring.len() == 3 {
                triangles.push(ring.clone());
                continue;
            }
            let mut corners: Vec<Pt> = Vec::with_capacity(ring.len());
            for key in ring {
                let Some((x, y)) = chart[*key as usize].as_ref() else {
                    return declined("a vertex of an emitted piece without a chart point (KeyError in the reference)");
                };
                corners.push((x, y));
            }
            match triangulate_exact(&mut ctx, &corners) {
                Ok(Some(ears)) => triangles.extend(ears.iter().map(|[a, b, c]| vec![ring[*a], ring[*b], ring[*c]])),
                Ok(None) => {
                    return Ok(Surfaced::Refused(TESSELLATION_DID_NOT_CLOSE, format!("an emitted clip face of {} vertices has no triangulation", ring.len())));
                }
                Err(error) => return declined(format!("the ears of an emitted piece: {error:?}")),
            }
        }

        let vertex_cycles = clipped.vertex_lists.iter().map(|list| list.iter().map(|(name, _)| key_of(name)).collect::<Result<Vec<Key>, Decline>>()).collect::<Result<Vec<_>, _>>()?;
        // TICK_CERTIFICATE_SURFACE_V1: what the certificate reads of this cut (`ParametricInputsV1`), taken before the source lift moves the keys on
        let side = match points_before {
            None => None,
            Some(points_before) => {
                // `triangles.get(lifted_names[key][0])`: the triangle `lift_vertices` found for the rows, then the clip's own lifts, by its place
                // in the lift (the reference's dict by name, resolved once)
                let places = crate::certificate_surface::triangle_places(&plane);
                let place = |name: &str| places.get(name).copied();
                let mut triangle_places: Vec<Option<usize>> = located.iter().map(|item| place(&item.triangle)).collect();
                for (key, (_, item)) in lifted.iter().zip(&clipped.lifted) {
                    let at = *key as usize;
                    if at >= triangle_places.len() {
                        triangle_places.resize(at + 1, None);
                    }
                    triangle_places[at] = place(&item.triangle);
                }
                Some((points_before, keys.clone(), fact_rows.clone(), fact_index, chart.clone(), triangle_places))
            }
        };
        // `_sourced`: the source lift, the offset normals after the vertices it moved, the check of the emitted faces
        let hosts = host_positions(wire);
        let host = HostLift { positions: positions.clone(), triangles, polygons: cut_polygons, chart };
        let sourced = lift_at_host(&mut ctx, keys, host, &hosts, facts.grid.window_step.clone(), chart_cw)?;
        for (old, new) in positions.iter().zip(&sourced.positions) {
            #[allow(clippy::float_cmp)]
            if old != new {
                normals.rebind(old, new);
            }
        }
        let cut_cycles: Vec<Vec<Key>> = refined.iter().map(|contour| contour.iter().map(|(key, _)| *key).collect()).collect();
        let cut_counters = clipped
            .counters
            .iter()
            .map(|(name, value)| u64::try_from(value).ok().and_then(|value| i64::try_from(value).ok()).map(|value| ((*name).to_owned(), value)))
            .collect::<Option<Vec<_>>>();
        let Some(cut_counters) = cut_counters else {
            return declined("a counter of the clip beyond an i64");
        };
        let note = std::mem::take(&mut clipped.note);
        let side = side.map(|(points_before, keys, facts_after, fact_index, chart, triangles)| SideCuts {
            plane: &plane,
            warm,
            frame,
            points_before,
            facts_before,
            base: CutDone { clipped, keys, snapped: Vec::new(), lifted: Vec::new(), refined: Vec::new(), facts: facts_after, fact_index },
            chart,
            triangles,
        });
        Built { prefix, sourced, lattice: positions, chart_rows, fact_rows, cut_cycles, vertex_cycles, cut_counters, tally, surface_tally, note, side }
    };

    let Built { prefix, sourced, lattice, chart_rows, fact_rows, cut_cycles, vertex_cycles, cut_counters, tally, surface_tally, note, side } = built;
    let mut lift_counters = plane_counters(lift, judged, &surface_tally);
    lift_counters.extend(sourced.counters());
    lift_counters.extend(cut_counters);
    let lift_note = plane_note(lift, &surface_tally)?;
    let notes = certificate_lines(lift, judged)?;
    let diagnostics = surface_diagnostics(&notes, &lift_note, &note, &prefix.chords, &sourced, &facts.stations.table, &wire.regions);
    let stage = Stage {
        prefix: &prefix,
        sourced: &sourced,
        lattice: &lattice,
        points: chart_rows,
        facts: fact_rows,
        cycles: cut_cycles,
        vertex_cycles: Some(vertex_cycles),
        lift_counters,
        tally: &tally,
        diagnostics,
        normals: Some(&normals),
        clip_memo: CLIP_MEMO_OFF,
        side,
    };
    finish(wire, facts, coverage, (budget, exact), interval, run, cut.chord, certify, stage).map(Surfaced::Answer)
}

/// What the exact stages of the surface path hand the tail.
struct Built<'a> {
    prefix: Prefix,
    sourced: crate::source::Sourced,
    lattice: Vec<[f64; 3]>,
    chart_rows: Vec<(Key, Point)>,
    fact_rows: Vec<((u32, Key), Point)>,
    cut_cycles: Vec<Vec<Key>>,
    vertex_cycles: Vec<Vec<Key>>,
    cut_counters: Vec<(String, i64)>,
    tally: cftuv_mesh::tally::Tally,
    surface_tally: SurfaceTally,
    note: String,
    /// The certificate's inputs of the cut, when the certificate is ordered.
    side: Option<SideCuts<'a>>,
}

#[cfg(test)]
mod tests {
    use std::rc::Rc;

    use cftuv_core::num::IBig;

    use super::*;

    fn int(value: i64) -> SqrtSum {
        SqrtSum::rational(&Rat::from_int(IBig::from(value)))
    }

    #[test]
    fn the_seam_is_every_boundary_edge_but_the_rim() {
        // two triangles of one region share the diagonal 0-2; on the boundary 0-1 is a source edge (r zero at both ends), 1-2 and 3-0 walls,
        // 2-3 the rim (r is the front at both ends)
        let polygons = vec![vec![vec![0, 1, 2]], vec![vec![0, 2, 3]]];
        let facts: HashMap<(u32, u32), Value, FxBuild> = [(0, (int(0), int(0))), (1, (int(1), int(0))), (2, (int(1), int(5))), (3, (int(0), int(5)))]
            .into_iter()
            .map(|(key, fact)| ((7, key), Rc::new(fact)))
            .collect();
        assert_eq!(seam_edges(&polygons, &[7, 7], &facts, &int(5)).unwrap(), vec![(0, 1), (1, 2), (3, 0)]);
        // a boundary vertex without its fact in the region of the face that met the edge last is the reference's KeyError, named
        assert!(seam_edges(&polygons, &[7, 8], &facts, &int(5)).is_err());
    }

    #[test]
    fn a_new_vertex_lies_on_the_edge_between_its_nearest_original_vertices() {
        let point = |x: i64| (int(x), int(0));
        let before = vec![vec![0, 1, 2]];
        let refined = vec![vec![(0, point(0)), (10, point(1)), (11, point(2)), (1, point(3)), (2, point(4)), (12, point(5))]];
        let chords = chords_of(&before, &refined);
        let ends = |key: u32| chords[0].get(&key).map(|chord| (chord.u, chord.v));
        assert_eq!((ends(10), ends(11), ends(12), ends(1)), (Some((0, 1)), Some((0, 1)), Some((2, 0)), None));
        assert_eq!(chords[0][&12].v_point, point(0));
        // a contour without an original vertex has no chords
        assert!(chords_of(&before, &[vec![(10, point(1))]])[0].is_empty());
    }

    /// The same value with the coefficient a Python `int` (`COEF_INT`).
    fn integer(value: i64) -> SqrtSum {
        SqrtSum::from_terms_unchecked(vec![cftuv_core::sqrt_sum::Term { radicand: cftuv_core::num::UBig::ONE, coef: cftuv_core::rat::Coef::int(IBig::from(value)) }])
    }

    fn table(names: &[&str]) -> KeyTable {
        let mut keys = KeyTable::new();
        for name in names {
            keys.key(name).unwrap();
        }
        keys
    }

    #[test]
    fn a_station_merges_by_setdefault_and_compares_by_value() {
        let keys = table(&["a", "b"]);
        let mut rows: Vec<((u32, Key), Point)> = vec![((0, 0), (integer(3), int(5)))];
        let mut index: HashMap<(u32, Key), usize, FxBuild> = [((0, 0), 0)].into_iter().collect();
        // the same value with an `int` against a `Fraction` coefficient is not a conflict (`known != value` of the oracle is by value), and nothing is added
        merge_station(&mut rows, &mut index, &keys, (0, 0), &(int(3), integer(5))).unwrap();
        assert_eq!(rows.len(), 1);
        // a slot not yet answered is added in order
        merge_station(&mut rows, &mut index, &keys, (0, 1), &(int(1), int(2))).unwrap();
        assert_eq!((rows.len(), index[&(0, 1)]), (2, 1));
        // another value is the reference's `STATION_VALUE_CONFLICT`, naming the vertex
        let Err(CutFail::Conflict(Decline::Unsupported(text))) = merge_station(&mut rows, &mut index, &keys, (0, 0), &(int(3), int(6))) else { panic!("a second answer must be a conflict") };
        assert!(text.contains("STATION_VALUE_CONFLICT") && text.contains("vertex a"), "{text}");
        assert_eq!(rows.len(), 2);
    }

    #[test]
    fn a_conflict_among_the_chord_stations_is_a_conflict_of_the_cut_not_a_decline() {
        // the reference raises `STATION_VALUE_CONFLICT` out of `cut_domain` as a refusal (`BATCH_DID_NOT_VALIDATE`): the domain's own cut names it, a side cut of
        // the certificate is refused and halves its step (`side_fail_of`)
        let keys = table(&["a", "b"]);
        let error = MeshError::StationConflict { key: 1, region: 0, face: 0, answered: Vec::new() };
        let Err(CutFail::Conflict(Decline::Unsupported(text))) = Err::<(), _>(chord_stations_failed(&keys, error)) else { panic!("a station conflict must be a conflict of the cut") };
        assert!(text.contains("STATION_VALUE_CONFLICT") && text.contains("vertex b"), "{text}");
        // any other error of the stations stays the port's decline
        assert!(matches!(chord_stations_failed(&keys, MeshError::Unsupported("x".to_owned())), CutFail::Declined(Decline::Unsupported(_))));
    }
}