//! `clip_geometry` and `_cut_by_faces` (`materialize/clip.py`): the whole geometric cut of a domain, both branches.
//!
//! By faces (the law `SOURCE_FACES_CLIPPED_V1`) the cut runs in up to two stages on shared nodes: stage 1 cuts by the
//! merged cells and measures the chord depth of every piece; the cells whose pieces are deeper than the budget are split
//! into triangles and stage 2 cuts again, taking nodes, crossings, chords, the snap, the gap maxima and a COPY of the tally
//! from stage 1. By triangles (`by_faces` false) it is one stage on the triangles of the lift.
//!
//! The only effect of the operation outside its result, besides the cost the context carries (budget, memory, sign
//! counters), is the write of every lifted offset normal into `plane._normal_by_position`; it is returned as an ORDERED list,
//! also when the operation fails (the writes before the failure stay in the oracle).

use std::collections::HashSet;
use std::sync::Arc;

use cftuv_core::exact::ExactCtx;
use cftuv_core::rat::Rat;

use crate::cells::{build_cells, CellKey, InertPairs};
use crate::cut::Cut;
use crate::emit::{Clipped, Law};
use crate::error::ClipResult;
use crate::plane::Plane;
use crate::point::Point;
use crate::profile::{scope, Phase};
use crate::regions::RegionSet;
use crate::warm::Warm;
use crate::stage::{NormalWrite, Stage, Verdict};

/// The keyword arguments of `clip_geometry` (the plane and the budget are the other two).
pub struct ClipInput<'a> {
    pub points: &'a [(String, Point)],
    pub cycles: &'a [Vec<String>],
    pub polygons: &'a [Vec<Vec<String>>],
    pub law: Law,
    /// Pairs of keys: `frozenset[frozenset[str]]`, only asked for membership.
    pub seam: &'a [(String, String)],
    pub fans: Option<&'a [bool]>,
    pub flows: Option<&'a [bool]>,
    pub by_faces: bool,
    /// The pairs of faces of the chain station plan (`inert`, only read by a clip by faces), in the iteration order of the oracle's frozenset.
    pub inert: &'a InertPairs,
    /// The square of the request's chord budget (CHORD_BUDGET_FROM_OFFSET_V1, `clip_geometry(..., chord=)`): `cut::chord_budget_square()` for the reference.
    pub chord_square: Rat,
}

/// The answer of the operation and the normal writes it made before it answered (or failed).
pub struct ClipRun {
    pub result: ClipResult<Clipped>,
    pub writes: Vec<NormalWrite>,
}

/// `clip_geometry(plane, budget, *, points, cycles, polygons, law, seam, fans, flows, by_faces, inert)`.
pub fn clip_geometry(ctx: &mut ExactCtx<'_>, warm: &mut Warm, plane: &Plane, input: &ClipInput<'_>) -> ClipRun {
    let mut writes = Vec::new();
    let result = if input.by_faces { cut_by_faces(ctx, warm, plane, input, &mut writes) } else { cut_by_triangles(ctx, warm, plane, input, &mut writes) };
    ClipRun { result, writes }
}

fn cut_by_triangles(ctx: &mut ExactCtx<'_>, warm: &mut Warm, plane: &Plane, input: &ClipInput<'_>, writes: &mut Vec<NormalWrite>) -> ClipResult<Clipped> {
    let mut stage = Stage::new(plane, ctx, warm, input.points, plane.triangle_regions(), false, None)?;
    stage.chord_square = input.chord_square.clone();
    finish(stage, input, None, writes)
}

/// `stage.flows = flows; return stage.run(...)`: the last stage runs and leaves its normal writes to the caller.
fn finish(mut stage: Stage<'_, '_>, input: &ClipInput<'_>, cuts: Option<Vec<Vec<Cut>>>, writes: &mut Vec<NormalWrite>) -> ClipResult<Clipped> {
    stage.flows = input.flows.map(<[bool]>::to_vec);
    let result = stage.run(input.cycles, input.polygons, input.law, input.seam, input.fans, cuts);
    *writes = std::mem::take(&mut stage.writes);
    result
}

fn cut_by_faces(ctx: &mut ExactCtx<'_>, warm: &mut Warm, plane: &Plane, input: &ClipInput<'_>, writes: &mut Vec<NormalWrite>) -> ClipResult<Clipped> {
    // the cells of the first stage are a function of the plane alone: the plane builds them once (`Plane::first_stage`)
    let built = {
        let _b = scope(Phase::BuildCells);
        plane.first_stage(input.inert)?
    };
    let mut first = Stage::new(plane, &mut *ctx, &mut *warm, input.points, built.regions.clone(), true, None)?;
    first.chord_square = input.chord_square.clone();
    let cuts = first.cuts_of(input.polygons)?;
    let over = first.over_budget(&cuts)?;
    let unmergeable = built.unmergeable.clone();
    first.plan_pairs = built.plan_pairs;
    if over.is_empty() {
        first.verdict = Some(Verdict { over, unmergeable });
        return finish(first, input, Some(cuts), writes);
    }
    let shared = first.into_shared();
    let split: HashSet<CellKey> = over.iter().map(|(key, _)| key.clone()).collect();
    let mut memo = built.memo.clone();
    let second_plan = build_cells(&plane.triangles, &split, &mut memo, input.inert)?;
    let mut second = Stage::new(plane, ctx, warm, input.points, Arc::new(RegionSet::new(second_plan.cells)), true, Some(shared))?;
    second.plan_pairs = built.plan_pairs;
    second.chord_square = input.chord_square.clone();
    // the cuts of stage 1 are discarded: stage 2 cuts again on the same nodes (the signs of the cells that were not split are cached)
    let cuts = second.cuts_of(input.polygons)?;
    second.verdict = Some(Verdict { over, unmergeable });
    finish(second, input, Some(cuts), writes)
}
