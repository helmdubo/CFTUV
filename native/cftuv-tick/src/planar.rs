//! The materialization of a domain on the exact plane at the request's chord inside the tick (TICK_PLANAR_ANSWER_V1, TICK_CHORD_OFFSET_V1): `_build` and
//! `_materialize_domain` of the lean product path from the station table on, as one Rust call on the cores the earlier slices moved out of the pyo3
//! crate. The prefix ([`crate::prefix::planar_prefix`]: covered regions, chord stations, frames, exact mesh, plane lift, settle numbers, canonical
//! triangles), the source lift ([`crate::source::at_host_positions`]), the diagnostics ([`crate::diagnostics::planar_diagnostics`]), the fused tail
//! ([`crate::shaped::tail`] on the tick's own tables, [`ResidentEdge`]), the counters of `_counters` in the reference's order, the alpha interval
//! ([`crate::interval`]) and the answer ([`crate::materialized::answer`]).
//!
//! Every exact stage runs on a canonicalization memory of its own, cold but for what the station table's count left in it (the reference
//! resets the memory before the materialization and its priced hit of the table replays those entries, STATIONS_MEMORY_REPLAYED_V1), and on
//! the tick's budget, the coverage's continued (RUST_DOMAIN_WORK_BUDGET_V1). Every refusal of a core is a decline by name: the reference answers that
//! width.

use std::collections::{BTreeMap, BTreeSet, HashMap};

use cftuv_canon::budget::WorkBudget;
use cftuv_canon::{CanonMemory, MemoryDelta};
use cftuv_core::codec::Value;
use cftuv_core::exact::ExactCtx;
use cftuv_core::num::IBig;
use cftuv_core::coverage::Point;
use cftuv_core::products::ProductMemo;
use cftuv_core::rat::Rat;
use cftuv_core::sqrt_sum::SignCounts;
use cftuv_mesh::tally::Tally;
use cftuv_prepared::{Law, MaterializeFacts, PreparedDomainV1};

use crate::assemble::Positions;
use crate::buffers::{AlphaInterval, DomainTickBuffers};
use crate::coverage::DomainCoverage;
use crate::diagnostics::{planar_diagnostics, Diagnostics};
use crate::frames::{assemble_frames, edge_faces, STATION_MODEL_FAN};
use crate::hot::{silhouette_input, SilhouetteRows};
use crate::keys::Key;
use crate::materialized::{answer, shape_counts, Domain, Materialized};
use crate::prefix::{planar_prefix, Prefix};
use crate::settle::planar_polygon_counters;
use crate::shaped::{tail, ResidentEdge, TailBudget, TailInput};
use crate::source::{at_host_positions, Sourced};
use crate::straight_uv::{scale_of, Frame as FaceRows, Knobs, RunRow};
use crate::Decline;

/// The prefix of the declines of this module.
pub const PLANAR_DECLINE: &str = "NOT_PORTED:PLANAR_ANSWER";
/// `audit.CUT_RIGHT_COPY_MARK`: the mark of a vertex copied to the right of a cut.
pub const CUT_RIGHT_COPY_MARK: &str = "|cut:R";
/// `silhouette.CHORD_BUDGET` = `CLIP_DIAGONAL_CHORD_BUDGET` = `DEFAULT_DECAL_OFFSET * 1/4` metres: the pass's chord at the reference offset.
pub const CHORD_BUDGET: (u32, u32) = (1, 200);
/// `uv_unfold.ARAP_ITERATIONS`, `uv_unfold.GUARD_ROUNDS` and the `hold_source` the fused tail runs with (`materialize_hot_op.shaped_tail`).
pub const KNOBS: Knobs = Knobs { hold_source: true, iterations: 5, guard_rounds: 4 };
/// `uv_straighten.INTERPOLATED`, `INTERPOLATED_OUTSIDE`, `EMITTED_FLIPPED`, `EMITTED_FLIPPED_AREA`, `CENTROID_GAP`.
pub const UV_COUNTER_NAMES: [&str; 5] = [
    "MATERIALIZE_STRAIGHTEN_UNFOLD_INTERPOLATED_VERTICES",
    "MATERIALIZE_STRAIGHTEN_UNFOLD_INTERPOLATED_OUTSIDE",
    "MATERIALIZE_STRAIGHTEN_UV_EMITTED_FLIPPED_TRIANGLES",
    "MATERIALIZE_STRAIGHTEN_UV_EMITTED_FLIPPED_AREA_MM2",
    "MATERIALIZE_STRAIGHTEN_UV_NGON_CENTROID_MAX_MICROMETRES",
];
/// `audit.batch_shape_counters` names, in their order.
pub const SHAPE_COUNTER_NAMES: [&str; 9] = [
    "MATERIALIZE_TRIANGLES",
    "MATERIALIZE_FACES_EMITTED",
    "MATERIALIZE_QUADS",
    "MATERIALIZE_VERTICES",
    "MATERIALIZE_REGIONS",
    "MATERIALIZE_STATION_FACTS",
    "MATERIALIZE_STATION_CONSTANT_S",
    "MATERIALIZE_BOUNDARY_CHAINS",
    "MATERIALIZE_INTERFACE_CHAINS",
];
/// `mesh.RUNG_STATIONS_FROM_CHAIN_VERTEX`, `RUNG_CHORD_STATIONS`, `RUNG_STATIONS_CONSUMED_PIECE`.
pub const RUNG_COUNTERS: [&str; 3] =
    ["MATERIALIZE_RUNG_STATIONS_FROM_CHAIN_VERTEX", "MATERIALIZE_RUNG_CHORD_STATIONS", "MATERIALIZE_RUNG_STATIONS_CONSUMED_PIECE"];
/// `ExactWorkBudgetV1.counters()` names: the six articles, then the sum.
pub const BUDGET_COUNTERS: [&str; 7] = [
    "EXACT_WORK_MODULAR_SQUARINGS",
    "EXACT_WORK_GCD_OPERATIONS",
    "EXACT_WORK_MILLER_RABIN_ROUNDS",
    "EXACT_WORK_POLLARD_ATTEMPTS",
    "EXACT_WORK_RADICAL_MATERIALIZATIONS",
    "EXACT_WORK_EXACT_POSITION_HYDRATIONS",
    "EXACT_WORK_SPENT",
];
/// The host's name of a patch (`kernel.PatchId(f"host-patch:{revision}:{patch_id}")`).
pub const HOST_PATCH_PREFIX: &str = "host-patch:";

fn declined<T>(text: impl std::fmt::Display) -> Result<T, Decline> {
    Err(Decline::Unsupported(format!("{PLANAR_DECLINE}: {text}").chars().take(300).collect()))
}

/// What the run and the domain give the answer besides the wire.
pub struct Run<'a> {
    pub alpha: &'a Rat,
    pub alpha_text: &'a str,
    pub topology_law: &'a str,
    pub uv_policy_id: &'a str,
    pub full_checks: bool,
    pub lift_law: &'a str,
    pub decal_offset: &'a str,
}

/// TICK_VIEW_PATCH_ID_FROM_WIRE_V1: the host's patch number of the owner patch (`host-patch:<revision>:<n>`, the number written as `str(int)`
/// writes it), which the view carries; another name is a decline.
pub fn host_patch_id(owner_patch_id: &str) -> Result<i64, Decline> {
    let found = owner_patch_id.strip_prefix(HOST_PATCH_PREFIX).and_then(|rest| rest.rsplit_once(':')).and_then(|(_, number)| {
        let value: i64 = number.parse().ok()?;
        (value.to_string() == number).then_some(value)
    });
    match found {
        Some(value) => Ok(value),
        None => declined(format!("the owner patch {owner_patch_id:.80} is not a host patch name")),
    }
}

/// `request.silhouette_uv_slide` off the wire's request laws (`Fraction`).
fn uv_slide(wire: &PreparedDomainV1<impl Sized>) -> Result<Rat, Decline> {
    match wire.plan.laws.iter().find(|(name, _)| name == "silhouette_uv_slide") {
        Some((_, Law::Value(Value::Frac(slide)))) => Ok(slide.clone()),
        Some((_, Law::Value(Value::Int(slide)))) => Ok(Rat::from_int(slide.clone())),
        _ => declined("the request's silhouette_uv_slide is not a Fraction on the wire"),
    }
}

/// `layout.cut_pairs(frame_faces)`: the two regions of every flow that has exactly two.
fn cut_pairs(prefix: &Prefix) -> Vec<(u32, u32)> {
    let mut regions: BTreeMap<&str, BTreeSet<u32>> = BTreeMap::new();
    for frame in &prefix.frames {
        if let Some(flow) = &frame.flow_key {
            regions.entry(&**flow).or_default().insert(prefix.layout.region_of(frame));
        }
    }
    regions.values().filter(|found| found.len() == 2).map(|found| {
        let mut pair = found.iter();
        (*pair.next().unwrap_or(&0), *pair.next().unwrap_or(&0))
    }).collect()
}

/// The lifted positions after the source lift, in the order of their dict (the mesh's keys): every one three floats.
struct Lifted<'a> {
    positions: &'a [[f64; 3]],
}

impl Positions for Lifted<'_> {
    type Error = Decline;

    fn len(&self) -> usize {
        self.positions.len()
    }

    fn key(&self, at: usize) -> Key {
        at as Key
    }

    fn read(&mut self, at: usize) -> Result<([f64; 3], bool), Decline> {
        Ok((self.positions[at], true))
    }
}

/// The frame rows of `map_straight_uv` (`materialize_hot_op.straight_uv`): the region and the fan flag of every frame face, its run numbered by
/// the first appearance, and the rows of those runs.
fn face_rows(prefix: &Prefix, facts: &MaterializeFacts) -> (Vec<u32>, Vec<bool>, Vec<u32>, Vec<RunRow>) {
    let regions = prefix.frames.iter().map(|frame| prefix.layout.region_of(frame)).collect();
    let fans = prefix.frames.iter().map(|frame| frame.is_fan()).collect();
    let mut number_of: HashMap<usize, u32> = HashMap::new();
    let mut rows = Vec::new();
    let mut numbers = Vec::with_capacity(prefix.frames.len());
    for frame in &prefix.frames {
        let number = *number_of.entry(frame.run).or_insert_with(|| {
            let run = &facts.stations.table.runs[frame.run];
            rows.push(RunRow {
                inverse_length: run.inverse_length.clone(),
                s_origin: run.s_origin.clone(),
                origin: [Rat::from_i64(run.origin.0), Rat::from_i64(run.origin.1)],
                covector: [run.covector.0.clone(), run.covector.1.clone()],
            });
            (rows.len() - 1) as u32
        });
        numbers.push(number);
    }
    (regions, fans, numbers, rows)
}

/// The request's chord as the materialization reads it (TICK_CHORD_OFFSET_V1, CHORD_BUDGET_FROM_OFFSET_V1): the budget of the silhouette pass
/// (`chord_of(source)`), the `FREE` vertices of the chain station plans under it (`free_vertices(_station_plans(prepared, chord))`, by vertex
/// id) and the counters `_chord_counters` writes after the UV counters (none at the reference chord).
pub struct Chord<'a> {
    pub budget: Rat,
    pub free: &'a [String],
    pub counters: Vec<(String, i64)>,
}

/// The order of the drag certificate at this width (TICK_CERTIFICATE_FLAT_V1): the templates the step chose or recorded (per region of the wire)
/// and the switch of the slope memory (`parametric_memo_enabled()`, read by the edge).
pub struct Certify<'a> {
    pub templates: &'a [Option<Vec<cftuv_core::coverage_template::TemplateFace>>],
    pub slope_memo: bool,
}

/// The answer of a PLANAR_EXACT domain at the request's chord: see the module note. `budget` is the tick's budget after the station table;
/// `chord` is the request's ([`Chord`]); `certify` orders the drag certificate (`crate::certificate`).
#[allow(clippy::too_many_arguments)]
pub fn planar_answer(
    wire: &PreparedDomainV1<impl Sized>,
    facts: &MaterializeFacts,
    coverage: &DomainCoverage,
    mut budget: WorkBudget,
    interval: AlphaInterval,
    run: &Run<'_>,
    chord: &Chord<'_>,
    certify: Option<&Certify<'_>>,
) -> Result<DomainTickBuffers, Decline> {
    let chart_cw = chart_cw(wire);
    check_source_normal(wire)?;
    let mut exact = Exact::after_stations(&facts.stations.memory);

    // the prefix and the source lift on the tick's budget
    let (prefix, positions, sourced) = {
        let mut ctx = exact.ctx(&mut budget);
        let (prefix, positions) = planar_prefix(&mut ctx, wire, facts, coverage, chart_cw, true)?;
        let sourced = at_host_positions(&mut ctx, &prefix, positions.clone(), &host_positions(wire), facts.grid.window_step.clone(), chart_cw)?;
        (prefix, positions, sourced)
    };
    let diagnostics = planar_diagnostics(&prefix.chords, &sourced, &facts.stations.table, &wire.regions);
    let stage = Stage {
        prefix: &prefix,
        sourced: &sourced,
        lattice: &positions,
        points: prefix.mesh.keys.iter().enumerate().map(|(at, key)| (at as Key, prefix.faces[key.first.0 as usize].points[key.first.1 as usize].clone())).collect(),
        facts: prefix.mesh.facts.iter().map(|((region, key), point)| ((*region, *key as Key), (**point).clone())).collect(),
        cycles: prefix.mesh.cycles.iter().map(|cycle| cycle.iter().map(|(key, _)| *key as Key).collect()).collect(),
        vertex_cycles: None,
        // `_lift_counters`: the plane has none, no cut
        lift_counters: sourced.counters(),
        tally: &prefix.mesh.tally,
        diagnostics,
        normals: None,
        clip_memo: "",
        side: None,
    };
    finish(wire, facts, coverage, (budget, exact), interval, run, chord, certify, stage)
}

/// `chart_orientation is COORDINATE_CW_MATCHES_OWNER_PATCH`: the chart's orientation reverses the rings.
pub(crate) fn chart_cw(wire: &PreparedDomainV1<impl Sized>) -> bool {
    wire.frame.chart_orientation == "COORDINATE_CW_MATCHES_OWNER_PATCH"
}

/// The wire writes `domain._source_normal` (zeros without a face); the answer's field is the product's (`None` then): zeros are declined.
pub(crate) fn check_source_normal(wire: &PreparedDomainV1<impl Sized>) -> Result<(), Decline> {
    #[allow(clippy::float_cmp)]
    if wire.frame.source_normal.is_none_or(|normal| normal.iter().all(|axis| *axis == 0.0)) {
        return declined("the owner patch has no source normal on the wire (the answer names None, the audit zeros)");
    }
    Ok(())
}

/// `host_positions_of(snapshot)`: the host position of every source vertex by id (`None`: the host has none).
pub(crate) fn host_positions(wire: &PreparedDomainV1<impl Sized>) -> HashMap<&str, Option<[f64; 3]>> {
    wire.snapshot.vertices.iter().map(|(id, position)| (id.as_str(), *position)).collect()
}

/// The exact state of one materialization: the canonicalization memory, its sign counts and products.
#[derive(Default)]
pub(crate) struct Exact {
    memory: CanonMemory,
    counts: SignCounts,
    products: ProductMemo,
}

impl Exact {
    /// STATIONS_MEMORY_REPLAYED_V1: the memory as the reference's materialization meets the exact mesh - reset before the materialization,
    /// then what the station table's count left in it, which the priced hit of the table replays (`memo.priced` ->
    /// `replay_factorization_memory`) together with the price the tick has charged. A cold memory instead would run Pollard-Brent on a
    /// radicand whose prime the table already proved: a different price, or a budget the reference does not exhaust.
    pub(crate) fn after_stations(stations: &cftuv_prepared::StationsMemory) -> Exact {
        let mut exact = Exact::default();
        exact.memory.replay_delta(&MemoryDelta {
            factorizations: stations.factorizations.clone(),
            squarefree: stations.squarefree.clone(),
            supports: stations.supports.clone(),
            primes: stations.primes.clone(),
        });
        exact
    }

    /// The exact context on `budget`.
    pub(crate) fn ctx<'c>(&'c mut self, budget: &'c mut WorkBudget) -> ExactCtx<'c> {
        ExactCtx { memory: &mut self.memory, budget, counts: &mut self.counts, products: &mut self.products }
    }
}

/// The offset normals of a developable lift by the bits of their position (`_normal_by_position`: a dict keyed by the float triple, where
/// `-0.0` is `0.0` and the last write wins).
#[derive(Default)]
pub(crate) struct NormalTable {
    by_position: HashMap<[u64; 3], [f64; 3]>,
}

impl NormalTable {
    fn bits(position: &[f64; 3]) -> [u64; 3] {
        // `0.0 + value` is `+0.0` for both zeros and the value itself otherwise (the dict's equality: `-0.0 == 0.0`, one hash)
        position.map(|axis| (axis + 0.0).to_bits())
    }

    /// `_normal_by_position[position] = normal`.
    pub(crate) fn put(&mut self, position: &[f64; 3], normal: [f64; 3]) {
        self.by_position.insert(Self::bits(position), normal);
    }

    /// `rebind_position(old, new)`: the normal of `old`, if any, is the normal of `new` too.
    pub(crate) fn rebind(&mut self, old: &[f64; 3], new: &[f64; 3]) {
        if let Some(normal) = self.by_position.get(&Self::bits(old)).copied() {
            self.put(new, normal);
        }
    }

    /// `has_offset_normals`.
    pub(crate) fn is_empty(&self) -> bool {
        self.by_position.is_empty()
    }

    fn get(&self, position: &[f64; 3]) -> Option<[f64; 3]> {
        self.by_position.get(&Self::bits(position)).copied()
    }
}

/// What a built domain hands the fused tail and the answer (the lift's own parts: the exact plane's or the clipped surface's).
pub(crate) struct Stage<'p> {
    pub prefix: &'p Prefix,
    pub sourced: &'p Sourced,
    /// `lattice = dict(positions)`: the lift's positions before the law, by key.
    pub lattice: &'p [[f64; 3]],
    /// `points`: the chart point of every key.
    pub points: Vec<(Key, Point)>,
    /// `facts` in the order of their dict.
    pub facts: Vec<((u32, Key), Point)>,
    /// The contour keys of every merged face (the cut's, under a cut) and the cut's vertex lists.
    pub cycles: Vec<Vec<Key>>,
    pub vertex_cycles: Option<Vec<Vec<Key>>>,
    /// `_lift_counters` before the rung tally: the plane's, the source lift's and the faces', the cut's.
    pub lift_counters: Vec<(String, i64)>,
    /// The mesh's tally (with the cut's chord stations): the rung counters and the numbers of the topology law.
    pub tally: &'p Tally,
    pub diagnostics: Diagnostics,
    /// The offset normals of a developable lift (`built.lift.offset_normals`); `None`: a lift without them.
    pub normals: Option<&'p NormalTable>,
    /// `cut.memo`: the clip memo's label (empty without a cut).
    pub clip_memo: &'static str,
    /// What the drag certificate reads of the cut (TICK_CERTIFICATE_SURFACE_V1): `None` without a cut, or when no certificate is ordered.
    pub side: Option<crate::certificate_surface::SideCuts<'p>>,
}

/// The fused tail on the pass's input as `_silhouette_input` makes it, `_counters(built, budget)`, the lines of the build, the certificate and
/// the answer of a built domain.
#[allow(clippy::too_many_arguments)]
pub(crate) fn finish(
    wire: &PreparedDomainV1<impl Sized>,
    facts: &MaterializeFacts,
    coverage: &DomainCoverage,
    (mut budget, mut exact): (WorkBudget, Exact),
    interval: AlphaInterval,
    run: &Run<'_>,
    chord: &Chord<'_>,
    certify: Option<&Certify<'_>>,
    stage: Stage<'_>,
) -> Result<DomainTickBuffers, Decline> {
    let chart_cw = chart_cw(wire);
    let patch_id = host_patch_id(&wire.identity.owner_patch_id)?;
    let slide = uv_slide(wire)?;
    let table = &facts.stations.table;
    let Stage { prefix, sourced, lattice, points, facts: fact_rows, cycles, vertex_cycles, lift_counters, tally, diagnostics, normals, clip_memo, mut side } = stage;
    let Sourced { keys, positions: lifted, polygons, .. } = sourced;
    let free_names: BTreeSet<&str> = chord.free.iter().map(String::as_str).collect();
    let free: Vec<Key> = free_names.iter().filter_map(|vertex| keys.find(&format!("src:{vertex}"))).collect();
    let fact_order: Vec<(u32, Key)> = fact_rows.iter().map(|(slot, _)| *slot).collect();
    let rows = SilhouetteRows {
        polygons: polygons.clone(),
        cycles,
        regions: prefix.faces.iter().map(|face| face.region).collect(),
        cut_pairs: cut_pairs(prefix),
        positions: lifted.iter().enumerate().map(|(at, position)| (at as Key, *position)).collect(),
        points,
        facts: fact_rows.into_iter().collect(),
        uv_facts: None,
        freeze_geometry: false,
        free,
        lattice_alpha: coverage.lattice_alpha.clone(),
        uv_slide: slide,
        chord_budget: chord.budget.clone(),
        reverse: chart_cw,
    };
    let source = silhouette_input(keys, CUT_RIGHT_COPY_MARK, rows)?;
    let edges = edge_faces(wire.snapshot.faces.iter().map(|(face, _)| face));
    let frames = assemble_frames(&prefix.frames, &prefix.layout, table, &edges);
    let (regions, fans, numbers, runs) = face_rows(prefix, facts);
    let canonical: Vec<Vec<Vec<Key>>> = prefix.canonical.iter().map(|face| face.iter().map(|triangle| triangle.iter().map(|key| *key as Key).collect()).collect()).collect();
    let scale_int = IBig::from(table.scale);
    let scale = scale_of(&scale_int)?;
    let lattice: Vec<Option<[f64; 3]>> = lattice.iter().map(|position| Some(*position)).collect();
    let edge = ResidentEdge { positions: &lattice, runs: &runs, capture_forms: certify.is_some() };
    let input = TailInput {
        source,
        frames,
        vertex_cycles,
        fact_order,
        faces: FaceRows { regions: &regions, fans: &fans, runs: &numbers },
        canonical: &canonical,
        knobs: KNOBS,
        scale: &scale,
        scale_int: &scale_int,
        mark: CUT_RIGHT_COPY_MARK,
        capture_mesh: true,
    };
    let given = TailBudget::of(&budget);
    let shaped = {
        // the passes run on budgets of their own made from the tick's (`TailBudget`), settled into it in the order of the staged path
        let mut inner = WorkBudget::unlimited();
        tail(&mut exact.ctx(&mut inner), keys, &edge, &mut Lifted { positions: lifted }, input, (given.cap, given.given))?
    };
    given.settle(&mut budget, shaped.kinds, shaped.articles);
    let Some(mesh) = shaped.mesh.as_ref() else {
        return Err(Decline::Internal("the tail captured no mesh".to_owned()));
    };

    // `_counters(built, budget)`
    let frames = &prefix.frames;
    let shape = shape_counts::<Decline>(&shaped.rows, |frame| Ok(frames.get(frame).is_some_and(|item| item.station_model == STATION_MODEL_FAN)), || {
        Err(Decline::Internal("the tick's rows hold chain objects".to_owned()))
    })?;
    let Some(shape) = shape else {
        return declined("the rows do not prove each record one element of its set (the reference counts the frozensets)");
    };
    let mut counters = prefix.covered.match_counters();
    counters.push(("MATERIALIZE_DOMAIN_REGIONS".to_owned(), wire.regions.len() as i64));
    counters.push(("MATERIALIZE_FACES_MERGED".to_owned(), frames.len() as i64));
    counters.push(("MATERIALIZE_SEPARATORS_MERGED".to_owned(), prefix.covered.separators as i64));
    counters.push(("MATERIALIZE_MERGE_UNRESOLVED".to_owned(), prefix.covered.unresolved as i64));
    counters.push(("MATERIALIZE_FAN_FACES".to_owned(), frames.iter().filter(|frame| frame.is_fan()).count() as i64));
    counters.push(("MATERIALIZE_VERTEX_SOURCE_NAMES_DROPPED".to_owned(), prefix.mesh.notes.len() as i64));
    counters.extend(SHAPE_COUNTER_NAMES.iter().zip(shape).map(|(name, value)| ((*name).to_owned(), value)));
    counters.extend(table.counters.iter().map(|(name, value)| (name.to_string(), *value)));
    // `built.lift_counters`: the chord stations, then `_lift_counters`
    counters.extend(prefix.chords.counters());
    counters.extend(lift_counters);
    counters.extend(RUNG_COUNTERS.iter().map(|name| ((*name).to_owned(), tally.get(name) as i64)));
    counters.extend(shaped.counters.iter().map(|(name, value)| ((*name).to_owned(), *value as i64)));
    let uv = &shaped.uv_counters;
    counters.extend(uv.unfold.iter().map(|(name, value)| ((*name).to_owned(), *value)));
    for (name, value) in [(UV_COUNTER_NAMES[0], uv.interpolated), (UV_COUNTER_NAMES[1], uv.outside)] {
        if value != 0 {
            counters.push((name.to_owned(), value));
        }
    }
    counters.extend(UV_COUNTER_NAMES[2..].iter().zip(uv.measures).map(|(name, value)| ((*name).to_owned(), value)));
    // `_chord_counters` closes `_lift_counters` (after the silhouette's and the UV's), before the topology counters
    counters.extend(chord.counters.iter().cloned());
    // `settle_topology` reads the tally after the cut (its chord stations add only rung counters)
    counters.extend(planar_polygon_counters(tally));
    let articles = budget.articles();
    counters.extend(BUDGET_COUNTERS[..6].iter().zip(articles).map(|(name, value)| ((*name).to_owned(), value as i64)));
    counters.push((BUDGET_COUNTERS[6].to_owned(), budget.spent() as i64));

    // `built.lines`: the diagnostics (read by the assembly), the note of the pass, the names the mesh dropped
    let mut lines = diagnostics.lines;
    if !shaped.note.is_empty() {
        lines.push(shaped.note.clone());
    }
    lines.extend(prefix.mesh.notes.iter().cloned());
    let domain = Domain {
        patch_id,
        domain_id: &wire.identity.patch_domain_id,
        revision: &wire.identity.source_revision,
        alpha: run.alpha,
        alpha_text: run.alpha_text,
        chart_orientation: &wire.frame.chart_orientation,
        plane_normal: wire.frame.plane_normal,
        source_normal: wire.frame.source_normal,
        shell_counters: &wire.plan.shell_counters,
        shell_lines: &wire.plan.shell_lines,
        snap_notes: &facts.grid.snap_notes,
        topology_law: run.topology_law,
        uv_policy_id: run.uv_policy_id,
        copy_mark: CUT_RIGHT_COPY_MARK,
    };
    // `built.lift.offset_normals(_offset_vertices(batch))` when the lift has any: every vertex of the batch by its position
    let offset_normals = match normals.filter(|table| !table.is_empty()) {
        None => Vec::new(),
        Some(table) => {
            let mut found = Vec::with_capacity(shaped.rows.vertices.len());
            for vertex in &shaped.rows.vertices {
                let name = shaped.rows.text(vertex.key)?;
                let normal = vertex.xyz.as_ref().and_then(|position| table.get(position));
                let Some(normal) = normal else {
                    return declined(format!("the vertex {name:.80} has no offset normal at its position (the reference raises KeyError)"));
                };
                found.push((name.to_owned(), normal));
            }
            found
        }
    };
    // `certificate_of(parametric_inputs, batch, interval, parametric, bool(offset_normals), prepared, coverage)` after the counters: the roots of
    // the facts and the side cuts of a domain with a cut run on an unlimited budget of their own and the materialization's memory, so nothing of
    // them reaches the answer
    let certificate = match certify {
        None => None,
        Some(certify) => {
            let mut unlimited = WorkBudget::unlimited();
            let mut ctx = exact.ctx(&mut unlimited);
            let surface = side.as_mut().map(|sides| crate::certificate::Surface { sides, developable: !offset_normals.is_empty() });
            let Some(forms) = shaped.captured.as_ref() else {
                return Err(Decline::Internal("the tail kept no UV forms for the certificate".to_owned()));
            };
            let region_ids: Vec<&str> = wire.regions.iter().map(|region| region.region_id.as_str()).collect();
            let inputs = crate::certificate::Inputs {
                alpha: &coverage.alpha,
                scale: table.scale,
                interval: &interval,
                coverage,
                region_ids: &region_ids,
                templates: certify.templates,
                basis: (&wire.frame.basis_a, &wire.frame.basis_b),
                runs: &table.runs,
                forms,
                slope_memo: certify.slope_memo,
            };
            Some(crate::certificate::certificate_of(&mut ctx, prefix, &shaped.rows, &inputs, surface)?)
        }
    };
    let done = Materialized {
        rows: shaped.rows,
        mesh,
        offset_normals,
        counters,
        lines,
        diagnostic_ids: diagnostics.ids,
        interval: Some(interval),
        certificate,
        step_path: String::new(),
        clip_memo: clip_memo.to_owned(),
    };
    let commit = run.full_checks.then(|| crate::commit::Source {
        identity: [&wire.identity.source_revision, &wire.identity.decal_request_id, &wire.identity.patch_domain_id,
                   run.alpha_text, run.uv_policy_id, run.topology_law, run.lift_law, run.decal_offset],
        models: frames.iter().map(|frame| frame.station_model).collect(),
        cuts: &table.cuts,
    });
    answer(&domain, done, commit)
}

#[cfg(test)]
mod stations_memory_tests {
    use cftuv_canon::budget::{Operation, WorkBudget};
    use cftuv_canon::CanonError;
    use cftuv_core::num::UBig;
    use cftuv_prepared::StationsMemory;

    use super::Exact;

    /// STATIONS_MEMORY_REPLAYED_V1: a radicand that shares a prime with what the station table's count proved is factored by division after
    /// the replay (the other factor only needs its primality proof), where a cold memory runs Pollard-Brent on the whole of it and, under a
    /// cap the reference never reaches, runs out of budget - the decline the tick gave before the memory travelled with the price.
    #[test]
    fn the_station_memory_lets_the_exact_stages_strip_its_primes() {
        let (small, large) = (UBig::from(35_184_372_088_891u64), (UBig::ONE << 61usize) - UBig::ONE);
        let radicand = &small * &large;
        let stations = StationsMemory { primes: vec![small.clone()], ..StationsMemory::default() };
        let cap = 100_000;

        let mut cold = Exact::default();
        match cold.memory.squarefree_split_unsigned(&radicand, &mut WorkBudget::bounded(cap)) {
            Err(CanonError::Exhausted(exhausted)) => assert_eq!(exhausted.operation, Operation::PollardRhoBrent),
            other => panic!("a cold memory factors the whole radicand: {other:?}"),
        }

        let mut warm = Exact::after_stations(&stations);
        let mut budget = WorkBudget::bounded(cap);
        let split = warm.memory.squarefree_split_unsigned(&radicand, &mut budget).unwrap();
        assert_eq!(budget.pollard_attempts, 0, "the large factor needs its primality proof only");
        assert_eq!(split, (UBig::ONE, radicand.clone()));
        assert_eq!(warm.memory.export_state().known_primes, vec![small, large]);
    }

    /// The replay is the reference's `replay_factorization_memory`: every table in its order, entries already present untouched.
    #[test]
    fn the_replay_writes_every_table_of_the_station_memory() {
        let six = UBig::from(6u8);
        let pairs = vec![(UBig::from(2u8), 1), (UBig::from(3u8), 1)];
        let stations = StationsMemory {
            factorizations: vec![(six.clone(), pairs.clone())],
            squarefree: vec![(six.clone(), (UBig::ONE, six.clone()))],
            supports: vec![(six.clone(), vec![UBig::from(2u8), UBig::from(3u8)])],
            primes: vec![UBig::from(2u8), UBig::from(3u8)],
        };
        let state = Exact::after_stations(&stations).memory.export_state();
        assert_eq!(state.factorization, vec![(six.clone(), pairs)]);
        assert_eq!(state.squarefree, vec![(six.clone(), (UBig::ONE, six.clone()))]);
        assert_eq!(state.support, vec![(six, vec![UBig::from(2u8), UBig::from(3u8)])]);
        assert_eq!(state.known_primes, vec![UBig::from(2u8), UBig::from(3u8)]);
        assert_eq!(Exact::after_stations(&StationsMemory::default()).memory.lengths(), (0, 0, 0, 0));
    }
}
