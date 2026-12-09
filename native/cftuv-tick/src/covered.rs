//! The merged faces of a domain and their chord stations as the tick reads them off the wire (MATERIALIZE_PREFIX_TICK_V1): `domain._covered_regions`
//! with its coverage carrying the contours (the tick's coverage always does: the faces are the clip of the same call) and
//! `chord_station.station_chord_vertices` over its items, on the domain's exact layer.
//!
//! The merge is `cftuv_mesh::coalesce` (the core of COVERED_REGIONS_NATIVE_V1), the keys and the records are those of the pyo3 port
//! (`covered_regions.rs`), read here from the wire's partition, `owner_by_edge`, `ambiguous_owner_spans` and `source_chain_by_span`. The chord
//! stations read the binding the wire carries (`chord_row`, schema 3) and the station table's node names.
//!
//! What the reference names as a refusal of the domain (a face lost, an area that does not close, an owner without a line, a chord station that moves
//! area out of its region) is a decline here: the reference answers the width and names it itself. An exception of the exact layer is a decline too.

use std::collections::{HashMap, HashSet};

use cftuv_clip::point::{point_key, Point, PointKey};
use cftuv_core::coverage::doubled_shoelace;
use cftuv_core::exact::ExactCtx;
use cftuv_core::num::IBig;
use cftuv_core::rat::Rat;
use cftuv_core::sqrt_sum::SqrtSum;
use cftuv_mesh::coalesce::{integer_line_class, merge_same_chain_faces, CoalesceFace, MergePlan};
use cftuv_prepared::{ChordBinding, EdgeKey, Line, Name, Node, Region, StationTable};

use crate::coverage::RegionCoverage;
use crate::Decline;

/// The prefix of every decline of this module.
pub const COVERED_DECLINE: &str = "NOT_PORTED:COVERED_REGIONS";

fn declined<T>(text: impl std::fmt::Display) -> Result<T, Decline> {
    Err(Decline::Unsupported(format!("{COVERED_DECLINE}: {text}")))
}

/// `CoveredFaceV1` of the tick: a face of the coverage with its contour, or a merged face with its parts.
#[derive(Debug, Clone, PartialEq)]
pub struct CoveredFace {
    pub owner: EdgeKey,
    pub spec_id: String,
    pub instance_id: Option<String>,
    pub points: Vec<Point>,
    pub doubled_area: SqrtSum,
    pub chain_id: Option<Name>,
    pub merged_owners: Vec<EdgeKey>,
    pub parts: Vec<CoveredFace>,
}

/// One item of `_covered_regions`: the region (its index on the wire), the merged face and the line of its owner in the partition.
#[derive(Debug, Clone)]
pub struct CoveredItem {
    pub region: usize,
    pub face: CoveredFace,
    pub line: Line,
}

/// `(items, MergeStatsV1, FaceMatchV1)` of a domain without a loss, and the source keys of every region (`owner_by_edge` keys and the ambiguous spans).
#[derive(Debug, Default)]
pub struct Covered {
    pub items: Vec<CoveredItem>,
    pub source_keys: Vec<HashSet<EdgeKey>>,
    pub faces_in: usize,
    pub matched: usize,
    pub empty: usize,
    pub separators: usize,
    pub groups: usize,
    pub unresolved: usize,
}

impl Covered {
    /// `FaceMatchV1.counters()` of a match without a loss.
    pub fn match_counters(&self) -> Vec<(String, i64)> {
        let mut found = vec![
            ("MATERIALIZE_FACES_IN".to_owned(), self.faces_in as i64),
            ("MATERIALIZE_FACES_CONTOURED".to_owned(), self.matched as i64),
            ("MATERIALIZE_FACES_EMPTY_AFTER_CLIP".to_owned(), self.empty as i64),
            ("MATERIALIZE_FACES_LOST".to_owned(), 0),
        ];
        for reason in ["CONTOUR_MISSING", "OWNER_MISMATCH", "SHORT_CONTOUR_WITH_AREA"] {
            found.push((format!("MATERIALIZE_FACES_LOST_{reason}"), 0));
        }
        found.push(("MATERIALIZE_CONTOURS_WITHOUT_FACE".to_owned(), 0));
        found
    }
}

/// `undirected_span(owner)`: the key of the source edge without its direction, `None` without a segment.
fn undirected_span(owner: &[i64]) -> Option<[i64; 4]> {
    if owner.len() != 4 || (owner[0] == owner[2] && owner[1] == owner[3]) {
        return None;
    }
    if (owner[0], owner[1]) <= (owner[2], owner[3]) {
        Some([owner[0], owner[1], owner[2], owner[3]])
    } else {
        Some([owner[2], owner[3], owner[0], owner[1]])
    }
}

fn owner_values(owner: &[i64]) -> Vec<IBig> {
    owner.iter().map(|item| IBig::from(*item)).collect()
}

/// One face of the match with a contour of three points or more, and what the merge needs of it.
struct Matched<'a> {
    face: &'a crate::coverage::CoveredFace,
    owner: Vec<IBig>,
    chain: Option<Name>,
    group: Option<u32>,
    keys: Vec<u32>,
    natives: Vec<Point>,
}

/// `match_region_faces` and `_merge_key` of one region: the faces with a contour (a short contour must have a zero area), grouped, and the points of
/// the faces in a group of two or more numbered by `point_key`.
fn match_region<'a>(covered: &'a RegionCoverage, spans: &HashMap<[i64; 4], Name>) -> Result<(Vec<Matched<'a>>, usize), Decline> {
    let mut faces = Vec::with_capacity(covered.faces.len());
    let mut empty = 0;
    for face in &covered.faces {
        if face.points.len() < 3 {
            if face.doubled_area.is_zero() {
                empty += 1;
                continue;
            }
            return declined("a short contour with an area (SHORT_CONTOUR_WITH_AREA: the reference names it)");
        }
        let chain = undirected_span(&face.owner).and_then(|span| spans.get(&span).cloned());
        faces.push(Matched { face, owner: owner_values(&face.owner), chain, group: None, keys: Vec::new(), natives: Vec::new() });
    }
    type MergeKey = ((Rat, Rat, Rat), Name, String, Option<String>);
    let mut groups: HashMap<MergeKey, u32> = HashMap::new();
    let mut sizes: Vec<usize> = Vec::new();
    for face in &mut faces {
        let (Some(line), Some(chain)) = (integer_line_class(&face.owner), face.chain.clone()) else {
            continue;
        };
        let next = groups.len() as u32;
        let group = *groups.entry((line, chain, face.face.spec_id.clone(), face.face.instance_id.clone())).or_insert(next);
        if group as usize == sizes.len() {
            sizes.push(0);
        }
        sizes[group as usize] += 1;
        face.group = Some(group);
    }
    let mut numbers: HashMap<PointKey, u32> = HashMap::new();
    for face in &mut faces {
        if !face.group.is_some_and(|group| sizes[group as usize] >= 2) {
            continue;
        }
        for point in &face.face.points {
            let next = numbers.len() as u32;
            face.keys.push(*numbers.entry(point_key(point)).or_insert(next));
            face.natives.push(point.clone());
        }
    }
    Ok((faces, empty))
}

fn plain(face: &Matched<'_>) -> CoveredFace {
    let named = face.face;
    CoveredFace {
        owner: named.owner.clone(),
        spec_id: named.spec_id.clone(),
        instance_id: named.instance_id.clone(),
        points: named.points.clone(),
        doubled_area: named.doubled_area.clone(),
        chain_id: face.chain.clone(),
        merged_owners: Vec::new(),
        parts: Vec::new(),
    }
}

/// The final faces of a region (`merged` of the reference) in its order, the area check, and the line of every final owner.
fn final_faces(region: &Region, covered: &RegionCoverage, faces: &[Matched<'_>], plan: &MergePlan) -> Result<Vec<(CoveredFace, Line)>, Decline> {
    let Some(partition) = region.partition.as_ref() else {
        return declined("REGION_WITHOUT_PARTITION (the reference names it)");
    };
    let mut lines: HashMap<&EdgeKey, Option<&Line>> = HashMap::new();
    for face in &partition.faces {
        lines.insert(&face.owner, face.line.as_ref());
    }
    let by_position: HashMap<usize, usize> = plan.merged.iter().enumerate().map(|(index, (at, _))| (*at, index)).collect();
    let mut found = Vec::new();
    let mut total = SqrtSum::zero();
    for index in 0..faces.len() {
        if plan.dropped[index] {
            continue;
        }
        let face = match by_position.get(&index) {
            None => {
                total = total.add(&faces[index].face.doubled_area);
                plain(&faces[index])
            }
            Some(merge) => {
                let merged = &plan.merged[*merge].1;
                // `block[0].doubled_area + ...`: the first area, the others added to it
                let mut area = faces[merged.members[0]].face.doubled_area.clone();
                for member in &merged.members[1..] {
                    area = area.add(&faces[*member].face.doubled_area);
                }
                for member in &merged.members {
                    total = total.add(&faces[*member].face.doubled_area);
                }
                let primary = plain(&faces[merged.primary]);
                CoveredFace {
                    points: merged.contour.iter().map(|(at, position)| faces[*at].face.points[*position].clone()).collect(),
                    doubled_area: area,
                    merged_owners: merged.merged_owners.iter().map(|at| faces[*at].face.owner.clone()).collect(),
                    parts: merged.members.iter().map(|at| plain(&faces[*at])).collect(),
                    ..primary
                }
            }
        };
        found.push(face);
    }
    if !total.sub(&covered.doubled_area).is_zero() {
        return declined("AREA_DOES_NOT_CLOSE (the reference names it)");
    }
    let mut items = Vec::with_capacity(found.len());
    for face in found {
        match lines.get(&face.owner) {
            Some(Some(line)) => {
                let line = (*line).clone();
                items.push((face, line));
            }
            Some(None) => return declined("an owner whose partition face has no line (the reference raises on it)"),
            None => return declined("an owner without a line in its partition (the reference raises KeyError)"),
        }
    }
    Ok(items)
}

/// `_covered_regions(prepared, coverage, table, spans, budget, clock)` over the regions of the wire and the coverage of the tick (one record per
/// region, in the wire's order), the merges on `ctx`.
pub fn covered_regions(
    ctx: &mut ExactCtx<'_>,
    regions: &[Region],
    coverage: &[RegionCoverage],
    spans: &[(Name, Vec<([i64; 4], Name)>)],
) -> Result<Covered, Decline> {
    if coverage.len() != regions.len() || coverage.iter().enumerate().any(|(index, record)| record.region != index) {
        return declined("the coverage is not one record per prepared region in the wire's order");
    }
    let by_region: HashMap<&str, HashMap<[i64; 4], Name>> =
        spans.iter().map(|(region, keys)| (&**region, keys.iter().map(|(key, chain)| (*key, chain.clone())).collect())).collect();
    let empty_spans = HashMap::new();
    let mut found = Covered::default();
    for (index, (region, covered)) in regions.iter().zip(coverage).enumerate() {
        if region.partition.is_none() {
            return declined("REGION_WITHOUT_PARTITION (the reference names it)");
        }
        let (faces, empty) = match_region(covered, by_region.get(region.region_id.as_str()).unwrap_or(&empty_spans))?;
        let shapes: Vec<CoalesceFace<'_>> =
            faces.iter().map(|face| CoalesceFace { group: face.group, owner: &face.owner, keys: &face.keys, points: &face.natives }).collect();
        let plan = match merge_same_chain_faces(ctx, &shapes) {
            Ok(plan) => plan,
            Err(error) => return declined(format!("the merge of {:.80} refused ({error:?}); the reference raises it", region.region_id)),
        };
        for (face, line) in final_faces(region, covered, &faces, &plan)? {
            found.items.push(CoveredItem { region: index, face, line });
        }
        let mut keys: HashSet<EdgeKey> = region.owner_by_edge.iter().map(|(key, _)| key.clone()).collect();
        keys.extend(region.ambiguous_owner_spans.iter().cloned());
        found.source_keys.push(keys);
        found.faces_in += covered.faces.len();
        found.matched += faces.len();
        found.empty += empty;
        found.separators += plan.separators;
        found.groups += plan.groups;
        found.unresolved += plan.unresolved;
    }
    Ok(found)
}

/// `SKIPPED_*` reasons of `_skip_reason`.
pub const REASON_NOT_MONOTONE: &str = "NOT_MONOTONE";
pub const REASON_NODE_SHARED: &str = "NODE_NAMES_ANOTHER_VERTEX";
pub const REASON_SLIDE: &str = "SLIDE_BEYOND_HALF_STEP";

/// `ChordStationsV1` of the tick.
#[derive(Debug, Clone, PartialEq)]
pub struct ChordStations {
    /// `names`: `(region index, station point, vertex id)` of every stationed vertex its region names itself, in the table's order.
    pub names: Vec<(usize, Point, Name)>,
    pub total: usize,
    pub placed: usize,
    pub at_node: usize,
    pub not_in_coverage: usize,
    pub faces: usize,
    /// `(chain id, reason, vertices)` of every chain left on the nodes, by chain id.
    pub skipped: Vec<(Name, &'static str, usize)>,
    pub largest_slide: Rat,
}

impl Default for ChordStations {
    fn default() -> ChordStations {
        ChordStations { names: Vec::new(), total: 0, placed: 0, at_node: 0, not_in_coverage: 0, faces: 0, skipped: Vec::new(), largest_slide: Rat::zero() }
    }
}

impl ChordStations {
    fn skipped_vertices(&self, reason: &str) -> i64 {
        self.skipped.iter().filter(|(_, name, _)| *name == reason).map(|(_, _, count)| *count as i64).sum()
    }

    /// `ChordStationsV1.placed_note()`.
    pub fn placed_note(&self) -> String {
        let slide = cftuv_core::pyfloat::rat_to_f64(&self.largest_slide).unwrap_or(f64::INFINITY);
        format!(
            "{} of {} chain-internal source vertices stationed on their chord at the exact Gram projection (law SOURCE_VERTEX_STATIONED_ON_CHORD_V1); \
             {} faces restationed; largest slide {} chord steps",
            self.placed,
            self.total,
            self.faces,
            format_g6(slide)
        )
    }

    /// `ChordStationsV1.skipped_note()`: the chains left on the nodes by name and the vertices no face reached.
    pub fn skipped_note(&self) -> String {
        let mut parts = Vec::new();
        if !self.skipped.is_empty() {
            let shown: Vec<String> = self.skipped.iter().take(6).map(|(chain, reason, count)| format!("{chain}:{reason}({count})")).collect();
            let more = self.skipped.len().saturating_sub(6);
            let mut text = format!("{} straight chains keep their internal vertices on lattice nodes: {}", self.skipped.len(), shown.join(", "));
            if more > 0 {
                text.push_str(&format!(" (+{more} more)"));
            }
            parts.push(text);
        }
        if self.not_in_coverage > 0 {
            parts.push(format!("{} chain-internal source vertices have no face at their node: nothing to station", self.not_in_coverage));
        }
        parts.join("; ")
    }
    /// `ChordStationsV1.counters()`.
    pub fn counters(&self) -> Vec<(String, i64)> {
        [
            ("MATERIALIZE_CHORD_STATIONS_TOTAL", self.total as i64),
            ("MATERIALIZE_CHORD_STATIONS_PLACED", self.placed as i64),
            ("MATERIALIZE_CHORD_STATIONS_AT_NODE", self.at_node as i64),
            ("MATERIALIZE_CHORD_STATIONS_NOT_IN_COVERAGE", self.not_in_coverage as i64),
            ("MATERIALIZE_CHORD_STATIONS_SKIPPED_NOT_MONOTONE", self.skipped_vertices(REASON_NOT_MONOTONE)),
            ("MATERIALIZE_CHORD_STATIONS_SKIPPED_NODE_NAMES_ANOTHER_VERTEX", self.skipped_vertices(REASON_NODE_SHARED)),
            ("MATERIALIZE_CHORD_STATIONS_SKIPPED_SLIDE_BEYOND_HALF_STEP", self.skipped_vertices(REASON_SLIDE)),
            ("MATERIALIZE_CHORD_STATIONS_FACES_RESTATIONED", self.faces as i64),
        ]
        .into_iter()
        .map(|(name, value)| (name.to_owned(), value))
        .collect()
    }
}

/// A station of a vertex: its name, the point of the chord and its slide from the node in chord steps.
struct Target {
    vertex_id: Name,
    point: Point,
    slide: Rat,
}

fn rat_of(value: i64) -> Rat {
    Rat::from_int(IBig::from(value))
}

/// `_plan(binding, table)`: the targets by node, the total, the vertices at their node and the chains left on the nodes.
fn plan(binding: &ChordBinding, table: &StationTable) -> Result<(HashMap<Node, Target>, usize, usize, Vec<(Name, &'static str, usize)>), Decline> {
    let mut claims: HashMap<Node, HashSet<&str>> = HashMap::new();
    for chain in &binding.chains {
        for item in &chain.assignments {
            claims.entry(item.node).or_default().insert(&*item.vertex_id);
        }
    }
    for ((_region, node), vertex_id) in &table.node_vertex_ids {
        if let (Some(vertex_id), Some(found)) = (vertex_id, claims.get_mut(node)) {
            found.insert(&**vertex_id);
        }
    }
    let half = Rat::reduced(IBig::ONE, cftuv_core::num::UBig::from(2u8));
    let factor = 1i64.checked_shl(binding.refinement_power).filter(|_| binding.refinement_power < 63);
    let Some(factor) = factor else {
        return declined("a refinement power beyond an i64");
    };
    let mut targets = HashMap::new();
    let mut skipped = Vec::new();
    let (mut total, mut at_node) = (0, 0);
    for chain in &binding.chains {
        let assignments = &chain.assignments;
        total += assignments.len();
        let mut sequence = vec![Rat::zero()];
        sequence.extend(assignments.iter().map(|item| item.projection.clone()));
        sequence.push(rat_of(chain.refined_span));
        let reason = if sequence.windows(2).any(|pair| pair[1] <= pair[0]) {
            Some(REASON_NOT_MONOTONE)
        } else if assignments.iter().any(|item| abs(&item.projection.sub(&rat_of(item.selected))) > half) {
            Some(REASON_SLIDE)
        } else if assignments.iter().any(|item| claims.get(&item.node).map_or(0, HashSet::len) != 1) {
            Some(REASON_NODE_SHARED)
        } else {
            None
        };
        if let Some(reason) = reason {
            skipped.push((chain.chain_id.clone(), reason, assignments.len()));
            continue;
        }
        let (Some(anchor_x), Some(anchor_y)) = (chain.base_start.0.checked_mul(factor), chain.base_start.1.checked_mul(factor)) else {
            return declined("a chord anchor beyond an i64");
        };
        for item in assignments {
            let selected = rat_of(item.selected);
            if item.projection == selected {
                at_node += 1;
                continue;
            }
            let x = rat_of(anchor_x).add(&item.projection.mul(&rat_of(chain.direction.0)));
            let y = rat_of(anchor_y).add(&item.projection.mul(&rat_of(chain.direction.1)));
            let slide = abs(&item.projection.sub(&selected));
            targets.insert(item.node, Target { vertex_id: item.vertex_id.clone(), point: (SqrtSum::rational(&x), SqrtSum::rational(&y)), slide });
        }
    }
    Ok((targets, total, at_node, skipped))
}

fn abs(value: &Rat) -> Rat {
    if value.signum() < 0 {
        value.neg()
    } else {
        value.clone()
    }
}

/// `lattice_node(point)`: the integer node of a point, `None` off the nodes.
fn lattice_node(point: &Point) -> Option<Node> {
    let mut node = [0i64; 2];
    for (slot, coordinate) in node.iter_mut().zip([&point.0, &point.1]) {
        let value = coordinate.as_rational()?;
        let value = value.value();
        if !value.is_integer() {
            return None;
        }
        *slot = i64::try_from(value.numerator().clone()).ok()?;
    }
    Some((node[0], node[1]))
}

/// `_restation(face, targets, found)`: the face with its contour and its parts' contours on their stations, and whether anything moved.
fn restation(face: &CoveredFace, targets: &HashMap<Node, Target>, found: &mut HashSet<Node>, products: &mut cftuv_core::products::ProductMemo) -> Option<CoveredFace> {
    let mut moved = false;
    let points: Vec<Point> = face
        .points
        .iter()
        .map(|point| match lattice_node(point).and_then(|node| targets.get(&node).map(|target| (node, target))) {
            Some((node, target)) => {
                found.insert(node);
                moved = true;
                target.point.clone()
            }
            None => point.clone(),
        })
        .collect();
    let parts: Vec<Option<CoveredFace>> = face.parts.iter().map(|part| restation(part, targets, found, products)).collect();
    if !moved && parts.iter().all(Option::is_none) {
        return None;
    }
    let mut area = face.doubled_area.clone();
    if moved {
        let after = doubled_shoelace(&points.iter().collect::<Vec<_>>(), products);
        let before = doubled_shoelace(&face.points.iter().collect::<Vec<_>>(), products);
        area = area.add(&after).sub(&before);
    }
    Some(CoveredFace {
        points,
        doubled_area: area,
        parts: parts.into_iter().zip(&face.parts).map(|(moved, part)| moved.unwrap_or_else(|| part.clone())).collect(),
        ..face.clone()
    })
}

/// `station_chord_vertices(prepared, items, table)`: the items with their chord-internal source vertices on their stations, and the numbers.
/// `region_ids[i]` is the id of wire region `i`.
pub fn station_chord_vertices(
    binding: Option<&ChordBinding>,
    table: &StationTable,
    region_ids: &[&str],
    items: &mut [CoveredItem],
    products: &mut cftuv_core::products::ProductMemo,
) -> Result<ChordStations, Decline> {
    let Some(binding) = binding else {
        return Ok(ChordStations::default());
    };
    let (targets, total, at_node, skipped) = plan(binding, table)?;
    let mut found: HashSet<Node> = HashSet::new();
    let mut drift: HashMap<usize, SqrtSum> = HashMap::new();
    let mut faces = 0;
    if !targets.is_empty() {
        for item in items.iter_mut() {
            if let Some(moved) = restation(&item.face, &targets, &mut found, products) {
                faces += 1;
                let shift = moved.doubled_area.sub(&item.face.doubled_area);
                let entry = drift.entry(item.region).or_insert_with(SqrtSum::zero);
                *entry = entry.add(&shift);
                item.face = moved;
            }
        }
    }
    let mut open: Vec<&str> = drift.iter().filter(|(_, value)| !value.is_zero()).map(|(region, _)| region_ids[*region]).collect();
    if !open.is_empty() {
        open.sort_unstable();
        return declined(format!("{}:CHORD_STATION_AREA_DOES_NOT_CLOSE (the reference names COVERAGE_FACE_LOST)", open[0]));
    }
    let index_of: HashMap<&str, usize> = region_ids.iter().enumerate().map(|(index, name)| (*name, index)).collect();
    let mut names = Vec::new();
    for ((region, node), vertex_id) in &table.node_vertex_ids {
        let (Some(target), Some(vertex_id)) = (targets.get(node), vertex_id) else {
            continue;
        };
        if found.contains(node) && *vertex_id == target.vertex_id {
            let Some(index) = index_of.get(&**region) else {
                return declined("a node name of a region the wire does not prepare");
            };
            names.push((*index, target.point.clone(), vertex_id.clone()));
        }
    }
    let largest_slide = found.iter().map(|node| &targets[node].slide).max().cloned().unwrap_or_else(Rat::zero);
    Ok(ChordStations {
        names,
        total,
        placed: found.len(),
        at_node,
        not_in_coverage: targets.len() - found.len(),
        faces,
        skipped,
        largest_slide,
    })
}

/// `format(value, '.6g')` of CPython for a float: six significant digits, the fixed form for exponents in `[-4, 6)`, trailing zeros dropped.
pub fn format_g6(value: f64) -> String {
    format_g(value, 6)
}

/// `format(value, '.<precision>g')` of CPython for a float: `precision` significant digits (at least one), the fixed form for exponents in
/// `[-4, precision)`, trailing zeros dropped.
pub fn format_g(value: f64, precision: usize) -> String {
    let precision = precision.max(1);
    if value.is_nan() {
        return "nan".to_owned();
    }
    if value.is_infinite() {
        return if value > 0.0 { "inf" } else { "-inf" }.to_owned();
    }
    if value == 0.0 {
        return if value.is_sign_negative() { "-0" } else { "0" }.to_owned();
    }
    let strip = |text: String| -> String {
        if text.contains('.') {
            text.trim_end_matches('0').trim_end_matches('.').to_owned()
        } else {
            text
        }
    };
    let scientific = format!("{value:.*e}", precision - 1);
    let (mantissa, exponent) = scientific.split_once('e').unwrap_or((&scientific, "0"));
    let exponent: i32 = exponent.parse().unwrap_or(0);
    if (-4..precision as i32).contains(&exponent) {
        strip(format!("{value:.*}", (precision as i32 - 1 - exponent) as usize))
    } else {
        format!("{}e{}{:02}", strip(mantissa.to_owned()), if exponent < 0 { '-' } else { '+' }, exponent.abs())
    }
}