//! The drag certificate of a domain on the exact plane (B3g, TICK_CERTIFICATE_FLAT_V1): `parametric.certificate_of` for the lift `PlaneLiftV1`
//! without a cut and outside the exact mode, on the tick's rows, with the step memo of `step._step_domain` that gives it its templates.
//!
//! The step memo ([`StepMemo`]): the certificates of the widths recorded so far, newest first, at most [`CERTIFICATE_LIMIT`]. A width strictly
//! inside one's coverage interval reads that certificate's templates (recorded at ITS width: the limits of a cut point are that width's floats);
//! another records the templates of its own coverage (`coverage::recorded_coverage`); after [`TEMPLATE_ATTEMPT_LIMIT`] materialized widths without a
//! certificate, and none recorded, no certificate is ordered (`FALLBACK:TEMPLATE_UNAVAILABLE`).
//!
//! The certificate: the window (the alpha interval CERTIFIED), the slopes of the moving points of the coverage from the templates (`point_slopes_of`,
//! `key_slopes_of`), the slopes of the facts (`fact_slopes`), then the arrays in the batch's order: the position slopes (`_plane_slope` read as
//! `_float`), the limits and floors of every vertex (VERTEX_ALPHA_LIMITS_V1) and the loops (the UV forms of `uv_straighten` over the physical slopes,
//! `uniform_uv_slopes`). A refusal of the reference is the certificate without numbers (`unavailable`) under its name; an input the rows do not
//! carry is a decline.
//!
//! The label of the slope memory (`certificate.memo`, PARAMETRIC_SLOPE_MEMO_V1) says what the tick did: it keeps no slope memory and computes every
//! slope (`MISS` once the slopes of the facts are asked, `NOT_REACHED` before), or the memory is switched off (`OFF`). It is a label of the run, like
//! `clip_memo` (TICK_BYTES_NORMALIZED_V1); nothing branches on it.

use std::collections::{HashMap, VecDeque};
use std::sync::Arc;

use cftuv_canon::fxhash::FxBuild;
use cftuv_core::coverage_template::{TemplateFace, TemplateItem};
use cftuv_core::exact::ExactCtx;
use cftuv_core::rat::Rat;
use cftuv_core::sqrt_sum::{IntForm, SqrtSum};
use cftuv_prepared::StationRun;
use cftuv_silhouette::pymath::rat_of_float;

use crate::assemble::BatchRows;
use crate::buffers::{AlphaInterval, Certificate};
use crate::certificate_surface::{clip_slopes, moving_facts, surface_position, ClipSlopes, SideCuts, PARAM_DEVELOPABLE_OFFSET};
use crate::coverage::{DomainCoverage, Recorded};
use crate::fact_slopes::{binary64, fact_slopes, same, FactFace, FactRows};
use crate::interval::CERTIFIED;
use crate::keys::Key;
use crate::prefix::Prefix;
use crate::shaped::Forms;
use crate::straight_uv::Form;
use crate::Decline;

/// `parametric.PARAMETRIC_LAW` and the names of the refusals a flat certificate can give.
pub const PARAMETRIC_LAW: &str = "AFFINE_DRAG_CERTIFICATE_V1";
pub const PARAM_WINDOW_NOT_CERTIFIED: &str = "PARAM_WINDOW_NOT_CERTIFIED";
pub const PARAM_TEMPLATE_UNAVAILABLE: &str = "PARAM_TEMPLATE_UNAVAILABLE";
pub const PARAM_POINT_SLOPE_AMBIGUOUS: &str = "PARAM_POINT_SLOPE_AMBIGUOUS";
pub const PARAM_IDENTITY_AT_POINT: &str = "PARAM_IDENTITY_AT_POINT";
pub const PARAM_FACT_UNRESOLVED: &str = "PARAM_FACT_UNRESOLVED";
/// `step.CERTIFICATE_LIMIT`, `step.TEMPLATE_ATTEMPT_LIMIT`.
pub const CERTIFICATE_LIMIT: usize = 3;
pub const TEMPLATE_ATTEMPT_LIMIT: u32 = 3;
/// `parametric.MEMO_MISS`, `MEMO_OFF`, `MEMO_NOT_REACHED`: the labels of the slope memory the tick writes ([`MEMO_LABELS_WRITTEN`]; a host test
/// pins them inside `parametric.MEMO_LABELS`).
pub const MEMO_MISS: &str = "MISS";
pub const MEMO_OFF: &str = "OFF";
pub const MEMO_NOT_REACHED: &str = "NOT_REACHED";
pub const MEMO_LABELS_WRITTEN: [&str; 3] = [MEMO_MISS, MEMO_OFF, MEMO_NOT_REACHED];
/// The decline of a recording width whose template the native recorder leaves to the oracle (`coverage_template::Yield`): the tick does not run
/// `build_template`.
pub const TEMPLATE_RECORD_DECLINE: &str = "NOT_PORTED:TEMPLATE_RECORD";
/// The yields of the native recorder on which the oracle's `build_template` answers `None` too (a face of fewer than three points under a moving
/// front, the front on a vertex, its own check) or raises what `_Recorder.coverage` turns into no template (`except Exception`, `TEMPLATE_ERROR`:
/// `ZeroDivisionError` of a zero root, `OverflowError` of a float conversion; TICK_TEMPLATE_ERROR_YIELDS_V1): the recorder refuses the partition
/// (`_Recorder.refused`), it records no template. Every other yield (`PRIME_NOT_IN_MEMORY`, ...) the oracle records by `build_template`.
pub const ORACLE_NONE_YIELDS: [&str; 5] = ["FACE_BELOW_THREE_POINTS", "FRONT_ON_A_VERTEX", "SELF_CHECK_FAILED", "FLOAT_ROOT_ZERO", "FLOAT_OVERFLOW"];
/// `parametric._IDENTITY_TEXTS` by the kind of a refusal of the facts.
const IDENTITY_TEXTS: [&str; 3] = [
    "rung vertex {key} in region {region}: r slopes differ",
    "rung vertex {key} in region {region}: the station sum moves",
    "vertex {key} in region {region}: equal answers with different slopes",
];

/// The templates of one recording width: per region of the wire, the faces of its partition's template (`None`: the region has none).
pub type Templates = Arc<Vec<Option<Vec<TemplateFace>>>>;

/// `StepCertificateV1` as the tick reads it: the coverage interval of its width (exact: the `Fraction` of each binary64 end) and its templates.
struct StepCertificate {
    low: Rat,
    high: Option<Rat>,
    templates: Templates,
}

impl StepCertificate {
    /// `covers(alpha)`: `Fraction(low) < alpha and (high is None or alpha < Fraction(high))`.
    fn covers(&self, alpha: &Rat) -> bool {
        self.low < *alpha && self.high.as_ref().is_none_or(|high| alpha < high)
    }
}

/// What the step of a width does (`_step_domain`).
pub enum StepPlan {
    /// A certificate covers the width: the certificate of the width reads its templates.
    Hit(Templates),
    /// The width records the templates of its own coverage.
    Record,
    /// `FALLBACK:TEMPLATE_UNAVAILABLE` (`_full`): no certificate at this width.
    Full,
}

/// The entry of the reference's memo a recording width writes (`memo.put`): the certificates of `("step", lift law, topology law)` or its
/// `"attempts"`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StepPut {
    Certificates,
    Attempts,
}

/// The step memory of one domain (`memo.fetch(("step", ...))` and its attempts).
#[derive(Default)]
pub struct StepMemo {
    certificates: VecDeque<StepCertificate>,
    attempts: u32,
}

impl StepMemo {
    /// The plan of a width: the newest certificate that covers it, else a recording, else (attempts spent, none recorded) no certificate.
    pub fn plan(&self, alpha: &Rat) -> StepPlan {
        if let Some(chosen) = self.certificates.iter().find(|item| item.covers(alpha)) {
            return StepPlan::Hit(chosen.templates.clone());
        }
        if self.attempts >= TEMPLATE_ATTEMPT_LIMIT && self.certificates.is_empty() {
            return StepPlan::Full;
        }
        StepPlan::Record
    }

    /// `_recorded` after a recording width answered: the certificate of the width when it materialized, its coverage interval is CERTIFIED and every
    /// region recorded a template; else, when it materialized, one attempt more. A width that did not materialize changes nothing. The answer is the
    /// entry the reference wrote (`memo.put`), for the memo's entry limit (`domain::MEMO_ENTRY_LIMIT`).
    pub fn recorded(&mut self, materialized: bool, bounds: Option<&AlphaInterval>, templates: &Templates) -> Result<Option<StepPut>, Decline> {
        if !materialized {
            return Ok(None);
        }
        let complete = templates.iter().all(Option::is_some);
        match bounds.filter(|bounds| bounds.status == CERTIFIED && complete) {
            Some(bounds) => {
                let unread = || Decline::Internal("the coverage interval has an end without an exact value".to_owned());
                let low = rat_of_float(bounds.low).ok_or_else(unread)?;
                let high = match bounds.high {
                    Some(high) => Some(rat_of_float(high).ok_or_else(unread)?),
                    None => None,
                };
                self.certificates.push_front(StepCertificate { low, high, templates: templates.clone() });
                self.certificates.truncate(CERTIFICATE_LIMIT);
                Ok(Some(StepPut::Certificates))
            }
            None => {
                self.attempts += 1;
                Ok(Some(StepPut::Attempts))
            }
        }
    }

    /// The reference's memo evicted the entry (`MEMO_ENTRY_LIMIT`, oldest first): `memo.fetch` answers nothing for it from then on.
    pub fn forget(&mut self, put: StepPut) {
        match put {
            StepPut::Certificates => self.certificates.clear(),
            StepPut::Attempts => self.attempts = 0,
        }
    }

    /// Certificates kept and attempts made (the probes read them).
    pub fn sizes(&self) -> (usize, u32) {
        (self.certificates.len(), self.attempts)
    }
}

/// The templates of a recording width from what the recorder made of every region: a yield on which the oracle answers `None` is a refused
/// partition (no template), any other is a decline by name (`NOT_PORTED:TEMPLATE_RECORD:<yield>`).
pub fn recorded_templates(recorded: Vec<Option<Recorded>>) -> Result<Templates, Decline> {
    let mut templates = Vec::with_capacity(recorded.len());
    for item in recorded {
        templates.push(match item {
            None => None,
            Some(Ok(faces)) => Some(faces),
            Some(Err(why)) if ORACLE_NONE_YIELDS.contains(&why) => None,
            Some(Err(why)) => return Err(Decline::Unsupported(format!("{TEMPLATE_RECORD_DECLINE}:{why}"))),
        });
    }
    Ok(Arc::new(templates))
}

/// What the certificate reads besides the prefix and the batch.
pub struct Inputs<'a> {
    /// The width in metres (`coverage.alpha`) and `int(table.scale)`.
    pub alpha: &'a Rat,
    pub scale: i64,
    pub interval: &'a AlphaInterval,
    pub coverage: &'a DomainCoverage,
    /// The region ids of the wire, by index.
    pub region_ids: &'a [&'a str],
    pub templates: &'a [Option<Vec<TemplateFace>>],
    pub basis: (&'a [Rat; 3], &'a [Rat; 3]),
    /// The runs of the station table (`frame.run` indexes them).
    pub runs: &'a [StationRun],
    /// `uv_forms` of `map_straight_uv` (one form per emitted slot).
    pub forms: &'a Forms,
    /// `parametric_memo_enabled()` (the edge reads the switch): else the label is `OFF`.
    pub slope_memo: bool,
}

/// A refusal of the reference: `(name, detail)`.
type Refused = (&'static str, String);

/// The cut of a domain lifted onto its source triangles (TICK_CERTIFICATE_SURFACE_V1): what the side cuts read and whether the lift has offset
/// normals (`developable = bool(offset_normals)`).
pub(crate) struct Surface<'s, 'p> {
    pub sides: &'s mut SideCuts<'p>,
    pub developable: bool,
}

/// `_point_identity(point)`: the canonical form of both coordinates.
type Identity = (IntForm, IntForm);

fn identity(point: &(SqrtSum, SqrtSum)) -> Identity {
    (point.0.canonical_form().clone(), point.1.canonical_form().clone())
}

/// One moving point of the coverage: its slope and the limits of the template item that named it last (`_cut_point_limits` by the identity of
/// that item's slope object, and the objects are fresh per item).
struct Moving<'t> {
    slope: &'t (SqrtSum, SqrtSum),
    limits: Option<(f64, f64)>,
}

/// `point_slopes_of(prepared, coverage, templates)`: the moving points of the coverage by identity, or the reference's refusal.
fn moving_points<'t>(inputs: &Inputs<'t>) -> Result<HashMap<Identity, Moving<'t>, FxBuild>, Refused> {
    let mut table: HashMap<Identity, Moving<'t>, FxBuild> = HashMap::default();
    for region in &inputs.coverage.regions {
        let id = inputs.region_ids.get(region.region).copied().unwrap_or("");
        let Some(Some(template)) = inputs.templates.get(region.region) else {
            return Err((PARAM_TEMPLATE_UNAVAILABLE, format!("region {id}")));
        };
        if template.len() != region.faces.len() {
            return Err((PARAM_TEMPLATE_UNAVAILABLE, format!("region {id}")));
        }
        for (pattern, covered) in template.iter().zip(&region.faces) {
            let TemplateFace::Cut(items) = pattern else { continue };
            if items.len() != covered.points.len() {
                return Err((PARAM_TEMPLATE_UNAVAILABLE, format!("region {id}: the template and the contour disagree")));
            }
            for (item, point) in items.iter().zip(&covered.points) {
                let TemplateItem::Cut(cut) = item else { continue };
                let key = identity(point);
                if let Some(known) = table.get(&key) {
                    if !(same(&known.slope.0, &cut.slope.0) && same(&known.slope.1, &cut.slope.1)) {
                        return Err((PARAM_POINT_SLOPE_AMBIGUOUS, format!("region {id}")));
                    }
                }
                table.insert(key, Moving { slope: &cut.slope, limits: cut.limits });
            }
        }
    }
    Ok(table)
}

/// The rows of `_fact_slopes_of` as the edge numbers them (`materialize_hot_op.fact_slopes`): a run by its id and by its row of the table, a line
/// by its object (the owner's line in its region, `lines = {face.owner: face.line}`), a root by `line.q` (`_fact_roots`, in the order of first
/// appearance). The roots run on `ctx`, the materialization's exact context on an unlimited budget after the answer's counters
/// (CERTIFICATE_ROOTS_WARM_V1): its memory holds what the station table and the exact mesh proved, as the reference's process memory does. On a
/// cold memory a root over a radicand whose prime the station table proved ran Pollard-Brent again on every tick (290 ms a width on one curved
/// domain of cover008); the root is the same either way.
fn fact_rows(ctx: &mut ExactCtx<'_>, prefix: &Prefix, runs: &[StationRun], key_slope: &[Option<&Moving<'_>>]) -> Result<FactRows, Decline> {
    if prefix.covered.items.len() != prefix.frames.len() || prefix.mesh.cycles.len() != prefix.frames.len() {
        return Err(Decline::Internal("the frame faces, the covered items and the cycles are not parallel".to_owned()));
    }
    let mut rows = FactRows::default();
    let mut run_ids: HashMap<&str, u32> = HashMap::new();
    let mut run_rows: HashMap<usize, u32> = HashMap::new();
    let mut lines: HashMap<(usize, &cftuv_prepared::EdgeKey), u32> = HashMap::new();
    let mut roots: Vec<Rat> = Vec::new();
    for (at, frame) in prefix.frames.iter().enumerate() {
        let item = &prefix.covered.items[at];
        let run = runs.get(frame.run).ok_or_else(|| Decline::Input("a frame face's run is not in the station table".to_owned()))?;
        let next = run_ids.len() as u32;
        let run_id = *run_ids.entry(&*run.run_id).or_insert(next);
        let next = run_rows.len() as u32;
        let run_row = *run_rows.entry(frame.run).or_insert_with(|| {
            rows.runs.push((run.covector.0.clone(), run.covector.1.clone(), run.inverse_length.clone()));
            next
        });
        let line = &item.line;
        let next = lines.len() as u32;
        let line_number = *lines.entry((item.region, &item.face.owner)).or_insert_with(|| {
            rows.lines.push((line.a.clone(), line.b.clone()));
            next
        });
        let root = match roots.iter().position(|q| *q == line.q) {
            Some(found) => found as u32,
            None => {
                let value = cftuv_mesh::stations::transverse_root(ctx, &crate::frames::mesh_line(line))
                    .map_err(|error| Decline::Unsupported(format!("NOT_PORTED:CERTIFICATE_ROOT: {error:?}").chars().take(200).collect()))?;
                roots.push(line.q.clone());
                rows.roots.push(value);
                (roots.len() - 1) as u32
            }
        };
        rows.faces.push(FactFace { region: prefix.layout.region_of(frame), fan: frame.is_fan(), run_id, run: run_row, line: line_number, root });
        rows.cycles.push(prefix.mesh.cycles[at].iter().map(|(key, _)| *key as Key).collect());
    }
    rows.key_slope = key_slope.iter().map(|found| found.map(|moving| moving.slope.clone())).collect();
    rows.rungs = prefix.mesh.rungs.iter().map(|(region, key)| (*region, *key as Key)).collect();
    Ok(rows)
}

/// The certificate without numbers (`unavailable`), named.
fn unavailable(inputs: &Inputs<'_>, (name, detail): Refused, memo: &str) -> Certificate {
    Certificate {
        law: PARAMETRIC_LAW.to_owned(),
        alpha_numerator: inputs.alpha.numerator().to_string(),
        alpha_denominator: inputs.alpha.denominator().to_string(),
        scale: inputs.scale.to_string(),
        markers: vec![name.to_owned()],
        detail,
        vertex_count: 0,
        loop_count: 0,
        position_slopes: Vec::new(),
        loop_slopes: Vec::new(),
        counters: Vec::new(),
        approximate: Vec::new(),
        approximate_rate: 0.0,
        memo: memo.to_owned(),
        vertex_limit_widths: Vec::new(),
        vertex_floor_widths: Vec::new(),
    }
}

/// `certificate_of(inputs, batch, interval, request, developable, prepared, coverage)`: of a flat domain (see the module note), or of a domain
/// with a cut on its source triangles (`surface`: the slopes of the clip first, then the positions in the source triangles,
/// `crate::certificate_surface`). `ctx` is the materialization's exact context on an unlimited budget, after the answer's counters: the roots of
/// the facts and the side cuts run on it, so nothing of them reaches the answer.
pub(crate) fn certificate_of(
    ctx: &mut ExactCtx<'_>,
    prefix: &Prefix,
    rows: &BatchRows,
    inputs: &Inputs<'_>,
    mut surface: Option<Surface<'_, '_>>,
) -> Result<Certificate, Decline> {
    // the label: `OFF` with the memory switched off; else the tick computes every slope, `MISS` from the first slope of the facts asked
    let mut label = if inputs.slope_memo { MEMO_NOT_REACHED } else { MEMO_OFF };
    let interval = inputs.interval;
    if interval.status != CERTIFIED {
        let detail = format!("{} {}", interval.status, interval.reason).trim().to_owned();
        return Ok(unavailable(inputs, (PARAM_WINDOW_NOT_CERTIFIED, detail), label));
    }
    // the slopes of the points before the cut (`key_slopes_of`): every key of the mesh by its point
    let moving = match moving_points(inputs) {
        Ok(found) => found,
        Err(refused) => return Ok(unavailable(inputs, refused, label)),
    };
    let keys = prefix.mesh.keys.len();
    let mut key_slope: Vec<Option<&Moving<'_>>> = vec![None; keys];
    if !moving.is_empty() {
        for (at, key) in prefix.mesh.keys.iter().enumerate() {
            let face = prefix.faces.get(key.first.0 as usize).ok_or_else(|| Decline::Internal("a mesh key names no face".to_owned()))?;
            let point = face.points.get(key.first.1 as usize).ok_or_else(|| Decline::Internal("a mesh key names no point".to_owned()))?;
            key_slope[at] = moving.get(&identity(point));
        }
    }
    // the slopes of the facts (`source.facts`: the miss is counted before they are computed)
    let rows_of_facts = fact_rows(ctx, prefix, inputs.runs, &key_slope)?;
    if inputs.slope_memo {
        label = MEMO_MISS;
    }
    let found = match fact_slopes(&rows_of_facts)? {
        Ok(found) => found,
        Err(refusal) => {
            let key = prefix.mesh.keys.get(refusal.slot.1 as usize).map_or("?", |key| key.name.as_str());
            let text = IDENTITY_TEXTS.get(refusal.kind as usize).copied().unwrap_or("");
            let detail = text.replace("{key}", key).replace("{region}", &refusal.slot.0.to_string());
            return Ok(unavailable(inputs, (PARAM_IDENTITY_AT_POINT, detail), label));
        }
    };
    // `fact_slope[slot][1]`: the physical `r` of every slot
    let mut physical: HashMap<(u32, Key), usize, FxBuild> = HashMap::default();
    for (index, slope) in found.slopes.iter().enumerate() {
        physical.insert(slope.slot, index);
    }

    // `_certificate_tail`: a domain with a cut has the slopes of its clip first (`_clip_slopes`), from the slopes of the points and the facts
    // before the cut
    let mut clip = ClipSlopes::default();
    if let Some(surface) = surface.as_mut() {
        let key_slopes: Vec<Option<&(SqrtSum, SqrtSum)>> = key_slope.iter().map(|found| found.map(|moving| moving.slope)).collect();
        let fact_slope: HashMap<(u32, Key), (SqrtSum, SqrtSum), FxBuild> = found.slopes.iter().enumerate().map(|(index, slope)| (slope.slot, found.value(index))).collect();
        let window = (inputs.alpha, interval, inputs.scale);
        match clip_slopes(ctx, surface.sides, prefix, window, &key_slopes, &fact_slope, &inputs.coverage.lattice_alpha)? {
            Ok(slopes) => clip = slopes,
            Err(refused) => return Ok(unavailable(inputs, refused, label)),
        }
    }
    // `point_slope(key)`: the clip node's slope, else the key's (with the template item that named it, for its limits)
    let point_slope = |key: Key| -> (Option<&(SqrtSum, SqrtSum)>, Option<&Moving<'_>>) {
        let moving = key_slope.get(key as usize).copied().flatten();
        match clip.points.get(&key) {
            Some(slope) => (Some(slope), None),
            None => (moving.map(|moving| moving.slope), moving),
        }
    };

    // the arrays in the batch's order: the vertices sorted by key
    let mut vertices: Vec<(&str, Key)> = Vec::with_capacity(rows.vertices.len());
    for vertex in &rows.vertices {
        vertices.push((rows.text(vertex.key)?, vertex.key));
    }
    vertices.sort_unstable();
    let window = (interval.low, interval.high.unwrap_or(f64::INFINITY));
    let scale = inputs.scale as f64;
    let scale_exact = Rat::from_i64(inputs.scale);
    let (basis_a, basis_b) = inputs.basis;
    let mut positions = Vec::with_capacity(vertices.len() * 3);
    let (mut limits, mut floors) = (Vec::with_capacity(vertices.len()), Vec::with_capacity(vertices.len()));
    let mut moving_vertices = 0i64;
    let mut rate = 0.0f64;
    // the facts of the moving vertices in their source triangles, before the loop (`_moving_surface_facts`)
    let surface_facts = match surface.as_ref() {
        Some(surface) => moving_facts(surface.sides, &vertices, |key| point_slope(key).0, surface.developable)?,
        None => Vec::new(),
    };
    for (name, key) in &vertices {
        // `inputs.points_after[key]`: a vertex of the batch is a point after the cut, a key of the mesh without one (else a `KeyError` in the reference)
        match surface.as_ref() {
            Some(surface) => {
                surface.sides.point_after(*key, name)?;
            }
            None if !prefix.mesh.keys.get(*key as usize).is_some_and(|mesh_key| mesh_key.name == *name) => {
                return Err(Decline::Unsupported(format!("NOT_PORTED:CERTIFICATE: the batch vertex {name:.80} is not a key of the mesh")));
            }
            None => {}
        }
        let (slope, moving) = point_slope(*key);
        let Some(slope) = slope else {
            floors.push(f64::NEG_INFINITY);
            limits.push(f64::INFINITY);
            positions.extend_from_slice(&[0.0, 0.0, 0.0]);
            continue;
        };
        // a clip node is bounded by the window, a key by the limits of its template item (VERTEX_ALPHA_LIMITS_V1), else the window
        let (floor, limit) = moving.and_then(|moving| moving.limits).map_or(window, |(low, high)| (low / scale, high / scale));
        floors.push(floor);
        limits.push(limit);
        moving_vertices += 1;
        let Some(surface) = surface.as_ref() else {
            // `_plane_slope(plane, slope)` read as `_float`
            let (x1, y1) = slope;
            for axis in 0..3 {
                positions.push(binary64(&x1.scaled(&basis_a[axis]).add(&y1.scaled(&basis_b[axis])))?);
            }
            continue;
        };
        let facts = surface_facts.get(moving_vertices as usize - 1);
        let triangle = surface.sides.triangle_of(*key).map(|at| &surface.sides.plane.triangles[at]);
        if let Some(refused) = surface_position(triangle, name, slope, facts, (&scale_exact, scale), surface.developable, &mut rate, &mut positions)? {
            return Ok(unavailable(inputs, refused, label));
        }
    }

    // the loops: `uniform_uv_slopes` over the slots of the batch in their order, then a pair per corner
    let mut slopes: HashMap<(u32, Key), (f64, f64), FxBuild> = HashMap::default();
    let mut loops = Vec::new();
    let mut count = 0i64;
    for face in &rows.faces {
        let region = rows.frames.get(face.frame).ok_or_else(|| Decline::Internal("a face row names no frame".to_owned()))?.region;
        for at in &face.uvs {
            let key = rows.uvs.get(*at).ok_or_else(|| Decline::Internal("a corner names no UV fact".to_owned()))?.key;
            let slot = (region, key);
            let pair = match slopes.get(&slot) {
                Some(pair) => *pair,
                None => {
                    let label_of = || format!("region:{region}/{}", rows.text(key).unwrap_or("?"));
                    let Some(form) = inputs.forms.get(&slot) else {
                        return Ok(unavailable(inputs, (PARAM_FACT_UNRESOLVED, format!("UV_UNIFORM_SLOPE_FORM_MISSING: {}", label_of())), label));
                    };
                    // `physical = {**fact_slope, **clip_facts}`: a fact the clip added has its own slope
                    let r1 = match (clip.facts.get(&slot), physical.get(&slot)) {
                        (Some(pair), _) => pair.1.clone(),
                        (None, Some(index)) => found.value(*index).1,
                        (None, None) => {
                            return Ok(unavailable(inputs, (PARAM_FACT_UNRESOLVED, format!("UV_UNIFORM_PHYSICAL_SLOPE_MISSING: {}", label_of())), label));
                        }
                    };
                    // `tx*x1 + ty*y1 + b*r1` of the one form of the slot (`x1, y1` the clip node's slope, else the key's): `b` is zero; a held slot
                    // has every slope zero
                    let value = match (form, point_slope(key).0) {
                        (Form::Moving { slope: (gx, gy) }, Some(slope)) => slope.0.scaled(gx).add(&slope.1.scaled(gy)),
                        _ => SqrtSum::zero(),
                    };
                    let pair = (binary64(&value)?, binary64(&r1)?);
                    slopes.insert(slot, pair);
                    pair
                }
            };
            loops.push(pair.0);
            loops.push(pair.1);
            count += 1;
        }
    }
    Ok(Certificate {
        law: PARAMETRIC_LAW.to_owned(),
        alpha_numerator: inputs.alpha.numerator().to_string(),
        alpha_denominator: inputs.alpha.denominator().to_string(),
        scale: inputs.scale.to_string(),
        markers: Vec::new(),
        detail: String::new(),
        vertex_count: vertices.len() as i64,
        loop_count: count,
        position_slopes: positions,
        loop_slopes: loops,
        counters: vec![
            ("PARAMETRIC_MOVING_VERTICES".to_owned(), moving_vertices),
            ("PARAMETRIC_CLIP_NODE_SLOPES".to_owned(), clip.points.len() as i64),
            ("PARAMETRIC_CLIP_FACT_SLOPES".to_owned(), clip.facts.len() as i64),
        ],
        // a developable domain's positions before the offset are affine, its offset follows the vertex normal (not rational): named
        approximate: if surface.as_ref().is_some_and(|surface| surface.developable) { vec![PARAM_DEVELOPABLE_OFFSET.to_owned()] } else { Vec::new() },
        approximate_rate: rate,
        memo: label.to_owned(),
        vertex_limit_widths: limits,
        vertex_floor_widths: floors,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use cftuv_core::num::{IBig, UBig};

    fn bounds(status: &str, low: f64, high: Option<f64>) -> AlphaInterval {
        AlphaInterval { status: status.to_owned(), reason: String::new(), alpha: low, low, high, events: 0, clip_events: 0 }
    }

    fn templates(regions: usize, complete: bool) -> Templates {
        Arc::new((0..regions).map(|at| (complete || at == 0).then(|| vec![TemplateFace::Behind])).collect())
    }

    fn rat(numerator: i64, denominator: u64) -> Rat {
        Rat::reduced(numerator.into(), denominator.into())
    }

    fn hit(plan: StepPlan) -> Option<Templates> {
        match plan {
            StepPlan::Hit(templates) => Some(templates),
            _ => None,
        }
    }

    #[test]
    fn a_certificate_covers_a_width_strictly_inside_its_binary64_ends_read_exactly() {
        let mut memo = StepMemo::default();
        memo.recorded(true, Some(&bounds(CERTIFIED, 0.1, Some(0.3))), &templates(1, true)).unwrap();
        // `Fraction(0.1)` is a little above 1/10: the width 1/10 is outside, though `float(1/10) == 0.1`
        assert!(hit(memo.plan(&rat(1, 10))).is_none());
        let low = rat_of_float(0.1).unwrap();
        assert!(hit(memo.plan(&low)).is_none(), "the end itself is outside");
        // just above the end: inside, though its binary64 is the end (a float comparison would miss it)
        let tiny = Rat::reduced(IBig::ONE, UBig::from(10u8).pow(40));
        let above = low.add(&tiny);
        assert_eq!(cftuv_core::pyfloat::rat_to_f64(&above).unwrap(), 0.1);
        assert!(hit(memo.plan(&above)).is_some());
        assert!(hit(memo.plan(&rat(1, 5))).is_some());
        assert!(hit(memo.plan(&rat(3, 10))).is_none());
        // no upper end: every width above the lower one
        let mut open = StepMemo::default();
        open.recorded(true, Some(&bounds(CERTIFIED, 0.5, None)), &templates(1, true)).unwrap();
        assert!(hit(open.plan(&rat(1000, 1))).is_some() && hit(open.plan(&rat(1, 2))).is_none());
    }

    #[test]
    fn the_memo_keeps_the_newest_certificates_and_spends_attempts_only_on_materialized_widths() {
        let mut memo = StepMemo::default();
        // a refused width changes nothing; a materialized one without a complete record, or with an interval that is not CERTIFIED, spends an attempt
        memo.recorded(false, None, &templates(2, true)).unwrap();
        assert_eq!(memo.sizes(), (0, 0));
        memo.recorded(true, Some(&bounds(CERTIFIED, 0.1, Some(0.2))), &templates(2, false)).unwrap();
        memo.recorded(true, Some(&bounds("AT_EVENT", 0.1, Some(0.1))), &templates(2, true)).unwrap();
        assert_eq!(memo.sizes(), (0, 2));
        assert!(matches!(memo.plan(&rat(3, 20)), StepPlan::Record));
        memo.recorded(true, None, &templates(2, true)).unwrap();
        // the attempts are spent and none was recorded: no certificate at any width (`FALLBACK:TEMPLATE_UNAVAILABLE`)
        assert!(matches!(memo.plan(&rat(3, 20)), StepPlan::Full));
        // with a certificate kept the attempts no longer stop a width from recording
        let mut kept = StepMemo { attempts: TEMPLATE_ATTEMPT_LIMIT, ..StepMemo::default() };
        kept.recorded(true, Some(&bounds(CERTIFIED, 1.0, Some(2.0))), &templates(1, true)).unwrap();
        assert!(matches!(kept.plan(&rat(3, 1)), StepPlan::Record));
        // newest first, at most CERTIFICATE_LIMIT: the oldest is dropped
        for (low, high) in [(2.0, 3.0), (3.0, 4.0), (4.0, 5.0)] {
            kept.recorded(true, Some(&bounds(CERTIFIED, low, Some(high))), &templates(1, true)).unwrap();
        }
        assert_eq!(kept.sizes().0, CERTIFICATE_LIMIT);
        assert!(matches!(kept.plan(&rat(3, 2)), StepPlan::Record));
        assert!(hit(kept.plan(&rat(9, 2))).is_some());
    }

    #[test]
    fn a_yield_is_a_refused_partition_where_the_oracle_answers_none_and_a_named_decline_elsewhere() {
        let found = recorded_templates(vec![Some(Ok(vec![TemplateFace::Ahead])), Some(Err("FRONT_ON_A_VERTEX")), None]).unwrap();
        assert_eq!(*found, vec![Some(vec![TemplateFace::Ahead]), None, None]);
        // TICK_TEMPLATE_ERROR_YIELDS_V1: a zero root and a float overflow are the oracle's `TEMPLATE_ERROR` (no template), not a decline
        for why in ["FLOAT_ROOT_ZERO", "FLOAT_OVERFLOW", "SELF_CHECK_FAILED", "FACE_BELOW_THREE_POINTS"] {
            assert_eq!(*recorded_templates(vec![Some(Ok(vec![])), Some(Err(why))]).unwrap(), vec![Some(vec![]), None], "{why}");
        }
        for why in ["PRIME_NOT_IN_MEMORY", "DIVISOR_OUTSIDE_THE_UNIVERSE", "RADICAND_NOT_IN_MEMORY", "CONTOUR_DISAGREES"] {
            let decline = recorded_templates(vec![Some(Ok(vec![])), Some(Err(why))]).unwrap_err();
            assert_eq!(decline, Decline::Unsupported(format!("{TEMPLATE_RECORD_DECLINE}:{why}")));
        }
    }

    #[test]
    fn the_labels_the_tick_writes_are_the_kernels() {
        // `parametric.MEMO_LABELS` (the host test reads this array from the source and checks it against the kernel)
        for label in MEMO_LABELS_WRITTEN {
            assert!(["HIT", "MISS", "PARTIAL", "OFF", "BYPASS_EXACT", "NO_STORE", "NOT_REACHED"].contains(&label));
        }
        assert!(!MEMO_LABELS_WRITTEN.contains(&"HIT") && !MEMO_LABELS_WRITTEN.contains(&"PARTIAL"), "the tick keeps no slope memory");
    }
}