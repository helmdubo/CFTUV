//! The answer of a materialized domain as the lean product path writes it (MATERIALIZED_ANSWER_V1): what `_materialize_domain` does after the
//! batch is assembled (the lean check sample, the batch readers, the counters it appends), what `produce_domain` adds (the summary normal, the
//! empty batch, the source normal, the snap scale notes) and what `lean_result` keeps (the view as VIEW_BYTES_V1), as one [`DomainTickBuffers`].
//!
//! The batch is the tick's rows ([`BatchRows`]) and the mesh captured with them ([`Mesh`]). The readers of the pyo3 crate read the rows of their
//! handles through the same functions ([`batch_of`], [`view_chains`], [`shape_counts`]), so the host's tests of the readers prove them too.
//!
//! A batch the port cannot prove clean is a decline ([`NOT_PROVEN_CLEAN`]): the reference names its issues, the port does not. The view the writer
//! would refuse (`ADAPTER_*`) is a decline too: the reference writes the view of a failure, the port does not.

use std::collections::{HashMap, HashSet};
use std::fmt::Write as _;

use sha2::{Digest, Sha256};

use cftuv_canon::fxhash::FxBuild;
use cftuv_core::rat::Rat;
use cftuv_silhouette::pymath::{left_fold_sum, power_half};

use crate::assemble::{BatchRows, ChainRecords, Mesh, VertexRow, CLAIM_ID, FACE_ID, REGION_ID, STATION_ID, UV_POINT, VERTEX_KEY};
use crate::buffers::{AlphaInterval, Certificate, DomainTickBuffers, MATERIALIZED_OUTCOME};
use crate::checks::{audit, proved_clean, structure, Audit, Batch, Face, Id, Region, Station, Uv};
use crate::keys::Key;
use crate::view::{view_bytes, ViewFaces, ViewInput};
use crate::Decline;

/// `OFFSET_NORMAL_LAW` (`materialize/offset_normal.py`): the law of the offset normals of a developable domain.
pub const OFFSET_NORMAL_LAW: &str = "SOURCE_VERTEX_ANGLE_WEIGHTED_NORMAL_V1";
/// `LEAN_TICK_CHECK_SAMPLE`: one domain in so many is checked on a lean tick (by the domain and the width).
pub const LEAN_TICK_CHECK_SAMPLE: u32 = 16;
pub const LEAN_TICK_CHECKS_DEFERRED: &str = "LEAN_TICK_CHECKS_DEFERRED";
pub const LEAN_TICK_CHECKS_SAMPLED: &str = "LEAN_TICK_CHECKS_SAMPLED";
/// `audit.OFFSET_NORMAL_SPREAD`: the largest angle between the offset normals of one face, in whole millidegrees.
pub const OFFSET_NORMAL_SPREAD: &str = "MATERIALIZE_FACES_MAX_OFFSET_NORMAL_ANGLE_MILLIDEG";
/// `MaterializationOutcome.BATCH_DID_NOT_VALIDATE`.
pub const BATCH_DID_NOT_VALIDATE: &str = "BATCH_DID_NOT_VALIDATE";
/// `envelope_production_task.OUTCOME_PRODUCTION_EMPTY_BATCH` (PRODUCTION_EMPTY_BATCH_REFUSED_V1).
pub const PRODUCTION_EMPTY_BATCH: &str = "PRODUCTION_EMPTY_BATCH";
/// The decline of a sampled batch the port cannot prove clean: the reference's validator names its issues.
pub const NOT_PROVEN_CLEAN: &str = "BATCH_NOT_PROVEN_CLEAN";
/// The class number of the material id of the tick's batch (one material per batch: any number apart from the kinds of `assemble`).
pub const MATERIAL_CLASS: usize = crate::assemble::CLASS_NAMES.len();

/// `float.hex()` of CPython (`float_hex`): `nan`, `inf`, `-inf`, a signed zero `0x0.0p+0`, a subnormal `0x0.<13 hex>p-1022`, a normal
/// `0x1.<13 hex>p<exp>`.
pub fn float_hex(out: &mut String, value: f64) {
    if value.is_nan() {
        out.push_str("nan");
        return;
    }
    if value.is_infinite() {
        out.push_str(if value > 0.0 { "inf" } else { "-inf" });
        return;
    }
    let bits = value.to_bits();
    if bits >> 63 == 1 {
        out.push('-');
    }
    let exponent = ((bits >> 52) & 0x7ff) as i64;
    let mantissa = bits & ((1u64 << 52) - 1);
    if exponent == 0 && mantissa == 0 {
        out.push_str("0x0.0p+0");
        return;
    }
    let (lead, power) = if exponent == 0 { (0, -1022) } else { (1, exponent - 1023) };
    let _ = write!(out, "0x{lead}.{mantissa:013x}p{power:+}");
}

/// `offset_normals_digest(normals)`: the sha256 of the lines `key 0x1F x 0x1F y 0x1F z` (`float.hex`) sorted by key, joined by `\n`; empty
/// without normals.
pub fn offset_normals_digest(normals: &[(String, [f64; 3])]) -> String {
    if normals.is_empty() {
        return String::new();
    }
    let mut sorted: Vec<&(String, [f64; 3])> = normals.iter().collect();
    sorted.sort_by(|a, b| a.0.cmp(&b.0));
    let mut text = String::new();
    for (at, (key, vector)) in sorted.into_iter().enumerate() {
        if at > 0 {
            text.push('\n');
        }
        text.push_str(key);
        for axis in vector {
            text.push('\x1f');
            float_hex(&mut text, *axis);
        }
    }
    hex(&Sha256::digest(text.as_bytes()))
}

fn hex(bytes: &[u8]) -> String {
    let mut out = String::with_capacity(bytes.len() * 2);
    for byte in bytes {
        let _ = write!(out, "{byte:02x}");
    }
    out
}

/// `_summary_normal(vertex_normals)` (`envelope_production_task.py`): the mean of the offset normals, normalized (`sum(...)`, `** 0.5`, `/`), or
/// `None` without normals or of a zero length. The sums are a left fold, as the host's `left_fold_sum` (SUMMARY_NORMAL_LEFT_FOLD_V1: CPython 3.11's
/// `sum` of floats, the product interpreter of Blender 4.5; the builtin `sum` of CPython 3.12+ compensates).
pub fn summary_normal(normals: &[(String, [f64; 3])]) -> Option<[f64; 3]> {
    if normals.is_empty() {
        return None;
    }
    let total: [f64; 3] = std::array::from_fn(|axis| left_fold_sum(normals.iter().map(|(_, vector)| vector[axis])));
    let length = power_half(left_fold_sum(total.iter().map(|axis| axis * axis)));
    #[allow(clippy::float_cmp)] // `if not length`: zero only (a NaN is truthy)
    if length == 0.0 {
        return None;
    }
    Some(total.map(|axis| axis / length))
}

/// `lean_tick_checks_sampled(domain_id, alpha)`: the first four bytes of `sha256("<domain>|<alpha>")` (big-endian) divide by
/// [`LEAN_TICK_CHECK_SAMPLE`]; `alpha` is written as `str(Fraction)` (`n` or `n/d`).
pub fn checks_sampled(domain_id: &str, alpha: &Rat) -> bool {
    let mut text = format!("{domain_id}|{}", alpha.numerator());
    if !alpha.is_integer() {
        let _ = write!(text, "/{}", alpha.denominator());
    }
    let digest = Sha256::digest(text.as_bytes());
    u32::from_be_bytes([digest[0], digest[1], digest[2], digest[3]]) % LEAN_TICK_CHECK_SAMPLE == 0
}

/// `BatchAuditV1.problems()` of the audit fields, in their order.
pub fn audit_problems(found: &Audit) -> Vec<&'static str> {
    let mut problems = Vec::new();
    if found.overshared > 0 {
        problems.push("EDGE_SHARED_BY_MORE_THAN_TWO");
    }
    if found.duplicated > 0 {
        problems.push("HALF_EDGE_DUPLICATED");
    }
    if found.mismatch > 0 {
        problems.push("BOUNDARY_DOES_NOT_MATCH_CHAINS");
    }
    if found.faces > 0 && (found.v_min < 0.0 || found.v_max > 1.0) {
        problems.push("V_OUT_OF_UNIT_RANGE");
    }
    if found.seam_clip > 0 {
        problems.push("CLIP_VERTEX_ON_SEAM_CHAIN");
    }
    problems
}

fn count(value: usize) -> i64 {
    i64::try_from(value).unwrap_or(i64::MAX)
}

/// `BatchAuditV1.counters()`: the spread in whole millidegrees is `round(spread * 1000)` (ties to even), when there is one.
pub fn audit_counters(found: &Audit) -> Result<Vec<(String, i64)>, Decline> {
    let mut counters = vec![
        ("MATERIALIZE_BOUNDARY_EDGES".to_owned(), count(found.boundary_edges)),
        ("MATERIALIZE_TRIANGLES_FLIPPED_VS_SOURCE".to_owned(), count(found.flipped)),
        ("MATERIALIZE_TRIANGLES_UV_DEGENERATE".to_owned(), count(found.degenerate)),
        ("MATERIALIZE_TRIANGLES_UV_REVERSED".to_owned(), count(found.reversed)),
    ];
    if let Some(spread) = found.spread {
        let millidegrees = (spread * 1000.0).round_ties_even();
        if !millidegrees.is_finite() || millidegrees.abs() >= 9.2e18 {
            return Err(Decline::Input(format!("{OFFSET_NORMAL_SPREAD}: the spread {spread} is no int64 count")));
        }
        counters.push((OFFSET_NORMAL_SPREAD.to_owned(), millidegrees as i64));
    }
    Ok(counters)
}

/// The boundary chains `(name, keys)` and the interface chains of the rows as the checks read them (ids of the class `key_class`, each chain
/// as its frozenset holds it); `None` when the rows hold the chain objects handed over (`ChainRecords::Given`): the reader reads those.
pub type ChainIds = (Vec<(String, Vec<Id>)>, Vec<Vec<Id>>);

pub fn chain_ids(rows: &BatchRows, key_class: usize) -> Result<Option<ChainIds>, Decline> {
    let ChainRecords::Rows(boundary, interface) = &rows.chains else {
        return Ok(None);
    };
    let as_ids = |keys: Vec<String>| keys.into_iter().map(|key| (key_class, key)).collect::<Vec<Id>>();
    let unreadable = |_| Decline::Input("a chain key is not UTF-8".to_owned());
    let boundary = rows.chain_texts(boundary).map_err(unreadable)?;
    let interface = rows.chain_texts(interface).map_err(unreadable)?;
    Ok(Some((boundary.into_iter().map(|(name, keys)| (name, as_ids(keys))).collect(), interface.into_iter().map(|(_, keys)| as_ids(keys)).collect())))
}

/// What the checks read of a batch held as rows, besides the rows: the class number of each kind of id (`class_of(kind)`, a kind of
/// `assemble`), the material id (read when there is a face or a region), the scalar facts and the chains, the diagnostic ids.
pub struct RowsRead<'a> {
    pub rows: &'a BatchRows,
    pub class_of: &'a dyn Fn(usize) -> usize,
    pub material: Option<Id>,
    pub schema_ok: bool,
    pub digest_ok: bool,
    pub chains: ChainIds,
    pub diagnostics: Vec<String>,
}

/// BATCH_HANDLE_NATIVE_V1: the `Batch` the checks read, from rows. A position is read when `positions` (zero otherwise): the one the rows kept
/// (`xyz`) or `missing(vertex)`.
pub fn batch_of<E: From<Decline>>(read: RowsRead<'_>, positions: bool, mut missing: impl FnMut(&VertexRow) -> Result<[f64; 3], E>) -> Result<Batch, E> {
    let RowsRead { rows, class_of, material, schema_ok, digest_ok, chains, diagnostics } = read;
    let key_class = class_of(VERTEX_KEY);
    let key_id = |key: Key| -> Result<Id, Decline> { Ok((key_class, rows.text(key)?.to_string())) };
    let mut vertices = Vec::with_capacity(rows.vertices.len());
    for vertex in &rows.vertices {
        let position = match (positions, vertex.xyz) {
            (false, _) => [0.0; 3],
            (true, Some(found)) => found,
            (true, None) => missing(vertex)?,
        };
        vertices.push((key_id(vertex.key)?, position));
    }
    let (face_class, region_class, claim_class, uv_class) = (class_of(FACE_ID), class_of(REGION_ID), class_of(CLAIM_ID), class_of(UV_POINT));
    let material_of = || -> Result<Id, Decline> { material.clone().ok_or_else(|| Decline::Internal("a face or a region without the material id".to_owned())) };
    let mut faces = Vec::with_capacity(rows.faces.len());
    for (number, face) in rows.faces.iter().enumerate() {
        let frame = &rows.frames[face.frame];
        let mut keys = Vec::with_capacity(face.ring.len());
        for key in &face.ring {
            keys.push(key_id(*key)?);
        }
        let mut uv = Vec::with_capacity(face.uvs.len());
        for slot in &face.uvs {
            let fact = &rows.uvs[*slot];
            uv.push(Uv { vert: key_id(fact.key)?, class: uv_class, u: fact.uv[0], v: fact.uv[1] });
        }
        faces.push(Face {
            id: (face_class, format!("face:{number}")),
            keys,
            uv,
            region: (region_class, format!("region:{}", frame.region)),
            claim: (claim_class, format!("claim:{}", frame.claim)),
            material: material_of()?,
        });
    }
    let station_class = class_of(STATION_ID);
    let mut stations = Vec::with_capacity(rows.stations.len());
    for station in &rows.stations {
        let vert = key_id(station.key)?;
        stations.push(Station {
            id: (station_class, format!("station:{}:{}", station.region, vert.1)),
            vert,
            region: (region_class, format!("region:{}", station.region)),
            claim: (claim_class, format!("claim:{}", rows.frames[station.last].claim)),
        });
    }
    let mut regions = Vec::new();
    for (region, claim) in rows.region_rows() {
        regions.push(Region { id: (region_class, format!("region:{region}")), claim: (claim_class, format!("claim:{claim}")), material: material_of()? });
    }
    let (boundary, interface) = chains;
    Ok(Batch { schema_ok, digest_ok, vertices, faces, stations, regions, boundary, interface, diagnostics })
}

/// The chains of the view from the rows: the keys of every interface chain and `(name, keys)` of every boundary chain, each as its frozenset
/// holds it; two boundary chains of one name are declined (their order would be the frozenset's). `None`: the rows hold the chain objects.
pub type ViewChains = (Vec<Vec<String>>, Vec<(String, Vec<String>)>);

pub fn view_chains(rows: &BatchRows) -> Result<Option<ViewChains>, Decline> {
    let ChainRecords::Rows(boundary, interface) = &rows.chains else {
        return Ok(None);
    };
    let unreadable = |_| Decline::Input("a chain key is not UTF-8".to_owned());
    let interface = rows.chain_texts(interface).map_err(unreadable)?.into_iter().map(|(_, keys)| keys).collect();
    let chains = rows.chain_texts(boundary).map_err(unreadable)?;
    let names: HashSet<&str, FxBuild> = chains.iter().map(|(name, _)| name.as_str()).collect();
    if names.len() != chains.len() {
        return Err(Decline::Input("two boundary chains of one name (their order is the frozenset's)".to_owned()));
    }
    Ok(Some((interface, chains)))
}

/// What `audit.batch_shape_counters` counts of the records, in its order (triangles as the sum of `n - 2`, faces, quads, vertices, regions,
/// station facts, the facts of the model `CONSTANT_PHYSICAL_ENDPOINT_S`, boundary chains, interface chains), without building them. `None`
/// when the rows do not prove each row one element of its frozenset. `constant(frame)`: the station model of the frame face is the constant one
/// (asked once per frame face); `given()`: the numbers of the chain objects the rows hold instead of rows.
pub fn shape_counts<E>(
    rows: &BatchRows,
    mut constant: impl FnMut(usize) -> Result<bool, E>,
    given: impl FnOnce() -> Result<(usize, usize), E>,
) -> Result<Option<[i64; 9]>, E> {
    // a key is one text (the keys of a call are interned), so distinct keys are distinct records, and so are distinct (region, key) and regions
    let mut vertices: HashSet<Key, FxBuild> = HashSet::default();
    if !rows.vertices.iter().all(|vertex| vertices.insert(vertex.key)) {
        return Ok(None);
    }
    let mut stations: HashSet<(u32, Key), FxBuild> = HashSet::default();
    if !rows.stations.iter().all(|station| stations.insert((station.region, station.key))) {
        return Ok(None);
    }
    let region_rows = rows.region_rows();
    let mut regions: HashSet<u32, FxBuild> = HashSet::default();
    if !region_rows.iter().all(|(region, _)| regions.insert(*region)) {
        return Ok(None);
    }
    let triangles = rows.faces.iter().map(|face| count(face.ring.len()) - 2).sum();
    let quads = rows.faces.iter().filter(|face| face.ring.len() == 4).count();
    // the station model of a fact is the one of the last frame face of its region (`project`)
    let mut known: HashMap<usize, bool, FxBuild> = HashMap::default();
    let mut constant_s = 0i64;
    for station in &rows.stations {
        let found = match known.get(&station.last) {
            Some(found) => *found,
            None => {
                let found = constant(station.last)?;
                known.insert(station.last, found);
                found
            }
        };
        constant_s += i64::from(found);
    }
    let (boundary, interface) = match &rows.chains {
        ChainRecords::Given => given()?,
        ChainRecords::Rows(boundary, interface) => (rows.chain_count(boundary), rows.chain_count(interface)),
    };
    Ok(Some([
        triangles,
        count(rows.faces.len()),
        count(quads),
        count(rows.vertices.len()),
        count(region_rows.len()),
        count(rows.stations.len()),
        constant_s,
        count(boundary),
        count(interface),
    ]))
}

/// The VIEW_BYTES_V1 of the captured mesh (`native_view_bytes` of the lean result): the plane normal, the offset normals by key, the source
/// normal (read only without offset normals and when one of its numbers is not zero, `read_normals`), the chains of the rows.
#[allow(clippy::too_many_arguments)]
pub fn mesh_view(
    rows: &BatchRows,
    mesh: &Mesh,
    patch_id: i64,
    revision: &str,
    plane: [f64; 3],
    shifts: &HashMap<String, [f64; 3], FxBuild>,
    source: Option<[f64; 3]>,
) -> Result<Vec<u8>, Decline> {
    if mesh.vertices.is_empty() || mesh.faces.is_empty() {
        return Err(Decline::Input("the batch has no faces or no vertices (ADAPTER_EMPTY_BATCH)".to_owned()));
    }
    #[allow(clippy::float_cmp)] // truthy: any number but a zero (a NaN is truthy)
    let source = source.filter(|normal| shifts.is_empty() && normal.iter().any(|axis| *axis != 0.0));
    let Some((interface, boundary)) = view_chains(rows)? else {
        return Err(Decline::Internal("the rows of the view hold chain objects".to_owned()));
    };
    let input = ViewInput {
        patch_id,
        revision,
        plane,
        shifts,
        source,
        vertices: &mesh.vertices,
        faces: ViewFaces::Resident { faces: &mesh.faces, uvs: &mesh.uvs, owners: &mesh.owners },
        interface_chains: &interface,
        boundary_chains: &boundary,
    };
    view_bytes(&input).map_err(Decline::Input)
}

/// The facts of the domain and of the run the answer reads (the wire's and the run's).
pub struct Domain<'a> {
    pub patch_id: i64,
    /// `plan_key.patch_domain_id` (the lean check sample).
    pub domain_id: &'a str,
    /// `snapshot.source_revision` (the view).
    pub revision: &'a str,
    /// The width (`coverage.alpha`) and its text of the run (the detail of an empty batch).
    pub alpha: &'a Rat,
    pub alpha_text: &'a str,
    pub chart_orientation: &'a str,
    /// `plane_normal_binary64(frame)` (`None`: an unfolded chart).
    pub plane_normal: Option<[f64; 3]>,
    /// The polygon normal of the owner patch's first source face (the audit's reference, the view's check, the answer's field).
    pub source_normal: Option<[f64; 3]>,
    /// `density_shell_materialization_facts`.
    pub shell_counters: &'a [(String, i64)],
    pub shell_lines: &'a [String],
    /// `snap_scale_notes(prepared)`.
    pub snap_notes: &'a [String],
    pub topology_law: &'a str,
    pub uv_policy_id: &'a str,
    /// `CUT_RIGHT_COPY_MARK` (the audit's place of a vertex).
    pub copy_mark: &'a str,
}

/// What the materialization of a width hands the answer: the batch rows and mesh, the offset normals (`(key, normal)`), the counters of
/// `_counters(built, budget)` and the lines of the build in their order, the diagnostic ids of the batch, the step facts and the labels.
pub struct Materialized<'a> {
    pub rows: BatchRows,
    pub mesh: &'a Mesh,
    pub offset_normals: Vec<(String, [f64; 3])>,
    pub counters: Vec<(String, i64)>,
    pub lines: Vec<String>,
    pub diagnostic_ids: Vec<String>,
    pub interval: Option<AlphaInterval>,
    pub certificate: Option<Certificate>,
    pub step_path: String,
    pub clip_memo: String,
}

fn refused(outcome: &str, detail: String) -> DomainTickBuffers {
    DomainTickBuffers { outcome: outcome.to_owned(), detail, ..DomainTickBuffers::default() }
}

/// The answer of a materialized width (`encode_tick_buffers(lean_result(produce_domain(...)))`), or the refusal it turns into (an audit
/// problem of a sampled domain, an empty batch).
pub(crate) fn answer(domain: &Domain<'_>, done: Materialized<'_>, commit: Option<crate::commit::Source<'_>>) -> Result<DomainTickBuffers, Decline> {
    let Materialized { rows: owned_rows, mesh, mut offset_normals, mut counters, mut lines, diagnostic_ids, interval, certificate, step_path, clip_memo } = done;
    let rows = &owned_rows;
    offset_normals.sort_by(|a, b| a.0.cmp(&b.0));
    let full_checks = commit.is_some();
    let checked = full_checks || checks_sampled(domain.domain_id, domain.alpha);
    let Some(chains) = chain_ids(rows, VERTEX_KEY)? else {
        return Err(Decline::Internal("the tick's rows hold chain objects".to_owned()));
    };
    let material = Some((MATERIAL_CLASS, "material".to_owned()));
    let read = RowsRead { rows, class_of: &|kind| kind, material, schema_ok: true, digest_ok: true, chains, diagnostics: diagnostic_ids };
    let batch = batch_of::<Decline>(read, checked, |_| Err(Decline::Internal("a vertex position the mesh did not capture".to_owned())))?;
    let shifts: HashMap<String, [f64; 3], FxBuild> = offset_normals.iter().cloned().collect();
    // `batch_readers(validate=checked, audit=checked, structure=True)`, then the refusals in the reference's order
    let audited = if checked {
        if !proved_clean(&batch) {
            let kind = if full_checks { "commit" } else { "sampled" };
            return Err(Decline::Unsupported(format!("{NOT_PROVEN_CLEAN}: the {kind} batch is not proven clean (the reference names its issues)")).at_width());
        }
        Some(audit(&batch, domain.source_normal, &shifts, domain.copy_mark).map_err(Decline::Input)?)
    } else {
        None
    };
    let (structure_digest, _parts) = structure(&batch).map_err(Decline::Input)?;
    if let Some(found) = &audited {
        counters.extend(audit_counters(found)?);
    }
    if !full_checks {
        let name = if checked { LEAN_TICK_CHECKS_SAMPLED } else { LEAN_TICK_CHECKS_DEFERRED };
        counters.push((name.to_owned(), 1));
    }
    if let Some(found) = &audited {
        let problems = audit_problems(found);
        if !problems.is_empty() {
            return Ok(refused(BATCH_DID_NOT_VALIDATE, format!("AUDIT:{}", problems.join(","))));
        }
    }
    counters.extend(domain.shell_counters.iter().cloned());
    lines.extend(domain.shell_lines.iter().cloned());
    // `produce_domain`
    let normal = match summary_normal(&offset_normals) {
        Some(found) => found,
        None if rows.faces.is_empty() || rows.vertices.is_empty() => {
            let detail = format!("the batch has no faces or no vertices at width {}: no plane normal to offset along", domain.alpha_text);
            return Ok(refused(PRODUCTION_EMPTY_BATCH, detail));
        }
        None => domain.plane_normal.ok_or_else(|| Decline::Input("PLANE_NORMAL: the wire has no plane normal (an unfolded chart)".to_owned()))?,
    };
    lines.extend(domain.snap_notes.iter().cloned());
    // `lean_result`: the view
    let view = mesh_view(rows, mesh, domain.patch_id, domain.revision, normal, &shifts, domain.source_normal)?;
    Ok(DomainTickBuffers {
        outcome: MATERIALIZED_OUTCOME.to_owned(),
        detail: String::new(),
        step_path,
        clip_memo,
        chart_orientation: domain.chart_orientation.to_owned(),
        offset_normal_law: if offset_normals.is_empty() { String::new() } else { OFFSET_NORMAL_LAW.to_owned() },
        offset_normals_digest: offset_normals_digest(&offset_normals),
        decal_topology_law: domain.topology_law.to_owned(),
        structure_digest,
        uv_policy_id: domain.uv_policy_id.to_owned(),
        normal: Some(normal),
        source_normal: domain.source_normal,
        counters,
        diagnostics: lines,
        alpha_interval: interval,
        certificate,
        view: Some(view),
        commit_records: commit.map(|source| source.prepare(owned_rows, batch.diagnostics, offset_normals)).transpose()?,
    })
}


#[cfg(test)]
mod tests {
    use std::collections::HashMap;

    use cftuv_canon::fxhash::FxBuild;
    use cftuv_core::num::IBig;
    use cftuv_core::rat::Rat;

    use super::{
        answer, audit_counters, audit_problems, batch_of, chain_ids, checks_sampled, float_hex, mesh_view, offset_normals_digest, shape_counts, summary_normal,
        view_chains, Domain, Materialized, RowsRead, BATCH_DID_NOT_VALIDATE, LEAN_TICK_CHECKS_DEFERRED, LEAN_TICK_CHECKS_SAMPLED, MATERIAL_CLASS,
        OFFSET_NORMAL_LAW, PRODUCTION_EMPTY_BATCH,
    };
    use crate::assemble::VERTEX_KEY;
    use crate::buffers::MATERIALIZED_OUTCOME;
    use crate::checks::{audit, structure};
    use crate::shaped::tests::shaped_triangle;
    use crate::Decline;

    fn hex(value: f64) -> String {
        let mut out = String::new();
        float_hex(&mut out, value);
        out
    }

    fn rat(numerator: i64, denominator: u32) -> Rat {
        Rat::reduced(IBig::from(numerator), denominator.into())
    }

    /// The reference's numbers were computed by CPython (`offset_normals_digest`, `_summary_normal` with the 3.11 left fold, `lean_tick_checks_sampled`).
    fn normals() -> Vec<(String, [f64; 3])> {
        vec![
            ("v:b".to_owned(), [0.1, -0.0, 0.9949874371066199]),
            ("v:a".to_owned(), [0.0, 0.6, 0.8]),
            ("v:c".to_owned(), [5e-324, 1.0, -2.5]),
        ]
    }

    #[test]
    fn the_offset_normals_digest_and_the_summary_normal_are_the_references() {
        assert_eq!(offset_normals_digest(&normals()), "21ebca572673eed263a7eefad9fe090cf768dd034f1223b9e099969a87e6111b");
        assert_eq!(offset_normals_digest(&[]), "");
        let mut sorted = normals();
        sorted.sort_by(|a, b| a.0.cmp(&b.0));
        let summary = summary_normal(&sorted).expect("a summary");
        assert_eq!(summary.map(hex), ["0x1.d3c479fb69ce0p-5", "0x1.d3c479fb69ce0p-1", "-0x1.9c3a39b35e7bcp-2"]);
        assert_eq!(summary_normal(&[]), None);
        assert_eq!(summary_normal(&[("v".to_owned(), [0.0, -0.0, 0.0])]), None, "a zero length has no summary");
        // SUMMARY_NORMAL_LEFT_FOLD_V1: `1e16 + 1 - 1e16` folds to zero (the host's `left_fold_sum`; a compensated sum gives 1)
        let fold = [("a".to_owned(), [1e16, 0.0, 1.0]), ("b".to_owned(), [1.0, 0.0, 0.0]), ("c".to_owned(), [-1e16, 0.0, 0.0])];
        assert_eq!(summary_normal(&fold), Some([0.0, 0.0, 1.0]));
        assert_eq!(hex(-0.0), "-0x0.0p+0");
        assert_eq!(hex(1.0), "0x1.0000000000000p+0");
    }

    #[test]
    fn the_lean_check_sample_writes_the_width_as_a_fraction() {
        assert!(checks_sampled("domain:7", &rat(13, 40)));
        assert!(checks_sampled("domain:7", &rat(7, 20)));
        assert!(!checks_sampled("domain:7", &rat(1, 40)));
        assert!(checks_sampled("domain:7", &rat(15, 1)), "an integer width is written without a denominator");
        assert!(!checks_sampled("domain:7", &rat(2, 1)));
    }

    fn domain<'a>(id: &'a str, alpha: &'a Rat, text: &'a str, source: Option<[f64; 3]>) -> Domain<'a> {
        Domain {
            patch_id: 3,
            domain_id: id,
            revision: "rev:1",
            alpha,
            alpha_text: text,
            chart_orientation: "COORDINATE_CCW_MATCHES_OWNER_PATCH",
            plane_normal: Some([0.0, 0.0, 1.0]),
            source_normal: source,
            shell_counters: &[],
            shell_lines: &[],
            snap_notes: &[],
            topology_law: "SILHOUETTE_TOPOLOGY_V1",
            uv_policy_id: "UV_DIRECT_STRIP_V1",
            copy_mark: "|cut:R",
        }
    }

    fn materialized<'a>(rows: &'a crate::assemble::BatchRows, mesh: &'a crate::assemble::Mesh, normals: Vec<(String, [f64; 3])>) -> Materialized<'a> {
        Materialized {
            rows: rows.clone(),
            mesh,
            offset_normals: normals,
            counters: vec![("MATERIALIZE_DOMAIN_REGIONS".to_owned(), 1)],
            lines: vec!["a line of the build".to_owned()],
            diagnostic_ids: vec!["diagnostic:0".to_owned()],
            interval: None,
            certificate: None,
            step_path: "FALLBACK:NO_CERTIFICATE".to_owned(),
            clip_memo: "MISS".to_owned(),
        }
    }

    #[test]
    fn a_deferred_width_answers_the_view_of_its_mesh_and_the_structure_of_its_rows() {
        let shaped = shaped_triangle();
        let mesh = shaped.mesh.clone().expect("the mesh is captured");
        let alpha = rat(1, 40);
        let place = domain("pd:tri", &alpha, "0.025", Some([0.0, 0.0, 1.0]));
        let found = answer(&place, materialized(&shaped.rows, &mesh, Vec::new()), None).unwrap_or_else(|decline| panic!("{decline:?}"));
        assert_eq!(found.outcome, MATERIALIZED_OUTCOME);
        assert_eq!(found.normal, Some([0.0, 0.0, 1.0]), "no offset normals: the plane normal of the wire");
        assert_eq!((found.offset_normal_law.as_str(), found.offset_normals_digest.as_str()), ("", ""));
        let last = found.counters.last().expect("counters");
        assert_eq!((last.0.as_str(), last.1), (LEAN_TICK_CHECKS_DEFERRED, 1));
        assert_eq!(found.diagnostics, ["a line of the build"]);
        let shifts = HashMap::default();
        let view = mesh_view(&shaped.rows, &mesh, 3, "rev:1", [0.0, 0.0, 1.0], &shifts, Some([0.0, 0.0, 1.0])).unwrap_or_else(|decline| panic!("{decline:?}"));
        assert_eq!(found.view.as_deref(), Some(view.as_slice()));
        let chains = chain_ids(&shaped.rows, VERTEX_KEY).unwrap().expect("the rows hold their chains");
        let read = RowsRead { rows: &shaped.rows, class_of: &|kind| kind, material: Some((MATERIAL_CLASS, "m".to_owned())), schema_ok: true, digest_ok: true, chains, diagnostics: vec!["diagnostic:0".to_owned()] };
        let batch = batch_of::<Decline>(read, false, |_| unreachable!()).unwrap();
        assert_eq!(found.structure_digest, structure(&batch).unwrap().0);
        found.to_bytes().expect("the answer is written");
    }

    #[test]
    fn a_sampled_width_counts_its_audit_or_refuses_by_it() {
        let shaped = shaped_triangle();
        let mesh = shaped.mesh.clone().expect("the mesh is captured");
        let alpha = rat(1, 20);
        let place = domain("pd:tri", &alpha, "0.05", Some([0.0, 0.0, 1.0]));
        let found = answer(&place, materialized(&shaped.rows, &mesh, Vec::new()), None);
        let chains = chain_ids(&shaped.rows, VERTEX_KEY).unwrap().expect("the rows hold their chains");
        let read = RowsRead { rows: &shaped.rows, class_of: &|kind| kind, material: Some((MATERIAL_CLASS, "m".to_owned())), schema_ok: true, digest_ok: true, chains, diagnostics: Vec::new() };
        let batch = batch_of::<Decline>(read, true, |_| unreachable!()).unwrap();
        let audited = audit(&batch, Some([0.0, 0.0, 1.0]), &HashMap::default(), "|cut:R").unwrap();
        match found {
            Ok(found) if audit_problems(&audited).is_empty() => {
                assert_eq!(found.outcome, MATERIALIZED_OUTCOME);
                let mut expected = vec![("MATERIALIZE_DOMAIN_REGIONS".to_owned(), 1)];
                expected.extend(audit_counters(&audited).unwrap());
                expected.push((LEAN_TICK_CHECKS_SAMPLED.to_owned(), 1));
                assert_eq!(found.counters, expected);
            }
            Ok(found) => {
                assert_eq!(found.outcome, BATCH_DID_NOT_VALIDATE);
                assert_eq!(found.detail, format!("AUDIT:{}", audit_problems(&audited).join(",")));
                assert!(found.view.is_none());
            }
            Err(decline) => panic!("a sampled triangle is declined: {decline:?}"),
        }
    }

    #[test]
    fn commit_checks_even_an_unsampled_width_and_names_audit_and_validation_failures() {
        let mut shaped = shaped_triangle();
        let mesh = shaped.mesh.take().unwrap();
        let mut boundary = shaped.rows.faces[0].ring.clone();
        boundary.push(boundary[0]);
        shaped.rows.chains = crate::assemble::ChainRecords::Rows(vec![("boundary:SOURCE:0".into(), boundary)], vec![]);

        let alpha = rat(1, 40);
        let lean = domain("pd:tri", &alpha, "0.025", Some([0.0, 0.0, 1.0]));
        assert!(!checks_sampled(lean.domain_id, lean.alpha));
        let commit = || Some(crate::commit::Source {
            identity: [lean.revision, "request", lean.domain_id, lean.alpha_text, lean.uv_policy_id, lean.topology_law, "lift", ""],
            models: vec![crate::frames::STATION_MODEL_STRIP],
            cuts: &[],
        });
        let mut built = materialized(&shaped.rows, &mesh, vec![]);
        built.diagnostic_ids = vec!["diagnostic:U_RESTARTS_AT_DOMAIN_BORDER:chain:1".into()];
        let result = answer(&lean, built, commit()).unwrap();
        assert!(result.commit_records.unwrap().encode().unwrap().starts_with(b"CFCB\x01"));
        assert_eq!(result.outcome, MATERIALIZED_OUTCOME, "{}", result.detail);
        assert!(result.counters.contains(&("MATERIALIZE_BOUNDARY_EDGES".into(), 3)));
        assert!(result.counters.iter().all(|(name, _)| !name.starts_with("LEAN_")));

        shaped.rows.uvs[0].uv[1] = 2.0;
        let refused = answer(&lean, materialized(&shaped.rows, &mesh, vec![]), commit()).unwrap();
        assert_eq!(refused.outcome, BATCH_DID_NOT_VALIDATE);
        assert_eq!(refused.detail, "AUDIT:V_OUT_OF_UNIT_RANGE");
        assert!(refused.view.is_none());
        assert!(refused.commit_records.is_none());
        shaped.rows.stations.clear();
        let decline = answer(&lean, materialized(&shaped.rows, &mesh, vec![]), commit()).unwrap_err();
        assert!(decline.reason().contains(super::NOT_PROVEN_CLEAN));
    }

    #[test]
    fn offset_normals_make_the_summary_normal_and_name_their_law() {
        let shaped = shaped_triangle();
        let mesh = shaped.mesh.clone().expect("the mesh is captured");
        let keys: Vec<String> = mesh.vertices.iter().map(|vertex| vertex.key.clone()).collect();
        let normals: Vec<(String, [f64; 3])> = keys.iter().map(|key| (key.clone(), [0.0, 0.6, 0.8])).collect();
        let alpha = rat(1, 40);
        let place = domain("pd:tri", &alpha, "0.025", None);
        let found = answer(&place, materialized(&shaped.rows, &mesh, normals.clone()), None).unwrap_or_else(|decline| panic!("{decline:?}"));
        assert_eq!(found.offset_normal_law, OFFSET_NORMAL_LAW);
        assert_eq!(found.offset_normals_digest, offset_normals_digest(&normals));
        assert_eq!(found.normal, summary_normal(&normals));
    }

    #[test]
    fn an_empty_batch_without_offset_normals_is_refused_by_name() {
        let mut shaped = shaped_triangle();
        shaped.rows.faces.clear();
        let mesh = shaped.mesh.clone().expect("the mesh is captured");
        let alpha = rat(1, 40);
        let place = domain("pd:tri", &alpha, "0.025", None);
        let found = answer(&place, materialized(&shaped.rows, &mesh, Vec::new()), None).unwrap_or_else(|decline| panic!("{decline:?}"));
        assert_eq!(found.outcome, PRODUCTION_EMPTY_BATCH);
        assert_eq!(found.detail, "the batch has no faces or no vertices at width 0.025: no plane normal to offset along");
    }

    #[test]
    fn the_readers_of_the_rows_count_and_name_the_chains_of_the_rows() {
        let shaped = shaped_triangle();
        let counts = shape_counts::<Decline>(&shaped.rows, |_| Ok(false), || unreachable!()).unwrap().expect("each row one record");
        assert_eq!(&counts[..4], &[1, 1, 0, 3], "one triangle, one face, no quad, three vertices");
        let (interface, boundary) = view_chains(&shaped.rows).unwrap().expect("the rows hold their chains");
        let (ids, other) = chain_ids(&shaped.rows, 7).unwrap().expect("the rows hold their chains");
        assert_eq!(boundary.len(), ids.len());
        assert_eq!(interface.len(), other.len());
        assert!(ids.iter().all(|(_, keys)| keys.iter().all(|key| key.0 == 7)), "every key of the class asked");
        let mut shifts: HashMap<String, [f64; 3], FxBuild> = HashMap::default();
        shifts.insert("v:a".to_owned(), [0.0, 0.0, 1.0]);
        let empty = crate::assemble::Mesh::default();
        match mesh_view(&shaped.rows, &empty, 0, "r", [0.0, 0.0, 1.0], &shifts, None) {
            Err(Decline::Input(text)) => assert_eq!(text, "the batch has no faces or no vertices (ADAPTER_EMPTY_BATCH)"),
            other => panic!("an empty mesh is not declined: {other:?}"),
        }
    }
}
