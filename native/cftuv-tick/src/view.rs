//! VIEW_BYTES_V1 of a materialized domain from native rows: `envelope_view_bytes.encode_view(build_domain_view(result), structure_token(view))`.
//!
//! The pyo3-free core of `cftuv-python/src/domain_view.rs` (VIEW_BYTES_NATIVE_V1): the reader there turns the batch objects into a `ViewInput`, the
//! tick hands its own rows. Every view the oracle would refuse to the writer (`ADAPTER_*`) and every value the encoder would not repeat exactly is a
//! decline (`Err(text)`): the oracle then answers.
//!
//! The structure token is `blake2b(repr((faces, seams, refs, len(uvs))), digest_size=10)`: the `repr` is written here (tuples of `int`, `str` and `None`).

use std::collections::{BTreeSet, HashMap};
use std::fmt::Write as _;

use cftuv_canon::fxhash::FxBuild;

use crate::blake2b::blake2b_hex;
use crate::{declined as decline, Declined as Decline};

const MAGIC: &[u8; 4] = b"CFVB";
const VERSION: u16 = 1;
const TOKEN_BYTES: usize = 20;

/// One vertex of the view: the key (`vert_key.value`), the position and the location reference (`semantic_location_ref.value`).
#[derive(Clone, Debug, PartialEq)]
pub struct ViewVertex {
    pub key: String,
    pub position: [f64; 3],
    pub reference: Option<String>,
}

/// One face read from the batch: its vertex keys, its UV pairs (`uv_facts`) and its ownership claim.
#[derive(Clone, Debug, PartialEq)]
pub struct KeyedFace {
    pub ring: Vec<String>,
    pub uvs: Vec<[f64; 2]>,
    pub claim: String,
}

/// The faces: read face by face (keys, checked here), or the resident mesh's numbered faces, flat UV and owners (taken as they are).
pub enum ViewFaces<'a> {
    Keyed(&'a [KeyedFace]),
    Resident { faces: &'a [Vec<u32>], uvs: &'a [f64], owners: &'a [i64] },
}

/// What the view is written from.
pub struct ViewInput<'a> {
    pub patch_id: i64,
    pub revision: &'a str,
    /// The plane normal of the domain (`result.normal`).
    pub plane: [f64; 3],
    /// The offset normal of every vertex (`vertex_normals`); empty: every vertex shifts along the plane normal.
    pub shifts: &'a HashMap<String, [f64; 3], FxBuild>,
    /// The source normal the plane normal must not oppose, when there are no offset normals and the source normal is truthy.
    pub source: Option<[f64; 3]>,
    /// The vertices in the order of the view (sorted by key).
    pub vertices: &'a [ViewVertex],
    pub faces: ViewFaces<'a>,
    /// The vertex keys of every interface chain (seams).
    pub interface_chains: &'a [Vec<String>],
    /// `(name, vertex keys)` of every boundary chain, in any order (sorted by name here, stably).
    pub boundary_chains: &'a [(String, Vec<String>)],
}

/// The strings of the encoder in the order of their first number (`number_of`), borrowed from the input.
#[derive(Default)]
struct Strings<'a> {
    order: Vec<&'a str>,
    index: HashMap<&'a str, u32, FxBuild>,
}

impl<'a> Strings<'a> {
    fn number_of(&mut self, value: &'a str) -> Decline<u32> {
        if let Some(found) = self.index.get(value) {
            return Ok(*found);
        }
        let Ok(next) = u32::try_from(self.order.len()) else {
            return decline("too many strings");
        };
        self.index.insert(value, next);
        self.order.push(value);
        Ok(next)
    }
}

fn u32_of(value: usize, what: &str) -> Decline<u32> {
    match u32::try_from(value) {
        Ok(found) => Ok(found),
        Err(_) => decline(format!("{what} is past uint32")),
    }
}

/// `repr` of a reference (`str`), when it is the plain single-quoted ASCII form.
fn put_text_repr(out: &mut String, value: &str) -> Decline<()> {
    if !value.bytes().all(|byte| (0x20..0x7f).contains(&byte) && byte != b'\'' && byte != b'\\') {
        return decline("a vertex reference whose repr is not plain ASCII");
    }
    out.push('\'');
    out.push_str(value);
    out.push('\'');
    Ok(())
}

fn put_int_tuple(out: &mut String, values: &[u32]) {
    out.push('(');
    for (at, value) in values.iter().enumerate() {
        if at > 0 {
            out.push_str(", ");
        }
        let _ = write!(out, "{value}");
    }
    if values.len() == 1 {
        out.push(',');
    }
    out.push(')');
}

fn put_rows(out: &mut String, rows: &[Vec<u32>]) {
    out.push('(');
    for (at, row) in rows.iter().enumerate() {
        if at > 0 {
            out.push_str(", ");
        }
        put_int_tuple(out, row);
    }
    if rows.len() == 1 {
        out.push(',');
    }
    out.push(')');
}

/// `_claim_ordinals`: `claim:N` -> N for every claim when every suffix is plain digits; any other suffix is declined (Python's `int` reads more forms).
pub fn claim_ordinals<'a>(names: impl IntoIterator<Item = &'a str>) -> Decline<HashMap<&'a str, i64, FxBuild>> {
    let mut found = HashMap::default();
    for name in names {
        let Some((_, suffix)) = name.split_once(':') else {
            return decline("an ownership claim without ':'");
        };
        if suffix.is_empty() || suffix.len() > 18 || !suffix.bytes().all(|byte| byte.is_ascii_digit()) {
            return decline("an ownership claim whose ordinal is not plain digits");
        }
        found.insert(name, suffix.parse::<i64>().map_err(|_| "an ownership ordinal".to_string())?);
    }
    Ok(found)
}

/// The VIEW_BYTES_V1 bytes of `input`, or the text of a decline.
pub fn view_bytes<'a>(input: &ViewInput<'a>) -> Decline<Vec<u8>> {
    let plane = input.plane;
    if !plane.iter().all(|value| value.is_finite()) {
        return decline("the plane normal is not finite (ADAPTER_NORMAL_MISSING)");
    }
    if let (Some(source), true) = (input.source, input.shifts.is_empty()) {
        let dot = plane[0] * source[0] + plane[1] * source[1] + plane[2] * source[2];
        #[allow(clippy::neg_cmp_op_on_partial_ord)] // a NaN opposes too, as in the reference
        if !(dot > 0.0) {
            return decline("the plane normal opposes the source (ADAPTER_NORMAL_OPPOSES_SOURCE)");
        }
    }
    let vertices = input.vertices;
    let mut index: HashMap<&str, u32, FxBuild> = HashMap::with_capacity_and_hasher(vertices.len(), FxBuild::default());
    for (number, vertex) in vertices.iter().enumerate() {
        index.insert(vertex.key.as_str(), u32_of(number, "a vertex number")?);
    }
    let count = vertices.len();
    let mut positions = Vec::with_capacity(count * 3);
    let mut normals = Vec::with_capacity(count * 3);
    for vertex in vertices {
        if !vertex.position.iter().all(|value| value.is_finite()) {
            return decline("a vertex position is not finite (ADAPTER_NON_FINITE_BATCH)");
        }
        let shift = if input.shifts.is_empty() {
            plane
        } else {
            match input.shifts.get(&vertex.key) {
                Some(found) => *found,
                None => return decline("the offset normal of a vertex is absent (ADAPTER_NORMAL_MISSING)"),
            }
        };
        positions.extend_from_slice(&vertex.position);
        normals.extend_from_slice(&shift);
    }
    // faces: loops, UV, owners
    let (keyed_faces, keyed_uvs, keyed_owners);
    let (faces, uvs, owners): (&[Vec<u32>], &[f64], &[i64]) = match &input.faces {
        ViewFaces::Resident { faces, uvs, owners } => (faces, uvs, owners),
        ViewFaces::Keyed(read) => {
            let mut faces = Vec::with_capacity(read.len());
            let mut uvs = Vec::new();
            for face in read.iter() {
                let mut ring = Vec::with_capacity(face.ring.len());
                for key in &face.ring {
                    match index.get(key.as_str()) {
                        Some(found) => ring.push(*found),
                        None => return decline("a face vertex is missing (ADAPTER_FACE_VERTEX_MISSING)"),
                    }
                }
                for [u, v] in &face.uvs {
                    if !(u.is_finite() && v.is_finite()) {
                        return decline("a UV is not finite (ADAPTER_NON_FINITE_BATCH)");
                    }
                    uvs.push(*u);
                    uvs.push(*v);
                }
                faces.push(ring);
            }
            let names: BTreeSet<&str> = read.iter().map(|face| face.claim.as_str()).collect();
            let ordinals = claim_ordinals(names)?;
            keyed_owners = read.iter().map(|face| ordinals[face.claim.as_str()]).collect::<Vec<i64>>();
            keyed_faces = faces;
            keyed_uvs = uvs;
            (&keyed_faces, &keyed_uvs, &keyed_owners)
        }
    };
    // seams: every consecutive pair of an interface chain whose two keys are vertices of the view
    let mut seams: BTreeSet<(u32, u32)> = BTreeSet::new();
    for keys in input.interface_chains {
        for pair in keys.windows(2) {
            if let (Some(first), Some(second)) = (index.get(pair[0].as_str()), index.get(pair[1].as_str())) {
                if pair[0] != pair[1] {
                    seams.insert(if first <= second { (*first, *second) } else { (*second, *first) });
                }
            }
        }
    }
    let mut chains: Vec<&'a (String, Vec<String>)> = input.boundary_chains.iter().collect();
    chains.sort_by(|a, b| a.0.cmp(&b.0));
    let mut walls: Vec<Vec<u32>> = Vec::new();
    for (name, keys) in &chains {
        let mut parts = name.split(':');
        parts.next();
        let Some(kind) = parts.next() else {
            return decline("a boundary chain name without ':'");
        };
        if kind == "WALL" {
            walls.push(keys.iter().filter_map(|key| index.get(key.as_str()).copied()).collect());
        }
    }
    // the structure token: blake2b(repr((faces, seams, refs, len(uvs))), digest_size=10)
    let mut shown = String::with_capacity(faces.len() * 24 + count * 24);
    shown.push('(');
    put_rows(&mut shown, faces);
    shown.push_str(", ");
    let seam_rows: Vec<Vec<u32>> = seams.iter().map(|(a, b)| vec![*a, *b]).collect();
    put_rows(&mut shown, &seam_rows);
    shown.push_str(", (");
    for (at, vertex) in vertices.iter().enumerate() {
        if at > 0 {
            shown.push_str(", ");
        }
        match &vertex.reference {
            None => shown.push_str("None"),
            Some(reference) => put_text_repr(&mut shown, reference)?,
        }
    }
    if count == 1 {
        shown.push(',');
    }
    let uv_pairs = uvs.len() / 2;
    let _ = write!(shown, "), {uv_pairs})");
    let token = blake2b_hex(shown.as_bytes(), TOKEN_BYTES / 2);
    // the encoder: strings numbered in the order of `_encode`
    let mut strings = Strings::default();
    let revision_number = strings.number_of(input.revision)?;
    let mut refs = Vec::with_capacity(count);
    for vertex in vertices {
        refs.push(match &vertex.reference {
            None => 0,
            Some(reference) => strings.number_of(reference)?.checked_add(1).ok_or_else(|| "a reference number".to_string())?,
        });
    }
    let mut wall_starts = vec![0u32];
    let mut wall_items: Vec<u32> = Vec::new();
    for wall in &walls {
        wall_items.extend_from_slice(wall);
        wall_starts.push(u32_of(wall_items.len(), "the wall items")?);
    }
    let mut chain_names = Vec::with_capacity(chains.len());
    for (name, _keys) in chains.iter().copied() {
        chain_names.push(strings.number_of(name)?);
    }
    let mut chain_starts = vec![0u32];
    let mut chain_items: Vec<u32> = Vec::new();
    for (_name, keys) in chains.iter().copied() {
        for key in keys {
            chain_items.push(strings.number_of(key)?);
        }
        chain_starts.push(u32_of(chain_items.len(), "the chain items")?);
    }
    let mut face_starts = vec![0u32];
    let mut corners: Vec<u32> = Vec::new();
    for face in faces {
        corners.extend_from_slice(face);
        face_starts.push(u32_of(corners.len(), "the face corners")?);
    }
    let seam_flat: Vec<u32> = seams.iter().flat_map(|(a, b)| [*a, *b]).collect();
    let mut offsets = vec![0u32];
    let mut blob: Vec<u8> = Vec::new();
    for text in &strings.order {
        blob.extend_from_slice(text.as_bytes());
        offsets.push(u32_of(blob.len(), "the string bytes")?);
    }
    let counts = [
        u32_of(count, "the vertices")?,
        u32_of(faces.len(), "the faces")?,
        u32_of(corners.len(), "the corners")?,
        u32_of(uv_pairs, "the UV")?,
        u32_of(seams.len(), "the seams")?,
        u32_of(walls.len(), "the walls")?,
        u32_of(wall_items.len(), "the wall items")?,
        u32_of(chains.len(), "the chains")?,
        u32_of(chain_items.len(), "the chain items")?,
        u32_of(strings.order.len(), "the strings")?,
        u32_of(blob.len(), "the string bytes")?,
        revision_number,
        0,
        0,
    ];
    let mut out: Vec<u8> = Vec::with_capacity(80 + positions.len() * 16 + uvs.len() * 8 + corners.len() * 4 + blob.len());
    out.extend_from_slice(MAGIC);
    out.extend_from_slice(&VERSION.to_le_bytes());
    out.extend_from_slice(&0u16.to_le_bytes());
    out.extend_from_slice(&input.patch_id.to_le_bytes());
    for value in counts {
        out.extend_from_slice(&value.to_le_bytes());
    }
    out.extend_from_slice(token.as_bytes());
    for value in positions.iter().chain(&normals).chain(uvs) {
        out.extend_from_slice(&value.to_le_bytes());
    }
    for value in owners {
        out.extend_from_slice(&value.to_le_bytes());
    }
    for part in [&face_starts, &corners, &seam_flat, &refs, &wall_starts, &wall_items, &chain_names, &chain_starts, &chain_items, &offsets] {
        for value in part.iter() {
            out.extend_from_slice(&value.to_le_bytes());
        }
    }
    out.extend_from_slice(&blob);
    Ok(out)
}
