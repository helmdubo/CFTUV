//! Frame assembly from VIEW_BYTES_V1. The full mesh and local group use the same weld law and ordering.
use std::collections::HashMap;

mod compose;
mod edges;
mod output;
mod sample;
mod weld;
pub use compose::{compose_sample, Composed};
pub use edges::EdgeBuffers;
pub use output::{FrameBuffers, Layout};
pub use sample::{assemble_product, assemble_sample, FrameDomain, FrameInput, FrameSample, MeshReceipt};
pub use weld::{weld, Law, WeldAnswer, WeldDomain, WeldReport, WELD_LOCATION_PREFIX};

type Decline = String;
type FaceEdge = (i64, Uv, Uv);
type WallSplit = (usize, usize, usize, usize, usize, f64);
type Reports = ((u64, u64), (f64, u64), u64);

pub type Point = [f64; 3];

fn sub(a: &Point, b: &Point) -> Point {
    [b[0] - a[0], b[1] - a[1], b[2] - a[2]]
}

fn cross(l: &Point, r: &Point) -> Point {
    [l[1] * r[2] - l[2] * r[1], l[2] * r[0] - l[0] * r[2], l[0] * r[1] - l[1] * r[0]]
}

fn dot(l: &Point, r: &Point) -> f64 {
    l[0] * r[0] + l[1] * r[1] + l[2] * r[2]
}

/// `off_plane_measure` over read arrays; `Err` declines.
pub fn off_plane(positions: &[Point], faces: &[Vec<i64>]) -> Result<(f64, u64), Decline> {
    let mut worst = 0.0f64;
    let mut off = 0u64;
    for face in faces {
        if face.len() < 4 {
            continue;
        }
        let mut points = Vec::with_capacity(face.len());
        for &index in face {
            if index < 0 || index as u64 >= positions.len() as u64 {
                return Err(format!("face vertex {index} is outside the positions"));
            }
            points.push(positions[index as usize]);
        }
        let origin = points[0];
        let mut normal: Point = [0.0, 0.0, 0.0];
        for index in 1..points.len() - 1 {
            let part = cross(&sub(&origin, &points[index]), &sub(&origin, &points[index + 1]));
            normal = [normal[0] + part[0], normal[1] + part[1], normal[2] + part[2]];
        }
        let length = dot(&normal, &normal).sqrt();
        if !length.is_finite() {
            return Err("a face normal is not finite".to_string());
        }
        if length == 0.0 {
            continue;
        }
        let mut deviation = f64::NEG_INFINITY;
        for (at, point) in points[1..].iter().enumerate() {
            let value = dot(&sub(&origin, point), &normal).abs() / length;
            if !value.is_finite() {
                return Err("a face deviation is not finite".to_string());
            }
            if at == 0 || value > deviation {
                deviation = value;
            }
        }
        if deviation > worst {
            worst = deviation;
        }
        let scaled = deviation * 1e9;
        if !scaled.is_finite() {
            return Err("a face deviation in nanometres is not finite (Python's `round` raises)".to_string());
        }
        if scaled.round_ties_even() > 0.0 {
            off += 1;
        }
    }
    Ok((worst, off))
}

pub type Uv = [f64; 2];

/// `cross_domain_seams` over read arrays; `Err` declines.
pub fn cross_seams(faces: &[Vec<i64>], uvs: &[Uv], face_domain: &[i64]) -> Result<Vec<(i64, i64)>, Decline> {
    // edge -> (sides seen, first side, second side); a side is (domain, uv at the smaller vertex, uv at the larger)
    let mut edges: HashMap<(i64, i64), (u32, FaceEdge, FaceEdge)> = HashMap::new();
    let mut cursor = 0usize;
    for (number, face) in faces.iter().enumerate() {
        let size = face.len();
        let domain = *face_domain.get(number).ok_or("a face has no domain")?;
        if cursor + size > uvs.len() {
            return Err("the faces have more loops than the uvs".to_string());
        }
        for position in 0..size {
            let next = (position + 1) % size;
            let (mut first, mut second) = (face[position], face[next]);
            let (mut uv_first, mut uv_second) = (uvs[cursor + position], uvs[cursor + next]);
            if first > second {
                std::mem::swap(&mut first, &mut second);
                std::mem::swap(&mut uv_first, &mut uv_second);
            }
            let side = (domain, uv_first, uv_second);
            edges
                .entry((first, second))
                .and_modify(|entry| {
                    if entry.0 == 1 {
                        entry.2 = side;
                    }
                    entry.0 += 1;
                })
                .or_insert((1, side, side));
        }
        cursor += size;
    }
    let mut found: Vec<(i64, i64)> = edges
        .into_iter()
        .filter(|(_, (count, a, b))| *count == 2 && a.0 != b.0 && (a.1 != b.1 || a.2 != b.2))
        .map(|(edge, _)| edge)
        .collect();
    found.sort_unstable();
    Ok(found)
}

/// `half_edge_conflicts` over read faces.
pub fn half_edges(faces: &[Vec<i64>]) -> u64 {
    let mut seen: HashMap<(i64, i64), u32> = HashMap::new();
    for face in faces {
        let size = face.len();
        for position in 0..size {
            *seen.entry((face[position], face[(position + 1) % size])).or_insert(0) += 1;
        }
    }
    seen.values().filter(|count| **count > 1).count() as u64
}

/// A split that found its edge: the corner of the face it follows, and what `_split_plan` keeps of it.
struct PlacedSplit {
    short: usize,
    node: usize,
    from_loop: usize,
    to_loop: usize,
    share: f64,
}

/// `mesh_glue._split_plan(d_faces, entries)`: `(face, corner) -> split`, and how many were not placed.
fn split_plan(faces: &[Vec<usize>], entries: &[(usize, usize, usize, usize, usize, f64)]) -> (HashMap<(usize, usize), PlacedSplit>, usize) {
    let edge = |a: usize, b: usize| if a <= b { (a, b) } else { (b, a) };
    let mut wanted: HashMap<(usize, usize), &WallSplit> = HashMap::new();
    for entry in entries {
        wanted.entry(edge(entry.1, entry.2)).or_insert(entry);
    }
    let duplicates = entries.len() - wanted.len();
    let mut plan = HashMap::new();
    let mut loop_at = 0usize;
    for (number, face) in faces.iter().enumerate() {
        let size = face.len();
        for corner in 0..size {
            let next = (corner + 1) % size;
            if let Some(entry) = wanted.remove(&edge(face[corner], face[next])) {
                let (here, there) = (loop_at + corner, loop_at + next);
                let (from_loop, to_loop) = if face[corner] == entry.1 { (here, there) } else { (there, here) };
                plan.insert((number, corner), PlacedSplit { short: entry.3, node: entry.4, from_loop, to_loop, share: entry.5 });
            }
        }
        loop_at += size;
    }
    (plan, duplicates + wanted.len())
}

/// `_run_between`: a path along `anchors` from one end of `pair` to the other through `src:` keys the pair's domain does not hold.
fn run_between(anchors: &[u32], pair: (u32, u32), own: &std::collections::HashSet<u32>) -> bool {
    let inside = |key: u32| key == pair.0 || key == pair.1;
    for (at, &key) in anchors.iter().enumerate() {
        if !inside(key) {
            continue;
        }
        for stop in at + 1..anchors.len() {
            if anchors[stop] == key {
                break;
            }
            if inside(anchors[stop]) {
                let between = &anchors[at + 1..stop];
                if !between.is_empty() && between.iter().all(|item| !own.contains(item)) {
                    return true;
                }
                break;
            }
        }
    }
    false
}

/// `seam_report_numbers` over interned chains: per domain `(kind, keys)` with kind 0 SOURCE, 1 WALL, 2 other; keys as ids, `src`/`clip` flags per id.
pub fn seam_numbers(domains: &[Vec<(u8, Vec<u32>)>], is_src: &[bool], is_clip: &[bool]) -> (u64, u64) {
    use std::collections::{HashMap, HashSet};

    let pair_of = |a: u32, b: u32| if a <= b { (a, b) } else { (b, a) };
    let mut by_pair: HashMap<(u32, u32), Vec<i64>> = HashMap::new();
    let mut clip_vertices = 0u64;
    let mut anchored: Vec<(usize, Vec<u32>)> = Vec::new();
    let mut held: HashMap<usize, HashSet<u32>> = HashMap::new();
    for (number, chains) in domains.iter().enumerate() {
        for (kind, keys) in chains {
            if *kind > 1 {
                continue;
            }
            let anchors: Vec<usize> = (0..keys.len()).filter(|&index| is_src[keys[index] as usize]).collect();
            clip_vertices += keys.iter().filter(|key| is_clip[**key as usize]).count() as u64;
            held.entry(number).or_default().extend(anchors.iter().map(|&index| keys[index]));
            if *kind != 0 {
                continue;
            }
            anchored.push((number, anchors.iter().map(|&index| keys[index]).collect()));
            for window in anchors.windows(2) {
                by_pair.entry(pair_of(keys[window[0]], keys[window[1]])).or_default().push((window[1] - window[0] - 1) as i64);
            }
        }
    }
    let mut junctions = by_pair
        .values()
        .filter(|counts| counts.len() > 1 && counts.iter().any(|count| *count != counts[0]))
        .count() as u64;
    // _anchors_between
    let mut runs: HashMap<usize, Vec<&Vec<u32>>> = HashMap::new();
    let mut consecutive: HashMap<usize, HashSet<(u32, u32)>> = HashMap::new();
    let mut where_: HashMap<u32, HashSet<(usize, usize)>> = HashMap::new();
    for (number, anchors) in &anchored {
        let chains = runs.entry(*number).or_default();
        for key in anchors {
            where_.entry(*key).or_default().insert((*number, chains.len()));
        }
        chains.push(anchors);
        consecutive.entry(*number).or_default().extend(anchors.windows(2).map(|window| pair_of(window[0], window[1])));
    }
    let empty: HashSet<u32> = HashSet::new();
    let mut open_pairs: HashSet<(u32, u32)> = HashSet::new();
    for (number, pairs) in &consecutive {
        for &pair in pairs {
            if pair.0 == pair.1 || open_pairs.contains(&pair) {
                continue;
            }
            let (Some(first), Some(second)) = (where_.get(&pair.0), where_.get(&pair.1)) else { continue };
            let own = held.get(number).unwrap_or(&empty);
            for &(other, at) in first.intersection(second) {
                if other != *number && !consecutive[&other].contains(&pair) && run_between(runs[&other][at], pair, own) {
                    open_pairs.insert(pair);
                    break;
                }
            }
        }
    }
    junctions += open_pairs.len() as u64;
    (junctions, clip_vertices)
}

pub type Chains = (Vec<Vec<(u8, Vec<u32>)>>, Vec<bool>, Vec<bool>);

const VIEW_MAGIC: &[u8; 4] = b"CFVB";
const VIEW_VERSION: u16 = 1;
const VIEW_FAILED: u16 = 1;
pub const VIEW_HEADER_BYTES: usize = 4 + 2 + 2 + 8 + 14 * 4 + 20;

/// One parsed VIEW_BYTES_V1: the arrays `decode_view` builds its tuples from, with the texts borrowed from the bytes.
pub struct ParsedView<'a> {
    pub patch_id: i64,
    pub positions: Vec<Point>,
    pub normals: Vec<Point>,
    pub uvs: Vec<Uv>,
    pub owners: Vec<i64>,
    pub faces: Vec<Vec<usize>>,
    pub seams: Vec<(usize, usize)>,
    /// `0` - `None`, else the number of the text + 1.
    pub refs: Vec<u32>,
    pub walls: Vec<Vec<usize>>,
    pub chains: Vec<(usize, Vec<usize>)>,
    pub texts: Vec<&'a str>,
    pub revision: usize,
    pub token: &'a str,
}

struct Reader<'a> {
    data: &'a [u8],
    at: usize,
}

impl<'a> Reader<'a> {
    fn take(&mut self, size: usize, what: &str) -> Result<&'a [u8], Decline> {
        let end = self.at.checked_add(size).ok_or_else(|| format!("the {what} of a view overflow"))?;
        if end > self.data.len() {
            return Err(format!("the view bytes end inside the {what}"));
        }
        let part = &self.data[self.at..end];
        self.at = end;
        Ok(part)
    }

    fn f64s(&mut self, count: usize, what: &str) -> Result<Vec<f64>, Decline> {
        let part = self.take(count.checked_mul(8).ok_or_else(|| format!("the {what} of a view overflow"))?, what)?;
        Ok(part.as_chunks::<8>().0.iter().copied().map(f64::from_le_bytes).collect())
    }

    fn i64s(&mut self, count: usize, what: &str) -> Result<Vec<i64>, Decline> {
        let part = self.take(count.checked_mul(8).ok_or_else(|| format!("the {what} of a view overflow"))?, what)?;
        Ok(part.as_chunks::<8>().0.iter().copied().map(i64::from_le_bytes).collect())
    }

    fn u32s(&mut self, count: usize, what: &str) -> Result<Vec<u32>, Decline> {
        let part = self.take(count.checked_mul(4).ok_or_else(|| format!("the {what} of a view overflow"))?, what)?;
        Ok(part.as_chunks::<4>().0.iter().copied().map(u32::from_le_bytes).collect())
    }
}

fn finite_points(values: Vec<f64>, what: &str) -> Result<Vec<Point>, Decline> {
    if values.iter().any(|value| !value.is_finite()) {
        return Err(format!("{what} is not finite"));
    }
    Ok(values.as_chunks::<3>().0.to_vec())
}

/// `(starts, flat)` into rows; the starts begin at 0, never go back and end at the flat length (else `decode_view`'s slices would differ).
fn rows(starts: &[u32], flat: &[u32], bound: usize, what: &str) -> Result<Vec<Vec<usize>>, Decline> {
    if starts.first() != Some(&0) || *starts.last().unwrap() as usize != flat.len() || starts.windows(2).any(|pair| pair[1] < pair[0]) {
        return Err(format!("the starts of the {what} are not a run over its items"));
    }
    let mut found = Vec::with_capacity(starts.len() - 1);
    for pair in starts.windows(2) {
        let row = &flat[pair[0] as usize..pair[1] as usize];
        if row.iter().any(|item| *item as usize >= bound) {
            return Err(format!("an item of the {what} is outside its table"));
        }
        found.push(row.iter().map(|item| *item as usize).collect());
    }
    Ok(found)
}

/// The header of VIEW_BYTES_V1 (its size, magic and version), or the decline.
pub fn check_view_header(data: &[u8]) -> Result<(), Decline> {
    if data.len() < VIEW_HEADER_BYTES || &data[0..4] != VIEW_MAGIC || u16::from_le_bytes([data[4], data[5]]) != VIEW_VERSION {
        return Err("not VIEW_BYTES_V1 bytes".to_string());
    }
    Ok(())
}

/// One VIEW_BYTES_V1 parsed as `decode_view` reads it; `Err` declines.
pub fn parse_view(data: &[u8]) -> Result<ParsedView<'_>, Decline> {
    check_view_header(data)?;
    if u16::from_le_bytes([data[6], data[7]]) & VIEW_FAILED != 0 {
        return Err("a failed view reached the assembly".to_string());
    }
    let count = |at: usize| u32::from_le_bytes(data[16 + 4 * at..20 + 4 * at].try_into().unwrap()) as usize;
    let (vertices, faces, corners, loops, seams, walls, wall_items, chains, chain_items, strings, blob) =
        (count(0), count(1), count(2), count(3), count(4), count(5), count(6), count(7), count(8), count(9), count(10));
    let (revision, token_bytes) = (count(11), &data[72..92]);
    let mut reader = Reader { data, at: VIEW_HEADER_BYTES };
    let positions = finite_points(reader.f64s(3 * vertices, "positions")?, "a position")?;
    let normals = finite_points(reader.f64s(3 * vertices, "normals")?, "a normal")?;
    let uv_values = reader.f64s(2 * loops, "uvs")?;
    if uv_values.iter().any(|value| !value.is_finite()) {
        return Err("a uv is not finite".to_string());
    }
    let uvs = uv_values.as_chunks::<2>().0.to_vec();
    let owners = reader.i64s(faces, "owners")?;
    let face_starts = reader.u32s(faces + 1, "face starts")?;
    let face_corners = reader.u32s(corners, "face corners")?;
    let seam_flat = reader.u32s(2 * seams, "seams")?;
    let refs = reader.u32s(vertices, "vertex references")?;
    let wall_starts = reader.u32s(walls + 1, "wall starts")?;
    let wall_flat = reader.u32s(wall_items, "wall vertices")?;
    let chain_names = reader.u32s(chains, "chain names")?;
    let chain_starts = reader.u32s(chains + 1, "chain starts")?;
    let chain_flat = reader.u32s(chain_items, "chain keys")?;
    let offsets = reader.u32s(strings + 1, "text offsets")?;
    let text_blob = reader.take(blob, "texts")?;
    let mut texts = Vec::with_capacity(strings);
    if offsets.windows(2).any(|pair| pair[1] < pair[0]) || offsets.iter().any(|offset| *offset as usize > blob) {
        return Err("the text offsets are not a run over the texts".to_string());
    }
    for pair in offsets.windows(2) {
        texts.push(std::str::from_utf8(&text_blob[pair[0] as usize..pair[1] as usize]).map_err(|_| "a text of a view is not UTF-8".to_string())?);
    }
    if revision >= strings || refs.iter().any(|item| *item as usize > strings) || chain_names.iter().any(|item| *item as usize >= strings) {
        return Err("a text number of a view is outside its table".to_string());
    }
    let end = token_bytes.iter().rposition(|byte| *byte != 0).map_or(0, |at| at + 1);
    let token = std::str::from_utf8(&token_bytes[..end]).ok().filter(|text| text.is_ascii() && !text.is_empty()).ok_or("the structure token is not ASCII or is empty (the host would compute it)")?;
    let seams = seam_flat
        .as_chunks::<2>().0.iter()
        .map(|pair| if (pair[0] as usize) < vertices && (pair[1] as usize) < vertices { Ok((pair[0] as usize, pair[1] as usize)) } else { Err("a seam vertex is outside the domain".to_string()) })
        .collect::<Result<Vec<_>, Decline>>()?;
    let chain_rows = rows(&chain_starts, &chain_flat, strings, "chain keys")?;
    Ok(ParsedView {
        patch_id: i64::from_le_bytes(data[8..16].try_into().unwrap()),
        positions,
        normals,
        uvs,
        owners,
        faces: rows(&face_starts, &face_corners, vertices, "face corners")?,
        seams,
        refs,
        walls: rows(&wall_starts, &wall_flat, vertices, "wall vertices")?,
        chains: chain_names.iter().map(|name| *name as usize).zip(chain_rows).collect(),
        texts,
        revision,
        token,
    })
}

/// What `mesh_assemble` answers, before the reports' digest (which needs the GIL).
pub struct Assembled {
    pub weld: WeldAnswer,
    pub faces: Vec<Vec<i64>>,
    pub uvs: Vec<Uv>,
    pub face_domain: Vec<i64>,
    pub face_owner: Vec<i64>,
    pub seams: Vec<(i64, i64)>,
    pub folds: usize,
    pub vertex_counts: Vec<usize>,
    pub loop_counts: Vec<usize>,
    /// `glue_domains`: per domain `(view loop the new one stands before, anchor loop, vertex loop, share)` (law `WALL_EDGE_SPLIT_V1`).
    pub wall_splits: Vec<Vec<(usize, usize, usize, f64)>>,
    pub unplaced: usize,
    /// `(junctions, clip vertices)`, `(worst, off)`, conflicts: only when the reports are asked.
    pub reports: Option<Reports>,
}

/// The chains of the parsed views interned as `read_chains` does: the keys numbered in the order they are first met over all domains.
fn intern_chains(views: &[ParsedView<'_>]) -> Result<Chains, Decline> {
    let mut ids: HashMap<&str, u32> = HashMap::new();
    let (mut is_src, mut is_clip) = (Vec::new(), Vec::new());
    let mut domains = Vec::with_capacity(views.len());
    for view in views {
        let mut found = Vec::with_capacity(view.chains.len());
        for (name, keys) in &view.chains {
            let kind = match view.texts[*name].split(':').nth(1) {
                Some("SOURCE") => 0u8,
                Some("WALL") => 1u8,
                Some(_) => 2u8,
                None => return Err("a chain name has no kind (Python's split raises)".to_string()),
            };
            let mut numbers = Vec::with_capacity(keys.len());
            for key in keys {
                let text = view.texts[*key];
                let next = ids.len() as u32;
                let id = *ids.entry(text).or_insert_with(|| {
                    is_src.push(text.starts_with("src:"));
                    is_clip.push(text.starts_with("clip:"));
                    next
                });
                numbers.push(id);
            }
            found.push((kind, numbers));
        }
        domains.push(found);
    }
    Ok((domains, is_src, is_clip))
}

/// The weld input of parsed views as `read_weld_domains` reads the domain objects: the `location:src:` references numbered in the order they are first met.
pub fn weld_domains(views: &[ParsedView<'_>]) -> Vec<WeldDomain> {
    weld_inputs(views.iter())
}

fn weld_inputs<'a, 'v: 'a>(views: impl ExactSizeIterator<Item = &'a ParsedView<'v>>) -> Vec<WeldDomain> {
    let mut ids: HashMap<&str, u32> = HashMap::new();
    let mut domains = Vec::with_capacity(views.len());
    for view in views {
        let refs = view
            .refs
            .iter()
            .map(|item| {
                if *item == 0 {
                    return None;
                }
                let text = view.texts[*item as usize - 1];
                if !text.starts_with(WELD_LOCATION_PREFIX) {
                    return None;
                }
                let next = ids.len() as u32;
                Some(*ids.entry(text).or_insert(next))
            })
            .collect();
        domains.push(WeldDomain { positions: view.positions.clone(), normals: view.normals.clone(), refs, walls: view.walls.clone(), faces: view.faces.clone() });
    }
    domains
}

/// `build_mesh_arrays` over parsed views (without the digest); `Err` declines.
pub fn assemble(views: &[ParsedView<'_>], patch_ids: &[i64], offset: f64, law: &Law, reports: bool) -> Result<Assembled, Decline> {
    if patch_ids.len() != views.len() {
        return Err("one patch id per view is expected".to_string());
    }
    let domains = weld_domains(views);
    let weld = weld(&domains, offset, law);
    if weld.positions.iter().any(|point| point.iter().any(|value| !value.is_finite())) {
        return Err("a welded position is not finite".to_string());
    }
    // mesh_glue.glue_domains
    let total_faces: usize = views.iter().map(|view| view.faces.len()).sum();
    let mut faces: Vec<Vec<i64>> = Vec::with_capacity(total_faces);
    let mut uvs: Vec<Uv> = Vec::with_capacity(views.iter().map(|view| view.uvs.len()).sum());
    let (mut face_domain, mut face_owner) = (Vec::with_capacity(total_faces), Vec::with_capacity(total_faces));
    let mut pairs: std::collections::BTreeSet<(i64, i64)> = std::collections::BTreeSet::new();
    let mut wall_splits: Vec<Vec<(usize, usize, usize, f64)>> = Vec::with_capacity(views.len());
    let mut unplaced = 0usize;
    for (ordinal, ((view, mapping), patch_id)) in views.iter().zip(&weld.index).zip(patch_ids).enumerate() {
        if view.owners.len() != view.faces.len() {
            return Err("the face owners of a view are not one per face".to_string());
        }
        let entries: Vec<(usize, usize, usize, usize, usize, f64)> = weld.splits.iter().filter(|item| item.0 == ordinal).copied().collect();
        let mut placed: Vec<(usize, usize, usize, f64)> = Vec::new();
        if entries.is_empty() {
            for face in &view.faces {
                faces.push(face.iter().map(|local| mapping[*local] as i64).collect());
            }
            uvs.extend_from_slice(&view.uvs);
        } else {
            if view.faces.iter().map(Vec::len).sum::<usize>() != view.uvs.len() {
                return Err("the faces of a split view do not match its uv count".to_string());
            }
            let (plan, missed) = split_plan(&view.faces, &entries);
            unplaced += missed;
            let mut loop_at = 0usize;
            for (number, face) in view.faces.iter().enumerate() {
                let mut corners: Vec<i64> = Vec::with_capacity(face.len() + 1);
                for (corner, local) in face.iter().enumerate() {
                    corners.push(mapping[*local] as i64);
                    uvs.push(view.uvs[loop_at + corner]);
                    if let Some(split) = plan.get(&(number, corner)) {
                        let (start, end) = (view.uvs[split.from_loop], view.uvs[split.to_loop]);
                        corners.push(weld.index[split.short][split.node] as i64);
                        uvs.push([start[0] + (end[0] - start[0]) * split.share, start[1] + (end[1] - start[1]) * split.share]);
                        placed.push((loop_at + corner + 1, split.from_loop, split.to_loop, split.share));
                    }
                }
                faces.push(corners);
                loop_at += face.len();
            }
        }
        wall_splits.push(placed);
        face_domain.extend(std::iter::repeat_n(*patch_id, view.faces.len()));
        face_owner.extend_from_slice(&view.owners);
        for (a, b) in &view.seams {
            let (a, b) = (mapping[*a] as i64, mapping[*b] as i64);
            pairs.insert(if a <= b { (a, b) } else { (b, a) });
        }
        let sorted = |a: i64, b: i64| if a <= b { (a, b) } else { (b, a) };
        for entry in &entries {
            let (anchor, vertex, node) = (mapping[entry.1] as i64, mapping[entry.2] as i64, weld.index[entry.3][entry.4] as i64);
            if pairs.remove(&sorted(anchor, vertex)) {
                pairs.insert(sorted(anchor, node));
                pairs.insert(sorted(node, vertex));
            }
        }
    }
    let folds = cross_seams(&faces, &uvs, &face_domain)?;
    let fold_count = folds.len();
    pairs.extend(folds);
    let seams: Vec<(i64, i64)> = pairs.into_iter().collect();
    let found_reports = if reports {
        let (chain_domains, is_src, is_clip) = intern_chains(views)?;
        Some((seam_numbers(&chain_domains, &is_src, &is_clip), off_plane(&weld.positions, &faces)?, half_edges(&faces)))
    } else {
        None
    };
    Ok(Assembled {
        vertex_counts: views.iter().map(|view| view.positions.len()).collect(),
        loop_counts: views.iter().zip(&wall_splits).map(|(view, placed)| view.uvs.len() + placed.len()).collect(),
        wall_splits,
        unplaced,
        weld,
        faces,
        uvs,
        face_domain,
        face_owner,
        seams,
        folds: fold_count,
        reports: found_reports,
    })
}

/// `rebased_view` on a parsed view: positions `p + s * dt`, uvs `uv + (l - uv) * (dt / alpha)`, `dt = alpha - certificate alpha`.
pub fn rebase(view: &mut ParsedView<'_>, slopes: &[f64], loops: &[f64], from: f64, alpha: f64) -> Result<(), Decline> {
    if !alpha.is_finite() || alpha <= 0.0 {
        return Err("the alpha of the tick is not positive".to_string());
    }
    let dt = alpha - from;
    if dt == 0.0 {
        return Ok(());
    }
    if slopes.len() != 3 * view.positions.len() {
        return Err("the position slopes are not one per vertex".to_string());
    }
    if loops.len() != 2 * view.uvs.len() {
        return Err("the loop slopes are not one per loop".to_string());
    }
    for (point, slope) in view.positions.iter_mut().zip(slopes.as_chunks::<3>().0) {
        for axis in 0..3 {
            point[axis] += slope[axis] * dt;
        }
    }
    let share = dt / alpha;
    for (uv, slope) in view.uvs.iter_mut().zip(loops.as_chunks::<2>().0) {
        for axis in 0..2 {
            uv[axis] = uv[axis] + (slope[axis] - uv[axis]) * share;
        }
    }
    if view.positions.iter().flatten().chain(view.uvs.iter().flatten()).any(|value| !value.is_finite()) {
        return Err("a rebased position or uv is not finite".to_string());
    }
    Ok(())
}

/// The faces, owners and seams of the rebuilt views in the new numbering (`mappings`: int64 little-endian, the mesh vertex of every local vertex).
pub struct Rebuilt {
    pub face_counts: Vec<usize>,
    pub sizes: Vec<i64>,
    pub corners: Vec<i64>,
    pub owners: Vec<i64>,
    pub seams: Vec<i64>,
    pub folds: Vec<i64>,
}

pub fn rebuild(parsed: &[ParsedView<'_>], mappings: &[Vec<i64>], patch_ids: &[i64]) -> Result<Rebuilt, Decline> {
    if mappings.len() != parsed.len() || patch_ids.len() != parsed.len() {
        return Err("one mapping and one patch id per view are expected".to_string());
    }
    let mut found = Rebuilt { face_counts: Vec::new(), sizes: Vec::new(), corners: Vec::new(), owners: Vec::new(), seams: Vec::new(), folds: Vec::new() };
    let mut faces: Vec<Vec<i64>> = Vec::new();
    let mut uvs: Vec<Uv> = Vec::new();
    let mut face_domain: Vec<i64> = Vec::new();
    for ((view, mapping), patch_id) in parsed.iter().zip(mappings).zip(patch_ids) {
        if mapping.iter().any(|value| *value < 0) {
            return Err("a mapping holds a negative mesh vertex".to_string());
        }
        let at = |local: usize| mapping.get(local).copied().ok_or_else(|| "a local vertex is outside its mapping".to_string());
        if view.owners.len() != view.faces.len() {
            return Err("the face owners of a view are not one per face".to_string());
        }
        if view.owners.iter().any(|owner| i32::try_from(*owner).is_err()) {
            return Err("a face owner is outside int32".to_string());
        }
        found.face_counts.push(view.faces.len());
        found.owners.extend_from_slice(&view.owners);
        for face in &view.faces {
            found.sizes.push(face.len() as i64);
            let corners = face.iter().map(|local| at(*local)).collect::<Result<Vec<i64>, Decline>>()?;
            found.corners.extend_from_slice(&corners);
            faces.push(corners);
        }
        for (a, b) in &view.seams {
            found.seams.push(at(*a)?);
            found.seams.push(at(*b)?);
        }
        uvs.extend_from_slice(&view.uvs);
        face_domain.extend(std::iter::repeat_n(*patch_id, view.faces.len()));
    }
    for (a, b) in cross_seams(&faces, &uvs, &face_domain)? {
        found.folds.push(a);
        found.folds.push(b);
    }
    Ok(found)
}

#[cfg(test)]
mod tests;
#[cfg(test)]
mod sample_tests;
