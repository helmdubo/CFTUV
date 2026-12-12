//! Miter and wall welds over one ordered set of domains, either the whole frame or a splice group.
use std::collections::HashMap;

use super::{cross, dot, sub, Point};

// ---------------------------------------------------------------------------------------------------------------------------------------------
// `mesh_weld(domains, offset)`: `kernel/src/cftuv_envelope/mesh_weld.py` `weld_core` (slice B2). Positions compare by their bits (`float.hex` of a finite
// float is its bits), normals by `==`; the Gauss-Jordan pivot is the first of equal magnitudes (`max` with a key), the weights fold left from zero.
// ---------------------------------------------------------------------------------------------------------------------------------------------

pub const WELD_LOCATION_PREFIX: &str = "location:src:";
/// The host's law of the weld (`envelope_production_weld.WELD_LAW`): the tolerances are the adapter's decisions, passed in, not constants of the port.
#[derive(Clone, Copy)]
pub struct Law {
    pub limit: f64,
    pub pivot: f64,
    pub residual: f64,
    pub sine: f64,
    /// `law[4]` (law `WALL_NODE_NEAR_WELD_V1`): two wall nodes at most this far apart are one vertex.
    pub node: f64,
    /// `law[5]` (law `WALL_EDGE_SPLIT_V1`): whether a shorter wall node splits the edge of the longer wall.
    pub split: bool,
    /// `law[6]` (law `WALL_NODE_MEAN_LEVEL_V1`): whether the two ends of the walls on one seam edge become one node at the mean depth.
    pub mean: bool,
}
const REASON_NOT_MEET: &str = "the offset planes do not meet in one point";
const REASON_EXCEEDS: &str = "the miter exceeds the limit";

pub struct WeldDomain {
    pub positions: Vec<Point>,
    pub normals: Vec<Point>,
    /// The id of the `location:src:` reference of each vertex (`None`: no reference, or one that does not weld).
    pub refs: Vec<Option<u32>>,
    pub walls: Vec<Vec<usize>>,
    /// The rings of the faces of the domain (`DomainVerticesV1.faces`): `WALL_NODE_MEAN_LEVEL_V1` checks them.
    pub faces: Vec<Vec<usize>>,
}

type Member = (usize, usize);

fn bits(point: &Point) -> [u64; 3] {
    [point[0].to_bits(), point[1].to_bits(), point[2].to_bits()]
}

/// `miter_offset`: `(offset, factor, reason)`; `offset` is `None` on a refusal, `factor` is `None` where Python's is.
pub fn miter(normals: &[Point], law: &Law) -> (Option<Point>, Option<f64>, &'static str) {
    let first = normals[0];
    if normals.iter().all(|item| item[0] == first[0] && item[1] == first[1] && item[2] == first[2]) {
        return (Some(first), Some(1.0), "");
    }
    let size = normals.len();
    let mut rows: Vec<Vec<f64>> = normals
        .iter()
        .map(|a| {
            let mut row: Vec<f64> = normals.iter().map(|b| dot(a, b)).collect();
            row.push(1.0);
            row
        })
        .collect();
    let mut pivots = Vec::new();
    let mut row = 0usize;
    for column in 0..size {
        if row == size {
            break;
        }
        let mut best = row;
        for index in row + 1..size {
            if rows[index][column].abs() > rows[best][column].abs() {
                best = index;
            }
        }
        if rows[best][column].abs() <= law.pivot {
            continue;
        }
        rows.swap(row, best);
        let scale = rows[row][column];
        for value in rows[row].iter_mut() {
            *value /= scale;
        }
        let pivot_row = rows[row].clone();
        for (other, candidate) in rows.iter_mut().enumerate().take(size) {
            if other != row && candidate[column] != 0.0 {
                let factor = candidate[column];
                for (a, b) in candidate.iter_mut().zip(pivot_row.iter()) {
                    *a -= factor * b;
                }
            }
        }
        pivots.push(column);
        row += 1;
    }
    for rest in rows.iter().skip(pivots.len()) {
        if rest[size].abs() > law.residual {
            return (None, None, REASON_NOT_MEET);
        }
    }
    let mut weights = vec![0.0f64; size];
    for (row, column) in pivots.iter().enumerate() {
        weights[*column] = rows[row][size];
    }
    let mut offset: Point = [0.0, 0.0, 0.0];
    for (axis, slot) in offset.iter_mut().enumerate() {
        let mut total = 0.0f64;
        for (weight, normal) in weights.iter().zip(normals.iter()) {
            total += weight * normal[axis];
        }
        *slot = total;
    }
    if normals.iter().any(|normal| (dot(normal, &offset) - 1.0).abs() > law.residual) {
        return (None, None, REASON_NOT_MEET);
    }
    let factor = dot(&offset, &offset).sqrt();
    if factor > law.limit {
        return (None, Some(factor), REASON_EXCEEDS);
    }
    (Some(offset), Some(factor), "")
}

fn normalised(vector: Point) -> Option<Point> {
    let length = dot(&vector, &vector).sqrt();
    if length == 0.0 {
        return None;
    }
    Some([vector[0] / length, vector[1] / length, vector[2] / length])
}

pub struct WeldAnswer {
    pub positions: Vec<Point>,
    pub index: Vec<Vec<usize>>,
    pub partners: Vec<(usize, usize)>,
    /// (domain of the long wall, anchor, vertex beyond, domain of the node, node, share along the edge).
    pub splits: Vec<(usize, usize, usize, usize, usize, f64)>,
    /// (domain, node, domain, node) of the pairs that became one node at the mean depth.
    pub means: Vec<(usize, usize, usize, usize)>,
    pub report: WeldReport,
}

/// A published full frame keeps only these numbers in addition to the model's own weld data.
#[derive(Clone, Debug)]
pub struct WeldReport {
    pub groups: usize,
    pub merged: usize,
    pub mismatches: usize,
    pub gaps: Vec<Vec<Point>>,
    pub fallbacks: usize,
    pub factor: f64,
    pub reasons: Vec<&'static str>,
    pub lifted: usize,
    pub welded: usize,
    pub alone: usize,
    pub wall_fallbacks: usize,
    pub wall_factor: f64,
    pub wall_reasons: Vec<&'static str>,
    /// `WallPlanV1.near`: pairs of wall nodes welded within the tolerance, not bitwise.
    pub near: usize,
    /// `WallPlanV1.mean_refused`.
    pub mean_refused: usize,
}

fn sorted_reasons(reasons: &std::collections::BTreeSet<&'static str>) -> Vec<&'static str> {
    reasons.iter().copied().collect()
}

fn wall_heading(other: &WeldDomain, chain: &[usize], at: usize, direction: &Point, sine: f64) -> Option<(usize, Point, f64, bool)> {
    let length = dot(direction, direction).sqrt();
    for step in [-1i64, 1] {
        let position = at as i64 + step;
        if position < 0 || position as usize >= chain.len() {
            continue;
        }
        let heading = sub(&other.positions[chain[at]], &other.positions[chain[position as usize]]);
        let reach = dot(&heading, &heading).sqrt();
        if reach == 0.0 || length == 0.0 {
            continue;
        }
        let turn = cross(direction, &heading);
        if dot(direction, &heading) > 0.0 && dot(&turn, &turn).sqrt() <= sine * length * reach {
            return Some((chain[position as usize], heading, reach, position == 0 || position as usize == chain.len() - 1));
        }
    }
    None
}

fn wall_partner(domains: &[WeldDomain], table: &HashMap<u32, Vec<(usize, usize, usize)>>, ordinal: usize, chain: &[usize], at: usize, sine: f64) -> Option<(usize, usize, Point, usize, f64, bool)> {
    let domain = &domains[ordinal];
    for step in [-1i64, 1] {
        let position = at as i64 + step;
        if position < 0 || position as usize >= chain.len() {
            continue;
        }
        let anchor = chain[position as usize];
        let Some(reference) = domain.refs[anchor] else { continue };
        let direction = sub(&domain.positions[anchor], &domain.positions[chain[at]]);
        for &(other_ordinal, number, place) in table.get(&reference).map(Vec::as_slice).unwrap_or(&[]) {
            let other = &domains[other_ordinal];
            let other_chain = &other.walls[number];
            if other_ordinal == ordinal || bits(&other.positions[other_chain[place]]) != bits(&domain.positions[anchor]) {
                continue;
            }
            let Some((beyond, heading, reach, at_end)) = wall_heading(other, other_chain, place, &direction, sine) else { continue };
            let ratio = dot(&direction, &heading) / (reach * reach);
            let share = if ratio < 1.0 { ratio } else { 1.0 };
            let a = other.normals[other_chain[place]];
            let b = other.normals[beyond];
            let mixed = [(1.0 - share) * a[0] + share * b[0], (1.0 - share) * a[1] + share * b[1], (1.0 - share) * a[2] + share * b[2]];
            if let Some(blended) = normalised(mixed) {
                return Some((other_ordinal, beyond, blended, other_chain[place], ratio, at_end));
            }
        }
    }
    None
}

fn newell(points: &[Point]) -> Point {
    let (mut x, mut y, mut z) = (0.0f64, 0.0f64, 0.0f64);
    for (at, a) in points.iter().enumerate() {
        let b = &points[(at + 1) % points.len()];
        x += (a[1] - b[1]) * (a[2] + b[2]);
        y += (a[2] - b[2]) * (a[0] + b[0]);
        z += (a[0] - b[0]) * (a[1] + b[1]);
    }
    [x, y, z]
}

fn orient(a: &[f64; 2], b: &[f64; 2], c: &[f64; 2]) -> f64 {
    (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
}

/// `mesh_weld._ring_keeps_shape`.
fn ring_keeps_shape(points: &[Point], at: usize, target: &Point) -> bool {
    let before = newell(points);
    let mut moved = points.to_vec();
    moved[at] = *target;
    if dot(&before, &newell(&moved)) <= 0.0 {
        return false;
    }
    let mut axis = 0usize;
    for index in [1usize, 2] {
        if before[index].abs() > before[axis].abs() {
            axis = index;
        }
    }
    let (first, second) = [(1usize, 2usize), (2, 0), (0, 1)][axis];
    let flat: Vec<[f64; 2]> = moved.iter().map(|point| [point[first], point[second]]).collect();
    let size = flat.len();
    for (start, end) in [((at + size - 1) % size, at), (at, (at + 1) % size)] {
        for other in 0..size {
            let following = (other + 1) % size;
            if other == start || other == end || following == start || following == end {
                continue;
            }
            let (a, b, c, d) = (&flat[start], &flat[end], &flat[other], &flat[following]);
            if orient(a, b, c) * orient(a, b, d) <= 0.0 && orient(c, d, a) * orient(c, d, b) <= 0.0 {
                return false;
            }
        }
    }
    true
}

/// `mesh_weld._mean_level_safe`.
fn mean_level_safe(domain: &WeldDomain, local: usize, target: &Point) -> bool {
    let mut touched = false;
    for ring in &domain.faces {
        if let Some(at) = ring.iter().position(|item| *item == local) {
            touched = true;
            let points: Vec<Point> = ring.iter().map(|item| domain.positions[*item]).collect();
            if !ring_keeps_shape(&points, at, target) {
                return false;
            }
        }
    }
    touched
}

/// `weld_core` over read domains (indices already checked against the arrays).
pub fn weld(domains: &[WeldDomain], offset: f64, law: &Law) -> WeldAnswer {
    use std::collections::{BTreeSet, HashSet};

    // _groups_by_reference: the references in the order they are first met (their ids are assigned in that order)
    let mut groups: Vec<Vec<Member>> = Vec::new();
    for (ordinal, domain) in domains.iter().enumerate() {
        for (local, reference) in domain.refs.iter().enumerate() {
            if let Some(id) = reference {
                let id = *id as usize;
                if id >= groups.len() {
                    groups.resize_with(id + 1, Vec::new);
                }
                groups[id].push((ordinal, local));
            }
        }
    }
    let mut classes: HashMap<Member, Member> = HashMap::new();
    let mut miters: HashMap<Member, Point> = HashMap::new();
    let (mut mismatches, mut fallbacks) = (0usize, 0usize);
    let mut gaps: Vec<Vec<Point>> = Vec::new();
    let mut worst_factor = 0.0f64;
    let mut reasons: BTreeSet<&'static str> = BTreeSet::new();
    for members in groups.iter().filter(|members| members.len() > 1) {
        let mut by_position: Vec<([u64; 3], Vec<Member>)> = Vec::new();
        for &(ordinal, local) in members {
            let key = bits(&domains[ordinal].positions[local]);
            match by_position.iter_mut().find(|(found, _)| *found == key) {
                Some((_, class)) => class.push((ordinal, local)),
                None => by_position.push((key, vec![(ordinal, local)])),
            }
        }
        if by_position.len() > 1 {
            mismatches += 1;
            gaps.push(by_position.iter().map(|(_, class)| domains[class[0].0].positions[class[0].1]).collect());
        }
        for (_, class) in &by_position {
            if class.len() < 2 {
                continue;
            }
            let normals: Vec<Point> = class.iter().map(|&(o, l)| domains[o].normals[l]).collect();
            match miter(&normals, law) {
                (Some(shift), _, _) => {
                    for member in class {
                        classes.insert(*member, class[0]);
                    }
                    miters.insert(class[0], shift);
                }
                (None, factor, reason) => {
                    fallbacks += 1;
                    reasons.insert(reason);
                    let factor = factor.unwrap_or(0.0);
                    if factor > worst_factor {
                        worst_factor = factor;
                    }
                }
            }
        }
    }
    let merged = classes.len() - miters.len();
    let plan_groups = miters.len();

    // plan_wall_nodes
    let mut table: HashMap<u32, Vec<(usize, usize, usize)>> = HashMap::new();
    for (ordinal, domain) in domains.iter().enumerate() {
        for (number, chain) in domain.walls.iter().enumerate() {
            for (at, &local) in chain.iter().enumerate() {
                if let Some(reference) = domain.refs[local] {
                    table.entry(reference).or_default().push((ordinal, number, at));
                }
            }
        }
    }
    let mut lifts: HashMap<Member, Point> = HashMap::new();
    let mut wall_classes: HashMap<Member, Member> = HashMap::new();
    let mut wall_miters: HashMap<Member, Point> = HashMap::new();
    let mut seen: HashSet<Member> = HashSet::new();
    let (mut lifted, mut alone, mut wall_fallbacks) = (0usize, 0usize, 0usize);
    let mut wall_worst = 0.0f64;
    let mut wall_reasons: BTreeSet<&'static str> = BTreeSet::new();
    let mut partners: BTreeSet<(usize, usize)> = BTreeSet::new();
    let mut near = 0usize;
    let mut splits: Vec<(usize, usize, usize, usize, usize, f64)> = Vec::new();
    let mut moved: HashMap<Member, Point> = HashMap::new();
    let mut means: Vec<(usize, usize, usize, usize)> = Vec::new();
    let mut mean_refused = 0usize;
    for (ordinal, domain) in domains.iter().enumerate() {
        for chain in &domain.walls {
            for (at, &local) in chain.iter().enumerate() {
                if domain.refs[local].is_some() || seen.contains(&(ordinal, local)) {
                    continue;
                }
                seen.insert((ordinal, local));
                let Some((other_ordinal, beyond, blended, other_anchor, along_edge, other_end)) = wall_partner(domains, &table, ordinal, chain, at, law.sine) else {
                    alone += 1;
                    continue;
                };
                let other = &domains[other_ordinal];
                let same = bits(&other.positions[beyond]) == bits(&domain.positions[local]);
                let apart = sub(&domain.positions[local], &other.positions[beyond]);
                let close = same || dot(&apart, &apart).sqrt() <= law.node;
                let mut twin = other.refs[beyond].is_none() && !seen.contains(&(other_ordinal, beyond)) && close;
                let mut target: Option<Point> = None;
                if !close && law.mean {
                    let (point, far) = (domain.positions[local], other.positions[beyond]);
                    let middle = [0.5 * (point[0] + far[0]), 0.5 * (point[1] + far[1]), 0.5 * (point[2] + far[2])];
                    if (at == 0 || at == chain.len() - 1)
                        && other_end
                        && other.refs[beyond].is_none()
                        && !seen.contains(&(other_ordinal, beyond))
                        && mean_level_safe(domain, local, &middle)
                        && mean_level_safe(other, beyond, &middle)
                    {
                        target = Some(middle);
                        twin = true;
                    } else {
                        mean_refused += 1;
                    }
                }
                let pair = [domain.normals[local], if twin { other.normals[beyond] } else { blended }];
                let (shift, factor, reason) = miter(&pair, law);
                let Some(shift) = shift else {
                    wall_fallbacks += 1;
                    wall_reasons.insert(reason);
                    let factor = factor.unwrap_or(0.0);
                    if factor > wall_worst {
                        wall_worst = factor;
                    }
                    continue;
                };
                if !twin {
                    lifts.insert((ordinal, local), shift);
                    partners.insert((ordinal, other_ordinal));
                    lifted += 1;
                    if law.split && along_edge < 1.0 && !close {
                        splits.push((other_ordinal, other_anchor, beyond, ordinal, local, along_edge));
                    }
                    continue;
                }
                if !same && target.is_none() {
                    near += 1;
                }
                let head = (ordinal, local);
                if let Some(middle) = target {
                    moved.insert(head, middle);
                    means.push((ordinal, local, other_ordinal, beyond));
                    partners.insert((ordinal, other_ordinal));
                    partners.insert((other_ordinal, ordinal));
                }
                seen.insert((other_ordinal, beyond));
                wall_classes.insert(head, head);
                wall_classes.insert((other_ordinal, beyond), head);
                wall_miters.insert(head, shift);
                lifted += 2;
            }
        }
    }
    let welded = wall_classes.len() - wall_miters.len();
    classes.extend(wall_classes);
    miters.extend(wall_miters);

    let mut positions: Vec<Point> = Vec::new();
    let mut placed: HashMap<Member, usize> = HashMap::new();
    let mut index: Vec<Vec<usize>> = Vec::with_capacity(domains.len());
    for (ordinal, domain) in domains.iter().enumerate() {
        let mut mapping = Vec::with_capacity(domain.positions.len());
        for (local, point) in domain.positions.iter().enumerate() {
            let head = classes.get(&(ordinal, local)).copied();
            if let Some(found) = head.and_then(|head| placed.get(&head).copied()) {
                mapping.push(found);
                continue;
            }
            let shift = match head {
                Some(head) => miters[&head],
                None => lifts.get(&(ordinal, local)).copied().unwrap_or(domain.normals[local]),
            };
            let point = head.and_then(|head| moved.get(&head)).unwrap_or(point);
            positions.push([point[0] + offset * shift[0], point[1] + offset * shift[1], point[2] + offset * shift[2]]);
            mapping.push(positions.len() - 1);
            if let Some(head) = head {
                placed.insert(head, positions.len() - 1);
            }
        }
        index.push(mapping);
    }
    let report = WeldReport {
        groups: plan_groups,
        merged,
        mismatches,
        gaps,
        fallbacks,
        factor: worst_factor,
        reasons: sorted_reasons(&reasons),
        lifted,
        welded,
        alone,
        wall_fallbacks,
        wall_factor: wall_worst,
        wall_reasons: sorted_reasons(&wall_reasons),
        near,
        mean_refused,
    };
    WeldAnswer { positions, index, partners: partners.into_iter().collect(), splits, means, report }
}
