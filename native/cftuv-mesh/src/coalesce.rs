//! `coalesce.merge_same_chain_faces` of the faces of one region (COVERED_REGIONS_NATIVE_V1): which faces of one chain on one carrier line become
//! one contour, by the oracle's rules and in its order.
//!
//! * the groups (`_merge_key`) in the order their first face is met; a face without a key (no segment, no chain) is in none;
//! * inside a group of two faces or more, the components of ADJACENCY (`_adjacent_components`): two faces touch when one holds a half-edge the
//!   other holds the other way round; a component is its faces in ascending order, the components in the order of their first face;
//! * the union of a component of two faces or more (`_union_contour`): the half-edges of every face in order (a zero-length one skipped), a
//!   repeated one refuses; the opposite pairs cancel in the order the half-edges were met; the rest must be one cycle through every one of them,
//!   walked from the start of the first one left; the point of a contour vertex is the LAST point of its face with that identity;
//! * the simplicity of that contour (`contour_crossings`: every pair of non-adjacent segments asked, on the exact signs, before the answer is
//!   read), the only place that pays cost.
//!
//! The identity of a point is its value (`coalesce.point_key`): the caller numbers the points of the call by [`cftuv_clip::point::point_key`], and a
//! face is its numbers and its points (the values the exact questions are asked on).

use std::collections::HashMap;

use cftuv_clip::faces::Pt;
use cftuv_clip::point::Point;
use cftuv_core::exact::ExactCtx;
use cftuv_core::num::{self, IBig};
use cftuv_core::rat::Rat;

use crate::error::MeshResult;
use crate::predicates::has_crossings;

/// `integer_line_class(owner)`: the class `(a, b, c)` of the carrier line of an integer edge `(x0, y0, x1, y1)`, the normal `(y0 - y1, x1 - x0)`
/// and the constant `a x0 + b y0` divided by the modulus of the first non-zero normal component; `None`: the owner is not a segment.
pub fn integer_line_class(owner: &[IBig]) -> Option<(Rat, Rat, Rat)> {
    let [x0, y0, x1, y1] = owner else {
        return None;
    };
    let a = y0 - y1;
    let b = x1 - x0;
    if a == IBig::ZERO && b == IBig::ZERO {
        return None;
    }
    let scale = IBig::from(num::magnitude(if a != IBig::ZERO { &a } else { &b }));
    let c = &a * x0 + &b * y0;
    let class = |value: IBig| Rat::new(value, scale.clone()).ok();
    Some((class(a)?, class(b)?, class(c)?))
}

/// One face of a region as the merge reads it: its group (`None`: no merge key), its owner (the order of the primary and of the merged owners)
/// and its contour, by point number and by value.
pub struct CoalesceFace<'a> {
    pub group: Option<u32>,
    pub owner: &'a [IBig],
    pub keys: &'a [u32],
    pub points: &'a [Point],
}

/// One merged contour: the faces of its component in order, the primary (the first least owner), the merged owners in their sorted order (the
/// faces whose owner differs from the primary's), the contour as `(face, position)` of the point object each vertex is, and the cancelled pairs.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Merged {
    pub members: Vec<usize>,
    pub primary: usize,
    pub merged_owners: Vec<usize>,
    pub contour: Vec<(usize, usize)>,
    pub shared: usize,
}

/// The answer of [`merge_same_chain_faces`]: the merged contours, by the position they take (the first face of their component), the faces that
/// disappear into them, and the three counters of `MergeStatsV1`.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct MergePlan {
    pub merged: Vec<(usize, Merged)>,
    pub dropped: Vec<bool>,
    pub separators: usize,
    pub groups: usize,
    pub unresolved: usize,
}

/// `_half_edges(face)`: the directed half-edges of a contour by point number, a zero-length one skipped.
fn half_edges(keys: &[u32]) -> Vec<(u32, u32)> {
    let size = keys.len();
    (0..size).map(|index| (keys[index], keys[(index + 1) % size])).filter(|(start, end)| start != end).collect()
}

/// `_adjacent_components(block)`: the components of adjacency of the faces `block` (indices into `faces`), each in ascending order of its
/// position in `block`, in the order of their first member.
fn adjacent_components(faces: &[CoalesceFace<'_>], block: &[usize]) -> Vec<Vec<usize>> {
    let edges: Vec<std::collections::HashSet<(u32, u32)>> = block.iter().map(|index| half_edges(faces[*index].keys).into_iter().collect()).collect();
    let mut parent: Vec<usize> = (0..block.len()).collect();
    fn root(parent: &mut [usize], mut index: usize) -> usize {
        while parent[index] != index {
            parent[index] = parent[parent[index]];
            index = parent[index];
        }
        index
    }
    for left in 0..block.len() {
        for right in left + 1..block.len() {
            if edges[left].iter().any(|(start, end)| edges[right].contains(&(*end, *start))) {
                let (from, to) = (root(&mut parent, left), root(&mut parent, right));
                parent[from] = to;
            }
        }
    }
    let mut order: Vec<usize> = Vec::new();
    let mut components: HashMap<usize, Vec<usize>> = HashMap::new();
    for index in 0..block.len() {
        let top = root(&mut parent, index);
        components
            .entry(top)
            .or_insert_with(|| {
                order.push(top);
                Vec::new()
            })
            .push(index);
    }
    order.into_iter().map(|top| components.remove(&top).unwrap_or_default()).collect()
}

/// One entry of the dict `directed` of `_union_contour`: the half-edge `(start, end)` of point keys, its `(face, position)` and whether it is still there.
type DirectedEntry = ((u32, u32), (usize, usize), bool);

/// `_union_contour(block)`: the contour of the union of the faces `block` (indices into `faces`, in order) as `(face, position)` of its point objects,
/// and the number of cancelled pairs; `None` when the walk is not proven (a repeated half-edge, no cancelled pair, fewer than three half-edges left,
/// a fork, a dead end, or a cycle that misses some of them).
fn union_contour(faces: &[CoalesceFace<'_>], block: &[usize]) -> Option<(Vec<(usize, usize)>, usize)> {
    // the dict `directed` of the oracle: insertion order, deletions in place
    let mut entries: Vec<DirectedEntry> = Vec::new();
    let mut at: HashMap<(u32, u32), usize> = HashMap::new();
    for face in block {
        let keys = faces[*face].keys;
        let mut by_start: HashMap<u32, usize> = HashMap::with_capacity(keys.len());
        for (position, key) in keys.iter().enumerate() {
            by_start.insert(*key, position);
        }
        for edge in half_edges(keys) {
            if at.contains_key(&edge) {
                return None;
            }
            at.insert(edge, entries.len());
            entries.push((edge, (*face, by_start[&edge.0]), true));
        }
    }
    let mut shared = 0;
    for index in 0..entries.len() {
        let (edge, _, alive) = entries[index];
        if !alive {
            continue;
        }
        let opposite = (edge.1, edge.0);
        if let Some(other) = at.get(&opposite).copied() {
            if entries[other].2 {
                entries[index].2 = false;
                entries[other].2 = false;
                shared += 1;
            }
        }
    }
    let left: Vec<usize> = (0..entries.len()).filter(|index| entries[*index].2).collect();
    if shared == 0 || left.len() < 3 {
        return None;
    }
    let mut successor: HashMap<u32, u32> = HashMap::with_capacity(left.len());
    for index in &left {
        let (start, end) = entries[*index].0;
        if successor.insert(start, end).is_some() {
            return None;
        }
    }
    let first = entries[left[0]].0 .0;
    let mut walk: Vec<(usize, usize)> = Vec::with_capacity(left.len());
    let mut current = first;
    loop {
        let following = *successor.get(&current)?;
        walk.push(entries[at[&(current, following)]].1);
        current = following;
        if current == first {
            break;
        }
        if walk.len() > left.len() {
            return None;
        }
    }
    if walk.len() != left.len() {
        return None;
    }
    Some((walk, shared))
}

/// `merge_same_chain_faces(faces, budget)` of one region: which faces merge, in the oracle's order, the simplicity of every union asked on `ctx`.
pub fn merge_same_chain_faces(ctx: &mut ExactCtx<'_>, faces: &[CoalesceFace<'_>]) -> MeshResult<MergePlan> {
    let mut order: Vec<u32> = Vec::new();
    let mut groups: HashMap<u32, Vec<usize>> = HashMap::new();
    for (index, face) in faces.iter().enumerate() {
        if let Some(group) = face.group {
            groups
                .entry(group)
                .or_insert_with(|| {
                    order.push(group);
                    Vec::new()
                })
                .push(index);
        }
    }
    let mut plan = MergePlan { dropped: vec![false; faces.len()], ..MergePlan::default() };
    for group in order {
        let members = &groups[&group];
        if members.len() < 2 {
            continue;
        }
        for component in adjacent_components(faces, members) {
            if component.len() < 2 {
                continue;
            }
            let block: Vec<usize> = component.iter().map(|index| members[*index]).collect();
            let resolved = match union_contour(faces, &block) {
                None => None,
                Some((contour, shared)) => {
                    let points: Vec<Pt<'_>> = contour
                        .iter()
                        .map(|(face, position)| {
                            let point = &faces[*face].points[*position];
                            (&point.0, &point.1)
                        })
                        .collect();
                    if has_crossings(ctx, &points)? {
                        None
                    } else {
                        Some((contour, shared))
                    }
                }
            };
            let Some((contour, shared)) = resolved else {
                plan.unresolved += 1;
                continue;
            };
            plan.separators += shared;
            plan.groups += 1;
            let mut primary = block[0];
            for face in &block[1..] {
                if faces[*face].owner < faces[primary].owner {
                    primary = *face;
                }
            }
            let mut merged_owners: Vec<usize> = block.iter().copied().filter(|face| faces[*face].owner != faces[primary].owner).collect();
            merged_owners.sort_by(|left, right| faces[*left].owner.cmp(faces[*right].owner));
            let at = *block.iter().min().unwrap_or(&block[0]);
            for face in &block {
                if *face != at {
                    plan.dropped[*face] = true;
                }
            }
            plan.merged.push((at, Merged { members: block, primary, merged_owners, contour, shared }));
        }
    }
    Ok(plan)
}
