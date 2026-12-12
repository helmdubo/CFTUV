//! BEVEL_COPY_RAIL_SPLIT_V3. The fixed copy shares the weld with the outward frame.
//! Insert orphaned rail vertices in silhouette edges before publishing the layout.
use crate::frame_mesh::{dot, sub, weld::miter, Assembled, Law, ParsedView, Point};
use std::collections::{BTreeMap, BTreeSet, HashMap, HashSet};

type Entries = BTreeMap<(usize, usize), Vec<(usize, f64)>>;

fn edge<T: Ord>(a: T, b: T) -> (T, T) {
    if a < b {
        (a, b)
    } else {
        (b, a)
    }
}

fn path(links: &[Vec<usize>], lonely: &HashSet<usize>, start: usize, end: usize) -> Option<Vec<usize>> {
    let mut best: Option<Vec<usize>> = None;
    for &first in &links[start] {
        if !lonely.contains(&first) {
            continue;
        }
        let mut chain = vec![first];
        let (mut previous, mut current) = (start, first);
        while let [a, b] = links[current].as_slice() {
            let next = if *a == previous { *b } else { *a };
            if next == end {
                if best.as_ref().is_none_or(|found| chain.len() < found.len()) {
                    best = Some(chain);
                }
                break;
            }
            if !lonely.contains(&next) || chain.contains(&next) {
                break;
            }
            chain.push(next);
            (previous, current) = (current, next);
        }
    }
    best
}

fn plan(mesh: &Assembled, copy: &ParsedView<'_>, index: &[usize], boundary: &[usize]) -> (Entries, usize) {
    let outward = mesh.faces.len() - copy.faces.len();
    let paired: HashSet<_> = mesh.faces[..outward].iter().flatten().copied().collect();
    let mut lonely: HashSet<_> = boundary.iter().copied().filter(|&i| !paired.contains(&(index[i] as i64))).collect();
    let mut entries = BTreeMap::new();
    let mut refused = 0;
    if lonely.is_empty() {
        return (entries, refused);
    }
    let inverse: HashMap<_, _> = index.iter().enumerate().map(|(i, &v)| (v as i64, i)).collect();
    let mut counts = BTreeMap::new();
    for ring in &copy.faces {
        for (&a, &b) in ring.iter().zip(ring.iter().cycle().skip(1)) {
            *counts.entry(edge(a, b)).or_insert(0) += 1;
        }
    }
    // Neighbours are visited in ascending local index order, including ties in path length.
    let mut links = vec![Vec::new(); index.len()];
    for (&(a, b), &n) in &counts {
        if n == 1 {
            links[a].push(b);
            links[b].push(a);
        }
    }
    for (face, ring) in mesh.faces[..outward].iter().enumerate() {
        for (corner, (&a, &b)) in ring.iter().zip(ring.iter().cycle().skip(1)).enumerate() {
            let (Some(&start), Some(&end)) = (inverse.get(&a), inverse.get(&b)) else { continue };
            if counts.contains_key(&edge(start, end)) {
                continue;
            }
            let Some(chain) = path(&links, &lonely, start, end) else { continue };
            let origin = &copy.positions[start];
            let span = sub(origin, &copy.positions[end]);
            let length = dot(&span, &span);
            let shares: Vec<_> = chain.iter().map(|&i| (i, dot(&sub(origin, &copy.positions[i]), &span) / length)).collect();
            if !shares.iter().all(|&(_, t)| t > 0. && t < 1.) || shares.windows(2).any(|pair| pair[1].1 <= pair[0].1) {
                refused += 1;
                continue;
            }
            for i in chain {
                lonely.remove(&i);
            }
            entries.insert((face, corner), shares);
        }
    }
    (entries, refused)
}

fn normal(ring: &[i64], positions: &[Point]) -> Option<Point> {
    let mut n = [0.; 3];
    for (&a, &b) in ring.iter().zip(ring.iter().cycle().skip(1)) {
        let (a, b) = (positions[a as usize], positions[b as usize]);
        n[0] += (a[1] - b[1]) * (a[2] + b[2]);
        n[1] += (a[2] - b[2]) * (a[0] + b[0]);
        n[2] += (a[0] - b[0]) * (a[1] + b[1]);
    }
    let length = dot(&n, &n).sqrt();
    (length > 0.).then(|| n.map(|v| v / length))
}

/// The old wall splits are indexed in the unmodified view. New corners must use the same indices for interpolation.
fn original(inserted: &[usize], at: usize) -> Option<usize> {
    inserted.binary_search(&at).err().map(|before| at - before)
}

pub(super) fn split(
    mesh: &mut Assembled,
    patches: &[i64],
    copy: &ParsedView<'_>,
    boundary: &[usize],
    offset: f64,
    law: &Law,
) -> Result<[usize; 3], String> {
    let index = mesh.weld.index.last().ok_or("INPUT:BEVEL_COPY_MISSING")?;
    if boundary.iter().any(|&i| i >= index.len()) {
        return Err("INPUT:BEVEL_COPY_BOUNDARY".into());
    }
    let (entries, mut refused) = plan(mesh, copy, index, boundary);
    if entries.is_empty() {
        return Ok([0, refused, 0]);
    }
    let old =
        mesh.wall_splits.iter().map(|splits| splits.iter().enumerate().map(|(n, split)| split.0 + n).collect::<Vec<_>>()).collect::<Vec<_>>();
    let mut seams: BTreeSet<_> = mesh.seams.iter().copied().collect();
    let uvs = std::mem::take(&mut mesh.uvs);
    mesh.uvs.reserve(uvs.len() + entries.values().map(Vec::len).sum::<usize>());
    let mut added = 0;
    let mut fallbacks = 0;
    let mut cursor = 0;
    let mut starts = vec![0];
    for count in &mesh.loop_counts {
        starts.push(starts.last().unwrap() + count);
    }
    for (face, target) in mesh.faces.iter_mut().enumerate() {
        let domain = patches.binary_search(&mesh.face_domain[face]).map_err(|_| "INPUT:BEVEL_COPY_UNKNOWN_DOMAIN")?;
        let ring = std::mem::take(target);
        let size = ring.len();
        target.reserve(size);
        for (corner, &vertex) in ring.iter().enumerate() {
            let here = cursor + corner;
            target.push(vertex);
            mesh.uvs.push(uvs[here]);
            let Some(inserted) = entries.get(&(face, corner)) else { continue };
            let next = (corner + 1) % size;
            let there = cursor + next;
            let local = |i| original(&old[domain], i - starts[domain]);
            let (Some(first), Some(second)) = (local(here), local(there)) else {
                refused += 1;
                continue;
            };
            let seam = seams.remove(&edge(vertex, ring[next]));
            let normal = normal(&ring, &mesh.weld.positions);
            for &(i, share) in inserted {
                let out = index[i];
                if let Some(shift) = normal.and_then(|n| miter(&[copy.normals[i], n], law).0) {
                    mesh.weld.positions[out] = std::array::from_fn(|axis| copy.positions[i][axis] + offset * shift[axis]);
                } else {
                    fallbacks += 1;
                }
                if seam {
                    seams.insert(edge(*target.last().unwrap(), out as i64));
                }
                target.push(out as i64);
                mesh.uvs.push(std::array::from_fn(|axis| uvs[here][axis] + (uvs[there][axis] - uvs[here][axis]) * share));
                mesh.wall_splits[domain].push((first + 1, first, second, share));
                mesh.loop_counts[domain] += 1;
                added += 1;
            }
            if seam {
                seams.insert(edge(*target.last().unwrap(), ring[next]));
            }
        }
        cursor += size;
    }
    mesh.seams = seams.into_iter().collect();
    for splits in &mut mesh.wall_splits {
        splits.sort_by_key(|row| row.0);
    }
    Ok([added, refused, fallbacks])
}
