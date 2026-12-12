//! Hotspot strip islands use edge connectivity, even when junctions share an apex.
use crate::frame_mesh::{EdgeBuffers, Layout};

const DOMAIN_SCALE: i64 = 1 << 20;

pub fn groups(layout: &Layout, owners: &[i32]) -> Result<Vec<i64>, String> {
    let vertex_count = layout.face_vertices.iter().copied().max().unwrap_or(-1) as i64 + 1;
    let edges = layout.edge_buffers(vertex_count.max(0) as usize, 1)?;
    with_edges(layout, owners, &edges)
}

/// The writer already has the undirected edge pairs and seam flags for this layout.
pub fn with_edges(layout: &Layout, owners: &[i32], edges: &EdgeBuffers) -> Result<Vec<i64>, String> {
    let starts = &layout.face_starts;
    if starts.len() != owners.len()
        || starts.len() != layout.face_domain.len()
        || starts.first().is_some_and(|&i| i != 0)
        || layout.face_vertices.len() != edges.corners.len()
    {
        return Err("INPUT:STRIP_LAYOUT".into());
    }
    let loops = i32::try_from(edges.corners.len()).map_err(|_| "FRAME_INDEX_OVERFLOW")?;
    let mut totals = Vec::with_capacity(owners.len());
    for (i, &start) in starts.iter().enumerate() {
        let end = starts.get(i + 1).copied().unwrap_or(loops);
        totals.push(end.checked_sub(start).ok_or("INPUT:STRIP_LAYOUT")?);
    }
    let group: Vec<_> = layout
        .face_domain
        .iter()
        .zip(owners)
        .map(|(&domain, &owner)| i64::from(domain) * DOMAIN_SCALE + i64::from(owner))
        .collect();
    from_edges(&group, &totals, &edges.corners, &edges.seams)
}

#[derive(Clone, Copy, Default)]
struct Uses {
    count: usize,
    first: usize,
    last: usize,
}

fn root(parent: &mut [usize], mut i: usize) -> usize {
    while i != parent[i] {
        parent[i] = parent[parent[i]];
        i = parent[i];
    }
    i
}

fn join(parent: &mut [usize], a: usize, b: usize) {
    let a = root(parent, a);
    let b = root(parent, b);
    parent[a.max(b)] = a.min(b);
}

/// Legacy meshes supply Blender edge indices directly. The raw group contains the
/// signed owner, so floor division must match the host even for a negative value.
pub fn from_edges(group: &[i64], totals: &[i32], loop_edge: &[i32], seams: &[u8]) -> Result<Vec<i64>, String> {
    if group.len() != totals.len() || seams.iter().any(|&flag| flag > 1) {
        return Err("INPUT:STRIP_COLUMNS".into());
    }
    let mut starts = Vec::with_capacity(totals.len() + 1);
    let mut faces = Vec::with_capacity(loop_edge.len());
    starts.push(0);
    for (face, &total) in totals.iter().enumerate() {
        if total < 3 || total as usize > loop_edge.len() - faces.len() {
            return Err("INPUT:STRIP_FACE_SIZE".into());
        }
        faces.resize(faces.len() + total as usize, face);
        starts.push(faces.len());
    }
    if faces.len() != loop_edge.len() {
        return Err("INPUT:STRIP_LOOP_COUNT".into());
    }

    let mut parent: Vec<_> = (0..group.len()).collect();
    let mut uses = vec![Uses::default(); seams.len()];
    let mut crossings = Vec::new();
    // Consecutive uses in loop order reproduce the stable edge sort on non-manifold edges.
    for (i, &edge) in loop_edge.iter().enumerate() {
        let edge = edge as usize;
        let used = uses.get_mut(edge).ok_or("INPUT:STRIP_EDGE_INDEX")?;
        if used.count == 0 {
            used.first = i;
        } else if seams[edge] == 0 {
            let (a, b) = (faces[used.last], faces[i]);
            if group[a] == group[b] {
                join(&mut parent, a, b);
            } else {
                crossings.push((used.last, i));
            }
        }
        used.last = i;
        used.count += 1;
    }

    let domain = |face: usize| group[face].div_euclid(DOMAIN_SCALE);
    let opposite = |i: usize| {
        let edge = loop_edge[i] as usize;
        let used = uses[edge];
        if seams[edge] == 0 || used.count != 2 {
            return -1;
        }
        domain(faces[if used.first == i { used.last } else { used.first }])
    };
    let rails = |i: usize| {
        let face = faces[i];
        let (lo, hi) = (starts[face], starts[face + 1]);
        let prev = if i == lo { hi - 1 } else { i - 1 };
        let next = if i + 1 == hi { lo } else { i + 1 };
        (opposite(prev), opposite(next))
    };
    for (left, right) in crossings {
        let (a, b) = (faces[left], faces[right]);
        let (x, y) = (domain(a), domain(b));
        let (prev_a, next_a) = rails(left);
        let (prev_b, next_b) = rails(right);
        // A continuous section has one panel on one side and two domains opposite it.
        let continuous = |p, q| p >= 0 && q >= 0 && p != x && q != y && ((x == y) != (p == q));
        if continuous(prev_a, next_b) || continuous(next_a, prev_b) {
            join(&mut parent, a, b);
        }
    }

    // The earliest face leads each island. Its original group orders the wings.
    let mut roots: Vec<_> = (0..group.len()).filter(|&i| parent[i] == i).collect();
    roots.sort_unstable_by_key(|&i| (group[i], i));
    let mut ids = vec![0; group.len()];
    let mut last = None;
    let mut ordinal = 0;
    for i in roots {
        let d = domain(i);
        if last != Some(d) {
            last = Some(d);
            ordinal = 0;
        }
        if ordinal >= DOMAIN_SCALE {
            return Err("HOTSPOT_ISLAND_LIMIT".into());
        }
        ids[i] = d * DOMAIN_SCALE + ordinal;
        ordinal += 1;
    }
    for i in 0..group.len() {
        ids[i] = ids[root(&mut parent, i)];
    }
    Ok(ids)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn components_keep_cuts_owner_order_and_anchor_domains() {
        let (a, b) = (7 * DOMAIN_SCALE, 8 * DOMAIN_SCALE);
        let raw = [a + 2, a + 2, a + 2, a + 2, a + 1, b + 2];
        let edges = [0, 1, 2, 4, 5, 6, 6, 7, 8, 2, 3, 4, 8, 9, 10, 10, 11, 12];
        let mut seams = [0; 13];
        seams[6] = 1;
        assert_eq!(
            from_edges(&raw, &[3; 6], &edges, &seams).unwrap(),
            [a + 1, a + 1, a + 2, a + 1, a, b]
        );
        seams[6] = 0;
        assert_eq!(
            from_edges(&raw, &[3; 6], &edges, &seams).unwrap(),
            [a + 1, a + 1, a + 1, a + 1, a, b]
        );
    }

    #[test]
    fn only_a_continuous_three_domain_section_crosses_owners() {
        let edges = [0, 2, 4, 2, 1, 5, 3, 0, 6, 1, 3, 7];
        let mut seams = [1, 1, 0, 0, 0, 0, 0, 0];
        let (a, b, c) = (4 * DOMAIN_SCALE, 7 * DOMAIN_SCALE, 8 * DOMAIN_SCALE);
        let raw = [a, a + 1, b + 2, c + 3];
        assert_eq!(from_edges(&raw, &[3; 4], &edges, &seams).unwrap(), [a, a, b, b]);
        assert_eq!(
            from_edges(&[a, a + 1, b + 2, b + 3], &[3; 4], &edges, &seams).unwrap(),
            [a, a + 1, b, b + 1]
        );
        assert_eq!(from_edges(&raw[..2], &[3; 2], &edges[..6], &seams).unwrap(), [a, a + 1]);
        seams[2] = 1;
        assert_eq!(from_edges(&raw, &[3; 4], &edges, &seams).unwrap(), [a, a + 1, b, b]);
    }

    #[test]
    fn layout_uses_canonical_edges_and_signed_owners() {
        let mut layout = Layout {
            face_starts: vec![0, 3, 6],
            face_vertices: vec![0, 2, 1, 1, 2, 3, 0, 4, 5],
            face_domain: vec![0, 0, 0],
            seams: vec![],
        };
        let owners = [-1, -1, -2];
        let base = -DOMAIN_SCALE;
        assert_eq!(groups(&layout, &owners).unwrap(), [base + 1, base + 1, base]);
        layout.seams.push([1, 2]);
        assert_eq!(groups(&layout, &owners).unwrap(), [base + 1, base + 2, base]);
        assert!(groups(&layout, &owners[..2]).is_err());
    }

    #[test]
    fn validates_even_without_crossings() {
        assert!(from_edges(&[], &[], &[], &[]).unwrap().is_empty());
        assert!(from_edges(&[0], &[3], &[0, 1, 2], &[0, 1]).is_err());
        assert!(from_edges(&[0], &[3], &[0, -1, 2], &[0; 3]).is_err());
        assert!(from_edges(&[0], &[-1], &[], &[]).is_err());
        assert!(from_edges(&[0], &[3], &[0; 4], &[0]).is_err());
        assert!(from_edges(&[0], &[3], &[0; 3], &[2]).is_err());
    }
}
