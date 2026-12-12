//! First split the cyclic boundary on neighbor changes. A closed outer
//! contour can also have geometric split sites. Only mesh-border edges are
//! atomized and then joined by structural frame role.

use crate::geometry::{angle, dot, squared, unit, Basis, Geometry, Point};
use crate::mesh::Mesh;
use crate::roles;
use crate::surface::vector::{cross, sub};
use crate::{BoundaryChain, BoundaryLoop, DihedralSegmentPair, FrameRole, LoopKind, Neighbor};

pub(crate) const TURN_THRESHOLD_DEG: f64 = 30.;

fn tangent_turn(incoming: Point, outgoing: Point, normal: Point) -> bool {
    if squared(normal) <= 1e-12 || squared(incoming) < 1e-12 || squared(outgoing) < 1e-12 {
        return true;
    }
    let (a, b) = (unit(incoming), unit(outgoing));
    let axis = cross(a, b);
    if squared(axis) < 1e-12 {
        dot(a, b) >= -0.5
    } else {
        dot(unit(axis), unit(normal)).abs() > 0.3
    }
}

fn spaced(candidates: &[(usize, f64)], lengths: &[f64], min: f64) -> Vec<usize> {
    let mut kept = Vec::new();
    for &(i, turn) in candidates {
        if let Some(&mut (j, previous)) = kept.last_mut() {
            if lengths[j..i].iter().sum::<f64>() < min {
                if turn > previous {
                    *kept.last_mut().unwrap() = (i, turn);
                }
                continue;
            }
        }
        kept.push((i, turn));
    }
    while kept.len() >= 2 {
        let &(end, last) = kept.last().unwrap();
        let (start, first) = kept[0];
        if lengths[end..].iter().chain(&lengths[..start]).sum::<f64>() >= min {
            break;
        }
        if first >= last {
            kept.pop();
        } else {
            kept.remove(0);
        }
    }
    kept.into_iter().map(|(i, _)| i).collect()
}

fn geometric_splits(mesh: &Mesh<'_>, geom: &Geometry, sides: &[usize], basis: Basis) -> Vec<usize> {
    let n = sides.len();
    if n < 4 {
        return Vec::new();
    }
    let mut candidates = Vec::new();
    let mut raw_non_hairpin = Vec::new();
    let mut lengths = Vec::with_capacity(n);
    for (i, &side) in sides.iter().enumerate() {
        let p = mesh.point(side);
        let a = sub(p, mesh.point(sides[(i + n - 1) % n]));
        let b = sub(mesh.point(sides[(i + 1) % n]), p);
        lengths.push(squared(b).sqrt());
        let turn = basis.turn(a, b);
        if turn < TURN_THRESHOLD_DEG {
            continue;
        }
        if turn < 150. {
            raw_non_hairpin.push((i, turn));
        } else if angle(a, b).to_degrees() < 120. {
            continue;
        }
        if tangent_turn(a, b, geom.vertex_normals[mesh.vertex(side)]) {
            candidates.push((i, turn));
        }
    }
    if candidates.len() < 4 {
        candidates = raw_non_hairpin;
    }
    if candidates.len() < 4 {
        return Vec::new();
    }
    let perimeter = lengths.iter().sum::<f64>();
    for fraction in [0.04, 0.015] {
        let splits = spaced(&candidates, &lengths, (perimeter * fraction).max(1e-4));
        if splits.len() < 4 {
            continue;
        }
        let supported = spans(&splits, n).any(|(start, count)| {
            let vertices: Vec<_> = (start..=start + count)
                .map(|i| mesh.vertex(sides[i % n]))
                .collect();
            roles::classify(mesh.points, &vertices, basis, false) != FrameRole::Free
        });
        return if supported { splits } else { Vec::new() };
    }
    Vec::new()
}

fn spans(splits: &[usize], n: usize) -> impl Iterator<Item = (usize, usize)> + '_ {
    splits.iter().enumerate().map(move |(i, &start)| {
        let end = splits.get(i + 1).copied().unwrap_or(splits[0] + n);
        (start, end - start)
    })
}

fn raw_chains(
    mesh: &Mesh<'_>,
    geom: &Geometry,
    sides: &[usize],
    kind: LoopKind,
    basis: Basis,
    rails: Option<crate::strip_surface::StripRails<'_>>,
) -> Vec<BoundaryChain> {
    let n = sides.len();
    let neighbors: Vec<_> = sides.iter().map(|&s| mesh.neighbor(s)).collect();
    let mut splits: Vec<_> = (0..n)
        .filter(|&i| neighbors[i] != neighbors[(i + n - 1) % n])
        .collect();
    if splits.is_empty() && kind == LoopKind::Outer {
        splits = geometric_splits(mesh, geom, sides, basis);
    }
    if let Some(rails) = rails {
        let original = splits.len();
        splits.extend((0..n).filter(|&i| {
            let prev = (i + n - 1) % n;
            matches!(neighbors[i], Neighbor::Patch(_))
                && neighbors[i] == neighbors[prev]
                && rails.panel_corner(mesh, sides[prev], sides[i])
        }));
        if splits.len() != original {
            splits.sort_unstable();
            splits.dedup();
        }
    }
    let single = splits.is_empty();
    if single {
        splits.push(0);
    }
    let mut chains = Vec::new();
    for (start, count) in spans(&splits, n) {
        let neighbor = neighbors[start];
        let border = neighbor == Neighbor::MeshBorder;
        let closed = single && !border;
        let width = if border { 1 } else { count };
        for a in (start..start + count).step_by(width) {
            let b = a + width;
            let rows = a..b + usize::from(!closed);
            let vert_indices: Vec<_> = rows.clone().map(|i| mesh.vertex(sides[i % n])).collect();
            let frame_role = roles::classify(mesh.points, &vert_indices, basis, !border);
            // Atomized open border spans may cross index zero. Keep the
            // original offsets, reducing modulo n only at corner lookup.
            let offset = |index| if border && !single { index } else { index % n };
            chains.push(BoundaryChain {
                neighbor,
                is_closed: closed,
                vert_indices,
                frame_role,
                side_face_indices: rows.map(|i| mesh.loop_faces[sides[i % n]]).collect(),
                edge_indices: (a..b).map(|i| mesh.loop_edges[sides[i % n]]).collect(),
                start_loop_index: offset(a),
                end_loop_index: offset(b),
                start_corner_index: None,
                end_corner_index: None,
                side_face_normals: Vec::new(),
                dihedral_segment_pairs: Vec::new(),
                dihedral_convexity: 0.,
            });
        }
    }
    chains
}

fn can_join(a: &BoundaryChain, b: &BoundaryChain) -> bool {
    a.neighbor == Neighbor::MeshBorder
        && b.neighbor == Neighbor::MeshBorder
        && a.frame_role == b.frame_role
        && !a.is_closed
        && !b.is_closed
}

fn join(a: &mut BoundaryChain, b: BoundaryChain) {
    a.vert_indices.extend_from_slice(&b.vert_indices[1..]);
    a.edge_indices.extend(b.edge_indices);
    a.side_face_indices
        .extend_from_slice(&b.side_face_indices[1..]);
    a.end_loop_index = b.end_loop_index;
}

fn merge(chains: Vec<BoundaryChain>) -> Vec<BoundaryChain> {
    let mut merged = Vec::new();
    for chain in chains {
        if let Some(prev) = merged.last_mut() {
            if can_join(prev, &chain) {
                join(prev, chain);
                continue;
            }
        }
        merged.push(chain);
    }
    if merged.len() > 1 && can_join(merged.last().unwrap(), &merged[0]) {
        let last = merged.pop().unwrap();
        let first = std::mem::replace(&mut merged[0], last);
        join(&mut merged[0], first);
    }
    merged
}

fn segments(chain: &mut BoundaryChain, mesh: &Mesh<'_>, geom: &Geometry) {
    for (i, &edge_index) in chain.edge_indices.iter().enumerate() {
        let owner_face_index = chain.side_face_indices[i];
        let owner_normal = geom.face_normals[owner_face_index];
        chain.side_face_normals.push(owner_normal);
        if chain.neighbor == Neighbor::MeshBorder {
            continue;
        }
        let Some(neighbor_face_index) = mesh.opposite_face(edge_index, owner_face_index) else {
            continue;
        };
        let neighbor_normal = geom.face_normals[neighbor_face_index];
        let vertices = &chain.vert_indices;
        let [a, b] = [i, (i + 1) % vertices.len()].map(|j| mesh.points[vertices[j]]);
        let axis = unit(cross(unit(sub(b, a)), unit(owner_normal)));
        let convexity = dot(axis, unit(neighbor_normal)).clamp(-1., 1.);
        chain.dihedral_segment_pairs.push(DihedralSegmentPair {
            segment_index: i,
            edge_index,
            owner_face_index,
            neighbor_face_index,
            owner_normal,
            neighbor_normal,
            convexity,
        });
        chain.dihedral_convexity += convexity;
    }
    if !chain.dihedral_segment_pairs.is_empty() {
        chain.dihedral_convexity /= chain.dihedral_segment_pairs.len() as f64;
    }
}

pub(crate) fn build(
    mesh: &Mesh<'_>,
    geom: &Geometry,
    sides: &[usize],
    boundary: &mut BoundaryLoop,
    basis: Basis,
    rails: Option<crate::strip_surface::StripRails<'_>>,
) {
    let mut chains = raw_chains(mesh, geom, sides, boundary.kind, basis, rails);
    roles::resolve_contacts(&mut chains, mesh.points, basis);
    chains = merge(chains);
    roles::demote_isolated(&mut chains);
    chains = merge(chains);
    for chain in &mut chains {
        segments(chain, mesh, geom);
    }
    boundary.chains = chains;
}
