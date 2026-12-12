//! Multi-loop patches need a common projection, which can differ from the
//! frame basis of a single seed face. A bidirectional internal seam is a
//! zero-area ring in this projection and retains both of its sides.

use crate::geometry::{dot, squared, unit, Basis, Geometry};
use crate::mesh::Mesh;
use crate::surface::vector::cross;
use crate::{BoundaryLoop, InvalidSource, LoopClassification, LoopKind, PatchNode};
use std::collections::BTreeSet;

fn projection(geom: &Geometry, node: &PatchNode, basis: Basis) -> Option<Basis> {
    let valid = |normal| {
        node.face_indices
            .iter()
            .all(|&f| dot(geom.face_normals[f], normal) > 0.)
    };
    if valid(cross(basis.u, basis.v)) {
        return Some(basis);
    }
    if !valid(node.normal) {
        return None;
    }
    let x = cross([1., 0., 0.], node.normal);
    let y = cross([0., 1., 0.], node.normal);
    let u = unit(if squared(x) > squared(y) { x } else { y });
    Some(Basis {
        u,
        v: unit(cross(node.normal, u)),
    })
}

fn paired(edges: &[usize]) -> bool {
    let mut unpaired = BTreeSet::new();
    for &edge in edges {
        if !unpaired.insert(edge) {
            unpaired.remove(&edge);
        }
    }
    unpaired.is_empty()
}

/// Borrowed source rows for Blender's temporary CONFORMAL unwrap. At this
/// point only the ordered vertex, edge and side face IDs of a loop are set.
#[derive(Debug)]
pub struct Unclassified<'a> {
    pub patch_id: usize,
    pub face_indices: &'a [usize],
    pub loops: &'a [BoundaryLoop],
    pub basis_u: [f32; 3],
    pub basis_v: [f32; 3],
}

pub(crate) fn resolve(
    mesh: &Mesh<'_>,
    geom: &Geometry,
    nodes: &mut [PatchNode],
    rails: Option<&[i64]>,
    classifier: impl FnOnce(&[Unclassified<'_>]) -> Result<Vec<Vec<usize>>, InvalidSource>,
) -> Result<(), InvalidSource> {
    let mut pending = Vec::new();
    for node in nodes.iter_mut() {
        if node.boundary_loops.len() <= 1 {
            continue;
        }
        if let Some(kinds) = projected(mesh, geom, node) {
            for (ring, (kind, origin)) in node.boundary_loops.iter_mut().zip(kinds) {
                ring.kind = kind;
                ring.depth = usize::from(kind == LoopKind::Hole);
                ring.classification = origin;
            }
        } else if rails.is_some_and(|ids| {
            node.boundary_loops
                .iter()
                .flat_map(|l| &l.edge_indices)
                .all(|&edge| ids.binary_search(&(edge as i64)).is_err())
        }) {
            // Strip Borders splits chains at each change of source status.
            // Keep every opposite seam and its incidences for normalization,
            // but never request a conformal map for an unused support.
            for ring in &mut node.boundary_loops {
                ring.kind = LoopKind::Inactive;
                ring.classification = LoopClassification::Inactive;
            }
        } else {
            pending.push(node.patch_id);
        }
    }
    if pending.is_empty() {
        return Ok(());
    }
    let requested: Vec<_> = pending
        .iter()
        .map(|&patch_id| {
            let node = &nodes[patch_id];
            Unclassified {
                patch_id,
                face_indices: &node.face_indices,
                loops: &node.boundary_loops,
                basis_u: node.basis_u,
                basis_v: node.basis_v,
            }
        })
        .collect();
    let rows = classifier(&requested)?;
    if rows.len() != pending.len() {
        return Err(InvalidSource::InvalidLoopClassification(pending[0]));
    }
    for (id, depths) in pending.into_iter().zip(rows) {
        let loops = &mut nodes[id].boundary_loops;
        // An orientable, connected patch has one exterior and interior
        // rings only. Deeper nesting would require another exterior.
        if depths.len() != loops.len()
            || depths.iter().any(|&d| d > 1)
            || depths.iter().filter(|&&d| d == 0).count() != 1
        {
            return Err(InvalidSource::InvalidLoopClassification(id));
        }
        for (boundary, depth) in loops.iter_mut().zip(depths) {
            boundary.depth = depth;
            boundary.kind = if depth == 0 {
                LoopKind::Outer
            } else {
                LoopKind::Hole
            };
            boundary.classification = LoopClassification::BlenderConformal;
        }
    }
    Ok(())
}

fn projected(
    mesh: &Mesh<'_>,
    geom: &Geometry,
    node: &PatchNode,
) -> Option<Vec<(LoopKind, LoopClassification)>> {
    let basis = projection(
        geom,
        node,
        Basis {
            u: node.basis_u,
            v: node.basis_v,
        },
    )?;
    let mut kinds = Vec::with_capacity(node.boundary_loops.len());
    let rings: Vec<Vec<_>> = node
        .boundary_loops
        .iter()
        .map(|l| {
            l.vert_indices
                .iter()
                .map(|&id| basis.project(mesh.points[id]))
                .collect()
        })
        .collect();
    let mut outer_count = 0;
    for (i, ring) in rings.iter().enumerate() {
        let [x, y] = ring[0];
        let area = ring
            .windows(2)
            .map(|w| {
                let [[ax, ay], [bx, by]] = [w[0], w[1]];
                (ax - x) * (by - y) - (bx - x) * (ay - y)
            })
            .sum::<f64>();
        let depth = rings
            .iter()
            .enumerate()
            .filter(|(j, other)| *j != i && contains(other, ring[0]))
            .count();
        kinds.push(match depth {
            0 if area > 0. => {
                outer_count += 1;
                (LoopKind::Outer, LoopClassification::ProjectedNesting)
            }
            1 if paired(&node.boundary_loops[i].edge_indices) => {
                (LoopKind::Hole, LoopClassification::InteriorSelfSeam)
            }
            1 if area < 0. => (LoopKind::Hole, LoopClassification::ProjectedNesting),
            _ => return None,
        });
    }
    (outer_count == 1).then_some(kinds)
}

fn contains(ring: &[[f64; 2]], [x, y]: [f64; 2]) -> bool {
    let mut inside = false;
    let mut a = *ring.last().unwrap();
    for &b in ring {
        if (a[1] > y) != (b[1] > y) && x < (b[0] - a[0]) * (y - a[1]) / (b[1] - a[1]) + a[0] {
            inside = !inside;
        }
        a = b;
    }
    inside
}
