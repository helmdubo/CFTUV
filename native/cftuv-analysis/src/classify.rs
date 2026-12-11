//! Identify the outer ring on a patch that admits a consistently oriented
//! projection. Never guess from the first ring, its length or its vertex IDs.

use crate::geometry::{dot, Basis, Geometry};
use crate::mesh::Mesh;
use crate::{InvalidSource, LoopClassification, LoopKind, PatchNode};

pub(crate) fn classify(
    mesh: &Mesh<'_>,
    geom: &Geometry,
    node: &mut PatchNode,
    basis: Basis,
) -> Result<(), InvalidSource> {
    if node.boundary_loops.len() <= 1 {
        return Ok(());
    }
    let unproven = InvalidSource::UnprovenLoopClassification(node.patch_id);
    let normal = crate::surface::vector::cross(basis.u, basis.v);
    if node
        .face_indices
        .iter()
        .any(|&f| dot(geom.face_normals[f], normal) <= 0.)
    {
        return Err(unproven);
    }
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
        if !matches!(
            (depth, area.total_cmp(&0.)),
            (0, std::cmp::Ordering::Greater) | (1, std::cmp::Ordering::Less)
        ) || area == 0.
        {
            return Err(unproven);
        }
        let boundary = &mut node.boundary_loops[i];
        boundary.depth = depth;
        boundary.kind = if depth == 0 {
            outer_count += 1;
            LoopKind::Outer
        } else {
            LoopKind::Hole
        };
        boundary.classification = LoopClassification::ProjectedNesting;
    }
    if outer_count != 1 {
        return Err(unproven);
    }
    Ok(())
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
