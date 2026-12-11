//! Junctions carry the ordered owner fan, unlike geometric turns within a
//! single chain. The underlying source vertex alone cannot identify a sector.

use crate::chains::TURN_THRESHOLD_DEG;
use crate::geometry::{add, angle, mul, squared, unit, Basis, Geometry, Point};
use crate::mesh::Mesh;
use crate::surface::vector::sub;
use crate::{BoundaryCorner, BoundaryLoop, CornerKind};

fn wedge(mesh: &Mesh<'_>, geom: &Geometry, incoming: usize) -> (Vec<usize>, Point, bool) {
    let mut faces = Vec::new();
    let mut sum = [0.; 3];
    for row in mesh.fan(incoming) {
        let face = mesh.loop_faces[row];
        faces.push(face);
        let p = mesh.point(row);
        let a = sub(mesh.point(mesh.prev(row)), p);
        let b = sub(mesh.point(mesh.next(row)), p);
        if squared(a) < 1e-12 || squared(b) < 1e-12 {
            continue;
        }
        let opening = angle(a, b);
        let area = geom.face_areas[face];
        if opening > 1e-12 && area > 1e-12 && opening * area > 1e-12 {
            sum = add(sum, mul(geom.face_normals[face], opening * area));
        }
    }
    if squared(sum) <= 1e-12 {
        for &fid in &faces {
            sum = add(sum, geom.face_normals[fid]);
        }
    }
    if squared(sum) <= 1e-12 {
        let (start, end) = (faces[0], *faces.last().unwrap());
        faces = vec![start];
        sum = geom.face_normals[start];
        if start != end {
            faces.push(end);
            sum = add(sum, geom.face_normals[end]);
        }
    }
    if squared(sum) <= 1e-12 {
        let anchor = mesh.vertex(mesh.next(incoming));
        let owner = mesh.face_to_patch[mesh.loop_faces[incoming]];
        faces.clear();
        sum = [0.; 3];
        for (face, &patch) in mesh.face_to_patch.iter().enumerate() {
            if patch == owner && mesh.sides(face).any(|s| mesh.vertex(s) == anchor) {
                faces.push(face);
                sum = add(sum, geom.face_normals[face]);
            }
        }
    }
    if squared(sum) > 1e-12 {
        (faces, unit(sum), true)
    } else {
        (faces, [0.; 3], false)
    }
}

pub(crate) fn derive(
    mesh: &Mesh<'_>,
    geom: &Geometry,
    sides: &[usize],
    boundary: &mut BoundaryLoop,
    basis: Basis,
) {
    let n = sides.len();
    let count = boundary.chains.len();
    if count < 2 {
        if n < 3 {
            return;
        }
        for (i, &s) in sides.iter().enumerate() {
            let p = mesh.point(s);
            let a = sub(p, mesh.point(sides[(i + n - 1) % n]));
            let b = sub(mesh.point(sides[(i + 1) % n]), p);
            let turn = basis.turn(a, b);
            if turn >= TURN_THRESHOLD_DEG {
                boundary.corners.push(BoundaryCorner {
                    loop_vert_index: i,
                    vert_index: mesh.vertex(s),
                    prev_chain_index: 0,
                    next_chain_index: 0,
                    corner_kind: CornerKind::Geometric,
                    turn_angle_deg: turn,
                    wedge_face_indices: Vec::new(),
                    wedge_normal: [0.; 3],
                    wedge_normal_valid: false,
                });
            }
        }
        return;
    }
    for next in 0..count {
        let prev = (next + count - 1) % count;
        let index = boundary.chains[next].start_loop_index % n;
        let vert_index = mesh.vertex(sides[index]);
        let p = mesh.points[vert_index];
        let a = boundary.chains[prev]
            .vert_indices
            .iter()
            .rev()
            .skip(1)
            .map(|&v| sub(p, mesh.points[v]))
            .find(|&v| squared(v) > 1e-12);
        let b = boundary.chains[next]
            .vert_indices
            .iter()
            .skip(1)
            .map(|&v| sub(mesh.points[v], p))
            .find(|&v| squared(v) > 1e-12);
        let turn_angle_deg = a.zip(b).map_or(0., |(a, b)| basis.turn(a, b));
        let (wedge_face_indices, wedge_normal, wedge_normal_valid) =
            wedge(mesh, geom, sides[(index + n - 1) % n]);
        boundary.corners.push(BoundaryCorner {
            loop_vert_index: index,
            vert_index,
            prev_chain_index: prev,
            next_chain_index: next,
            corner_kind: CornerKind::Junction,
            turn_angle_deg,
            wedge_face_indices,
            wedge_normal,
            wedge_normal_valid,
        });
        boundary.chains[next].start_corner_index = Some(next);
        boundary.chains[prev].end_corner_index = Some(next);
    }
}
