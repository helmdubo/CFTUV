//! Blender stores vectors as binary32. mathutils accumulates squared lengths
//! in binary64, but dot() widens the already rounded component products.
//! BMEdge.calc_length and BMFace.calc_area follow the BMesh binary32 path.

use crate::mesh::Mesh;
use crate::surface::{
    polygon_normal,
    vector::{area, cross, sub},
    PatchSurface,
};
use crate::{PatchNode, PatchType, WorldFacing};
use std::collections::HashMap;

pub type Point = [f32; 3];
const UP: Point = [0., 0., 1.];

pub fn dot(a: Point, b: Point) -> f64 {
    (0..3).rev().fold(0., |d, i| d + f64::from(a[i] * b[i]))
}
fn inner(a: Point, b: Point) -> f64 {
    (0..3).map(|i| f64::from(a[i]) * f64::from(b[i])).sum()
}
pub fn squared(v: Point) -> f64 {
    inner(v, v)
}
pub fn add(a: Point, b: Point) -> Point {
    std::array::from_fn(|i| a[i] + b[i])
}
pub fn mul(a: Point, k: f64) -> Point {
    a.map(|x| x * (k as f32))
}
pub fn unit(v: Point) -> Point {
    let len = squared(v).sqrt() as f32;
    if len > 1e-35 {
        v.map(|x| x * len.recip())
    } else {
        [0.; 3]
    }
}

pub fn angle(a: Point, b: Point) -> f64 {
    let d = (squared(a) * squared(b)).sqrt();
    if d == 0. {
        return 0.;
    }
    let cosine = (inner(a, b) / d).clamp(-1., 1.) as f32;
    f64::from(cosine.acos())
}

#[derive(Clone, Copy)]
pub struct Basis {
    pub u: Point,
    pub v: Point,
}

impl Basis {
    pub fn project(&self, v: Point) -> [f64; 2] {
        [dot(v, self.u), dot(v, self.v)]
    }

    pub fn turn(&self, a: Point, b: Point) -> f64 {
        let project = |d| {
            let [x, y] = self.project(d);
            [x as f32, y as f32, 0.]
        };
        let (a, b) = (project(a), project(b));
        if squared(a) < 1e-12 || squared(b) < 1e-12 {
            return 0.;
        }
        angle(a, b).to_degrees()
    }
}

pub struct Geometry {
    pub face_normals: Vec<Point>,
    pub face_areas: Vec<f64>,
    pub vertex_normals: Vec<Point>,
}

impl Geometry {
    pub fn new(mesh: &Mesh<'_>, surface: &PatchSurface) -> Self {
        let mut face_normals = vec![[0.; 3]; mesh.face_to_patch.len()];
        for f in &surface.faces {
            face_normals[f.face_id] = f.polygon_normal.map(|v| v as f32);
        }
        let mut face_areas = Vec::with_capacity(face_normals.len());
        let mut vertex_normals = vec![[0.; 3]; mesh.points.len()];
        for (face, n) in face_normals.iter_mut().enumerate() {
            let sides = mesh.sides(face);
            let cycle = &mesh.source.loop_vertices[sides.clone()];
            if mesh.face_to_patch[face].is_none() {
                // Tangents at a scope boundary still see the whole source fan.
                *n = polygon_normal(mesh.points, cycle);
            }
            face_areas.push(f64::from(area(mesh.points, cycle)));
            for side in sides {
                let p = mesh.point(side);
                let a = sub(mesh.point(mesh.prev(side)), p);
                let b = sub(mesh.point(mesh.next(side)), p);
                let v = mesh.vertex(side);
                vertex_normals[v] = add(vertex_normals[v], mul(*n, angle(a, b)));
            }
        }
        for n in &mut vertex_normals {
            *n = unit(*n);
        }
        Self {
            face_normals,
            face_areas,
            vertex_normals,
        }
    }

    pub fn node(&self, mesh: &Mesh<'_>, patch_id: usize, faces: Vec<usize>) -> PatchNode {
        let mut normal = [0.; 3];
        let mut centroid = [0.; 3];
        let mut count = 0usize;
        let mut area = 0.;
        let mut perimeter = 0.;
        for &face in &faces {
            let weight = self.face_areas[face];
            area += weight;
            normal = add(normal, mul(self.face_normals[face], weight));
            for s in mesh.sides(face) {
                count += 1;
                centroid = add(centroid, mesh.point(s));
                let edge = mesh.loop_edges[s];
                if !mesh
                    .opposite_face(edge, face)
                    .is_some_and(|f| mesh.face_to_patch[f] == Some(patch_id))
                {
                    perimeter += mesh.edge_lengths[edge];
                }
            }
        }
        centroid = mul(centroid, 1. / count as f64);
        normal = if squared(normal) > 0. {
            unit(normal)
        } else {
            UP
        };
        let alignment = dot(normal, UP);
        let patch_type = if alignment.abs() > 0.9 {
            PatchType::Floor
        } else if alignment.abs() < 0.3 {
            PatchType::Wall
        } else {
            PatchType::Slope
        };
        let world_facing = if alignment > 0.3 {
            WorldFacing::Up
        } else if alignment < -0.3 {
            WorldFacing::Down
        } else {
            WorldFacing::Side
        };
        let basis = if patch_type == PatchType::Floor {
            let score =
                |i: usize| self.face_areas[i] * dot(self.face_normals[i], normal).max(0.).powi(4);
            let seed = faces
                .iter()
                .copied()
                .reduce(|a, b| if score(b) > score(a) { b } else { a })
                .unwrap();
            surface_basis(self.face_normals[seed], island_up(mesh, &faces, normal))
        } else {
            surface_basis(normal, UP)
        };
        PatchNode {
            patch_id,
            face_indices: faces,
            normal,
            centroid,
            area,
            perimeter,
            patch_type,
            world_facing,
            basis_u: basis.u,
            basis_v: basis.v,
            boundary_loops: Vec::new(),
        }
    }
}

fn surface_basis(normal: Point, reference: Point) -> Basis {
    let projection = |v| sub(v, mul(normal, dot(v, normal)));
    let up = projection(reference);
    if squared(up) < 1e-5 {
        let u = unit(projection([1., 0., 0.]));
        Basis {
            u,
            v: unit(cross(normal, u)),
        }
    } else {
        let v = unit(up);
        Basis {
            u: unit(cross(v, normal)),
            v,
        }
    }
}

fn island_up(mesh: &Mesh<'_>, faces: &[usize], normal: Point) -> Point {
    let mut buckets = HashMap::new();
    let mut dirs = Vec::new();
    for &face in faces {
        for side in mesh.sides(face) {
            let edge = mesh.loop_edges[side];
            let len = mesh.edge_lengths[edge];
            if len < 1e-4 {
                continue;
            }
            let [a, b] = mesh.source.edge_vertices.as_chunks::<2>().0[edge];
            let mut d = unit(sub(mesh.points[b as usize], mesh.points[a as usize]));
            if d[2] < 0. {
                d = d.map(|x| -x);
            }
            let key = d.map(|v| (f64::from(v) * 100.).round_ties_even() as i32);
            let index = *buckets.entry(key).or_insert_with(|| {
                dirs.push((d, 0.));
                dirs.len() - 1
            });
            dirs[index].1 += len;
        }
    }
    // Insertion order breaks equal weights exactly as in the source dict.
    let mut up = (UP, -1.);
    let mut right = ([0.; 3], -1.);
    for (direction, weight) in dirs {
        let alignment = dot(direction, UP).abs();
        let a = weight * alignment.powi(2);
        let b = weight * (1. - alignment).powi(2);
        if a > up.1 {
            up = (direction, a);
        }
        if b > right.1 {
            right = (direction, b);
        }
    }
    if right.1 > up.1 {
        let mut derived = cross(normal, right.0);
        if derived[2] < 0. {
            derived = derived.map(|x| -x);
        }
        if squared(derived) > 1e-6 {
            return unit(derived);
        }
    }
    if up.1 > 0. {
        unit(up.0)
    } else {
        UP
    }
}
