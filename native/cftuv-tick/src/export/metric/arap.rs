//! ARAP_LOCAL_GLOBAL_80_BINARY64_V1. The exact stretch and embedding checks belong to unfold.
use super::unfold::{gram, half, inner, minus, Mesh, Proposal};
use cftuv_core::{pyfloat::rat_to_f64, rat::Rat};
use std::collections::BTreeMap;

fn cross(a: &[Rat; 3], b: &[Rat; 3]) -> [Rat; 3] {
    std::array::from_fn(|i| {
        let (j, k) = ((i + 1) % 3, (i + 2) % 3);
        a[j].mul(&b[k]).sub(&a[k].mul(&b[j]))
    })
}

/// The projection is only an alternative starting point. Use the exact Newell sum
/// and round the two dot products and two squared lengths once each.
pub(super) fn plane_projection(mesh: &Mesh, hinge: &Proposal) -> Option<Proposal> {
    let mut normal = [Rat::zero(), Rat::zero(), Rat::zero()];
    for (_, _, vertices) in &mesh.triangles {
        let [a, b, c] = vertices.each_ref().map(|id| &mesh.positions[id]);
        let area = cross(&minus(b, a), &minus(c, a));
        normal = std::array::from_fn(|i| normal[i].add(&area[i]));
    }
    let norm2 = inner(&normal, &normal);
    if norm2.is_zero() {
        return None;
    }
    let axis = (0..3).min_by_key(|&i| normal[i].mul(&normal[i]))?;
    let scale = normal[axis].div(&norm2).ok()?;
    let first =
        std::array::from_fn(|i| Rat::from_i64(i64::from(i == axis)).sub(&normal[i].mul(&scale)));
    let second = cross(&normal, &first);
    let len1 = rat_to_f64(&inner(&first, &first)).ok()?.sqrt();
    let len2 = rat_to_f64(&inner(&second, &second)).ok()?.sqrt();
    let root = hinge.order.first()?;
    let triangle = mesh.triangles.binary_search_by(|t| t.0.cmp(root)).ok()?;
    let origin = &mesh.positions[&mesh.triangles[triangle].2[0]];
    let mut coordinates = BTreeMap::new();
    for id in hinge.coordinates.keys() {
        let offset = minus(&mesh.positions[id], origin);
        coordinates.insert(
            id.clone(),
            [
                rat_to_f64(&inner(&offset, &first)).ok()? / len1,
                rat_to_f64(&inner(&offset, &second)).ok()? / len2,
            ],
        );
    }
    Some(Proposal {
        order: hinge.order.clone(),
        coordinates,
    })
}

mod profile;

const ITERATIONS: usize = 80;

struct Edge {
    a: usize,
    b: usize,
    weight: f64,
    local: [f64; 2],
}
type Triangle = [Edge; 3];

/// The exact Gram entries are shared by the local map and the opposite
/// cotangents. Only the conversion points below round to binary64.
fn local(ids: [usize; 3], [s01, dot, s02]: [Rat; 3]) -> Result<Triangle, String> {
    let float =
        |x: &Rat| rat_to_f64(x).map_err(|_| "integer division result too large for a float");
    let area2 = s01.mul(&s02).sub(&dot.mul(&dot));
    let height2 = area2
        .div(&s01)
        .map_err(|_| "the owner triangles are numerically degenerate")?;
    let length = float(&s01)?.sqrt();
    let twice_area = float(&area2)?.sqrt();
    if !(length > 0.0 && twice_area > 0.0) {
        return Err("the owner triangles are numerically degenerate".into());
    }
    let points = [
        [0.0, 0.0],
        [length, 0.0],
        [float(&dot)? / length, float(&height2)?.sqrt()],
    ];
    let weights = [
        float(&s02.sub(&dot))? / twice_area,
        float(&dot)? / twice_area,
        float(&s01.sub(&dot))? / twice_area,
    ];
    Ok(std::array::from_fn(|i| {
        let j = (i + 1) % 3;
        Edge {
            a: ids[i],
            b: ids[j],
            weight: weights[i],
            local: std::array::from_fn(|k| points[i][k] - points[j][k]),
        }
    }))
}

fn rotation(triangle: &Triangle, points: &[[f64; 2]]) -> [f64; 2] {
    let (mut s00, mut s01, mut s10, mut s11) = (0.0, 0.0, 0.0, 0.0);
    for edge in triangle {
        let [u, v] = edge.local;
        let dx = points[edge.a][0] - points[edge.b][0];
        let dy = points[edge.a][1] - points[edge.b][1];
        s00 += edge.weight * dx * u;
        s01 += edge.weight * dx * v;
        s10 += edge.weight * dy * u;
        s11 += edge.weight * dy * v;
    }
    let cos = s00 + s11;
    let sin = s10 - s01;
    let norm = (cos * cos + sin * sin).sqrt();
    if norm > 0.0 {
        [cos / norm, sin / norm]
    } else {
        [1.0, 0.0]
    }
}

fn right_hand_side(triangles: &[Triangle], points: &[[f64; 2]], rhs: &mut [[f64; 2]]) {
    rhs.fill([0.0, 0.0]);
    let pin = points[0];
    rhs[0] = pin;
    for triangle in triangles {
        let [cos, sin] = rotation(triangle, points);
        for &Edge {
            a,
            b,
            weight,
            local: [u, v],
        } in triangle
        {
            let x = weight * (cos * u - sin * v);
            let y = weight * (sin * u + cos * v);
            if a != 0 {
                rhs[a][0] += x;
                rhs[a][1] += y;
                if b == 0 {
                    rhs[a][0] += weight * pin[0];
                    rhs[a][1] += weight * pin[1];
                }
            }
            if b != 0 {
                rhs[b][0] -= x;
                rhs[b][1] -= y;
                if a == 0 {
                    rhs[b][0] += weight * pin[0];
                    rhs[b][1] += weight * pin[1];
                }
            }
        }
    }
}

pub(super) fn solve(
    mesh: &Mesh,
    start: &Proposal,
    rest: &BTreeMap<String, [Rat; 3]>,
) -> Result<Proposal, String> {
    // Vertex numbers follow first encounter in the hinge traversal. Arithmetic
    // in every pass follows triangle-id order and then edge number.
    if start.order.is_empty() {
        return Err("the ARAP proposal has no hinge root".into());
    }
    let mut index = BTreeMap::new();
    let mut points = Vec::with_capacity(start.coordinates.len());
    for id in &start.order {
        let t = mesh
            .triangles
            .binary_search_by(|t| t.0.cmp(id))
            .map_err(|_| "unknown hinge triangle")?;
        for v in &mesh.triangles[t].2 {
            index.entry(v).or_insert_with(|| {
                points.push(start.coordinates[v]);
                points.len() - 1
            });
        }
    }
    let mut triangles = Vec::with_capacity(mesh.triangles.len());
    for (id, _, vertices) in &mesh.triangles {
        let target = if let Some([s01, s02, s12]) = rest.get(id) {
            [s01.clone(), s01.add(s02).sub(s12).mul(&half()), s02.clone()]
        } else {
            gram(vertices.each_ref().map(|v| &mesh.positions[v]))
        };
        triangles.push(local(vertices.each_ref().map(|v| index[v]), target)?);
    }
    let factor = profile::Factor::assemble(&triangles, points.len())?;
    let mut rhs = vec![[0.0, 0.0]; points.len()];
    for _ in 0..ITERATIONS {
        right_hand_side(&triangles, &points, &mut rhs);
        factor.substitute(&mut rhs);
        std::mem::swap(&mut points, &mut rhs);
    }
    let coordinates = index
        .into_iter()
        .map(|(id, i)| (id.clone(), points[i]))
        .collect();
    Ok(Proposal {
        order: start.order.clone(),
        coordinates,
    })
}

#[cfg(test)]
mod tests;
