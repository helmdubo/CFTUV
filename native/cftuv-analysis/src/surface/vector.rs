//! Binary32 operations shared by the BMesh surface and graph analysis.

pub(crate) fn sub(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    std::array::from_fn(|i| a[i] - b[i])
}

pub(crate) fn cross([x, y, z]: [f32; 3], [u, v, w]: [f32; 3]) -> [f32; 3] {
    [y * w - z * v, z * u - x * w, x * v - y * u]
}

pub(crate) fn dot([x, y, z]: [f32; 3], [u, v, w]: [f32; 3]) -> f32 {
    x * u + y * v + z * w
}

pub(crate) fn normalize(n: [f32; 3]) -> [f32; 3] {
    let squared = dot(n, n);
    if squared > 1.0e-35 {
        let scale = 1.0 / squared.sqrt();
        n.map(|v| v * scale)
    } else {
        [0.0; 3]
    }
}

pub(super) fn newell(points: &[[f32; 3]], start: i32, rest: impl Iterator<Item = i32>) -> [f32; 3] {
    let mut sum = [0.0; 3];
    let mut a = points[start as usize];
    for id in rest {
        let b = points[id as usize];
        sum[0] += (a[1] - b[1]) * (a[2] + b[2]);
        sum[1] += (a[2] - b[2]) * (a[0] + b[0]);
        sum[2] += (a[0] - b[0]) * (a[1] + b[1]);
        a = b;
    }
    sum
}

/// BMFace.calc_area starts on edge (0, 1) even for triangles and quads.
/// Its Newell sum ends with the closing edge, unlike BMFace.normal.
pub(crate) fn area(points: &[[f32; 3]], cycle: &[i32]) -> f32 {
    let Some((&first, tail)) = cycle.split_first() else {
        return 0.0;
    };
    let n = newell(points, first, tail.iter().copied().chain([first]));
    dot(n, n).sqrt() * 0.5
}

#[cfg(test)]
#[test]
fn bmesh_uses_different_newell_start_edges_for_area_and_normal() {
    let points = [
        [88.31279, -1.2362341, -0.6115495],
        [89.03994, -0.04915221, -0.11633928],
        [88.15648, 0.3571208, 0.11903612],
        [87.17338, 0.62732154, 0.36960727],
        [86.942085, -0.6344307, -0.14551423],
    ];
    let cycle = [0, 1, 2, 3, 4];
    assert_eq!(area(&points, &cycle).to_bits(), 0x4026_cada);
    assert_eq!(
        super::polygon_normal(&points, &cycle).map(f32::to_bits),
        [0x3ddb_481c, 0xbece_704c, 0x3f68_a8d6]
    );
}
