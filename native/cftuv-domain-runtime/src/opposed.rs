//! Joint coverage, ownership and field materialization for two parallel, opposed boundary edges.
//! The caller verifies the rectangle, its metric and the two selected oriented sources.

use crate::admission::Strip;
use crate::metric::{self, integer};
use crate::wire::{require, Check, WIRE};
use cftuv_unfold::{unfold, UnfoldInput};
use num_rational::BigRational as Q;
use num_traits::{ToPrimitive, Zero};
use serde_json::{json, Value};

const TRIANGLES: [[usize; 3]; 2] = [[0, 1, 2], [2, 3, 0]];
const QUAD: [usize; 4] = [1, 2, 3, 0];

struct Partition {
    depth: Q,
    rows: Vec<Q>,
    slots: [[usize; 4]; 2],
    interface: Option<[usize; 2]>,
}

impl Partition {
    fn new(height: i64, alpha: &Q) -> Check<Self> {
        require(
            height > 0 && alpha > &Q::zero() && alpha < &integer(height),
            "WIDTH_REQUIRES_BOUNDARY_EVENT",
        )?;
        // At y the two arrival distances are y and H-y. Their lower envelope determines coverage.
        // If the level set reaches the bisector, the bisector is ONE shared edge of the partition.
        let bisector = integer(height) / integer(2);
        let contact = alpha >= &bisector;
        let depth = alpha.clone().min(bisector);
        let mut rows = vec![Q::zero(), depth.clone()];
        let upper_rim = if contact {
            1
        } else {
            rows.push(integer(height) - &depth);
            2
        };
        let upper_source = rows.len();
        rows.push(integer(height));
        Ok(Self {
            depth,
            rows,
            slots: [
                [2, 0, 1, 3],
                [
                    2 * upper_rim + 1,
                    2 * upper_source + 1,
                    2 * upper_source,
                    2 * upper_rim,
                ],
            ],
            interface: contact.then_some([2, 3]),
        })
    }
}

fn unfold_partition(
    p: &Partition,
    positions: &[[f64; 3]],
    length: i64,
    height: i64,
    alpha: f64,
) -> Check<[[f64; 2]; 8]> {
    let near = &p.depth / integer(height);
    let far = integer(1) - &near;
    let near = near.to_f64().ok_or(WIRE)?;
    let far = far.to_f64().ok_or(WIRE)?;
    let depth = metric::binary(&p.depth)?;
    let chart = [
        [-near, near],
        [0., 0.],
        [1., 0.],
        [far, near],
        [near, far],
        [0., 1.],
        [-1., 1.],
        [-far, far],
    ];
    let station = [0., 0., length as f64, length as f64].repeat(2);
    let transverse = [depth, 0., 0., depth].repeat(2);
    // Unknowns can differ per UV island even where the exact mesh shares a vertex.
    let corners: Vec<_> = (0..2)
        .flat_map(|owner| TRIANGLES.iter().flatten().map(move |i| 4 * owner + i))
        .collect();
    let corner_station = corners
        .iter()
        .map(|&slot| {
            let [x, y] = chart[slot];
            let l = length as f64;
            if slot < 4 {
                x * l + y * l
            } else {
                x * (-l) + (y - 1.) * (-l)
            }
        })
        .collect();
    let data = UnfoldInput {
        positions: p
            .slots
            .iter()
            .flatten()
            .flat_map(|i| positions[*i])
            .collect(),
        chart: chart.concat(),
        r: transverse.clone(),
        s: station,
        source: [false, true, true, false].repeat(2),
        ring_starts: vec![0, 3, 6, 9, 12],
        corners,
        corner_station,
        hold_source: true,
        iterations: 5,
        guard_rounds: 4,
    };
    let solved = unfold(&data).map_err(|_| "DIRECT_STRIP_UV_SOLVE_FAILED")?;
    let uv = std::array::from_fn(|i| [solved.u[i] / alpha, transverse[i] / alpha]);
    require(
        uv.iter().flatten().all(|v| v.is_finite()),
        "DIRECT_STRIP_UV_SOLVE_FAILED",
    )?;
    Ok(uv)
}

pub fn emit(sources: [Strip<'_>; 2], width: Q, topology: &str, revision: &str) -> Check<Value> {
    let [bottom, top] = &sources;
    require(
        bottom.points == top.points
            && bottom.request == top.request
            && bottom.domain == top.domain
            && bottom.face == top.face
            && bottom.material == top.material
            && bottom.use_id != top.use_id
            && bottom.edge != top.edge,
        WIRE,
    )?;
    require(
        matches!(topology, crate::TRI | crate::SILHOUETTE),
        "DOMAIN_TOPOLOGY_POLICY_UNSUPPORTED",
    )?;
    let [[left, base, z], [right, _, _], _, [_, roof, _]] = bottom.points;
    let length = right - left;
    let height = roof - base;
    let p = Partition::new(height, &width)?;
    let positions: Vec<[f64; 3]> = p
        .rows
        .iter()
        .map(|row| {
            let y = metric::binary(&(integer(base) + row))?;
            Ok([[left as f64, y, z as f64], [right as f64, y, z as f64]])
        })
        .collect::<Check<Vec<_>>>()?
        .into_iter()
        .flatten()
        .collect();
    let uv = unfold_partition(&p, &positions, length, height, metric::binary(&width)?)?;
    let depth = metric::station_decimal(&p.depth)?;

    let claims: [_; 2] = std::array::from_fn(|i| {
        let source = &sources[i];
        let spec = crate::stable_id(
            "strip-spec",
            &[source.request, source.domain, source.use_id],
        );
        let instance = crate::stable_id(
            "envelope-instance",
            &[&spec, &metric::alpha_expression(&width)],
        );
        format!("claim:{instance}")
    });
    require(claims[0] != claims[1], WIRE)?;
    let triangles = TRIANGLES.map(|ring| ring.to_vec());
    let polygons = [QUAD.to_vec()];
    let rings = if topology == crate::TRI {
        triangles.as_slice()
    } else {
        polygons.as_slice()
    };
    let mut faces = Vec::new();
    let mut mesh_faces = Vec::new();
    let mut mesh_uvs = Vec::new();
    let mut boundaries = Vec::new();
    for (i, source) in sources.iter().enumerate() {
        let verts = p.slots[i];
        let ordinal = usize::from(claims[i] > claims[1 - i]);
        let lineage = crate::wire::set(
            source
                .lineage
                .iter()
                .copied()
                .chain(std::iter::once(claims[i].as_str())),
        );
        for ring in rings {
            let stations = [0, 0, length, length];
            let transverse = [depth.as_str(), "0", "0", depth.as_str()];
            let corners: Vec<_> = ring
                .iter()
                .map(|&slot| {
                    json!({
                        "position": positions[verts[slot]],
                        "uv": uv[4 * i + slot],
                        "s": stations[slot].to_string(),
                        "r": transverse[slot],
                    })
                })
                .collect();
            faces.push(json!({
                "corners": corners,
                "region_id": format!("region:{ordinal}"),
                "owner_id": format!("claim:{ordinal}"),
                "material_id": source.material,
                "source_face_ids": [source.face],
                "physical_edge_ids": [source.edge],
                "chain_use_ids": [source.use_id],
                "lineage_ids": lineage,
            }));
            mesh_faces.push(ring.iter().map(|&j| verts[j]).collect::<Vec<_>>());
            mesh_uvs.push(ring.iter().map(|&j| uv[4 * i + j]).collect::<Vec<_>>());
        }
        for (a, b, kind) in [
            (0, 1, "WALL"),
            (1, 2, "SOURCE"),
            (2, 3, "WALL"),
            (3, 0, "RIM"),
        ] {
            if kind != "RIM" || p.interface.is_none() {
                boundaries
                    .push(json!({"kind":kind,"points":[positions[verts[a]],positions[verts[b]]]}));
            }
        }
    }
    let seams: Vec<_> = p.interface.into_iter().collect();
    Ok(json!({
        "source_revision": revision,
        "status": "EXACT",
        "domain_id": bottom.domain,
        "request_id": bottom.request,
        "topology_law": topology,
        "faces": faces,
        "boundaries": boundaries,
        "mesh": {
            "positions": positions,
            "faces": mesh_faces,
            "uvs": mesh_uvs,
            "seam_edges": seams,
        },
    }))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn physical_stations_retain_all_digits_even_if_binary64_would_print_fewer() {
        let alpha = integer(123457) / integer(2_097_152);
        assert_eq!(
            metric::station_decimal(&alpha).unwrap(),
            "0.058868885040283203125"
        );
        assert_eq!(metric::station_decimal(&integer(2)).unwrap(), "2");
    }

    #[test]
    fn crossing_a_bisector_switches_adjacency_exactly() {
        let height = 5;
        let at = integer(height) / integer(2);
        let epsilon = integer(1) / integer(1_000_000_000);
        let before = Partition::new(height, &(&at - &epsilon)).unwrap();
        let meeting = Partition::new(height, &at).unwrap();
        let after = Partition::new(height, &(&at + &epsilon)).unwrap();
        assert_eq!(before.depth, &at - &epsilon);
        assert!(before.interface.is_none());
        assert_eq!(before.rows.len(), 4);
        assert!(before.slots[0].iter().all(|i| !before.slots[1].contains(i)));
        assert_eq!(meeting.rows, vec![integer(0), at.clone(), integer(height)]);
        assert_eq!(meeting.rows, after.rows);
        assert_eq!(meeting.depth, at);
        let edge = meeting.interface.unwrap();
        assert!(edge
            .iter()
            .all(|i| meeting.slots.iter().all(|owner| owner.contains(i))));
    }
}
