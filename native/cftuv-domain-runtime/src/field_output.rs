//! Materialize one jointly partitioned, orthogonal four-edge domain. The cut shares
//! vertices across owners, while the four directed strip charts have separate UVs.
use crate::field::{FieldDomain, FieldMesh};
use crate::metric::{alpha_expression, integer};
use crate::wire::{require, Check, SHAPE, WIRE};
use cftuv_core::exact::{radical, ExactCtx};
use cftuv_core::rat::Rat;
use cftuv_core::session::{CostRun, Session};
use cftuv_core::sqrt_sum::SignCounts;
use cftuv_unfold::{unfold, UnfoldInput};
use num_bigint::BigInt;
use num_rational::BigRational as Q;
use num_traits::{One, ToPrimitive, Zero};
use serde_json::{json, Value};
use std::collections::BTreeMap;

/// The materializer projects exact radical forms through the midpoint of their
/// 64-bit enclosure; use the same square-free canonicalizer as the native core.
pub(crate) fn sqrt_midpoint(square: &Q) -> Check<Q> {
    require(square > &Q::zero(), WIRE)?;
    let operand = Rat::new(
        square.numer().to_string().parse().map_err(|_| WIRE)?,
        square.denom().to_string().parse().map_err(|_| WIRE)?,
    )
    .map_err(|_| WIRE)?;
    let mut session = Session::new();
    // The exact canonicalizer uses the PREPARE transaction work cap.
    let mut run = CostRun::begin_parts(&mut session, None, Some(1 << 23), Some([0; 6]))
        .map_err(|_| "FIELD_LENGTH_BUDGET_EXCEEDED")?;
    let mut counts = SignCounts::default();
    let mut ctx = ExactCtx {
        memory: &mut session.memory,
        products: &mut session.products,
        budget: run.budget_mut(),
        counts: &mut counts,
    };
    let value = radical(&mut ctx, &Rat::from_i64(1), &operand)
        .map_err(|_| "FIELD_LENGTH_RADICAL_UNAVAILABLE")?;
    let (low, high, den) = value.enclosure_parts(64);
    let numerator: BigInt = (low + high).to_string().parse().map_err(|_| WIRE)?;
    let denominator: BigInt = den.to_string().parse().map_err(|_| WIRE)?;
    Ok(Q::new(numerator, denominator * 2))
}

fn power10(power: i32) -> Q {
    let whole = Q::from_integer(BigInt::from(10).pow(power.unsigned_abs()));
    if power >= 0 {
        whole
    } else {
        whole.recip()
    }
}

/// GeometryStationFact uses 28 significant decimal digits with ties to even.
fn station_text(value: &Q) -> Check<String> {
    require(value >= &Q::zero(), WIRE)?;
    if value.is_zero() {
        return Ok("0".into());
    }
    let mut exponent =
        value.numer().to_string().len() as i32 - value.denom().to_string().len() as i32;
    if value < &power10(exponent) {
        exponent -= 1;
    }
    let places = 27 - exponent;
    let scaled = value * power10(places);
    let mut n = scaled.to_integer();
    let twice = (scaled.numer() % scaled.denom()) * 2;
    if twice > *scaled.denom() || (twice == *scaled.denom() && &n % 2 == BigInt::one()) {
        n += 1;
    }
    let mut digits = n.to_string();
    if places <= 0 {
        digits.push_str(&"0".repeat((-places) as usize));
    } else {
        let p = places as usize;
        if digits.len() <= p {
            digits = format!("{}{}", "0".repeat(1 + p - digits.len()), digits);
        }
        digits.insert(digits.len() - p, '.');
        digits.truncate(digits.trim_end_matches('0').trim_end_matches('.').len());
    }
    Ok(digits)
}

// Match the materializer's canonical triangles preceding silhouette dissolution.
// Local slots follow inner start, outer start, outer end, inner end.
const TRIANGLES: [[usize; 3]; 2] = [[0, 1, 2], [2, 3, 0]];
const QUAD: [usize; 4] = [1, 2, 3, 0];
const TIP: [usize; 3] = [1, 2, 3];

/// When the two inset endpoints become one exact skeleton event, the owner
/// has three corners. Both topology laws then emit the very same triangle.
fn region_rings(tip: bool, topology: &str) -> Check<&'static [&'static [usize]]> {
    match (topology, tip) {
        (crate::TRI | crate::SILHOUETTE, true) => Ok(&[&TIP]),
        (crate::TRI, false) => Ok(&[&TRIANGLES[0], &TRIANGLES[1]]),
        (crate::SILHOUETTE, false) => Ok(&[&QUAD]),
        _ => Err("DOMAIN_TOPOLOGY_POLICY_UNSUPPORTED"),
    }
}

fn slots(edge: usize) -> [usize; 4] {
    let end = (edge + 1) % 4;
    [4 + edge, edge, end, 4 + end]
}

fn stations(length: &Q, width: &Q) -> [Q; 4] {
    [width.clone(), Q::zero(), length.clone(), length - width]
}

fn binary(value: &Q) -> Check<f64> {
    value.to_f64().filter(|v| v.is_finite()).ok_or(WIRE)
}

/// The metric covector pairs with the source tangent to give its squared
/// length and vanishes on the other orthogonal edge. Keep the conversion of
/// the lattice covector separate from the conversion of the inverse length.
fn run_covector(mesh: &FieldMesh, i: usize) -> Check<[f64; 2]> {
    let from = mesh.chart[i];
    let to = mesh.chart[(i + 1) % 4];
    let side = mesh.chart[(i + 3) % 4];
    let squared = &mesh.lengths_squared[i];
    let scale = integer(mesh.scale);
    let inverse = binary(&(&mesh.length_midpoints[i] / squared / &scale))?;
    let delta = |p: f64, x: f64| -> Check<Q> {
        Ok(Q::from_float(p).ok_or(WIRE)? - Q::from_float(x).ok_or(WIRE)?)
    };
    let t = [delta(to[0], from[0])?, delta(to[1], from[1])?];
    let n = [delta(side[0], from[0])?, delta(side[1], from[1])?];
    let determinant = &t[0] * &n[1] - &t[1] * &n[0];
    require(!determinant.is_zero(), SHAPE)?;
    let factor = squared * scale / determinant;
    Ok([
        binary(&(&factor * &n[1]))? * inverse,
        binary(&(-factor * &n[0]))? * inverse,
    ])
}

fn solve_uv(mesh: &FieldMesh, width: &Q) -> Check<[[[f64; 2]; 4]; 4]> {
    let mut input = UnfoldInput {
        hold_source: true,
        iterations: 5,
        guard_rounds: 4,
        ring_starts: vec![0],
        ..UnfoldInput::default()
    };
    let mut exact_s = Vec::new();
    let mut slots_for_unknown = Vec::new();
    for i in 0..4 {
        let start = mesh.chart[i];
        let [cx, cy] = run_covector(mesh, i)?;
        let nodes = slots(i);
        let physical = stations(&mesh.length_midpoints[i], &mesh.depth);
        let tip = mesh.corner_ids[nodes[0]] == mesh.corner_ids[nodes[3]];
        let order: &[usize] = if tip { &TIP } else { &[0, 1, 2, 3] };
        let mut unknown = [0; 4];
        let mut station = [0.; 4];
        for &slot in order {
            let vertex = nodes[slot];
            unknown[slot] = exact_s.len();
            exact_s.push(physical[slot].clone());
            slots_for_unknown.push((i, slot));
            let source = slot == 1 || slot == 2;
            let [x, y] = mesh.chart[vertex];
            input.positions.extend(mesh.lattice_positions[vertex]);
            input.chart.extend([x, y]);
            input.r.push(if source { 0. } else { binary(&mesh.depth)? });
            input.s.push(binary(&physical[slot])?);
            input.source.push(source);
            station[slot] = (x - start[0]) * cx + (y - start[1]) * cy;
        }
        for triangle in region_rings(tip, crate::TRI)? {
            for &slot in *triangle {
                input.corners.push(unknown[slot]);
                input.corner_station.push(station[slot]);
            }
            input.ring_starts.push(input.corners.len());
        }
    }
    let solution = unfold(&input).map_err(|_| "DIRECT_STRIP_UV_SOLVE_FAILED")?;
    let v = binary(&(&mesh.depth / width))?;
    let mut uv = [[[0.; 2]; 4]; 4];
    for (i, (region, slot)) in slots_for_unknown.into_iter().enumerate() {
        let numerator = if solution.held[i] {
            exact_s[i].clone()
        } else {
            Q::from_float(solution.u[i]).ok_or("DIRECT_STRIP_UV_SOLVE_FAILED")?
        };
        uv[region][slot] = [
            binary(&(numerator / width))?,
            if input.source[i] { 0. } else { v },
        ];
    }
    Ok(uv)
}

pub fn emit(domain: &FieldDomain, mesh: &FieldMesh, width: &Q, topology: &str) -> Check<Value> {
    let uv = solve_uv(mesh, width)?;
    let alpha = alpha_expression(width);
    let claims: [_; 4] = std::array::from_fn(|i| {
        format!(
            "claim:{}",
            crate::stable_id("envelope-instance", &[&domain.edges[i].spec_id, &alpha])
        )
    });
    let mut faces = Vec::new();
    let mut mesh_faces = Vec::new();
    let mut mesh_uvs = Vec::new();
    let mut boundaries = Vec::new();
    let mut edge_uses = BTreeMap::new();
    let r = station_text(&mesh.depth)?;
    for (i, edge) in domain.edges.iter().enumerate() {
        let ordinal = claims.iter().filter(|claim| *claim < &claims[i]).count();
        let lineage = crate::wire::set(edge.lineage.iter().chain(std::iter::once(&claims[i])));
        let nodes = slots(i);
        let tip = mesh.corner_ids[nodes[0]] == mesh.corner_ids[nodes[3]];
        let s = stations(&mesh.length_midpoints[i], &mesh.depth)
            .iter()
            .map(station_text)
            .collect::<Check<Vec<_>>>()?;
        for ring in region_rings(tip, topology)? {
            let corners: Vec<_> = ring
                .iter()
                .map(|&k| {
                    json!({
                        "position":mesh.positions[nodes[k]], "uv":uv[i][k], "s":s[k],
                        "r": if k == 1 || k == 2 { "0" } else { &r }
                    })
                })
                .collect();
            faces.push(json!({"corners":corners, "region_id":format!("region:{ordinal}"),
                "owner_id":format!("claim:{ordinal}"), "material_id":domain.material, "source_face_ids":[domain.face],
                "physical_edge_ids":[edge.physical_edge], "chain_use_ids":[edge.use_id], "lineage_ids":lineage}));
            mesh_faces.push(
                ring.iter()
                    .map(|&k| mesh.corner_ids[nodes[k]])
                    .collect::<Vec<_>>(),
            );
            mesh_uvs.push(ring.iter().map(|&k| uv[i][k]).collect::<Vec<_>>());
        }
        let cycle: &[usize] = if tip { &TIP } else { &QUAD };
        for (&a, &b) in cycle.iter().zip(cycle.iter().cycle().skip(1)) {
            let pair = [mesh.corner_ids[nodes[a]], mesh.corner_ids[nodes[b]]];
            let key = [pair[0].min(pair[1]), pair[0].max(pair[1])];
            edge_uses
                .entry(key)
                .or_insert_with(Vec::new)
                .push((pair, a == 1 && b == 2));
        }
    }
    let mut positions = BTreeMap::new();
    for (i, point) in mesh.corner_ids.iter().zip(&mesh.positions) {
        if let Some(prior) = positions.insert(*i, *point) {
            require(prior == *point, WIRE)?;
        }
    }
    require(positions.keys().copied().eq(0..positions.len()), WIRE)?;
    let positions: Vec<_> = positions.into_values().collect();
    let mut seams = Vec::new();
    for (edge, occurrences) in edge_uses {
        match occurrences.as_slice() {
            [([a, b], source)] => boundaries
                .push(json!({"kind":if *source {"SOURCE"} else {"RIM"},
                "points":[positions[*a],positions[*b]]})),
            [(a, _), (b, _)] if a[0] == b[1] && a[1] == b[0] => seams.push(edge),
            _ => return Err(WIRE),
        }
    }
    Ok(
        json!({"status":"EXACT", "source_revision":domain.revision, "domain_id":domain.domain,
        "request_id":domain.request,"topology_law":topology,"faces":faces,"boundaries":boundaries,
        "mesh":{"positions":positions,"faces":mesh_faces,"uvs":mesh_uvs,"seam_edges":seams}}),
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn station_enclosure_preserves_the_field_length_to_28_significant_digits() {
        let squared = Q::new(426_753_013.into(), 67_108_864.into());
        let midpoint = sqrt_midpoint(&squared).unwrap();
        assert_eq!(
            station_text(&midpoint).unwrap(),
            "2.521728660398093736127282494"
        );
        let width = Q::new(1.into(), 4.into());
        assert_eq!(
            station_text(&(midpoint - width)).unwrap(),
            "2.271728660398093736127282494"
        );
    }

    #[test]
    fn station_rounds_decimal_ties_to_even() {
        let denominator = BigInt::from(10).pow(28);
        let midpoint = Q::new(&denominator + 5, denominator.clone());
        assert_eq!(station_text(&midpoint).unwrap(), "1");
        let next = Q::new(&denominator + 15, denominator);
        assert_eq!(
            station_text(&next).unwrap(),
            "1.000000000000000000000000002"
        );
    }
}
