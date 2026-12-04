use crate::wire::{id, ids, require, rows, set, Check, INVALID, SHAPE, WIRE};
use cftuv_core::{num::IBig, rat::Rat};
use cftuv_snapshot::metric::{gram_is_exact, reconstructs_position};
use cftuv_snapshot::{Decline, Reason};
use serde_json::Value;
use std::collections::{BTreeMap, BTreeSet};

fn integer(v: &Value) -> Check<IBig> {
    v.as_i64()
        .map(IBig::from)
        .or_else(|| v.as_u64().map(IBig::from))
        .ok_or(WIRE)
}

fn rational(v: &Value) -> Check<Rat> {
    require(v["$type"] == "ExactRationalV1", WIRE)?;
    let n = integer(&v["numerator"])?;
    let d = integer(&v["denominator"])?;
    require(d > IBig::ZERO, INVALID)?;
    let q = Rat::new(n, d.clone()).map_err(|_| INVALID)?;
    require(IBig::from(q.denominator().clone()) == d, INVALID)?;
    Ok(q)
}

fn triple(v: &Value) -> Check<[Rat; 3]> {
    Ok([rational(&v["x"])?, rational(&v["y"])?, rational(&v["z"])?])
}

fn matrix(v: &Value) -> Check<[[Rat; 2]; 2]> {
    require(v["$type"] == "ExactMatrix2V1", WIRE)?;
    Ok([
        [rational(&v["m00"])?, rational(&v["m01"])?],
        [rational(&v["m10"])?, rational(&v["m11"])?],
    ])
}
fn failed(check: Decline) -> &'static str {
    if check.reason == Reason::Issue {
        INVALID
    } else {
        WIRE
    }
}
/// Verify Gram/inverse and the exact affine pullback for each vertex of this domain.
/// Source positions come from the host snapshot and are quantized only by the declared law.
pub fn verify(metric: &Value, source_vertices: &[Value], domain_vertices: &[&str]) -> Check<()> {
    let plane = &metric["planarity_certificate"];
    require(
        metric["$type"] == "RationalAffinePlanarMetricV2"
            && plane["$type"] == "ExactSourcePlaneCertificateV1"
            && plane["admission_law"] == "EXACT_SOURCE_PLANE_V1"
            && plane["reconstruction_law"] == "O_PLUS_U_A_PLUS_V_B_V1",
        SHAPE,
    )?;
    require(
        plane["exact"] == true && plane["patch_domain_id"] == metric["patch_domain_id"],
        INVALID,
    )?;
    let domain = set(domain_vertices.iter().copied());
    let certified = ids(plane, "source_vertex_ids");
    require(
        !domain.is_empty()
            && domain.len() == domain_vertices.len()
            && certified.len() == domain.len()
            && set(certified) == domain,
        INVALID,
    )?;
    let origin = triple(&metric["exact_origin"])?;
    let a = triple(&metric["exact_basis_a"])?;
    let b = triple(&metric["exact_basis_b"])?;
    gram_is_exact(
        &a,
        &b,
        &matrix(&metric["exact_gram_matrix"])?,
        &matrix(&metric["exact_inverse_gram_matrix"])?,
    )
    .map_err(failed)?;
    let grid = &metric["grid_certificate"];
    require(grid["$type"] == "IntegerGridCertificateV1", SHAPE)?;
    let scale = match grid["snapping_law"].as_str() {
        Some("UNSNAPPED_EXACT_V1") => None,
        Some("SOURCE_ONLY_GRID_SNAP_V1" | "INTEGER_GRID_SNAP_V1") => {
            let scale = grid.get("source_scale").ok_or(WIRE)?;
            if scale.is_null() {
                None
            } else {
                let n = integer(scale)?;
                require(n > IBig::ZERO, INVALID)?;
                Some(n)
            }
        }
        _ => return Err(SHAPE),
    };
    let mut source = BTreeMap::new();
    for vertex in source_vertices {
        let key = id(&vertex["vertex_id"]);
        if domain.contains(key) {
            require(source.insert(key, &vertex["position"]).is_none(), INVALID)?;
        }
    }
    let mut seen = BTreeSet::new();
    for row in rows(metric, "exact_source_vertex_coordinates") {
        let key = id(&row["source_vertex_id"]);
        let p = source.get(key).ok_or(INVALID)?;
        require(seen.insert(key), INVALID)?;
        let finite = |v: &Value| v.as_f64().filter(|x| x.is_finite()).ok_or(WIRE);
        let position = [finite(&p["x"])?, finite(&p["y"])?, finite(&p["z"])?];
        let uv = &row["domain_coordinate"];
        let coordinate = [rational(&uv["x"])?, rational(&uv["y"])?];
        reconstructs_position(&origin, &a, &b, &coordinate, &position, scale.as_ref())
            .map_err(failed)?;
    }
    require(seen == domain, INVALID)
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    fn field() -> Value {
        serde_json::from_str(include_str!(
            "../../../kernel/fixtures/building_002_weighted_normals_v1/analysis_snapshot.json"
        ))
        .unwrap()
    }
    fn check(s: &Value) -> Check<()> {
        let m = &s["surface_metric_descriptors"][0];
        let patch = &s["patch_domains"][0]["owner_patch_id"];
        let vertices = set(rows(&s["surface_ir"], "source_faces")
            .iter()
            .filter(|f| f["patch_id"] == *patch)
            .flat_map(|f| ids(f, "vertex_cycle")));
        verify(
            m,
            rows(s, "source_vertices"),
            &vertices.into_iter().collect::<Vec<_>>(),
        )
    }
    #[test]
    fn a_tilted_field_metric_recovers_each_snapped_source() {
        let mut s = field();
        assert_eq!(check(&s), Ok(()));
        let m = &mut s["surface_metric_descriptors"][0];
        m["grid_certificate"]["snapping_law"] = json!("UNSNAPPED_EXACT_V1");
        assert_eq!(check(&s), Err(INVALID));
    }
    #[test]
    fn altered_gram_inverse_plane_and_basis_cannot_certify() {
        for field_name in ["exact_gram_matrix", "exact_inverse_gram_matrix"] {
            let mut s = field();
            s["surface_metric_descriptors"][0][field_name]["m00"] =
                json!({"$type":"ExactRationalV1","numerator":17,"denominator":19});
            assert_eq!(check(&s), Err(INVALID));
        }
        let mut s = field();
        let m = &mut s["surface_metric_descriptors"][0];
        m["exact_basis_b"] = m["exact_basis_a"].clone();
        let diagonal = m["exact_gram_matrix"]["m00"].clone();
        for key in ["m01", "m10", "m11"] {
            m["exact_gram_matrix"][key] = diagonal.clone();
        }
        assert_eq!(check(&s), Err(INVALID));
        let mut s = field();
        s["source_vertices"][0]["position"]["z"] = json!(-400.0);
        assert_eq!(check(&s), Err(INVALID));
        let mut s = field();
        s["surface_metric_descriptors"][0]["exact_source_vertex_coordinates"][0]
            ["domain_coordinate"]["x"]["numerator"] = json!(1);
        assert_eq!(check(&s), Err(INVALID));
    }
    #[test]
    fn near_planar_policy_never_uses_exact_plane_proof() {
        let mut s = field();
        let plane = &mut s["surface_metric_descriptors"][0]["planarity_certificate"];
        plane["$type"] = json!("NearPlanarProjectionCertificateV1");
        plane["admission_law"] = json!("NEAR_PLANAR_PROJECTION_V1");
        assert_eq!(check(&s), Err(SHAPE));
    }
}
