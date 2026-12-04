use crate::admission::{
    check_capabilities, index, rot_eq, validate_constraints, validate_terminals,
};
use crate::field::{array, dot, sub, FieldDomain, FieldEdge, FieldFrame};
use crate::metric::{exact3, integer, rat};
use crate::wire::*;
use num_bigint::BigInt;
use num_rational::BigRational as Q;
use num_traits::{One, Signed, Zero};
use serde_json::Value;
use std::array::from_fn;
use std::collections::{BTreeMap, BTreeSet};

type Index<'a> = BTreeMap<&'a str, &'a Value>;

pub fn admit(s: &Value, r: &Value) -> Check<FieldDomain> {
    require(
        s["schema_version"] == "cftuv.envelope.analysis_snapshot.v1"
            && r["schema_version"] == "cftuv.envelope.decal_request.v1",
        INVALID,
    )?;
    check_capabilities(s)?;
    let dom = one(s, "patch_domains")?;
    let patch = one(s, "patches")?;
    let domain = id(&dom["patch_domain_id"]);
    let patch_id = id(&patch["patch_id"]);
    let surface = &s["surface_ir"];
    require(
        surface["payload_mode"] == "FULL_HOST_SURFACE"
            && patch["surface_regime"] == "PLANAR"
            && dom["surface_regime"] == "PLANAR",
        SHAPE,
    )?;
    require(
        surface["source_revision"] == s["source_revision"]
            && surface["schema_version"] == "cftuv.envelope.patch_surface_ir.v1"
            && id(&dom["owner_patch_id"]) == patch_id,
        INVALID,
    )?;
    require(
        patch["shape_class"] == "MIX"
            && rows(patch, "context_tags")
                .iter()
                .all(|tag| matches!(tag.as_str(), Some("WALL" | "FLOOR" | "SLOPE"))),
        SHAPE,
    )?;
    let face = one(surface, "source_faces")?;
    require(id(&face["patch_id"]) == patch_id, INVALID)?;
    let verts: [&str; 4] = ids(face, "vertex_cycle").try_into().map_err(|_| SHAPE)?;
    let edges: [&str; 4] = ids(face, "edge_cycle").try_into().map_err(|_| SHAPE)?;
    let vi = index(s, "source_vertices", "vertex_id")?;
    let ei = index(surface, "source_edges", "edge_id")?;
    require(vi.len() == 4 && ei.len() == 4, SHAPE)?;
    require(
        set(verts) == set(vi.keys().copied())
            && set(edges) == set(ei.keys().copied())
            && ids(surface, "source_vertex_ids").len() == 4
            && set(ids(surface, "source_vertex_ids")) == set(verts),
        INVALID,
    )?;
    for i in 0..4 {
        let e = ei[edges[i]];
        require(
            set([id(&e["vertex_a_id"]), id(&e["vertex_b_id"])])
                == set([verts[i], verts[(i + 1) % 4]]),
            INVALID,
        )?;
    }
    let frame = metric_frame(s, dom, &verts, &vi)?;
    check_triangles(surface, face, &verts, &edges, &frame)?;
    let uses = index(s, "chain_uses", "chain_use_id")?;
    let chains = index(s, "physical_chains", "physical_chain_id")?;
    let selected = ids(r, "selected_chain_use_ids");
    require(selected.iter().all(|key| uses.contains_key(key)), INVALID)?;
    require(
        set(selected) == set(uses.keys().copied()) && uses.len() == 4 && chains.len() == 4,
        SHAPE,
    )?;
    let boundary = one(s, "boundary_loops")?;
    let loop_id = id(&boundary["boundary_loop_id"]);
    let loop_uses = ids(boundary, "ordered_chain_use_ids");
    require(
        boundary["kind"] == "OUTER"
            && id(&boundary["patch_domain_id"]) == domain
            && loop_uses.len() == 4
            && set(loop_uses.iter().copied()) == set(uses.keys().copied()),
        INVALID,
    )?;
    let constraints = index(s, "boundary_constraints", "boundary_constraint_id")?;
    require(
        ids(dom, "boundary_constraint_ids").len() == constraints.len()
            && set(ids(dom, "boundary_constraint_ids")) == set(constraints.keys().copied()),
        INVALID,
    )?;
    validate_constraints(domain, loop_id, &constraints, &ei, &uses)?;
    let request = id(&r["decal_request_id"]);
    let mut ordered = Vec::with_capacity(4);
    for uid in loop_uses {
        let u = uses[uid];
        let chain = chains.get(id(&u["physical_chain_id"])).ok_or(INVALID)?;
        let edge = id(one(chain, "ordered_physical_edge_ids")?);
        let side = edges.iter().position(|e| *e == edge).ok_or(INVALID)?;
        let ends = ids(chain, "ordered_source_vertex_ids");
        let expected = [verts[side], verts[(side + 1) % 4]];
        let pair = match u["orientation"].as_str() {
            Some("A_START_TO_END") => expected,
            Some("B_START_TO_END") => [expected[1], expected[0]],
            _ => return Err(SHAPE),
        };
        require(
            ends == pair
                && id(&u["patch_domain_id"]) == domain
                && id(&u["owner_patch_id"]) == patch_id
                && id(&u["boundary_loop_id"]) == loop_id,
            INVALID,
        )?;
        let role_values = rows(u, "roles");
        let roles = set(role_values.iter().filter_map(Value::as_str));
        require(
            roles.len() == role_values.len()
                && (roles == set(["DOMAIN_BOUNDARY", "TOPOLOGICAL_BOUNDARY_USE"])
                    || roles
                        == set([
                            "DECAL_SOURCE",
                            "DOMAIN_BOUNDARY",
                            "TOPOLOGICAL_BOUNDARY_USE",
                        ])),
            SHAPE,
        )?;
        require(
            chain["is_closed"] == false
                && matches!(
                    chain["kind"].as_str(),
                    Some("PHYSICAL_SEAM" | "PHYSICAL_DECAL_SOURCE")
                ),
            SHAPE,
        )?;
        let launch = &u["launch_locus"];
        require(
            launch["direction"] == "OWNER_INTERIOR"
                && launch["source_support_non_blocking"] == true,
            INVALID,
        )?;
        ordered.push((
            side,
            FieldEdge {
                use_id: uid.to_owned(),
                physical_edge: edge.to_owned(),
                spec_id: crate::stable_id("strip-spec", &[request, domain, uid]),
                lineage: ids(chain, "source_lineage")
                    .into_iter()
                    .map(str::to_owned)
                    .collect(),
            },
        ));
    }
    require(
        rot_eq(
            &[0, 1, 2, 3],
            &ordered.iter().map(|p| p.0).collect::<Vec<_>>(),
        ),
        INVALID,
    )?;
    let sectors = index(dom, "sectors", "chain_use_id")?;
    require(
        set(sectors.keys().copied()) == set(uses.keys().copied()),
        INVALID,
    )?;
    validate_terminals(s, patch_id, domain, &sectors, &uses, &chains)?;
    ordered.sort_by_key(|p| p.0);
    Ok(FieldDomain {
        domain: domain.to_owned(),
        request: request.to_owned(),
        revision: id(&s["source_revision"]).to_owned(),
        face: id(&face["face_id"]).to_owned(),
        material: id(&r["material_policy_id"]).to_owned(),
        edges: array(ordered.into_iter().map(|(_, edge)| Ok(edge)))?,
        frame,
    })
}

fn positions(v: &Value) -> Check<[f64; 3]> {
    array(["x", "y", "z"].map(|key| v[key].as_f64().filter(|v| v.is_finite()).ok_or(WIRE)))
}
fn cross(a: &[Q; 3], b: &[Q; 3]) -> [Q; 3] {
    from_fn(|i| &a[(i + 1) % 3] * &b[(i + 2) % 3] - &a[(i + 2) % 3] * &b[(i + 1) % 3])
}
fn check_normal(v: &Value, n: &[Q; 3]) -> Check<()> {
    let exact = array(
        positions(v)?
            .into_iter()
            .map(|x| Q::from_float(x).ok_or(INVALID)),
    )?;
    require(dot(&exact, n) > Q::zero(), SHAPE)
}
fn check_triangles(
    surf: &Value,
    face: &Value,
    vs: &[&str; 4],
    es: &[&str; 4],
    frame: &FieldFrame,
) -> Check<()> {
    let t = index(surf, "surface_triangles", "triangle_id")?;
    let declared = ids(face, "triangle_ids");
    require(
        t.len() == 2 && declared.len() == 2 && set(declared) == set(t.keys().copied()),
        INVALID,
    )?;
    let normal = cross(
        &sub(&frame.snapped[1], &frame.snapped[0]),
        &sub(&frame.snapped[3], &frame.snapped[0]),
    );
    check_normal(&face["polygon_normal"], &normal)?;
    let mut perimeter = BTreeSet::new();
    let mut diagonal = Vec::new();
    for tri in t.values() {
        require(tri["source_face_id"] == face["face_id"], INVALID)?;
        check_normal(&tri["triangle_normal"], &normal)?;
        let cycle = ids(tri, "vertex_ids");
        let edges = rows(tri, "physical_edge_ids");
        require(
            cycle.len() == 3
                && set(cycle.iter().copied()).len() == 3
                && edges.len() == 3
                && cycle.iter().all(|v| vs.contains(v)),
            INVALID,
        )?;
        for i in 0..3 {
            let a = vs.iter().position(|v| *v == cycle[i]).ok_or(INVALID)?;
            let b = vs
                .iter()
                .position(|v| *v == cycle[(i + 1) % 3])
                .ok_or(INVALID)?;
            if (a + 1) % 4 == b {
                require(id(&edges[i]) == es[a] && perimeter.insert(a), INVALID)?;
            } else {
                require(edges[i].is_null() && (a + 2) % 4 == b, INVALID)?;
                diagonal.push((a, b));
            }
        }
    }
    require(
        perimeter.len() == 4
            && diagonal.len() == 2
            && diagonal[0] == (diagonal[1].1, diagonal[1].0),
        INVALID,
    )
}

fn metric_frame(s: &Value, d: &Value, vid: &[&str; 4], vertices: &Index) -> Check<FieldFrame> {
    let m = one(s, "surface_metric_descriptors")?;
    require(
        m["source_revision"] == s["source_revision"]
            && m["patch_domain_id"] == d["patch_domain_id"],
        INVALID,
    )?;
    require(
        m["frame_selection_law"] == "CANONICAL_SOURCE_VERTEX_BASIS_V1"
            && m["chart_orientation"] == "COORDINATE_CCW_MATCHES_OWNER_PATCH",
        SHAPE,
    )?;
    crate::affine::verify(m, rows(s, "source_vertices"), vid)?;
    let rev = id(&s["source_revision"]);
    let dom = id(&d["patch_domain_id"]);
    let ordered: Vec<_> = set(vid.iter().copied()).into_iter().collect();
    let mut metric_parts = vec![rev, dom, ordered[0]];
    metric_parts.extend(&ordered);
    require(
        id(&m["reference_metric_id"]) == crate::stable_id("reference-metric", &metric_parts)
            && id(&m["planarity_certificate"]["certificate_id"])
                == crate::stable_id("exact-source-plane", &[rev, dom]),
        INVALID,
    )?;
    let origin = exact3(&m["exact_origin"])?;
    let a = exact3(&m["exact_basis_a"])?;
    let b = exact3(&m["exact_basis_b"])?;
    let declared = exact3(&m["planarity_certificate"]["exact_plane_normal"])?;
    let n = cross(&a, &b);
    require(
        declared.iter().all(Q::is_integer)
            && declared
                .iter()
                .find(|x| !x.is_zero())
                .is_some_and(|x| x.is_positive())
            && cross(&n, &declared).iter().all(Q::is_zero),
        INVALID,
    )?;
    let mut gcd = BigInt::zero();
    for coord in &declared {
        let mut next = coord.numer().abs();
        while !next.is_zero() {
            (gcd, next) = (next.clone(), gcd % next);
        }
    }
    require(gcd.is_one(), INVALID)?;
    let coord = index(m, "exact_source_vertex_coordinates", "source_vertex_id")?;
    let chart = array(vid.iter().map(|v| {
        let uv = &coord[v]["domain_coordinate"];
        Ok([rat(&uv["x"])?, rat(&uv["y"])?])
    }))?;
    let snapped =
        from_fn(|i| from_fn(|k| &origin[k] + &a[k] * &chart[i][0] + &b[k] * &chart[i][1]));
    let source = array(vid.iter().map(|v| positions(&vertices[v]["position"])))?;
    let extents = array::<_, 3>((0..3).map(|k| {
        let lo = source
            .iter()
            .map(|v| v[k])
            .reduce(f64::min)
            .ok_or(INVALID)?;
        let hi = source
            .iter()
            .map(|v| v[k])
            .reduce(f64::max)
            .ok_or(INVALID)?;
        Ok(Q::from_float(hi).ok_or(INVALID)? - Q::from_float(lo).ok_or(INVALID)?)
    }))?;
    let extent = extents.into_iter().max().ok_or(INVALID)?;
    let step = verify_grid(&m["grid_certificate"], extent)?;
    let gram = &m["exact_gram_matrix"];
    let squared = rat(&gram["m00"])? + integer(2) * rat(&gram["m01"])?.abs() + rat(&gram["m11"])?;
    let upper = Q::new(
        (squared.numer() * squared.denom()).sqrt() + BigInt::one(),
        squared.denom().clone(),
    );
    let mut scale = 1i64;
    while integer(scale) * &step < upper {
        scale = scale.checked_mul(2).ok_or(SHAPE)?;
    }
    FieldFrame::new(
        chart,
        source,
        snapped,
        scale,
        m["grid_certificate"]["source_scale"].as_i64().ok_or(WIRE)?,
    )
}
fn verify_grid(grid: &Value, extent: Q) -> Check<Q> {
    require(
        grid["snapping_law"] == "SOURCE_ONLY_GRID_SNAP_V1"
            && grid["search_order"] == "FINEST_ADMISSIBLE_FIRST_V1"
            && grid["window_outcome"] == "WINDOW_AVAILABLE"
            && grid["intended_right_corners"] == 0
            && grid["restored_right_corners"] == 0
            && grid["magnitude_bound"] == 25,
        SHAPE,
    )?;
    let scale = grid["source_scale"].as_i64().ok_or(WIRE)?;
    require(scale > 0 && (scale as u64).is_power_of_two(), INVALID)?;
    let step = integer(scale).recip();
    let upper = Q::new(1.into(), 100.into());
    let error = Q::new(7.into(), 1000000.into());
    let lower = &extent * &error * integer(2);
    require(
        step >= lower
            && &step / integer(2) < lower
            && step <= upper
            && rat(&grid["window_step"])? == step
            && rat(&grid["window_lower_bound"])? == lower
            && rat(&grid["window_upper_bound"])? == upper
            && rat(&grid["decal_detail"])? == upper
            && rat(&grid["author_angular_error"])? == error
            && rat(&grid["patch_extent"])? == extent,
        INVALID,
    )?;
    let trial = one(grid, "scale_trials")?;
    require(
        trial["outcome"] == "RELATIONS_RESTORED"
            && trial["restored_right_corners"] == 0
            && trial["scale"] == scale
            && rat(&trial["step"])? == step,
        INVALID,
    )?;
    Ok(step)
}
