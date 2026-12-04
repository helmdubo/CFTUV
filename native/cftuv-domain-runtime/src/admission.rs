use crate::metric::{self, Point};
use crate::wire::*;
use serde_json::Value;
use std::collections::{BTreeMap, BTreeSet};

pub struct Strip {
    pub domain: String,
    pub request: String,
    pub use_id: String,
    pub edge: String,
    pub face: String,
    pub material: String,
    pub spec_id: String,
    pub lineage: Vec<String>,
    pub points: [Point; 4],
}

pub struct RectangleSources {
    pub bottom: Strip,
    pub top: Option<Strip>,
}

pub(super) fn index<'a>(
    v: &'a Value,
    field: &str,
    key: &str,
) -> Check<BTreeMap<&'a str, &'a Value>> {
    let xs = rows(v, field);
    let map: BTreeMap<_, _> = xs.iter().map(|x| (id(&x[key]), x)).collect();
    require(map.len() == xs.len(), WIRE)?;
    Ok(map)
}
pub(super) fn rot_eq<T: Eq>(a: &[T], b: &[T]) -> bool {
    a.len() == b.len() && (0..a.len()).any(|i| (0..a.len()).all(|j| a[(i + j) % a.len()] == b[j]))
}

#[cfg(test)]
thread_local! { pub(crate) static ADMISSION_CALLS:std::cell::Cell<usize>=const{std::cell::Cell::new(0)}; }

pub(super) fn check_capabilities(s: &Value) -> Check<()> {
    let needed = [
        "AUTHORITATIVE_SURFACE_METRIC_V1",
        "BOUNDARY_CONSTRAINT_TARGET_V1",
        "ORIENTED_OWNER_SECTOR_V1",
        "PATCH_DOMAIN_V1",
        "PATCH_SURFACE_IR_V1",
        "PHYSICAL_CHAIN_DIRECTED_USES_V1",
        "PHYSICAL_EDGE_TABLE_V1",
        "REFLEX_ANGLE_CERTIFICATE_V1",
        "RELATION_LINEAGE_V1",
        "TERMINAL_RELATION_V1",
        "TYPED_JUNCTION_ROUTE_TOPOLOGY_V1",
    ];
    if s["surface_ir"]["payload_mode"] == "FULL_HOST_SURFACE" {
        for capability in [
            "AUTHORITATIVE_SURFACE_METRIC_V1",
            "PHYSICAL_EDGE_TABLE_V1",
            "BOUNDARY_CONSTRAINT_TARGET_V1",
            "TYPED_JUNCTION_ROUTE_TOPOLOGY_V1",
            "TERMINAL_RELATION_V1",
        ] {
            require(
                rows(s, "analysis_capabilities")
                    .iter()
                    .any(|given| given == capability),
                INVALID,
            )?;
        }
    }
    require(
        rows(s, "analysis_capabilities").len() == needed.len()
            && set(rows(s, "analysis_capabilities")
                .iter()
                .filter_map(Value::as_str))
                == set(needed),
        SHAPE,
    )?;
    Ok(())
}

pub fn admit(s: &Value, r: &Value) -> Check<RectangleSources> {
    #[cfg(test)]
    ADMISSION_CALLS.with(|count| count.set(count.get() + 1));
    let selected = ids(r, "selected_chain_use_ids");
    require(
        matches!(selected.len(), 1 | 2) && set(selected.iter().copied()).len() == selected.len(),
        SHAPE,
    )?;
    let mut source_by_side = BTreeMap::new();
    require(
        s["schema_version"] == "cftuv.envelope.analysis_snapshot.v1"
            && r["schema_version"] == "cftuv.envelope.decal_request.v1",
        INVALID,
    )?;
    check_capabilities(s)?;
    let domain = one(s, "patch_domains")?;
    let patch = one(s, "patches")?;
    let domain_id = id(&domain["patch_domain_id"]);
    let patch_id = id(&patch["patch_id"]);
    let surface = &s["surface_ir"];
    require(
        surface["source_revision"] == s["source_revision"]
            && surface["schema_version"] == "cftuv.envelope.patch_surface_ir.v1",
        INVALID,
    )?;
    let face = one(surface, "source_faces")?;
    require(
        domain["surface_regime"] == "PLANAR"
            && patch["surface_regime"] == "PLANAR"
            && patch["shape_class"] == "MIX"
            && id(&domain["owner_patch_id"]) == patch_id
            && id(&face["patch_id"]) == patch_id
            && surface["payload_mode"] == "FULL_HOST_SURFACE",
        SHAPE,
    )?;
    require(
        rows(patch, "context_tags").iter().all(|v| v == "FLOOR"),
        SHAPE,
    )?;
    let uses = index(s, "chain_uses", "chain_use_id")?;
    let chains = index(s, "physical_chains", "physical_chain_id")?;
    let vertices = index(s, "source_vertices", "vertex_id")?;
    let edges = index(surface, "source_edges", "edge_id")?;
    let ordered_v = ids(face, "vertex_cycle");
    let ordered_e = ids(face, "edge_cycle");
    require(
        [
            uses.len(),
            chains.len(),
            vertices.len(),
            edges.len(),
            ordered_v.len(),
            ordered_e.len(),
        ]
        .iter()
        .all(|n| *n == 4)
            && set(ordered_v.iter().copied()) == set(vertices.keys().copied())
            && set(ordered_e.iter().copied()) == set(edges.keys().copied())
            && ids(surface, "source_vertex_ids").len() == 4
            && set(ids(surface, "source_vertex_ids")) == set(vertices.keys().copied()),
        SHAPE,
    )?;
    let mut points = [[0; 3]; 4];
    for (i, v) in ordered_v.iter().enumerate() {
        points[i] = metric::point(&vertices[v]["position"])?;
    }
    let [[x, y, z], [end_x, y1, z1], [x2, far_y, z2], [x3, y3, z3]] = points;
    require(
        end_x > x
            && far_y > y
            && [z1, z2, z3] == [z; 3]
            && [y1, x2, x3, y3] == [y, end_x, x, far_y]
            && metric::point(&face["polygon_normal"])? == [0, 0, 1],
        SHAPE,
    )?;
    metric::validate(s, domain, &ordered_v, &points)?;
    for i in 0..4 {
        let e = edges[ordered_e[i]];
        require(
            set([id(&e["vertex_a_id"]), id(&e["vertex_b_id"])])
                == set([ordered_v[i], ordered_v[(i + 1) % 4]]),
            WIRE,
        )?;
    }
    let tris = index(surface, "surface_triangles", "triangle_id")?;
    require(
        tris.len() == 2
            && ids(face, "triangle_ids").len() == 2
            && set(ids(face, "triangle_ids")) == set(tris.keys().copied()),
        WIRE,
    )?;
    let mut triangle_rings = BTreeSet::new();
    for tri in tris.values() {
        let tv = ids(tri, "vertex_ids");
        let te = rows(tri, "physical_edge_ids");
        require(
            id(&tri["source_face_id"]) == id(&face["face_id"])
                && tv.len() == 3
                && te.len() == 3
                && metric::point(&tri["triangle_normal"])? == [0, 0, 1],
            WIRE,
        )?;
        let expected = [
            [ordered_v[0], ordered_v[1], ordered_v[2]],
            [ordered_v[0], ordered_v[2], ordered_v[3]],
        ];
        let slot = expected.iter().position(|v| rot_eq(v, &tv)).ok_or(SHAPE)?;
        require(triangle_rings.insert(slot), WIRE)?;
        for i in 0..3 {
            let edge = (0..4)
                .find(|&j| tv[i] == ordered_v[j] && tv[(i + 1) % 3] == ordered_v[(j + 1) % 4]);
            require(
                edge.map(|j| ordered_e[j]) == te[i].as_object().map(|_| id(&te[i])),
                WIRE,
            )?;
        }
    }
    let boundary = one(s, "boundary_loops")?;
    let loop_id = id(&boundary["boundary_loop_id"]);
    let loop_uses = ids(boundary, "ordered_chain_use_ids");
    require(
        boundary["kind"] == "OUTER"
            && id(&boundary["patch_domain_id"]) == domain_id
            && loop_uses.len() == 4
            && set(loop_uses.iter().copied()) == set(uses.keys().copied()),
        SHAPE,
    )?;
    let mut cycle_edges = Vec::new();
    let mut visited = BTreeSet::new();
    let constraints = index(s, "boundary_constraints", "boundary_constraint_id")?;
    require(
        ids(domain, "boundary_constraint_ids").len() == constraints.len()
            && set(ids(domain, "boundary_constraint_ids")) == set(constraints.keys().copied()),
        WIRE,
    )?;
    for uid in &loop_uses {
        let u = uses[uid];
        let cid = id(&u["physical_chain_id"]);
        let chain = chains.get(cid).ok_or(WIRE)?;
        let roles = rows(u, "roles");
        let allowed = [
            "DECAL_SOURCE",
            "DOMAIN_BOUNDARY",
            "TOPOLOGICAL_BOUNDARY_USE",
        ];
        require(
            id(&u["owner_patch_id"]) == patch_id
                && id(&u["patch_domain_id"]) == domain_id
                && id(&u["boundary_loop_id"]) == loop_id
                && roles.contains(&Value::from("DOMAIN_BOUNDARY"))
                && roles.contains(&Value::from("TOPOLOGICAL_BOUNDARY_USE"))
                && roles
                    .iter()
                    .all(|v| v.as_str().is_some_and(|s| allowed.contains(&s)))
                && set(roles.iter().filter_map(Value::as_str)).len() == roles.len()
                && visited.insert(cid)
                && chain["is_closed"] == false
                && chain["kind"] == "PHYSICAL_DECAL_SOURCE",
            SHAPE,
        )?;
        let locus = &u["launch_locus"];
        let c = constraints
            .get(id(&locus["boundary_constraint_id"]))
            .ok_or(WIRE)?;
        require(
            locus["direction"] == "OWNER_INTERIOR"
                && locus["source_support_non_blocking"] == true
                && c["constraint_kind"] == "SOURCE_LAUNCH_BOUNDARY"
                && id(&c["originating_chain_use_id"]) == *uid,
            WIRE,
        )?;
        let edge = id(one(chain, "ordered_physical_edge_ids")?);
        let i = ordered_e.iter().position(|e| *e == edge).ok_or(WIRE)?;
        let mut pv = ids(chain, "ordered_source_vertex_ids");
        match u["orientation"].as_str() {
            Some("A_START_TO_END") => {}
            Some("B_START_TO_END") => pv.reverse(),
            _ => return Err(SHAPE),
        }
        require(pv == [ordered_v[i], ordered_v[(i + 1) % 4]], WIRE)?;
        if selected.contains(uid) {
            require(
                matches!(i, 0 | 2) && u["orientation"] == "A_START_TO_END",
                SHAPE,
            )?;
            source_by_side.insert(i, *uid);
        }
        cycle_edges.push(edge);
    }
    require(rot_eq(&ordered_e, &cycle_edges), WIRE)?;
    validate_constraints(domain_id, loop_id, &constraints, &edges, &uses)?;
    let sectors = index(domain, "sectors", "chain_use_id")?;
    validate_terminals(s, patch_id, domain_id, &sectors, &uses, &chains)?;
    require(selected.iter().all(|uid| sectors.contains_key(uid)), SHAPE)?;
    // The execution unit remains the entire domain. Presence of the second source
    // changes the ownership problem before any region is materialized.
    let source = |side: usize| -> Check<Strip> {
        let use_id = *source_by_side.get(&side).ok_or(SHAPE)?;
        let chain = chains[id(&uses[use_id]["physical_chain_id"])];
        Ok(Strip {
            domain: domain_id.to_owned(),
            request: id(&r["decal_request_id"]).to_owned(),
            material: id(&r["material_policy_id"]).to_owned(),
            spec_id: crate::stable_id(
                "strip-spec",
                &[id(&r["decal_request_id"]), domain_id, use_id],
            ),
            use_id: use_id.to_owned(),
            edge: ordered_e[side].to_owned(),
            face: id(&face["face_id"]).to_owned(),
            lineage: ids(chain, "source_lineage")
                .into_iter()
                .map(str::to_owned)
                .collect(),
            points,
        })
    };
    let bottom = source(0)?;
    let top = if selected.len() == 2 {
        Some(source(2)?)
    } else {
        None
    };
    Ok(RectangleSources { bottom, top })
}

pub(super) fn validate_constraints(
    domain: &str,
    loop_id: &str,
    constraints: &BTreeMap<&str, &Value>,
    edges: &BTreeMap<&str, &Value>,
    uses: &BTreeMap<&str, &Value>,
) -> Check<()> {
    let mut barrier = BTreeSet::new();
    let mut launches = BTreeSet::new();
    let mut loops = 0;
    for (key, c) in constraints {
        require(
            id(&c["patch_domain_id"]) == domain && c["blocks_originating_seed"] == false,
            WIRE,
        )?;
        let target = &c["target"];
        match c["constraint_kind"].as_str() {
            Some("TOPOLOGICAL_BOUNDARY_USE") => {
                require(
                    id(&target["boundary_loop_id"]) == loop_id
                        && c["originating_chain_use_id"].is_null()
                        && c["blocks_other_fronts"] == false,
                    WIRE,
                )?;
                loops += 1;
            }
            Some("SOURCE_LAUNCH_BOUNDARY") => {
                let uid = id(&target["chain_use_id"]);
                let u = uses.get(uid).ok_or(WIRE)?;
                require(
                    id(&u["launch_locus"]["boundary_constraint_id"]) == *key
                        && id(&c["originating_chain_use_id"]) == uid
                        && c["blocks_other_fronts"] == true
                        && launches.insert(uid),
                    WIRE,
                )?;
            }
            Some("PHYSICAL_DOMAIN_BARRIER") => {
                let e = id(one(target, "ordered_physical_edge_ids")?);
                require(
                    edges.contains_key(e)
                        && target["is_closed"] == false
                        && c["originating_chain_use_id"].is_null()
                        && c["blocks_other_fronts"] == true
                        && barrier.insert(e),
                    WIRE,
                )?;
            }
            _ => return Err(SHAPE),
        }
    }
    require(
        loops == 1 && launches.len() == 4 && (barrier.is_empty() || barrier.len() == 4),
        WIRE,
    )
}
pub(super) fn validate_terminals(
    s: &Value,
    patch: &str,
    domain: &str,
    sectors: &BTreeMap<&str, &Value>,
    uses: &BTreeMap<&str, &Value>,
    chains: &BTreeMap<&str, &Value>,
) -> Check<()> {
    let mut sector_ids = BTreeSet::new();
    for (uid, sector) in sectors {
        require(
            uses.contains_key(uid)
                && sector["analysis_proven"] == true
                && sector_ids.insert(id(&sector["owner_sector_id"]))
                && matches!(
                    id(&sector["multiplicity_reason"]),
                    "owner-sector" | "HOST_BOUNDARY_CHAIN_OWNER_INTERIOR_V1"
                ),
            SHAPE,
        )?;
    }
    let terminals = index(s, "terminal_relations", "terminal_relation_id").map_err(|_| INVALID)?;
    let mut ends = BTreeSet::new();
    for t in terminals.values() {
        let uid = id(&t["chain_use_id"]);
        let sector = sectors.get(uid).ok_or(INVALID)?;
        let c = chains[id(&uses[uid]["physical_chain_id"])];
        let pv = ids(c, "ordered_source_vertex_ids");
        let part = match t["endpoint_role"].as_str() {
            Some("START") => 0,
            Some("END") => 1,
            _ => return Err(SHAPE),
        };
        require(
            t["relation_kind"] == "PHYSICAL_CHAIN_ENDPOINT"
                && id(&t["source_vertex_id"]) == pv[part]
                && id(&t["owner_patch_id"]) == patch
                && id(&t["patch_domain_id"]) == domain
                && t["owner_sector_id"] == sector["owner_sector_id"]
                && ends.insert((uid, part)),
            WIRE,
        )?;
    }
    require(ends.len() == 2 * sectors.len(), SHAPE)
}
