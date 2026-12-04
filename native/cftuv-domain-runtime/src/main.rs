mod admission;
mod affine;
mod field;
mod field_admit;
mod field_output;
mod metric;
mod opposed;
mod session;
mod wire;

use cftuv_unfold::{unfold, UnfoldInput};
use num_rational::BigRational;
use num_traits::ToPrimitive;
use serde_json::{json, Value};
use sha2::{Digest, Sha256};
use std::io::{self, Read, Write};
use wire::{require, Check, SHAPE, WIRE};

const TRI: &str = "TRIANGLES_V1";
const SILHOUETTE: &str = "SILHOUETTE_TOPOLOGY_V1";

fn stable_id(kind: &str, parts: &[&str]) -> String {
    let mut hasher = Sha256::new();
    hasher.update(kind.as_bytes());
    for part in parts {
        hasher.update([0x1f]);
        hasher.update(part.as_bytes());
    }
    let digest = format!("{:x}", hasher.finalize());
    format!("{kind}:{}", &digest[..24])
}
fn policies(r: &Value) -> Check<()> {
    for (key, value) in [
        ("angular_profile_family_id", "LINEAR_REFLEX_EQUAL_V1"),
        (
            "angular_profile_selection_policy_id",
            "MIN_K_FOR_MAX_SUBTURN_V1",
        ),
        ("boundary_policy_id", "BOUNDARY_LIMITED_PROPAGATION"),
        ("cap_policy_id", "PHYSICAL_TERMINAL_LINEAR_CLOSURE_V1"),
        ("interaction_policy_id", "INTRAPATCH_POLICY_B_V1"),
        ("metric_space", "SOURCE_LOCAL_INTRINSIC"),
        ("ownership_policy_id", "TOTAL_DISJOINT_RESOLVED_COVERAGE_V1"),
        ("max_subturn_parameter_id", "LINEAR_REFLEX_MAX_SUBTURN_V1"),
        (
            "max_subturn_value_id",
            "LINEAR_REFLEX_MAX_SUBTURN_60_DEGREES_V1",
        ),
    ] {
        require(r[key] == value, "DOMAIN_REQUEST_POLICY_UNSUPPORTED")?;
    }
    require(
        r["max_subturn_exact_value"]["symbol"] == "PI_OVER_3"
            && r["requested_alpha"]["metric_space"] == r["metric_space"],
        WIRE,
    )
}
fn input_refusal() -> Value {
    json!({"status":"REFUSED","stage":"compile","outcome":wire::INVALID})
}
enum DomainSources {
    AxisPair(Box<admission::RectangleSources>),
    Perimeter(Box<field::FieldDomain>),
}
struct PreparedDomain {
    sources: DomainSources,
    revision: String,
}
impl PreparedDomain {
    fn prepare(s: &Value, r: &Value) -> Check<(Self, BigRational)> {
        wire::validate(s, "AnalysisSnapshotV1")?;
        wire::validate(r, "DecalRequestV1")?;
        policies(r)?;
        require(
            !wire::ids(r, "selected_chain_use_ids").is_empty(),
            wire::INVALID,
        )?;
        let vertex_ids = wire::set(
            wire::rows(s, "source_vertices")
                .iter()
                .map(|v| wire::id(&v["vertex_id"])),
        );
        require(
            wire::rows(s, "terminal_relations")
                .iter()
                .all(|t| vertex_ids.contains(wire::id(&t["source_vertex_id"]))),
            wire::INVALID,
        )?;
        let domain = Self {
            sources: if wire::rows(r, "selected_chain_use_ids").len() == 4 {
                DomainSources::Perimeter(Box::new(field_admit::admit(s, r)?))
            } else {
                DomainSources::AxisPair(Box::new(admission::admit(s, r)?))
            },
            revision: wire::id(&s["source_revision"]).to_owned(),
        };
        let width = domain.parse_width(r["requested_alpha"]["value"].as_str().ok_or(WIRE)?)?;
        match wire::id(&r["uv_policy_id"]) {
            "UV_DIRECT_STRIP_V1" => {}
            "ENVELOPE_DEBUG_NO_UV_V1" => return Err("UV_POLICY_UNSUPPORTED"),
            _ => return Err("DOMAIN_REQUEST_POLICY_UNSUPPORTED"),
        }
        Ok((domain, width))
    }
    fn identity(&self) -> (&str, &str) {
        match &self.sources {
            DomainSources::AxisPair(pair) => (&pair.bottom.request, &pair.bottom.domain),
            DomainSources::Perimeter(field) => (&field.request, &field.domain),
        }
    }
    fn parse_width(&self, text: &str) -> Check<BigRational> {
        let width = metric::decimal(text)?;
        match &self.sources {
            DomainSources::Perimeter(field) => field.check_width(&width)?,
            DomainSources::AxisPair(pair) => {
                let corners = &pair.bottom.points;
                require(
                    metric::strictly_inside(&width, corners[3][1] - corners[0][1]),
                    "WIDTH_REQUIRES_BOUNDARY_EVENT",
                )?;
            }
        }
        Ok(width)
    }
    fn materialize(&self, width: BigRational, topology: &str) -> Check<Value> {
        match &self.sources {
            DomainSources::Perimeter(field) => field.materialize(&width, topology),
            DomainSources::AxisPair(pair) => match &pair.top {
                None => emit(&pair.bottom, width, topology, &self.revision),
                Some(top) => opposed::emit([&pair.bottom, top], width, topology, &self.revision),
            },
        }
    }
}
fn checked_topology(topology: &str) -> Check<()> {
    require(
        matches!(topology, TRI | SILHOUETTE),
        "DOMAIN_TOPOLOGY_POLICY_UNSUPPORTED",
    )
}
fn failure(reason: &str) -> Value {
    match reason {
        wire::INVALID => input_refusal(),
        "UV_POLICY_UNSUPPORTED" => {
            json!({"status":"REFUSED","stage":"materialize","outcome":reason})
        }
        _ => json!({"status":"UNSUPPORTED","stage":"admission","outcome":reason}),
    }
}
fn evaluate(data: &Value, topology: &str) -> Check<Value> {
    require(
        data.as_object().is_some_and(|map| {
            map.len() == 2 && map.contains_key("snapshot") && map.contains_key("request")
        }),
        WIRE,
    )?;
    checked_topology(topology)?;
    match PreparedDomain::prepare(&data["snapshot"], &data["request"]) {
        Ok((domain, width)) => domain.materialize(width, topology),
        Err(reason @ (wire::INVALID | "UV_POLICY_UNSUPPORTED")) => Ok(failure(reason)),
        Err(reason) => Err(reason),
    }
}

fn emit(
    strip: &admission::Strip,
    width: BigRational,
    topology: &str,
    revision: &str,
) -> Check<Value> {
    let [[x, y, z], [right, _, _], _, [_, top, _]] = strip.points;
    let length = right - x;
    let ratio = &width / metric::integer(top - y);
    let chart_y = ratio.to_f64().ok_or(SHAPE)?;
    let chart_end = (metric::integer(1) - &ratio).to_f64().ok_or(SHAPE)?;
    let alpha = metric::binary(&width)?;
    let rim_station = metric::station_decimal(&width)?;
    let lifted = metric::binary(&(metric::integer(y) + &width))?;
    let positions = [
        [x as f64, lifted, z as f64],
        [x as f64, y as f64, z as f64],
        [right as f64, y as f64, z as f64],
        [right as f64, lifted, z as f64],
    ];
    let s = [0., 0., length as f64, length as f64];
    let r = [alpha, 0., 0., alpha];
    let triangles = [[0, 1, 2], [2, 3, 0]];
    let input = UnfoldInput {
        positions: positions.iter().flatten().copied().collect(),
        chart: vec![-chart_y, chart_y, 0., 0., 1., 0., chart_end, chart_y],
        r: r.to_vec(),
        s: s.to_vec(),
        source: vec![false, true, true, false],
        ring_starts: vec![0, 3, 6],
        corners: triangles.concat(),
        corner_station: triangles.iter().flatten().map(|&i| s[i]).collect(),
        hold_source: true,
        iterations: 5,
        guard_rounds: 4,
    };
    let solved = unfold(&input).map_err(|_| "DIRECT_STRIP_UV_SOLVE_FAILED")?;
    let uv: Vec<[f64; 2]> = solved
        .u
        .iter()
        .zip(r)
        .map(|(u, r)| [u / alpha, r / alpha])
        .collect();
    require(
        uv.iter().flatten().all(|v| v.is_finite()),
        "DIRECT_STRIP_UV_SOLVE_FAILED",
    )?;
    let claim = format!(
        "claim:{}",
        stable_id(
            "envelope-instance",
            &[&strip.spec_id, &metric::alpha_expression(&width)]
        )
    );
    let lineage = wire::set(
        strip
            .lineage
            .iter()
            .map(String::as_str)
            .chain(std::iter::once(claim.as_str())),
    );
    // The opening and rim run in opposite directions around the same strip.
    let bounds = [
        ("WALL", 0, 1),
        ("SOURCE", 1, 2),
        ("WALL", 2, 3),
        ("RIM", 3, 0),
    ];
    let boundaries: Vec<_> = bounds
        .map(|(kind, a, b)| json!({"kind":kind,"points":[positions[a],positions[b]]}))
        .into();
    let face_rings: Vec<Vec<usize>> = if topology == TRI {
        triangles.iter().map(|f| f.to_vec()).collect()
    } else {
        vec![vec![1, 2, 3, 0]]
    };
    let faces:Vec<_>=face_rings.iter().map(|ring|{
        let corners:Vec<_>=ring.iter().map(|&i|json!({"position":positions[i],"uv":uv[i],"s":s[i].to_string(),"r":if r[i]==0.0 {"0"}else{rim_station.as_str()}})).collect();
        json!({"corners":corners,"region_id":"region:0","owner_id":"claim:0","material_id":strip.material,
            "source_face_ids":[strip.face],"physical_edge_ids":[strip.edge],"chain_use_ids":[strip.use_id],"lineage_ids":lineage})
    }).collect();
    let loop_uvs: Vec<Vec<_>> = face_rings
        .iter()
        .map(|f| f.iter().map(|&i| uv[i]).collect())
        .collect();
    let mesh = json!({"positions":positions,"faces":face_rings,"uvs":loop_uvs,"seam_edges":[]});
    Ok(
        json!({"source_revision":revision,"mesh":mesh,"status":"EXACT","domain_id":strip.domain,"request_id":strip.request,"topology_law":topology,"faces":faces,"boundaries":boundaries}),
    )
}
const INPUT_LIMIT: u64 = 1024 * 1024;
fn run() -> Check<()> {
    let args: Vec<_> = std::env::args().skip(1).collect();
    let (persistent, topology) = match &args[..] {
        [] => (false, SILHOUETTE),
        [flag] if flag == "--session" => (true, SILHOUETTE),
        [flag, val] if flag == "--topology" => (false, val.as_str()),
        [session, flag, val] if session == "--session" && flag == "--topology" => {
            (true, val.as_str())
        }
        [flag, val, session] if session == "--session" && flag == "--topology" => {
            (true, val.as_str())
        }
        _ => return Err("DOMAIN_INVOCATION_UNSUPPORTED"),
    };
    checked_topology(topology)?;
    if persistent {
        return session::serve(io::stdin().lock(), io::stdout().lock(), topology)
            .map_err(|_| "DOMAIN_SESSION_IO_FAILED");
    }
    let mut bytes = Vec::new();
    io::stdin()
        .take(INPUT_LIMIT + 1)
        .read_to_end(&mut bytes)
        .map_err(|_| WIRE)?;
    require(
        bytes.len() <= INPUT_LIMIT as usize,
        "DOMAIN_INPUT_TOO_LARGE",
    )?;
    let output = evaluate(&wire::parse(&bytes)?, topology)?;
    writeln!(io::stdout().lock(), "{output}").map_err(|_| "DOMAIN_OUTPUT_FAILED")
}
fn main() {
    if let Err(reason) = run() {
        let _ = writeln!(io::stdout().lock(), "{}", failure(reason));
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn fixture() -> Value {
        serde_json::from_str(include_str!(
            "../../../tools/binary_kernel_oracle/fixtures/host_straight.json"
        ))
        .unwrap()
    }
    #[test]
    fn domain_solves_both_requested_topologies() {
        let data = fixture();
        let one = evaluate(&data, SILHOUETTE).unwrap();
        let two = evaluate(&data, TRI).unwrap();
        assert_eq!(one["faces"].as_array().unwrap().len(), 1);
        assert_eq!(two["faces"].as_array().unwrap().len(), 2);
        assert_eq!(one["mesh"]["positions"], two["mesh"]["positions"]);
        assert_eq!(one["boundaries"], two["boundaries"]);
        assert_eq!(one["faces"][0]["corners"][2]["uv"][0], 8.000000000000002);
    }
    #[test]
    fn opposed_sources_are_a_joint_problem() {
        let cases = [
            (
                include_str!(
                    "../../../tools/binary_kernel_oracle/fixtures/host_opposed_before.json"
                ),
                8,
                0,
            ),
            (
                include_str!("../../../tools/binary_kernel_oracle/fixtures/host_opposed_at.json"),
                6,
                1,
            ),
            (
                include_str!(
                    "../../../tools/binary_kernel_oracle/fixtures/host_opposed_after.json"
                ),
                6,
                1,
            ),
        ];
        for (raw, vertices, seams) in cases {
            let mut data: Value = serde_json::from_str(raw).unwrap();
            let result = evaluate(&data, SILHOUETTE).unwrap();
            assert_eq!(
                result["mesh"]["positions"].as_array().unwrap().len(),
                vertices
            );
            assert_eq!(
                result["mesh"]["seam_edges"].as_array().unwrap().len(),
                seams
            );
            data["request"]["selected_chain_use_ids"]
                .as_array_mut()
                .unwrap()
                .reverse();
            assert_eq!(evaluate(&data, SILHOUETTE).unwrap(), result);
        }
    }
    #[test]
    fn adjacent_edges_decline_joint_evaluation() {
        let mut data = fixture();
        let ring = data["snapshot"]["boundary_loops"][0]["ordered_chain_use_ids"].clone();
        data["request"]["selected_chain_use_ids"] = json!([ring[0], ring[1]]);
        assert_eq!(evaluate(&data, TRI), Err(SHAPE));
    }
    #[test]
    fn incomplete_or_contradictory_facts_never_emit_geometry() {
        for (path,value) in [
            ("/request/schema_version",json!("v999")),
            ("/snapshot/surface_ir/source_revision/value",json!("mismatch")),
            ("/snapshot/surface_metric_descriptors/0/exact_gram_matrix/m00/numerator",json!(63)),
            ("/snapshot/surface_metric_descriptors/0/exact_inverse_gram_matrix/m00/numerator",json!(7)),
            ("/snapshot/surface_metric_descriptors/0/reference_metric_id/value",json!("stale")),
            ("/snapshot/surface_metric_descriptors/0/planarity_certificate/patch_domain_id/value",json!("missing")),
        ]{
            let mut data=fixture();
            *data.pointer_mut(path).unwrap()=value;
            assert_eq!(evaluate(&data,TRI).unwrap(),input_refusal(),"{path}");
        }
        for (path, value) in [
            (
                "/snapshot/surface_ir/source_faces/0/edge_cycle/0/value",
                json!("unknown edge"),
            ),
            ("/snapshot/boundary_loops/0/kind", json!("HOLE")),
            (
                "/snapshot/boundary_constraints/0/blocks_other_fronts",
                json!(true),
            ),
            ("/request/requested_alpha/value", json!("4")),
            ("/request/cap_policy_id", json!("UNKNOWN")),
        ] {
            let mut data = fixture();
            *data.pointer_mut(path).unwrap() = value;
            assert!(evaluate(&data, TRI).is_err(), "{path}");
        }
        let mut data = fixture();
        data["snapshot"]["terminal_relations"][0]["source_vertex_id"]["value"] = json!("missing");
        assert_eq!(
            evaluate(&data, TRI).unwrap(),
            json!({"status":"REFUSED","stage":"compile","outcome":"REFERENCE_INPUT_CONTRACT_INVALID"})
        );
    }
    #[test]
    fn declared_references_and_full_surface_capabilities_are_required() {
        let mut samples = [fixture(), fixture(), fixture(), fixture()];
        samples[0]["snapshot"]["surface_metric_descriptors"][0]["planarity_certificate"]
            ["source_vertex_ids"]
            .as_array_mut()
            .unwrap()
            .pop();
        samples[1]["snapshot"]["terminal_relations"][1]["terminal_relation_id"] =
            samples[1]["snapshot"]["terminal_relations"][0]["terminal_relation_id"].clone();
        samples[2]["snapshot"]["patch_domains"][0]["sectors"]
            .as_array_mut()
            .unwrap()
            .remove(0);
        samples[3]["snapshot"]["analysis_capabilities"]
            .as_array_mut()
            .unwrap()
            .retain(|x| x != "AUTHORITATIVE_SURFACE_METRIC_V1");
        for data in samples {
            assert_eq!(evaluate(&data, TRI).unwrap(), input_refusal());
        }
    }
    #[test]
    fn rim_station_keeps_the_exact_decimal() {
        let text = "0.058868885040283203125";
        let mut data = fixture();
        data["request"]["requested_alpha"]["value"] = json!(text);
        assert_eq!(
            evaluate(&data, TRI).unwrap()["faces"][0]["corners"][0]["r"],
            text
        );
    }
    #[test]
    fn incoming_plans_and_duplicate_keys_are_rejected() {
        let mut data = fixture();
        data["snapshot"]["coverage"] = json!([]);
        assert_eq!(evaluate(&data, TRI), Err(WIRE));
        assert_eq!(wire::parse(br#"{"snapshot":{"x":1,"x":1}}"#), Err(WIRE));
    }
}
