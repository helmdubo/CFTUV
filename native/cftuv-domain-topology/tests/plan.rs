use cftuv_domain_topology::compile_json;
use serde_json::{json, Value};

fn facts() -> Value {
    json!({
        "request":"r", "domain":"A", "selected":["z","b","a"],
        "domains":{
            "A":{"owner":"p","sectors":[["a","sa"],["z","sz"]]},
            "B":{"owner":"q","sectors":[["b","sb"]]}
        },
        "uses":{
            "a":{"chain":"alpha","domain":"A","orientation":"B_START_TO_END","launch":"la"},
            "z":{"chain":"omega","domain":"A","orientation":"A_START_TO_END","launch":"lz"},
            "b":{"chain":"beta","domain":"B","orientation":"A_START_TO_END","launch":"lb"}
        },
        "chains":{
            "alpha":{"vertices":["v0","v1","v2"],"edges":["e0","e1"],"lineage":["p0"],"closed":false},
            "omega":{"vertices":["v2","v3"],"edges":["e2"],"lineage":["p1"],"closed":false},
            "beta":{"vertices":["v2","v4"],"edges":["e3"],"lineage":["p2"],"closed":false}
        },
        "corners":[{"id":"corner","sector":"angle","vertex":"v2"}],
        "angular_sectors":{"angle":{"domain":"A","uses":["z","a"]}},
        "junctions":[{
            "id":"joint","vertex":"v2","kind":"CROSS_PATCH","anchor":"anchor",
            "route_kind":"X","route_pairs":["route2","route1"],"uses":["a","b","z"]
        }],
        "terminals":[
            {"id":"correct","domain":"A","use_id":"a","vertex":"v0"},
            {"id":"wrong domain","domain":"B","use_id":"a","vertex":"v0"}
        ]
    })
}

fn compile(facts: &Value) -> Value {
    let result = compile_json(&serde_json::to_vec(facts).unwrap()).unwrap();
    serde_json::from_slice(&result).unwrap()
}

#[test]
fn mixed_sources_bind_relations_once_in_each_domain() {
    let mut input = facts();
    let plan = compile(&input);
    assert_eq!(plan["outcome"], "EXACT");
    assert_eq!(plan["front_error"], Value::Null);
    assert_eq!(plan["junction_error"], Value::Null);
    assert_eq!(plan["owner"], "p");
    let (first, second) = (&plan["fronts"][0], &plan["fronts"][1]);
    assert_eq!(first["use_id"], "a");
    assert_eq!(second["use_id"], "z");
    assert_eq!(first["seed"], "front-seed:d82f03328bf70d9ad50457dc");
    let corner = &plan["corners"][0];
    assert_eq!(corner["uses"], json!(["z", "a"]));
    assert_eq!(
        corner["components"],
        json!([second["component"], first["component"]])
    );
    let j = &plan["junctions"][0];
    assert_eq!(j["uses"], json!(["a", "z"]));
    assert_eq!(j["lineage"], json!(["p0", "p1"]));
    assert_eq!(j["edges"], json!(["e0", "e1", "e2"]));
    assert_eq!(j["anchor"], "anchor");
    assert_eq!(j["projection_role"], "PER_PATCH_PROJECTION");
    assert_eq!(j["route_pairs"], json!(["route1", "route2"]));
    // Reverse traversal of alpha puts its physical v0 cap at END.
    let caps = plan["caps"].as_array().unwrap();
    assert_eq!(caps.len(), 2);
    assert_eq!(caps[0]["vertex"], "v0");
    assert_eq!(caps[0]["role"], "END");
    assert_eq!(caps[0]["terminal"], "correct");
    assert_eq!(caps[0]["strip"], first["strip"]);
    assert_eq!(caps[1]["vertex"], "v3");
    let interfaces = first["interfaces"].as_array().unwrap();
    assert_eq!(interfaces.len(), 3);
    assert!(interfaces.contains(&j["spec"]));
    assert!(interfaces.contains(&corner["spec"]));
    assert!(interfaces.contains(&caps[0]["spec"]));
    input["domain"] = json!("B");
    let neighbor = compile(&input);
    assert_eq!(neighbor["fronts"].as_array().unwrap().len(), 1);
    assert_eq!(neighbor["owner"], "q");
    assert_eq!(neighbor["corners"], json!([]));
    let other = &neighbor["junctions"][0];
    assert_eq!(other["uses"], json!(["b"]));
    assert_eq!(other["lineage"], json!(["p2"]));
    assert_eq!(other["anchor"], j["anchor"]);
    assert_ne!(other["projection"], j["projection"]);
}

#[test]
fn distinguishes_request_selection_from_post_geometry_and_post_angular_diagnostics() {
    let mut input = facts();
    input["domain"] = Value::Null;
    assert_eq!(
        compile(&input),
        json!({
            "outcome":"REFERENCE_PATCH_DOMAIN_SELECTION_REQUIRED",
            "detail":"request spans multiple PatchDomains; select one explicit plan key"
        })
    );
    input["selected"] = json!(["a", "z"]);
    input["junctions"][0]["route_kind"] = json!("UNAVAILABLE");
    input["domains"]["A"]["sectors"] = json!([["z", "sz"]]);
    let missing = compile(&input);
    assert_eq!(missing["outcome"], "EXACT");
    assert_eq!(missing["domain"], "A");
    assert_eq!(
        missing["front_error"],
        json!({
            "outcome":"PLANAR_OWNER_INTERIOR_DIRECTION_REQUIRED",
            "detail":"ChainUse a has no analysis-proven owner sector"
        })
    );
    assert_eq!(missing["junction_error"], Value::Null);
    input["domains"]["A"]["sectors"] = json!([["a", "sa"], ["a", "extra"], ["z", "sz"]]);
    assert_eq!(
        compile(&input)["front_error"]["outcome"],
        "REFERENCE_MULTISECTOR_CHAIN_USE_UNSUPPORTED"
    );
    input["domains"]["A"]["sectors"] = json!([["a", "sa"], ["z", "sz"]]);
    let unavailable = compile(&input);
    assert_eq!(unavailable["corners"][0]["id"], "corner");
    assert_eq!(
        unavailable["junction_error"],
        json!({
            "outcome":"JUNCTION_ROUTE_PAIRING_REQUIRED",
            "detail":"JunctionRelation joint lacks declared route topology"
        })
    );
    input["junctions"][0]["route_kind"] = json!("DECLARED");
    input["junctions"][0]["route_pairs"] = json!([]);
    assert_eq!(
        compile(&input)["junction_error"]["detail"],
        "JunctionRelation joint has no route pair"
    );
    input["domain"] = json!("B");
    assert_eq!(
        compile(&input)["detail"],
        "selected PatchDomain has no selected ChainUse"
    );
    input["selected"] = json!(["missing"]);
    assert_eq!(
        compile(&input)["outcome"],
        "REFERENCE_INPUT_CONTRACT_INVALID"
    );
}

#[test]
fn cap_rule_uses_all_declared_corner_vertices_but_only_local_active_junctions() {
    let mut input = facts();
    input["selected"] = json!(["z"]);
    input["corners"][0]["vertex"] = json!("v3");
    input["junctions"][0]["uses"] = json!(["b"]);
    let plan = compile(&input);
    assert_eq!(plan["corners"], json!([]));
    assert_eq!(plan["junctions"], json!([]));
    let caps = plan["caps"].as_array().unwrap();
    assert_eq!(caps.len(), 1);
    assert_eq!(caps[0]["role"], "START");
    assert_eq!(caps[0]["vertex"], "v2");
    input["chains"]["omega"]["closed"] = json!(true);
    assert_eq!(compile(&input)["caps"], json!([]));
    input["chains"]["omega"]["closed"] = json!(false);
    input["chains"]["omega"]["vertices"] = json!([]);
    assert_eq!(compile(&input)["caps"], json!([]));
}

fn profile(
    policy: &str,
    subturn: &str,
    lower: (&str, &str),
    upper: (&str, &str),
    kinds: [&str; 2],
) -> Value {
    let mut input = facts();
    input["profile_policy"] = json!(policy);
    input["max_subturn"] = json!(subturn);
    input["corners"][0]["angle"] = json!({
        "lower":[lower.0,lower.1],"upper":[upper.0,upper.1],
        "lower_kind":kinds[0],"upper_kind":kinds[1],
    });
    compile(&input)["corners"][0]["profile"].clone()
}

const HUBER: &str = "HUBER_EMANATED_COUNT_DENSITY_A_V1";
const MIN_K: &str = "MIN_K_FOR_MAX_SUBTURN_V1";

#[test]
fn every_density_proves_its_exact_cell_and_preserves_closed_upper_boundary() {
    for q in 2u8..=6 {
        let value = format!("LINEAR_REFLEX_DENSITY_{}_V1", q - 2);
        for cell in 1..=q {
            let n = cell.to_string();
            let d = q.to_string();
            let p = profile(HUBER, &value, (&n, &d), (&n, &d), ["CLOSED", "CLOSED"]);
            assert_eq!(p["hidden_count"], (cell - 1).max(1));
            assert_eq!(p["selection_law"], "HUBER_EMANATED_DENSITY_FLOOR_V1");
            assert_eq!(p["regression_fixture_id"], Value::Null);
            assert_eq!(
                p["interval_certificate"],
                json!({
                    "q":q,"bucket_c":cell,"lower_bound_kind":"OPEN","lower_bound_numerator":cell-1,
                    "upper_bound_kind":"CLOSED","upper_bound_numerator":cell,
                })
            );
            assert_eq!(p["canonical_restoration"], Value::Null);
        }
    }
    let closed = profile(
        HUBER,
        "LINEAR_REFLEX_DENSITY_1_V1",
        ("1", "3"),
        ("2", "5"),
        ["CLOSED", "OPEN"],
    );
    let open = profile(
        HUBER,
        "LINEAR_REFLEX_DENSITY_1_V1",
        ("1", "3"),
        ("2", "5"),
        ["OPEN", "OPEN"],
    );
    assert!(closed.is_null());
    assert_eq!(open["interval_certificate"]["bucket_c"], 2);
    assert!(profile(
        HUBER,
        "UNKNOWN",
        ("1", "3"),
        ("1", "3"),
        ["CLOSED", "CLOSED"]
    )
    .is_null());
}

#[test]
fn legacy_zero_lower_exception_and_straddling_cells() {
    let k0 = profile(MIN_K, "", ("0", "1"), ("1", "3"), ["CLOSED", "CLOSED"]);
    assert_eq!(k0["hidden_count"], 0);
    assert_eq!(
        k0["regression_fixture_id"],
        "LINEAR_REFLEX_K0_EQUAL_FIXTURE_V1"
    );
    assert_eq!(k0["interval_certificate"]["upper_bound_integer"], 1);
    let k1 = profile(MIN_K, "", ("1", "3"), ("2", "3"), ["OPEN", "CLOSED"]);
    assert_eq!(k1["hidden_count"], 1);
    assert_eq!(
        k1["regression_fixture_id"],
        "LINEAR_REFLEX_K1_EQUAL_FIXTURE_V1"
    );
    assert!(profile(MIN_K, "", ("1", "3"), ("2", "3"), ["CLOSED", "OPEN"]).is_null());
    let k2 = profile(MIN_K, "", ("2", "3"), ("1", "1"), ["OPEN", "OPEN"]);
    assert_eq!(k2["hidden_count"], 2);
    assert_eq!(k2["regression_fixture_id"], Value::Null);
}

#[test]
fn canonical_replacement_carries_exact_farthest_radian_deviation_and_uses_inclusive_tolerance() {
    use num_rational::BigRational;
    let half = BigRational::new(1.into(), 2.into());
    let tolerance = BigRational::new(1745.into(), 1_000_000.into());
    let pi = BigRational::new(
        3_141_592_653_589_793_239_i64.into(),
        1_000_000_000_000_000_000_i64.into(),
    );
    // Farthest endpoint exactly at tolerance, with a half-as-large opposite excursion.
    let limit = &tolerance / &pi;
    let lower = &half - &limit * half.clone();
    let upper = &half + &limit;
    let exact = profile(
        HUBER,
        "LINEAR_REFLEX_DENSITY_4_V1",
        (&lower.numer().to_string(), &lower.denom().to_string()),
        (&upper.numer().to_string(), &upper.denom().to_string()),
        ["OPEN", "OPEN"],
    );
    assert_eq!(exact["hidden_count"], 2);
    assert_eq!(
        exact["canonical_restoration"],
        json!({
            "canonical_excess_over_pi":["1","2"],
            "relation":"CANONICAL_REFLEX_EXCESS_PI_OVER_2",
            "deviation_upper_bound_radians":["349","200000"],
        })
    );
    let outside = upper + BigRational::new(1.into(), 10_i64.pow(18).into());
    assert!(profile(
        HUBER,
        "LINEAR_REFLEX_DENSITY_4_V1",
        ("1", "2"),
        (&outside.numer().to_string(), &outside.denom().to_string()),
        ["CLOSED", "CLOSED"]
    )
    .is_null());
    let small = profile(
        MIN_K,
        "",
        ("500001", "1000000"),
        ("500002", "1000000"),
        ["CLOSED", "CLOSED"],
    );
    let d = pi * BigRational::new(2.into(), 1_000_000.into());
    assert_eq!(
        small["canonical_restoration"]["deviation_upper_bound_radians"],
        json!([d.numer().to_string(), d.denom().to_string()])
    );
}
