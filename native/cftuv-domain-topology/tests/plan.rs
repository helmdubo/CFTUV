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
