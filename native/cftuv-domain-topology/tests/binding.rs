use cftuv_domain_topology::SourcePreparation;
use serde_json::{json, Value};
use std::sync::Arc;

fn declarations() -> Value {
    json!({
        "request":"request","domain":"d","selected":["local"],
        "domains":{"d":{"owner":"p","sectors":[["local","s"]]}},
        "uses":{"local":{"chain":"c","domain":"d","orientation":"A_START_TO_END","launch":"launch"},
                "remote":{"chain":"c","domain":"other","orientation":"A_START_TO_END","launch":"launch"}},
        "chains":{"c":{"vertices":["a","b","z"],"edges":["ab","bz"],"lineage":[],"closed":false}},
        "angular_sectors":{"neighbor":{"domain":"other","uses":["remote"]}},
        "corners":[],"junctions":[],"terminals":[]
    })
}

fn frame(x: &str, d: &str) -> Value {
    json!({"scale":"1","band":false, "gram":[["2","1"],["1","2"],["1","2"],["3","1"]],
        "points":{"a":[["0","1"],["0","1"]],"b":[[x,d],["0","1"]],"z":[["1","1"],["0","1"]],
                  "off":[["-1","2"],["-3","2"]]}})
}

fn response(source: &Value, metric: &Value) -> Value {
    let owner = Arc::new(SourcePreparation::new(&serde_json::to_vec(source).unwrap()));
    let receipt = owner
        .bind_geometry(&serde_json::to_vec(metric).unwrap())
        .unwrap();
    drop(owner);
    serde_json::from_slice(&receipt.response().unwrap()).unwrap()
}

#[test]
fn v2_minimal_capacity_is_global_and_preserves_vertex_authorities() {
    let result = response(&declarations(), &frame("1", "2"));
    assert_eq!(result["power"], 1);
    assert_eq!(result["deficits"]["c"]["exact_deficit"], "1");
    assert_eq!(result["vertices"]["off"], json!([["0", "1"], ["-1", "1"]]));
    assert_eq!(
        result["authorities"]["off"]["authority"],
        "BASE_BOUND_NON_CHAIN_V1"
    );
    assert_eq!(
        result["authorities"]["a"]["authority"],
        "BASE_BOUND_ENDPOINT_V1"
    );
    assert_eq!(
        result["authorities"]["b"]["authority"],
        "CHAIN_STRAIGHT_INTERNAL_REFINED_V2"
    );
    assert_eq!(result["residual"], json!(["1", "2"]));
    let middle = &result["chains"]["c"]["internal_assignments"][0];
    assert_eq!(middle["projection_k_gram"], json!(["1", "1"]));
    assert_eq!(middle["assigned_refined_node"], json!(["1", "0"]));
    assert_eq!(middle["half_step_gram_squared_bound"], json!(["1", "8"]));
    assert_eq!(middle["disposition"], "UNCLAMPED_WITHIN_HALF_STEP");
}

#[test]
fn corner_on_neighbor_patch_and_partially_charted_band_use_v1() {
    let mut facts = declarations();
    facts["corners"] = json!([{"id":"turn","vertex":"b","sector":"neighbor","angle":null}]);
    let v1 = response(&facts, &frame("1", "2"));
    assert_eq!(v1["outcome"], "EXACT");
    assert!(v1["power"].is_null());
    assert_eq!(v1["vertices"]["b"], json!([["1", "1"], ["0", "1"]]));
    let mut partial = frame("1", "2");
    partial["points"].as_object_mut().unwrap().remove("z");
    assert_eq!(
        response(&declarations(), &partial)["detail"],
        "declared straight chain references an unbound source vertex"
    );
    partial["band"] = json!(true);
    assert_eq!(response(&declarations(), &partial)["outcome"], "EXACT");
    assert!(response(&declarations(), &partial)["power"].is_null());
}

#[test]
fn adaptive_refinement_and_named_refusals() {
    let facts = declarations();
    // The first lattice with enough distinct nodes still displaces the middle point.
    assert_eq!(response(&facts, &frame("1", "16"))["power"], 3);
    let too_far = response(&facts, &frame("-1", "1"));
    assert_eq!(too_far["code"], "ChainStraightBindingDisplacementExceeded");
    assert_eq!(too_far["detail"], "CHAIN_STRAIGHT_BINDING_DISPLACEMENT_EXCEEDED: 1 internal vertices stay clamped beyond the half step at the refinement ceiling r=8; worst b on c: selected k=1 for unconstrained k=-256 in [1, 255], Gram displacement 1.41974 against the half-step bound 0.00276214 (chart units), longitudinal 257 k");
    let mut bent = frame("1", "2");
    bent["points"]["b"][1] = json!(["1", "4"]);
    assert_eq!(
        response(&facts, &bent)["code"],
        "SourceDeclaredStraightChainIsNotLinear"
    );
    bent["points"]["z"] = bent["points"]["a"].clone();
    assert_eq!(
        response(&facts, &bent)["code"],
        "SourceDeclaredStraightEndpointsCoincide"
    );

    let mut many = declarations();
    let mut metric = frame("1", "2");
    let mut vertices = vec![json!("a")];
    for i in 1..257 {
        let name = format!("middle{i}");
        metric["points"][&name] = json!([[i.to_string(), "257"], ["0", "1"]]);
        vertices.push(json!(name));
    }
    vertices.push(json!("z"));
    many["chains"]["c"]["vertices"] = json!(vertices);
    assert_eq!(
        response(&many, &metric)["code"],
        "EvaluationGeometryRefinementBudgetExhausted"
    );
}
