use cftuv_domain_topology::build_json;
use serde_json::{json, Value};

fn build(input: &Value) -> Value {
    let output = build_json(&serde_json::to_vec(input).unwrap()).unwrap();
    serde_json::from_slice(&output).unwrap()
}

fn domain() -> Value {
    // The outer loop's reflex vertex is x. The raw edge order is unrelated to traversal.
    json!({
        "domain":"d","owner_patch":"p",
        "points":{"a":["0","0"], "b":["8","0"], "c":["8","6"],"x":["4","3"], "e":["0","6"],
                  "i":["1","1"], "j":["2","1"], "k":["1","2"]},
        "edges":{"ab":["b","a"],"bc":["b","c"],"cx":["c","x"],"xe":["x","e"],"ea":["e","a"],
                 "ij":["i","j"],"jk":["j","k"],"ki":["k","i"],"ac":["a","c"]},
        "chains":{"outer":{"vertices":["a","b","c","x","e"], "edges":["cx","bc","ab","ea","xe"],"closed":true,"lineage":["original"]},
                  "hole":{"vertices":["i","j","k"],"edges":["ij","jk","ki"],"closed":true,"lineage":[]},
                  "rail":{"vertices":["a","c"],"edges":["ac"],"closed":false,"lineage":["internal"]}},
        "uses":{"u":{"domain":"d","chain":"outer","loop_id":"o","reverse":true},
                "v":{"domain":"d","chain":"hole","loop_id":"h","reverse":false},
                "r":{"domain":"d","chain":"rail","loop_id":null,"reverse":false},
                "neighbor":{"domain":"neighbor","chain":"rail","loop_id":null,"reverse":false}},
        "loops":{"o":{"domain":"d","kind":"OUTER","uses":["u"]},"h":{"domain":"d","kind":"HOLE","uses":["v"]}},
        "constraints":[{"id":"outer-tag","domain":"d","barrier":false,"kind":"LOOP","ids":["o"]},
                       {"id":"hole-rail","domain":"d","barrier":true,"kind":"USE","ids":["v"]},
                       {"id":"bar","domain":"d","barrier":true,"kind":"EDGES","ids":["ac"]},
                       {"id":"bar-use","domain":"d","barrier":false,"kind":"USE","ids":["r"]},
                       {"id":"foreign","domain":"neighbor","barrier":true,"kind":"EDGES","ids":["ac"]}],
        "faces":[["surface","p"],["neighbor-face","neighbor"]],"triangles":[["t","small-face"]],"band":null
    })
}

#[test]
fn normalized_loops_preserve_chain_and_barrier_evidence() {
    let result = build(&domain());
    assert_eq!(result["outcome"], "EXACT");
    let geometry = &result["geometry"];
    assert_eq!(geometry["outer"][0]["concave"], json!(["x"]));
    let outer = geometry["outer"][0]["segments"].as_array().unwrap();
    let ab = outer.iter().find(|s| s["edge"] == "ab").unwrap();
    assert_eq!(
        *ab,
        json!({
            "id":"sparse-domain-edge:275c8f31166426e595546996",
            "support":"domain-boundary-support:484b2101c5f212c4c8a83ae9",
            "start":"a","end":"b","edge":"ab","chains":["outer"],"loops":["o"],"uses":["u"],
            "constraints":["outer-tag"],"lineage":["original"]
        })
    );
    let hole = &geometry["holes"][0]["segments"][0];
    assert_eq!(hole["start"], "i");
    assert_eq!(hole["end"], "k");
    assert_eq!(hole["constraints"], json!(["hole-rail"]));
    let barriers = geometry["barriers"].as_array().unwrap();
    assert_eq!(barriers.len(), 1);
    assert_eq!(
        barriers[0]["id"],
        "explicit-barrier-edge:5445d5186804fdd0756502a2"
    );
    assert_eq!(barriers[0]["constraints"], json!(["bar", "bar-use"]));
    assert_eq!(barriers[0]["uses"], json!(["r"]));
    assert_eq!(barriers[0]["lineage"], json!(["internal"]));
    assert_eq!(geometry["contributors"], json!(["surface"]));
}

#[test]
fn cut_banks_share_edge_identity_but_keep_distinct_chart_endpoints_and_supports() {
    let mut data = domain();
    data["points"]["a|cut:R"] = json!(["1", "0"]);
    data["points"]["e|cut:R"] = json!(["1", "6"]);
    data["edges"]["elsewhere"] = json!(["a", "beyond-band"]);
    data["constraints"][2]["ids"] = json!(["ac", "elsewhere", "ea"]);
    data["band"] = json!({"support":["t"],"sides":[
        {"edge":"ab","role":"RIM","start":"a","end":"a|cut:R","use_id":"u"},
        {"edge":"ea","role":"CUT_RIGHT","start":"a|cut:R","end":"e|cut:R","use_id":null},
        {"edge":"bc","role":"REACH_WALL","start":"e|cut:R","end":"e","use_id":null},
        {"edge":"ea","role":"CUT_LEFT","start":"e","end":"a","use_id":null}
    ]});
    let result = build(&data);
    assert_eq!(result["outcome"], "EXACT");
    let geometry = &result["geometry"];
    assert_eq!(geometry["contributors"], json!(["small-face"]));
    assert_eq!(geometry["holes"], json!([]));
    // In a band the source hole is not a domain loop. Its explicit rail stays in
    // the chart, while the off-chart edge and the two cut banks are excluded.
    let barriers: Vec<_> = geometry["barriers"]
        .as_array()
        .unwrap()
        .iter()
        .map(|s| s["edge"].as_str().unwrap())
        .collect();
    assert_eq!(barriers, ["ac", "ij", "jk", "ki"]);
    let sides = &geometry["outer"][0]["segments"];
    assert_eq!(sides[0]["loops"], json!(["o"]));
    assert_eq!(sides[1]["edge"], sides[3]["edge"]);
    assert_ne!(sides[1]["support"], sides[3]["support"]);
    assert_ne!(sides[1]["id"], sides[3]["id"]);
    assert_eq!(sides[1]["start"], "a|cut:R");
    assert_eq!(sides[1]["constraints"], json!([]));
    assert_eq!(sides[1]["loops"][0], geometry["outer"][0]["id"]);
}

#[test]
fn tiny_exact_area_and_distinct_source_ids_at_one_chart_point() {
    let mut data = domain();
    // Open chain whose distinct endpoint IDs have identical exact chart coordinates.
    data["chains"]["outer"] = json!({"vertices":["a","b","c","dup"],"edges":["ab","bc","cd"],"closed":false,"lineage":[]});
    data["edges"]["cd"] = json!(["c", "dup"]);
    let big = "1".to_owned() + &"0".repeat(100);
    data["points"]["a"] = json!([&big, "Integer(0)"]);
    data["points"]["dup"] = json!([&big, "0"]);
    data["points"]["b"] = json!([format!("{}1", &big[..100]), "0"]);
    data["points"]["c"] = json!([&big, format!("Rational(1, {big})")]);
    assert_eq!(build(&data)["outcome"], "EXACT");
    data["points"]["dup"][1] = json!(format!("1/{big}"));
    assert_eq!(
        build(&data)["detail"],
        "BoundaryLoop o is not closed in ordered ChainUse order"
    );
}

#[test]
fn named_refusals_for_nonreciprocity_ambiguous_provenance_and_degeneracy() {
    let mut data = domain();
    data["uses"]["u"]["loop_id"] = json!("h");
    assert_eq!(
        build(&data)["detail"],
        "BoundaryLoop o and ChainUse u are not reciprocal"
    );
    let mut data = domain();
    data["edges"]["ea"] = json!(["e", "x"]);
    let result = build(&data);
    assert_eq!(result["outcome"], "PHYSICAL_EDGE_PROVENANCE_INCOMPLETE");
    assert_eq!(
        result["detail"],
        "physical chain edge provenance is not total for e->x"
    );
    let mut data = domain();
    data["points"]["k"] = json!(["3", "1"]);
    assert_eq!(
        build(&data)["detail"],
        "BoundaryLoop h has zero planar area"
    );
    let mut data = domain();
    data["constraints"][0]["ids"] = json!(["missing"]);
    assert_eq!(
        build(&data)["detail"],
        "constraint references unknown BoundaryLoop missing"
    );
    let mut data = domain();
    data["loops"]["o"]["kind"] = json!("HOLE");
    assert_eq!(
        build(&data)["detail"],
        "PatchDomain must provide exactly one connected OUTER BoundaryLoopV1"
    );
}

#[test]
fn source_owner_survives_cold_projection_and_drives_widths_and_barriers() {
    use cftuv_domain_topology::SourcePreparation;
    use std::collections::BTreeMap;
    use std::sync::Arc;

    let facts = json!({
        "request":"R", "domain":"d", "selected":["u"],
        "domains":{"d":{"owner":"p","sectors":[["u","sector"]]}},
        "uses":{"u":{"domain":"d","chain":"outer","orientation":"A_START_TO_END","launch":"launch"}},
        "chains":{"outer":{"vertices":["a","b","c","x","e"],"edges":["ab","bc","cx","xe","ea"],"closed":true,"lineage":["original"]}},
        "corners":[],"angular_sectors":{},"junctions":[],"terminals":[]
    });
    let ownership = Arc::new(SourcePreparation::new(&serde_json::to_vec(&facts).unwrap()));
    let source: Value = serde_json::from_slice(&ownership.response().unwrap()).unwrap();
    let row = &source["fronts"][0];
    let component = row["component"].as_str().unwrap().to_owned();
    let strip = row["strip"].as_str().unwrap();
    let topology = domain();
    let prepared = ownership.bind_topology(&serde_json::to_vec(&topology).unwrap());
    let mut wrong = topology.clone();
    wrong["owner_patch"] = json!("q");
    let rejected = ownership.bind_topology(&serde_json::to_vec(&wrong).unwrap());
    drop(ownership);
    let readback: Value = serde_json::from_slice(&prepared.topology_response().unwrap()).unwrap();
    assert_eq!(readback, build(&topology));
    assert_eq!(
        rejected.contact_boundary_indices("ab"),
        Err("DOMAIN_PREPARATION_REFUSED")
    );
    assert_eq!(
        prepared.contact_boundary_indices("ab").unwrap().len() + 1,
        prepared.contact_boundary_indices("other").unwrap().len()
    );
    let (names, open) = prepared.strip_instances("1/2", &BTreeMap::new()).unwrap();
    assert_eq!(open[strip], None);
    let (clamped, fixed) = prepared
        .strip_instances("2/3", &BTreeMap::from([(component, "1/2".to_owned())]))
        .unwrap();
    assert_eq!(names, clamped);
    assert_eq!(fixed[strip].as_deref(), Some(names[strip].as_str()));
    assert_eq!(
        prepared.certified_strip_instances("1", &fixed).unwrap(),
        Some(names.clone())
    );
    assert_ne!(
        prepared.certified_strip_instances("1", &open).unwrap(),
        Some(names)
    );
    assert_eq!(
        prepared
            .certified_strip_instances("1", &BTreeMap::new())
            .unwrap(),
        None
    );
}

#[test]
fn topology_consumes_the_immutable_chart_receipt_even_after_another_bind() {
    use cftuv_domain_topology::SourcePreparation;
    use std::sync::Arc;
    let source = json!({
        "request":"R","domain":"d","selected":["u"],
        "domains":{"d":{"owner":"p","sectors":[["u","sector"]]}},
        "uses":{"u":{"domain":"d","chain":"outer","orientation":"A_START_TO_END","launch":"launch"}},
        "chains":{"outer":{"vertices":["a","b","c","x","e"],"edges":[],"closed":true,"lineage":[]}},
        "corners":[],"angular_sectors":{},"junctions":[],"terminals":[]
    });
    let owner = Arc::new(SourcePreparation::new(
        &serde_json::to_vec(&source).unwrap(),
    ));
    let mut topology = domain();
    let expected = build(&topology);
    let coords = topology.as_object_mut().unwrap().remove("points").unwrap();
    let mut metric = json!({"scale":"1","band":false,"gram":[["1","1"],["0","1"],["0","1"],["1","1"]],"points":{}});
    for (id, p) in coords.as_object().unwrap() {
        metric["points"][id] = json!([[p[0], "1"], [p[1], "1"]]);
    }
    let receipt = std::sync::Arc::new(owner
        .bind_geometry(&serde_json::to_vec(&metric).unwrap())
        .unwrap());
    metric["points"]["b"] = metric["points"]["e"].clone();
    let other = std::sync::Arc::new(owner
        .bind_geometry(&serde_json::to_vec(&metric).unwrap())
        .unwrap());
    drop(owner);
    let consume = |receipt: &std::sync::Arc<cftuv_domain_topology::BoundGeometry>, topology: &Value| -> Value {
        let bound = receipt
            .bind_topology(&serde_json::to_vec(&topology).unwrap())
            .unwrap();
        serde_json::from_slice(&bound.topology_response().unwrap()).unwrap()
    };
    assert_ne!(consume(&other, &topology), expected);
    assert_eq!(consume(&receipt, &topology), expected);
    topology["points"] = coords;
    assert_eq!(
        consume(&receipt, &topology)["detail"],
        "geometry receipt and explicit topology points overlap"
    );
}
