use cftuv_domain_topology::{BoundGeometry, PreparedSupports, SourcePreparation};
use serde_json::{json, Value};
use std::sync::Arc;

fn source() -> Value {
    json!({"request":"r","domain":"d","selected":["u"],"domains":{"d":{"owner":"p","sectors":[["u","s"]]}},
        "uses":{"u":{"chain":"c","domain":"d","orientation":"A_START_TO_END","launch":"L"}},
        "chains":{"c":{"vertices":["a","b","z"],"edges":["ab","bz","za"],"closed":true,"lineage":["lineage"]}},
        "angular_sectors":{"s":{"domain":"d","uses":["u"]}},
        "corners":(["a","b","z"].map(|v|json!({"id":v,"sector":"s","vertex":v,"angle":null}))),
        "junctions":[],"terminals":[]})
}
fn frame(y: &str) -> Value {
    json!({"scale":"1","band":false,"gram":[["2","1"],["0","1"],["0","1"],["1","1"]],
        "points":{"a":[["0","1"],["0","1"]],"b":[["1","1"],[y,"4"]],"z":[["0","1"],["2","1"]]}})
}
fn geometry(source: Value, frame: Value) -> Arc<BoundGeometry> {
    Arc::new(
        Arc::new(SourcePreparation::new(&wire(&source)))
            .bind_geometry(&wire(&frame))
            .unwrap(),
    )
}
fn facts() -> Value {
    json!({"edges":{"ab":["a","b"],"bz":["b","z"],"za":["z","a"]},"faces":[{"id":"F","patch":"p","vertices":["a","b","z"],"edges":["ab","bz","za"]}],
        "domain":"d","owner_patch":"p","metric_id":"m","orientation_sign":1,"density":false,"chart_ends":[],"declarations":{}})
}
fn wire(v: &Value) -> Vec<u8> {
    serde_json::to_vec(v).unwrap()
}
fn read(v: Vec<u8>) -> Value {
    serde_json::from_slice(&v).unwrap()
}
fn rows(g: &Arc<BoundGeometry>, f: &Value, raw: bool) -> Value {
    read(
        g.prepare_supports(&wire(f))
            .unwrap()
            .segments("u", raw)
            .unwrap(),
    )
}
fn topology(s: &PreparedSupports, facts: &Value) -> Value {
    read(
        s.bind_topology(&wire(facts))
            .unwrap()
            .topology_response()
            .unwrap(),
    )
}

#[test]
fn chart_metric_and_face_cycle_choose_source_and_bound_unit_directions() {
    let g = geometry(source(), frame("1"));
    let mut f = facts();
    let owner = g.prepare_supports(&wire(&f)).unwrap();
    drop(g);
    let eval = read(owner.segments("u", false).unwrap());
    let raw = read(owner.segments("u", true).unwrap());
    assert_eq!(
        eval["segments"][0]["tangent"],
        json!([["1", "1"], ["0", "1"], ["2", "1"]])
    );
    assert_eq!(
        eval["segments"][0]["normal"],
        json!([["0", "1"], ["2", "1"], ["4", "1"]])
    );
    assert_eq!(
        raw["segments"][0]["normal"],
        json!([["-1", "4"], ["2", "1"], ["33", "8"]])
    );
    f["orientation_sign"] = json!(-1);
    assert_eq!(rows(&geometry(source(), frame("1")), &f, false), eval);
    f["faces"] = json!([]);
    assert_eq!(
        rows(&geometry(source(), frame("1")), &f, false)["segments"][0]["normal"][1],
        json!(["-2", "1"])
    );
}

#[test]
fn declarations_and_segment_corner_refusals_follow_chart_and_precedence() {
    let g = geometry(source(), frame("1"));
    let mut f = facts();
    f["declarations"] = json!({"u":[{"metric":"else","vector":[["1","1"],["1","1"]]}]});
    assert_eq!(
        rows(&g, &f, true)["detail"],
        "affine support direction references another metric"
    );
    assert_eq!(rows(&g, &f, false)["outcome"], "EXACT");
    f["declarations"]["u"][0]["metric"] = json!("m");
    assert_eq!(
        rows(&g, &f, true)["detail"],
        "certified support direction is neither tangent nor normal for ab"
    );
    f["edges"].as_object_mut().unwrap().remove("ab");
    assert_eq!(
        rows(&g, &f, true)["code"],
        "PHYSICAL_EDGE_PROVENANCE_INCOMPLETE"
    );
    f["chart_ends"] = json!([["a", "b", "missing", "b"]]);
    assert_eq!(
        rows(&g, &f, false)["detail"],
        "planar metric lacks chain coordinate a->b"
    );
    let mut structural = source();
    structural["corners"] = json!([]);
    assert_eq!(
        rows(&geometry(structural, frame("1")), &facts(), false)["code"],
        "PLANAR_CHAIN_SUPPORT_NOT_LINEAR"
    );
}

#[test]
fn winding_memory_distinguishes_source_and_lattice_even_when_a_face_flips() {
    let mut metric = frame("0");
    metric["points"] =
        json!({"a":[["-1","4"],["-1","4"]],"b":[["1","4"],["2","4"]],"z":[["2","4"],["4","4"]]});
    let g = geometry(source(), metric);
    let receipt = g.prepare_supports(&wire(&facts())).unwrap();
    for raw in [true, false, true, false] {
        let row = &read(receipt.segments("u", raw).unwrap())["segments"][0];
        let normal = &row["normal"];
        if raw {
            assert_eq!(normal[0], json!(["-3", "4"]));
            assert_eq!(normal[1], json!(["1", "1"]));
        } else {
            assert_eq!(normal[0], json!(["1", "1"]));
            assert_eq!(normal[1], json!(["0", "1"]));
        }
    }
}

#[test]
fn topology_reuses_only_its_own_graph_chart_edges_and_faces() {
    let remainder = json!({"domain":"d","owner_patch":"p","uses":{"u":{"domain":"d","chain":"c","loop_id":"o","reverse":false}},
        "loops":{"o":{"domain":"d","kind":"OUTER","uses":["u"]}},"constraints":[],"triangles":[],"band":null});
    let g = geometry(source(), frame("1"));
    let s = g.prepare_supports(&wire(&facts())).unwrap();
    let correct = topology(&s, &remainder);
    assert_eq!(correct["outcome"], "EXACT", "{correct}");
    assert_eq!(correct["geometry"]["contributors"], json!(["F"]));
    for field in ["points", "chains", "edges", "faces"] {
        let mut duplicate = remainder.clone();
        duplicate[field] = Value::Null;
        assert_eq!(
            topology(&s, &duplicate)["outcome"],
            "REFERENCE_INPUT_CONTRACT_INVALID"
        );
    }
    let mut other = facts();
    other["edges"]["ab"] = json!(["a", "z"]);
    let other = g.prepare_supports(&wire(&other)).unwrap();
    assert_ne!(topology(&other, &remainder), correct);
    assert_eq!(topology(&s, &remainder), correct);
}
