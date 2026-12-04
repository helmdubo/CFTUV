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

fn corner() -> Value {
    let mut plan = source();
    plan["chains"]["c"] =
        json!({"vertices":["a","b"],"edges":["ab"],"closed":false,"lineage":["L"]});
    plan["chains"]["k"] =
        json!({"vertices":["b","z"],"edges":["bz"],"closed":false,"lineage":["K"]});
    plan["uses"]["v"] =
        json!({"chain":"k","domain":"d","orientation":"A_START_TO_END","launch":"L"});
    plan["domains"]["d"]["sectors"] = json!([["u", "s"], ["v", "s"]]);
    plan["angular_sectors"]["s"]["uses"] = json!(["u", "v"]);
    plan["selected"] = json!(["u", "v"]);
    plan["corners"] = json!([{"id":"corner","sector":"s","vertex":"b","angle":null}]);
    plan
}

#[test]
fn density_fan_is_derived_from_each_resident_chart_in_its_oriented_gram_basis() {
    let geom = geometry(corner(), frame("1"));
    let owner = geom.prepare_supports(&wire(&facts())).unwrap();
    drop(geom);
    let fan = |raw, count, sign, canonical, table| {
        read(
            owner
                .angular_fan("u", "v", "b", raw, count, sign, canonical, table)
                .unwrap(),
        )
    };
    let first = fan(false, 2, 1, None, None);
    assert_eq!(first["outcome"], "EXACT", "{first}");
    assert_eq!(first["mode"], "principal");
    assert_eq!(
        first["incoming"],
        json!([["0", "1"], ["2", "1"], ["4", "1"]])
    );
    assert_eq!(first["left"], json!([["-2", "1"], ["0", "1"], ["8", "1"]]));
    assert_eq!(first["left_unit_norm_squared"], json!(["2", "1"]));
    assert_eq!(first["dot_sign"], -1);
    assert_eq!(first["cosine_squared"], json!(["1", "3"]));
    assert_eq!(first["turns"], json!([["1", "3"], ["2", "3"]]));
    let raw = fan(true, 2, 1, None, None);
    assert_ne!(first["incoming"], raw["incoming"]);
    assert_ne!(first["cosine_squared"], raw["cosine_squared"]);
    let canonical = fan(false, 2, 1, Some(("3", "4")), None);
    assert_eq!(canonical["mode"], "canonical");
    assert_eq!(canonical["turns"], json!([["1", "4"], ["1", "2"]]));
    let table = fan(false, 2, 1, None, Some(&[(3, 1), (1, 1)]));
    assert_eq!(table["mode"], "table");
    assert_eq!(table["turns"], json!([["3", "1"], ["1", "1"]]));
    let zero = fan(false, 0, 1, None, None);
    assert_eq!(zero["turns"], json!([]));
    assert!(zero["left"].is_null());
    assert_eq!(
        fan(false, 0, -1, None, None)["code"],
        "PLANAR_OWNER_INTERIOR_DIRECTION_REQUIRED"
    );
    assert_eq!(
        fan(true, 6, -1, None, None)["code"],
        "ANGULAR_PROFILE_SELECTION_UNCERTAIN"
    );
    let miss = read(
        owner
            .angular_fan("u", "v", "z", true, 0, 1, None, None)
            .unwrap(),
    );
    assert_eq!(miss["code"], "PLANAR_CHAIN_SUPPORT_NOT_LINEAR");
    assert_eq!(
        miss["detail"],
        "angular anchor is not a unique physical endpoint for u"
    );
    let mut reflected = facts();
    reflected["orientation_sign"] = json!(-1);
    let other = geometry(corner(), frame("1"))
        .prepare_supports(&wire(&reflected))
        .unwrap();
    let cw = read(
        other
            .angular_fan("u", "v", "b", false, 2, -1, None, None)
            .unwrap(),
    );
    assert_eq!(cw["orientation"], -1);
    assert_eq!(cw["left"][0], json!(["2", "1"]));
    assert_eq!(cw["cosine_squared"], first["cosine_squared"]);
}

#[test]
fn density_batch_owns_both_charts_and_cannot_receive_a_second_coordinate_authority() {
    use cftuv_density::density_raw_types_v1::{
        declaration_value, PrimitiveFactV1 as F, RawDirectionDeclarationV1 as D,
    };
    use cftuv_density::{IBig, Rational, UBig};
    let q = |a: i64, b: u32| Rational::new(IBig::from(a), UBig::from(b)).unwrap();
    let mut f = facts();
    f["declarations"] = json!({"u":[{"metric":"m","vector":[["-1","4"],["2","1"]]}]});
    f["faces"]
        .as_array_mut()
        .unwrap()
        .push(json!({"id":"foreign","patch":"other","edges":["ab"],"vertices":["missing"]}));
    let owner = geometry(corner(), frame("1"))
        .prepare_supports(&wire(&f))
        .unwrap();
    let receipt = owner.density_corner("u", "v", "b").unwrap();
    drop(owner);
    let flags = vec![
        ("source_coordinates_available".into(), F::Bool(true)),
        ("binding_present".into(), F::Bool(true)),
    ];
    let mut rows = flags.clone();
    let (s, e) = receipt.geometries(&mut rows).unwrap();
    assert_eq!(s.metric.gram, [q(2, 1), q(0, 1), q(1, 1)]);
    assert_eq!(e.metric.inverse_gram, [q(1, 2), q(0, 1), q(1, 1)]);
    assert_eq!(s.incoming.end.y, q(1, 4));
    assert_eq!(e.incoming.end.y, q(0, 1));
    assert_eq!(e.incoming.owner_face_ids, ["F"]);
    assert_eq!(e.outgoing.owner_face_edge_ordinals, [1]);
    assert_eq!(s.outgoing.owner_face_cycles[0][1].y, q(1, 4));
    assert_eq!(
        s.incoming.source_direction_declarations,
        [D::CertifiedAffine {
            x: q(-1, 4),
            y: q(2, 1),
            reference_metric_id: Some("m".into())
        }]
    );
    assert_eq!(
        s.incoming.source_direction_declarations,
        e.incoming.source_direction_declarations
    );
    assert_eq!(rows.len(), 6);
    assert_ne!(
        declaration_value(&rows, "source_coordinates"),
        declaration_value(&rows, "evaluation_coordinates")
    );
    assert_eq!(
        declaration_value(&rows, "incoming_directed_vertex_ids"),
        Some(&F::Tuple(vec![F::Text("a".into()), F::Text("b".into())]))
    );
    let mut omitted = vec![
        ("source_coordinates_available".into(), F::Bool(false)),
        ("binding_present".into(), F::Bool(true)),
    ];
    receipt.geometries(&mut omitted).unwrap();
    assert_eq!(
        declaration_value(&omitted, "source_coordinates"),
        Some(&F::Tuple(vec![]))
    );
    for name in ["outgoing_directed_vertex_ids", "evaluation_coordinates"] {
        let mut repeated = flags.clone();
        repeated.push((name.into(), F::Tuple(vec![])));
        assert!(receipt.geometries(&mut repeated).is_err());
    }
    let owner = geometry(source(), frame("1"))
        .prepare_supports(&wire(&f))
        .unwrap();
    assert_eq!(
        owner.density_corner("u", "u", "a").err(),
        Some("angular anchor is not a unique raw chain endpoint")
    );
}

#[test]
fn binding_reasons_certify_or_yield_by_name_on_both_resident_charts() {
    let owner = geometry(corner(), frame("1"))
        .prepare_supports(&wire(&facts()))
        .unwrap();
    let ask = |packet: Value| read(owner.binding_reasons(&wire(&packet)).unwrap());
    let spec = |count: i32, reasons: Value| {
        json!({"first":"u","last":"v","anchor":"b","orientation":1,"count":count,"q":4,
            "source_authority":false,"source_restoration":false,"bound_canonical":null,"count_law":null,"reasons":reasons})
    };
    // H = 2: no canonical authority and the reasons say nothing; every ray is decided on both charts.
    let plain = ask(spec(2, json!({"kind":"plain","bound":[]})));
    assert!(matches!(plain["outcome"].as_str(), Some("CERTIFIED") | Some("DEFER")), "{plain}");
    let probe = ask(spec(2, json!({"kind":"adaptive","reasons":[null, null]})));
    let rays = &probe["rays"];
    assert_eq!(rays["source"].as_array().unwrap().len(), 2, "{probe}");
    assert_eq!(rays["bound"].as_array().unwrap().len(), 2, "{probe}");
    // A reason that contradicts the verdict of a decided ray is yielded to the reference, never certified.
    let source_rational = rays["source"][0] == "RATIONAL";
    let forged = if source_rational { json!(["SOURCE_DIRECTION_IRRATIONAL", null]) } else { json!([null, null]) };
    let refused = ask(spec(2, json!({"kind":"adaptive","reasons":forged})));
    assert_eq!(refused["outcome"], "DEFER", "{refused}");
    // A canonical authority on the source fan is the reference's to refuse.
    let mut authority = spec(1, json!({"kind":"canonical_rays"}));
    authority["source_authority"] = json!(true);
    assert_eq!(ask(authority)["why"], "SOURCE_CANONICAL_AUTHORITY");
    // A fan the chart cannot build is yielded with the stage that failed.
    let mut wrong = spec(1, json!({"kind":"canonical_rays"}));
    wrong["anchor"] = json!("z");
    assert_eq!(ask(wrong)["why"], "SOURCE_FAN_REFUSED");
    // The count law outside q = 3, 4, 6 is not read here.
    let mut law = spec(1, json!({"kind":"canonical_rays"}));
    law["q"] = json!(5);
    law["count_law"] = json!({"canonical":["2","5"],"count":1});
    assert_eq!(ask(law)["why"], "COUNT_LAW_OUTSIDE_THE_SQUARE_ROOT_FIELD");
    assert!(owner.binding_reasons(b"{}").is_err());
    // The principal subturn predicate agrees with the verdict reported for the source chart.
    let feasible = owner.subturn_feasible("u", "v", "b", true, 2, 1, 4);
    if let Some(value) = probe["rays"]["source_feasible"].as_bool() {
        assert_eq!(feasible, Some(value));
    }
    assert_eq!(owner.subturn_feasible("u", "v", "z", true, 2, 1, 4), None);
}
