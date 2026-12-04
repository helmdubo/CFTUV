use cftuv_domain_topology::{DomainPreparation, SourcePreparation};
use serde_json::{json, Value};
use std::sync::Arc;

// Bottom side is split at x=1. The indented upper side has a reflex corner (2,2).
fn domain() -> DomainPreparation {
    let names = ["a", "b", "c", "d", "e", "f", "g", "h"];
    let points = [
        ["0", "0"],
        ["1", "0"],
        ["4", "0"],
        ["4", "2"],
        ["2", "2"],
        ["2", "4"],
        ["0", "4"],
        ["-1/4", "2"],
    ];
    let edges: Vec<_> = (0..names.len()).map(|i| format!("edge{i}")).collect();
    let chain = json!({"vertices":names,"edges":edges,"closed":true,"lineage":[]});
    let sources = json!({"request":"r","domain":"d","selected":["u"],
        "domains":{"d":{"owner":"p","sectors":[["u","s"]]}},
        "uses":{"u":{"chain":"c","domain":"d","orientation":"A_START_TO_END","launch":"l"}},
        "chains":{"c":chain},"corners":[],"angular_sectors":{},"junctions":[],"terminals":[]});
    let points: serde_json::Map<_, _> = names
        .iter()
        .zip(points)
        .map(|(n, p)| (n.to_string(), json!(p)))
        .collect();
    let edge_map: serde_json::Map<_, _> = edges
        .iter()
        .enumerate()
        .map(|(i, e)| (e.clone(), json!([names[i], names[(i + 1) % names.len()]])))
        .collect();
    let facts = json!({"domain":"d","owner_patch":"p","points":points,"edges":edge_map,"chains":{"c":chain},
        "uses":{"u":{"domain":"d","chain":"c","loop_id":"o","reverse":false}},
        "loops":{"o":{"domain":"d","kind":"OUTER","uses":["u"]}},
        "constraints":[],"faces":[],"triangles":[],"band":null});
    Arc::new(SourcePreparation::new(
        &serde_json::to_vec(&sources).unwrap(),
    ))
    .bind_topology(&serde_json::to_vec(&facts).unwrap())
}

fn facts() -> Value {
    // The fan interpolates (0,-2) -> (-1,-1) -> (-2,0), clockwise.
    json!({"scale":"2","laws":[{"name":"bottom","n":["0","3"],"c":"0","ratio":"2/3","span":[["4","0"],["1","0"]]}],
        "fans":[{"name":"reflex","p":["2","2"],"supports":[["-1","-1","7/3"]]}]})
}

#[test]
fn native_polygon_carries_the_exact_speeds_span_owners_and_residual() {
    let domain = domain();
    assert_eq!(domain.topology_status().0, "EXACT");
    let bridge = domain
        .prepare_region_bridge(&serde_json::to_vec(&facts()).unwrap())
        .unwrap();
    assert_eq!(bridge.polygon.vertex_count(), 8);
    assert_eq!(bridge.polygon.fans[0].point, (4, 4));
    let raw: Value = serde_json::from_slice(&bridge.response()).unwrap();
    assert_eq!(raw["residual"], "1/4"); // -1/2 on the lattice is rounded up.
    assert_eq!(raw["matched_edge_count"], 1);
    assert_eq!(raw["weighted_edge_count"], 1);
    assert_eq!(raw["span_resolved_edge_count"], 1);
    assert_eq!(
        raw["owners"],
        json!([[[2, 0, 8, 0], "bottom"], [[4, 4, 4, 4, 1], "reflex"]])
    );
    assert_eq!(raw["fans"], json!([[[4, 4], [[-1, -1, "7/3"]]]]));
    assert!(raw["speeds"][0].as_array().unwrap().contains(&json!("24")));
    assert_eq!(raw["walls"].as_array().unwrap().len(), 7);
}

#[test]
fn uniform_full_line_class_is_ambiguous_without_picking_an_owner() {
    let d = domain();
    let mut f = facts();
    let mut second = f["laws"][0].clone();
    second["name"] = json!("bottom2");
    second["span"] = Value::Null;
    f["laws"].as_array_mut().unwrap().push(second);
    let raw: Value = serde_json::from_slice(
        &d.prepare_region_bridge(&serde_json::to_vec(&f).unwrap())
            .unwrap()
            .response(),
    )
    .unwrap();
    assert_eq!(raw["ambiguous"], json!([[0, 0, 2, 0], [2, 0, 8, 0]]));
    assert_eq!(raw["owners"], json!([[[4, 4, 4, 4, 1], "reflex"]]));
    f["laws"][1]["ratio"] = json!("2");
    assert_eq!(
        d.prepare_region_bridge(&serde_json::to_vec(&f).unwrap())
            .err()
            .as_deref(),
        Some("undetermined edge speed")
    );
}

#[test]
fn unresolved_spans_invalid_weights_and_fans_require_the_named_reference_path() {
    let d = domain();
    for (path, value, expected) in [
        (
            "/laws/0/span",
            Value::Null,
            "partial line class without span",
        ),
        ("/laws/0/ratio", json!("0"), "nonpositive arrival speed"),
        ("/laws/0/ratio", json!("-1/9"), "nonpositive arrival speed"),
        ("/laws/0/c", json!("1"), "unmatched arrival line"),
        ("/laws/0/n", json!(["0", "0"]), "zero line normal"),
        ("/fans/0/p", json!(["9", "9"]), "fan has no unique vertex"),
        (
            "/fans/0/supports/0",
            json!(["1", "1", "1"]),
            "invalid moving fan support",
        ),
        (
            "/scale",
            json!("999999999999999999999999"),
            "lattice coordinate outside skeleton range",
        ),
    ] {
        let mut f = facts();
        *f.pointer_mut(path).unwrap() = value;
        assert_eq!(
            d.prepare_region_bridge(&serde_json::to_vec(&f).unwrap())
                .err()
                .as_deref(),
            Some(expected),
            "{path}"
        );
    }
}
