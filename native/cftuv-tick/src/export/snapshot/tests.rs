use super::token::{typed, Part::N};
use super::*;
use cftuv_angular::Reflex;
use cftuv_core::codec::Value;
use cftuv_prepared::Law;

fn request() -> Request {
    Request {
        revision: "host-source:abc:fixture".into(),
        alpha: "0.25".into(),
        density: Some(2),
        orders: vec!["NATIVE".into(); 4],
        code_identity: "test".into(),
        ..Default::default()
    }
}

fn polygon(points: &[[f64; 2]]) -> PatchFacts {
    let n = points.len() as i64;
    let mut p = PatchFacts {
        id: 7,
        ..Default::default()
    };
    let mut boundary = Loop {
        kind: "OUTER".into(),
        corners: vec![],
        chains: vec![],
    };
    for (i, &[x, y]) in points.iter().enumerate() {
        let i = i as i64;
        let (a, b) = ((i + n - 1) % n, (i + 1) % n);
        p.vertices.push((i, [x, y, 0.]));
        p.edges.push((i, [i, b]));
        boundary.corners.push([a, i, i]);
        boundary.chains.push(Chain {
            source: i,
            source_closed: false,
            neighbour: "MESH_BORDER".into(),
            closed: false,
            vertices: vec![i, b],
            edges: vec![i],
        });
        p.selected.push(i);
    }
    for i in 1..n - 1 {
        p.triangles.push(Triangle {
            id: i,
            face: 9,
            vertices: [0, i, i + 1],
            edges: [
                Some(i),
                (i + 2 == n).then_some(n - 1),
                (i == 1).then_some(0),
            ],
            normal: [0., 0., 1.],
        });
    }
    p.faces.push(Face {
        id: 9,
        vertices: (0..n).collect(),
        edges: (0..n).collect(),
        normal: [0., 0., 1.],
        triangles: (1..n - 1).collect(),
    });
    p.loops.push(boundary);
    p
}

fn square() -> PatchFacts {
    polygon(&[[0., 0.], [4., 0.], [4., 4.], [0., 4.]])
}

fn refusal(p: &PatchFacts, r: &Request) -> String {
    match build(p, r) {
        Err(MetricFailure::Refused { outcome, .. }) => outcome,
        _ => panic!("expected a named refusal"),
    }
}

#[test]
fn host_labels_and_policy_signature_follow_the_frozen_contract() {
    assert_eq!(
        typed(
            "patch-domain",
            "host-source:abc:площадь\"\\\n\u{8}\u{1}",
            &[N(7)]
        ),
        "host-v0:patch-domain:c54b21c88591bf150e4fa1a6"
    );
    let mut p = square();
    let mut r = request();
    let a = build(&p, &r).unwrap();
    assert_eq!(
        a.identity.patch_domain_id,
        "host-v0:patch-domain:20fc975937c74c58171fb122"
    );
    assert_eq!(
        a.identity.decal_request_id,
        "host-v0:decal-request-density:f45ecf342690cad360974787"
    );
    assert_eq!(a.topology.selected.len(), 4);
    assert_eq!(a.topology.terminals.len(), 8);
    assert_eq!(a.topology.constraints.len(), 5);
    p.vertices.reverse();
    p.edges.reverse();
    p.selected.reverse();
    p.triangles.reverse();
    r.stretch = Some([2, 10]);
    r.reach = Some([1, 2]);
    r.slide = Some([1, 256]);
    let b = build(&p, &r).unwrap();
    assert_eq!(a.snapshot, b.snapshot);
    assert_eq!(a.identity, b.identity);
    assert_eq!(a.laws, b.laws);
    r.stretch = Some([42, 100]);
    r.reach = Some([3, 4]);
    r.slide = Some([1, 32]);
    r.alpha = "1e-1".into();
    let changed = build(&p, &r).unwrap();
    assert_eq!(
        changed.identity.decal_request_id,
        "host-v0:decal-request-slide:99cb53d90f02e360c211ce4d"
    );
    assert_eq!(
        changed.laws[2].1,
        Law::Value(Value::Frac(Rat::reduced(1.into(), 10u32.into())))
    );
    assert_eq!(a.snapshot, changed.snapshot);
}

#[test]
fn self_seam_keeps_two_opposite_uses_of_one_source() {
    let mut p = square();
    p.selected = vec![0];
    p.loops[0].chains[0].neighbour = "SEAM_SELF".into();
    assert_eq!(
        refusal(&p, &request()),
        "ENVELOPE_DEBUG_SELF_SEAM_USE_PAIR_UNAVAILABLE"
    );
    let mut other = p.loops[0].chains[0].clone();
    other.vertices.reverse();
    p.loops.push(Loop {
        kind: "HOLE".into(),
        corners: vec![],
        chains: vec![other],
    });
    let x = build(&p, &request()).unwrap();
    let pair: Vec<_> = x
        .snapshot
        .uses
        .iter()
        .filter(|u| x.topology.selected.contains(&u.use_id))
        .collect();
    assert_eq!(pair.len(), 2);
    assert_ne!(pair[0].orientation, pair[1].orientation);
    assert_eq!(pair[0].chain_id, pair[1].chain_id);
    assert_ne!(pair[0].loop_id, pair[1].loop_id);
    assert_eq!(x.topology.record_lineage[&pair[0].chain_id].len(), 4);
}

#[test]
fn seam_ring_is_narrowed_to_vertices_internal_to_the_seam() {
    let mut p = square();
    for c in &mut p.loops[0].chains[..2] {
        c.neighbour = "PATCH".into();
    }
    for id in [0, 1, 2] {
        p.neighbours.push(Neighbour {
            id,
            patch: 8,
            vertices: vec![id, 5, 6],
            positions: vec![p.vertices[id as usize].1, [1., 1., 1.], [2., 2., 1.]],
        });
    }
    let x = build(&p, &request()).unwrap();
    assert_eq!(x.station_law.neighbours.len(), 1);
    assert!(x.station_law.neighbours[0].face_id.ends_with(":1"));
}

#[test]
fn physical_chain_selection_and_inconsistent_triangle_sides_are_refused() {
    let mut p = square();
    p.selected.clear();
    assert_eq!(refusal(&p, &request()), "ENVELOPE_DEBUG_EMPTY_SELECTION");
    p.selected.push(99);
    assert_eq!(
        refusal(&p, &request()),
        "ENVELOPE_DEBUG_SELECTED_EDGE_UNKNOWN"
    );
    p.selected = vec![1];
    let mut ring = p.loops[0].chains[0].clone();
    ring.closed = true;
    ring.source_closed = true;
    ring.vertices = vec![2, 1, 0, 3, 2];
    ring.edges = vec![1, 0, 3, 2];
    p.loops[0].chains = vec![ring];
    assert_eq!(
        refusal(&p, &request()),
        "ENVELOPE_DEBUG_PARTIAL_CHAIN_SELECTION_UNSUPPORTED"
    );
    p.selected = vec![0, 1, 2, 3];
    let x = build(&p, &request()).unwrap();
    assert_eq!(
        x.snapshot.chains[0].chain_id,
        "host-v0:physical-chain:a943f7cced952d8cc9e286b5"
    );
    assert!(x.topology.terminals.is_empty());
    p.triangles[0].edges[2] = Some(2);
    assert_eq!(
        refusal(&p, &request()),
        "ENVELOPE_DEBUG_ANALYSIS_SNAPSHOT_INVALID"
    );
}

#[test]
fn owner_reflex_turn_survives_a_split_of_a_closed_chain() {
    let mut p = polygon(&[[0., 0.], [4., 0.], [4., 2.], [2., 2.], [2., 4.], [0., 4.]]);
    let (x, _) = resolve(&p, &request(), ScaleLaw::default(), false).unwrap();
    assert_eq!(x.topology.corners.len(), 1);
    assert_eq!(
        x.topology.corners[0].id,
        "host-v0:corner-relation:dd0a593d9672bdeb9a25227a"
    );
    for chain in &mut p.loops[0].chains {
        chain.source = 0;
        chain.source_closed = true;
    }
    p.loops[0].corners = vec![[0, 0, 3]];
    let (y, metric) = resolve(&p, &request(), ScaleLaw::default(), false).unwrap();
    assert_eq!(y.topology.corners.len(), 1);
    let c = &y.topology.corners[0];
    assert_eq!(c.id, "host-v0:corner-relation:7a978162801121e40d6a8c2e");
    assert_eq!(c.angle.as_ref().unwrap().lower, ["1", "2"]);
    assert_eq!(x.topology.turns, y.topology.turns);
    assert_eq!(y.station_law.corners.len(), 1);
    assert_eq!(y.topology.declarations.len(), 2);
    let mut input = build(&p, &request()).unwrap();
    let counters = angles(&mut input, &p, &metric).unwrap();
    assert_eq!(counters["ANGULAR_CORNERS_OFF_JUNCTION"], 1);
    assert_eq!(counters["ANGULAR_CUT_VERTICES_CONSIDERED"], 6);
    assert_eq!(counters["ANGULAR_CUT_REFLEX_RELATIONS"], 1);
}

#[test]
fn exact_and_certified_decimal_turns() {
    let turn = |a, b| Reflex {
        incoming_normal: [Rat::one(), Rat::zero()],
        outgoing_normal: [Rat::from_i64(a), Rat::from_i64(b)],
        turn_orientation: 1,
        norm_left: Rat::one(),
        norm_right: Rat::from_i64(a * a + b * b),
        dot: Rat::from_i64(a),
        owner_cross: Rat::from_i64(b),
        gram_det: Rat::one(),
        before_measure: vec![],
    };
    let exact = measure::certify(&turn(-1, 1)).unwrap();
    assert_eq!(exact.lower, ["3", "4"]);
    assert_eq!(exact.upper, exact.lower);
    let near = measure::certify(&turn(2, 1)).unwrap();
    assert_eq!(
        near.lower,
        ["36895904412608318543850269", "250000000000000000000000000"]
    );
    assert_eq!(
        near.upper,
        [
            "147583617650433274175401077",
            "1000000000000000000000000000"
        ]
    );
    let mut inconsistent = turn(1, 1);
    inconsistent.turn_orientation = -1;
    assert!(measure::certify(&inconsistent).is_err());
}

#[test]
fn defects_precede_grid_admission_and_exact_contacts_are_distinct() {
    let mut p = polygon(&[[0., 0.], [4., 0.], [4., 4.], [2., 1e-6], [0., 4.]]);
    assert_eq!(refusal(&p, &request()), "SOURCE_T_VERTEX");
    p.vertices[3].1[1] = 0.;
    assert!(build(&p, &request()).is_ok());
    let crossing = polygon(&[[0., 0.], [4., 4.], [0., 4.], [4., 0.]]);
    assert_eq!(
        refusal(&crossing, &request()),
        "SOURCE_FACE_SELF_INTERSECTION"
    );
}
