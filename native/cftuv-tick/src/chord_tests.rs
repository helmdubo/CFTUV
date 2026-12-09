//! TICK_CHORD_OFFSET_V1: the chain station plans of a request chord on the wire's facts (`chord::station_plans_at`). Synthetic facts only.

use std::sync::Arc;

use cftuv_core::num::IBig;
use cftuv_core::rat::Rat;
use cftuv_prepared::{Chain, ChainUse, NeighbourFace, PreparedDomainV1, SourceFace, StationLaw};
use cftuv_station::{chain_station_plans, ChainIn, ChainKind, Disposition, Input, SurfaceFace};

use crate::chord::{station_plans_at, ChordPlans, CHORD_PLANS_DECLINED};
use crate::Decline;

fn rat(numerator: i64, denominator: i64) -> Rat {
    Rat::new(IBig::from(numerator), IBig::from(denominator)).unwrap()
}

fn names(values: &[&str]) -> Vec<String> {
    values.iter().map(|value| (*value).to_owned()).collect()
}

/// One source face `f0` of patch `p0`, an open chain `c0` of the domain along its bottom edge (a bend at `v1`) and a vertex without a position.
fn wire() -> PreparedDomainV1 {
    let mut value = crate::domain_tests::domain();
    let domain = value.identity.patch_domain_id.clone();
    value.snapshot.vertices = vec![
        ("v0".into(), Some([0.0, 0.0, 0.0])),
        ("v1".into(), Some([1.0, 0.0005, 0.0])),
        ("v2".into(), Some([2.0, 0.0, 0.0])),
        ("v3".into(), Some([2.0, 1.0, 0.0])),
        ("v4".into(), None),
    ];
    value.snapshot.faces = vec![(
        SourceFace { face_id: "f0".into(), patch_id: "p0".into(), vertex_cycle: names(&["v0", "v1", "v2", "v3"]), edge_cycle: vec![] },
        [0.0, 0.0, 1.0],
    )];
    value.snapshot.chains = vec![Chain { chain_id: "c0".into(), closed: false, vertices: names(&["v0", "v1", "v2"]), edges: vec![] }];
    value.snapshot.uses = vec![ChainUse {
        use_id: "u0".into(),
        chain_id: "c0".into(),
        owner_patch_id: "p0".into(),
        patch_domain_id: domain,
        loop_id: None,
        orientation: "A_START_TO_END".into(),
    }];
    value
}

fn law() -> StationLaw {
    StationLaw { full: true, bend: rat(1, 1000), kinds: names(&["PHYSICAL_DECAL_SOURCE"]).into_iter().map(Arc::from).collect(), corners: vec![], neighbours: vec![] }
}

fn neighbour(id: &str, vertices: &[&str], positions: Vec<Option<[f64; 3]>>) -> NeighbourFace {
    NeighbourFace { face_id: Arc::from(id), patch_id: Arc::from("p1"), vertices: vertices.iter().map(|vertex| Arc::from(*vertex)).collect(), positions }
}

/// The law called on the input the wire describes, built by hand (vertices interned in the order of the snapshot, which is their id order).
fn direct(chord: &Rat) -> ChordPlans {
    let point = |x: f64, y: f64| [x, y, 0.0];
    let input = Input {
        vertex_rank: vec![0, 1, 2, 3, 4],
        face_rank: vec![0],
        chain_rank: vec![0],
        full: true,
        source_positions: vec![(0, point(0.0, 0.0)), (1, point(1.0, 0.0005)), (2, point(2.0, 0.0)), (3, point(2.0, 1.0))],
        surface_faces: vec![SurfaceFace { id: 0, patch: 0, cycle: vec![0, 1, 2, 3] }],
        neighbours: vec![],
        corner_vertices: vec![],
        chains: vec![ChainIn { id: 0, kind: ChainKind::DecalSource, closed: false, vertices: vec![0, 1, 2] }],
        domain_chains: vec![0],
        budget: (chord.numerator().clone(), IBig::from(chord.denominator().clone())),
        bend: (IBig::from(1), IBig::from(1000)),
        float_limit: cftuv_core::pyfloat::rat_to_f64(&chord.mul(chord)).unwrap(),
    };
    let answer = chain_station_plans(&input).unwrap();
    let vertex = ["v0", "v1", "v2", "v3", "v4"];
    let mut free: Vec<String> = answer
        .plans
        .iter()
        .flat_map(|plan| plan.stations.iter().filter(|station| station.disposition == Disposition::Free).map(|station| vertex[input.chains[plan.chain].vertices[station.ordinal] as usize].to_owned()))
        .collect();
    free.sort();
    free.dedup();
    // one source face: no inert pair of faces
    ChordPlans { free, plans: answer.plans.len(), inert: Vec::new() }
}

#[test]
fn the_plans_at_a_chord_are_the_laws_on_the_facts_of_the_wire() {
    for chord in [rat(1, 800), rat(1, 200), rat(1, 8), rat(1, 100_000)] {
        assert_eq!(station_plans_at(&wire(), &law(), &chord).unwrap(), direct(&chord), "{chord:?}");
    }
    // a bend of half a millimetre over a metre: a chord of an eighth of a metre frees the bend, a hundredth of a millimetre keeps it
    assert_eq!(direct(&rat(1, 8)).plans, 1);
    assert_ne!(direct(&rat(1, 8)), direct(&rat(1, 100_000)));
}

fn declined(value: &PreparedDomainV1, law: &StationLaw) -> String {
    station_plans_at(value, law, &rat(1, 800)).unwrap_err().reason()
}

#[test]
fn an_answer_that_would_depend_on_the_order_of_the_snapshots_sets_is_declined_by_name() {
    let prefix = format!("UNSUPPORTED:{CHORD_PLANS_DECLINED}: ");
    let mut value = wire();
    value.snapshot.vertices.insert(1, ("v0".into(), Some([0.0, 0.0, 1.0])));
    assert_eq!(declined(&value, &law()), format!("{prefix}a source vertex id is repeated"));
    let mut value = wire();
    let face = value.snapshot.faces[0].clone();
    value.snapshot.faces.push(face);
    assert_eq!(declined(&value, &law()), format!("{prefix}a source face id is repeated"));
    // seam neighbour faces: a repeated id, a position the law's reader refuses, two positions of a vertex without a source position
    let with = |neighbours: Vec<NeighbourFace>| StationLaw { neighbours, ..law() };
    let twice = with(vec![neighbour("n0", &["v4"], vec![Some([3.0, 0.0, 0.0])]), neighbour("n0", &["v4"], vec![Some([3.0, 0.0, 0.0])])]);
    assert_eq!(declined(&wire(), &twice), format!("{prefix}a seam neighbour face id is repeated"));
    let unread = with(vec![neighbour("n0", &["v4"], vec![None])]);
    assert_eq!(declined(&wire(), &unread), format!("{prefix}the seam neighbour face n0 has a position that is not a LocalPoint3V1"));
    let apart = with(vec![neighbour("n0", &["v4"], vec![Some([3.0, 0.0, 0.0])]), neighbour("n1", &["v4"], vec![Some([3.0, 1.0, 0.0])])]);
    assert_eq!(declined(&wire(), &apart), format!("{prefix}two seam neighbour positions of the vertex v4"));
    // the same point (a signed zero is zero), a vertex with a source position, a neighbour face the law skips (a source face's id): answered
    for neighbours in [
        vec![neighbour("n0", &["v4"], vec![Some([3.0, 0.0, 0.0])]), neighbour("n1", &["v4"], vec![Some([3.0, -0.0, 0.0])])],
        vec![neighbour("n0", &["v1"], vec![Some([3.0, 0.0, 0.0])]), neighbour("n1", &["v1"], vec![Some([3.0, 1.0, 0.0])])],
        vec![neighbour("f0", &["v4"], vec![Some([3.0, 0.0, 0.0])]), neighbour("n1", &["v4"], vec![Some([3.0, 1.0, 0.0])])],
    ] {
        assert!(station_plans_at(&wire(), &with(neighbours), &rat(1, 800)).is_ok());
    }
}

#[test]
fn a_chain_kind_or_a_law_decline_is_named_and_a_kind_per_chain_is_a_fact_of_the_wire() {
    let prefix = format!("UNSUPPORTED:{CHORD_PLANS_DECLINED}: ");
    let other = StationLaw { kinds: vec![Arc::from("PHYSICAL_HOLE")], ..law() };
    assert_eq!(declined(&wire(), &other), format!("{prefix}a chain kind the law's port does not know: PHYSICAL_HOLE"));
    let none = StationLaw { kinds: vec![], ..law() };
    assert!(matches!(station_plans_at(&wire(), &none, &rat(1, 800)), Err(Decline::Input(text)) if text.starts_with("STATION_LAW_KINDS: 0 chain kinds for 1")));
    // the law's own decline, by its text
    let mut value = wire();
    let chain = value.snapshot.chains[0].clone();
    value.snapshot.chains.push(chain);
    let both = StationLaw { kinds: vec![Arc::from("PHYSICAL_DECAL_SOURCE"), Arc::from("PHYSICAL_DECAL_SOURCE")], ..law() };
    assert_eq!(declined(&value, &both), format!("{prefix}two physical chains share an id"));
}
