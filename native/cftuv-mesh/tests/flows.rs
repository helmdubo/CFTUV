//! `cftuv_mesh::flows` (STATION_FLOWS_NATIVE_V1) on small chains: the order of a use with its restarts and skips, the steps and radicands of a bend, and
//! the runs with their lengths by number. The parity with `stations._flow_tables` is `tests/test_native_station_flows.py`.

use cftuv_canon::{CanonMemory, WorkBudget};
use cftuv_core::exact::ExactCtx;
use cftuv_core::num::IBig;
use cftuv_core::products::ProductMemo;
use cftuv_core::rat::Rat;
use cftuv_core::sqrt_sum::{SignCounts, SqrtSum};
use cftuv_mesh::flows::{order_or_reason, radicals, use_runs, use_steps, FlowEdge, Ordered, Skip};

fn edge(start: (i64, i64), end: (i64, i64), names: (Option<&str>, Option<&str>)) -> FlowEdge {
    FlowEdge {
        start: [IBig::from(start.0), IBig::from(start.1)],
        end: [IBig::from(end.0), IBig::from(end.1)],
        start_name: names.0.map(str::to_string),
        end_name: names.1.map(str::to_string),
    }
}

fn names(items: &[&str]) -> Vec<String> {
    items.iter().map(|item| item.to_string()).collect()
}

fn equals(value: &SqrtSum, rational: Rat) -> bool {
    value.add(&SqrtSum::rational(&rational.mul(&Rat::from_i64(-1)))).is_zero()
}

#[test]
fn the_order_of_a_use_names_its_restarts_and_its_skips() {
    let vertices = names(&["a", "b", "c", "d"]);
    let against = edge((2, 0), (1, 0), (Some("c"), Some("b")));
    let along = edge((0, 0), (1, 0), (Some("a"), Some("b")));
    let found = order_or_reason(&vertices, false, &[against, along]).unwrap();
    assert_eq!(found, vec![Ordered { edge: 1, along: true, restart: false }, Ordered { edge: 0, along: false, restart: false }]);
    // the first edge of the chain is not in the loop: the order starts with a restart
    let found = order_or_reason(&vertices, false, &[edge((2, 0), (1, 0), (Some("c"), Some("b")))]).unwrap();
    assert_eq!(found, vec![Ordered { edge: 0, along: false, restart: true }]);
    assert_eq!(order_or_reason(&vertices, false, &[edge((0, 0), (1, 0), (None, Some("b")))]).unwrap_err(), Skip::EdgeVertexUnnamed);
    // a pair met twice is ambiguous; an edge named twice too
    assert_eq!(order_or_reason(&names(&["a", "b", "a"]), false, &[edge((0, 0), (1, 0), (Some("a"), Some("b")))]).unwrap_err(), Skip::EdgePairUnresolved);
    let twice = [edge((0, 0), (1, 0), (Some("a"), Some("b"))), edge((0, 0), (1, 0), (Some("a"), Some("b")))];
    assert_eq!(order_or_reason(&vertices, false, &twice).unwrap_err(), Skip::EdgePairUnresolved);
    assert_eq!([Skip::UseNotInSnapshot.index(), Skip::EdgeVertexUnnamed.index(), Skip::EdgePairUnresolved.index()], [0, 1, 2]);
}

#[test]
fn a_bend_is_two_runs_and_the_lengths_are_numbered_as_the_reference_makes_them() {
    let vertices = names(&["v0", "v1", "v2", "v3"]);
    let edges = [
        edge((0, 0), (1, 0), (Some("v0"), Some("v1"))),
        edge((1, 0), (2, 0), (Some("v1"), Some("v2"))),
        edge((2, 0), (2, 3), (Some("v2"), Some("v3"))),
    ];
    let ordered = order_or_reason(&vertices, false, &edges).unwrap();
    let gram = [Rat::one(), Rat::zero(), Rat::one()];
    let mut radicands = Vec::new();
    let steps = use_steps(&edges, &ordered, &gram, &mut radicands);
    assert_eq!(steps.iter().map(|step| step.run).collect::<Vec<_>>(), vec![0, 0, 1]);
    assert_eq!(steps.iter().map(|step| step.covector.is_some()).collect::<Vec<_>>(), vec![true, false, true]);
    // `1/|d|^2` of a new run, then `|d|^2` of every edge
    let one = Rat::one();
    let nine = Rat::from_i64(9);
    assert_eq!(radicands, vec![one.clone(), one.clone(), one, Rat::one().div(&nine).unwrap(), nine]);
    let mut memory = CanonMemory::new();
    let mut budget = WorkBudget::unlimited();
    let mut counts = SignCounts::default();
    let mut products = ProductMemo::new();
    let mut ctx = ExactCtx { memory: &mut memory, budget: &mut budget, counts: &mut counts, products: &mut products };
    let roots = radicals(&mut ctx, &radicands).unwrap();
    let mut lengths = Vec::new();
    let (runs, end) = use_runs(&steps, &mut roots.into_iter(), &mut lengths, None).unwrap();
    assert_eq!(runs.len(), 2);
    assert_eq!((runs[0].edges.clone(), runs[1].edges.clone()), (vec![0, 1], vec![2]));
    // zero, 1, 2, 5: the second run starts at 2 with `1/3` as its inverse length
    assert_eq!((runs[0].s_origin, runs[1].s_origin, end, lengths.len()), (0, 2, 3, 4));
    assert!(equals(&lengths[2], Rat::from_i64(2)) && equals(&lengths[3], Rat::from_i64(5)));
    assert!(equals(&runs[1].inverse, Rat::one().div(&Rat::from_i64(3)).unwrap()));
    // a use that continues the flow starts from the length it is given, and the radicals that ran out are `None`
    let (more, _end) = use_runs(&steps[..1], &mut [SqrtSum::rational(&Rat::one()), SqrtSum::rational(&Rat::one())].into_iter(), &mut lengths, Some(end)).unwrap();
    assert_eq!(more[0].s_origin, end);
    assert!(use_runs(&steps, &mut std::iter::empty(), &mut lengths, None).is_none());
}
