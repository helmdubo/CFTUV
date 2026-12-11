use super::*;
use cftuv_core::rat::Rat;
use cftuv_domain_topology::{ArrivalLaw, RegionBridge};
use num_rational::BigRational as Q;
use num_traits::One;

type Loop = Vec<[Q; 2]>;

fn contour(points: &[(i64, i64)]) -> Loop {
    points
        .iter()
        .map(|(x, y)| [Q::from_integer((*x).into()), Q::from_integer((*y).into())])
        .collect()
}

fn sources(loop_: &Loop, selected: &[usize]) -> Vec<ArrivalLaw> {
    selected
        .iter()
        .map(|&i| {
            let [x, y] = &loop_[i];
            let [u, v] = &loop_[(i + 1) % loop_.len()];
            let n = [y - v, u - x];
            ArrivalLaw {
                name: format!("S{i}"),
                c: &n[0] * x + &n[1] * y,
                n,
                ratio: Q::one(),
                span: Some([[x.clone(), y.clone()], [u.clone(), v.clone()]]),
                rescaled: false,
            }
        })
        .collect()
}

fn rectangle(selected: &[usize]) -> RegionBridge {
    let boundary = contour(&[(0, 0), (4, 0), (4, 3), (0, 3)]);
    let laws = sources(&boundary, selected);
    RegionBridge::build(&[boundary], 1.into(), &laws, &[]).unwrap()
}

#[test]
fn partition_retains_edge_order_lines_owners_and_the_whole_budget() {
    let bridge = rectangle(&[2, 1, 3, 0]);
    let mut budget = preparation_budget("domain-A");
    let region = prepare_region("r", &bridge, &mut budget).unwrap();
    assert_eq!(region.region_id, "r");
    assert_eq!(region.crowded_chains, Some([0; 4]));
    assert_eq!(region.face_spec_ids.unwrap(), ["S0", "S1", "S2", "S3"]);
    let partition = region.partition.unwrap();
    assert_eq!(partition.polygon_doubled_area, 24.into());
    assert_eq!(partition.faces.len(), 4);
    let face = &partition.faces[1];
    assert_eq!(face.owner, [4, 0, 4, 3]);
    let line = face.line.as_ref().unwrap();
    assert_eq!(line.a, Rat::from_i64(-3));
    assert_eq!(line.c, Rat::from_i64(-12));
    assert_eq!(line.q, Rat::from_i64(9));
    assert_eq!(budget.cap, Some(1 << 23));
    assert_eq!(budget.articles(), [0, 1, 0, 0, 2, 8]);
    assert_eq!(budget.superlevel, "2");
}

#[test]
fn stationary_walls_are_kept_when_the_front_closes() {
    let mut budget = preparation_budget("domain-A");
    let region = prepare_region("r", &rectangle(&[0]), &mut budget).unwrap();
    assert_eq!(region.wall_edge_count, 3);
    assert_eq!(region.wall_spans.len(), 3);
    assert_eq!(region.face_spec_ids.unwrap(), ["S0"]);
    assert_eq!(region.partition.unwrap().faces.len(), 1);
    assert_eq!(budget.articles(), [0, 0, 0, 0, 1, 4]);
    assert_eq!(budget.superlevel, "1");
}

#[test]
fn exhausted_work_records_the_consumed_article_and_the_domain() {
    let mut budget = preparation_budget("domain-A");
    budget.cap = Some(0);
    let failure = prepare_region("r", &rectangle(&[0, 1, 2, 3]), &mut budget).unwrap_err();
    let RegionFailure::Refused(reason) = failure else {
        panic!("missing domain refusal")
    };
    assert_eq!(
        reason.outcome,
        "EXACT_CANONICALIZATION_WORK_BUDGET_EXHAUSTED"
    );
    assert_eq!(reason.detail, "EXACT_CANONICALIZATION_WORK_BUDGET_EXHAUSTED stage=PREPARE operation=COPRIME_BASIS radicand_bits=4 cap=0 spent=1 modular_squarings=0 gcd_operations=1 miller_rabin_rounds=0 pollard_attempts=0 radical_materializations=0 exact_position_hydrations=0 domain=domain-A superlevel=");
    assert_eq!(budget.articles(), [0, 1, 0, 0, 0, 0]);
}

#[test]
fn non_square_speeds_use_one_domain_memory_on_every_thread() {
    let boundary = contour(&[(0, 0), (5, 0), (4, 3), (0, 4)]);
    let laws = sources(&boundary, &[0, 1, 2, 3]);
    let bridge = RegionBridge::build(&[boundary], 1.into(), &laws, &[]).unwrap();
    let solve = || {
        let mut budget = preparation_budget("domain-A");
        let region = prepare_region("r", &bridge, &mut budget).unwrap();
        assert_eq!(budget.articles(), [0, 20, 0, 0, 5, 12]);
        assert_eq!(budget.superlevel, "4");
        let partition = region.partition.unwrap();
        assert_eq!(partition.polygon_doubled_area, 31.into());
        partition
    };
    let expected = solve();
    std::thread::scope(|scope| {
        let threads: Vec<_> = (0..12).map(|_| scope.spawn(solve)).collect();
        for thread in threads {
            assert_eq!(thread.join().unwrap(), expected);
        }
    });
}
