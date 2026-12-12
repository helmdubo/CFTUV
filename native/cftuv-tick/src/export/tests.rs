use super::*;
use cftuv_core::rat::Rat;
use cftuv_domain_topology::{ArrivalLaw, RegionBridge};
use num_rational::BigRational as Q;
use num_traits::One;

fn identity() -> [Rat; 4] {
    [Rat::one(), Rat::zero(), Rat::zero(), Rat::one()]
}

#[test]
fn before_the_hole_channel_the_failed_face_names_its_crowded_edge_and_later_break() {
    let contours = [
        contour(&[(0, 0), (10, 0), (10, 10), (0, 10)]),
        contour(&[(3, 3), (3, 6), (6, 6), (6, 3)]),
    ];
    let laws = sources(&contours[0], &[0]);
    let bridge = RegionBridge::build(&contours, 128.into(), &laws, &[]).unwrap();
    let moving = walls::creep(
        &bridge,
        &contours,
        &laws,
        &identity(),
        &mut RetryReport::default(),
    )
    .unwrap();
    let mut budget = preparation_budget("domain-A");
    let mut state = Exact::default();
    let mut ctx = state.ctx(&mut budget);
    assert!(matches!(
        region::run("r", &bridge, &bridge, &mut ctx),
        Err(AttemptFailure::Incomplete(_))
    ));
    let Err(AttemptFailure::Incomplete(RegionFailure::Refused(failure))) =
        region::run("r", &moving, &bridge, &mut ctx)
    else {
        panic!("the creeping wall alone must leave a face open");
    };
    assert_eq!(failure.outcome, "FACES_DID_NOT_ASSEMBLE");
    assert_eq!(
        failure.detail,
        "r: FaceOutcome.FACE_CHAIN_DOES_NOT_CLOSE; ребро (0, 0) -> (1280, 0): \
         1 участников в трёх и более точках из 7: [(384, 768, 768, 768)]; \
         затем отказ другого ребра (FACE_CHAIN_DOES_NOT_CLOSE): \
         ребро (0, 1280) -> (0, 0): концов цепочки 2 и 1, нужно по 1"
    );
    assert_eq!(budget.articles(), [0, 0, 0, 0, 3, 136]);
    assert_eq!(budget.superlevel, "6");
}

#[test]
fn opening_a_shadow_channel_is_the_last_attempt_on_the_same_budget() {
    let contours = [
        contour(&[(0, 0), (10, 0), (10, 10), (0, 10)]),
        contour(&[(3, 3), (3, 6), (6, 6), (6, 3)]),
    ];
    let laws = sources(&contours[0], &[0]);
    let bridge = RegionBridge::build(&contours, 128.into(), &laws, &[]).unwrap();
    let input = RegionInput {
        id: "r",
        bridge: &bridge,
        contours: &contours,
        laws: &laws,
        inverse_gram: &identity(),
        scale: &128.into(),
        fans: &[],
    };
    let mut budget = preparation_budget("domain-A");
    let mut report = RetryReport::default();
    let region = input.prepare(&mut budget, &mut report).unwrap();
    assert_eq!(report.channels, 1);
    assert_eq!(report.refused_channels, 0);
    assert_eq!(report.creeping_walls, 10);
    assert_eq!(report.min_distance_micro, 6708204);
    assert_eq!(region.face_spec_ids.unwrap(), ["S0"]);
    assert_eq!(region.wall_edge_count, 10);
    assert!(region.wall_spans.contains(&vec![760, 768, 1016, 1280]));
    assert!(region.wall_spans.contains(&vec![1032, 1280, 768, 760]));
    assert_eq!(
        region.partition.unwrap().polygon_doubled_area,
        2967488.into()
    );
    assert_eq!(budget.articles(), [408, 6, 62, 0, 10, 326]);
    assert_eq!(budget.superlevel, "12");
}

#[test]
fn channels_never_cut_a_hole_that_carries_a_source() {
    let contours = [
        contour(&[(0, 0), (10, 0), (10, 10), (0, 10)]),
        contour(&[(3, 3), (3, 6), (6, 6), (6, 3)]),
    ];
    let mut laws = sources(&contours[0], &[0]);
    laws.extend(sources(&contours[1], &[1]));
    let bridge = RegionBridge::build(&contours, 128.into(), &laws, &[]).unwrap();
    let input = RegionInput {
        id: "r",
        bridge: &bridge,
        contours: &contours,
        laws: &laws,
        inverse_gram: &identity(),
        scale: &128.into(),
        fans: &[],
    };
    let mut report = RetryReport::default();
    assert_eq!(
        channels::channel_holes(&input, &mut report).unwrap(),
        contours
    );
    assert_eq!(report.channels, 0);
    assert_eq!(report.refused_channels, 1);
}

#[test]
fn t_cut_is_only_inserted_after_stationary_failure_and_costs_are_added() {
    let contours = [contour(&[(0, 0), (2, 0), (4, 0), (4, 3), (0, 3)])];
    let laws = sources(&contours[0], &[0]);
    let bridge = RegionBridge::build(&contours, 128.into(), &laws, &[]).unwrap();
    let mut budget = preparation_budget("domain-A");
    let mut report = RetryReport::default();
    let input = RegionInput {
        id: "r",
        bridge: &bridge,
        contours: &contours,
        laws: &laws,
        fans: &[],
        scale: &128.into(),
        inverse_gram: &identity(),
    };
    let region = input.prepare(&mut budget, &mut report).unwrap();
    assert_eq!(report.creeping_walls, 5);
    assert_eq!(report.notches, 1);
    assert_eq!(report.counters().count(), 2);
    assert_eq!(region.wall_edge_count, 4);
    assert_eq!(region.wall_spans.len(), 5);
    assert!(region.wall_spans.contains(&vec![256, 0, 256, -1]));
    assert_eq!(region.face_spec_ids.unwrap(), ["S0"]);
    assert_eq!(
        region.partition.unwrap().polygon_doubled_area,
        393472.into()
    );
    assert_eq!(budget.articles(), [174, 1, 12, 0, 6, 33]);
    assert_eq!(budget.superlevel, "5");
    let mut limited = preparation_budget("domain-A");
    limited.cap = Some(8);
    let RegionFailure::Refused(failure) = input.prepare(&mut limited, &mut report).unwrap_err()
    else {
        panic!()
    };
    assert_eq!(
        failure.outcome,
        "EXACT_CANONICALIZATION_WORK_BUDGET_EXHAUSTED"
    );
    assert!(limited.spent() > 8);
}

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
