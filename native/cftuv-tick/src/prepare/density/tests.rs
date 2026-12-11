use super::*;
use crate::prepare::DomainFacts;
use cftuv_core::rat::Rat;
use cftuv_density::density_raw_frontend_v1::evaluate_raw_density_batch;
use cftuv_domain_topology::{Angle, Corner, Metric, PreparedSupports, SourcePreparation};
use cftuv_prepared::{Admission, Frame};
use serde_json::json;
use sha2::{Digest, Sha256};
use std::sync::Arc;

// A -> B -> Z with an incident owner triangle. Both the original and snapped
// charts come from bind_metric, and the raw laws derive the normals.
struct Patch {
    facts: DomainFacts,
    supports: PreparedSupports,
    corner: Corner,
}

impl Patch {
    fn new(dx: i64, dy: i64, gram_y: i64, excess: (u32, u32)) -> Self {
        let zero = Rat::zero;
        let one = Rat::one;
        let frame = Frame {
            kind: "RationalAffinePlanarMetricV2".into(),
            chart_orientation: "COORDINATE_CCW_MATCHES_OWNER_PATCH".into(),
            origin: [zero(), zero(), zero()],
            basis_a: [one(), zero(), zero()],
            basis_b: [zero(), one(), zero()],
            gram: [one(), zero(), zero(), Rat::from_i64(gram_y)],
            inverse_gram: [one(), zero(), zero(), Rat::new(1.into(), gram_y.into()).unwrap()],
            plane_normal: None,
            source_normal: None,
            lattice_scale: Some(one()),
            coordinates: vec![
                ("a".into(), zero(), zero()),
                ("b".into(), one(), zero()),
                ("z".into(), Rat::from_i64(dx + 1), Rat::from_i64(dy)),
            ],
        };
        let facts = DomainFacts {
            identity: Default::default(),
            snapshot: Default::default(),
            frame,
            admission: Admission {
                planar_metric: true,
                certificate: String::new(),
                planarity: None,
                stretch: None,
                boundary_overlaps: 0,
                width: None,
            },
            grid: Default::default(),
            station_law: Default::default(),
            surface: None,
            opposed: vec![],
            laws: vec![],
            shell_counters: vec![],
            shell_lines: vec![],
        };
        let source = serde_json::from_value(json!({
            "request":"req","domain":"domain","selected":["u","v"],
            "domains":{"domain":{"owner":"p","sectors":[["u","s"],["v","s"]]}},
            "uses":{"u":{"chain":"a","domain":"domain","orientation":"A_START_TO_END","launch":"ab"},
                    "v":{"chain":"z","domain":"domain","orientation":"A_START_TO_END","launch":"bz"}},
            "chains":{"a":{"vertices":["a","b"],"edges":["ab"],"closed":false,"lineage":["a"]},
                      "z":{"vertices":["b","z"],"edges":["bz"],"closed":false,"lineage":["z"]}},
            "angular_sectors":{"s":{"domain":"domain","uses":["u","v"]}},
            "corners":[{"id":"corner","sector":"s","vertex":"b","angle":null}],
            "junctions":[],"terminals":[]
        }))
        .unwrap();
        let chart = Arc::new(SourcePreparation::compile(source).unwrap())
            .bind_metric(Metric {
                base_scale: 1,
                band: false,
                gram: &facts.frame.gram,
                coordinates: &facts.frame.coordinates,
            })
            .unwrap();
        let declarations = serde_json::from_value(json!({
            "edges":{"ab":["a","b"],"bz":["b","z"],"za":["z","a"]},
            "faces":[{"id":"F","patch":"p","vertices":["a","b","z"],"edges":["ab","bz","za"]}],
            "domain":"domain","owner_patch":"p","metric_id":"m","orientation_sign":1,
            "density":true,"chart_ends":[],"declarations":{}
        }))
        .unwrap();
        let supports = PreparedSupports::from_facts(Arc::new(chart), declarations).unwrap();
        let value = [excess.0.to_string(), excess.1.to_string()];
        let corner = Corner {
            id: "corner".into(),
            vertex: "b".into(),
            sector: "s".into(),
            angle: Some(Angle {
                lower: value.clone(),
                upper: value,
                lower_kind: Endpoint::Closed,
                upper_kind: Endpoint::Closed,
            }),
        };
        Self { facts, supports, corner }
    }

    fn input<'a>(&'a self, spec_id: &'a str, q: u8, bucket: u8) -> DensityInput<'a> {
        DensityInput {
            supports: &self.supports,
            facts: &self.facts,
            relation: &self.corner,
            first: "u",
            last: "v",
            orientation: 1,
            spec_id,
            selection_id: "sel",
            q,
            bucket,
            hidden: (bucket - 1).max(1),
            deviation: None,
            base_scale: 1,
            scale: 1,
            refinement: None,
        }
    }
}

fn vectors(choice: &DensityChoice, expected: &[(i64, i64)]) {
    assert_eq!(choice.count as usize, expected.len());
    assert_eq!(
        choice.bound,
        expected
            .iter()
            .enumerate()
            .map(|(i, &(x, y))| ((i + 1) as i32, [BigInt::from(x), BigInt::from(y)]))
            .collect::<Vec<_>>()
    );
}

fn refused(detail: &str) -> RegionFailure {
    PreparationRefusalV1 {
        outcome: "PLAN_IS_NOT_COMPILED".into(),
        detail: detail.into(),
    }
    .into()
}

#[test]
fn right_angle_uses_exact_rays_then_tables_and_lifts_only_at_the_limit() {
    let patch = Patch::new(0, 1, 1, (1, 2));
    for q in 2..=6 {
        let (choices, counters, lines) = resolve(&[patch.input("A", q, (q + 1) / 2)]).unwrap();
        assert_eq!(counters, [("DENSITY_SOURCE_CONSTRUCTION_V1_APPLIED".into(), 1)]);
        assert_eq!(lines.len(), 1);
        let choice = &choices[0];
        assert_eq!(choice.exact_limit_lifted, q == 6);
        assert!(choice.canonical.is_none());
        match q {
            2..=4 => {
                vectors(choice, &[(-1, 1)]);
                assert_eq!(choice.bound_count, 0);
                assert!(choice.rays.is_none());
            }
            5 => {
                vectors(choice, &[(-4, 7), (-7, 4)]);
                assert_eq!(choice.bound_count, 2);
                assert_eq!(choice.rays.as_deref(), Some([(7, 4), (4, 7)].as_slice()));
            }
            _ => {
                vectors(choice, &[(-5, 12), (-1, 1), (-12, 5)]);
                assert_eq!(choice.bound_count, 3);
                assert_eq!(choice.rays.as_deref(), Some([(12, 5), (1, 1), (5, 12)].as_slice()));
            }
        }
    }
}

#[test]
fn unbound_thirty_degree_ray_stays_exact_in_an_affine_chart() {
    // G = diag(1,3). Unit ray (-1/2,1/2) has primitive covector (-1,3).
    let patch = Patch::new(1, 1, 3, (1, 3));
    let (choices, _, _) = resolve(&[patch.input("A", 4, 2)]).unwrap();
    let choice = &choices[0];
    assert_eq!(choice.bound_count, 0);
    vectors(choice, &[(-1, 3)]);
    let fan = patch.supports.resident_fan("u", "v", "b", false, 1, 1, None, None).unwrap();
    let arrival = patch
        .supports
        .fan_arrival(&fan, "A", "b", &patch.facts.frame.inverse_gram, &choice.bound)
        .unwrap();
    let support = &arrival.supports[0];
    assert_eq!((&support.a, &support.b), (&(-1).into(), &3.into()));
    assert_eq!(support.q, BigInt::from(4).into());
    assert!(!support.rescaled);
}

#[test]
fn memo_hit_repeats_shell_rows_in_reference_order_without_an_extra_price() {
    let patch = Patch::new(1, 2, 1, (7, 20));
    let inputs = [patch.input("A", 4, 2), patch.input("B", 4, 2)];
    let batch = product_batch(inputs.iter().map(extract).collect::<Result<_, _>>().unwrap());
    let original = evaluate_raw_density_batch(&batch);
    let (report, _) = evaluate_raw_density_batch_with_rays(&batch);
    assert_eq!(original.results, report.results);
    assert!(!report.results[0].ordered_work_articles.is_empty());
    assert!(report.results[1].ordered_work_articles.is_empty());
    let (choices, counters, lines) = resolve(&inputs).unwrap();
    for choice in &choices {
        vectors(choice, &[(-3, 5)]);
        assert_eq!(choice.bound_count, 1);
        assert!(choice.rays.is_none());
    }
    assert_eq!(
        counters,
        [
            ("DENSITY_DECIMAL_SHELL_V2_APPLIED".into(), 4),
            ("DENSITY_DECIMAL_GRID_POINT_V2".into(), 2),
            ("DENSITY_SOURCE_CONSTRUCTION_V1_APPLIED".into(), 2),
        ]
    );
    // Frozen reference collector on these declarations, including negative grid units.
    assert_eq!(
        format!("{:x}", Sha256::digest(lines.join("\n"))),
        "14be872dc8c219fb57d1e2a8c52f7f502cc7327c41402f7272a2f882e8957ccc"
    );
}

#[test]
fn restoration_and_refused_binding_noise_choose_different_fans() {
    let patch = Patch::new(-1, 1000, 1, (5003, 10000));
    let mut input = patch.input("A", 4, 2);
    input.deviation = Some(["9424777960769379717".into(), "10000000000000000000000".into()]);
    let (choices, _, _) = resolve(&[input]).unwrap();
    assert_eq!(choices[0].canonical, Some(("1".into(), "2".into())));
    vectors(&choices[0], &[(-1, 1)]);
    assert_eq!(choices[0].bound_count, 0);
    let noisy = Patch::new(-1, 10, 1, (1, 2));
    let (choices, _, lines) = resolve(&[noisy.input("A", 4, 2)]).unwrap();
    let choice = &choices[0];
    assert!(choice.noise_refused && choice.rays_refused && !choice.exact_limit_lifted);
    vectors(choice, &[(-3, 5), (-2, 1)]);
    assert_eq!(
        format!("{:x}", Sha256::digest(lines.join("\n"))),
        "64b470238b89cf1623208ce9d840e4592e84b95083a282a11ad408030424755b"
    );
}

#[test]
fn first_named_refusal_precedes_a_later_missing_incident() {
    let patch = Patch::new(0, 1, 1, (1, 2));
    let mut wrong_turn = patch.input("B", 4, 2);
    wrong_turn.orientation = -1;
    let mut missing = patch.input("C", 4, 2);
    missing.first = "other";
    let err = resolve(&[patch.input("A", 4, 2), wrong_turn, missing]).err().unwrap();
    assert_eq!(err, refused("PLANAR_OWNER_INTERIOR_DIRECTION_REQUIRED"));
    let mut missing = patch.input("A", 4, 2);
    missing.first = "other";
    assert!(matches!(resolve(&[missing]), Err(RegionFailure::Declined(Decline::Input(_)))));
}

#[test]
fn exact_work_caps_refuse_by_name_and_duplicate_ids_do_not_compile() {
    let patch = Patch::new(-1, 1000, 1, (1, 2));
    assert_eq!(
        resolve(&[patch.input("A", 4, 2)]).err(),
        Some(refused("DENSITY_FAN_BOX_REFINEMENT_EXHAUSTED"))
    );
    let patch = Patch::new(-1, 2, 1, (13, 20));
    assert_eq!(
        resolve(&[patch.input("A", 6, 4)]).err(),
        Some(refused("REFERENCE_CERTIFIED_PREDICATE_UNDECIDABLE"))
    );
    assert!(matches!(
        resolve(&[patch.input("A", 6, 4), patch.input("A", 6, 4)]),
        Err(RegionFailure::Declined(Decline::Internal(_)))
    ));
}

#[test]
fn narrow_band_exhaustion_uses_the_named_voronoi_attempt_then_refuses_at_zero() {
    let patch = Patch::new(1, 2, 1, (2, 5));
    let mut batch = product_batch(vec![extract(&patch.input("A", 5, 2)).unwrap()]);
    let (normal, _, _) = attach(&batch).unwrap();
    vectors(&normal[0], &[(-3, 5)]);
    assert!(!normal[0].band_refused);
    batch.limits.search_cap = 6u8.into();
    let (voronoi, _, _) = attach(&batch).unwrap();
    vectors(&voronoi[0], &[(-2, 3)]);
    assert!(voronoi[0].band_refused);
    batch.limits.search_cap = UBig::ZERO;
    assert_eq!(attach(&batch).err(), Some(refused("DENSITY_RATIONAL_AUTHORITY_EXHAUSTED")));
}

#[test]
fn open_lower_endpoint_is_not_rounded_across_a_bucket_boundary() {
    let mut patch = Patch::new(1, 2, 1, (7, 20));
    let angle = patch.corner.angle.as_mut().unwrap();
    angle.lower = ["1".into(), "4".into()];
    angle.lower_kind = Endpoint::Open;
    assert!(resolve(&[patch.input("A", 4, 2)]).is_ok());
    patch.corner.angle.as_mut().unwrap().lower_kind = Endpoint::Closed;
    assert!(matches!(
        resolve(&[patch.input("A", 4, 2)]),
        Err(RegionFailure::Declined(Decline::Internal(_)))
    ));
}
