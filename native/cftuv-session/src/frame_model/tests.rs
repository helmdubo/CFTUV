use super::*;
use crate::frame_mesh::{FrameDomain, Layout};
use cftuv_tick::{AlphaInterval, Certificate, DomainTickBuffers};

// Two triangles share vertex zero. Position is affine in width, and so is UV times width.
fn sample(alpha: f64) -> FrameSample {
    let width = cftuv_tick::domain::alpha_of(&alpha.to_string()).unwrap();
    let domain = |patch: i64, vertices: Vec<usize>, start| {
        let cert = Certificate {
            law: "test".into(),
            alpha_numerator: width.numerator().to_string(),
            alpha_denominator: width.denominator().to_string(),
            scale: "1".into(),
            markers: vec![],
            detail: String::new(),
            counters: vec![],
            approximate: vec![],
            approximate_rate: 0.0,
            memo: String::new(),
            vertex_count: 3,
            loop_count: 3,
            position_slopes: [1.0, 0.0, 0.0].repeat(3),
            loop_slopes: [0.5, 1.0].repeat(3),
            vertex_limit_widths: vec![],
            vertex_floor_widths: vec![],
        };
        let interval =
            AlphaInterval { status: "CERTIFIED".into(), reason: String::new(), alpha, low: 0.5, high: Some(1.5), events: 0, clip_events: 0 };
        let origin = Arc::new(DomainTickBuffers {
            outcome: "MATERIALIZED".into(),
            certificate: Some(cert),
            alpha_interval: Some(interval),
            structure_digest: "triangle".into(),
            ..Default::default()
        });
        FrameDomain {
            patch_id: patch,
            domain_id: format!("d{patch}"),
            vertices,
            loop_start: start,
            loop_count: 3,
            token: format!("token{patch}"),
            partners: vec![],
            wall_splits: vec![],
            refs: Arc::from([]),
            origin,
            alpha,
            normal_alpha: alpha,
        }
    };
    let layout = Layout { face_starts: vec![0, 3], face_vertices: vec![0, 1, 2, 0, 3, 4], face_domain: vec![7, 9], seams: vec![] };
    FrameSample {
        receipt: None,
        alpha,
        positions: vec![[alpha, -0.0, 0.0], [alpha + 1., 0., 0.], [alpha, 1., 0.], [alpha, -1., 0.], [alpha - 1., 0., 0.]],
        uvs: vec![[0.5 + 1.0 / alpha, 1.0]; 6],
        layout: Arc::new(layout),
        face_owner: vec![7, 9],
        domains: vec![domain(7, vec![0, 1, 2], 0), domain(9, vec![0, 3, 4], 3)],
        means: Vec::new(),
    }
}

fn origin(base: &mut FrameSample, at: usize) -> &mut DomainTickBuffers {
    Arc::make_mut(&mut base.domains[at].origin)
}

fn cert(base: &mut FrameSample, at: usize) -> &mut Certificate {
    origin(base, at).certificate.as_mut().unwrap()
}

fn model(base: FrameSample) -> PreviewModel {
    PreviewModel::build(Arc::new(base), 0.01, &TrustLedger::default(), None).unwrap()
}

#[test]
fn strict_windows_freeze_shared_positions_but_move_only_live_loops() {
    let mut base = sample(1.0);
    origin(&mut base, 0).alpha_interval.as_mut().unwrap().high = Some(1.25);
    let model = model(base);
    for coherent in [false, true] {
        let zero = model.evaluate(1., coherent);
        assert_eq!(zero.positions[1].to_bits(), (-0.0f32).to_bits());
        assert_eq!(model.evaluate(f64::NAN, coherent).refusal, INVALID_ALPHA);
    }
    assert_eq!(model.evaluate(0.5, false).refusal, "PREVIEW_ALPHA_OUTSIDE_EVERY_INTERVAL");
    for a in [1.25_f64.next_down(), 1.25, 1.25_f64.next_up(), 1.25, 1.25_f64.next_down()] {
        let (p, u, mask) = model.positions_and_uvs(a);
        assert_eq!(mask, [a < 1.25, true]);
        assert_eq!(p[0][0], if a < 1.25 { a } else { 1.0 });
        assert_eq!(p[3][0], a);
        assert_eq!(u[0][0], if a < 1.25 { 1.5 - (a - 1.) / a } else { 1.5 });
        assert_eq!(u[3][0], 1.5 - (a - 1.) / a);
        let frame = model.evaluate(a, false);
        assert_eq!(frame.positions, p.as_flattened().iter().map(|&x| x as f32).collect::<Vec<_>>());
        assert_eq!(frame.uvs, u.as_flattened().iter().map(|&x| x as f32).collect::<Vec<_>>());
        if a >= 1.25 {
            assert_eq!(frame.held, [(7, "PARAM_INTERVAL_END".into())]);
        }
    }
}

#[test]
fn coherent_caps_use_the_tightest_bound_on_both_sides_and_the_actual_uv_divisor() {
    let mut base = sample(1.);
    cert(&mut base, 0).vertex_limit_widths = vec![1.25, 0.9, f64::INFINITY];
    cert(&mut base, 1).vertex_limit_widths = vec![1.125, 3., 3.];
    cert(&mut base, 0).vertex_floor_widths = vec![0.75, 0., 0.];
    cert(&mut base, 1).vertex_floor_widths = vec![0.875, 0., 0.];
    let model = model(base);
    for (alpha, stopped, count) in [(2., 1.125, 2), (0.25, 0.875, 1)] {
        let frame = model.evaluate(alpha, true);
        assert_eq!((frame.live, frame.clamped, frame.extrapolated), (2, count, 2));
        assert_eq!(frame.reasons, [("PARAM_INTERVAL_END".into(), 2)]);
        assert_eq!(frame.positions[0], stopped as f32);
        assert_eq!(frame.positions[9], alpha as f32);
        assert_eq!(frame.uvs[0], ((0.5 * stopped + 1.0) / alpha) as f32);
        assert_eq!(frame.uvs[6], frame.uvs[0]);
    }
}

#[test]
fn finite_differences_need_matching_structure_and_never_override_a_certificate() {
    let mut before = sample(0.75);
    origin(&mut before, 1).certificate = None;
    before.positions[0][0] = -5.;
    let old = model(before);
    let mut base = sample(1.);
    origin(&mut base, 1).certificate = None;
    let build = |sample| PreviewModel::build(Arc::new(sample), 0., &TrustLedger::default(), Some(&old)).unwrap();
    let ready = build(base.clone());
    let frame = ready.evaluate(1.25, true);
    assert_eq!((frame.live, frame.estimated), (2, 1));
    assert_eq!(frame.positions[0], 1.25);
    assert_eq!(frame.positions[9], 1.25);
    assert_eq!(frame.uvs[6], 1.3);
    assert_eq!(ready.evaluate(1.25, false).positions[0], 1.0);
    origin(&mut base, 1).structure_digest = "other".into();
    let standing = build(base).evaluate(1.25, true);
    assert_eq!(standing.held, [(9, "PARAM_NO_CERTIFICATE".into())]);
    assert_eq!(standing.positions[9], 1.);
}

#[test]
fn wall_node_mean_resolves_a_slope_conflict_and_added_loops_interpolate_products() {
    let mut base = sample(1.);
    cert(&mut base, 0).position_slopes[0] = 3.;
    assert_eq!(PreviewModel::build(Arc::new(base.clone()), 0., &TrustLedger::default(), None).unwrap_err(), NO_MODEL);
    base.means.push((0, 0, 1, 0));
    cert(&mut base, 1).loop_slopes[2] = 4.5;
    base.domains[1].wall_splits = vec![(1, 0, 1, 0.25)];
    base.domains[1].loop_count += 1;
    base.uvs.insert(4, [1.5, 1.0]);
    Arc::get_mut(&mut base.layout).unwrap().face_vertices.insert(4, 3);
    let model = model(base);
    let (p, u, _) = model.positions_and_uvs(1.25);
    assert_eq!(p[0][0], 1.5);
    assert_eq!(u[4], [1.5, 1.0]);
    assert_eq!(u[5], [2.1, 1.0]);
    assert_eq!(model.evaluate(1.25, true).uvs[8], 1.5);
}

#[test]
fn a_frozen_normal_and_its_wall_partner_share_the_tighter_reach() {
    let mut base = sample(1.);
    cert(&mut base, 0).approximate = vec!["PARAM_NON_AFFINE_DEVELOPABLE_OFFSET".into()];
    cert(&mut base, 0).approximate_rate = 1.0;
    base.domains[0].normal_alpha = 0.998;
    base.domains[1].partners.push(0);
    let model = model(base);
    assert_eq!(model.evaluate(1.001, false).approximate, 2);
    assert_eq!(model.rows[0].high, model.rows[1].high);
    assert_eq!(model.held_name(1, 1.005), "PREVIEW_DEVELOPABLE_FROZEN_NORMAL_REACH_END");
    assert_eq!(model.served_mask(1.005), [false, false]);
    let mut actual = sample(1.001);
    actual.positions[4][0] += 0.0002;
    assert_eq!(model.deviation(&actual).refuted, [1]);
}

#[test]
fn quarantine_readmission_and_abandonment_follow_independent_shadow_checks() {
    let base = Arc::new(sample(1.));
    let mut ledger = TrustLedger::default();
    let build = |ledger: &TrustLedger| PreviewModel::build(base.clone(), 0., ledger, None).unwrap();
    let a = build(&ledger);
    assert_eq!(a.deviation(&base).refusal, "PREVIEW_CHECK_SAMPLE_NOT_INDEPENDENT");
    let mut bad = sample(1.08);
    bad.positions[1][0] += 0.01;
    bad.domains[1].token = "changed".into();
    let check = a.deviation(&bad);
    assert_eq!((check.checked, check.skipped, check.worst_patch), (1, 1, 7));
    assert_eq!(ledger.advance(&a, &check), [(7, "d7".into(), QUARANTINED.into())]);
    let b = build(&ledger);
    assert_eq!(b.served_mask(1.01), [false, true]);
    assert_eq!(b.evaluate(1.01, true).reasons, [(QUARANTINED.into(), 1)]);
    assert!(b.deviation(&sample(1.001)).shadow_clean.is_empty());
    let good = b.deviation(&sample(1.05));
    assert_eq!(good.shadow_clean, [0]);
    // The shadow prediction moves the shared vertex. The displayed prediction holds it,
    // so the adjacent live domain is refuted before the first one returns.
    assert_eq!(good.refuted, [1]);
    assert_eq!(
        ledger.advance(&b, &good),
        [(9, "d9".into(), QUARANTINED.into()), (7, "d7".into(), "PREVIEW_DOMAIN_READMITTED_WITH_REDUCED_REACH".into()),]
    );
    let c = build(&ledger);
    assert_eq!(c.served_mask(1.03), [true, false]);
    assert_eq!(c.served_mask(1.05), [false, false]);
    let mut worse = sample(1.02);
    worse.uvs[1][1] += 0.01;
    ledger.advance(&c, &c.deviation(&worse));
    let d = build(&ledger);
    let shadow = d.deviation(&worse);
    assert_eq!(shadow.shadow_refuted, [0]);
    assert!(ledger.advance(&d, &shadow).contains(&(7, "d7".into(), ABANDONED.into())));
    let final_model = build(&ledger);
    assert_eq!(final_model.held_name(0, 1.01), ABANDONED);
    assert!(!final_model.deviation(&sample(1.05)).shadow_clean.contains(&0));
    assert_eq!(final_model.evaluate(1.01, false).refusal, "PREVIEW_ALL_DOMAINS_QUARANTINED");
}

#[test]
fn the_original_certificate_width_survives_a_rebase_but_foreign_widths_and_shapes_are_declined() {
    let mut base = sample(1.);
    base.alpha = 1.2;
    cert(&mut base, 1).alpha_numerator = "2".into();
    let loaded = model(base.clone());
    assert_eq!(loaded.rows[0].reason, MODELLED);
    assert_eq!(loaded.rows[1].reason, "PARAM_CERTIFICATE_ALPHA_MISMATCH");
    cert(&mut base, 1).alpha_numerator = "1".into();
    cert(&mut base, 1).loop_slopes.clear();
    assert_eq!(model(base).rows[1].reason, "PARAM_CERTIFICATE_SHAPE_MISMATCH");
}
