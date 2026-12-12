use super::*;
use cftuv_tick::view::{view_bytes, ViewFaces, ViewInput, ViewVertex};
use cftuv_tick::{Certificate, DomainTickBuffers};
use std::sync::Arc;

const LAW: Law = Law { limit: 4.0, pivot: 1e-9, residual: 1e-9, sine: 1e-2, node: 1e-7, split: true, mean: true };
const SET: &str = "INCREMENTAL_COMPOSITE_DOMAIN_SET_CHANGED";
const LAYOUT: &str = "INCREMENTAL_COMPOSITE_LAYOUT_CHANGED";
const WELD: &str = "INCREMENTAL_COMPOSITE_WELD_CHANGED";

// 1 and 2 share an edge. 3 has its own interface seam. Only domain 1 changes shape.
fn input(id: i64, alpha: f64, quad: bool, separate: bool, owner: i64) -> FrameInput {
    let x = if id == 3 { 5. } else { 0. };
    let y = if id == 2 { -alpha } else { alpha };
    let mut points = vec![[if separate { -0.125 } else { x }, 0., 0.], [x + 1., 0., 0.]];
    let mut uvs = vec![0., 0., 1., 0.];
    if quad {
        points.push([x + 1., y, 0.]);
        uvs.extend([1., 1.]);
    }
    points.push([x, y, 0.]);
    uvs.extend([0., 1.]);
    let vertices: Vec<_> = points.into_iter().enumerate().map(|(i, position)| ViewVertex {
        key: format!("v:{i}"), position, reference: (id <= 2 && i < 2).then(|| format!("location:src:{i}")),
    }).collect();
    let face = if id == 2 { vec![1, 0, 2] } else { (0..vertices.len() as u32).collect() };
    let interfaces = if id == 3 { vec![vec!["v:0".into(), "v:1".into()]] } else { vec![] };
    let view = view_bytes(&ViewInput {
        patch_id: id, revision: "test", vertices: &vertices, plane: [0., 0., 1.],
        source: None, shifts: &Default::default(),
        faces: ViewFaces::Resident { faces: &[face], uvs: &uvs, owners: &[owner] },
        interface_chains: &interfaces, boundary_chains: &[],
    }).unwrap();
    let certificate = Certificate {
        law: "test".into(), alpha_numerator: alpha.to_string(), alpha_denominator: "1".into(),
        scale: "1".into(), markers: vec![], detail: String::new(), vertex_count: vertices.len() as i64,
        loop_count: vertices.len() as i64, loop_slopes: uvs,
        position_slopes: vertices.iter().flat_map(|v| [0., v.position[1] / alpha, 0.]).collect(),
        counters: vec![], approximate: vec![], approximate_rate: 0., memo: String::new(),
        vertex_limit_widths: vec![], vertex_floor_widths: vec![],
    };
    (id, format!("domain:{id}"), Arc::new(DomainTickBuffers {
        outcome: "MATERIALIZED".into(), view: Some(view), certificate: Some(certificate), ..Default::default()
    }))
}

fn full(alpha: f64, quad: bool, separate: bool, owner: i64) -> FrameSample {
    let unordered = [input(3, alpha, false, false, 3), input(1, alpha, quad, separate, owner), input(2, alpha, false, false, 2)];
    assemble_sample(&unordered, alpha, 0.02, &LAW).unwrap()
}

fn update(base: &FrameSample, fresh: &[FrameInput], alpha: f64, splice: bool) -> Composed {
    let mut positions = base.positions.clone();
    for position in &mut positions {
        position[1] *= alpha / base.alpha;
    }
    let live: Vec<_> = base.domains.iter().map(|d| !fresh.iter().any(|row| row.0 == d.patch_id)).collect();
    compose_sample(base, fresh, alpha, 0.02, &LAW, positions, base.uvs.clone(), &live, splice).unwrap()
}

fn assert_matches(sample: &FrameSample, expected: &FrameSample) {
    assert_eq!(sample.positions, expected.positions);
    assert_eq!(sample.uvs, expected.uvs);
    assert_eq!(sample.frame_buffers(), expected.frame_buffers());
    assert_eq!(sample.means, expected.means);
    assert_eq!(sample.domains.len(), expected.domains.len());
    for (a, b) in sample.domains.iter().zip(&expected.domains) {
        assert_eq!(a.vertices, b.vertices);
        assert_eq!(a.loop_start, b.loop_start);
        assert_eq!(a.loop_count, b.loop_count);
        assert_eq!(a.token, b.token);
        assert_eq!(a.partners, b.partners);
        assert_eq!(a.refs, b.refs);
    }
}

#[test]
fn a_complete_frame_retains_the_reports_of_the_same_weld_and_all_refusals() {
    let mut first = input(1, 1., true, false, 9);
    let origin = Arc::make_mut(&mut first.2);
    origin.decal_topology_law = "QUAD_STRIPS_V1".into();
    origin.source_normal = Some([0., 0., 1.]);
    origin.counters = vec![("MATERIALIZE_TRIANGLES_FLIPPED_VS_SOURCE".into(), 3)];
    let failure = |patch| (patch, format!("domain:{patch}"), Arc::new(DomainTickBuffers {
        outcome: "SOURCE_T_VERTEX".into(), detail: "named refusal".into(), ..Default::default()
    }));
    let inputs = [failure(8), input(3, 1., false, false, 3), first, failure(5), input(2, 1., false, false, 2)];
    let base = assemble_product(&inputs, 1., 0.02, &LAW).unwrap();
    let lean = assemble_sample(&inputs, 1., 0.02, &LAW).unwrap();
    assert_matches(&base, &lean);
    assert!(lean.receipt.is_none());
    let receipt = base.receipt.as_ref().unwrap();
    assert_eq!(receipt.revision, "test");
    assert_eq!(receipt.topology_law, "QUAD_STRIPS_V1");
    assert_eq!(receipt.skipped, [5, 8].map(|id| (id, format!("domain:{id}"), "SOURCE_T_VERTEX".into(), "named refusal".into())));
    assert_eq!(receipt.warnings, [(1, false, 3), (2, true, 0), (3, true, 0)]);
    assert_eq!((receipt.weld.groups, receipt.weld.merged, receipt.folds), (2, 2, 1));
    assert_eq!(receipt.reports, ((0, 0), (0., 0), 0));
    for (quad, splice) in [(true, true), (false, true), (false, false)] {
        let step = update(&base, &[input(1, 2., quad, false, 4)], 2., splice);
        assert!(step.sample.receipt.is_none(), "a preview must never inherit the old receipt");
    }
    let blank = assemble_product(&[failure(7)], 1., 0.02, &LAW).unwrap();
    assert!(blank.positions.is_empty());
    assert_eq!(blank.receipt.unwrap().skipped[0].0, 7);
}

#[test]
fn same_layout_keeps_the_unaffected_origin_and_updates_owners() {
    let base = full(1., false, false, 1);
    let step = update(&base, &[input(1, 2., false, false, 17)], 2., true);
    assert_eq!((step.fallback, step.spliced, step.group_size), (None, None, 2));
    assert!(Arc::ptr_eq(&step.sample.layout, &base.layout));
    assert!(Arc::ptr_eq(&step.sample.domains[2].origin, &base.domains[2].origin));
    assert_eq!(step.sample.domains[1].alpha, 1.);
    assert_eq!(step.sample.domains[0].alpha, 2.);
    assert_matches(&step.sample, &full(2., false, false, 17));
}

#[test]
fn thousand_forward_and_reverse_crossings_preserve_the_unaffected_group() {
    let mut sample = full(1., false, false, 1);
    let isolated = sample.domains[2].origin.clone();
    let expected = [full(2., true, false, 1), full(1., false, false, 1)];
    let fresh = [input(1, 2., true, false, 1), input(1, 1., false, false, 1)];
    for i in 0..1000 {
        let at = i % 2;
        let step = update(&sample, std::slice::from_ref(&fresh[at]), expected[at].alpha, true);
        assert_eq!((step.spliced, step.fallback, step.group_size), (Some(LAYOUT), None, 2));
        sample = step.sample;
        assert_matches(&sample, &expected[at]);
        assert!(Arc::ptr_eq(&sample.domains[2].origin, &isolated));
        assert_eq!(Arc::strong_count(&isolated), 2);
        assert_eq!(sample.domains[2].normal_alpha, 1.);
    }
}

#[test]
fn weld_class_change_has_a_named_local_and_a_named_full_path() {
    let base = full(1., false, false, 1);
    let fresh = [input(1, 2., false, true, 1)];
    let expected = full(2., false, true, 1);
    let step = update(&base, &fresh, 2., true);
    assert_eq!((step.spliced, step.fallback), (Some(WELD), None));
    assert_matches(&step.sample, &expected);
    let fallback = update(&base, &fresh, 2., false);
    assert_eq!((fallback.spliced, fallback.fallback), (None, Some(WELD)));
    assert_matches(&fallback.sample, &expected);
    assert_eq!(fallback.sample.domains[2].alpha, 1.);
}

#[test]
fn refusal_removes_geometry_then_can_materialize_again() {
    let base = full(1., false, false, 1);
    let refusal = (1, "domain:1".to_owned(), Arc::new(DomainTickBuffers { outcome: "COVERAGE_IS_NOT_EXACT".into(), ..Default::default() }));
    let refused = update(&base, &[refusal], 2., true);
    assert_eq!(refused.fallback, Some(SET));
    assert_eq!(refused.sample.layout.face_domain, [2, 3]);
    let back = update(&refused.sample, &[input(1, 1., false, false, 1)], 1., true);
    assert_eq!(back.fallback, Some(SET));
    assert_matches(&back.sample, &base);
}

#[test]
fn stale_or_missing_results_cannot_publish_a_partial_sample() {
    let base = full(1., false, false, 1);
    let mut foreign = input(1, 2., false, false, 1);
    foreign.0 = 2;
    assert_eq!(assemble_sample(&[foreign], 2., 0.02, &LAW).unwrap_err(), "INPUT:TICK_PATCH_MISMATCH");
    let bad = compose_sample(&base, &[], 2., 0.02, &LAW, base.positions.clone(), base.uvs.clone(), &[true, false, true], true);
    assert_eq!(bad.unwrap_err(), "INCREMENTAL_COMPOSITE_HELD_NOT_RECOMPUTED");
}
