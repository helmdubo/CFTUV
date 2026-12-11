use super::*;

#[test]
fn a_truncated_contour_and_a_missing_face_are_declined() {
    for bytes in [&[][..], &1_u64.to_le_bytes(), &[0xff; 96]] {
        assert!(Contour::read(bytes, vec![], 64, 1e-9).is_err());
    }
    let mut empty = vec![0; 24];
    let seed = Contour::read(&empty, vec![("test".into(), 1)], 64, 1e-9).unwrap();
    let frame = seed.preview(0.25, 0.0, &HashSet::new());
    assert_eq!(frame.starts, [0]);
    assert!(frame.points.is_empty());
    assert_eq!(frame.original, [("test".into(), 1)]);
    empty.push(0);
    assert_eq!(Contour::read(&empty, vec![], 64, 1e-9).unwrap_err(), "PREVIEW_CONTOUR_SEED_INVALID");
    let mut missing = vec![0; 24 + 17 + 59];
    missing[16] = 1; // One open run
    missing[33] = 1; // One side referencing absent face zero
    assert_eq!(Contour::read(&missing, vec![], 64, 1e-9).unwrap_err(), "PREVIEW_CONTOUR_FACE_MISSING");
}

fn strip() -> Contour {
    let crossing = Some(Crossing { edge: 2, next: 1, entry: 0 });
    let floor = Face {
        normal: [0., 0., 1.],
        centroid: [0.5, 0.5, 0.],
        size: 1.,
        points: vec![[0., 0., 0.], [1., 0., 0.], [1., 1., 0.], [0., 1., 0.]],
        neighbours: vec![None, None, crossing, None],
    };
    let wall = Face {
        normal: [0., -1., 0.],
        centroid: [0.5, 1., 0.5],
        size: 1.,
        points: vec![[0., 1., 0.], [1., 1., 0.], [1., 1., 1.], [0., 1., 1.]],
        neighbours: vec![Some(Crossing { edge: 0, next: 0, entry: 2 }), None, None, None],
    };
    let side = Side { face: 0, start: floor.points[0], end: floor.points[1], rays: vec![], gentle: false, limited: false };
    let ray = |origin| Some(Ray { face: 0, origin, direction: [0., 1., 0.], scale: 1., reach: 1., crossing });
    let ends = Some([ray(side.start), ray(side.end)]);
    let run = Run { patch: 42, sides: vec![side], ends };
    Contour { faces: vec![floor, wall], runs: vec![run], outcomes: vec![], step_limit: 64, straight_sine: 1e-9 }
}

#[test]
fn a_ray_turns_at_a_hinge_and_caps_use_their_own_face_normal() {
    let input = strip();
    let frame = input.preview(1.5, 0.125, &HashSet::new());
    assert_eq!(frame.counts, [0; 5]);
    assert_eq!(frame.starts, [0, 2, 4, 6]);
    let (left, right) = ([0., 0.875, 0.5], [1., 0.875, 0.5]);
    assert_eq!(frame.points, [left, right, [0., 0., 0.125], left, [1., 0., 0.125], right]);
    let skipped = input.preview(1.5, 0.125, &HashSet::from([42]));
    assert_eq!(skipped.starts, [0]);
    assert!(skipped.points.is_empty());
    assert_eq!(skipped.counts, [0, 0, 0, 0, 1]);
}

#[test]
fn clipping_and_a_march_limit_have_distinct_diagnostics() {
    let mut input = strip();
    let clipped = input.preview(2.5, 0., &HashSet::new());
    assert_eq!(clipped.counts, [2, 0, 0, 0, 0]);
    assert_eq!(clipped.points[0], [0., 1., 1.]);
    input.step_limit = 0;
    let limited = input.preview(2.5, 0., &HashSet::new());
    assert_eq!(limited.counts, [2, 0, 2, 0, 0]);
    assert_eq!(limited.points[0], [0., 1., 0.]);
}

#[test]
fn swallowed_gentle_corners_collapse_but_a_real_fold_is_reported() {
    let side = || strip().runs.remove(0).sides.remove(0);
    let sides = [side(), side(), side()];
    let vertex = |x, side, corner, gentle| Placed { point: [x, 0., 0.], normal: [0., 0., 1.], side, corner, gentle, clipped: false };
    for gentle in [true, false] {
        let mut ring = vec![vertex(0., 0, false, false), vertex(2., 1, true, gentle), vertex(1., 2, true, false), vertex(3., 2, false, false)];
        let mut folds = 0;
        untangle(&mut ring, &sides, false, &mut folds);
        let kept = straighten(ring, false, 1e-9);
        if gentle {
            assert_eq!((folds, kept.len()), (0, 2));
        } else {
            assert_eq!((folds, kept.len()), (1, 4));
        }
    }
}
