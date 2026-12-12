use super::*;

fn fan() -> (Mesh, Proposal) {
    let positions = [
        ("z", [-3, -1, 0]),
        ("a", [3, -2, 0]),
        ("b", [3, 3, 1]),
        ("c", [-2, 2, -1]),
        ("d", [1, 1, 2]),
    ]
    .map(|(k, p)| (k.to_owned(), p.map(Rat::from_i64)))
    .into();
    let triangles = [
        ("t0", ["z", "a", "d"]),
        ("t1", ["b", "c", "d"]),
        ("t2", ["c", "z", "d"]),
        ("t3", ["a", "b", "d"]),
    ]
    .into_iter()
    .map(|(k, v)| (k.to_owned(), String::new(), v.map(str::to_owned)))
    .collect();
    let mesh = Mesh {
        positions,
        triangles,
        straight: vec![],
        source_scale: 1,
        budget: Rat::one(),
        previous_refusals: vec![],
    };
    let start = Proposal {
        order: ["t0", "t3", "t2", "t1"].map(str::to_owned).to_vec(),
        coordinates: [
            ("z", [1.0, -2.0]),
            ("a", [7.0, -2.0]),
            ("b", [7.0, 3.0]),
            ("c", [1.0, 3.0]),
            ("d", [3.0, 0.5]),
        ]
        .map(|(k, p)| (k.to_owned(), p))
        .into(),
    };
    (mesh, start)
}

fn check(got: Proposal, expected: [[u64; 2]; 5]) {
    assert_eq!(got.order, ["t0", "t3", "t2", "t1"]);
    assert_eq!(got.coordinates.len(), 5);
    for (id, bits) in ["a", "b", "c", "d", "z"].into_iter().zip(expected) {
        assert_eq!(got.coordinates[id].map(f64::to_bits), bits, "{id}");
    }
}

// _arap.arap_proposal before the lattice snap. Nonzero pin, triangle-id
// order different from BFS, one changed length on the second pass.
#[test]
fn direct_and_cone_targets_match_the_reference_bits() {
    let (mesh, start) = fan();
    check(
        solve(&mesh, &start, &BTreeMap::new()).unwrap(),
        [
            [0x401dcb238c99ba1c, 0xc007d8a02253a735],
            [0x401bc2a6f27e193c, 0x4005b2645599ec5e],
            [0x3ff1667f40989b6f, 0x3ff9ea13bcf89c59],
            [0x401473744af68eed, 0x3fd6939bec1d4d11],
            [0x3ff0000000000000, 0xc000000000000000],
        ],
    );
    let rest = BTreeMap::from([("t1".into(), [30, 9, 18].map(Rat::from_i64))]);
    check(
        solve(&mesh, &start, &rest).unwrap(),
        [
            [0x401db2927ee6177b, 0xc0079017e2656e65],
            [0x401bd5285b69e0a1, 0x4005d42914e0fac2],
            [0x3ff13c21ddd259da, 0x3ff9b1639ce55582],
            [0x40145860aa2a1118, 0x3fd90f76d1cc1e6e],
            [0x3ff0000000000000, 0xc000000000000000],
        ],
    );
}

#[test]
fn mean_plane_start_matches_the_reference_bits() {
    let (mesh, start) = fan();
    let projection = plane_projection(&mesh, &start).unwrap();
    let solved = solve(&mesh, &projection, &BTreeMap::new()).unwrap();
    check(
        projection,
        [
            [0xbfef3964d6b67396, 0xc0179ce58ff18aa0],
            [0x401001061c7a3cb0, 0xc01854134e7cbd5f],
            [0x400833b30346dc7a, 0xbfe9c26ecb9322dd],
            [0x3fff8b4b1e28954c, 0xc0112c49dd0cc1e8],
            [0, 0],
        ],
    );
    check(
        solved,
        [
            [0xbff879ce3bdc9089, 0xc0195cca2440f2c6],
            [0x4010be374e7d7b10, 0xc01949c1b3e63a2b],
            [0x400cca69474866f0, 0xbfd96e9688df6406],
            [0x3fffdde974f3a725, 0xc0113269d9c07fff],
            [0, 0],
        ],
    );
}

#[test]
fn mean_plane_axis_ties_and_exact_cancellation() {
    let (mut mesh, start) = fan();
    for point in mesh.positions.values_mut() {
        point[2] = Rat::zero();
    }
    let projection = plane_projection(&mesh, &start).unwrap();
    assert_eq!(projection.coordinates["a"], [6.0, -1.0]);
    assert_eq!(projection.coordinates["z"], [0.0, 0.0]);
    mesh.positions
        .insert("b".into(), mesh.positions["z"].clone());
    assert!(plane_projection(&mesh, &start).is_none());
}

#[test]
fn work_refusal_counts_zero_weight_entries_before_factorization() {
    let fan: Vec<_> = (2..450)
        .map(|i| local([0, 1, i], [Rat::one(), Rat::zero(), Rat::one()]).unwrap())
        .collect();
    let error = profile::Factor::assemble(&fan, 450).err().unwrap();
    assert_eq!(error, "the ARAP proposal was not tried: its structural work 64550304 exceeds the cap 60000000 (450 vertices, 448 triangles)");
}

#[test]
fn singular_system_names_the_unpinned_unknown_and_pivot() {
    let triangle = local([0, 1, 2], [Rat::one(), Rat::zero(), Rat::one()]).unwrap();
    let error = profile::Factor::assemble(&[triangle], 4).err().unwrap();
    assert_eq!(error, "the ARAP system is not positive definite at unknown 2 (pivot 0.0): the owner triangles are numerically degenerate");
}
