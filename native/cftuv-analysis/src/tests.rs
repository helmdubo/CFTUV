use super::*;

const SAMPLE: SourceBuffers<'static> = SourceBuffers {
    #[rustfmt::skip]
    positions: &[
        -0., 0., 1.,
        1., 0.1, -0.25,
        f32::from_bits(1), 2., 0.,
        2., -0.5, 0.,
        10., -100., 5.,
        8., 9., 7.,
    ],
    edge_vertices: &[1, 0, 1, 2, 2, 0, 1, 3, 3, 4, 4, 2, 5, 4],
    edge_seams: &[0, 1, 0, 0, 0, 0, 1],
    loop_vertices: &[2, 0, 1, 1, 3, 4, 2],
    face_starts: &[0, 3],
    face_sizes: &[3, 4],
};

#[test]
fn exact_python_hex_after_widening_binary32() {
    for (value, expected) in [
        (-0., "-0x0.0p+0"),
        (0., "0x0.0p+0"),
        (1., "0x1.0000000000000p+0"),
        (-0.1, "-0x1.99999a0000000p-4"),
        (f32::MAX, "0x1.fffffe0000000p+127"),
        (f32::from_bits(1), "0x1.0000000000000p-149"),
        (-f32::NAN, "nan"),
        (f32::INFINITY, "inf"),
        (f32::NEG_INFINITY, "-inf"),
    ] {
        let mut output = String::new();
        append_python_hex(&mut output, value);
        assert_eq!(output, expected);
    }
}

#[test]
fn bmesh_revisions_for_all_empty_and_sparse_scopes() {
    // source_revision_from_bmesh with vertices, edges and faces visited in reverse.
    let mesh = SAMPLE;
    let all = mesh.source_revision("fixture", None).unwrap();
    assert_eq!(all.source_name, "fixture");
    assert_eq!(
        all.digest,
        "bbeb282e8a9bb1d5bbae8d5f98c613d5a71ae23b3866dd479710241e047b5833"
    );
    assert_eq!(
        mesh.source_revision("renamed", Some(&[1, 0, 1, -1, 4]))
            .unwrap()
            .digest,
        all.digest
    );
    for (scope, digest) in [
        (
            &[][..],
            "5223c99eb91839864cb23b289b8b549a5190d0ded614c86ae5554637b3cd7fb5",
        ),
        (
            &[1, 1, -1, 2][..],
            "7f3a379a1b7311caa6905b5fa679a7b67a93e2a800a91554519edfd426f934cc",
        ),
        (
            &[0][..],
            "d28279f789e43799e7b4551411ab56f0badc90730663acafcd3b4e230374eb44",
        ),
    ] {
        assert_eq!(
            mesh.source_revision("", Some(scope)).unwrap().digest,
            digest
        );
    }
}

#[test]
fn edge_direction_does_not_matter_but_ids_seams_and_unrequested_face_cycles_do() {
    let mesh = SAMPLE;
    let revision = |m: SourceBuffers<'_>| m.source_revision("", Some(&[0])).unwrap();
    let baseline = revision(mesh);
    let mut edges = mesh.edge_vertices.to_vec();
    edges.swap(0, 1);
    assert_eq!(
        revision(SourceBuffers {
            edge_vertices: &edges,
            ..mesh
        }),
        baseline
    );
    edges.swap(1, 3);
    edges.swap(0, 2);
    assert_ne!(
        revision(SourceBuffers {
            edge_vertices: &edges,
            ..mesh
        }),
        baseline
    );
    assert_ne!(
        revision(SourceBuffers {
            edge_seams: &[0, 1, 0, 0, 0, 0, 0],
            ..mesh
        }),
        baseline
    );
    assert_ne!(
        revision(SourceBuffers {
            loop_vertices: &[2, 0, 1, 2, 1, 3, 4],
            ..mesh
        }),
        baseline
    );
    assert_ne!(
        revision(SourceBuffers {
            loop_vertices: &[1, 3, 4, 2, 2, 0, 1],
            face_starts: &[0, 4],
            face_sizes: &[4, 3],
            ..mesh
        }),
        baseline
    );
}

#[test]
fn corrupt_rows_refuse_a_revision() {
    use InvalidSource::*;
    let m = SAMPLE;
    for (bad, reason) in [
        (
            SourceBuffers {
                positions: &[1.],
                ..m
            },
            PositionCount,
        ),
        (
            SourceBuffers {
                edge_vertices: &[1],
                ..m
            },
            EdgeCount,
        ),
        (
            SourceBuffers {
                edge_seams: &[],
                ..m
            },
            EdgeCount,
        ),
        (
            SourceBuffers {
                edge_seams: &[0, 2, 0, 0, 0, 0, 1],
                ..m
            },
            Seam(1),
        ),
        (
            SourceBuffers {
                positions: &[1., 2., 3.],
                ..m
            },
            EdgeVertex(0),
        ),
        (
            SourceBuffers {
                face_sizes: &[7],
                ..m
            },
            FaceCount,
        ),
        (
            SourceBuffers {
                face_starts: &[0, -1],
                ..m
            },
            LoopRange(1),
        ),
        (
            SourceBuffers {
                face_starts: &[0, 2],
                ..m
            },
            LoopRange(1),
        ),
        (
            SourceBuffers {
                face_sizes: &[3, i32::MAX],
                ..m
            },
            LoopRange(1),
        ),
        (
            SourceBuffers {
                face_sizes: &[3, 3],
                ..m
            },
            UnusedLoops,
        ),
        (
            SourceBuffers {
                loop_vertices: &[2, 0, 1, 1, -1, 4, 2],
                ..m
            },
            LoopVertex(4),
        ),
    ] {
        assert_eq!(bad.source_revision("", None), Err(reason));
    }
}
