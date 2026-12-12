//! The two sides of an opened bevel have different source-chain semantics.
use cftuv_analysis::{strip_surface::StripSurface, AnalysisBundle, SourceBuffers};

const CONTACTS: &[usize] = &[0, 1, 2];
const RAILS: &[i64] = &[3, 6, 10];

// A triangular cap (0,1,2) with arms along -X, -Y and -Z. Only the
// supporting panel at z=1 is present. Its rail 5->3->0 bends slightly at
// station 3, then turns onto a different strip along 0->8.
fn corner(opened: &[usize], active: &[i64]) -> AnalysisBundle {
    let positions = [
        [0., 0., 1.],
        [0., 1., 0.],
        [1., 0., 0.],
        [-1., 0., 1.],
        [-1., 1., 0.],
        [-2., -0.125, 1.],
        [-2., 0.875, 0.],
        [1., -2., 0.],
        [0., -2., 1.],
        [0., 1., -2.],
        [1., 0., -2.],
        [-2., -2., 1.],
    ];
    let edges = [
        [0, 1],
        [1, 2],
        [2, 0],
        [0, 3],
        [3, 4],
        [4, 1],
        [3, 5],
        [5, 6],
        [6, 4],
        [2, 7],
        [8, 0],
        [7, 8],
        [1, 9],
        [9, 10],
        [10, 2],
        [8, 11],
        [11, 5],
    ];
    let base = SourceBuffers {
        positions: positions.as_flattened(),
        edge_vertices: edges.as_flattened(),
        edge_seams: &[0; 17],
        loop_vertices: &[
            0, 1, 2, 1, 0, 3, 4, 4, 3, 5, 6, 0, 2, 7, 8, 2, 1, 9, 10, 3, 0, 8, 11, 5,
        ],
        face_starts: &[0, 3, 7, 11, 15, 19],
        face_sizes: &[3, 4, 4, 4, 4, 5],
    };
    // Keep the same physical seams in every case. Only the authorization
    // to split a panel chain changes, not the patch graph's connectivity.
    let surface = StripSurface::new(base, &[3, 6, 10], opened, &[]).unwrap();
    let seams: Vec<_> = surface
        .source()
        .edge_seams
        .iter()
        .enumerate()
        .filter_map(|(id, &flag)| (flag != 0).then_some(id as i64))
        .collect();
    assert_eq!(seams, RAILS);
    surface
        .analyze("corner", active, |_| unreachable!())
        .unwrap()
}

// The normalization pass splits every geometric kink on both sides. Check
// the source IDs, not the resulting number of straight segments.
fn sources(bundle: &AnalysisBundle, face: usize) -> [usize; 3] {
    let graph = &bundle.patch_graph;
    assert_eq!(graph.nodes.len(), 2);
    let patch = graph.face_to_patch[face].unwrap();
    let boundary = &graph.nodes[patch].boundary_loops[0];
    [3, 6, 10].map(|edge| {
        let row = boundary
            .normalized_chains
            .iter()
            .find(|c| c.edge_indices.contains(&edge))
            .unwrap();
        assert!(boundary.chains[row.source_chain_index]
            .edge_indices
            .contains(&edge));
        row.source_chain_index
    })
}

#[test]
fn only_the_supporting_panel_starts_a_new_source_at_the_corner() {
    let corner = corner(CONTACTS, RAILS);
    let [incoming, continuation, outgoing] = sources(&corner, 5);
    assert_eq!(incoming, continuation);
    assert_ne!(incoming, outgoing);
    let [a, b, c] = sources(&corner, 0);
    assert_eq!([a, b, c], [a; 3]);
}

#[test]
fn both_incident_contacts_and_both_active_rails_are_required() {
    for (opened, active) in [
        (&[][..], RAILS),
        (&[0, 1][..], RAILS),
        (CONTACTS, &[3, 6][..]),
        (CONTACTS, &[10][..]),
    ] {
        let bundle = corner(opened, active);
        for face in [0, 5] {
            let ids = sources(&bundle, face);
            assert_eq!(ids, [ids[0]; 3], "{opened:?} {active:?} {face}");
        }
    }
}
