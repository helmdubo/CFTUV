//! A refusal wire lacks the input graph. The oracle supplies the source facts separately.
//! The rejection happens before admission, lifting, or any materialization.
use super::*;
use cftuv_core::rat::Rat;
use cftuv_prepared::{
    Admission, BoundaryLoop, Chain, ChainUse, Frame, Grid, Identity, SnapshotFacts, SourceFace, StationLaw,
};
use cftuv_tick::{export::RegionFailure, prepare::compile};

type Ratio = [String; 2];
type Values = Vec<String>;
type Snapshot = (
    Vec<(String, Option<[f64; 3]>)>,
    Vec<(String, String, String)>,
    Vec<(String, String, Values, Values, [f64; 3])>,
    Vec<(String, bool, Values, Values)>,
    Vec<(String, String, String, String, Option<String>, String)>,
    Vec<(String, String, String, Values)>,
);

#[derive(Deserialize)]
struct Metric {
    gram: [Ratio; 4],
    scale: String,
    points: BTreeMap<String, [Ratio; 2]>,
}

#[derive(Deserialize)]
struct Refusal {
    source: SourceFacts,
    geometry: Metric,
    supports: SupportFacts,
    remainder: TopologyRemainder,
    extra: Extra,
    refused: [String; 2],
    snapshot: Snapshot,
    inverse: [Ratio; 4],
    origin: [Ratio; 3],
    basis_a: [Ratio; 3],
    basis_b: [Ratio; 3],
    kind: String,
    certificate: String,
    revision: String,
}

fn ratio([n, d]: Ratio) -> Rat {
    Rat::new(n.parse().unwrap(), d.parse().unwrap()).unwrap()
}

fn snapshot((vertices, edges, faces, chains, uses, loops): Snapshot) -> SnapshotFacts {
    SnapshotFacts {
        vertices,
        edges,
        faces: faces
            .into_iter()
            .map(|(face_id, patch_id, vertex_cycle, edge_cycle, n)| {
                (
                    SourceFace {
                        face_id,
                        patch_id,
                        vertex_cycle,
                        edge_cycle,
                    },
                    n,
                )
            })
            .collect(),
        chains: chains
            .into_iter()
            .map(|(chain_id, closed, vertices, edges)| Chain {
                chain_id,
                closed,
                vertices,
                edges,
            })
            .collect(),
        uses: uses
            .into_iter()
            .map(
                |(use_id, chain_id, owner_patch_id, patch_domain_id, loop_id, orientation)| ChainUse {
                    use_id,
                    chain_id,
                    owner_patch_id,
                    patch_domain_id,
                    loop_id,
                    orientation,
                },
            )
            .collect(),
        loops: loops
            .into_iter()
            .map(|(loop_id, patch_domain_id, kind, uses)| BoundaryLoop {
                loop_id,
                patch_domain_id,
                kind,
                uses,
            })
            .collect(),
    }
}

pub(super) fn compare(path: &Path) -> Result<(), String> {
    let input: Refusal = serde_json::from_slice(&fs::read(path).unwrap()).unwrap();
    let identity = Identity {
        patch_domain_id: input.supports.domain.clone(),
        owner_patch_id: input.supports.owner_patch.clone(),
        decal_request_id: input.source.request.clone(),
        source_revision: input.revision,
        ..Default::default()
    };
    let frame = Frame {
        kind: input.kind,
        chart_orientation: if input.supports.orientation_sign == 1 {
            "COORDINATE_CCW_MATCHES_OWNER_PATCH"
        } else {
            "COORDINATE_CW_MATCHES_OWNER_PATCH"
        }
        .into(),
        gram: input.geometry.gram.map(ratio),
        inverse_gram: input.inverse.map(ratio),
        coordinates: input
            .geometry
            .points
            .into_iter()
            .map(|(id, [x, y])| (id, ratio(x), ratio(y)))
            .collect(),
        origin: input.origin.map(ratio),
        basis_a: input.basis_a.map(ratio),
        basis_b: input.basis_b.map(ratio),
        plane_normal: None,
        source_normal: None,
        lattice_scale: None,
    };
    let topology = topology(
        input.source,
        input.supports,
        input.remainder,
        input.geometry.scale,
        input.extra,
    );
    let facts = DomainFacts {
        identity,
        frame,
        snapshot: snapshot(input.snapshot),
        admission: Admission {
            planar_metric: true,
            certificate: input.certificate,
            planarity: None,
            stretch: None,
            boundary_overlaps: 0,
            width: None,
        },
        grid: Grid::default(),
        station_law: StationLaw::default(),
        surface: None,
        opposed: vec![],
        laws: vec![],
    };
    match compile(facts, topology) {
        Err(RegionFailure::Refused(actual)) if [actual.outcome.as_str(), actual.detail.as_str()] == input.refused => {
            Ok(())
        }
        Err(error) => Err(format!("{error:?} expected {:?}", input.refused)),
        Ok(_) => Err(format!("compiled despite {:?}", input.refused)),
    }
}
