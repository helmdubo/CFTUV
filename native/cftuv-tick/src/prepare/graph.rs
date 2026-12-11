//! Project topology facts into the native graph. Geometry and topology share the same chains and edges.
use super::{DomainFacts, Relations, TopologyFacts};
use crate::Decline;
use cftuv_domain_topology::{
    BoundaryLoop, Chain, ChainUse, ChartFace, Domain, LoopKind, SourceFacts, StraightBinding, SupportFacts,
    TopologyRemainder, Use,
};
use cftuv_prepared::{ChordAssignment, ChordBinding, ChordChain};
use std::collections::BTreeMap;
use std::mem::take;
use std::sync::Arc;

pub(super) const DENSITY: &str = "HUBER_EMANATED_COUNT_DENSITY_A_V1";

pub(super) fn source(
    facts: &DomainFacts,
    input: &mut TopologyFacts,
    relations: &mut Relations,
) -> Result<SourceFacts, Decline> {
    let id = &facts.identity;
    let mut chains = BTreeMap::new();
    for chain in &facts.snapshot.chains {
        let lineage = input
            .source_lineage
            .remove(&chain.chain_id)
            .ok_or_else(|| Decline::Input(format!("SOURCE_LINEAGE_MISSING: {}", chain.chain_id)))?;
        chains.insert(
            chain.chain_id.clone(),
            Chain {
                closed: chain.closed,
                edges: chain.edges.clone(),
                vertices: chain.vertices.clone(),
                lineage,
            },
        );
    }
    let mut uses = BTreeMap::new();
    for usage in &facts.snapshot.uses {
        if usage.patch_domain_id == id.patch_domain_id && usage.owner_patch_id != id.owner_patch_id {
            return Err(Decline::Input(format!("SOURCE_OWNER_MISMATCH: {}", usage.use_id)));
        }
        let launch = input
            .launches
            .remove(&usage.use_id)
            .ok_or_else(|| Decline::Input(format!("SOURCE_LAUNCH_MISSING: {}", usage.use_id)))?;
        uses.insert(
            usage.use_id.clone(),
            Use {
                domain: usage.patch_domain_id.clone(),
                chain: usage.chain_id.clone(),
                orientation: usage.orientation.clone(),
                launch,
            },
        );
    }
    for corner in &input.corners {
        let Some(sector) = input.angular_sectors.get(&corner.sector) else {
            continue;
        };
        if let (Some(a), Some(b)) = (sector.uses.first(), sector.uses.last()) {
            relations.reflex.entry(a.clone()).or_default().insert(b.clone());
            relations.reflex.entry(b.clone()).or_default().insert(a.clone());
        }
    }
    relations.records = take(&mut input.record_lineage);
    let domain = Domain {
        owner: id.owner_patch_id.clone(),
        sectors: take(&mut input.sectors),
    };
    Ok(SourceFacts {
        request: id.decal_request_id.clone(),
        domain: Some(id.patch_domain_id.clone()),
        selected: take(&mut input.selected),
        profile_policy: Some(input.profile_policy.clone()),
        max_subturn: Some(input.max_subturn.clone()),
        domains: [(id.patch_domain_id.clone(), domain)].into(),
        uses,
        chains: Arc::new(chains),
        corners: input.corners.clone(),
        angular_sectors: take(&mut input.angular_sectors),
        junctions: take(&mut input.junctions),
        terminals: take(&mut input.terminals),
    })
}

pub(super) fn supports(facts: &DomainFacts, input: &mut TopologyFacts) -> Result<SupportFacts, Decline> {
    let sign = match facts.frame.chart_orientation.as_str() {
        "COORDINATE_CCW_MATCHES_OWNER_PATCH" => 1,
        "COORDINATE_CW_MATCHES_OWNER_PATCH" => -1,
        other => return Err(Decline::Input(format!("CHART_ORIENTATION: {other}"))),
    };
    let edges = facts
        .snapshot
        .edges
        .iter()
        .map(|(id, a, b)| (id.clone(), [a.clone(), b.clone()]))
        .collect();
    let faces = facts
        .snapshot
        .faces
        .iter()
        .map(|(face, _)| ChartFace {
            id: face.face_id.clone(),
            patch: face.patch_id.clone(),
            edges: face.edge_cycle.clone(),
            vertices: input
                .chart_cycles
                .remove(&face.face_id)
                .unwrap_or_else(|| face.vertex_cycle.clone()),
        })
        .collect();
    Ok(SupportFacts {
        domain: facts.identity.patch_domain_id.clone(),
        owner_patch: facts.identity.owner_patch_id.clone(),
        metric_id: take(&mut input.metric_id),
        orientation_sign: sign,
        density: input.profile_policy == DENSITY,
        edges: Arc::new(edges),
        faces,
        chart_ends: take(&mut input.chart_ends),
        declarations: take(&mut input.declarations),
    })
}

pub(super) fn topology(facts: &DomainFacts, input: &mut TopologyFacts) -> Result<TopologyRemainder, Decline> {
    let uses = facts
        .snapshot
        .uses
        .iter()
        .map(|usage| {
            (
                usage.use_id.clone(),
                ChainUse {
                    domain: usage.patch_domain_id.clone(),
                    chain: usage.chain_id.clone(),
                    loop_id: usage.loop_id.clone(),
                    reverse: usage.orientation == "B_START_TO_END",
                },
            )
        })
        .collect();
    let mut loops = BTreeMap::new();
    for boundary in &facts.snapshot.loops {
        let kind = match boundary.kind.as_str() {
            "OUTER" => LoopKind::Outer,
            "HOLE" => LoopKind::Hole,
            other => return Err(Decline::Input(format!("BOUNDARY_LOOP_KIND: {other}"))),
        };
        loops.insert(
            boundary.loop_id.clone(),
            BoundaryLoop {
                domain: boundary.patch_domain_id.clone(),
                kind,
                uses: boundary.uses.clone(),
            },
        );
    }
    let triangles = input
        .triangles
        .iter()
        .map(|(id, face, _)| [id.clone(), face.clone()])
        .collect();
    Ok(TopologyRemainder {
        domain: facts.identity.patch_domain_id.clone(),
        owner_patch: facts.identity.owner_patch_id.clone(),
        uses,
        loops,
        constraints: take(&mut input.constraints),
        triangles,
        band: input.band.take(),
    })
}

pub(super) fn chords(binding: StraightBinding) -> ChordBinding {
    ChordBinding {
        refinement_power: binding.power,
        chains: binding
            .chains
            .into_iter()
            .map(|chain| ChordChain {
                chain_id: chain.id.into(),
                refined_span: chain.span,
                base_start: chain.start,
                direction: chain.direction,
                assignments: chain
                    .assignments
                    .into_iter()
                    .map(|row| ChordAssignment {
                        ordinal: row.ordinal,
                        vertex_id: row.vertex.into(),
                        projection: row.projection,
                        selected: row.selected,
                        node: row.node,
                    })
                    .collect(),
            })
            .collect(),
    }
}
