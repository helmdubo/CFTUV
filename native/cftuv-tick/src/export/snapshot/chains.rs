use super::surface::Source;
use super::token::{
    token, typed,
    Part::{Closed, Numbers, Text, N},
};
use super::{invalid, refused, Chain, PatchFacts, Result, SnapshotInput};
use cftuv_domain_topology::{Constraint, TargetKind, Terminal};
use cftuv_prepared::{BoundaryLoop, Chain as PhysicalChain, ChainUse};
use std::collections::{BTreeMap, BTreeSet};

const BAD_CHAIN: &str = "ENVELOPE_DEBUG_PHYSICAL_CHAIN_INVALID";
const PARTIAL: &str = "ENVELOPE_DEBUG_PARTIAL_CHAIN_SELECTION_UNSUPPORTED";

/// Compare edges first, then vertices. A closed path may also rotate before reversal.
pub(super) fn canonical(chain: &Chain) -> Result<(Vec<i64>, Vec<i64>, bool)> {
    let mut vertices = chain.vertices.as_slice();
    let edges = &chain.edges;
    if chain.closed && vertices.len() > 1 && vertices.first() == vertices.last() {
        vertices = &vertices[..vertices.len() - 1];
    }
    let n = vertices.len();
    if n < 2 || edges.len() != n - usize::from(!chain.closed) {
        return Err(refused(
            BAD_CHAIN,
            "host BoundaryChain does not satisfy open E=V-1 or closed E=V",
        ));
    }
    if !chain.closed {
        let reverse = edges
            .iter()
            .rev()
            .cmp(edges)
            .then_with(|| vertices.iter().rev().cmp(vertices))
            .is_lt();
        if reverse {
            return Ok((
                edges.iter().rev().copied().collect(),
                vertices.iter().rev().copied().collect(),
                true,
            ));
        }
        return Ok((edges.clone(), vertices.to_vec(), false));
    }
    let least = *edges.iter().min().unwrap();
    let mut best = None;
    for i in 0..n {
        for reversed in [false, true] {
            let index = |j: usize| {
                if reversed {
                    (i + n - j) % n
                } else {
                    (i + j) % n
                }
            };
            if edges[index(usize::from(reversed))] != least {
                continue;
            }
            let e: Vec<_> = (0..n)
                .map(|j| edges[index(j + usize::from(reversed))])
                .collect();
            let v: Vec<_> = (0..n).map(|j| vertices[index(j)]).collect();
            if best
                .as_ref()
                .is_none_or(|(old_e, old_v, _)| (&e, &v) < (old_e, old_v))
            {
                best = Some((e, v, reversed));
            }
        }
    }
    Ok(best.unwrap())
}

struct Group {
    physical: PhysicalChain,
    kind: &'static str,
    uses: usize,
    indices: Vec<i64>,
}

fn constraint(id: String, domain: &str, kind: TargetKind, target: &str) -> Constraint {
    Constraint {
        id,
        domain: domain.into(),
        barrier: false,
        kind,
        ids: vec![target.into()],
    }
}

pub(super) fn project(
    patch: &PatchFacts,
    source: &Source,
    input: &mut SnapshotInput,
) -> Result<BTreeSet<String>> {
    let id = patch.id;
    let r = source.revision;
    let domain = &input.identity.patch_domain_id;
    let owner = &input.identity.owner_patch_id;
    let mut groups = BTreeMap::<String, Group>::new();
    let facts = &mut input.snapshot;
    let graph = &mut input.topology;
    for (l, boundary) in patch.loops.iter().enumerate() {
        let l = l as i64;
        if !matches!(boundary.kind.as_str(), "OUTER" | "HOLE") {
            return Err(invalid(format!("unknown loop kind {}", boundary.kind)));
        }
        let loop_id = typed("boundary-loop", r, &[N(id), N(l)]);
        let boundary_id = typed("topological-boundary", r, &[N(id), N(l)]);
        graph
            .constraints
            .push(constraint(boundary_id, domain, TargetKind::Loop, &loop_id));
        let mut ordered = Vec::with_capacity(boundary.chains.len());
        for (c, chain) in boundary.chains.iter().enumerate() {
            let c = c as i64;
            let (edges, vertices, reverse) = canonical(chain)?;
            for (i, &edge) in edges.iter().enumerate() {
                source.verify(edge, vertices[i], vertices[(i + 1) % vertices.len()])?;
            }
            let kind = match chain.neighbour.as_str() {
                "SEAM_SELF" => "SEAM_SELF",
                "PATCH" => "PHYSICAL_SEAM",
                "MESH_BORDER" => "PHYSICAL_DECAL_SOURCE",
                _ => return Err(refused(BAD_CHAIN, "unknown host neighbor kind")),
            };
            let chain_id = typed(
                "physical-chain",
                r,
                &[Closed(chain.closed), Numbers(&edges), Numbers(&vertices)],
            );
            let group = groups.entry(chain_id.clone()).or_insert_with(|| Group {
                physical: PhysicalChain {
                    chain_id: chain_id.clone(),
                    closed: chain.closed,
                    vertices: source.vertices(&vertices),
                    edges: source.edges(&edges),
                },
                kind,
                uses: 0,
                indices: edges.clone(),
            });
            if group.kind != kind {
                return Err(refused(
                    BAD_CHAIN,
                    "one canonical PhysicalChain has conflicting host neighbor kinds",
                ));
            }
            group.uses += 1;
            graph
                .source_lineage
                .entry(chain_id.clone())
                .or_default()
                .insert(typed("physical-lineage", r, &[Numbers(&edges)]));
            let reference = [N(id), N(l), N(c)];
            let records = graph.record_lineage.entry(chain_id.clone()).or_default();
            records.insert(typed("chain-record", r, &reference));
            let parent = token("chain-source", r, &[N(id), N(l), N(chain.source)]);
            records.insert(format!("chain-source:{owner}:{parent}"));
            let use_id = typed("chain-use", r, &[N(id), N(l), N(c), Numbers(&edges)]);
            let launch = typed("source-launch", r, &reference);
            let sector = typed("owner-sector", r, &reference);
            graph
                .constraints
                .push(constraint(launch.clone(), domain, TargetKind::Use, &use_id));
            graph.launches.insert(use_id.clone(), launch);
            graph.sectors.push([use_id.clone(), sector]);
            if !chain.closed {
                for (role, endpoint) in [
                    ("START", vertices[0]),
                    ("END", vertices[vertices.len() - 1]),
                ] {
                    graph.terminals.push(Terminal {
                        id: typed("terminal", r, &[N(id), N(l), N(c), Text(role)]),
                        domain: domain.clone(),
                        use_id: use_id.clone(),
                        vertex: source.vertex(endpoint),
                    });
                }
            }
            ordered.push(use_id.clone());
            facts.uses.push(ChainUse {
                use_id,
                chain_id,
                owner_patch_id: owner.clone(),
                patch_domain_id: domain.clone(),
                loop_id: Some(loop_id.clone()),
                orientation: if reverse {
                    "B_START_TO_END"
                } else {
                    "A_START_TO_END"
                }
                .into(),
            });
        }
        facts.loops.push(BoundaryLoop {
            loop_id,
            patch_domain_id: domain.clone(),
            kind: boundary.kind.clone(),
            uses: ordered,
        });
    }
    if groups.is_empty() {
        return Err(refused("SOURCE_HAS_NO_BOUNDARY_CHAIN","AnalysisBundle contains no BoundaryChain records: mark a UV seam or select an open boundary"));
    }
    let selected: BTreeSet<_> = patch.selected.iter().copied().collect();
    if selected.is_empty() {
        return Err(refused(
            "ENVELOPE_DEBUG_EMPTY_SELECTION",
            "Envelope debug requires at least one selected physical edge",
        ));
    }
    let known = patch.edges.iter().map(|&(id, _)| id).collect();
    let unknown: Vec<_> = selected.difference(&known).copied().collect();
    if !unknown.is_empty() {
        return Err(refused(
            "ENVELOPE_DEBUG_SELECTED_EDGE_UNKNOWN",
            format!("selected physical edges are absent from AnalysisBundle: {unknown:?}"),
        ));
    }
    let mut chosen = BTreeSet::new();
    let mut covered = BTreeSet::new();
    for (key, group) in groups {
        match (group.kind, group.uses) {
            ("SEAM_SELF", 2) | ("PHYSICAL_SEAM" | "PHYSICAL_DECAL_SOURCE", 1) => {}
            ("SEAM_SELF", _) => {
                return Err(refused(
                    "ENVELOPE_DEBUG_SELF_SEAM_USE_PAIR_UNAVAILABLE",
                    "SEAM_SELF requires exactly two host ChainUses in one PatchDomain",
                ))
            }
            ("PHYSICAL_SEAM", _) => {
                return Err(refused(
                    "ENVELOPE_DEBUG_CHAIN_USE_PAIR_UNAVAILABLE",
                    "physical seam requires two exact whole-chain patch-side uses",
                ))
            }
            _ => {
                return Err(refused(
                    BAD_CHAIN,
                    "ordinary host boundary source requires exactly one ChainUse",
                ))
            }
        }
        let edges: BTreeSet<_> = group.indices.into_iter().collect();
        if !selected.is_disjoint(&edges) {
            if !edges.is_subset(&selected) {
                let overlap: Vec<_> = selected.intersection(&edges).collect();
                return Err(refused(PARTIAL,format!(
                    "V0 accepts only complete PhysicalChain selection; selected={overlap:?} chain={:?}",
                    edges.iter().collect::<Vec<_>>())));
            }
            chosen.insert(key);
            covered.extend(edges);
        }
        facts.chains.push(group.physical);
        input.station_law.kinds.push(group.kind.into());
    }
    if covered != selected {
        return Err(refused(
            PARTIAL,
            "selected edges do not resolve to an exact set of whole PhysicalChains",
        ));
    }
    graph.selected = facts
        .uses
        .iter()
        .filter(|u| chosen.contains(&u.chain_id))
        .map(|u| u.use_id.clone())
        .collect();
    facts.uses.sort_unstable_by(|a, b| a.use_id.cmp(&b.use_id));
    facts
        .loops
        .sort_unstable_by(|a, b| a.loop_id.cmp(&b.loop_id));
    graph.constraints.sort_unstable_by(|a, b| a.id.cmp(&b.id));
    graph.terminals.sort_unstable_by(|a, b| a.id.cmp(&b.id));
    graph.sectors.sort_unstable();
    Ok(chosen)
}
