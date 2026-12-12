//! Resolve whole-chain selection on the complete graph before slicing by patch.
//! A seam partner is checked even when it lies outside the evaluation set.
use std::collections::{BTreeMap, BTreeSet, HashMap};

use super::token::{
    typed,
    Part::{Closed, Names, Numbers},
};
use super::{
    chains::canonical, invalid, refused, Chain, Face, Loop, Neighbour, PatchFacts, Result, Triangle,
};
pub use cftuv_analysis::{
    analyze, analyze_with_classifier, AnalysisBundle, InvalidSource, SourceBuffers,
};

#[derive(Debug)]
pub struct Selection {
    pub revision: String,
    pub request_id: String,
    pub patches: Vec<PatchFacts>,
    pub added: usize,
    pub completed: usize,
}

fn ids(values: &[usize]) -> Vec<i64> {
    values.iter().map(|&x| x as i64).collect()
}

fn loops(node: &cftuv_analysis::PatchNode) -> Vec<Loop> {
    node.boundary_loops
        .iter()
        .map(|boundary| Loop {
            kind: boundary.kind.as_str().to_owned(),
            corners: boundary
                .corners
                .iter()
                .map(|c| {
                    [
                        c.prev_chain_index as i64,
                        c.next_chain_index as i64,
                        c.vert_index as i64,
                    ]
                })
                .collect(),
            chains: boundary
                .normalized_chains
                .iter()
                .map(|c| Chain {
                    source: c.source_chain_index as i64,
                    source_closed: c.source_is_closed,
                    closed: c.is_closed,
                    neighbour: c.neighbor.as_str().to_owned(),
                    vertices: ids(&c.vert_indices),
                    edges: ids(&c.edge_indices),
                })
                .collect(),
        })
        .collect()
}

type Key = (bool, Vec<i64>, Vec<i64>);
struct Uses {
    kind: String,
    patches: Vec<usize>,
    conflict: bool,
}

impl Uses {
    fn validate(&self) -> Result<()> {
        const BAD: &str = "ENVELOPE_DEBUG_PHYSICAL_CHAIN_INVALID";
        if self.conflict {
            return Err(refused(
                BAD,
                "one canonical PhysicalChain has conflicting host neighbor kinds",
            ));
        }
        match (self.kind.as_str(), self.patches.as_slice()) {
            ("SEAM_SELF", [a, b]) if a == b => Ok(()),
            ("PATCH", [a, b]) if a != b => Ok(()),
            ("SEAM_SELF", _) => Err(refused(
                "ENVELOPE_DEBUG_SELF_SEAM_USE_PAIR_UNAVAILABLE",
                "SEAM_SELF requires exactly two host ChainUses in one PatchDomain",
            )),
            ("PATCH", _) => Err(refused(
                "ENVELOPE_DEBUG_CHAIN_USE_PAIR_UNAVAILABLE",
                "physical seam requires two exact whole-chain patch-side uses",
            )),
            ("MESH_BORDER", [_]) => Ok(()),
            _ => Err(refused(
                BAD,
                "ordinary host boundary source requires exactly one ChainUse",
            )),
        }
    }
}

fn physical_chains(patches: &[PatchFacts]) -> Result<BTreeMap<Key, Uses>> {
    let mut groups = BTreeMap::new();
    for (index, p) in patches.iter().enumerate() {
        for chain in p.loops.iter().flat_map(|boundary| &boundary.chains) {
            let (edges, vertices, _) = canonical(chain)?;
            let group = groups
                .entry((chain.closed, edges, vertices))
                .or_insert_with(|| Uses {
                    kind: chain.neighbour.clone(),
                    patches: vec![],
                    conflict: false,
                });
            group.patches.push(index);
            group.conflict |= group.kind != chain.neighbour;
        }
    }
    Ok(groups)
}

pub fn select(bundle: &AnalysisBundle, requested: &[i64]) -> Result<Selection> {
    resolve_selection(bundle, requested, false)
}

/// A strip rail ends at the first excluded edge, even on a straight physical seam.
pub fn select_rails(bundle: &AnalysisBundle, requested: &[i64]) -> Result<Selection> {
    resolve_selection(bundle, requested, true)
}

/// Keep all boundary runs and their source lineage. Both uses of a seam split at
/// the same vertices, including when a closed run crosses the storage origin.
fn split_rails(boundary: &mut Loop, rails: &BTreeSet<i64>) -> Result<()> {
    for chain in std::mem::take(&mut boundary.chains) {
        let n = chain.edges.len();
        let mut cuts: Vec<_> = (usize::from(!chain.closed)..n)
            .filter(|&i| {
                rails.contains(&chain.edges[i]) != rails.contains(&chain.edges[(i + n - 1) % n])
            })
            .collect();
        if cuts.is_empty() {
            boundary.chains.push(chain);
            continue;
        }
        canonical(&chain)?;
        if chain.closed {
            cuts.push(cuts[0] + n);
        } else {
            cuts.insert(0, 0);
            cuts.push(n);
        }
        for span in cuts.windows(2) {
            let (a, b) = (span[0], span[1]);
            boundary.chains.push(Chain {
                source: chain.source,
                source_closed: chain.source_closed,
                closed: false,
                neighbour: chain.neighbour.clone(),
                vertices: (a..=b)
                    .map(|i| chain.vertices[if chain.closed { i % n } else { i }])
                    .collect(),
                edges: (a..b).map(|i| chain.edges[i % n]).collect(),
            });
        }
    }
    Ok(())
}

fn resolve_selection(
    bundle: &AnalysisBundle,
    requested: &[i64],
    rails_only: bool,
) -> Result<Selection> {
    let rev = &bundle.source_revision;
    let source = rev.source_name.trim();
    if source.is_empty() || rev.digest.trim().is_empty() {
        return Err(invalid(
            "AnalysisBundle SourceRevision requires non-empty source_name and digest",
        ));
    }
    let revision = format!("host-source:{}:{source}", rev.digest.trim());
    if requested.is_empty() {
        return Err(refused(
            "ENVELOPE_DEBUG_EMPTY_SELECTION",
            "Envelope debug requires at least one selected physical edge",
        ));
    }
    let requested: BTreeSet<_> = requested.iter().copied().collect();
    let surface = &bundle.patch_surface;
    let known: BTreeSet<_> = surface.edges.iter().map(|e| e.edge_id as i64).collect();
    let unknown = requested.difference(&known).collect::<Vec<_>>();
    if !unknown.is_empty() {
        return Err(refused(
            "ENVELOPE_DEBUG_SELECTED_EDGE_UNKNOWN",
            format!("selected physical edges are absent from AnalysisBundle: {unknown:?}"),
        ));
    }
    let mut patches = bundle
        .patch_graph
        .nodes
        .iter()
        .map(|node| PatchFacts {
            id: node.patch_id as i64,
            loops: loops(node),
            ..Default::default()
        })
        .collect::<Vec<_>>();
    if rails_only {
        for boundary in patches.iter_mut().flat_map(|patch| &mut patch.loops) {
            split_rails(boundary, &requested)?;
        }
    }
    let groups = physical_chains(&patches)?;
    let mut selected = BTreeSet::<i64>::new();
    let mut completed = 0;
    for (_, edges, _) in groups.keys() {
        if edges.iter().any(|e| requested.contains(e)) {
            if edges.iter().any(|e| !requested.contains(e)) {
                if rails_only {
                    return Err(invalid("a strip rail crosses its source boundary"));
                }
                completed += 1;
            }
            selected.extend(edges);
        }
    }
    let missing = requested.difference(&selected).collect::<Vec<_>>();
    if !missing.is_empty() {
        return Err(refused("ENVELOPE_DEBUG_SELECTED_EDGE_OFF_PHYSICAL_CHAIN",
            format!("selected physical edges belong to no PhysicalChain and cannot be completed: {missing:?}")));
    }
    let mut physical = Vec::new();
    for ((closed, edges, vertices), group) in &groups {
        if !edges.iter().any(|e| selected.contains(e)) {
            continue;
        }
        physical.push(typed(
            "physical-chain",
            &revision,
            &[Closed(*closed), Numbers(edges), Numbers(vertices)],
        ));
        for &patch in &group.patches {
            patches[patch].selected.extend(edges);
        }
    }
    for group in groups.values() {
        if group
            .patches
            .iter()
            .any(|&id| !patches[id].selected.is_empty())
        {
            group.validate()?;
        }
    }
    physical.sort_unstable();
    let request_id = typed("decal-request", &revision, &[Names(&physical)]);
    slice(bundle, &mut patches)?;
    patches.retain(|p| !p.selected.is_empty());
    if patches.iter().any(|p| p.loops.iter().any(|l| l.kind == "INACTIVE")) {
        return Err(invalid("BEVEL_INACTIVE_PATCH_SELECTED"));
    }
    Ok(Selection {
        revision,
        request_id,
        patches,
        added: selected.len() - requested.len(),
        completed,
    })
}

fn slice(bundle: &AnalysisBundle, patches: &mut [PatchFacts]) -> Result<()> {
    let s = &bundle.patch_surface;
    let positions: HashMap<_, _> = s
        .vertices
        .iter()
        .map(|v| (v.vertex_id, v.position))
        .collect();
    let edges: HashMap<_, _> = s.edges.iter().map(|e| (e.edge_id, e.vertex_ids)).collect();
    let mut incident: HashMap<usize, Vec<usize>> = HashMap::new();
    let mut by_patch = vec![Vec::new(); patches.len()];
    for (index, f) in s.faces.iter().enumerate() {
        by_patch
            .get_mut(f.patch_id)
            .ok_or_else(|| invalid("unknown face patch"))?
            .push(index);
        for &v in &f.vertex_cycle {
            incident.entry(v).or_default().push(index);
        }
    }
    let mut triangles = vec![Vec::new(); patches.len()];
    for t in &s.triangles {
        let id = bundle
            .patch_graph
            .face_to_patch
            .get(t.source_face_id)
            .copied()
            .flatten()
            .ok_or_else(|| invalid("unknown triangle patch"))?;
        triangles
            .get_mut(id)
            .ok_or_else(|| invalid("unknown patch"))?
            .push(t);
    }
    for (index, p) in patches.iter_mut().enumerate() {
        if p.selected.is_empty() {
            continue;
        }
        p.selected.sort_unstable();
        p.selected.dedup();
        let mut vertices = BTreeSet::<usize>::new();
        let mut edge_ids = BTreeSet::<usize>::new();
        let mut ring = BTreeSet::<usize>::new();
        for &i in &by_patch[index] {
            let f = &s.faces[i];
            vertices.extend(&f.vertex_cycle);
            edge_ids.extend(&f.edge_cycle);
            p.faces.push(Face {
                id: f.face_id as i64,
                vertices: ids(&f.vertex_cycle),
                edges: ids(&f.edge_cycle),
                normal: f.polygon_normal,
                triangles: ids(&f.triangle_ids),
            });
        }
        let pos = |v: &usize| {
            positions
                .get(v)
                .copied()
                .ok_or_else(|| invalid("unknown surface vertex"))
        };
        for id in vertices {
            p.vertices.push((id as i64, pos(&id)?));
            ring.extend(&incident[&id]);
        }
        for id in edge_ids {
            let row = edges
                .get(&id)
                .ok_or_else(|| invalid("unknown surface edge"))?;
            p.edges.push((id as i64, row.map(|v| v as i64)));
        }
        for t in &triangles[index] {
            p.triangles.push(Triangle {
                id: t.triangle_id as i64,
                face: t.source_face_id as i64,
                vertices: t.vertex_ids.map(|v| v as i64),
                edges: t.physical_edge_ids.map(|e| e.map(|i| i as i64)),
                normal: t.triangle_normal,
            });
        }
        for i in ring {
            let f = &s.faces[i];
            if f.patch_id == index {
                continue;
            }
            p.neighbours.push(Neighbour {
                id: f.face_id as i64,
                patch: f.patch_id as i64,
                vertices: ids(&f.vertex_cycle),
                positions: f.vertex_cycle.iter().map(pos).collect::<Result<_>>()?,
            });
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn two_quads() -> AnalysisBundle {
        analyze(
            SourceBuffers {
                positions: &[
                    0., 0., 0., 1., 0., 0., 2., 0., 0., 0., 1., 0., 1., 1., 0., 2., 1., 0.,
                ],
                edge_vertices: &[0, 1, 1, 2, 2, 5, 5, 4, 4, 3, 3, 0, 1, 4],
                edge_seams: &[0, 0, 0, 0, 0, 0, 1],
                loop_vertices: &[0, 1, 4, 3, 1, 2, 5, 4],
                face_starts: &[0, 4],
                face_sizes: &[4, 4],
            },
            "two",
            None,
        )
        .unwrap()
    }

    #[test]
    fn strip_rails_split_both_uses_of_a_straight_seam_before_projection() {
        use crate::export::snapshot::{resolve, Request, ScaleLaw};
        let bundle = analyze(
            SourceBuffers {
                positions: &[
                    0., 0., 0., 1., 0., 0., 2., 0., 0., 0., 1., 0., 1., 1., 0., 2., 1., 0., 0., 2.,
                    0., 1., 2., 0., 2., 2., 0.,
                ],
                edge_vertices: &[
                    0, 1, 1, 2, 2, 5, 5, 8, 8, 7, 7, 6, 6, 3, 3, 0, 3, 4, 4, 5, 1, 4, 4, 7,
                ],
                edge_seams: &[0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 0, 0],
                loop_vertices: &[0, 1, 4, 3, 1, 2, 5, 4, 3, 4, 7, 6, 4, 5, 8, 7],
                face_starts: &[0, 4, 8, 12],
                face_sizes: &[4; 4],
            },
            "strip",
            None,
        )
        .unwrap();
        let default = select(&bundle, &[8]).unwrap();
        assert_eq!((default.added, default.completed), (1, 1));
        assert!(default.patches.iter().all(|p| p.selected == [8, 9]));
        let rails = select_rails(&bundle, &[8]).unwrap();
        assert_eq!((rails.added, rails.completed), (0, 0));
        assert_eq!(rails.patches.len(), 2);
        let request = Request {
            revision: rails.revision.clone(),
            request_id: Some(rails.request_id),
            alpha: "0.1".into(),
            density: Some(2),
            orders: vec!["NATIVE".into(); 4],
            code_identity: "test".into(),
            ..Default::default()
        };
        let mut sides = BTreeSet::new();
        for patch in rails.patches {
            assert_eq!(patch.selected, [8]);
            let (input, _) = resolve(&patch, &request, ScaleLaw::default(), false).unwrap();
            assert_eq!(input.topology.selected.len(), 1);
            let used = input
                .snapshot
                .uses
                .iter()
                .find(|u| input.topology.selected.contains(&u.use_id))
                .unwrap();
            let source = input
                .snapshot
                .chains
                .iter()
                .find(|c| c.chain_id == used.chain_id)
                .unwrap();
            assert_eq!(source.edges, [format!("host-edge:{}:8", rails.revision)]);
            sides.insert(used.orientation.clone());
        }
        assert_eq!(sides.len(), 2);
    }

    #[test]
    fn strip_rails_keep_the_wrapped_run_of_a_closed_boundary_whole() {
        let mut boundary = Loop {
            kind: "HOLE".into(),
            corners: vec![],
            chains: vec![Chain {
                source: 2,
                source_closed: true,
                closed: true,
                neighbour: "PATCH".into(),
                vertices: vec![10, 11, 12, 13],
                edges: vec![0, 1, 2, 3],
            }],
        };
        split_rails(&mut boundary, &BTreeSet::from([0, 3])).unwrap();
        assert_eq!(boundary.chains.len(), 2);
        assert_eq!(boundary.chains[0].edges, [1, 2]);
        assert_eq!(boundary.chains[1].edges, [3, 0]);
        assert_eq!(boundary.chains[1].vertices, [13, 10, 11]);
        assert!(boundary
            .chains
            .iter()
            .all(|c| c.source == 2 && c.source_closed && !c.closed));
    }

    #[test]
    fn select_validates_partners_before_slicing_the_graph() {
        let mut bundle = two_quads();
        let left = select(&bundle, &[0]).unwrap();
        assert_eq!(left.patches.len(), 1);
        assert_eq!(left.patches[0].neighbours[0].id, 1);
        assert_eq!(left.patches[0].triangles.len(), 2);
        let seam = select(&bundle, &[6]).unwrap();
        assert_eq!(seam.patches.len(), 2);
        assert!(seam.patches.iter().all(|p| p.selected == [6]));
        assert_eq!(
            select(&bundle, &[6, 6]).unwrap().request_id,
            seam.request_id
        );
        assert_ne!(seam.request_id, left.request_id);
        assert!(select(&bundle, &[]).is_err());
        assert!(select(&bundle, &[7]).is_err());
        bundle.patch_graph.nodes[1].boundary_loops.clear();
        assert!(select(&bundle, &[0]).is_err());
    }
}
