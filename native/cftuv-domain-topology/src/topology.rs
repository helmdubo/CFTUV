use crate::chart::Chart;
use crate::*;
use sha2::{Digest, Sha256};

fn stable_id(kind: &str, parts: &[&str]) -> String {
    let mut hash = Sha256::new();
    hash.update(kind.as_bytes());
    for part in parts {
        hash.update([0x1f]);
        hash.update(part.as_bytes());
    }
    format!("{kind}:{:.24}", format!("{:x}", hash.finalize()))
}

fn ordered_pair<'a>(a: &'a str, b: &'a str) -> (&'a str, &'a str) {
    if a <= b {
        (a, b)
    } else {
        (b, a)
    }
}

#[derive(Default)]
struct EdgeConstraints {
    by_edge: Index<Ids>,
    barriers: Ids,
}

impl EdgeConstraints {
    fn on(&self, edge: &str) -> Ids {
        self.by_edge.get(edge).cloned().unwrap_or_default()
    }
}

impl Input {
    fn chain(&self, id: &str) -> Result<&Chain> {
        self.chains
            .get(id)
            .ok_or_else(|| invalid(format!("unknown PhysicalChain {id}")))
    }

    fn edges_of_use(&self, id: &str) -> Result<&[String]> {
        let use_ = self
            .uses
            .get(id)
            .ok_or_else(|| invalid(format!("constraint references unknown ChainUse {id}")))?;
        Ok(&self.chain(&use_.chain)?.edges)
    }

    fn constraints_by_edge(&self) -> Result<EdgeConstraints> {
        let mut result = EdgeConstraints::default();
        for constraint in self.constraints.iter().filter(|c| c.domain == self.domain) {
            let mut add = |edge: &String| {
                result
                    .by_edge
                    .entry(edge.clone())
                    .or_default()
                    .insert(constraint.id.clone());
                if constraint.barrier {
                    result.barriers.insert(edge.clone());
                }
            };
            match constraint.kind {
                TargetKind::Edges => constraint.ids.iter().for_each(add),
                TargetKind::Use | TargetKind::Loop => {
                    let [id] = constraint.ids.as_slice() else {
                        return Err(invalid(format!(
                            "constraint {} requires one target id",
                            constraint.id
                        )));
                    };
                    if matches!(constraint.kind, TargetKind::Use) {
                        self.edges_of_use(id)?.iter().for_each(add);
                    } else {
                        let boundary = self.loops.get(id).ok_or_else(|| {
                            invalid(format!("constraint references unknown BoundaryLoop {id}"))
                        })?;
                        for use_id in &boundary.uses {
                            self.edges_of_use(use_id)?.iter().for_each(&mut add);
                        }
                    }
                }
                TargetKind::Other => (),
            }
        }
        Ok(result)
    }

    fn boundary_segment(
        &self,
        loop_id: &str,
        use_id: &str,
        use_: &ChainUse,
        edge: &str,
        ends: [&str; 2],
        constraints: &EdgeConstraints,
    ) -> Result<Segment> {
        let chain = self.chain(&use_.chain)?;
        Ok(Segment {
            id: stable_id("sparse-domain-edge", &[loop_id, use_id, edge]),
            support: stable_id(
                "domain-boundary-support",
                &[&self.domain, loop_id, use_id, edge],
            ),
            start: ends[0].to_owned(),
            end: ends[1].to_owned(),
            edge: edge.to_owned(),
            chains: Ids::from([use_.chain.clone()]),
            loops: Ids::from([loop_id.to_owned()]),
            uses: Ids::from([use_id.to_owned()]),
            constraints: constraints.on(edge),
            lineage: chain.lineage.clone(),
        })
    }

    fn loop_segments(
        &self,
        loop_id: &str,
        boundary: &BoundaryLoop,
        constraints: &EdgeConstraints,
    ) -> Result<Vec<Segment>> {
        let mut segments = Vec::new();
        for use_id in &boundary.uses {
            let use_ = self.uses.get(use_id).ok_or_else(|| {
                invalid(format!(
                    "BoundaryLoop {loop_id} references unknown ChainUse"
                ))
            })?;
            if use_.domain != self.domain || use_.loop_id.as_deref() != Some(loop_id) {
                return Err(invalid(format!(
                    "BoundaryLoop {loop_id} and ChainUse {use_id} are not reciprocal"
                )));
            }
            let chain = self.chain(&use_.chain)?;
            let size = chain.vertices.len();
            let count = if chain.closed {
                size
            } else {
                size.saturating_sub(1)
            };
            if count != chain.edges.len() || (chain.closed && size == 0) {
                return Err(invalid(format!(
                    "PhysicalChain {} edge/vertex cardinality is invalid",
                    use_.chain
                )));
            }
            // Ordered vertices determine direction. Edge IDs determine authority even if an
            // unrelated chart edge has the same endpoints or the chain edges are permuted.
            let mut by_pair = BTreeMap::new();
            for edge in &chain.edges {
                if let Some([a, b]) = self.edges.get(edge) {
                    by_pair
                        .entry(ordered_pair(a, b))
                        .or_insert_with(BTreeSet::new)
                        .insert(edge);
                }
            }
            let vertex = |i: usize| &chain.vertices[if use_.reverse { size - 1 - i } else { i }];
            for index in 0..count {
                let a = vertex(index);
                let b = vertex((index + 1) % size);
                let edge = by_pair
                    .get(&ordered_pair(a, b))
                    .filter(|matches| matches.len() == 1)
                    .and_then(|matches| matches.first())
                    .ok_or_else(|| Failure {
                        outcome: "PHYSICAL_EDGE_PROVENANCE_INCOMPLETE",
                        detail: format!("physical chain edge provenance is not total for {a}->{b}"),
                    })?;
                segments.push(self.boundary_segment(
                    loop_id,
                    use_id,
                    use_,
                    edge,
                    [a, b],
                    constraints,
                )?);
            }
        }
        Ok(segments)
    }

    fn band_loop(
        &self,
        band: &Band,
        constraints: &EdgeConstraints,
        chart: &Chart,
    ) -> Result<OrientedLoop> {
        let loop_id = stable_id("band-chart-boundary-loop", &[&self.domain]);
        let mut segments = Vec::with_capacity(band.sides.len());
        for side in &band.sides {
            let segment = if let Some(role) = side.role.wall() {
                let names = [&self.domain[..], &side.edge[..], role];
                Segment {
                    id: stable_id("band-reach-wall-edge", &names),
                    support: stable_id("chart-reach-wall-support", &names),
                    start: side.start.clone(),
                    end: side.end.clone(),
                    edge: side.edge.clone(),
                    loops: Ids::from([loop_id.clone()]),
                    chains: Ids::new(),
                    uses: Ids::new(),
                    constraints: Ids::new(),
                    lineage: Ids::new(),
                }
            } else {
                let unknown = || {
                    invalid(format!(
                        "band boundary side {} names an unknown ChainUse of this domain",
                        side.edge
                    ))
                };
                let use_id = side.use_id.as_ref().ok_or_else(unknown)?;
                let use_ = self
                    .uses
                    .get(use_id)
                    .filter(|u| u.domain == self.domain)
                    .ok_or_else(unknown)?;
                let source_loop = use_.loop_id.as_deref().ok_or_else(unknown)?;
                self.boundary_segment(
                    source_loop,
                    use_id,
                    use_,
                    &side.edge,
                    [&side.start, &side.end],
                    constraints,
                )?
            };
            segments.push(segment);
        }
        chart.orient(&loop_id, LoopKind::Outer, segments)
    }

    fn barriers(
        &self,
        constraints: &EdgeConstraints,
        boundaries: &Ids,
        chart: &Chart,
    ) -> Result<Vec<Segment>> {
        let mut result = Vec::new();
        let interior = constraints
            .barriers
            .difference(boundaries)
            .collect::<BTreeSet<_>>();
        if interior.is_empty() {
            return Ok(result);
        }
        let mut edge_uses = BTreeMap::<&str, Vec<(&str, &ChainUse)>>::new();
        for (id, use_) in self.uses.iter().filter(|(_, u)| u.domain == self.domain) {
            for edge in &self.chain(&use_.chain)?.edges {
                if interior.contains(edge) {
                    edge_uses.entry(edge).or_default().push((id, use_));
                }
            }
        }
        for edge in interior {
            let [start, end] = self
                .edges
                .get(edge)
                .ok_or_else(|| invalid(format!("unknown physical barrier edge {edge}")))?;
            if self.band.is_some()
                && !(self.points.contains_key(start) && self.points.contains_key(end))
            {
                continue;
            }
            chart.point(start)?;
            chart.point(end)?;
            let mut segment = Segment {
                id: stable_id("explicit-barrier-edge", &[edge]),
                support: stable_id("explicit-barrier-support", &[&self.domain, edge]),
                edge: edge.clone(),
                start: start.clone(),
                end: end.clone(),
                constraints: constraints.on(edge),
                chains: Ids::new(),
                uses: Ids::new(),
                loops: Ids::new(),
                lineage: Ids::new(),
            };
            for &(id, use_) in edge_uses.get(edge.as_str()).into_iter().flatten() {
                segment.uses.insert(id.to_owned());
                segment.chains.insert(use_.chain.clone());
                segment.loops.extend(use_.loop_id.iter().cloned());
                segment
                    .lineage
                    .extend(self.chain(&use_.chain)?.lineage.iter().cloned());
            }
            result.push(segment);
        }
        Ok(result)
    }

    pub(crate) fn build(&self) -> Result<Geometry> {
        let constraints = self.constraints_by_edge()?;
        let chart = Chart::read(&self.points)?;
        let mut geometry = Geometry::default();
        if let Some(band) = &self.band {
            geometry
                .outer
                .push(self.band_loop(band, &constraints, &chart)?);
            geometry.contributors.extend(
                self.triangles
                    .iter()
                    .filter(|[tri, _]| band.support.contains(tri))
                    .map(|[_, face]| face.clone()),
            );
        } else {
            for (id, boundary) in self.loops.iter().filter(|(_, l)| l.domain == self.domain) {
                let segments = self.loop_segments(id, boundary, &constraints)?;
                let oriented = chart.orient(id, boundary.kind, segments)?;
                match boundary.kind {
                    LoopKind::Outer => geometry.outer.push(oriented),
                    LoopKind::Hole => geometry.holes.push(oriented),
                }
            }
            if geometry.outer.len() != 1 {
                return Err(invalid(
                    "PatchDomain must provide exactly one connected OUTER BoundaryLoopV1",
                ));
            }
            geometry.contributors.extend(
                self.faces
                    .iter()
                    .filter(|[_, patch]| patch == &self.owner_patch)
                    .map(|[id, _]| id.clone()),
            );
        }
        let boundary_edges = geometry
            .outer
            .iter()
            .chain(&geometry.holes)
            .flat_map(|l| &l.segments)
            .map(|s| s.edge.clone())
            .collect();
        geometry.barriers = self.barriers(&constraints, &boundary_edges, &chart)?;
        Ok(geometry)
    }
}
