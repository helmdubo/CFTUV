use super::metric::Metric;
use super::token::{
    typed,
    Part::{Text, N},
};
use super::{invalid, measure, refused, MetricFailure, PatchFacts, Result, SnapshotInput};
use cftuv_angular::{self as angular, Chart, Decision, PatchInput, Point, Reason, Site};
use cftuv_domain_topology::{AngularSector, Corner, Declaration};
use std::collections::{BTreeMap, BTreeSet};

pub(super) fn unavailable(detail: &str) -> MetricFailure {
    refused(
        "ENVELOPE_DEBUG_EXACT_ANGULAR_CERTIFICATE_UNAVAILABLE",
        detail,
    )
}

fn failure(error: angular::Decline) -> MetricFailure {
    unavailable(match error.reason {
        Reason::MissingAnchor => "BoundaryCorner source vertex is absent from PatchSurfaceIR",
        Reason::MissingChain => "BoundaryCorner incident ChainUse references are incomplete",
        Reason::NotEndpoint => "BoundaryCorner anchor is not a physical ChainUse endpoint",
        Reason::DegenerateSupport => "BoundaryCorner incident support is degenerate",
        Reason::NoOwnerFace => "BoundaryCorner support has no exact owner-face direction",
        Reason::OwnerDirectionsDisagree => "BoundaryCorner owner-face directions disagree",
        Reason::FullTurn => "exact 2*pi corner must be Terminal/Junction, not Angular",
        Reason::InteriorSidesDisagree => "BoundaryCorner exact owner-interior sides disagree",
        Reason::MissingPoint => "BoundaryCorner support has no chart coordinate",
        _ => "invalid angular patch input",
    })
}

fn sites(patch: &PatchFacts) -> Result<Vec<Site>> {
    let mut result = Vec::new();
    for (index, boundary) in patch.loops.iter().enumerate() {
        let l = index as i64;
        let reference = |c: usize| (patch.id, l, c as i64);
        let mut by_source = BTreeMap::<i64, Vec<usize>>::new();
        for (i, c) in boundary.chains.iter().enumerate() {
            by_source.entry(c.source).or_default().push(i);
        }
        for (key, &[a, b, anchor]) in boundary.corners.iter().enumerate() {
            let (Some(first), Some(last)) = (by_source.get(&a), by_source.get(&b)) else {
                return Err(unavailable(
                    "BoundaryCorner incident ChainUse references are incomplete",
                ));
            };
            let (prev, next) = (first[first.len() - 1], last[0]);
            let at_end = |i: usize| {
                let v = &boundary.chains[i].vertices;
                v.first() == Some(&anchor) || v.last() == Some(&anchor)
            };
            // The analyzer can mark a geometric corner away from a chain junction on a smooth ring.
            let joined = at_end(prev) && at_end(next);
            result.push(Site {
                key: (patch.id, l, key as i64),
                cut: false,
                anchor,
                incoming: joined.then(|| reference(prev)),
                outgoing: joined.then(|| reference(next)),
            });
        }
        for chain in by_source.values().filter(|v| v.len() > 1) {
            let closed = boundary.chains[chain[0]].source_closed;
            for i in 0..chain.len() - usize::from(!closed) {
                let (prev, next) = (chain[i], chain[(i + 1) % chain.len()]);
                let anchor = *boundary.chains[prev]
                    .vertices
                    .last()
                    .ok_or_else(|| invalid("empty incident chain"))?;
                // Refining a single closed chain can expose its original
                // geometric corner as the closing cut. It is the same ordered
                // pair of uses at the very same vertex, not a second sector.
                if closed && next == chain[0] {
                    let source = boundary.chains[prev].source;
                    if boundary.chains[next].vertices.first() == Some(&anchor)
                        && boundary.corners.contains(&[source, source, anchor])
                    {
                        continue;
                    }
                }
                result.push(Site {
                    key: reference(prev),
                    cut: true,
                    anchor,
                    incoming: Some(reference(prev)),
                    outgoing: Some(reference(next)),
                });
            }
        }
    }
    Ok(result)
}

/// A ring cut duplicates vertices on the chart. Assign temporary point indices to the
/// right-hand copies and redirect the chart-side edges and faces before evaluating sites.
fn chart(
    patch: &PatchFacts,
    revision: &str,
    metric: &Metric,
    counters: &mut BTreeMap<&'static str, u64>,
) -> Result<PatchInput> {
    let frame = &metric.frame;
    let owner_sign = match frame.chart_orientation.as_str() {
        "COORDINATE_CCW_MATCHES_OWNER_PATCH" => 1,
        "COORDINATE_CW_MATCHES_OWNER_PATCH" => -1,
        _ => return Err(invalid("missing chart orientation")),
    };
    let mut points = Vec::with_capacity(frame.coordinates.len());
    let mut names: BTreeMap<_, _> = patch
        .vertices
        .iter()
        .map(|(v, _)| (format!("host-vertex:{revision}:{v}"), *v))
        .collect();
    let mut copies = BTreeSet::new();
    let mut seen = BTreeSet::new();
    let mut next = i64::MIN;
    for (name, x, y) in &frame.coordinates {
        let id = if let Some(original) = name.strip_suffix("|cut:R") {
            let source = names
                .get(original)
                .ok_or_else(|| invalid("ring copy without source vertex"))?;
            copies.insert(*source);
            while patch.vertices.iter().any(|(v, _)| *v == next) {
                next += 1;
            }
            let key = next;
            next += 1;
            names.insert(name.clone(), key);
            key
        } else {
            *names
                .get(name)
                .ok_or_else(|| invalid("unknown vertex on chart"))?
        };
        if !seen.insert(id) {
            return Err(invalid("duplicate vertex on chart"));
        }
        points.push(Point {
            id,
            xy: [x.clone(), y.clone()],
        });
    }
    let id = |name: &str| {
        names
            .get(name)
            .copied()
            .ok_or_else(|| invalid("chart vertex is absent"))
    };
    let mut ends = BTreeMap::new();
    for [a, b, x, y] in &metric.chart_ends {
        ends.insert((id(a)?, id(b)?), (id(x)?, id(y)?));
    }
    let mut chains = Vec::new();
    let mut edges = BTreeMap::new();
    for (l, boundary) in patch.loops.iter().enumerate() {
        for (i, c) in boundary.chains.iter().enumerate() {
            let reference = (patch.id, l as i64, i as i64);
            let mut vertices = c.vertices.clone();
            if vertices.len() < 2 {
                return Err(invalid("empty angular support"));
            }
            if c.closed && vertices.first() != vertices.last() {
                vertices.push(vertices[0]);
            }
            if c.edges.len() + 1 != vertices.len() {
                return Err(invalid("inconsistent angular support"));
            }
            if metric.band.is_some() {
                let last = c.edges.len() - 1;
                edges.insert((reference, vertices[last + 1]), c.edges[last]);
                edges.insert((reference, vertices[0]), c.edges[0]);
                for j in 0..c.edges.len() {
                    if let Some(&(a, b)) =
                        ends.get(&(c.vertices[j], c.vertices[(j + 1) % c.vertices.len()]))
                    {
                        vertices[j] = a;
                        vertices[j + 1] = b;
                    }
                }
            }
            chains.push(angular::Chain {
                reference,
                vertices,
                edges: c.edges.clone(),
            });
        }
    }
    let mut faces = Vec::new();
    let mut beyond = BTreeSet::new();
    for face in &patch.faces {
        let name = format!("host-face:{revision}:{}", face.id);
        let vertices = match metric.chart_cycles.get(&name) {
            Some(cycle) => cycle.iter().map(|v| id(v)).collect::<Result<Vec<_>>>()?,
            None => face.vertices.clone(),
        };
        if let Some(band) = &metric.band {
            if vertices.iter().any(|v| !seen.contains(v))
                || !face.triangles.iter().any(|i| {
                    band.support
                        .contains(&format!("host-triangle:{revision}:{i}"))
                })
            {
                beyond.extend(face.edges.iter().copied());
            }
        } else if vertices.iter().any(|v| !seen.contains(v)) {
            return Err(invalid("affine chart misses an owner vertex"));
        }
        faces.push(angular::Face {
            id: face.id,
            vertices,
            edges: face.edges.clone(),
            triangles: face.triangles.clone(),
        });
    }
    let mut sites = sites(patch)?;
    sites.retain(|site| {
        if site.incoming.is_none() {
            return true;
        }
        let reason = if copies.contains(&site.anchor) {
            "ANGULAR_CORNERS_AT_RING_CUT"
        } else if metric.band.is_some()
            && [site.incoming, site.outgoing]
                .into_iter()
                .flatten()
                .any(|r| {
                    edges
                        .get(&(r, site.anchor))
                        .is_some_and(|edge| beyond.contains(edge))
                })
        {
            "ANGULAR_CORNERS_BEYOND_CHART_REACH"
        } else {
            return true;
        };
        *counters.entry(reason).or_default() += 1;
        *counters
            .entry(if site.cut {
                "ANGULAR_CUT_VERTICES_CONSIDERED"
            } else {
                "ANGULAR_CORNERS_CONSIDERED"
            })
            .or_default() += 1;
        false
    });
    let [a, b, c, d] = frame.gram.clone();
    Ok(PatchInput {
        version: 1,
        patch_id: patch.id,
        owner_sign,
        gram: [[a, b], [c, d]],
        chart: Chart::RationalAffine,
        band_or_ring_cut: false,
        points,
        chains,
        faces,
        sites,
        present_vertices: patch.vertices.iter().map(|p| p.0).collect(),
        support_triangles: None,
    })
}

pub fn angles(
    input: &mut SnapshotInput,
    patch: &PatchFacts,
    metric: &Metric,
) -> Result<BTreeMap<&'static str, u64>> {
    let mut counters = BTreeMap::new();
    let revision = &input.identity.source_revision;
    let domain = &input.identity.patch_domain_id;
    let projected = chart(patch, revision, metric, &mut counters)?;
    let plan = angular::evaluate_patch(&projected).map_err(failure)?;
    let loops: BTreeMap<_, _> = input
        .snapshot
        .loops
        .iter()
        .map(|l| (&l.loop_id, &l.uses))
        .collect();
    let use_of = |(_, l, c): angular::Ref| {
        let name = typed("boundary-loop", revision, &[N(patch.id), N(l)]);
        loops
            .get(&name)
            .and_then(|v| v.get(c as usize))
            .cloned()
            .ok_or_else(|| invalid("corner use not in loop"))
    };
    let graph = &mut input.topology;
    let sectors: BTreeMap<_, _> = graph.sectors.iter().map(|[u, s]| (u, s)).collect();
    let mut records = BTreeMap::new();
    let mut corners = Vec::new();
    for step in plan.sites {
        for name in step
            .stage_before
            .into_iter()
            .chain(step.stage_after_success)
        {
            *counters.entry(name).or_default() += 1;
        }
        let Decision::Reflex(r) = step.decision else {
            continue;
        };
        let angle = measure::certify(&r)?;
        let site = &projected.sites[step.ordinal];
        let (Some(a), Some(b)) = (site.incoming, site.outgoing) else {
            return Err(invalid("reflex turn without incident uses"));
        };
        let uses = [use_of(a)?, use_of(b)?];
        let sector = sectors
            .get(&uses[0])
            .ok_or_else(|| invalid("corner sector is absent"))?
            .to_string();
        let (p, l, c) = site.key;
        let cut = format!("cut:{c}");
        let key = if site.cut { Text(&cut) } else { N(c) };
        corners.push(Corner {
            id: typed("corner-relation", revision, &[N(p), N(l), key]),
            vertex: format!("host-vertex:{revision}:{}", site.anchor),
            sector: sector.clone(),
            angle: Some(angle),
        });
        if records.insert(sector, (uses, r)).is_some() {
            return Err(refused(
                "ENVELOPE_DEBUG_MULTIPLE_ANGULAR_RELATIONS_PER_CHAIN_UNSUPPORTED",
                "V0 cannot encode two Angular relations through one owner-sector record",
            ));
        }
    }
    corners.sort_unstable_by(|a, b| a.id.cmp(&b.id));
    input.station_law.corners = corners
        .iter()
        .map(|c| c.vertex.as_str().into())
        .collect::<BTreeSet<_>>()
        .into_iter()
        .collect();
    graph.corners = corners;
    graph.declarations.clear();
    graph.turns.clear();
    graph.angular_sectors.clear();
    // The declaration lists for incident uses are in owner-sector id order.
    for (sector, (uses, r)) in records {
        for (u, normal) in uses.iter().zip([r.incoming_normal, r.outgoing_normal]) {
            graph
                .declarations
                .entry(u.clone())
                .or_default()
                .push(Declaration {
                    metric: Some(metric.metric_id.clone()),
                    vector: normal.each_ref().map(measure::pair),
                });
        }
        graph.turns.insert(sector.clone(), r.turn_orientation);
        graph.angular_sectors.insert(
            sector,
            AngularSector {
                domain: domain.clone(),
                uses: Vec::from(uses),
            },
        );
    }
    Ok(counters)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::export::snapshot::{Chain, Loop};

    #[test]
    fn a_geometric_corner_and_the_closing_cut_share_one_site() {
        let mut patch = PatchFacts::default();
        let chains = (0..4)
            .map(|i| Chain {
                source: 0,
                source_closed: true,
                neighbour: "PATCH".into(),
                closed: false,
                vertices: vec![i, (i + 1) % 4],
                edges: vec![i],
            })
            .collect();
        patch.loops.push(Loop {
            kind: "HOLE".into(),
            chains,
            corners: vec![[0, 0, 0]],
        });
        let result = sites(&patch).unwrap();
        assert_eq!(result.len(), 4);
        assert!(!result[0].cut);
        assert_eq!(result[0].incoming, Some((0, 0, 3)));
        assert_eq!(result[0].outgoing, Some((0, 0, 0)));
        assert_eq!(
            result.iter().map(|s| s.anchor).collect::<Vec<_>>(),
            [0, 1, 2, 3]
        );
        patch.loops[0].corners.clear();
        let cuts = sites(&patch).unwrap();
        assert_eq!(cuts.len(), 4);
        assert!(cuts.iter().all(|s| s.cut));
    }
}
