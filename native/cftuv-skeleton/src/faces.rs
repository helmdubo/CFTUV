//! Assemble the owner faces directly on the exact nodes of the completed wavefront.
mod crowded;
mod refusal;
pub use refusal::FaceError;
use refusal::{FaceResult, Report};

use std::collections::{BTreeSet, HashMap};

use cftuv_core::{
    coverage::{doubled_shoelace, Point},
    exact::{self, ExactCtx},
    num::IBig,
    rat::Rat,
    sqrt_sum::{SqrtSum, SIGN_FILTER_BITS},
};

use crate::{
    error::{SkelError, SkelResult},
    line::SupportLine,
    polygon::{Point as LatticePoint, Polygon},
    proof::EdgeKey,
    pyval::Val,
    queue::EventKind,
    skeleton::{validate_multiway_node, Skeleton, SkeletonNode, SkeletonOutcome},
};

#[derive(Debug, Clone)]
pub struct Face {
    pub owner: EdgeKey,
    pub start: LatticePoint,
    pub end: LatticePoint,
    pub line: SupportLine,
    pub points: Vec<Point>,
    pub doubled_area: SqrtSum,
}

#[derive(Debug)]
pub struct Faces {
    pub faces: Vec<Face>,
    pub doubled_area: SqrtSum,
    pub polygon_doubled_area: IBig,
    pub crowded: [usize; 4],
}

fn decline(reason: &str) -> SkelError {
    SkelError::Unsupported(format!("FACE_PARTITION_REFERENCE_REQUIRED: {reason}"))
}
fn edge(a: LatticePoint, b: LatticePoint) -> EdgeKey {
    vec![a.0, a.1, b.0, b.1]
}
fn fan_edge(a: LatticePoint, n: usize) -> EdgeKey {
    vec![a.0, a.1, a.0, a.1, n as i64]
}
fn lattice_point(p: LatticePoint) -> Point {
    (
        SqrtSum::rational(&Rat::from_i64(p.0)),
        SqrtSum::rational(&Rat::from_i64(p.1)),
    )
}

struct Front {
    key: EdgeKey,
    start: LatticePoint,
    end: LatticePoint,
    line: SupportLine,
}

fn fronts(polygon: &Polygon) -> SkelResult<Vec<Front>> {
    let mut result = Vec::with_capacity(polygon.vertex_count());
    for (start, end, speed) in polygon.edges() {
        result.push(Front {
            key: edge(start, end),
            start,
            end,
            line: SupportLine::with_speed(start, end, speed.clone(), 0)?,
        });
    }
    for (point, ordinal, line) in polygon.fan_edges()? {
        result.push(Front {
            key: fan_edge(point, ordinal as usize),
            start: point,
            end: point,
            line,
        });
    }
    Ok(result)
}

fn neighbours(
    polygon: &Polygon,
    report: Report,
) -> FaceResult<HashMap<EdgeKey, (EdgeKey, EdgeKey)>> {
    let mut neighbours = HashMap::new();
    let mut repeated = BTreeSet::new();
    for lp in &polygon.loops {
        let mut ring = vec![];
        for (i, &p) in lp.points.iter().enumerate() {
            if let Some(fan) = polygon.fan_at(p) {
                ring.extend((1..=fan.supports.len()).map(|n| fan_edge(p, n)));
            }
            ring.push(edge(p, lp.points[(i + 1) % lp.points.len()]));
        }
        for (i, key) in ring.iter().enumerate() {
            let pair = (
                ring[(i + ring.len() - 1) % ring.len()].clone(),
                ring[(i + 1) % ring.len()].clone(),
            );
            if neighbours.insert(key.clone(), pair).is_some() {
                repeated.insert(key.clone());
            }
        }
    }
    if !repeated.is_empty() {
        return Err(report.named("TWO_EDGES_SHARE_ONE_SPAN", || {
            refusal::duplicate_keys(&repeated)
        }));
    }
    Ok(neighbours)
}

struct Place<'a> {
    nodes: Vec<&'a SkeletonNode>,
    partners: BTreeSet<&'a EdgeKey>,
}

struct ChainGraph<'a> {
    places: Vec<Place<'a>>,
    links: Vec<BTreeSet<usize>>,
    heads: Vec<usize>,
    tails: BTreeSet<usize>,
    crowded: bool,
}

impl<'a> ChainGraph<'a> {
    fn new(
        owner: &EdgeKey,
        nodes: &[&'a SkeletonNode],
        previous: &EdgeKey,
        following: &EdgeKey,
    ) -> Self {
        let mut indices: HashMap<&Val, usize> = HashMap::new();
        let mut places: Vec<Place> = Vec::new();
        for &node in nodes {
            let i = *indices.entry(node.point.key()).or_insert_with(|| {
                places.push(Place {
                    nodes: vec![],
                    partners: BTreeSet::new(),
                });
                places.len() - 1
            });
            places[i].nodes.push(node);
            places[i]
                .partners
                .extend(node.participants.iter().filter(|p| *p != owner));
        }
        let mut seats: HashMap<&EdgeKey, Vec<usize>> = HashMap::new();
        let mut heads = vec![];
        let mut tails = BTreeSet::new();
        for (i, p) in places.iter().enumerate() {
            for &k in &p.partners {
                seats.entry(k).or_default().push(i);
            }
            if p.partners.contains(following) {
                heads.push(i);
            }
            if p.partners.contains(previous) {
                tails.insert(i);
            }
        }
        let mut links = vec![BTreeSet::new(); places.len()];
        let mut crowded = false;
        for group in seats.values() {
            crowded |= group.len() > 2;
            for i in group {
                links[*i].extend(group.iter().filter(|k| *k != i));
            }
        }
        Self {
            places,
            links,
            heads,
            tails,
            crowded,
        }
    }

    fn simple_path(&self, front: &Front, report: Report) -> FaceResult<Vec<usize>> {
        let (a, b) = (front.start, front.end);
        if self.places.is_empty() {
            return Err(report.named("FACE_HAS_NO_SKELETON_NODE", || {
                format!("ребро {a:?} -> {b:?} без узлов")
            }));
        }
        let outcome = "FACE_CHAIN_DOES_NOT_CLOSE";
        if self.heads.len() != 1 || self.tails.len() != 1 {
            return Err(report.refuse("FACE_CHAIN_ENDPOINTS", outcome, || {
                format!(
                    "ребро {a:?} -> {b:?}: концов цепочки {} и {}, нужно по 1",
                    self.heads.len(),
                    self.tails.len()
                )
            }));
        }
        let head = self.heads[0];
        let mut path = vec![head];
        let mut visited = vec![false; self.places.len()];
        visited[head] = true;
        let mut at = head;
        loop {
            let mut choices = self.links[at].iter().copied().filter(|&i| !visited[i]);
            let Some(next) = choices.next() else { break };
            if choices.next().is_some() {
                return Err(report.refuse("FACE_CHAIN_BRANCH", outcome, || {
                    format!(
                        "ребро {a:?} -> {b:?}: развилка после {} точек из {}",
                        path.len(),
                        self.places.len()
                    )
                }));
            }
            visited[next] = true;
            path.push(next);
            at = next;
        }
        if path.len() != self.places.len() {
            return Err(report.named(outcome, || {
                format!(
                    "ребро {a:?} -> {b:?}: цепочка {} точек из {}",
                    path.len(),
                    self.places.len()
                )
            }));
        }
        if !self.tails.contains(&at) {
            return Err(report.named(outcome, || {
                format!(
                    "ребро {a:?} -> {b:?}: цепочка из {} точек кончилась не у предшествующего ребра",
                    path.len()
                )
            }));
        }
        Ok(path)
    }

    fn face(&self, path: &[usize], front: &Front, ctx: &mut ExactCtx<'_>) -> Face {
        let mut points = vec![lattice_point(front.start), lattice_point(front.end)];
        for &place in path {
            for n in &self.places[place].nodes {
                points.push((n.point.x.clone(), n.point.y.clone()));
            }
        }
        let area = doubled_shoelace(&points.iter().collect::<Vec<_>>(), ctx.products);
        Face {
            owner: front.key.clone(),
            start: front.start,
            end: front.end,
            line: front.line.clone(),
            points,
            doubled_area: area,
        }
    }
}

fn orientation(ctx: &mut ExactCtx<'_>, a: &Point, b: &Point, c: &Point) -> SkelResult<i8> {
    cftuv_clip::faces::orientation(ctx, (&a.0, &a.1), (&b.0, &b.1), (&c.0, &c.1)).map_err(|e| {
        match e {
            cftuv_clip::error::ClipError::Exact(e) => SkelError::Exact(e),
            e => SkelError::Unsupported(format!("FACE_ORIENTATION: {e:?}")),
        }
    })
}

fn contour_crossings(ctx: &mut ExactCtx<'_>, p: &[Point]) -> SkelResult<Vec<(usize, usize)>> {
    let n = p.len();
    let mut crossing = vec![];
    for i in 0..n {
        let a = &p[i];
        let b = &p[(i + 1) % n];
        for j in i + 2..n {
            if i == 0 && j + 1 == n {
                continue;
            }
            let c = &p[j];
            let d = &p[(j + 1) % n];
            if orientation(ctx, c, d, a)? * orientation(ctx, c, d, b)? < 0
                && orientation(ctx, a, b, c)? * orientation(ctx, a, b, d)? < 0
            {
                crossing.push((i, j));
            }
        }
    }
    Ok(crossing)
}

pub fn build_faces(
    ctx: &mut ExactCtx<'_>,
    polygon: &Polygon,
    skeleton: &Skeleton,
) -> SkelResult<Faces> {
    assemble(ctx, polygon, skeleton, Report::Decline).map_err(|error| match error {
        FaceError::Stage(why) => why,
        FaceError::Refused { outcome, .. } => decline(outcome),
    })
}

/// Domain preparation retains the witnesses of an unsuccessful proof for the final refusal.
pub fn partition_faces(
    ctx: &mut ExactCtx<'_>,
    polygon: &Polygon,
    skeleton: &Skeleton,
) -> Result<Faces, FaceError> {
    assemble(ctx, polygon, skeleton, Report::Detail)
}

fn assemble(
    ctx: &mut ExactCtx<'_>,
    polygon: &Polygon,
    skeleton: &Skeleton,
    report: Report,
) -> FaceResult<Faces> {
    if skeleton.outcome != SkeletonOutcome::Exact {
        return Err(report.named("SKELETON_IS_NOT_EXACT", || {
            skeleton.outcome.value().to_string()
        }));
    }
    let neighbours = neighbours(polygon, report)?;
    let mut nodes: HashMap<&EdgeKey, Vec<&SkeletonNode>> = HashMap::new();
    for n in &skeleton.nodes {
        if n.kind == EventKind::Multiway {
            validate_multiway_node(n).map_err(|e| match e {
                SkelError::Value(detail) if report == Report::Detail => FaceError::Refused {
                    outcome: "MULTIWAY_NODE_INCIDENCE_UNAVAILABLE",
                    detail,
                },
                other => other.into(),
            })?;
            for incidence in &n.incidences {
                for k in incidence {
                    nodes.entry(k).or_default().push(n);
                }
            }
        } else {
            for k in &n.participants {
                nodes.entry(k).or_default().push(n);
            }
        }
    }
    let polygon_doubled_area: IBig = polygon
        .edges()
        .into_iter()
        .map(|(a, b, _)| {
            IBig::from(i128::from(a.0) * i128::from(b.1) - i128::from(a.1) * i128::from(b.0))
        })
        .sum();
    let moving_fronts: Vec<_> = fronts(polygon)?
        .into_iter()
        .filter(|f| !f.line.is_stationary())
        .collect();
    let mut graphs = Vec::with_capacity(moving_fronts.len());
    for front in &moving_fronts {
        let owned = nodes.get(&front.key).map_or(&[][..], Vec::as_slice);
        if owned.is_empty() && report == Report::Decline {
            return Err(decline("FACE_HAS_NO_SKELETON_NODE").into());
        }
        let (previous, following) = &neighbours[&front.key];
        graphs.push(ChainGraph::new(&front.key, owned, previous, following));
    }
    let (faces, crowded) = if graphs.iter().any(|g| g.crowded) {
        crowded::resolve(
            ctx,
            polygon,
            &polygon_doubled_area,
            &moving_fronts,
            &graphs,
            &neighbours,
            report,
        )?
    } else {
        let mut faces = Vec::with_capacity(graphs.len());
        for (front, graph) in moving_fronts.iter().zip(&graphs) {
            faces.push(graph.face(&graph.simple_path(front, report)?, front, ctx));
        }
        (faces, [0; 4])
    };
    let mut doubled_area = SqrtSum::zero();
    for face in &faces {
        doubled_area = doubled_area.add(&face.doubled_area);
    }
    refusal::check_boundaries(ctx, &faces, &doubled_area, &polygon_doubled_area, report)?;
    Ok(Faces {
        faces,
        doubled_area,
        polygon_doubled_area,
        crowded,
    })
}
