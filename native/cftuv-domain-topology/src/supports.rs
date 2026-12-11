//! Source and evaluation support directions for the graph owned by a single domain.
mod arrival;
mod bindings;
mod density;
pub use density::DensityCorner;
mod fan;
mod reasons;
mod resident;
use crate::{
    binding::Binding,
    chart::{ratio, Chart},
    invalid,
    owned::BoundGeometry,
    stable_id, Chain, Failure, Ids, Index, Result,
};
use num_rational::BigRational as Rat;
use num_traits::{Signed, Zero};
pub use reasons::{pi_rational_ray, principal_subturn_feasible, principal_turn_over_pi, Ray};
pub use resident::{FanSupport, ResidentFan, SupportText};
use serde::{Deserialize, Serialize};
use serde_json::json;
use std::sync::{Arc, OnceLock};

const OWNER: &str = "PLANAR_OWNER_INTERIOR_DIRECTION_REQUIRED";
const LINEAR: &str = "PLANAR_CHAIN_SUPPORT_NOT_LINEAR";
type Vector = [Rat; 2];
type WireRatio = [String; 2];
#[derive(Clone)]
struct Unit {
    vector: Vector,
    squared: Rat,
}

impl Serialize for Unit {
    fn serialize<S: serde::Serializer>(
        &self,
        serializer: S,
    ) -> std::result::Result<S::Ok, S::Error> {
        [
            wire(&self.vector[0]),
            wire(&self.vector[1]),
            wire(&self.squared),
        ]
        .serialize(serializer)
    }
}

pub(super) struct PathUse {
    pub(super) chain: String,
    pub(super) orientation: String,
    pub(super) corners: Ids,
}

pub(super) struct Paths {
    pub(super) chains: Arc<Index<Chain>>,
    pub(super) uses: Index<PathUse>,
}

#[derive(Deserialize)]
pub struct Declaration {
    pub metric: Option<String>,
    pub vector: [WireRatio; 2],
}
#[derive(Deserialize)]
pub struct Face {
    pub id: String,
    pub patch: String,
    pub edges: Vec<String>,
    pub vertices: Vec<String>,
}
#[derive(Deserialize)]
pub struct Facts {
    pub domain: String,
    pub owner_patch: String,
    pub metric_id: String,
    pub orientation_sign: i8,
    pub density: bool,
    pub edges: Arc<Index<[String; 2]>>,
    pub faces: Vec<Face>,
    pub chart_ends: Vec<[String; 4]>,
    pub declarations: Index<Vec<Declaration>>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub struct TopologyRemainder {
    pub domain: String,
    pub owner_patch: String,
    pub uses: Index<crate::ChainUse>,
    pub loops: Index<crate::BoundaryLoop>,
    pub constraints: Vec<crate::Constraint>,
    pub triangles: Vec<[String; 2]>,
    pub band: Option<crate::Band>,
}

/// One support row as the effective-alpha resolver reads it (RESOLVE_ALPHAS_NATIVE_V1): the chart ends, the edge, and the unit vectors as `(vector, squared)`.
pub(crate) struct UnitRow<'a> {
    pub(crate) chart_start: &'a str,
    pub(crate) chart_end: &'a str,
    pub(crate) edge: &'a str,
    pub(crate) tangent: (&'a Vector, &'a Rat),
    pub(crate) normal: (&'a Vector, &'a Rat),
    pub(crate) face_normal: bool,
}

static NEXT_SUPPORTS: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(1);

pub struct PreparedSupports {
    /// process-unique identity (the resolver's memo key)
    id: u64,
    geometry: Arc<BoundGeometry>,
    facts: Facts,
    segments_by_use: Index<[OnceLock<Result<Vec<Support>>>; 2]>,
    faces_by_edge: Index<Vec<(usize, usize)>>,
    topology_faces: Arc<Vec<[String; 2]>>,
    face_winding: Vec<[OnceLock<bool>; 2]>,
    chart_ends: std::collections::BTreeMap<(String, String), [String; 2]>,
}

#[derive(Serialize)]
struct Support {
    start: String,
    end: String,
    chart_start: String,
    chart_end: String,
    edge: String,
    faces: Vec<String>,
    support: String,
    tangent: Unit,
    face_normal: bool,
    normal: Unit,
}

fn failure(code: &'static str, detail: impl Into<String>) -> Failure {
    Failure {
        outcome: code,
        detail: detail.into(),
    }
}

fn delta(a: &Vector, b: &Vector) -> Vector {
    [&a[0] - &b[0], &a[1] - &b[1]]
}
fn cross(a: &Vector, b: &Vector) -> Rat {
    &a[0] * &b[1] - &a[1] * &b[0]
}
fn covector(g: &[Rat; 4], a: &Vector) -> Vector {
    [&g[0] * &a[0] + &g[1] * &a[1], &g[2] * &a[0] + &g[3] * &a[1]]
}
fn dot(g: &[Rat; 4], a: &Vector, b: &Vector) -> Rat {
    let c = covector(g, b);
    &a[0] * &c[0] + &a[1] * &c[1]
}
fn wire(v: &Rat) -> WireRatio {
    [v.numer().to_string(), v.denom().to_string()]
}
/// The Gram square of a support direction, or the refusal of a direction without a length (a Density chart's names it).
fn norm_of(g: &[Rat; 4], v: &Vector, density: bool) -> Result<Rat> {
    let q = dot(g, v, v);
    if q.is_positive() {
        Ok(q)
    } else if density {
        Err(failure(
            OWNER,
            "Density A support direction has non-positive Gram norm",
        ))
    } else {
        Err(failure("ValueError", "zero vector has no metric length"))
    }
}

impl PreparedSupports {
    pub(super) fn new(
        geometry: Arc<BoundGeometry>,
        packet: &[u8],
    ) -> std::result::Result<Self, String> {
        geometry.support_inputs()?;
        let facts: Facts = serde_json::from_slice(packet)
            .map_err(|e| format!("invalid support direction facts: {e}"))?;
        Self::from_facts(geometry, facts)
    }

    pub fn from_facts(
        geometry: Arc<BoundGeometry>,
        facts: Facts,
    ) -> std::result::Result<Self, String> {
        let (plan, _) = geometry.support_inputs()?;
        let (_, domain, patch) = plan.owner();
        if facts.domain != domain
            || facts.owner_patch != patch
            || !matches!(facts.orientation_sign, -1 | 1)
        {
            return Err("SUPPORT_DIRECTIONS_DOMAIN_MISMATCH".to_owned());
        }
        let segments_by_use = plan
            .support_paths
            .uses
            .keys()
            .map(|id| (id.clone(), Default::default()))
            .collect();
        let mut faces_by_edge = Index::<Vec<(usize, usize)>>::new();
        for (face_id, face) in facts.faces.iter().enumerate() {
            for (ordinal, edge) in face.edges.iter().enumerate() {
                let faces = faces_by_edge.entry(edge.clone()).or_default();
                if faces.last().is_none_or(|(id, _)| *id != face_id) {
                    faces.push((face_id, ordinal));
                }
            }
        }
        let mut facts = facts;
        let chart_ends = std::mem::take(&mut facts.chart_ends)
            .into_iter()
            .map(|[s, e, cs, ce]| ((s, e), [cs, ce]))
            .collect();
        let topology_faces = Arc::new(
            facts
                .faces
                .iter()
                .map(|f| [f.id.clone(), f.patch.clone()])
                .collect(),
        );
        let face_winding = (0..facts.faces.len()).map(|_| Default::default()).collect();
        Ok(Self {
            id: NEXT_SUPPORTS.fetch_add(1, std::sync::atomic::Ordering::Relaxed),
            geometry,
            facts,
            segments_by_use,
            faces_by_edge,
            topology_faces,
            face_winding,
            chart_ends,
        })
    }
    fn norm(&self, g: &[Rat; 4], v: &Vector) -> Result<Rat> {
        norm_of(g, v, self.facts.density)
    }
    fn unit(&self, g: &[Rat; 4], v: &Vector) -> Result<Unit> {
        let q = self.norm(g, v)?;
        Ok(Unit {
            vector: v.clone(),
            squared: q,
        })
    }
    fn declaration(&self, g: &[Rat; 4], use_id: &str) -> Result<Option<Vector>> {
        let Some(items) = self.facts.declarations.get(use_id) else {
            return Ok(None);
        };
        let mut vectors = Vec::new();
        for d in items {
            if d.metric
                .as_ref()
                .is_some_and(|m| m != &self.facts.metric_id)
            {
                return Err(failure(
                    OWNER,
                    "affine support direction references another metric",
                ));
            }
            let read = |v: &WireRatio| {
                ratio(&v[0], &v[1]).ok_or_else(|| invalid("invalid rational support declaration"))
            };
            vectors.push([read(&d.vector[0])?, read(&d.vector[1])?]);
        }
        let Some(first) = vectors.first() else {
            return Ok(None);
        };
        self.norm(g, first)?;
        for v in &vectors[1..] {
            self.norm(g, v)?;
            if !cross(first, v).is_zero() || !dot(g, first, v).is_positive() {
                return Err(failure(
                    OWNER,
                    format!("conflicting certified support directions for {use_id}"),
                ));
            }
        }
        Ok(vectors.into_iter().next())
    }
    fn face_side(
        &self,
        chart: &Chart,
        source: bool,
        g: &[Rat; 4],
        direction: &Vector,
        edge: &str,
        orientation: &str,
    ) -> Result<Option<bool>> {
        let mut first = None;
        let mut conflict = false;
        let chart_index = usize::from(source);
        let point = |id: &str| chart.0.get(id).ok_or_else(|| failure("KeyError", id));
        for &(face_index, ordinal) in self.faces_by_edge.get(edge).into_iter().flatten() {
            let face = &self.facts.faces[face_index];
            if face.patch != self.facts.owner_patch {
                continue;
            }
            let cycle = &face.vertices;
            let Some(id) = cycle.get(ordinal) else {
                return Err(failure("IndexError", "tuple index out of range"));
            };
            let a = point(id)?;
            let b = point(&cycle[(ordinal + 1) % cycle.len()])?;
            let cache = &self.face_winding[face_index][chart_index];
            let positive_area = if let Some(&value) = cache.get() {
                value
            } else {
                let mut area = Rat::zero();
                for (id, next) in cycle.iter().zip(cycle.iter().cycle().skip(1)) {
                    area += cross(point(id)?, point(next)?);
                }
                *cache.get_or_init(|| area.is_positive())
            };
            let positive = positive_area == dot(g, direction, &delta(b, a)).is_positive();
            if let Some(previous) = first {
                conflict |= previous != positive;
            } else {
                first = Some(positive);
            }
        }
        if first.is_some() && !conflict {
            return Ok(first);
        }
        // Both A and B paths are oriented in traversal order. Without a unique face-side
        // their semantic left is converted into chart coordinates by the metric sign.
        Ok(matches!(orientation, "A_START_TO_END" | "B_START_TO_END")
            .then_some(self.facts.orientation_sign > 0))
    }
    fn segment(
        &self,
        binding: &Binding,
        source: bool,
        use_id: &str,
        path: &PathUse,
        chain: &Chain,
        start: &str,
        end: &str,
        analysis: Option<&Vector>,
    ) -> Result<(Support, Vector)> {
        let g = &binding.gram;
        let chart = if source {
            &binding.source
        } else {
            &binding.chart
        };
        let chart_ids = self.chart_ends.get(&(start.to_owned(), end.to_owned()));
        let (chart_start, chart_end) =
            chart_ids.map_or((start, end), |[s, e]| (s.as_str(), e.as_str()));
        let coords = chart.0.get(chart_start).zip(chart.0.get(chart_end));
        let (first, last) = coords.ok_or_else(|| {
            failure(
                "REFERENCE_PLANAR_FRAME_REQUIRED",
                format!("planar metric lacks chain coordinate {start}->{end}"),
            )
        })?;
        let mut matches = chain.edges.iter().filter(|edge| {
            self.facts
                .edges
                .get(*edge)
                .is_some_and(|[s, e]| (s == start && e == end) || (s == end && e == start))
        });
        let edge = matches
            .next()
            .filter(|candidate| matches.all(|other| other == *candidate))
            .ok_or_else(|| {
                failure(
                    "PHYSICAL_EDGE_PROVENANCE_INCOMPLETE",
                    format!("physical chain edge provenance is not total for {start}->{end}"),
                )
            })?;
        let direction = delta(last, first);
        let tangent = self.unit(g, &direction)?;
        let side = self.face_side(chart, source, g, &direction, edge, &path.orientation)?;
        let declared_normal = if let Some(v) = analysis {
            if dot(g, v, &direction).is_zero() {
                Some(v)
            } else if cross(v, &direction).is_zero() {
                None
            } else {
                return Err(failure(
                    OWNER,
                    format!("certified support direction is neither tangent nor normal for {edge}"),
                ));
            }
        } else {
            None
        };
        let normal = if let Some(v) = declared_normal {
            self.unit(g, v)?
        } else {
            let positive = side.ok_or_else(|| {
                failure(
                    OWNER,
                    format!("owner-interior normal is ambiguous for {edge}"),
                )
            })?;
            let [x, y] = covector(g, &direction);
            self.unit(g, &if positive { [-y, x] } else { [y, -x] })?
        };
        let faces = self
            .faces_by_edge
            .get(edge)
            .into_iter()
            .flatten()
            .map(|(f, _)| self.facts.faces[*f].id.clone())
            .collect();
        Ok((
            Support {
                start: start.to_owned(),
                end: end.to_owned(),
                chart_start: chart_start.to_owned(),
                chart_end: chart_end.to_owned(),
                edge: edge.to_owned(),
                faces,
                support: stable_id("source-support", &[use_id, edge]),
                tangent,
                face_normal: declared_normal.is_none(),
                normal,
            },
            direction,
        ))
    }
    fn build_rows(&self, use_id: &str, source: bool) -> Result<Vec<Support>> {
        let (plan, binding) = self.geometry.support_inputs().map_err(invalid)?;
        let paths = &plan.support_paths;
        let path = paths
            .uses
            .get(use_id)
            .ok_or_else(|| invalid(format!("unknown support ChainUse {use_id}")))?;
        let chain = &paths.chains[&path.chain];
        let mut vertices: Vec<_> = chain.vertices.iter().map(String::as_str).collect();
        if path.orientation == "B_START_TO_END" {
            vertices.reverse();
        }
        if chain.closed && !vertices.is_empty() {
            vertices.push(vertices[0]);
        }
        if vertices.len() < 2 {
            return Err(failure(
                LINEAR,
                format!("ChainUse {use_id} has no bounded support segments"),
            ));
        }
        let declared = if source {
            self.declaration(&binding.gram, use_id)?
        } else {
            None
        };
        let mut rows = Vec::new();
        let mut directions = Vec::new();
        for pair in vertices.windows(2) {
            let (row, v) = self.segment(
                binding,
                source,
                use_id,
                path,
                chain,
                pair[0],
                pair[1],
                declared.as_ref(),
            )?;
            rows.push(row);
            directions.push(v);
        }
        let n = directions.len();
        for i in 0..if chain.closed && n > 1 { n } else { n - 1 } {
            if !cross(&directions[i], &directions[(i + 1) % n]).is_zero()
                && !path.corners.contains(&rows[i].end)
            {
                return Err(failure(LINEAR,format!("non-linear ChainUse requires an explicit segment-corner support relation at {}",rows[i].end)));
            }
        }
        Ok(rows)
    }
    fn rows(&self, use_id: &str, source: bool) -> Result<&[Support]> {
        let charts = self
            .segments_by_use
            .get(use_id)
            .ok_or_else(|| invalid(format!("unknown support ChainUse {use_id}")))?;
        charts[usize::from(source)]
            .get_or_init(|| self.build_rows(use_id, source))
            .as_deref()
            .map_err(Clone::clone)
    }
    pub(crate) fn id(&self) -> u64 {
        self.id
    }

    pub(crate) fn geometry(&self) -> &Arc<BoundGeometry> {
        &self.geometry
    }

    /// The evaluation-chart rows of a ChainUse, or the refusal `(code, detail)` the JSON `segments` reply would carry.
    pub(crate) fn unit_rows(
        &self,
        use_id: &str,
    ) -> std::result::Result<Vec<UnitRow<'_>>, (&'static str, String)> {
        let rows = self
            .rows(use_id, false)
            .map_err(|failure| (failure.outcome, failure.detail))?;
        Ok(rows
            .iter()
            .map(|row| UnitRow {
                chart_start: &row.chart_start,
                chart_end: &row.chart_end,
                edge: &row.edge,
                tangent: (&row.tangent.vector, &row.tangent.squared),
                normal: (&row.normal.vector, &row.normal.squared),
                face_normal: row.face_normal,
            })
            .collect())
    }

    pub fn segments(&self, use_id: &str, source: bool) -> std::result::Result<Vec<u8>, String> {
        let value = match self.rows(use_id, source) {
            Ok(segments) => json!({"outcome":"EXACT","segments":segments}),
            Err(f) => json!({"outcome":"REFUSED","code":f.outcome,"detail":f.detail}),
        };
        serde_json::to_vec(&value).map_err(|e| e.to_string())
    }

    pub fn bind_topology(
        &self,
        facts: &[u8],
    ) -> std::result::Result<crate::DomainPreparation, &'static str> {
        self.bind_remainder(
            serde_json::from_slice::<TopologyRemainder>(facts).map_err(|e| {
                invalid(format!(
                    "invalid sparse topology remainder or resident facts overlap: {e}"
                ))
            }),
        )
    }

    pub fn topology(&self, facts: TopologyRemainder) -> Result<crate::DomainPreparation> {
        let domain = self.bind_remainder(Ok(facts)).map_err(invalid)?;
        let _ = domain.boundaries()?;
        Ok(domain)
    }

    fn bind_remainder(
        &self,
        facts: Result<TopologyRemainder>,
    ) -> std::result::Result<crate::DomainPreparation, &'static str> {
        let (plan, _) = self.geometry.support_inputs()?;
        let input = facts.map(|row| crate::Input {
            points: None,
            edges: self.facts.edges.clone(),
            chains: plan.support_paths.chains.clone(),
            faces: self.topology_faces.clone(),
            domain: row.domain,
            owner_patch: row.owner_patch,
            uses: row.uses,
            loops: row.loops,
            constraints: row.constraints,
            triangles: row.triangles,
            band: row.band,
        });
        self.geometry.topology_with_chart(input)
    }
}
