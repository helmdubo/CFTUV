//! Compile Density using the exact same raw laws and memo evaluator as the
//! explicit DTO path. Both charts, incident face cycles and metric facts stay
//! on the native side. This extraction deliberately precedes (and does not
//! anticipate) any numerical, support-direction or angle refusal.
use super::{Chart, PathUse, PreparedSupports, Rat, Vector};
use crate::{binding::Binding, chart::ratio, Chain};
use cftuv_density::density_raw_types_v1::{
    declaration_value, ChainUseOrientationV1, DeclarationRowsV1, PrimitiveFactV1 as Fact,
    RawDensityGeometryV1 as Geometry, RawDensityIncidentV1 as Incident,
    RawDensityMetricV1 as Metric, RawDensityPointV1 as Point,
    RawDirectionDeclarationV1 as Declaration,
};
use cftuv_density::{IBig, Rational, UBig};
use num_traits::Zero;
use std::collections::BTreeSet;

fn rational(r: &Rat) -> Rational {
    let n = IBig::from_le_bytes(&r.numer().to_signed_bytes_le());
    let d = UBig::from_le_bytes(&r.denom().magnitude().to_bytes_le());
    Rational::new(n, d).expect("reduced BigRational has a positive denominator")
}
fn point(v: &Vector) -> Point {
    Point {
        x: rational(&v[0]),
        y: rational(&v[1]),
    }
}
fn ratio_fact(v: &Rat) -> Fact {
    let r = rational(v);
    let (n, d) = r.parts();
    Fact::Tuple(vec![Fact::Int(n.clone()), Fact::Int(d.clone().into())])
}

pub struct DensityCorner {
    source: Geometry,
    evaluation: Geometry,
    noise: DeclarationRowsV1,
}

impl DensityCorner {
    pub fn geometries(
        &self,
        noise: &mut DeclarationRowsV1,
    ) -> Result<(Geometry, Geometry), &'static str> {
        for (name, value) in &self.noise {
            if declaration_value(noise, name).is_some() {
                return Err("resident Density coordinates overlap raw declarations");
            }
            let gate = match name.as_str() {
                "source_coordinates" => Some("source_coordinates_available"),
                "evaluation_coordinates" => Some("binding_present"),
                _ => None,
            };
            let value = match gate.map(|k| declaration_value(noise, k)) {
                Some(Some(Fact::Bool(false))) => Fact::Tuple(Vec::new()),
                Some(Some(Fact::Bool(true))) | None => value.clone(),
                _ => return Err("resident Density coordinate availability must be declared"),
            };
            noise.push((name.clone(), value));
        }
        Ok((self.source.clone(), self.evaluation.clone()))
    }
}

struct CornerSide<'a> {
    use_id: &'a str,
    path: &'a PathUse,
    vertices: Vec<&'a str>,
    start: &'a str,
    end: &'a str,
    edge: &'a str,
}

impl<'a> CornerSide<'a> {
    fn locate(
        use_id: &'a str,
        path: &'a PathUse,
        chain: &'a Chain,
        anchor: &str,
        owner: &PreparedSupports,
    ) -> Result<Self, &'static str> {
        let mut vertices: Vec<_> = chain.vertices.iter().map(String::as_str).collect();
        if path.orientation == "B_START_TO_END" {
            vertices.reverse();
        }
        let n = vertices.len();
        let count = if chain.closed && n > 1 {
            n
        } else {
            n.saturating_sub(1)
        };
        let mut pairs = (0..count)
            .map(|i| (vertices[i], vertices[(i + 1) % n]))
            .filter(|&(a, b)| a == anchor || b == anchor);
        let (start, end) = pairs
            .next()
            .filter(|_| pairs.next().is_none())
            .ok_or("angular anchor is not a unique raw chain endpoint")?;
        let mut edges = chain.edges.iter().filter(|id| {
            owner
                .facts
                .edges
                .get(*id)
                .is_some_and(|[a, b]| (a == start && b == end) || (a == end && b == start))
        });
        let edge = edges
            .next()
            .filter(|first| edges.all(|other| other == *first))
            .ok_or("raw incident physical edge provenance is not total")?;
        Ok(Self {
            use_id,
            path,
            vertices,
            start,
            end,
            edge,
        })
    }
}

impl PreparedSupports {
    fn density_metric(&self, binding: &Binding) -> Result<Metric, &'static str> {
        let [a, b, _, d] = &binding.gram;
        let det = a * d - b * b;
        if det.is_zero() {
            return Err("raw density metric has no inverse");
        }
        Ok(Metric {
            gram: [rational(a), rational(b), rational(d)],
            inverse_gram: [
                rational(&(d / &det)),
                rational(&(-b / &det)),
                rational(&(a / &det)),
            ],
            owner_orientation_sign: self.facts.orientation_sign,
            metric_id: Some(self.facts.metric_id.clone()),
        })
    }
    fn density_incident(
        &self,
        chart: &Chart,
        side: &CornerSide<'_>,
        anchor: &str,
    ) -> Result<Incident, &'static str> {
        let coords = |id: &str| {
            chart
                .0
                .get(id)
                .map(point)
                .ok_or("raw coordinate carrier lacks an incident/owner-face chart vertex")
        };
        let ends = self
            .chart_ends
            .get(&(side.start.to_owned(), side.end.to_owned()));
        let (start, end) = ends.map_or((side.start, side.end), |[a, b]| (a.as_str(), b.as_str()));
        let mut cycles = Vec::new();
        let mut cycle_ids = Vec::new();
        let mut face_ids = Vec::new();
        let mut ordinals = Vec::new();
        for (id, ord) in self.faces_by_edge.get(side.edge).into_iter().flatten() {
            let f = &self.facts.faces[*id];
            if f.patch != self.facts.owner_patch {
                continue;
            }
            cycles.push(
                f.vertices
                    .iter()
                    .map(|id| coords(id))
                    .collect::<Result<Vec<_>, _>>()?,
            );
            cycle_ids.push(f.vertices.clone());
            face_ids.push(f.id.clone());
            ordinals.push(*ord);
        }
        let mut declarations = Vec::new();
        for declaration in self
            .facts
            .declarations
            .get(side.use_id)
            .into_iter()
            .flatten()
        {
            let mut vector = declaration.vector.iter().map(|[n, d]| {
                ratio(n, d)
                    .map(|r| rational(&r))
                    .ok_or("invalid rational support declaration")
            });
            let x = vector.next().unwrap()?;
            let y = vector.next().unwrap()?;
            declarations.push(match &declaration.metric {
                Some(id) => Declaration::CertifiedAffine {
                    x,
                    y,
                    reference_metric_id: Some(id.clone()),
                },
                None => Declaration::CertifiedPlanar { x, y },
            });
        }
        Ok(Incident {
            start: coords(start)?,
            end: coords(end)?,
            owner_left: None,
            anchor_vertex_id: Some(anchor.to_owned()),
            source_vertex_start_id: Some(side.start.to_owned()),
            source_vertex_end_id: Some(side.end.to_owned()),
            support_id: Some(crate::stable_id(
                "source-support",
                &[side.use_id, side.edge],
            )),
            chain_use_orientation: Some(match side.path.orientation.as_str() {
                "A_START_TO_END" => ChainUseOrientationV1::AStartToEnd,
                "B_START_TO_END" => ChainUseOrientationV1::BStartToEnd,
                other => ChainUseOrientationV1::Other(other.to_owned()),
            }),
            source_direction_declarations: declarations,
            owner_face_cycles: cycles,
            owner_face_vertex_id_cycles: cycle_ids,
            owner_face_ids: face_ids,
            owner_face_edge_ordinals: ordinals,
            physical_edge_id: Some(side.edge.to_owned()),
            chain_use_id: Some(side.use_id.to_owned()),
        })
    }

    pub fn density_corner(
        &self,
        first: &str,
        last: &str,
        anchor: &str,
    ) -> Result<DensityCorner, &'static str> {
        let (plan, binding) = self.geometry.support_inputs()?;
        let metric = self.density_metric(binding)?;
        let paths = &plan.support_paths;
        let path = |id: &str| paths.uses.get(id).ok_or("unknown raw Density ChainUse");
        let a = path(first)?;
        let a = CornerSide::locate(first, a, &paths.chains[&a.chain], anchor, self)?;
        // The explicit reader extracts first source incident before looking up the second.
        let first_source = self.density_incident(&binding.source, &a, anchor)?;
        let b = path(last)?;
        let b = CornerSide::locate(last, b, &paths.chains[&b.chain], anchor, self)?;
        let source = Geometry {
            metric: metric.clone(),
            incoming: first_source,
            outgoing: self.density_incident(&binding.source, &b, anchor)?,
        };
        let evaluation = Geometry {
            metric,
            incoming: self.density_incident(&binding.chart, &a, anchor)?,
            outgoing: self.density_incident(&binding.chart, &b, anchor)?,
        };
        let mut ids = BTreeSet::from([anchor]);
        ids.extend(a.vertices.iter().rev().take(2).copied());
        ids.extend(b.vertices.iter().take(2).copied());
        let coordinates = |chart: &Chart| {
            Fact::Tuple(
                ids.iter()
                    .filter_map(|id| {
                        chart.0.get(*id).map(|[x, y]| {
                            Fact::Tuple(vec![
                                Fact::Text((*id).to_owned()),
                                ratio_fact(x),
                                ratio_fact(y),
                            ])
                        })
                    })
                    .collect(),
            )
        };
        let names = |side: &CornerSide<'_>| {
            Fact::Tuple(
                side.vertices
                    .iter()
                    .map(|id| Fact::Text((*id).to_owned()))
                    .collect(),
            )
        };
        let noise = vec![
            ("incoming_directed_vertex_ids".into(), names(&a)),
            ("outgoing_directed_vertex_ids".into(), names(&b)),
            ("source_coordinates".into(), coordinates(&binding.source)),
            ("evaluation_coordinates".into(), coordinates(&binding.chart)),
        ];
        Ok(DensityCorner {
            source,
            evaluation,
            noise,
        })
    }
}
