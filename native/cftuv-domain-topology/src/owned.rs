//! Per-request source graph and per-domain topology owned by the computing process.
//! Cold projections adapt the remaining clients. Width evaluations operate on the typed graph.
use super::{
    binding, chart::Chart, invalid, plan, stable_id, Geometry, Index, Input, Result, Success,
};
use std::sync::Arc;

pub type StripInstances = (Index<String>, Index<Option<String>>);

pub struct SourcePreparation(Result<plan::Plan>);

impl SourcePreparation {
    /// Compile every source of this request and patch as one graph.
    pub fn compile(facts: plan::SourceFacts) -> Result<Self> {
        plan::from_facts(facts).map(|plan| Self(Ok(plan)))
    }

    pub fn active_strips(&self) -> Result<Vec<crate::AlphaSpec>> {
        self.0.as_ref().map_err(Clone::clone)?.active()
    }

    pub fn angular(&self) -> Result<Vec<plan::ActiveCorner<'_>>> {
        Ok(self.0.as_ref().map_err(Clone::clone)?.angular())
    }

    pub fn junctions_ready(&self) -> Result<()> {
        self.0.as_ref().map_err(Clone::clone)?.junctions_ready()
    }

    pub fn new(facts: &[u8]) -> Self {
        Self(plan::compile(facts))
    }

    pub fn response(&self) -> std::result::Result<Vec<u8>, String> {
        match &self.0 {
            Ok(plan) => serde_json::to_vec(plan),
            Err(failure) => serde_json::to_vec(failure),
        }
        .map_err(|error| error.to_string())
    }

    /// Bind the chart for the native compiler without constructing the compatibility projection.
    pub fn bind_metric(self: &Arc<Self>, metric: binding::Metric<'_>) -> Result<BoundGeometry> {
        let plan = self.0.as_ref().map_err(Clone::clone)?;
        let binding = binding::on_metric(&plan.straight_chains, metric).map_err(|failure| {
            crate::Failure {
                outcome: failure.0,
                detail: failure.1,
            }
        })?;
        Ok(BoundGeometry {
            sources: Arc::clone(self),
            binding: Ok(binding),
        })
    }

    pub fn bind_geometry(
        self: &Arc<Self>,
        facts: &[u8],
    ) -> std::result::Result<BoundGeometry, &'static str> {
        let plan = self.0.as_ref().map_err(|_| "DOMAIN_PREPARATION_REFUSED")?;
        Ok(BoundGeometry {
            sources: Arc::clone(self),
            binding: binding::bind(&plan.straight_chains, facts),
        })
    }

    pub fn bind_topology(self: &Arc<Self>, facts: &[u8]) -> DomainPreparation {
        self.topology(Self::explicit(facts), None)
    }

    fn explicit(facts: &[u8]) -> Result<Input> {
        serde_json::from_slice::<Input>(facts)
            .map_err(|e| invalid(format!("invalid sparse domain input: {e}")))
    }

    fn topology(
        self: &Arc<Self>,
        input: Result<Input>,
        bound: Option<&Arc<BoundGeometry>>,
    ) -> DomainPreparation {
        let chart = bound
            .and_then(|bound| bound.binding.as_ref().ok())
            .map(|binding| &binding.chart);
        let geometry = (|| {
            let plan = self
                .0
                .as_ref()
                .map_err(|_| invalid("domain sources were refused"))?;
            let input = input?;
            let (_, domain, patch) = plan.owner();
            if input.domain != domain || input.owner_patch != patch {
                return Err(invalid("topology belongs to a different source plan"));
            }
            let explicit;
            let chart = match chart {
                Some(chart) if input.points.is_none() => chart,
                Some(_) => {
                    return Err(invalid(
                        "geometry receipt and explicit topology points overlap",
                    ))
                }
                None => {
                    explicit = Chart::read(
                        input
                            .points
                            .as_ref()
                            .ok_or_else(|| invalid("explicit topology chart required"))?,
                    )?;
                    &explicit
                }
            };
            let geometry = input.build_with_chart(chart)?;
            let loops = geometry
                .outer
                .iter()
                .chain(&geometry.holes)
                .map(|boundary| {
                    boundary
                        .segments
                        .iter()
                        .map(|seg| chart.point(&seg.start).cloned())
                        .collect::<Result<Vec<_>>>()
                })
                .collect::<Result<Vec<_>>>()?;
            Ok((geometry, loops))
        })();
        DomainPreparation {
            graph: Arc::clone(self),
            geometry,
            bound: bound.cloned(),
            alphas: Default::default(),
        }
    }
}

pub struct BoundGeometry {
    sources: Arc<SourcePreparation>,
    binding: std::result::Result<binding::Binding, binding::Refusal>,
}

impl BoundGeometry {
    /// The topology retains the two charts. Move the station assignments to the materializer.
    pub fn take_straight(&mut self) -> Option<binding::StraightBinding> {
        self.binding.as_mut().ok()?.straight.take()
    }

    pub fn refined_scale(&self) -> Result<i64> {
        use num_traits::ToPrimitive;
        self.binding
            .as_ref()
            .map_err(|failure| invalid(&failure.1))?
            .scale
            .to_i64()
            .ok_or_else(|| invalid("refined scale outside lattice range"))
    }

    pub fn prepare_supports(
        self: &Arc<Self>,
        facts: &[u8],
    ) -> std::result::Result<crate::PreparedSupports, String> {
        crate::PreparedSupports::new(Arc::clone(self), facts)
    }

    pub(super) fn support_inputs(
        &self,
    ) -> std::result::Result<(&plan::Plan, &binding::Binding), &'static str> {
        self.sources
            .0
            .as_ref()
            .ok()
            .zip(self.binding.as_ref().ok())
            .ok_or("EVALUATION_GEOMETRY_REFUSED")
    }
    pub fn response(&self) -> std::result::Result<Vec<u8>, String> {
        match &self.binding {
            Ok(binding) => serde_json::to_vec(
                binding
                    .response
                    .as_ref()
                    .ok_or("TYPED_GEOMETRY_HAS_NO_PROJECTION")?,
            ),
            Err(refusal) => serde_json::to_vec(&refusal.response()),
        }
        .map_err(|error| error.to_string())
    }

    pub fn bind_topology(
        self: &Arc<Self>,
        facts: &[u8],
    ) -> std::result::Result<DomainPreparation, &'static str> {
        self.topology_with_chart(SourcePreparation::explicit(facts))
    }

    pub(super) fn topology_with_chart(
        self: &Arc<Self>,
        input: Result<Input>,
    ) -> std::result::Result<DomainPreparation, &'static str> {
        self.binding
            .as_ref()
            .map_err(|_| "EVALUATION_GEOMETRY_REFUSED")?;
        Ok(self.sources.topology(input, Some(self)))
    }
}

pub struct DomainPreparation {
    graph: Arc<SourcePreparation>,
    geometry: Result<(Geometry, crate::bridge::Contours)>,
    /// the chart the topology was bound with (`None`: explicit points)
    bound: Option<Arc<BoundGeometry>>,
    alphas: crate::alphas::Memo,
}

impl DomainPreparation {
    pub(crate) fn bound(&self) -> Option<&Arc<BoundGeometry>> {
        self.bound.as_ref()
    }

    pub(crate) fn alphas(&self) -> &crate::alphas::Memo {
        &self.alphas
    }

    /// Ordered provenance of the same contours that the region bridge snaps.
    pub fn boundaries(&self) -> Result<impl Iterator<Item = &crate::OrientedLoop>> {
        let (geometry, _) = self.geometry.as_ref().map_err(Clone::clone)?;
        Ok(geometry.outer.iter().chain(&geometry.holes))
    }

    pub fn topology_status(&self) -> (&str, &str, usize, String) {
        match &self.geometry {
            Ok((geometry, _)) => {
                let (_, domain, _) = self.graph.0.as_ref().expect("valid source plan").owner();
                (
                    "EXACT",
                    "",
                    geometry.outer.len(),
                    stable_id("sparse-patch-domain-region", &[domain]),
                )
            }
            Err(failure) => (failure.outcome, &failure.detail, 0, String::new()),
        }
    }

    pub fn contours(&self) -> Result<&crate::bridge::Contours> {
        self.geometry
            .as_ref()
            .map(|(_, loops)| loops)
            .map_err(Clone::clone)
    }

    /// Bind the same directed contours used for stations to the joint patch polygon.
    pub fn bridge(
        &self,
        scale: i64,
        laws: &[crate::ArrivalLaw],
        fans: &[crate::ArrivalFan],
    ) -> std::result::Result<crate::RegionBridge, String> {
        let (geometry, loops) = self.geometry.as_ref().map_err(|err| err.detail.clone())?;
        if geometry.outer.len() != 1 {
            return Err("expected one outer boundary".into());
        }
        let mut bridge = crate::RegionBridge::build(loops, scale.into(), laws, fans)?;
        if let Some(binding) = self
            .bound
            .as_ref()
            .and_then(|geometry| geometry.binding.as_ref().ok())
        {
            bridge.include_binding_residual(&binding.residual);
        }
        Ok(bridge)
    }

    pub fn prepare_region_bridge(
        &self,
        facts: &[u8],
    ) -> std::result::Result<crate::RegionBridge, String> {
        let (geometry, loops) = self.geometry.as_ref().map_err(|err| err.detail.clone())?;
        if geometry.outer.len() != 1 {
            return Err("expected one outer boundary".into());
        }
        crate::bridge::prepare(loops, facts)
    }

    pub fn topology_response(&self) -> std::result::Result<Vec<u8>, String> {
        match &self.geometry {
            Ok((geometry, _)) => serde_json::to_vec(&Success {
                outcome: "EXACT",
                geometry,
            }),
            Err(failure) => serde_json::to_vec(failure),
        }
        .map_err(|error| error.to_string())
    }

    pub(crate) fn ready(&self) -> std::result::Result<(&plan::Plan, &Geometry), &'static str> {
        self.graph
            .0
            .as_ref()
            .ok()
            .zip(self.geometry.as_ref().ok().map(|(geometry, _)| geometry))
            .ok_or("DOMAIN_PREPARATION_REFUSED")
    }

    pub fn strip_instances(
        &self,
        requested: &str,
        effective: &Index<String>,
    ) -> std::result::Result<StripInstances, &'static str> {
        let (plan, _) = self.ready()?;
        let mut names = Index::new();
        let mut certificates = Index::new();
        for (strip, component) in plan.strip_components() {
            let alpha = effective.get(component).map_or(requested, String::as_str);
            let instance = stable_id("envelope-instance", &[strip, alpha]);
            certificates.insert(
                strip.to_owned(),
                (alpha != requested).then(|| instance.clone()),
            );
            names.insert(strip.to_owned(), instance);
        }
        Ok((names, certificates))
    }

    pub fn certified_strip_instances(
        &self,
        requested: &str,
        kinds: &Index<Option<String>>,
    ) -> std::result::Result<Option<Index<String>>, &'static str> {
        let (plan, _) = self.ready()?;
        Ok(plan
            .strip_components()
            .map(|(strip, _)| {
                let name = match kinds.get(strip)? {
                    None => stable_id("envelope-instance", &[strip, requested]),
                    Some(value) if !value.is_empty() => value.clone(),
                    Some(_) => return None,
                };
                Some((strip.to_owned(), name))
            })
            .collect())
    }

    pub fn contact_boundary_indices(
        &self,
        source_edge: &str,
    ) -> std::result::Result<Vec<usize>, &'static str> {
        let (_, geometry) = self.ready()?;
        Ok(geometry
            .outer
            .iter()
            .chain(&geometry.holes)
            .flat_map(|boundary| &boundary.segments)
            .chain(&geometry.barriers)
            .enumerate()
            .filter(|(_, segment)| segment.edge != source_edge)
            .map(|(index, _)| index)
            .collect())
    }
}
