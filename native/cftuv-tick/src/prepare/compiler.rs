use super::*;
use crate::chord::station_plans_at;
use cftuv_domain_topology::AlphaSpec;
use cftuv_prepared::WorkBudget as PreparedBudget;

pub struct CompiledDomain {
    pub facts: DomainFacts,
    pub region_id: String,
    pub bridge: RegionBridge,
    pub counters: Vec<(String, i64)>,
    scale: BigInt,
    program: ReplayedProgram,
    strips: Vec<AlphaSpec>,
    shell_counters: Vec<(String, i64)>,
    shell_lines: Vec<String>,
    laws: Vec<ArrivalLaw>,
    fans: Vec<ArrivalFan>,
    chords: Option<ChordBinding>,
    relations: Relations,
}

pub(super) fn refused(outcome: &str, detail: impl Into<String>) -> RegionFailure {
    PreparationRefusalV1 {
        outcome: outcome.into(),
        detail: detail.into(),
    }
    .into()
}

pub(super) fn plan_failure(reason: Failure) -> RegionFailure {
    let code = match reason.outcome {
        "SourceDeclaredStraightEndpointsCoincide" => "SOURCE_DECLARED_STRAIGHT_ENDPOINTS_COINCIDE",
        "SourceDeclaredStraightChainIsNotLinear" => "SOURCE_DECLARED_STRAIGHT_CHAIN_IS_NOT_LINEAR",
        "EvaluationGeometryRefinementBudgetExhausted" => "REFINEMENT_BUDGET_EXHAUSTED",
        "ChainStraightBindingDisplacementExceeded" => "CHAIN_STRAIGHT_BINDING_DISPLACEMENT_EXCEEDED",
        "EvaluationGeometryBindingInvalid" => "REFERENCE_EVALUATION_GEOMETRY_BINDING_INVALID",
        name => name,
    };
    refused("PLAN_IS_NOT_COMPILED", code)
}

pub(super) fn geometry_failure(reason: Failure) -> RegionFailure {
    let outcome = if reason.outcome == "DENSITY_SEALED_FAN_INVALID" {
        reason.outcome
    } else {
        "DOMAIN_GEOMETRY_REFUSED"
    };
    let message = reason.detail.split_whitespace().collect::<Vec<_>>().join(" ");
    let detail = if message.is_empty() {
        reason.outcome.to_owned()
    } else {
        format!("{}: {message:.240}", reason.outcome)
    };
    refused(outcome, detail)
}

pub(crate) fn bridge_failure(id: &str, detail: String) -> RegionFailure {
    let outcome = match detail.as_str() {
        "unmatched arrival line" => "ARRIVAL_LAW_IS_NOT_A_DOMAIN_EDGE",
        "surplus arrival laws" => "MORE_ARRIVAL_LAWS_THAN_EDGES_ON_ONE_LINE",
        "partial line class without span" | "span outside line class" | "repeated arrival span" => {
            "SOURCE_EDGE_INSIDE_A_LINE_CLASS_IS_UNDETERMINED"
        }
        "undetermined edge speed" => "EDGE_SPEED_INSIDE_A_LINE_CLASS_IS_UNDETERMINED",
        "zero line normal" => "LATTICE_SNAP_COLLAPSES_A_DOMAIN_EDGE",
        "snap changed contour orientation" | "repeated lattice vertex" | "short contour" => {
            "LATTICE_SNAP_BREAKS_THE_DOMAIN_POLYGON"
        }
        "fan outside reflex sector" | "invalid moving fan support" => "LATTICE_SNAP_BREAKS_A_VERTEX_FAN",
        _ => return Decline::Unsupported(format!("REGION_BRIDGE: {detail}")).into(),
    };
    refused("BRIDGE_DID_NOT_MAP", format!("{id}: {outcome}"))
}

/// Compile the patch before skeleton construction. The final budget comes from the skeleton and its face transaction.
pub fn compile(mut facts: DomainFacts, mut topology: TopologyFacts) -> Result<CompiledDomain, RegionFailure> {
    let mut relations = Relations::default();
    let source = graph::source(&facts, &mut topology, &mut relations)?;
    let sources = Arc::new(SourcePreparation::compile(source).map_err(plan_failure)?);
    let mut geometry = sources
        .bind_metric(Metric {
            base_scale: topology.base_scale,
            band: topology.band.is_some(),
            gram: &facts.frame.gram,
            coordinates: &facts.frame.coordinates,
        })
        .map_err(plan_failure)?;
    let scale = geometry.refined_scale().map_err(plan_failure)?;
    let chords = geometry.take_straight().map(graph::chords);
    let geometry = Arc::new(geometry);
    facts.frame.lattice_scale = Some(Rat::from_i64(scale));
    let strips = sources.active_strips().map_err(plan_failure)?;
    let supports = PreparedSupports::from_facts(geometry.clone(), graph::supports(&facts, &mut topology)?)
        .map_err(|why| Decline::Input(format!("SUPPORT_DIRECTIONS: {why}")))?;
    let angular = angles::compile(
        &facts,
        &topology,
        &sources,
        &supports,
        &mut relations,
        scale,
        chords.as_ref().map(|binding| binding.refinement_power),
    )?;
    let domain = supports
        .topology(graph::topology(&facts, &mut topology)?)
        .map_err(geometry_failure)?;
    let region_id = domain.topology_status().3;
    let laws = supports.strip_arrivals(&strips).map_err(geometry_failure)?;
    if laws.is_empty() {
        return Err(refused("NO_STRIP_SOURCE_IN_THE_PLAN", facts.identity.patch_domain_id));
    }
    let counters = angular.counters(&laws);
    let fans = angular.fans;
    let bridge = domain
        .bridge(scale, &laws, &fans)
        .map_err(|why| bridge_failure(&region_id, why))?;
    let program = ReplayedProgram {
        sources,
        geometry: Some(geometry),
        supports: Some(supports),
        domain,
    };
    Ok(CompiledDomain {
        facts,
        region_id,
        bridge,
        counters,
        program,
        strips,
        laws,
        fans,
        chords,
        relations,
        scale: scale.into(),
        shell_counters: angular.shell_counters,
        shell_lines: angular.shell_lines,
    })
}

fn prepared_budget(work: &WorkBudget) -> PreparedBudget {
    let mode = match work.mode {
        BudgetMode::Bounded => "BOUNDED",
        BudgetMode::UnlimitedReference => "UNLIMITED_REFERENCE",
    };
    PreparedBudget {
        mode: mode.into(),
        cap: work.cap,
        stage: work.stage.clone(),
        domain_id: work.domain_id.clone(),
        superlevel: work.superlevel.clone(),
        spent: work.articles(),
    }
}

type Retry<'a> = (
    &'a [Vec<[BigRational; 2]>],
    &'a [ArrivalLaw],
    &'a [ArrivalFan],
    &'a BigInt,
);

impl CompiledDomain {
    pub fn retry_inputs(&self) -> Retry<'_> {
        (
            self.program
                .domain
                .contours()
                .expect("a compiled bridge has complete contours"),
            &self.laws,
            &self.fans,
            &self.scale,
        )
    }

    /// Stations always read the original domain, including when a later retry changed a wall polygon.
    pub fn stations(&self) -> Result<cftuv_prepared::Stations, Decline> {
        let scale = i64::try_from(&self.scale).map_err(|_| Decline::Input("STATIONS_LATTICE_RANGE".into()))?;
        let edges = self.program.domain.boundaries().map_err(|e| Decline::Input(e.detail))?;
        let points = self
            .bridge
            .polygon
            .loops
            .iter()
            .map(|boundary| boundary.points.as_slice());
        stations::build(
            &self.facts.snapshot,
            &self.relations,
            &self.facts.frame.gram,
            scale,
            &self.region_id,
            edges,
            points,
        )
    }

    /// The shared input to cold build, movement, and full COMMIT. No per-domain serialization.
    pub fn finish(self, region: Region, budget: WorkBudget) -> Result<OpenedWire, Decline> {
        if region.region_id != self.region_id || budget.domain_id != self.facts.identity.patch_domain_id {
            return Err(Decline::Input("PREPARE_DOMAIN_MISMATCH".into()));
        }
        let stations = self.stations()?;
        let DomainFacts {
            mut identity,
            snapshot,
            frame,
            admission,
            grid,
            station_law,
            surface,
            opposed,
            laws,
        } = self.facts;
        identity.budget = Some(prepared_budget(&budget));
        let strips = self
            .strips
            .into_iter()
            .map(|s| (s.spec, s.use_id, s.component))
            .collect();
        let mut value = PreparedDomainV1 {
            identity,
            snapshot,
            frame,
            regions: vec![region],
            recovery: None,
            program: self.program,
            plan: PlanFacts {
                laws,
                strips,
                shell_lines: self.shell_lines,
                shell_counters: self.shell_counters,
                free_vertices: Vec::new(),
                inert_face_pairs: Vec::new(),
            },
            materialize: None,
        };
        let (num, den) = crate::planar::CHORD_BUDGET;
        let chord = Rat::reduced(num.into(), den.into());
        let plans = station_plans_at(&value, &station_law, &chord)?;
        value.plan.free_vertices = plans.free;
        value.plan.inert_face_pairs = plans.inert;
        value.materialize = Some(MaterializeFacts {
            admission,
            grid,
            station_law,
            surface,
            opposed,
            stations,
            chords: self.chords,
        });
        PreparedDomain::resident(value).map(OpenedWire::Prepared)
    }
}
