//! Compile all selected front sources and their structural relations for one plan key.

use crate::profile::{Angle, Selection};
use crate::{invalid, stable_id, Chain, Failure, Ids, Index, Result};
use serde::{Deserialize, Serialize};

#[derive(Deserialize)]
pub struct SourceFacts {
    pub request: String,
    pub profile_policy: Option<String>,
    pub max_subturn: Option<String>,
    pub domain: Option<String>,
    pub selected: Ids,
    pub domains: Index<Domain>,
    pub uses: Index<Use>,
    pub chains: std::sync::Arc<Index<Chain>>,
    pub corners: Vec<Corner>,
    pub angular_sectors: Index<AngularSector>,
    pub junctions: Vec<Junction>,
    pub terminals: Vec<Terminal>,
}

#[derive(Deserialize)]
pub struct Domain {
    pub owner: String,
    pub sectors: Vec<[String; 2]>,
}

#[derive(Deserialize)]
pub struct Use {
    pub domain: String,
    pub chain: String,
    pub orientation: String,
    pub launch: String,
}

#[derive(Deserialize)]
pub struct AngularSector {
    pub domain: String,
    pub uses: Vec<String>,
}

#[derive(Clone, Deserialize)]
pub struct Corner {
    pub id: String,
    pub vertex: String,
    pub sector: String,
    pub angle: Option<Angle>,
}

#[derive(Deserialize)]
pub struct Junction {
    pub id: String,
    pub vertex: String,
    pub kind: String,
    pub anchor: Option<String>,
    pub route_kind: String,
    pub route_pairs: Ids,
    pub uses: Ids,
}

#[derive(Deserialize)]
pub struct Terminal {
    pub id: String,
    pub domain: String,
    pub use_id: String,
    pub vertex: String,
}

#[derive(Serialize)]
pub(super) struct Plan {
    #[serde(skip)]
    request: String,
    #[serde(skip)]
    pub(super) straight_chains: Index<Vec<String>>,
    #[serde(skip)]
    pub(super) support_paths: crate::supports::Paths,
    outcome: &'static str,
    domain: String,
    owner: String,
    // The caller checks geometry certificates before front_error, and angular laws before junction_error.
    front_error: Option<Failure>,
    junction_error: Option<Failure>,
    fronts: Vec<Front>,
    corners: Vec<CornerPlan>,
    junctions: Vec<JunctionPlan>,
    caps: Vec<Cap>,
}

#[derive(Serialize)]
struct Front {
    use_id: String,
    chain: String,
    sector: String,
    seed: String,
    component: String,
    strip: String,
    launch: String,
    edges: Ids,
    lineage: Ids,
    interfaces: Ids,
}

#[derive(Serialize)]
struct CornerPlan {
    id: String,
    profile: Option<Selection>,
    uses: Vec<String>,
    components: Vec<String>,
    seed: String,
    spec: String,
    selection: String,
    edges: Ids,
    lineage: Ids,
}

#[derive(Serialize)]
struct JunctionPlan {
    id: String,
    uses: Ids,
    components: Ids,
    seed: String,
    spec: String,
    edges: Ids,
    lineage: Ids,
    route_pairs: Ids,
    projection: Option<String>,
    projection_role: &'static str,
    anchor: Option<String>,
}

#[derive(Serialize)]
struct Cap {
    use_id: String,
    vertex: String,
    role: &'static str,
    terminal: Option<String>,
    seed: String,
    spec: String,
    strip: String,
    edges: Ids,
    lineage: Ids,
}

fn selection_required(detail: &str) -> Failure {
    Failure {
        outcome: "REFERENCE_PATCH_DOMAIN_SELECTION_REQUIRED",
        detail: detail.to_owned(),
    }
}

impl SourceFacts {
    fn select(&self) -> Result<(&str, &Domain)> {
        let mut selected_domains = std::collections::BTreeSet::new();
        for id in &self.selected {
            let use_ = self
                .uses
                .get(id)
                .ok_or_else(|| invalid("selected ChainUse resolution must be total and exact"))?;
            selected_domains.insert(use_.domain.as_str());
        }
        let id = if let Some(id) = &self.domain {
            if !selected_domains.contains(id.as_str()) {
                return Err(selection_required(
                    "selected PatchDomain has no selected ChainUse",
                ));
            }
            id.as_str()
        } else {
            if selected_domains.len() != 1 {
                return Err(selection_required(
                    "request spans multiple PatchDomains; select one explicit plan key",
                ));
            }
            selected_domains.into_iter().next().unwrap()
        };
        self.domains.get(id).map(|row| (id, row)).ok_or_else(|| {
            selection_required("selected PatchDomain is absent from AnalysisSnapshotV1")
        })
    }

    fn fronts(&self, id: &str, domain: &Domain) -> Result<Index<Front>> {
        let mut by_use = Index::<Vec<&String>>::new();
        for [use_id, sector_id] in &domain.sectors {
            by_use.entry(use_id.clone()).or_default().push(sector_id);
        }
        let mut rows = Index::new();
        for use_id in &self.selected {
            let use_ = &self.uses[use_id];
            if use_.domain != id {
                continue;
            }
            let sectors = by_use.get(use_id).map(Vec::as_slice).unwrap_or_default();
            let sector = match sectors {
                [one] => *one,
                [] => return Err(Failure {
                    outcome: "PLANAR_OWNER_INTERIOR_DIRECTION_REQUIRED",
                    detail: format!("ChainUse {use_id} has no analysis-proven owner sector"),
                }),
                many => return Err(Failure {
                    outcome: "REFERENCE_MULTISECTOR_CHAIN_USE_UNSUPPORTED",
                    detail: format!("planar reference v1 requires exactly one analysis-proven OwnerSector per ChainUse; {use_id} has {}", many.len()),
                }),
            };
            let chain = self
                .chains
                .get(&use_.chain)
                .ok_or_else(|| invalid(format!("unknown PhysicalChain {}", use_.chain)))?;
            let parts = [self.request.as_str(), id, use_id];
            let seed = stable_id("front-seed", &parts);
            rows.insert(
                use_id.clone(),
                Front {
                    use_id: use_id.clone(),
                    chain: use_.chain.clone(),
                    sector: sector.clone(),
                    component: stable_id("front-component", &[&seed, sector]),
                    seed,
                    strip: stable_id("strip-spec", &parts),
                    launch: use_.launch.clone(),
                    lineage: chain.lineage.clone(),
                    edges: chain.edges.iter().cloned().collect(),
                    interfaces: Ids::new(),
                },
            );
        }
        Ok(rows)
    }

    fn support_paths(&self, domain: &str) -> crate::supports::Paths {
        use crate::supports::{PathUse, Paths};
        let mut paths = Paths {
            chains: self.chains.clone(),
            uses: Index::new(),
        };
        for (id, u) in self.uses.iter().filter(|(_, u)| u.domain == domain) {
            if self.chains.contains_key(&u.chain) {
                paths.uses.insert(
                    id.clone(),
                    PathUse {
                        chain: u.chain.clone(),
                        orientation: u.orientation.clone(),
                        corners: Ids::new(),
                    },
                );
            }
        }
        for corner in &self.corners {
            if let Some(sector) = self.angular_sectors.get(&corner.sector) {
                for id in &sector.uses {
                    if let Some(u) = paths.uses.get_mut(id) {
                        u.corners.insert(corner.vertex.clone());
                    }
                }
            }
        }
        paths
    }

    // An internal corner on either patch disqualifies the physical chain globally.
    fn straight_chains(&self, domain: &str) -> Index<Vec<String>> {
        let domain_chains: Ids = self
            .uses
            .values()
            .filter(|u| u.domain == domain)
            .map(|u| u.chain.clone())
            .collect();
        let mut corners = Index::<Ids>::new();
        for corner in &self.corners {
            if let Some(sector) = self.angular_sectors.get(&corner.sector) {
                for use_id in &sector.uses {
                    if let Some(u) = self.uses.get(use_id) {
                        corners
                            .entry(u.chain.clone())
                            .or_default()
                            .insert(corner.vertex.clone());
                    }
                }
            }
        }
        domain_chains
            .into_iter()
            .filter_map(|id| {
                let chain = self.chains.get(&id)?;
                let n = chain.vertices.len();
                if chain.closed
                    || n < 3
                    || corners
                        .get(&id)
                        .is_some_and(|v| chain.vertices[1..n - 1].iter().any(|x| v.contains(x)))
                {
                    return None;
                }
                Some((id, chain.vertices.clone()))
            })
            .collect()
    }

    fn compile(&self) -> Result<Plan> {
        let (id, domain) = self.select()?;
        let mut plan = Plan {
            request: self.request.clone(),
            straight_chains: self.straight_chains(id),
            support_paths: self.support_paths(id),
            outcome: "EXACT",
            domain: id.to_owned(),
            owner: domain.owner.clone(),
            front_error: None,
            junction_error: None,
            fronts: Vec::new(),
            corners: Vec::new(),
            junctions: Vec::new(),
            caps: Vec::new(),
        };
        let mut fronts = match self.fronts(id, domain) {
            Ok(fronts) => fronts,
            Err(error) => {
                plan.front_error = Some(error);
                return Ok(plan);
            }
        };
        let mut blocked: Ids = self.corners.iter().map(|c| c.vertex.clone()).collect();
        for corner in &self.corners {
            let Some(sector) = self.angular_sectors.get(&corner.sector) else {
                continue;
            };
            if sector.domain != id || !sector.uses.iter().all(|u| fronts.contains_key(u)) {
                continue;
            }
            let parts = [self.request.as_str(), &corner.id];
            let spec = stable_id("angular-spec", &parts);
            let (components, edges, lineage) = attach_interface(&mut fronts, &sector.uses, &spec);
            plan.corners.push(CornerPlan {
                id: corner.id.clone(),
                profile: corner.angle.as_ref().and_then(|angle| {
                    angle.select(self.profile_policy.as_deref()?, self.max_subturn.as_deref())
                }),
                uses: sector.uses.clone(),
                components,
                seed: stable_id("corner-seed", &parts),
                spec,
                selection: stable_id("profile-selection", &parts),
                edges,
                lineage,
            });
        }
        for junction in &self.junctions {
            let uses: Ids = junction
                .uses
                .iter()
                .filter(|u| fronts.contains_key(*u))
                .cloned()
                .collect();
            if uses.is_empty() {
                continue;
            }
            match self.project_junction(id, junction, uses, &mut fronts) {
                Ok(projection) => {
                    blocked.insert(junction.vertex.clone());
                    plan.junctions.push(projection);
                }
                Err(error) => {
                    plan.junction_error = Some(error);
                    break;
                }
            }
        }
        if plan.junction_error.is_none() {
            plan.caps = self.caps(id, &mut fronts, &blocked);
        }
        plan.fronts = fronts.into_values().collect();
        Ok(plan)
    }

    fn project_junction(
        &self,
        domain: &str,
        junction: &Junction,
        uses: Ids,
        fronts: &mut Index<Front>,
    ) -> Result<JunctionPlan> {
        let route_reason = match junction.route_kind.as_str() {
            "UNAVAILABLE" => Some("lacks declared route topology"),
            "T" | "X" | "Y" | "DECLARED" if !junction.route_pairs.is_empty() => None,
            _ => Some("has no route pair"),
        };
        if let Some(reason) = route_reason {
            return Err(Failure {
                outcome: "JUNCTION_ROUTE_PAIRING_REQUIRED",
                detail: format!("JunctionRelation {} {reason}", junction.id),
            });
        }
        let parts = [self.request.as_str(), domain, &junction.id];
        let spec = stable_id("junction-spec", &parts);
        let (components, edges, lineage) = attach_interface(fronts, &uses, &spec);
        let cross = junction.kind == "CROSS_PATCH";
        Ok(JunctionPlan {
            id: junction.id.clone(),
            uses,
            components: components.into_iter().collect(),
            seed: stable_id("junction-seed", &parts),
            spec,
            edges,
            lineage,
            route_pairs: junction.route_pairs.clone(),
            projection: cross.then(|| stable_id("junction-projection", &[&junction.id, domain])),
            projection_role: if cross {
                "PER_PATCH_PROJECTION"
            } else {
                "GLOBAL_RELATION"
            },
            anchor: junction.anchor.clone(),
        })
    }

    fn caps(&self, domain: &str, fronts: &mut Index<Front>, blocked: &Ids) -> Vec<Cap> {
        let terminals: std::collections::BTreeMap<_, _> = self
            .terminals
            .iter()
            .filter(|t| t.domain == domain)
            .map(|t| ((&t.use_id, &t.vertex), &t.id))
            .collect();
        let mut rows = Vec::new();
        for front in fronts.values_mut() {
            let chain = &self.chains[&front.chain];
            if chain.closed {
                continue;
            }
            let (Some(mut start), Some(mut end)) = (chain.vertices.first(), chain.vertices.last())
            else {
                continue;
            };
            if self.uses[&front.use_id].orientation == "B_START_TO_END" {
                std::mem::swap(&mut start, &mut end);
            }
            for (role, vertex) in [("START", start), ("END", end)] {
                if blocked.contains(vertex) {
                    continue;
                }
                let parts = [self.request.as_str(), &front.use_id, role];
                let spec = stable_id("cap-spec", &parts);
                front.interfaces.insert(spec.clone());
                rows.push(Cap {
                    use_id: front.use_id.clone(),
                    vertex: vertex.clone(),
                    role,
                    terminal: terminals.get(&(&front.use_id, vertex)).copied().cloned(),
                    seed: stable_id("cap-seed", &parts),
                    spec,
                    strip: front.strip.clone(),
                    edges: front.edges.clone(),
                    lineage: front.lineage.clone(),
                });
            }
        }
        rows
    }
}

fn attach_interface<'a>(
    fronts: &mut Index<Front>,
    uses: impl IntoIterator<Item = &'a String>,
    spec: &str,
) -> (Vec<String>, Ids, Ids) {
    let mut components = Vec::new();
    let mut edges = Ids::new();
    let mut lineage = Ids::new();
    for use_ in uses {
        let front = fronts
            .get_mut(use_)
            .expect("interface uses were selected in this domain");
        front.interfaces.insert(spec.to_owned());
        components.push(front.component.clone());
        edges.extend(front.edges.iter().cloned());
        lineage.extend(front.lineage.iter().cloned());
    }
    (components, edges, lineage)
}

pub struct ActiveCorner<'a> {
    pub id: &'a str,
    pub spec: &'a str,
    pub selection: &'a str,
    pub uses: &'a [String],
    /// Certified denominator, bucket, hidden count and canonical restoration.
    pub profile: Option<(u8, u8, u8, Option<[String; 2]>)>,
}

impl Plan {
    pub(super) fn angular(&self) -> Vec<ActiveCorner<'_>> {
        self.corners
            .iter()
            .map(|corner| ActiveCorner {
                id: &corner.id,
                spec: &corner.spec,
                selection: &corner.selection,
                uses: &corner.uses,
                profile: corner.profile.as_ref().map(Selection::decision),
            })
            .collect()
    }

    pub(super) fn owner(&self) -> (&str, &str, &str) {
        (&self.request, &self.domain, &self.owner)
    }

    pub(super) fn active(&self) -> Result<Vec<crate::AlphaSpec>> {
        if let Some(failure) = self.front_error.as_ref() {
            return Err(failure.clone());
        }
        let mut specs: Vec<_> = self
            .fronts
            .iter()
            .map(|front| crate::AlphaSpec {
                spec: front.strip.clone(),
                use_id: front.use_id.clone(),
                component: front.component.clone(),
            })
            .collect();
        specs.sort_by(|a, b| a.spec.cmp(&b.spec));
        Ok(specs)
    }

    pub(super) fn junctions_ready(&self) -> Result<()> {
        self.junction_error
            .as_ref()
            .map_or(Ok(()), |e| Err(e.clone()))
    }

    pub(super) fn strip_components(&self) -> impl Iterator<Item = (&str, &str)> {
        self.fronts
            .iter()
            .map(|front| (front.strip.as_str(), front.component.as_str()))
    }
}

pub(super) fn compile(input: &[u8]) -> Result<Plan> {
    let facts = serde_json::from_slice::<SourceFacts>(input)
        .map_err(|e| invalid(format!("invalid domain source facts: {e}")))?;
    from_facts(facts)
}

pub(super) fn from_facts(mut facts: SourceFacts) -> Result<Plan> {
    facts.corners.sort_by(|a, b| a.id.cmp(&b.id));
    facts.junctions.sort_by(|a, b| a.id.cmp(&b.id));
    facts.compile()
}

pub fn compile_json(input: &[u8]) -> std::result::Result<Vec<u8>, String> {
    crate::SourcePreparation::new(input).response()
}
