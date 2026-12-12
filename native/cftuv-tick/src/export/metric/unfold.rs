//! Development of a disk in the source grid, shared by the whole patch and its band.
use super::*;
use cftuv_prepared::SurfaceNotes;

#[derive(Clone)]
pub(super) struct Mesh {
    /// Exact snapped positions in metres. A cut vertex also has its right copy in this map.
    pub positions: BTreeMap<String, [Rat; 3]>,
    /// Ordered by triangle id. Triangle id, face id, and three ordered vertex ids.
    pub triangles: Vec<Triangle>,
    pub straight: Vec<Vec<String>>,
    pub source_scale: i64,
    pub budget: Rat,
    pub previous_refusals: Vec<String>,
}

pub(super) struct Chart {
    pub nodes: BTreeMap<String, [Rat; 2]>,
    pub chart_scale: i64,
    pub admission: Admission,
    pub notes: SurfaceNotes,
}

pub(super) struct Banded {
    pub mesh: Mesh,
    pub chart: Chart,
    pub metric_id: String,
    pub band: cftuv_domain_topology::Band,
    pub chart_ends: Vec<[String; 4]>,
    pub chart_cycles: BTreeMap<String, Vec<String>>,
    pub band_is_reach_limited: bool,
    /// Right-copy chart vertex to its actual source vertex. Identity is implicit elsewhere.
    pub source_of: BTreeMap<String, String>,
}

enum Development {
    Whole(Mesh, Chart),
    Band(Banded),
}

pub(super) struct Proposal {
    /// Triangle ids in the order of the hinge breadth-first traversal, first is root.
    pub order: Vec<String>,
    /// Chart coordinates in metres.
    pub coordinates: BTreeMap<String, [f64; 2]>,
}

mod fans;
mod hinge;
mod lattice;
mod proposal;
mod stretch;
mod surface;
mod window;
use crate::covered::format_g;
use cftuv_core::num::lcm;
use cftuv_frame::dyadic::Dyadic;
use cftuv_prepared::Stretch;
pub(super) use hinge::{fan_order, topology, Topology};
pub(super) use lattice::snap;

type Coordinates = BTreeMap<String, [Rat; 2]>;

pub(super) fn half() -> Rat {
    Rat::reduced(IBig::ONE, 2u32.into())
}
pub(super) fn divide(a: &Rat, b: &Rat) -> Result<Rat> {
    a.div(b)
        .map_err(|_| Decline::Internal("DEVELOPABLE_ZERO_DIVISOR".into()).into())
}
pub(super) fn minus<const N: usize>(a: &[Rat; N], b: &[Rat; N]) -> [Rat; N] {
    std::array::from_fn(|i| a[i].sub(&b[i]))
}
pub(super) fn inner<const N: usize>(a: &[Rat; N], b: &[Rat; N]) -> Rat {
    a.iter()
        .zip(b)
        .fold(Rat::zero(), |s, (x, y)| s.add(&x.mul(y)))
}
pub(super) fn squared(a: &[Rat; 3], b: &[Rat; 3]) -> Rat {
    let d = minus(a, b);
    inner(&d, &d)
}
pub(super) fn gram<const N: usize>([a, b, c]: [&[Rat; N]; 3]) -> [Rat; 3] {
    let u = minus(b, a);
    let v = minus(c, a);
    [inner(&u, &u), inner(&u, &v), inner(&v, &v)]
}

pub(super) fn fraction(value: f64) -> Result<Rat> {
    let d =
        Dyadic::of(value).ok_or_else(|| Decline::Unsupported("DEVELOPABLE_NONFINITE".into()))?;
    Ok(grid::scaled_rational(d.lifted(d.e.min(0)), d.e.min(0)))
}

fn integers(chart: &Coordinates) -> (Vec<exact::P>, IBig) {
    let common = chart
        .values()
        .flatten()
        .fold(UBig::ONE, |d, p| lcm(&d, p.denominator()));
    let points = chart
        .values()
        .map(|p| {
            p.each_ref()
                .map(|x| x.numerator() * IBig::from(&common / x.denominator()))
        })
        .collect();
    (points, IBig::from(common))
}

impl Proposal {
    fn exact(&self) -> Result<Coordinates> {
        let mut exact = Coordinates::new();
        for (v, &[x, y]) in &self.coordinates {
            exact.insert(v.clone(), [fraction(x)?, fraction(y)?]);
        }
        Ok(exact)
    }
}

struct Candidate {
    raw: Stretch,
    exact: Coordinates,
    overlap: (usize, String),
}

impl Candidate {
    fn measure(mesh: &Mesh, topology: &Topology, proposal: &Proposal) -> Result<Self> {
        Self::from_coordinates(mesh, topology, proposal.exact()?)
    }

    fn from_coordinates(mesh: &Mesh, topology: &Topology, exact: Coordinates) -> Result<Self> {
        let raw = stretch::measure(mesh, &exact)?;
        let overlap = stretch::overlaps(mesh, topology, &exact);
        Ok(Self {
            raw,
            exact,
            overlap,
        })
    }

    fn defect(
        &self,
        name: &str,
        classes: &fans::Classes,
    ) -> Result<Option<(&'static str, String)>> {
        if self.overlap.0 > 0 {
            return Ok(Some((
                "DEVELOPABLE_CHART_SELF_OVERLAP",
                format!(
                    "the {name} unfolding covers itself before any snapping: {}",
                    self.overlap.1
                ),
            )));
        }
        if self.raw.outside != 0 || self.raw.flipped != 0 {
            let outcome = if self.raw.outside > 0 {
                "DEVELOPABLE_STRETCH_BUDGET_EXCEEDED"
            } else {
                "DEVELOPABLE_CHART_TRIANGLE_FLIPPED"
            };
            return Ok(Some((
                outcome,
                format!(
                    "the {name} proposal before snapping: {}",
                    stretch::text(&self.raw, classes.worst.as_deref())?
                ),
            )));
        }
        Ok(None)
    }
}

struct Accepted {
    nodes: Coordinates,
    scale: i64,
    trial: usize,
    moved: usize,
    residual: Rat,
    stretch: Stretch,
}

fn search(
    mesh: &Mesh,
    topology: &Topology,
    classes: &fans::Classes,
    proposal: &Candidate,
    chains: &[Vec<String>],
) -> Result<std::result::Result<Accepted, String>> {
    let mut last = String::new();
    for (i, factor) in [2, 8, 32].into_iter().enumerate() {
        let scale = mesh
            .source_scale
            .checked_mul(factor)
            .ok_or_else(|| Decline::Unsupported("DEVELOPABLE_LATTICE_RANGE".into()))?;
        let nodes = match lattice::bind(&proposal.exact, scale, chains)? {
            Ok(nodes) => nodes,
            Err(reason) => {
                last = format!("at S'={scale}: {reason}");
                continue;
            }
        };
        let unit = Rat::reduced(IBig::ONE, UBig::from(scale as u64));
        let metres = nodes
            .iter()
            .map(|(k, p)| (k.clone(), p.clone().map(|x| x.mul(&unit))))
            .collect();
        let record = stretch::measure(mesh, &metres)?;
        let (overlaps, detail) = stretch::overlaps(mesh, topology, &nodes);
        if record.outside == 0 && record.flipped == 0 && overlaps == 0 {
            let (moved, residual) = lattice::displacement(&proposal.exact, &nodes, scale);
            return Ok(Ok(Accepted {
                nodes,
                scale,
                trial: i + 1,
                moved,
                residual,
                stretch: record,
            }));
        }
        last = format!(
            "at S'={scale}: {}; {detail}",
            stretch::text(&record, classes.worst.as_deref())?
        );
    }
    Ok(Err(last))
}

fn chart_of(
    mesh: &Mesh,
    topology: &Topology,
    classes: &fans::Classes,
    proposal: &Candidate,
    note: &str,
) -> Result<Accepted> {
    let mut last = match search(mesh, topology, classes, proposal, &mesh.straight)? {
        Ok(value) => return Ok(value),
        Err(reason) => reason,
    };
    if !mesh.straight.is_empty() {
        match search(mesh,topology,classes,proposal,&[])?{
            Ok(_)=>return Err(refused("DEVELOPABLE_DECLARED_STRAIGHT_CHAIN_BENT",format!("the chart is within the stretch budget with free chain lines, but the declared straight chains cannot be straight in it ({}); {last}{note}",fans::bent_chains(mesh,topology)?))),
            Err(reason)=>last=reason,
        }
    }
    let band = crate::admit::py_exp(binary64(&proposal.raw.worst_band_squared_upper)?, 9)?;
    let s = mesh.source_scale;
    Err(refused("DEVELOPABLE_CHART_LATTICE_TOO_COARSE",format!("the unsnapped proposal is within budget (worst_band_squared<={band}), but no chart lattice step in ({}, {}, {}) kept it; {last}{note}",2*s,8*s,32*s)))
}

struct Selection {
    accepted: Accepted,
    arap: bool,
    law: &'static str,
    hinge_band: Option<Rat>,
    arap_band: Option<Rat>,
    arap_refusal: Option<String>,
    previous: Vec<String>,
}

pub(super) fn build(mesh: &Mesh) -> Result<Chart> {
    let topology = topology(mesh)?;
    topology.check_disk()?;
    let hinge = hinge::propose(mesh, &topology)?;
    let classes = fans::classify(mesh, &topology)?;
    let candidate = Candidate::measure(mesh, &topology, &hinge)?;
    let selected = proposal::select(mesh, &topology, &classes, &hinge, candidate)?;
    describe(&classes, selected)
}

fn describe(classes: &fans::Classes, selected: Selection) -> Result<Chart> {
    let Selection {
        accepted,
        arap,
        law,
        hinge_band,
        arap_band,
        arap_refusal,
        previous,
    } = selected;
    let shown = |x: &Rat, p| -> Result<String> { Ok(format_g(binary64(x)?, p)) };
    let band = |v: Option<Rat>| -> Result<String> {
        match v {
            Some(x) => shown(&x, 9),
            None => Ok("none".into()),
        }
    };
    let name = if arap { "ARAP" } else { "HINGE" };
    let stretch = &accepted.stretch;
    let prior = previous
        .iter()
        .map(|v| format!("'{v}'"))
        .collect::<Vec<_>>()
        .join(", ");
    let text=format!(concat!(
        "worst_band_squared<={} stretch_budget={} triangles_measured={} proposal={} proposal_selection={} ",
        "hinge_band_squared<={} arap_band_squared<={} arap_refusal={} chart_scale={} chart_scale_trials={} ",
        "proposal_snapped_vertices={} proposal_snap_residual_cells={} interior_vertices[{}] previous_refusals=[{}] ",
        "offset_normal_law=SOURCE_VERTEX_ANGLE_WEIGHTED_NORMAL_V1 "),
        shown(&stretch.worst_band_squared_upper,9)?,shown(&stretch.budget,6)?,stretch.measured,name,law,
        band(hinge_band)?,band(arap_band)?,arap_refusal.as_deref().unwrap_or("none"),accepted.scale,accepted.trial,
        accepted.moved,shown(&accepted.residual,6)?,classes.labels,prior);
    Ok(Chart {
        nodes: accepted.nodes,
        chart_scale: accepted.scale,
        admission: Admission {
            planar_metric: true,
            certificate: "DevelopableUnfoldCertificateV1".into(),
            planarity: Some("DEVELOPABLE_UNFOLDED".into()),
            stretch: Some(accepted.stretch),
            boundary_overlaps: 0,
            width: None,
        },
        notes: SurfaceNotes {
            head: [
                "DEVELOPABLE_LIFT_ONTO_UNFOLDED_SOURCE_TRIANGLES".into(),
                text,
            ],
            ..Default::default()
        },
    })
}

fn mesh(
    scope: &Scope,
    snapshot: &SnapshotFacts,
    identity: &Identity,
    source: &grid::Resolved,
    triangles: &[Triangle],
    policy: &Policy,
    trace: &str,
) -> Result<Mesh> {
    let exp = source.facts.exponent;
    let source_scale = 1i64
        .checked_shl(exp)
        .filter(|v| *v > 0)
        .ok_or_else(|| Decline::Unsupported("DEVELOPABLE_SOURCE_SCALE_RANGE".into()))?;
    let positions = scope
        .ids
        .iter()
        .cloned()
        .zip(
            source
                .snapped
                .iter()
                .map(|p| p.clone().map(|n| grid::scaled_rational(n, -(exp as i32)))),
        )
        .collect();
    let mut triangles: Vec<_> = triangles
        .iter()
        .filter(|t| {
            scope
                .input
                .faces
                .binary_search_by(|f| f.key.cmp(&t.1))
                .is_ok()
        })
        .cloned()
        .collect();
    triangles.sort_by(|a, b| a.0.cmp(&b.0));
    let in_domain: BTreeSet<_> = snapshot
        .uses
        .iter()
        .filter(|u| u.patch_domain_id == identity.patch_domain_id)
        .map(|u| &u.chain_id)
        .collect();
    let straight = snapshot
        .chains
        .iter()
        .filter(|c| !c.closed && c.vertices.len() >= 3 && in_domain.contains(&c.chain_id))
        .map(|c| c.vertices.clone())
        .collect::<BTreeSet<_>>()
        .into_iter()
        .collect();
    Ok(Mesh {
        positions,
        triangles,
        straight,
        source_scale,
        budget: policy.stretch_budget.clone(),
        previous_refusals: vec![trace.into()],
    })
}

pub(super) struct Input<'a> {
    pub identity: &'a Identity,
    pub snapshot: &'a SnapshotFacts,
    pub scope: &'a Scope,
    pub source: &'a grid::Resolved,
    pub triangles: &'a [Triangle],
    pub policy: &'a Policy,
}

impl Input<'_> {
    pub fn resolve(&self, trace: &str, near_detail: &str) -> Result<Metric> {
        let policy = self.policy;
        if policy.stretch_budget.signum() <= 0 || policy.stretch_budget > half() {
            let x = &policy.stretch_budget;
            let value = if x.is_integer() {
                x.numerator().to_string()
            } else {
                format!("{}/{}", x.numerator(), x.denominator())
            };
            return Err(unavailable(format!(
                "the developable stretch budget {value} must lie in (0, 1/2]"
            )));
        }
        let data = mesh(
            self.scope,
            self.snapshot,
            self.identity,
            self.source,
            self.triangles,
            policy,
            trace,
        )?;
        let development = self.chart(data).map_err(|error| match error {
            MetricFailure::Refused { outcome, detail } => refused(
                &outcome,
                format!("{detail} [after near-planar {trace}: {near_detail:.240}]"),
            ),
            other => other,
        })?;
        self.finish(development)
    }

    fn chart(&self, mut data: Mesh) -> Result<Development> {
        let (outcome, detail) = match build(&data) {
            Ok(chart) => return Ok(Development::Whole(data, chart)),
            Err(MetricFailure::Refused { outcome, detail })
                if self.policy.reach_cap.is_some()
                    && !self.policy.selected_chain_use_ids.is_empty()
                    && matches!(
                        outcome.as_str(),
                        "DEVELOPABLE_STRETCH_BUDGET_EXCEEDED"
                            | "DEVELOPABLE_CHART_SELF_OVERLAP"
                            | "DEVELOPABLE_CHART_TRIANGLE_FLIPPED"
                            | "DEVELOPABLE_SUPPORT_NOT_A_DISK"
                            | "PERIODIC_CUT_REQUIRED"
                    ) =>
            {
                (outcome, detail)
            }
            Err(e) => return Err(e),
        };
        data.previous_refusals.push(outcome.clone());
        if outcome == "PERIODIC_CUT_REQUIRED" {
            // A failed optional proposal must still allow the regular periodic cut.
            match window::try_whole(&data) {
                Ok(Some(chart)) => return Ok(Development::Whole(data, chart)),
                Ok(None) => {}
                Err(MetricFailure::Refused { outcome, .. }) => data.previous_refusals.push(outcome),
                Err(MetricFailure::Declined(Decline::Unsupported(reason))) => {
                    data.previous_refusals.push(reason)
                }
                Err(e) => return Err(e),
            }
        }
        match band::build(self.identity, self.snapshot, self.policy, &data) {
            Ok(Some(band)) => Ok(Development::Band(band)),
            Ok(None) => Err(refused(&outcome, detail)),
            Err(MetricFailure::Refused {
                outcome: final_name,
                detail: reason,
            }) => Err(refused(
                &final_name,
                format!("{reason} [after the whole-patch unfolding {outcome}: {detail:.240}]"),
            )),
            Err(e) => Err(e),
        }
    }

    fn finish(&self, development: Development) -> Result<Metric> {
        let (mesh, chart) = match &development {
            Development::Whole(mesh, chart) => (mesh, chart),
            Development::Band(banded) => (&banded.mesh, &banded.chart),
        };
        let scale = chart.chart_scale;
        let unit = Rat::reduced(IBig::ONE, UBig::from(scale as u64));
        let square = unit.mul(&unit);
        let inverse = Rat::from_i64(scale).mul(&Rat::from_i64(scale));
        let base_scale = chart_scale(
            &[square.clone(), Rat::zero(), square.clone()],
            self.source.facts.exponent,
        )?;
        let frame = Frame {
            kind: FRAME_KIND.into(),
            chart_orientation: "COORDINATE_CCW_MATCHES_OWNER_PATCH".into(),
            origin: std::array::from_fn(|_| Rat::zero()),
            basis_a: [unit.clone(), Rat::zero(), Rat::zero()],
            basis_b: [Rat::zero(), unit, Rat::zero()],
            gram: expand([square.clone(), Rat::zero(), square]),
            inverse_gram: expand([inverse.clone(), Rat::zero(), inverse]),
            plane_normal: None,
            source_normal: Some(self.scope.source_normal),
            lattice_scale: None,
            coordinates: chart
                .nodes
                .iter()
                .map(|(id, p)| (id.clone(), p[0].clone(), p[1].clone()))
                .collect(),
        };
        let mut metric = Metric {
            metric_id: metric_id(self.identity, &self.scope.ids),
            base_scale,
            frame,
            grid: Grid {
                window_step: Some(Rat::reduced(
                    IBig::ONE,
                    UBig::from(mesh.source_scale as u64),
                )),
                snap_notes: source::snap_notes(&self.source.facts),
            },
            admission: chart.admission.clone(),
            band: None,
            chart_ends: Vec::new(),
            chart_cycles: BTreeMap::new(),
            band_is_reach_limited: false,
            band_reach_cap: None,
            recipe: None,
            lift_refusal: None,
            opposed: Vec::new(),
        };
        match development {
            Development::Whole(mesh, chart) => {
                surface::attach(&mut metric, &mesh, chart, &BTreeMap::new(), self.scope)?
            }
            Development::Band(band) => {
                metric.admission.certificate = "DevelopableBandChartCertificateV1".into();
                metric.metric_id = band.metric_id;
                metric.band = Some(band.band);
                metric.chart_ends = band.chart_ends;
                metric.chart_cycles = band.chart_cycles;
                metric.band_is_reach_limited = band.band_is_reach_limited;
                metric.band_reach_cap = self.policy.reach_cap.clone();
                surface::attach(
                    &mut metric,
                    &band.mesh,
                    band.chart,
                    &band.source_of,
                    self.scope,
                )?;
            }
        }
        Ok(metric)
    }
}
