//! Owner-scoped source grid and metric. All face and vertex ranks are Python's sorted id ranks.
use crate::Decline;
use cftuv_core::{
    num::{isqrt, magnitude, IBig, UBig},
    pyfloat::rat_to_f64,
    rat::Rat,
};
use cftuv_frame::{affine, embed, grid, model::FaceIn, Input, Reason};
use cftuv_prepared::{Admission, Frame, Grid, Identity, SnapshotFacts};
use sha2::{Digest, Sha256};
use std::collections::{BTreeMap, BTreeSet};

mod arap;
mod band;
mod exact;
mod lift;
mod near;
mod projection;
mod source;
mod unfold;
pub(super) use lift::Recipe;
#[cfg(test)]
mod tests;

pub type Triangle = (String, String, [String; 3]);
const FRAME_KIND: &str = "RationalAffinePlanarMetricV2";

/// A declined port has no opinion. A refused export is the host's final named outcome for the domain.
#[derive(Debug, PartialEq, Eq)]
pub enum MetricFailure {
    Refused { outcome: String, detail: String },
    Declined(Decline),
}

impl From<Decline> for MetricFailure {
    fn from(value: Decline) -> Self {
        Self::Declined(value)
    }
}

type Result<T> = std::result::Result<T, MetricFailure>;

fn refused(outcome: &str, detail: impl Into<String>) -> MetricFailure {
    MetricFailure::Refused {
        outcome: outcome.into(),
        detail: detail.into(),
    }
}

fn unavailable(detail: impl Into<String>) -> MetricFailure {
    refused("ENVELOPE_DEBUG_EXACT_PLANAR_FRAME_UNAVAILABLE", detail)
}

fn frame_failure(reason: cftuv_frame::Decline) -> MetricFailure {
    match reason.reason {
        Reason::Frame => unavailable(reason.detail),
        Reason::Shape => Decline::Input(reason.to_string()).into(),
        _ => Decline::Unsupported(reason.to_string()).into(),
    }
}

pub struct Metric {
    pub metric_id: String,
    pub base_scale: i64,
    pub frame: Frame,
    pub grid: Grid,
    pub admission: Admission,
    pub band: Option<cftuv_domain_topology::Band>,
    pub chart_ends: Vec<[String; 4]>,
    pub chart_cycles: BTreeMap<String, Vec<String>>,
    pub band_is_reach_limited: bool,
    pub band_reach_cap: Option<Rat>,
    pub(super) recipe: Option<Recipe>,
    pub opposed: Vec<cftuv_prepared::OpposedTriangle>,
    pub(super) lift_refusal: Option<cftuv_prepared::SurfaceLift>,
}

impl Metric {
    pub fn surface(&self, scale: i64) -> Option<cftuv_prepared::SurfaceLift> {
        self.recipe
            .as_ref()
            .map(|r| r.surface(scale))
            .or_else(|| self.lift_refusal.clone())
    }
}

struct Scope {
    ids: Vec<String>,
    section_normals: BTreeMap<String, [f64; 3]>,
    source_normal: [f64; 3],
    input: Input,
}

fn ranks<'a>(
    ids: impl IntoIterator<Item = &'a String>,
) -> Result<(Vec<String>, BTreeMap<&'a str, u32>)> {
    let unique: BTreeSet<_> = ids.into_iter().map(String::as_str).collect();
    let mut names = Vec::with_capacity(unique.len());
    let mut ranks = BTreeMap::new();
    for name in unique {
        let rank =
            u32::try_from(names.len()).map_err(|_| Decline::Input("SOURCE_RANK_RANGE".into()))?;
        names.push(name.to_owned());
        ranks.insert(name, rank);
    }
    Ok((names, ranks))
}

fn source_scope(identity: &Identity, snapshot: &SnapshotFacts) -> Result<Scope> {
    let mut owner: Vec<_> = snapshot
        .faces
        .iter()
        .filter(|(face, _)| face.patch_id == identity.owner_patch_id)
        .collect();
    owner.sort_unstable_by_key(|(face, _)| &face.face_id);
    let (ids, vertices) = ranks(owner.iter().flat_map(|(face, _)| &face.vertex_cycle))?;
    let missing =
        || unavailable("exact affine metric requires at least three total source vertices");
    if ids.len() < 3 {
        return Err(missing());
    }
    let sources: BTreeMap<_, _> = snapshot
        .vertices
        .iter()
        .filter_map(|(name, point)| point.map(|p| (name, p)))
        .collect();
    let positions = ids
        .iter()
        .map(|id| sources.get(id).copied().ok_or_else(missing))
        .collect::<Result<_>>()?;
    let (edge_names, edges) = ranks(owner.iter().flat_map(|(face, _)| &face.edge_cycle))?;
    let source_normal = owner[0].1;
    let mut faces = Vec::with_capacity(owner.len());
    for (face, _) in owner {
        if face.vertex_cycle.len() < 3 || face.edge_cycle.len() != face.vertex_cycle.len() {
            return Err(Decline::Input(format!("SOURCE_FACE_CYCLE: {}", face.face_id)).into());
        }
        faces.push(FaceIn {
            key: face.face_id.clone(),
            vertices: face
                .vertex_cycle
                .iter()
                .map(|v| vertices[v.as_str()])
                .collect(),
            edges: face.edge_cycle.iter().map(|e| edges[e.as_str()]).collect(),
        });
    }
    Ok(Scope {
        ids,
        section_normals: BTreeMap::new(),
        source_normal,
        input: Input {
            positions,
            faces,
            edge_names,
            snaps_source: true,
        },
    })
}

fn metric_id(identity: &Identity, ids: &[String]) -> String {
    let mut hash = Sha256::new();
    hash.update(b"reference-metric");
    for part in [
        &identity.source_revision,
        &identity.patch_domain_id,
        &ids[0],
    ]
    .into_iter()
    .chain(ids)
    {
        hash.update([31]);
        hash.update(part.as_bytes());
    }
    format!("reference-metric:{:.24}", format!("{:x}", hash.finalize()))
}

fn expand([x, y, z]: [Rat; 3]) -> [Rat; 4] {
    [x, y.clone(), y, z]
}

fn chart_scale(gram: &[Rat; 3], exponent: u32) -> Result<i64> {
    let y = if gram[1].signum() < 0 {
        gram[1].neg()
    } else {
        gram[1].clone()
    };
    let squared = gram[0].add(&y).add(&y).add(&gram[2]);
    if squared.signum() <= 0 {
        return Err(unavailable("матрица Грама не положительно определена"));
    }
    let d = squared.denominator();
    // Upper, including the extra unit for a perfect square, is source_grid.chart_grid_for.
    let lower = (isqrt(&(magnitude(squared.numerator()) * d)) + UBig::ONE) << exponent as usize;
    let mut scale = 1_i64;
    let mut available = d.clone();
    while available < lower {
        scale = scale
            .checked_mul(2)
            .ok_or_else(|| Decline::Unsupported("CHART_SCALE_RANGE".into()))?;
        available <<= 1usize;
    }
    Ok(scale)
}

fn binary64(x: &Rat) -> Result<f64> {
    rat_to_f64(x).map_err(|_| Decline::Unsupported("FRAME_BINARY64_RANGE".into()).into())
}

fn plane_normal(a: &[Rat; 3], b: &[Rat; 3], sign: i8) -> Result<[f64; 3]> {
    let axis = |i: usize, j: usize| {
        let n = a[i].mul(&b[j]).sub(&a[j].mul(&b[i]));
        if sign < 0 {
            n.neg()
        } else {
            n
        }
    };
    let n = [axis(1, 2), axis(2, 0), axis(0, 1)];
    let length = binary64(&n.iter().fold(Rat::zero(), |s, t| s.add(&t.mul(t))))?.sqrt();
    if length == 0.0 {
        return Err(unavailable("the plane basis of the domain is degenerate"));
    }
    Ok([
        binary64(&n[0])? / length,
        binary64(&n[1])? / length,
        binary64(&n[2])? / length,
    ])
}

fn planar(
    identity: &Identity,
    scope: &Scope,
    affine: affine::Affine,
    exponent: u32,
    admission: Admission,
) -> Result<Metric> {
    let metric_id = metric_id(identity, &scope.ids);
    let base_scale = chart_scale(&affine.gram, exponent)?;
    let positive = affine.orientation_sign > 0;
    let frame = Frame {
        kind: FRAME_KIND.into(),
        chart_orientation: if positive {
            "COORDINATE_CCW_MATCHES_OWNER_PATCH"
        } else {
            "COORDINATE_CW_MATCHES_OWNER_PATCH"
        }
        .into(),
        plane_normal: Some(plane_normal(
            &affine.basis_a,
            &affine.basis_b,
            affine.orientation_sign,
        )?),
        source_normal: Some(scope.source_normal),
        origin: affine.origin,
        basis_a: affine.basis_a,
        basis_b: affine.basis_b,
        gram: expand(affine.gram),
        inverse_gram: expand(affine.inverse),
        lattice_scale: None,
        coordinates: scope
            .ids
            .iter()
            .cloned()
            .zip(affine.coordinates)
            .map(|(id, [u, v])| (id, u, v))
            .collect(),
    };
    let grid = Grid {
        window_step: Some(Rat::reduced(IBig::ONE, UBig::ONE << exponent as usize)),
        snap_notes: Vec::new(),
    };
    Ok(Metric {
        metric_id,
        base_scale,
        frame,
        grid,
        admission,
        band: None,
        chart_ends: Vec::new(),
        chart_cycles: BTreeMap::new(),
        band_is_reach_limited: false,
        band_reach_cap: None,
        recipe: None,
        opposed: Vec::new(),
        lift_refusal: None,
    })
}

pub fn resolve(
    identity: &Identity,
    snapshot: &SnapshotFacts,
    triangles: &[Triangle],
) -> Result<Metric> {
    resolve_with_law(identity, snapshot, triangles, ScaleLaw::FirstAngleRestoring)
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum ScaleLaw {
    #[default]
    FirstAngleRestoring,
    PlanePreserving,
}

#[derive(Debug, Clone)]
pub struct Policy {
    pub scale_law: ScaleLaw,
    pub stretch_budget: Rat,
    pub reach_cap: Option<Rat>,
    pub selected_chain_use_ids: BTreeSet<String>,
    pub tightened_after: Option<(Rat, String)>,
}

impl Default for Policy {
    fn default() -> Self {
        Self {
            scale_law: ScaleLaw::default(),
            stretch_budget: Rat::reduced(IBig::ONE, 5u32.into()),
            reach_cap: None,
            selected_chain_use_ids: BTreeSet::new(),
            tightened_after: None,
        }
    }
}

pub fn resolve_with_law(
    identity: &Identity,
    snapshot: &SnapshotFacts,
    triangles: &[Triangle],
    law: ScaleLaw,
) -> Result<Metric> {
    resolve_policy(
        identity,
        snapshot,
        triangles,
        &Policy {
            scale_law: law,
            ..Default::default()
        },
    )
}

pub fn resolve_policy(
    identity: &Identity,
    snapshot: &SnapshotFacts,
    triangles: &[Triangle],
    policy: &Policy,
) -> Result<Metric> {
    resolve_sections(identity, snapshot, triangles, policy, BTreeMap::new())
}

pub(super) fn resolve_sections(
    identity: &Identity,
    snapshot: &SnapshotFacts,
    triangles: &[Triangle],
    policy: &Policy,
    section_normals: BTreeMap<String, [f64; 3]>,
) -> Result<Metric> {
    let mut scope = source_scope(identity, snapshot)?;
    scope.section_normals = section_normals;
    let input = &scope.input;
    let mut search = grid::Search::default();
    let mut source = grid::resolve_recorded(&input.positions, &input.faces, &mut search)
        .map_err(|e| source::grid_failure(e, search))?;
    if policy.scale_law == ScaleLaw::PlanePreserving {
        source.preserve_plane(&input.faces);
    }
    source::check(&scope, &source)?;
    let unfold = unfold::Input {
        identity,
        snapshot,
        scope: &scope,
        source: &source,
        triangles,
        policy,
    };
    let normal = match affine::plane_normal(&source.snapped, &input.faces) {
        Ok(n) => n,
        Err(e) if e.reason == Reason::Plane => {
            return unfold.resolve(
                "PATCH_PLANE_NORMAL_UNDEFINED",
                "patch polygons do not define a non-zero plane normal",
            )
        }
        Err(e) => return Err(frame_failure(e)),
    };
    if !affine::is_exact_plane(&source.snapped, &normal) {
        return match near::project(identity, &scope, &source, &normal, triangles) {
            Err(MetricFailure::Refused { outcome, detail })
                if matches!(
                    outcome.as_str(),
                    "NEAR_PLANAR_WIDTH_DISTORTION_BUDGET_EXCEEDED"
                        | "NEAR_PLANAR_SOURCE_TRIANGLE_FOLDED"
                ) || outcome.starts_with("NEAR_PLANAR_PROJECTION_") =>
            {
                unfold.resolve(&outcome, &detail)
            }
            result => result,
        };
    }
    let affine = affine::frame(&source.snapped, source.facts.exponent, &input.faces)
        .map_err(frame_failure)?;
    let admission = Admission {
        planar_metric: true,
        certificate: "ExactSourcePlaneCertificateV1".into(),
        planarity: Some("PLANAR_EXACT".into()),
        stretch: None,
        boundary_overlaps: 0,
        width: None,
    };
    let mut metric = planar(identity, &scope, affine, source.facts.exponent, admission)?;
    metric.grid.snap_notes = source::snap_notes(&source.facts);
    if policy.reach_cap.is_some() && !policy.selected_chain_use_ids.is_empty() {
        source::preserve_hosts(&mut metric, &scope.input.positions, snapshot)?;
    }
    Ok(metric)
}
