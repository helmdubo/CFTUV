//! A sample keeps each domain's exact origin. Rebasing always starts from that origin.
use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;

use super::{assemble, parse_view, rebase, FrameBuffers, Law, Layout, ParsedView, Point, Reports, Uv, WeldReport, WELD_LOCATION_PREFIX};
use cftuv_tick::{buffers::MATERIALIZED_OUTCOME, DomainTickBuffers};

#[path = "bevel.rs"]
mod bevel;

pub type FrameInput = (i64, String, Arc<DomainTickBuffers>);

/// Reports belong to one exact sample. Geometry and local mappings stay in the model itself.
#[derive(Clone, Debug)]
pub struct MeshReceipt {
    /// Only Both. Inserted rail vertices, refused splits and miter fallbacks.
    pub bevel: Option<[usize; 3]>,
    pub weld: WeldReport,
    pub reports: Reports,
    pub folds: usize,
    pub placed: usize,
    pub unplaced: usize,
    pub revision: String,
    pub topology_law: String,
    pub skipped: Vec<(i64, String, String, String)>,
    /// Only affected patches: missing source normal, flipped face count.
    pub warnings: Vec<(i64, bool, i64)>,
}

#[derive(Clone, Debug)]
pub struct FrameDomain {
    pub patch_id: i64,
    pub domain_id: String,
    pub vertices: Vec<usize>,
    pub loop_start: usize,
    pub loop_count: usize,
    pub token: String,
    /// Domain ordinals in this sample, in weld order.
    pub partners: Vec<usize>,
    pub wall_splits: Vec<(usize, usize, usize, f64)>,
    pub refs: Arc<[String]>,
    pub origin: Arc<DomainTickBuffers>,
    /// Width of origin, even when the sample has moved.
    pub alpha: f64,
    pub normal_alpha: f64,
}

#[derive(Clone, Debug)]
pub struct FrameSample {
    pub receipt: Option<Arc<MeshReceipt>>,
    pub alpha: f64,
    pub positions: Vec<Point>,
    pub uvs: Vec<Uv>,
    pub layout: Arc<Layout>,
    pub face_owner: Vec<i32>,
    pub domains: Vec<FrameDomain>,
    /// (domain ordinal, local vertex, partner ordinal, partner local vertex).
    pub means: Vec<(usize, usize, usize, usize)>,
}

impl FrameSample {
    pub(crate) fn with_bevel(inputs: &[FrameInput], boundary: &[usize], alpha: f64, offset: f64, law: &Law, full: bool) -> Result<Self, String> {
        let rows = sources(None, inputs, alpha)?;
        assemble_views(&rows, alpha, offset, law, full.then_some(inputs), Some(boundary))
    }

    pub fn frame_buffers(&self) -> FrameBuffers {
        FrameBuffers {
            positions: self.positions.as_flattened().iter().map(|x| *x as f32).collect(),
            uvs: self.uvs.as_flattened().iter().map(|x| *x as f32).collect(),
            face_owner: self.face_owner.clone(),
            layout: self.layout.clone(),
        }
    }
}

#[derive(Clone, Copy)]
pub(super) struct Source<'a> {
    pub patch_id: i64,
    pub domain_id: &'a str,
    pub origin: &'a Arc<DomainTickBuffers>,
    pub alpha: f64,
    pub normal_alpha: f64,
    pub fresh: bool,
}

impl<'a> Source<'a> {
    pub fn view(&self, target: f64) -> Result<ParsedView<'a>, String> {
        let bytes = self.origin.view.as_deref().ok_or("INCREMENTAL_REBASE_NO_VIEW")?;
        let mut view = parse_view(bytes)?;
        if view.patch_id != self.patch_id {
            return Err("INPUT:TICK_PATCH_MISMATCH".into());
        }
        if view.faces.iter().map(Vec::len).sum::<usize>() != view.uvs.len() {
            return Err("INCREMENTAL_REBASE_SHAPE_MISMATCH".into());
        }
        if view.owners.iter().any(|v| i32::try_from(*v).is_err()) || i32::try_from(self.patch_id).is_err() {
            return Err("a Blender face attribute is outside int32".into());
        }
        if !self.fresh && target != self.alpha {
            let cert = self.origin.certificate.as_ref()
                .filter(|c| c.markers.is_empty() && c.vertex_count > 0)
                .ok_or("INCREMENTAL_REBASE_NO_CERTIFICATE")?;
            if cert.vertex_count != view.positions.len() as i64 || cert.loop_count != view.uvs.len() as i64 {
                return Err("INCREMENTAL_REBASE_SHAPE_MISMATCH".into());
            }
            rebase(&mut view, &cert.position_slopes, &cert.loop_slopes, self.alpha, target)?;
        }
        Ok(view)
    }
}

pub(super) fn source_refs<'a>(view: &'a ParsedView<'a>) -> impl Iterator<Item = &'a str> + 'a {
    view.refs.iter().filter_map(move |&index| {
        let text = view.texts[index.checked_sub(1)? as usize];
        text.starts_with(WELD_LOCATION_PREFIX).then_some(text)
    })
}

impl FrameDomain {
    pub(super) fn update_origin(&mut self, row: Source<'_>, view: &ParsedView<'_>) {
        if self.token != view.token {
            self.refs = source_refs(view).map(str::to_owned).collect();
            self.token = view.token.to_owned();
        }
        self.origin = row.origin.clone();
        self.alpha = row.alpha;
        self.normal_alpha = row.normal_alpha;
    }
}

/// Merge fresh outcomes including refusals. A refusal removes its prior geometry and can be reversed on the next step.
/// The session keeps all outcomes and diagnostics independently of this list of materialized domains.
pub(super) fn sources<'a>(base: Option<&'a FrameSample>, inputs: &'a [FrameInput], alpha: f64) -> Result<Vec<Source<'a>>, String> {
    if !alpha.is_finite() || alpha <= 0.0 {
        return Err("INCREMENTAL_REBASE_ALPHA_NOT_POSITIVE_FINITE".into());
    }
    let mut rows = BTreeMap::new();
    if let Some(base) = base {
        for old in &base.domains {
            rows.insert((old.patch_id, old.domain_id.as_str()), Source {
                patch_id: old.patch_id, domain_id: &old.domain_id, origin: &old.origin,
                alpha: old.alpha, normal_alpha: old.normal_alpha, fresh: false,
            });
        }
    }
    for (patch, domain, origin) in inputs {
        let key = (*patch, domain.as_str());
        let new = Source { patch_id: *patch, domain_id: domain, origin, alpha, normal_alpha: alpha, fresh: true };
        if rows.insert(key, new).is_some_and(|existing| existing.fresh) {
            return Err(format!("FRAME_DUPLICATE_DOMAIN: {patch} {domain}"));
        }
        if origin.view.is_some() != (origin.outcome == MATERIALIZED_OUTCOME) {
            return Err(format!("INCREMENTAL_COMPOSITE_NO_VIEW: {patch} {domain} {}", origin.outcome));
        }
    }
    Ok(rows.into_values().filter(|row| row.origin.outcome == MATERIALIZED_OUTCOME).collect())
}

pub(super) fn assemble_rows(rows: &[Source<'_>], alpha: f64, offset: f64, law: &Law, product: Option<&[FrameInput]>) -> Result<FrameSample, String> {
    assemble_views(rows, alpha, offset, law, product, None)
}

fn assemble_views(rows: &[Source<'_>], alpha: f64, offset: f64, law: &Law, product: Option<&[FrameInput]>, boundary: Option<&[usize]>) -> Result<FrameSample, String> {
    let views = rows.iter().map(|r| r.view(alpha)).collect::<Result<Vec<_>, _>>()?;
    let patches: Vec<_> = rows.iter().map(|r| r.patch_id).collect();
    let mut mesh = assemble(&views, &patches, offset, law, product.is_some())?;
    let bevel = if let Some(boundary) = boundary {
        let copy = views.last().ok_or("INPUT:BEVEL_COPY_MISSING")?;
        Some(bevel::split(&mut mesh, &patches, copy, boundary, offset, law)?)
    } else {
        None
    };
    let layout = Arc::new(mesh.layout());
    let mut partners = vec![Vec::new(); rows.len()];
    for (owner, other) in mesh.weld.partners {
        partners[owner].push(other);
    }
    let mut cursor = 0;
    let mut domains = Vec::with_capacity(rows.len());
    for (i, (row, view)) in rows.iter().zip(&views).enumerate() {
        domains.push(FrameDomain {
            patch_id: row.patch_id, domain_id: row.domain_id.to_owned(),
            vertices: std::mem::take(&mut mesh.weld.index[i]), loop_start: cursor, loop_count: mesh.loop_counts[i],
            token: view.token.to_owned(), partners: std::mem::take(&mut partners[i]),
            wall_splits: std::mem::take(&mut mesh.wall_splits[i]),
            refs: source_refs(view).map(str::to_owned).collect(),
            origin: row.origin.clone(), alpha: row.alpha, normal_alpha: row.normal_alpha,
        });
        cursor += mesh.loop_counts[i];
    }
    let receipt = if let Some(inputs) = product {
        let mut skipped = inputs.iter().filter(|(_, _, result)| result.outcome != MATERIALIZED_OUTCOME)
            .map(|(patch, id, result)| (*patch, id.clone(), result.outcome.clone(), result.detail.clone())).collect::<Vec<_>>();
        skipped.sort_unstable();
        let mut laws = BTreeSet::new();
        let mut warnings = Vec::new();
        for row in rows {
            let result = row.origin;
            if !result.decal_topology_law.is_empty() {
                laws.insert(result.decal_topology_law.as_str());
            }
            let missing = result.source_normal.is_none_or(|normal| normal == [0.; 3]);
            let flipped = result.counters.iter().rev().find(|(name, _)| name == "MATERIALIZE_TRIANGLES_FLIPPED_VS_SOURCE")
                .map_or(0, |(_, count)| *count);
            if missing || flipped != 0 {
                warnings.push((row.patch_id, missing, flipped));
            }
        }
        let revision = views.iter().map(|v| v.texts[v.revision]).find(|s| !s.is_empty()).unwrap_or_default().to_owned();
        Some(Arc::new(MeshReceipt {
            weld: mesh.weld.report, reports: mesh.reports.ok_or("FRAME_REPORTS_MISSING")?, folds: mesh.folds,
            placed: domains.iter().map(|d| d.wall_splits.len()).sum::<usize>() - bevel.map_or(0, |stats| stats[0]), unplaced: mesh.unplaced,
            bevel,
            revision, topology_law: laws.into_iter().collect::<Vec<_>>().join(","), skipped, warnings,
        }))
    } else {
        None
    };
    Ok(FrameSample {
        receipt, alpha, positions: mesh.weld.positions, uvs: mesh.uvs, layout, domains,
        face_owner: mesh.face_owner.into_iter().map(|id| id as i32).collect(), means: mesh.weld.means,
    })
}

pub fn assemble_sample(inputs: &[FrameInput], alpha: f64, offset: f64, law: &Law) -> Result<FrameSample, String> {
    let rows = sources(None, inputs, alpha)?;
    assemble_rows(&rows, alpha, offset, law, None)
}

/// Cold and COMMIT include all failures, even fixed ones that were not evaluated again.
pub fn assemble_product(inputs: &[FrameInput], alpha: f64, offset: f64, law: &Law) -> Result<FrameSample, String> {
    let rows = sources(None, inputs, alpha)?;
    assemble_rows(&rows, alpha, offset, law, Some(inputs))
}
