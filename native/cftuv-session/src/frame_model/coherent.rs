//! Coherent movement extrapolates available slopes and bounds individual vertices.
//! A finite difference uses just the previous sample with matching structure and no certificate slopes.

use std::collections::{BTreeMap, HashMap};

use super::columns::{np_max, np_min, Row};
use super::{rows, shifted, FrameSample, Point, PreviewFrame, PreviewModel, Uv, NO_MODEL};
use crate::frame_mesh::FrameDomain;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Kind {
    Standing,
    Finite,
    Certificate,
}

#[derive(Debug)]
pub(super) struct Slopes {
    kind: Vec<Kind>,
    positions: Vec<Point>,
    uvs: Vec<Uv>,
    standing: Vec<(i64, String)>,
    cap: Vec<f64>,
    floor: Vec<f64>,
}

impl Slopes {
    pub(super) fn build(base: &FrameSample, rows: &[Row], markers: &[&str], prior: Option<&PreviewModel>) -> Result<Self, String> {
        let vertices = base.positions.len();
        let mut slopes = Self {
            kind: vec![Kind::Standing; rows.len()],
            positions: vec![[0.0; 3]; vertices],
            uvs: vec![[0.0; 2]; base.uvs.len()],
            standing: Vec::new(),
            cap: vec![f64::INFINITY; vertices],
            floor: vec![f64::NEG_INFINITY; vertices],
        };
        if base.layout.face_vertices.len() == base.uvs.len() && base.layout.face_vertices.iter().any(|&v| v < 0 || v as usize >= vertices) {
            return Err("PREVIEW_LOOP_VERTEX_INVALID".into());
        }
        let mut preceding = HashMap::new();
        if let Some(prior) = prior.filter(|prior| prior.base.alpha != base.alpha) {
            for (domain, kind) in prior.base.domains.iter().zip(&prior.coherent.kind) {
                if *kind != Kind::Certificate {
                    preceding.insert((domain.patch_id, &domain.domain_id), (&*prior.base, domain));
                }
            }
        }
        for (i, (domain, row)) in base.domains.iter().zip(rows).enumerate() {
            if row.slopes.is_some() {
                continue;
            }
            if let Some(&(old, before)) = preceding.get(&(domain.patch_id, &domain.domain_id)) {
                if slopes.estimate(base, domain, old, before) {
                    slopes.kind[i] = Kind::Finite;
                    continue;
                }
            }
            slopes.standing.push((domain.patch_id, rows::name(row.reason, markers[i]).into()));
        }
        // Certificates scatter last. The final local occurrence owns a shared position.
        for (i, (domain, row)) in base.domains.iter().zip(rows).enumerate() {
            let (Some(position), Some(products)) = (&row.slopes, &row.uv_slopes) else { continue };
            let cert = domain.origin.certificate.as_ref().expect("checked slopes");
            slopes.kind[i] = Kind::Certificate;
            for (local, &vertex) in domain.vertices.iter().enumerate() {
                slopes.positions[vertex].copy_from_slice(&position[3 * local..3 * local + 3]);
                if cert.vertex_limit_widths.len() == domain.vertices.len() {
                    slopes.cap[vertex] = np_min(slopes.cap[vertex], cert.vertex_limit_widths[local]);
                }
                if cert.vertex_floor_widths.len() == domain.vertices.len() {
                    slopes.floor[vertex] = np_max(slopes.floor[vertex], cert.vertex_floor_widths[local]);
                }
            }
            for local in 0..domain.loop_count {
                let lp = domain.loop_start + local;
                slopes.uvs[lp] = std::array::from_fn(|axis| products[2 * local + axis] - base.uvs[lp][axis]);
            }
        }
        for i in 0..vertices {
            slopes.cap[i] = np_max(slopes.cap[i], base.alpha);
            slopes.floor[i] = np_min(slopes.floor[i], base.alpha);
        }
        Ok(slopes)
    }

    fn estimate(&mut self, base: &FrameSample, domain: &FrameDomain, old: &FrameSample, before: &FrameDomain) -> bool {
        if domain.origin.structure_digest != before.origin.structure_digest
            || domain.vertices.len() != before.vertices.len()
            || domain.loop_count != before.loop_count
        {
            return false;
        }
        let step = base.alpha - old.alpha;
        for (&vertex, &previous) in domain.vertices.iter().zip(&before.vertices) {
            self.positions[vertex] = std::array::from_fn(|axis| (base.positions[vertex][axis] - old.positions[previous][axis]) / step);
        }
        for local in 0..domain.loop_count {
            let lp = domain.loop_start + local;
            self.uvs[lp] = std::array::from_fn(|axis| {
                let value = base.uvs[lp][axis];
                (value * base.alpha - old.uvs[before.loop_start + local][axis] * old.alpha) / step - value
            });
        }
        true
    }

    fn clipped(&self, vertex: usize, alpha: f64) -> Option<f64> {
        let (low, high) = (self.floor[vertex], self.cap[vertex]);
        (high < alpha || low > alpha).then(|| np_max(np_min(alpha, high), low))
    }

    pub(super) fn evaluate(&self, model: &PreviewModel, alpha: f64, live: &[bool], frame: &mut PreviewFrame) {
        let base = &model.base;
        let dt = alpha - base.alpha;
        for (vertex, &position) in base.positions.iter().enumerate() {
            let value = if dt == 0.0 {
                position
            } else {
                let moved = self.clipped(vertex, alpha).map_or(dt, |width| {
                    frame.clamped += 1;
                    width - base.alpha
                });
                shifted(position, &self.positions[vertex], moved)
            };
            frame.positions.extend(value.map(|x| x as f32));
        }
        let face_vertices = &base.layout.face_vertices;
        let has_bounds = frame.clamped != 0 && face_vertices.len() == base.uvs.len();
        for (lp, &uv) in base.uvs.iter().enumerate() {
            let value = if dt == 0.0 {
                uv
            } else if let Some(width) = has_bounds.then(|| self.clipped(face_vertices[lp] as usize, alpha)).flatten() {
                let moved = width - base.alpha;
                let at_limit = shifted(uv, &self.uvs[lp], moved / alpha);
                shifted(at_limit, &uv, (moved - dt) / alpha)
            } else {
                shifted(uv, &self.uvs[lp], dt / alpha)
            };
            frame.uvs.extend(value.map(|x| x as f32));
        }
        frame.held = self.standing.clone();
        frame.live = self.kind.len() - frame.held.len();
        let mut counts = BTreeMap::new();
        for (number, kind) in self.kind.iter().enumerate() {
            match kind {
                Kind::Finite => frame.estimated += 1,
                Kind::Certificate if !live[number] => {
                    frame.extrapolated += 1;
                    *counts.entry(model.held_name(number, alpha)).or_insert(0) += 1;
                }
                _ => {}
            }
        }
        frame.reasons = counts.into_iter().map(|(name, count)| (name.into(), count)).collect();
        if frame.live == 0 {
            frame.refusal = NO_MODEL.into();
        }
    }
}
