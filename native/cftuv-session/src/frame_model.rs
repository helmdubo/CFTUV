//! Affine preview and coherent drag over a welded frame. The exact origins remain immutable.
//! An EngineSession keeps the trust ledger and finite differences within its own generation.

use std::sync::Arc;

use crate::frame_mesh::{FrameSample, Point, Uv};
use columns::{Law, Reason};

mod coherent;
pub mod columns;
mod rows;
mod trust;
pub use trust::{Deviation, TrustLedger};

const LAW: Law = Law { readmit_reach: 0.10, reach_ratio: 0.06, error_limit: 1e-4, error_safety: 1.5, weld_tolerance: 1e-9 };

const MODELLED: &str = "MODELLED";
const APPROXIMATE: &str = "PREVIEW_DEVELOPABLE_FROZEN_NORMAL_V1";
const NO_MODEL: &str = "PREVIEW_NO_MODELLED_DOMAIN";
const QUARANTINED: &str = "PREVIEW_DOMAIN_QUARANTINED_AFTER_REFUTATION";
const ABANDONED: &str = "PREVIEW_DOMAIN_ABANDONED_AFTER_REFUTATIONS";
const INVALID_ALPHA: &str = "PREVIEW_ALPHA_NOT_POSITIVE_FINITE";

#[derive(Debug)]
pub struct ModelRow {
    pub reason: String,
    pub modelled: bool,
    pub approximate: bool,
    pub low: f64,
    pub high: f64,
    pub quarantined: bool,
    pub reach: Option<f64>,
    shadow_low: f64,
    shadow_high: f64,
}

#[derive(Debug, Default)]
pub struct PreviewFrame {
    pub positions: Vec<f32>,
    pub uvs: Vec<f32>,
    pub live: usize,
    pub held: Vec<(i64, String)>,
    pub refusal: String,
    pub approximate: usize,
    pub extrapolated: usize,
    pub estimated: usize,
    pub reasons: Vec<(String, usize)>,
    pub clamped: usize,
}

#[derive(Debug)]
pub struct PreviewModel {
    pub base: Arc<FrameSample>,
    pub rows: Vec<ModelRow>,
    a1: Vec<f64>,
    e1: Vec<f64>,
    vlow: Vec<f64>,
    vhigh: Vec<f64>,
    vertex_quarantined: Vec<bool>,
    coherent: coherent::Slopes,
}

fn valid(alpha: f64) -> bool {
    alpha.is_finite() && alpha > 0.0
}

fn shifted<const N: usize>(base: [f64; N], slopes: &[f64], factor: f64) -> [f64; N] {
    std::array::from_fn(|axis| base[axis] + slopes[axis] * factor)
}

impl PreviewModel {
    pub fn build(base: Arc<FrameSample>, offset: f64, ledger: &TrustLedger, prior: Option<&Self>) -> Result<Self, String> {
        let model = Self::for_frame(base, offset, ledger, prior)?;
        if !model.rows.iter().any(|row| row.modelled) {
            return Err(NO_MODEL.into());
        }
        Ok(model)
    }

    pub(crate) fn for_frame(base: Arc<FrameSample>, offset: f64, ledger: &TrustLedger, prior: Option<&Self>) -> Result<Self, String> {
        if !valid(base.alpha) {
            return Err(INVALID_ALPHA.into());
        }
        let (inputs, markers) = rows::inputs(&base, ledger)?;
        let built = columns::build(&inputs, base.positions.len(), base.uvs.as_flattened(), base.alpha, offset, LAW)?;
        let coherent = coherent::Slopes::build(&base, &inputs, &markers, prior)?;
        let rows = built
            .outcomes
            .iter()
            .enumerate()
            .map(|(i, row)| ModelRow {
                reason: rows::name(row.reason, markers[i]).to_owned(),
                modelled: row.modelled,
                approximate: built.approximate[i] && built.any_approximate,
                low: built.dlow[i],
                high: built.dhigh[i],
                quarantined: built.quarantined[i],
                reach: row.reach,
                shadow_low: built.shadow_low[i],
                shadow_high: built.shadow_high[i],
            })
            .collect();
        Ok(Self {
            base,
            rows,
            a1: built.a1,
            e1: built.e1,
            vlow: built.vlow,
            vhigh: built.vhigh,
            vertex_quarantined: built.vertex_quarantined,
            coherent,
        })
    }

    pub fn served_mask(&self, alpha: f64) -> Vec<bool> {
        self.rows.iter().map(|row| row.low < alpha && alpha < row.high && !row.quarantined).collect()
    }

    pub fn held_name(&self, index: usize, alpha: f64) -> &str {
        let row = &self.rows[index];
        if row.reason != MODELLED && row.reason != APPROXIMATE {
            return &row.reason;
        }
        if row.reason == APPROXIMATE {
            if let Some(interval) = &self.base.domains[index].origin.alpha_interval {
                if interval.low < alpha && alpha < interval.high.unwrap_or(f64::INFINITY) {
                    return "PREVIEW_DEVELOPABLE_FROZEN_NORMAL_REACH_END";
                }
            }
        }
        "PARAM_INTERVAL_END"
    }

    fn position(&self, vertex: usize, alpha: f64, shadow: bool) -> Point {
        let base = self.base.positions[vertex];
        if alpha == self.base.alpha {
            return base;
        }
        let live = shadow || (self.vlow[vertex] < alpha && alpha < self.vhigh[vertex] && !self.vertex_quarantined[vertex]);
        shifted(base, &self.a1[3 * vertex..], if live { alpha - self.base.alpha } else { 0.0 })
    }

    fn uv(&self, index: usize, alpha: f64, live: bool) -> Uv {
        let base = self.base.uvs[index];
        if alpha == self.base.alpha {
            return base;
        }
        shifted(base, &self.e1[2 * index..], if live { (alpha - self.base.alpha) / alpha } else { 0.0 })
    }

    /// Double-precision positions and loop UVs for composition. Never use coherent extrapolation for an exact update.
    pub fn positions_and_uvs(&self, alpha: f64) -> (Vec<Point>, Vec<Uv>, Vec<bool>) {
        let live = self.served_mask(alpha);
        let positions = (0..self.base.positions.len()).map(|vertex| self.position(vertex, alpha, false)).collect();
        let mut uvs = Vec::with_capacity(self.base.uvs.len());
        for (domain, &moves) in self.base.domains.iter().zip(&live) {
            uvs.extend((domain.loop_start..domain.loop_start + domain.loop_count).map(|i| self.uv(i, alpha, moves)));
        }
        (positions, uvs, live)
    }

    /// Direct float32 write buffers. The same operations precede the cast as in double-precision composition.
    pub fn evaluate(&self, alpha: f64, coherent: bool) -> PreviewFrame {
        let mut frame = PreviewFrame {
            positions: Vec::with_capacity(3 * self.base.positions.len()),
            uvs: Vec::with_capacity(2 * self.base.uvs.len()),
            ..PreviewFrame::default()
        };
        if !valid(alpha) {
            frame.positions.extend(self.base.positions.as_flattened().iter().map(|&x| x as f32));
            frame.uvs.extend(self.base.uvs.as_flattened().iter().map(|&x| x as f32));
            frame.refusal = INVALID_ALPHA.into();
            return frame;
        }
        let live = self.served_mask(alpha);
        if coherent {
            self.coherent.evaluate(self, alpha, &live, &mut frame);
            return frame;
        }
        for vertex in 0..self.base.positions.len() {
            frame.positions.extend(self.position(vertex, alpha, false).map(|v| v as f32));
        }
        for (number, (domain, &moves)) in self.base.domains.iter().zip(&live).enumerate() {
            if moves {
                frame.live += 1;
                frame.approximate += usize::from(self.rows[number].approximate);
            } else {
                frame.held.push((domain.patch_id, self.held_name(number, alpha).to_owned()));
            }
            for index in domain.loop_start..domain.loop_start + domain.loop_count {
                frame.uvs.extend(self.uv(index, alpha, moves).map(|v| v as f32));
            }
        }
        if !self.rows.iter().any(|row| row.modelled) {
            frame.refusal = NO_MODEL.into();
        } else if frame.live == 0 {
            let all_held = frame.held.iter().all(|(_, name)| matches!(name.as_str(), QUARANTINED | ABANDONED));
            frame.refusal = if all_held { "PREVIEW_ALL_DOMAINS_QUARANTINED" } else { "PREVIEW_ALPHA_OUTSIDE_EVERY_INTERVAL" }.into();
        }
        frame
    }
}

#[cfg(test)]
mod tests;
