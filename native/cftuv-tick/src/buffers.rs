//! TICK_BUFFERS_V1: the bytes of one domain's tick, exactly as `cftuv/envelope_tick_buffers.py::encode_tick_buffers` writes them.
//!
//! Layout (little-endian): `<4sHH` (magic `CFTK`, version, flags); ten texts (`u32` length + UTF-8) in the order of `TEXT_FIELDS`;
//! the domain normal and the source normal (`3 x f64` each, present by flag); counters (`u32` count, then text + `i64`); diagnostics
//! (`u32` count + texts); the alpha interval (by flag); the drag certificate (by flag); the view (`u32` length + VIEW_BYTES_V1 bytes,
//! present when the domain materialized).

use crate::{declined, Declined};

pub const TICK_BUFFERS_VERSION: u16 = 1;
/// The outcome whose answer carries a view (`result.outcome == "MATERIALIZED"` in the Python encoder).
pub const MATERIALIZED_OUTCOME: &str = "MATERIALIZED";
const MAGIC: &[u8; 4] = b"CFTK";
const MATERIALIZED: u16 = 1;
const CERTIFICATE: u16 = 2;
const INTERVAL: u16 = 4;
const NORMAL: u16 = 8;
const SOURCE_NORMAL: u16 = 16;

/// `AlphaIntervalV1` (`materialize/interval.py`).
#[derive(Clone, Debug, PartialEq)]
pub struct AlphaInterval {
    pub status: String,
    pub reason: String,
    pub alpha: f64,
    pub low: f64,
    pub high: Option<f64>,
    pub events: i64,
    pub clip_events: i64,
}

/// `ParametricCertificateV1` (`materialize/parametric.py`) without the exact part (the product never orders it): the slopes as binary64.
#[derive(Clone, Debug, PartialEq)]
pub struct Certificate {
    pub law: String,
    /// The width as an exact fraction, both parts in decimal (Python's `Fraction.numerator` / `.denominator`).
    pub alpha_numerator: String,
    pub alpha_denominator: String,
    /// The lattice scale in decimal (a Python int).
    pub scale: String,
    pub markers: Vec<String>,
    pub detail: String,
    pub vertex_count: i64,
    pub loop_count: i64,
    pub position_slopes: Vec<f64>,
    pub loop_slopes: Vec<f64>,
    pub counters: Vec<(String, i64)>,
    pub approximate: Vec<String>,
    pub approximate_rate: f64,
    pub memo: String,
    pub vertex_limit_widths: Vec<f64>,
    pub vertex_floor_widths: Vec<f64>,
}

/// What a tick answers for one domain: the fields of the lean result (`lean_result`) or of a refusal (`_refusal`).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct DomainTickBuffers {
    pub outcome: String,
    pub detail: String,
    pub step_path: String,
    pub clip_memo: String,
    pub chart_orientation: String,
    pub offset_normal_law: String,
    pub offset_normals_digest: String,
    pub decal_topology_law: String,
    pub structure_digest: String,
    pub uv_policy_id: String,
    pub normal: Option<[f64; 3]>,
    pub source_normal: Option<[f64; 3]>,
    pub counters: Vec<(String, i64)>,
    pub diagnostics: Vec<String>,
    pub alpha_interval: Option<AlphaInterval>,
    pub certificate: Option<Certificate>,
    /// VIEW_BYTES_V1 of the materialized domain; `None` for a refusal.
    pub view: Option<Vec<u8>>,
    /// Full COMMIT only. Transported separately from the stable TICK_BUFFERS_V1 bytes.
    pub commit_records: Option<crate::commit::CommitData>,
}

/// The bytes, and whether a length went past `u32` (the Python encoder refuses it as `TickBuffersUnsupported`).
struct Out(Vec<u8>, bool);

impl Out {
    fn count(&mut self, value: usize) {
        let value = u32::try_from(value).unwrap_or_else(|_| {
            self.1 = true;
            u32::MAX
        });
        self.0.extend_from_slice(&value.to_le_bytes());
    }

    fn text(&mut self, value: &str) {
        self.count(value.len());
        self.0.extend_from_slice(value.as_bytes());
    }

    fn texts(&mut self, values: &[String]) {
        self.count(values.len());
        for value in values {
            self.text(value);
        }
    }

    fn real(&mut self, value: f64) {
        self.0.extend_from_slice(&value.to_le_bytes());
    }

    fn integer(&mut self, value: i64) {
        self.0.extend_from_slice(&value.to_le_bytes());
    }

    fn counters(&mut self, pairs: &[(String, i64)]) {
        self.count(pairs.len());
        for (name, value) in pairs {
            self.text(name);
            self.integer(*value);
        }
    }

    fn reals(&mut self, values: &[f64]) {
        self.count(values.len());
        for value in values {
            self.real(*value);
        }
    }
}

impl DomainTickBuffers {
    /// The TICK_BUFFERS_V1 bytes, or the text of why the Python encoder would refuse this answer (`TickBuffersUnsupported`): a MATERIALIZED
    /// outcome without a view, a view on another outcome (the bytes would not carry it), a length past `u32`.
    pub fn to_bytes(&self) -> Declined<Vec<u8>> {
        let materialized = self.outcome == MATERIALIZED_OUTCOME;
        match (materialized, self.view.is_some()) {
            (true, false) => return declined("a materialized result without view bytes"),
            (false, true) => return declined(format!("a view on the outcome {}", self.outcome)),
            _ => {}
        }
        let flags = (if materialized { MATERIALIZED } else { 0 })
            | (if self.certificate.is_some() { CERTIFICATE } else { 0 })
            | (if self.alpha_interval.is_some() { INTERVAL } else { 0 })
            | (if self.normal.is_some() { NORMAL } else { 0 })
            | (if self.source_normal.is_some() { SOURCE_NORMAL } else { 0 });
        let mut out = Out(Vec::with_capacity(256 + self.view.as_ref().map_or(0, Vec::len)), false);
        out.0.extend_from_slice(MAGIC);
        out.0.extend_from_slice(&TICK_BUFFERS_VERSION.to_le_bytes());
        out.0.extend_from_slice(&flags.to_le_bytes());
        for text in [
            &self.outcome,
            &self.detail,
            &self.step_path,
            &self.clip_memo,
            &self.chart_orientation,
            &self.offset_normal_law,
            &self.offset_normals_digest,
            &self.decal_topology_law,
            &self.structure_digest,
            &self.uv_policy_id,
        ] {
            out.text(text);
        }
        for normal in [&self.normal, &self.source_normal].into_iter().flatten() {
            for axis in normal {
                out.real(*axis);
            }
        }
        out.counters(&self.counters);
        out.texts(&self.diagnostics);
        if let Some(interval) = &self.alpha_interval {
            out.text(&interval.status);
            out.text(&interval.reason);
            out.real(interval.alpha);
            out.real(interval.low);
            out.0.push(u8::from(interval.high.is_some()));
            out.real(interval.high.unwrap_or(0.0));
            out.integer(interval.events);
            out.integer(interval.clip_events);
        }
        if let Some(certificate) = &self.certificate {
            out.text(&certificate.law);
            out.text(&certificate.alpha_numerator);
            out.text(&certificate.alpha_denominator);
            out.text(&certificate.scale);
            out.texts(&certificate.markers);
            out.text(&certificate.detail);
            out.integer(certificate.vertex_count);
            out.integer(certificate.loop_count);
            out.reals(&certificate.position_slopes);
            out.reals(&certificate.loop_slopes);
            out.counters(&certificate.counters);
            out.texts(&certificate.approximate);
            out.real(certificate.approximate_rate);
            out.text(&certificate.memo);
            out.reals(&certificate.vertex_limit_widths);
            out.reals(&certificate.vertex_floor_widths);
        }
        if let Some(view) = &self.view {
            out.count(view.len());
            out.0.extend_from_slice(view);
        }
        if out.1 {
            return declined("a length beyond u32");
        }
        Ok(out.0)
    }
}
