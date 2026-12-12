//! Read the original certificate once when a sample becomes a model.
//! Split loops interpolate at the original edge fraction. Mean nodes read the two original slopes.

use std::borrow::Cow;
use std::collections::HashMap;

use super::{columns::Row, FrameSample, Reason, TrustLedger, ABANDONED, APPROXIMATE, MODELLED, QUARANTINED};
use crate::frame_mesh::FrameDomain;
use cftuv_tick::Certificate;

const NO_CERTIFICATE: &str = "PARAM_NO_CERTIFICATE";
const INVALID_SHAPE: &str = "PARAM_CERTIFICATE_SHAPE_MISMATCH";

pub(super) fn name(reason: Reason, marker: &str) -> &str {
    match reason {
        Reason::None => MODELLED,
        Reason::NotMaterialized => "PREVIEW_DOMAIN_NOT_MATERIALIZED",
        Reason::NoInterval => "PREVIEW_DOMAIN_INTERVAL_NOT_CERTIFIED",
        Reason::Marker => marker,
        Reason::WeldPartner => "PARAM_NON_AFFINE_WELD_NEIGHBOUR_NORMAL",
        Reason::WeldDisagrees => "PARAM_WELD_SLOPE_DISAGREES",
        Reason::Approximate => APPROXIMATE,
        Reason::Quarantined => QUARANTINED,
        Reason::Abandoned => ABANDONED,
    }
}

type Widths = HashMap<u64, Option<(String, String)>>;

fn certificate<'a>(domain: &'a FrameDomain, widths: &mut Widths) -> Result<&'a Certificate, &'a str> {
    let cert = domain.origin.certificate.as_ref().ok_or(NO_CERTIFICATE)?;
    if let Some(first) = cert.markers.first() {
        return Err(first);
    }
    let expected = widths.entry(domain.alpha.to_bits()).or_insert_with(|| {
        cftuv_tick::domain::alpha_of(&domain.alpha.to_string()).ok().map(|a| (a.numerator().to_string(), a.denominator().to_string()))
    });
    if !matches!(expected.as_ref(), Some((n, d)) if *n == cert.alpha_numerator && *d == cert.alpha_denominator) {
        return Err("PARAM_CERTIFICATE_ALPHA_MISMATCH");
    }
    if cert.vertex_count != domain.vertices.len() as i64
        || cert.loop_count < 0
        || (cert.loop_count as usize).checked_add(domain.wall_splits.len()) != Some(domain.loop_count)
        || cert.position_slopes.len() != 3 * domain.vertices.len()
        || cert.loop_slopes.len() != 2 * cert.loop_count as usize
    {
        return Err(INVALID_SHAPE);
    }
    Ok(cert)
}

fn split_loops<'a>(domain: &FrameDomain, cert: &'a Certificate) -> Result<Cow<'a, [f64]>, String> {
    if domain.wall_splits.is_empty() {
        return Ok(Cow::Borrowed(&cert.loop_slopes));
    }
    let mut splits = domain.wall_splits.clone();
    splits.sort_by_key(|split| split.0);
    let mut out = Vec::with_capacity(2 * domain.loop_count);
    let mut start = 0;
    for (at, first, second, mix) in splits {
        if at > cert.loop_count as usize || first >= cert.loop_count as usize || second >= cert.loop_count as usize {
            return Err(INVALID_SHAPE.into());
        }
        out.extend_from_slice(&cert.loop_slopes[2 * start..2 * at]);
        for axis in 0..2 {
            let left = cert.loop_slopes[2 * first + axis];
            let right = cert.loop_slopes[2 * second + axis];
            out.push(left + (right - left) * mix);
        }
        start = at;
    }
    out.extend_from_slice(&cert.loop_slopes[2 * start..]);
    Ok(Cow::Owned(out))
}

pub(super) fn inputs<'a>(sample: &'a FrameSample, ledger: &TrustLedger) -> Result<(Vec<Row<'a>>, Vec<&'a str>), String> {
    let mut widths = Widths::new();
    let mut rows = Vec::with_capacity(sample.domains.len());
    let mut markers = Vec::with_capacity(sample.domains.len());
    let mut cursor = 0;
    for domain in &sample.domains {
        if domain.loop_start != cursor || domain.loop_count > sample.uvs.len() - cursor {
            return Err("PREVIEW_SAMPLE_LOOP_RANGE_INVALID".into());
        }
        cursor += domain.loop_count;
        let cert = certificate(domain, &mut widths);
        let marker = cert.err().unwrap_or("");
        markers.push(marker);
        let interval = domain.origin.alpha_interval.as_ref();
        let reason = if domain.token.is_empty() {
            Reason::NotMaterialized
        } else if !interval.is_some_and(|interval| interval.status == "CERTIFIED") {
            Reason::NoInterval
        } else if cert.is_err() {
            Reason::Marker
        } else {
            Reason::None
        };
        let cert = cert.ok();
        rows.push(Row {
            reason,
            no_certificate: marker == NO_CERTIFICATE
                || domain.origin.certificate.as_ref().is_some_and(|c| c.markers.iter().any(|m| m == NO_CERTIFICATE)),
            approximate: cert.is_some_and(|c| !c.approximate.is_empty()),
            rate: cert.map_or(0.0, |c| c.approximate_rate),
            partners: domain.partners.clone(),
            low: interval.map_or(f64::NAN, |v| v.low),
            high: interval.and_then(|v| v.high).unwrap_or(f64::INFINITY),
            normal_alpha: if domain.normal_alpha == 0.0 { domain.alpha } else { domain.normal_alpha },
            slopes: cert.map(|c| Cow::Borrowed(c.position_slopes.as_slice())),
            uv_slopes: cert.map(|c| split_loops(domain, c)).transpose()?,
            loop_start: domain.loop_start as i64,
            loop_count: domain.loop_count as i64,
            vertices: domain.vertices.iter().map(|&v| v as i64).collect(),
            trust: ledger.get(domain),
        });
    }
    if cursor != sample.uvs.len() {
        return Err("PREVIEW_SAMPLE_LOOP_RANGE_INVALID".into());
    }
    for &(left, node, right, other) in &sample.means {
        let Some(a) = rows.get(left) else { return Err("PREVIEW_MEAN_DOMAIN_INVALID".into()) };
        let Some(b) = rows.get(right) else { return Err("PREVIEW_MEAN_DOMAIN_INVALID".into()) };
        if a.slopes.is_none() || b.slopes.is_none() {
            continue;
        }
        if node >= a.vertices.len() || other >= b.vertices.len() {
            return Err("PREVIEW_MEAN_NODE_INVALID".into());
        }
        let original = |d: usize| &sample.domains[d].origin.certificate.as_ref().expect("checked position slopes").position_slopes;
        for axis in 0..3 {
            let middle = 0.5 * (original(left)[3 * node + axis] + original(right)[3 * other + axis]);
            rows[left].slopes.as_mut().unwrap().to_mut()[3 * node + axis] = middle;
            rows[right].slopes.as_mut().unwrap().to_mut()[3 * other + axis] = middle;
        }
    }
    Ok((rows, markers))
}
