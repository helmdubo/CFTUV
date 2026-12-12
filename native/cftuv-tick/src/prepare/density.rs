//! Attach Density to the ordered angular specifications of one request and patch.
#[cfg(test)]
mod tests;

use super::{graph::DENSITY, DensityChoice, DensityInput};
use crate::{export::RegionFailure, Decline};
use cftuv_density::{
    density_expand_v1::ExpandLimits,
    density_raw_frontend_v1::{evaluate_raw_density_batch_with_rays, NaturalRays},
    density_raw_result_v1::{DensityShellEventFactsV1, FanAuthorityFactsV1, RawDensitySpecResultV1},
    density_raw_types_v1::{
        DensityOracleCanonV1, DensityOracleLimitsV1, PrimitiveFactV1 as Fact, RawDensityBatchInputV1,
        RawDensityCanonicalFactsV1, RawDensitySelectionV1, RawDensitySpecInputV1,
    },
    density_shell_v2::OutcomeCode,
    farey::PrimitiveVector,
    geometry::WindowLaw,
    IBig, Rational, UBig,
};
use cftuv_domain_topology::Endpoint;
use cftuv_prepared::PreparationRefusalV1;
use num_bigint::BigInt;
use std::fmt::Write;

type Attached = (Vec<DensityChoice>, Vec<(String, i64)>, Vec<String>);

// Density prices its search and finite expansion separately from the domain's
// radical work budget. A memo hit retains its evidence, with zero new search work.
fn product_batch(specs: Vec<RawDensitySpecInputV1>) -> RawDensityBatchInputV1 {
    RawDensityBatchInputV1 {
        specs,
        canon_ids: DensityOracleCanonV1::candidate(),
        window_law: WindowLaw::NarrowBand,
        limits: DensityOracleLimitsV1 {
            preparation_cap: UBig::from(1u32 << 16),
            search_cap: UBig::from(1u32 << 17),
            box_cap: 96,
            height_cap: UBig::from(1_000_000u32),
            finite_expand: ExpandLimits {
                max_terms: 4096,
                max_polynomial_exponent: 16,
                max_rational_power_bits: 65536,
            },
        },
    }
}

fn ratio([n, d]: &[String; 2]) -> Result<Rational, Decline> {
    let invalid = || Decline::Input("DENSITY_INVALID_RATIO".into());
    Rational::new(n.parse().map_err(|_| invalid())?, d.parse().map_err(|_| invalid())?).map_err(|_| invalid())
}

fn pair(n: IBig, d: IBig) -> Fact {
    Fact::Tuple(vec![Fact::Int(n), Fact::Int(d)])
}

fn extract(input: &DensityInput<'_>) -> Result<RawDensitySpecInputV1, Decline> {
    let invalid = |reason: &str| Decline::Input(format!("DENSITY_INPUT {}: {reason}", input.spec_id));
    let angle = input.relation.angle.as_ref().ok_or_else(|| invalid("missing angle"))?;
    let density = input.q.checked_sub(2).ok_or_else(|| invalid("invalid q"))?;
    let selection = RawDensitySelectionV1 {
        q: input.q.into(),
        source_hidden_count: input.hidden.into(),
        selection_policy_id: DENSITY.into(),
        max_subturn_value_id: format!("LINEAR_REFLEX_DENSITY_{density}_V1"),
        bucket_c: input.bucket.into(),
        selection_certificate_id: Some(input.selection_id.into()),
    };
    // Both charts belong to the same geometry. Extraction only supplies declarations
    // read by the raw laws. In particular an open lower endpoint matters at j/q.
    let mut noise = vec![
        ("binding_present".into(), Fact::Bool(true)),
        (
            "source_coordinates_available".into(),
            Fact::Bool(input.facts.admission.planar_metric),
        ),
        ("noise_direction_sine_bound".into(), pair(IBig::ONE, 400.into())),
        ("base_lattice_scale".into(), Fact::Int(input.base_scale.into())),
        ("lattice_scale".into(), Fact::Int(input.scale.into())),
        (
            "refinement_power".into(),
            input.refinement.map_or(Fact::None, |p| Fact::Int(p.into())),
        ),
    ];
    let corner = input
        .supports
        .density_corner(input.first, input.last, &input.relation.vertex)
        .map_err(invalid)?;
    let (source_geometry, evaluation_geometry) = corner.geometries(&mut noise).map_err(invalid)?;
    let lower = match angle.lower_kind {
        Endpoint::Open => "OPEN",
        Endpoint::Closed => "CLOSED",
    };
    let mut canonical = RawDensityCanonicalFactsV1 {
        source_reflex_interval: [ratio(&angle.lower)?, ratio(&angle.upper)?],
        canonical_excess_over_pi: None,
        restoration_declaration: vec![],
        noise_policy_declaration: noise,
        source_reflex_declaration: vec![(
            "reflex_excess_over_pi".into(),
            Fact::Tuple(vec![Fact::Tuple(vec![
                Fact::Text("lower_kind".into()),
                Fact::Text(lower.into()),
            ])]),
        )],
    };
    if let Some(deviation) = &input.deviation {
        let value = ratio(deviation)?;
        let (n, d) = value.parts();
        canonical.canonical_excess_over_pi = Some(Rational::new(IBig::ONE, 2u8.into()).expect("positive denominator"));
        canonical.restoration_declaration = vec![
            (
                "canonical_relation".into(),
                Fact::Text("CANONICAL_REFLEX_EXCESS_PI_OVER_2".into()),
            ),
            ("deviation_upper_bound_radians".into(), pair(n.clone(), d.clone().into())),
        ];
    }
    Ok(RawDensitySpecInputV1 {
        source_geometry,
        evaluation_geometry,
        turn_orientation_sign: input.orientation,
        selection,
        canonical,
        spec_id: Some(input.spec_id.into()),
        source_relation_id: Some(input.relation.id.clone()),
        owner_sector_id: Some(input.relation.sector.clone()),
    })
}

fn exact_integer(value: &IBig) -> BigInt {
    BigInt::from_signed_bytes_le(&value.to_le_bytes())
}

fn choice(
    spec: &RawDensitySpecInputV1,
    result: &RawDensitySpecResultV1,
    natural: NaturalRays,
) -> Result<DensityChoice, Decline> {
    let invalid = || Decline::Internal(format!("DENSITY_INCOMPLETE_FAN {:?}", spec.spec_id));
    let count = result.effective_hidden_count.ok_or_else(invalid)?;
    let q = spec.selection.q;
    if !(1..q).contains(&count)
        || result.binding_reasons.len() != count
        || result.binding_certificates.len() != count
        || result.outcome != "OK"
    {
        return Err(invalid());
    }
    let exact_limit_lifted = if let Some(lift) = &result.count_lift {
        if lift.source_hidden_edge_count != spec.selection.source_hidden_count
            || lift.effective_hidden_edge_count != count
            || lift.max_subturn_q != q
            || count <= lift.source_hidden_edge_count
            || lift.minimality_predecessor_hidden_edge_count != count - 1
        {
            return Err(invalid());
        }
        matches!(
            lift.lift_law.as_str(),
            "EVALUATION_GEOMETRY_SUBTURN_COUNT_LIFTED_AT_EXACT_LIMIT_V1"
                | "EVALUATION_GEOMETRY_SUBTURN_COUNT_LIFTED_AT_CANONICAL_EXACT_LIMIT_V1"
        )
    } else {
        if count != spec.selection.source_hidden_count {
            return Err(invalid());
        }
        false
    };
    let mut selected = DensityChoice {
        count: count as i32,
        noise_refused: result.law_refusals.noise_refusal.is_some(),
        rays_refused: result.law_refusals.rays_refusal.is_some(),
        band_refused: !result.named_refusals.is_empty(),
        exact_limit_lifted,
        ..Default::default()
    };
    let vectors = match &result.authority {
        Some(FanAuthorityFactsV1::Canonical(fan)) => {
            if fan.hidden_edge_count != count || fan.max_subturn_q != q || fan.ray_rotation_pairs.len() != count {
                return Err(invalid());
            }
            selected.rays = Some(
                fan.ray_rotation_pairs
                    .iter()
                    .map(|[x, y]| {
                        Ok((
                            i64::try_from(x.clone()).map_err(|_| invalid())?,
                            i64::try_from(y.clone()).map_err(|_| invalid())?,
                        ))
                    })
                    .collect::<Result<_, Decline>>()?,
            );
            Some(&fan.bound_primitive_integer_vectors)
        }
        Some(FanAuthorityFactsV1::Adaptive(fan)) => {
            if fan.max_subturn_q != q || fan.binding_reasons != result.binding_reasons || fan.ordinal_windows.len() != count
            {
                return Err(invalid());
            }
            Some(&fan.bound_primitive_integer_vectors)
        }
        None => None,
    };
    if selected.rays.is_none() {
        let canonical = result
            .canonical_subturn_authority
            .as_ref()
            .map(|a| &a.canonical_reflex_excess_over_pi)
            .or_else(|| {
                result
                    .noise_record
                    .as_ref()
                    .filter(|n| n.effect == "CANONICAL_ROTATION_FAN")
                    .map(|n| &n.canonical_reflex_excess_over_pi)
            });
        selected.canonical = canonical.map(|angle| {
            let (n, d) = angle.parts();
            (n.to_string(), d.to_string())
        });
    }
    // A natural ray is already rational. Its covector gives the same unit normal
    // w / sqrt(w G^-1 w) but does not count as a binding in the diagnostics.
    if vectors.is_some_and(|v| v.len() != count) {
        return Err(invalid());
    }
    let mut unbound = natural.iter();
    for i in 0..count {
        let PrimitiveVector(x, y) = if let Some(v) = vectors {
            selected.bound_count += 1;
            &v[i]
        } else if let Some(record) = &result.binding_certificates[i] {
            selected.bound_count += 1;
            &record.bound_primitive_integer_vector
        } else {
            let (ordinal, vector) = unbound.next().ok_or_else(invalid)?;
            if *ordinal != i + 1 || result.binding_reasons[i].is_some() {
                return Err(invalid());
            }
            vector
        };
        selected.bound.push(((i + 1) as i32, [exact_integer(x), exact_integer(y)]));
    }
    if unbound.next().is_some() {
        return Err(invalid());
    }
    Ok(selected)
}

fn message(event: &DensityShellEventFactsV1) -> String {
    let mut text = String::from("value_wire=(");
    for (index, value) in event.value_wire.iter().enumerate() {
        if index > 0 {
            text.push_str(", ");
        }
        write!(text, "{value}").unwrap();
    }
    if event.value_wire.len() == 1 {
        text.push(',');
    }
    text.push(')');
    if let (Some(n), Some(d)) = (&event.rational_numerator, &event.rational_denominator) {
        write!(text, " numerator={n} denominator={d}").unwrap();
        if let Some(units) = &event.rational_grid_units {
            write!(text, " grid_units={units}").unwrap();
        }
    }
    if let Some(width) = &event.legacy_projected_min_width_units {
        write!(text, " legacy_projected_min_width_units={width}").unwrap();
    }
    text
}

fn attach(batch: &RawDensityBatchInputV1) -> Result<Attached, RegionFailure> {
    const SOURCE: &str = "DENSITY_SOURCE_CONSTRUCTION_V1_APPLIED";
    let (report, rays) = evaluate_raw_density_batch_with_rays(batch);
    if let Some(error) = report.internal_failure {
        return Err(Decline::Internal(format!("DENSITY_SPEC {}: {}", error.spec_index, error.detail)).into());
    }
    if let Some(failure) = report.results.last().and_then(|r| r.failure.as_ref()) {
        // A failed compilation has no partially prepared regions or shell rows.
        return Err(PreparationRefusalV1 {
            outcome: "PLAN_IS_NOT_COMPILED".into(),
            detail: failure.outcome.clone(),
        }
        .into());
    }
    if report.results.len() != batch.specs.len() || rays.len() != report.results.len() {
        return Err(Decline::Internal("DENSITY_INCOMPLETE_BATCH".into()).into());
    }
    let codes = [
        OutcomeCode::Applied.code(),
        OutcomeCode::GridPoint.code(),
        OutcomeCode::NonDyadicGridStraw.code(),
        SOURCE,
    ];
    let mut totals = [0i64; 4];
    let mut lines = Vec::new();
    let mut choices = Vec::with_capacity(batch.specs.len());
    let canon = &batch.canon_ids;
    // Each result carries unique value wires in integer tuple order, even on
    // memo hits. Construction diagnostics follow all shell lines of the patch.
    let mut construction = Vec::new();
    for ((spec, result), natural) in batch.specs.iter().zip(&report.results).zip(rays) {
        let id = spec
            .spec_id
            .as_deref()
            .ok_or_else(|| Decline::Internal("DENSITY_MISSING_SPEC".into()))?;
        choices.push(choice(spec, result, natural)?);
        for event in &result.shell_events {
            let text = message(event);
            for code in &event.codes {
                let index = codes[..3]
                    .iter()
                    .position(|name| name == code)
                    .ok_or_else(|| Decline::Internal(format!("DENSITY_SHELL_EVENT {code}")))?;
                totals[index] += 1;
                lines.push(format!("{code}: {id}: {text}"));
            }
        }
        if result
            .canon_usage
            .iter()
            .any(|u| u.canon != canon.construction || u.applied_event != SOURCE)
        {
            return Err(Decline::Internal("DENSITY_SOURCE_CANON_USAGE_MISMATCH".into()).into());
        }
        if !result.canon_usage.is_empty() {
            totals[3] += 1;
            construction.push(format!(
                "{SOURCE}: {id}: construction={} shell={} angle={}",
                canon.construction, canon.shell, canon.angle
            ));
        }
    }
    lines.extend(construction);
    let counters = codes
        .into_iter()
        .zip(totals)
        .filter(|(_, n)| *n != 0)
        .map(|(code, n)| (code.to_owned(), n))
        .collect();
    Ok((choices, counters, lines))
}

pub(super) fn resolve(inputs: &[DensityInput<'_>]) -> Result<Attached, RegionFailure> {
    let mut specs = Vec::with_capacity(inputs.len());
    for input in inputs {
        match extract(input) {
            Ok(spec) => specs.push(spec),
            Err(error) => {
                // An earlier numerical refusal takes precedence over a later
                // declaration error, as in the original deferred raw prefix.
                if !specs.is_empty() {
                    attach(&product_batch(specs))?;
                }
                return Err(error.into());
            }
        }
    }
    attach(&product_batch(specs))
}
