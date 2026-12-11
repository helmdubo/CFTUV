use super::token::{
    typed,
    Part::{Names, Text},
};
use super::{invalid, refused, Request, Result, SnapshotInput};
use cftuv_core::{codec::Value, rat::Rat};
use cftuv_prepared::Law;
use std::collections::BTreeSet;

pub(super) struct Parameters {
    pub alpha: Rat,
    pub stretch: Rat,
    pub reach: Rat,
    slide: Rat,
    signature: [String; 4],
}

fn ratio(field: &str, [n, d]: [i64; 2], maximum: [i64; 2], zero_allowed: bool) -> Result<Rat> {
    if d <= 0
        || n < 0
        || (!zero_allowed && n == 0)
        || i128::from(n) * i128::from(maximum[1]) > i128::from(d) * i128::from(maximum[0])
    {
        return Err(invalid(format!("POLICY_MISMATCH:{field}")));
    }
    Ok(Rat::reduced(n.into(), (d as u64).into()))
}

impl Parameters {
    pub fn read(request: &Request) -> Result<Self> {
        let alpha = cftuv_angular::decimal_text_to_rat(&request.alpha)
            .ok()
            .filter(|r| r.signum() >= 0)
            .ok_or_else(|| {
                refused(
                    "ENVELOPE_DEBUG_PIPELINE_STAGE_FAILED",
                    format!(
                        "requested alpha must be finite and non-negative: {}",
                        request.alpha
                    ),
                )
            })?;
        let stretch = ratio(
            "developable_stretch_budget",
            request.stretch.unwrap_or([1, 5]),
            [1, 2],
            false,
        )?;
        let reach = ratio(
            "chart_reach_cap",
            request.reach.unwrap_or([1, 2]),
            [100, 1],
            false,
        )?;
        let slide = ratio(
            "silhouette_uv_slide",
            request.slide.unwrap_or([1, 256]),
            [1, 16],
            true,
        )?;
        let signature = match request.density {
            None => [
                "MIN_K_FOR_MAX_SUBTURN_V1".into(),
                "LINEAR_REFLEX_MAX_SUBTURN_V1".into(),
                "LINEAR_REFLEX_MAX_SUBTURN_60_DEGREES_V1".into(),
                "PI_OVER_3".into(),
            ],
            Some(d @ 0..=4) => [
                "HUBER_EMANATED_COUNT_DENSITY_A_V1".into(),
                "LINEAR_REFLEX_DENSITY_A_V1".into(),
                format!("LINEAR_REFLEX_DENSITY_{d}_V1"),
                format!("PI_OVER_{}", d + 2),
            ],
            Some(_) => {
                return Err(invalid(
                    "Fan Density integer must be in the closed range 0..4",
                ))
            }
        };
        Ok(Self {
            alpha,
            stretch,
            reach,
            slide,
            signature,
        })
    }

    pub fn apply(&self, input: &mut SnapshotInput, request: &Request, selected: BTreeSet<String>) {
        let mut id = request
            .request_id
            .clone()
            .filter(|s| !s.is_empty())
            .unwrap_or_else(|| {
                let names: Vec<_> = selected.into_iter().collect();
                typed("decal-request", &request.revision, &[Names(&names)])
            });
        if request.density.is_some() {
            id = typed("decal-request-density", &id, &[Names(&self.signature)]);
        }
        for (kind, value, default_denominator) in [
            ("decal-request-stretch", &self.stretch, 5),
            ("decal-request-reach", &self.reach, 2),
            ("decal-request-slide", &self.slide, 256),
        ] {
            if value.mul(&Rat::from_i64(default_denominator)) != Rat::one() {
                let text = format!("{}/{}", value.numerator(), value.denominator());
                id = typed(kind, &id, &[Text(&text)]);
            }
        }
        let [profile, parameter, maximum, symbol] = &self.signature;
        input.topology.profile_policy = profile.clone();
        input.topology.max_subturn = maximum.clone();
        let text = |key: &str, value: &str| (key.to_owned(), Law::Str(value.to_owned()));
        let exact =
            |key: &str, value: &Rat| (key.to_owned(), Law::Value(Value::Frac(value.clone())));
        input.laws = vec![
            text("schema_version", "cftuv.envelope.decal_request.v1"),
            text("decal_request_id", &id),
            exact("requested_alpha", &self.alpha),
            text("metric_space", "SOURCE_LOCAL_INTRINSIC"),
            text("angular_profile_family_id", "LINEAR_REFLEX_EQUAL_V1"),
            text("angular_profile_selection_policy_id", profile),
            text("max_subturn_parameter_id", parameter),
            text("max_subturn_value_id", maximum),
            text("max_subturn_exact_value", symbol),
            text("cap_policy_id", "PHYSICAL_TERMINAL_LINEAR_CLOSURE_V1"),
            text("boundary_policy_id", "BOUNDARY_LIMITED_PROPAGATION"),
            text("interaction_policy_id", "INTRAPATCH_POLICY_B_V1"),
            text("ownership_policy_id", "TOTAL_DISJOINT_RESOLVED_COVERAGE_V1"),
            text("material_policy_id", "ENVELOPE_DEBUG_NO_MATERIAL_V1"),
            text("uv_policy_id", "ENVELOPE_DEBUG_NO_UV_V1"),
            exact("developable_stretch_budget", &self.stretch),
            exact("chart_reach_cap", &self.reach),
            exact("silhouette_uv_slide", &self.slide),
            exact("decal_offset", &Rat::reduced(1.into(), 50u32.into())),
        ];
        input.identity.decal_request_id = id;
    }
}
