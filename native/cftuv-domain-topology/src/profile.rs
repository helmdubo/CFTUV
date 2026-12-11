//! Certified angular count and evidence for a corner before fold/join treatment.

use crate::chart::ratio;
use num_rational::BigRational;
use num_traits::{Signed, Zero};
use serde::{Deserialize, Serialize};

type Pair = [String; 2];

#[derive(Clone, Copy, Deserialize, PartialEq)]
#[serde(rename_all = "UPPERCASE")]
pub enum Endpoint {
    Open,
    Closed,
}

#[derive(Clone, Deserialize)]
pub struct Angle {
    pub lower: Pair,
    pub upper: Pair,
    pub lower_kind: Endpoint,
    // Both endpoint kinds prove upper <= ceiling for an open or closed source interval.
    pub upper_kind: Endpoint,
}

#[derive(Serialize)]
struct Restoration {
    relation: &'static str,
    canonical_excess_over_pi: Pair,
    deviation_upper_bound_radians: Pair,
}

#[derive(Serialize)]
#[serde(untagged)]
enum Certificate {
    Legacy {
        lower_bound_kind: &'static str,
        lower_bound_integer: u8,
        upper_bound_kind: &'static str,
        upper_bound_integer: u8,
    },
    Huber {
        q: u8,
        bucket_c: u8,
        lower_bound_kind: &'static str,
        lower_bound_numerator: u8,
        upper_bound_kind: &'static str,
        upper_bound_numerator: u8,
    },
}

#[derive(Serialize)]
pub(crate) struct Selection {
    hidden_count: u8,
    selection_law: &'static str,
    minimality_lower_bound: &'static str,
    admissibility_upper_bound: &'static str,
    interval_certificate: Certificate,
    regression_fixture_id: Option<&'static str>,
    canonical_restoration: Option<Restoration>,
}

fn frac(n: i64, d: i64) -> BigRational {
    BigRational::new(n.into(), d.into())
}

fn pair(value: &BigRational) -> Pair {
    [value.numer().to_string(), value.denom().to_string()]
}

fn density_q(value: &str) -> Option<u8> {
    match value {
        "LINEAR_REFLEX_DENSITY_0_V1" => Some(2),
        "LINEAR_REFLEX_DENSITY_1_V1" => Some(3),
        "LINEAR_REFLEX_DENSITY_2_V1" => Some(4),
        "LINEAR_REFLEX_DENSITY_3_V1" => Some(5),
        "LINEAR_REFLEX_DENSITY_4_V1" => Some(6),
        _ => None,
    }
}

impl Selection {
    pub(crate) fn decision(&self) -> (u8, u8, u8, Option<[String; 2]>) {
        let (q, bucket) = match self.interval_certificate {
            Certificate::Huber { q, bucket_c, .. } => (q, bucket_c),
            Certificate::Legacy {
                upper_bound_integer,
                ..
            } => (3, upper_bound_integer),
        };
        (
            q,
            bucket,
            self.hidden_count,
            self.canonical_restoration
                .as_ref()
                .map(|value| value.deviation_upper_bound_radians.clone()),
        )
    }
}

impl Angle {
    fn interval(&self) -> Option<(BigRational, BigRational, bool, Option<Restoration>)> {
        let mut lower = ratio(&self.lower[0], &self.lower[1])?;
        let mut upper = ratio(&self.upper[0], &self.upper[1])?;
        let mut lower_open = self.lower_kind == Endpoint::Open;
        let canonical = frac(1, 2);
        let width = (&lower - &canonical).abs().max((&upper - &canonical).abs());
        // The farthest endpoint bounds the deviation of every angle in the certified interval.
        let deviation = width * frac(3_141_592_653_589_793_239, 1_000_000_000_000_000_000);
        let restoration = if !deviation.is_zero() && deviation <= frac(1745, 1_000_000) {
            let record = Restoration {
                relation: "CANONICAL_REFLEX_EXCESS_PI_OVER_2",
                canonical_excess_over_pi: pair(&canonical),
                deviation_upper_bound_radians: pair(&deviation),
            };
            lower = canonical.clone();
            upper = canonical;
            lower_open = false;
            Some(record)
        } else {
            None
        };
        Some((lower, upper, lower_open, restoration))
    }

    /// The corner treatment uses the same restored interval as the selection certificate.
    pub fn treatment_interval(&self) -> Option<(BigRational, BigRational, bool, bool)> {
        let (lower, upper, lower_open, restoration) = self.interval()?;
        Some((
            lower,
            upper,
            lower_open,
            restoration.is_none() && self.upper_kind == Endpoint::Open,
        ))
    }

    pub(crate) fn select(&self, policy: &str, max_subturn: Option<&str>) -> Option<Selection> {
        let (lower, upper, lower_open, restoration) = self.interval()?;
        let (q, legacy) = match policy {
            "MIN_K_FOR_MAX_SUBTURN_V1" => (3, true),
            "HUBER_EMANATED_COUNT_DENSITY_A_V1" => (density_q(max_subturn?)?, false),
            _ => return None,
        };
        let bucket = (1..=q).find(|&cell| {
            let floor = frac((cell - 1).into(), q.into());
            let ceiling = frac(cell.into(), q.into());
            ((legacy && cell == 1) || lower > floor || (lower == floor && lower_open))
                && upper <= ceiling
        })?;
        Some(if legacy {
            let k = bucket - 1;
            Selection {
                hidden_count: k,
                selection_law: "K_EQUALS_MAX_ZERO_CEIL_DELTA_OVER_DELTA_MAX_MINUS_ONE",
                minimality_lower_bound: "K_EQ_ZERO_OR_K_TIMES_DELTA_MAX_LT_DELTA",
                admissibility_upper_bound: "DELTA_LEQ_K_PLUS_ONE_TIMES_DELTA_MAX",
                interval_certificate: Certificate::Legacy {
                    lower_bound_kind: "OPEN",
                    lower_bound_integer: k,
                    upper_bound_kind: "CLOSED",
                    upper_bound_integer: bucket,
                },
                regression_fixture_id: match k {
                    0 => Some("LINEAR_REFLEX_K0_EQUAL_FIXTURE_V1"),
                    1 => Some("LINEAR_REFLEX_K1_EQUAL_FIXTURE_V1"),
                    _ => None,
                },
                canonical_restoration: restoration,
            }
        } else {
            Selection {
                hidden_count: (bucket - 1).max(1),
                selection_law: "HUBER_EMANATED_DENSITY_FLOOR_V1",
                minimality_lower_bound: "HUBER_DENSITY_BUCKET_OPEN_LOWER",
                admissibility_upper_bound: "HUBER_DENSITY_BUCKET_CLOSED_UPPER",
                interval_certificate: Certificate::Huber {
                    q,
                    bucket_c: bucket,
                    lower_bound_kind: "OPEN",
                    lower_bound_numerator: bucket - 1,
                    upper_bound_kind: "CLOSED",
                    upper_bound_numerator: bucket,
                },
                regression_fixture_id: None,
                canonical_restoration: restoration,
            }
        })
    }
}
