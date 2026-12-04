//! Exact equal-angle Density fan in the retained source/evaluation Gram chart.
//! A hidden ray is the selected rotation of an orthonormal incoming basis. No
//! rounded angle is computed; symbolic clients can project these same rays.
use super::{
    covector, cross, dot, failure, wire, PreparedSupports, Support, Unit, WireRatio, LINEAR, OWNER,
};
use crate::{chart::ratio, invalid, Result};
use num_rational::BigRational as Rat;
use num_traits::{One, Signed, Zero};
use serde::Serialize;
use serde_json::json;

fn sign(x: &Rat) -> i8 {
    if x.is_zero() {
        0
    } else if x.is_positive() {
        1
    } else {
        -1
    }
}

#[derive(Serialize)]
struct AngularFan<'a> {
    outcome: &'static str,
    mode: &'static str,
    orientation: i8,
    support_ids: [&'a str; 2],
    incoming: &'a Unit,
    outgoing: &'a Unit,
    incoming_tangent_squared: Option<WireRatio>,
    outgoing_tangent_squared: Option<WireRatio>,
    left: Option<Unit>,
    left_unit_norm_squared: Option<WireRatio>,
    dot_sign: i8,
    cosine_squared: Option<WireRatio>,
    turns: Vec<WireRatio>,
}

impl PreparedSupports {
    fn endpoint(&self, use_id: &str, source: bool, anchor: &str) -> Result<&Support> {
        let mut candidates = self
            .rows(use_id, source)?
            .iter()
            .filter(|s| s.start == anchor || s.end == anchor);
        candidates
            .next()
            .filter(|_| candidates.next().is_none())
            .ok_or_else(|| {
                failure(
                    LINEAR,
                    format!("angular anchor is not a unique physical endpoint for {use_id}"),
                )
            })
    }

    pub fn angular_fan(
        &self,
        first_use: &str,
        last_use: &str,
        anchor: &str,
        source: bool,
        count: i32,
        orientation: i8,
        canonical: Option<(&str, &str)>,
        rays: Option<&[(i64, i64)]>,
    ) -> std::result::Result<Vec<u8>, String> {
        let calculate = || -> Result<AngularFan<'_>> {
            let (_, binding) = self.geometry.support_inputs().map_err(invalid)?;
            let a = self.endpoint(first_use, source, anchor)?;
            let b = self.endpoint(last_use, source, anchor)?;
            if !(0..=5).contains(&count) {
                return Err(failure(
                    "ANGULAR_PROFILE_SELECTION_UNCERTAIN",
                    "Density A supports only the certified H=0..5 range",
                ));
            }
            if !matches!(orientation, -1 | 1) || (canonical.is_some() && rays.is_some()) {
                return Err(invalid("invalid angular fan rotation declaration"));
            }
            let canonical = canonical
                .map(|(n, d)| {
                    ratio(n, d)
                        .filter(|v| v.is_positive() && v < &Rat::one())
                        .ok_or_else(|| invalid("invalid canonical turn ratio"))
                })
                .transpose()?;
            if let Some(table) = rays {
                if table.len() != count as usize || table.contains(&(0, 0)) {
                    return Err(invalid("invalid rational fan rotation table"));
                }
            }
            let x = &a.normal.vector;
            let y = &b.normal.vector;
            if self.facts.orientation_sign * sign(&cross(x, y)) != orientation {
                return Err(failure(
                    OWNER,
                    "ordered support normals do not realize the certified owner-sector turn",
                ));
            }
            let mode = if rays.is_some() {
                "table"
            } else if canonical.is_some() {
                "canonical"
            } else {
                "principal"
            };
            let mut fan = AngularFan {
                outcome: "EXACT",
                mode,
                orientation,
                support_ids: [&a.support, &b.support],
                incoming: &a.normal,
                outgoing: &b.normal,
                incoming_tangent_squared: a.face_normal.then(|| wire(&a.tangent.squared)),
                outgoing_tangent_squared: b.face_normal.then(|| wire(&b.tangent.squared)),
                left: None,
                left_unit_norm_squared: None,
                dot_sign: 0,
                cosine_squared: None,
                turns: Vec::new(),
            };
            if count == 0 {
                return Ok(fan);
            }
            let g = &binding.gram;
            let cosine = dot(g, x, y);
            let c2 = &cosine * &cosine / (&a.normal.squared * &b.normal.squared);
            if c2 >= Rat::one() {
                return Err(failure(
                    OWNER,
                    "Density A requires a strict principal turn in (0, pi)",
                ));
            }
            fan.dot_sign = sign(&cosine);
            fan.cosine_squared = Some(wire(&c2));
            let [cx, cy] = covector(g, x);
            let left = if self.facts.orientation_sign > 0 {
                [-cy, cx]
            } else {
                [cy, -cx]
            };
            if !dot(g, x, &left).is_zero() {
                return Err(failure(
                    "REFERENCE_CERTIFIED_PREDICATE_UNDECIDABLE",
                    "Density A Gram-orthogonal basis construction is not exact",
                ));
            }
            let left = self.unit(g, &left)?;
            fan.left_unit_norm_squared = Some(wire(&(&left.squared / &a.normal.squared)));
            fan.left = Some(left);
            fan.turns = if let Some(table) = rays {
                table
                    .iter()
                    .map(|(a, b)| [a.to_string(), b.to_string()])
                    .collect()
            } else {
                let turn = canonical.unwrap_or_else(Rat::one);
                (1..=count)
                    .map(|ordinal| wire(&(Rat::new(ordinal.into(), (count + 1).into()) * &turn)))
                    .collect()
            };
            Ok(fan)
        };
        let bytes = match calculate() {
            Ok(fan) => serde_json::to_vec(&fan),
            Err(e) => {
                serde_json::to_vec(&json!({"outcome":"REFUSED","code":e.outcome,"detail":e.detail}))
            }
        };
        bytes.map_err(|e| e.to_string())
    }
}
