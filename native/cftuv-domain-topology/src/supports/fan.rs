//! Exact equal-angle Density fan in the retained source/evaluation Gram chart.
//! A hidden ray is the selected rotation of an orthonormal incoming basis. No
//! rounded angle is computed; symbolic clients can project these same rays.
use super::{
    covector, cross, dot, failure, norm_of, wire, PreparedSupports, Support, Unit, WireRatio, LINEAR,
    OWNER,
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

#[derive(Serialize, Clone)]
pub(super) struct AngularFan {
    outcome: &'static str,
    pub(super) mode: &'static str,
    pub(super) orientation: i8,
    pub(super) support_ids: [String; 2],
    pub(super) incoming: Unit,
    pub(super) outgoing: Unit,
    incoming_tangent_squared: Option<WireRatio>,
    outgoing_tangent_squared: Option<WireRatio>,
    pub(super) left: Option<Unit>,
    left_unit_norm_squared: Option<WireRatio>,
    pub(super) dot_sign: i8,
    cosine_squared: Option<WireRatio>,
    pub(super) turns: Vec<WireRatio>,
    /// The exact values behind the wires, read by the binding-reason check (`reasons.rs`) and the resident fan.
    #[serde(skip)]
    pub(super) exact: FanExact,
}

/// `cos^2` of the principal turn, the turn fraction of each hidden ray, `|left|^2 / |incoming|^2` (`det G`) and the tangent square of a
/// face normal (incoming, outgoing): every rational whose square root the reference takes when it projects the fan (`_project_fan`).
#[derive(Default, Clone)]
pub(super) struct FanExact {
    pub(super) cosine_squared: Option<Rat>,
    pub(super) turns: Vec<Rat>,
    pub(super) left_ratio: Option<Rat>,
    pub(super) tangent_squared: [Option<Rat>; 2],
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
        let fan = self.fan(first_use, last_use, anchor, source, count, orientation, canonical, rays);
        let bytes = match fan {
            Ok(fan) => serde_json::to_vec(&fan),
            Err(e) => {
                serde_json::to_vec(&json!({"outcome":"REFUSED","code":e.outcome,"detail":e.detail}))
            }
        };
        bytes.map_err(|e| e.to_string())
    }

    /// The fan of `angular_fan`, exact values kept: one computation for the wire and for the binding-reason check.
    pub(super) fn fan(
        &self,
        first_use: &str,
        last_use: &str,
        anchor: &str,
        source: bool,
        count: i32,
        orientation: i8,
        canonical: Option<(&str, &str)>,
        rays: Option<&[(i64, i64)]>,
    ) -> Result<AngularFan> {
        let (_, binding) = self.geometry.support_inputs().map_err(invalid)?;
        let a = self.endpoint(first_use, source, anchor)?;
        let b = self.endpoint(last_use, source, anchor)?;
        AngularFan::assemble(
            &binding.gram,
            self.facts.orientation_sign,
            self.facts.density,
            [Endpoint::of(a), Endpoint::of(b)],
            count,
            orientation,
            canonical,
            rays,
        )
    }
}

/// One end of a fan: its support id, its normal and, for a face normal, the square of the tangent it was derived from.
pub(super) struct Endpoint<'a> {
    pub(super) support: &'a str,
    pub(super) normal: &'a Unit,
    pub(super) tangent_squared: Option<&'a Rat>,
}

impl<'a> Endpoint<'a> {
    fn of(support: &'a Support) -> Self {
        Endpoint {
            support: &support.support,
            normal: &support.normal,
            tangent_squared: support.face_normal.then_some(&support.tangent.squared),
        }
    }
}

impl AngularFan {
    /// The fan between two support normals in the chart `gram` of an owner of orientation `owner_sign` (`PreparedSupports::fan`, and a
    /// synthetic chart's in `ResidentFan::synthetic_principal`).
    #[allow(clippy::too_many_arguments)]
    pub(super) fn assemble(
        gram: &[Rat; 4],
        owner_sign: i8,
        density: bool,
        [a, b]: [Endpoint<'_>; 2],
        count: i32,
        orientation: i8,
        canonical: Option<(&str, &str)>,
        rays: Option<&[(i64, i64)]>,
    ) -> Result<AngularFan> {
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
        if owner_sign * sign(&cross(x, y)) != orientation {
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
            support_ids: [a.support.to_owned(), b.support.to_owned()],
            incoming: a.normal.clone(),
            outgoing: b.normal.clone(),
            incoming_tangent_squared: a.tangent_squared.map(wire),
            outgoing_tangent_squared: b.tangent_squared.map(wire),
            left: None,
            left_unit_norm_squared: None,
            dot_sign: 0,
            cosine_squared: None,
            turns: Vec::new(),
            exact: FanExact {
                tangent_squared: [a.tangent_squared.cloned(), b.tangent_squared.cloned()],
                ..FanExact::default()
            },
        };
        if count == 0 {
            return Ok(fan);
        }
        let g = gram;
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
        fan.exact.cosine_squared = Some(c2);
        let [cx, cy] = covector(g, x);
        let left = if owner_sign > 0 {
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
        let left = Unit {
            squared: norm_of(g, &left, density)?,
            vector: left,
        };
        let left_ratio = &left.squared / &a.normal.squared;
        fan.left_unit_norm_squared = Some(wire(&left_ratio));
        fan.exact.left_ratio = Some(left_ratio);
        fan.left = Some(left);
        fan.turns = if let Some(table) = rays {
            table
                .iter()
                .map(|(a, b)| [a.to_string(), b.to_string()])
                .collect()
        } else {
            let turn = canonical.unwrap_or_else(Rat::one);
            fan.exact.turns = (1..=count)
                .map(|ordinal| Rat::new(ordinal.into(), (count + 1).into()) * &turn)
                .collect();
            fan.exact.turns.iter().map(wire).collect()
        };
        Ok(fan)
    }
}

#[cfg(test)]
impl AngularFan {
    /// A fan with the given exact values and their wires, for unit tests of its consumers.
    pub(super) fn for_tests(
        mode: &'static str,
        orientation: i8,
        incoming: Unit,
        outgoing: Unit,
        left: Option<Unit>,
        exact: FanExact,
    ) -> Self {
        AngularFan {
            outcome: "EXACT",
            mode,
            orientation,
            support_ids: ["first".into(), "last".into()],
            incoming,
            outgoing,
            incoming_tangent_squared: exact.tangent_squared[0].as_ref().map(wire),
            outgoing_tangent_squared: exact.tangent_squared[1].as_ref().map(wire),
            left,
            left_unit_norm_squared: None,
            dot_sign: 0,
            cosine_squared: exact.cosine_squared.as_ref().map(wire),
            turns: exact.turns.iter().map(wire).collect(),
            exact,
        }
    }
}
