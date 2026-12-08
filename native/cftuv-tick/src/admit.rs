//! The rest of `admit_domain` past the coverage and the offset (`materialize/admit.py`), over the MATERIALIZE section of the wire
//! (PREPARED_DOMAIN_WIRE_MATERIALIZE_V1): the frame's planar metric, the planarity kind of its certificate, and the judges of a developable
//! chart (`_developable_refusal`: the stretch record, the boundary overlaps) and of a near-planar frame (`_lift_refusal` under the product's
//! lift law). A refusal is the reference's outcome with the reference's detail text, byte for byte: the numbers are the exact rationals of
//! the certificate shown as CPython shows them (`float(...)` is the correctly rounded true division, `cftuv_core::pyfloat`; `:.9e` and `:.6e`
//! are the C `%e` forms, [`py_exp`]).
//!
//! Not judged here: the UV policy (`UV_POLICY_UNSUPPORTED`): the tick declines every policy but `UV_DIRECT_STRIP_V1` before it reads the
//! wire (`TickPolicy::unsupported`), and `UV_DIRECT_STRIP_V1` is supported.

use cftuv_core::pyfloat::rat_to_f64;
use cftuv_core::rat::Rat;
use cftuv_prepared::{Admission, Stretch, Width};

use crate::Decline;

pub const DOMAIN_IS_NOT_PLANAR_ADMITTED: &str = "DOMAIN_IS_NOT_PLANAR_ADMITTED";
pub const SURFACE_LIFT_UNAVAILABLE: &str = "SURFACE_LIFT_UNAVAILABLE";
pub const DEVELOPABLE_STRETCH_BUDGET_EXCEEDED: &str = "DEVELOPABLE_STRETCH_BUDGET_EXCEEDED";
pub const DEVELOPABLE_CHART_TRIANGLE_FLIPPED: &str = "DEVELOPABLE_CHART_TRIANGLE_FLIPPED";
pub const DEVELOPABLE_CHART_SELF_OVERLAP: &str = "DEVELOPABLE_CHART_SELF_OVERLAP";
pub const NEAR_PLANAR_OWNER_TRIANGLE_DEGENERATE: &str = "NEAR_PLANAR_OWNER_TRIANGLE_DEGENERATE";
pub const NEAR_PLANAR_WIDTH_DISTORTION_BUDGET_EXCEEDED: &str = "NEAR_PLANAR_WIDTH_DISTORTION_BUDGET_EXCEEDED";
pub const NEAR_PLANAR_SOURCE_TRIANGLE_FOLDED: &str = "NEAR_PLANAR_SOURCE_TRIANGLE_FOLDED";

/// `NearPlanarLiftLawV1` values.
pub const CERTIFIED_PLANE: &str = "CERTIFIED_PLANE_V1";
pub const SOURCE_FACES_CLIPPED: &str = "SOURCE_FACES_CLIPPED_V1";
/// The lift law the product asks for (`HOST_NEAR_PLANAR_LIFT_POLICY`, `cftuv/surface_ir.py`; a host test holds the two equal). It lies on
/// the surface and clips by faces, so a developable chart keeps it and a near-planar frame needs its width-distortion record. The run passes
/// its law (`TickPolicy::lift_law`) and any other is declined by name before a handle opens (`TickPolicy::unsupported`).
pub const PRODUCT_LIFT_LAW: &str = SOURCE_FACES_CLIPPED;

/// A domain the judges admit: its planarity kind and the EFFECTIVE lift law (`AdmissionV1.lift_law`).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Admitted {
    pub planarity: &'static str,
    pub lift_law: &'static str,
}

/// The judge's answer: admitted, or the domain's named outcome and its detail.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Verdict {
    Admitted(Admitted),
    Refused(&'static str, String),
}

/// `admit_domain` from the planar metric on (the coverage, the request and the offset are judged before it). `frame_kind` is
/// `type(context.frame).__name__` (the wire's frame kind).
pub fn admit(frame_kind: &str, admission: &Admission) -> Result<Verdict, Decline> {
    if !admission.planar_metric {
        return Ok(Verdict::Refused(DOMAIN_IS_NOT_PLANAR_ADMITTED, frame_kind.to_owned()));
    }
    let planarity = match admission.planarity.as_deref() {
        Some("PLANAR_EXACT") => "PLANAR_EXACT",
        Some("NEAR_PLANAR") => "NEAR_PLANAR",
        Some("DEVELOPABLE_UNFOLDED") => "DEVELOPABLE_UNFOLDED",
        Some(other) => return Err(Decline::Input(format!("PLANARITY: {other:.60}"))),
        None => return Ok(Verdict::Refused(DOMAIN_IS_NOT_PLANAR_ADMITTED, admission.certificate.clone())),
    };
    let mut lift_law = CERTIFIED_PLANE;
    if planarity == "DEVELOPABLE_UNFOLDED" {
        let Some(stretch) = &admission.stretch else {
            return Err(Decline::Input("ADMISSION: a developable chart without its stretch record".to_owned()));
        };
        if let Some(outcome) = stretch_violation(stretch) {
            return Ok(Verdict::Refused(outcome, stretch_refusal_text(stretch)?));
        }
        if admission.boundary_overlaps != 0 {
            return Ok(Verdict::Refused(
                DEVELOPABLE_CHART_SELF_OVERLAP,
                format!("{} boundary edge pairs of the unfolded chart meet or overlap", admission.boundary_overlaps),
            ));
        }
        // `lift_law if lift_law.clips else SOURCE_TRIANGLES_V1`: the product's law clips
        lift_law = PRODUCT_LIFT_LAW;
    }
    if planarity == "NEAR_PLANAR" {
        // `_lift_refusal` under a law onto the surface: the width-distortion record judges, the plane residual does not
        let Some(width) = &admission.width else {
            return Ok(Verdict::Refused(
                SURFACE_LIFT_UNAVAILABLE,
                "the near-planar certificate carries no width-distortion record to lift onto source triangles with".to_owned(),
            ));
        };
        if let Some(outcome) = width_violation(width)? {
            return Ok(Verdict::Refused(outcome, width_refusal_text(width)?));
        }
        lift_law = PRODUCT_LIFT_LAW;
    }
    Ok(Verdict::Admitted(Admitted { planarity, lift_law }))
}

/// `stretch_violations(...)[0]`: the stretch budget first, then the flip.
fn stretch_violation(stretch: &Stretch) -> Option<&'static str> {
    if stretch.outside != 0 {
        Some(DEVELOPABLE_STRETCH_BUDGET_EXCEEDED)
    } else if stretch.flipped != 0 {
        Some(DEVELOPABLE_CHART_TRIANGLE_FLIPPED)
    } else {
        None
    }
}

/// `width_distortion_threshold(budget)`: `1 / (1 + budget)^2`.
fn width_threshold(budget: &Rat) -> Result<Rat, Decline> {
    let scale = Rat::one().add(budget);
    Rat::one().div(&scale.mul(&scale)).map_err(|_| Decline::Input("ADMISSION: the width budget is -1".to_owned()))
}

/// `band_bounds(budget)`: `(1 / (1 + budget)^2, (1 + budget)^2)`.
fn band_bounds(budget: &Rat) -> Result<(Rat, Rat), Decline> {
    let scale = Rat::one().add(budget);
    let high = scale.mul(&scale);
    let low = Rat::one().div(&high).map_err(|_| Decline::Input("ADMISSION: the stretch budget is -1".to_owned()))?;
    Ok((low, high))
}

/// `width_distortion_violations(...)[0]`: degenerate, then the budget (only when a triangle was measured), then the fold.
fn width_violation(width: &Width) -> Result<Option<&'static str>, Decline> {
    if width.degenerate != 0 {
        return Ok(Some(NEAR_PLANAR_OWNER_TRIANGLE_DEGENERATE));
    }
    if width.measured != 0 && width.min_cos_squared < width_threshold(&width.budget)? {
        return Ok(Some(NEAR_PLANAR_WIDTH_DISTORTION_BUDGET_EXCEEDED));
    }
    Ok((width.folded != 0).then_some(NEAR_PLANAR_SOURCE_TRIANGLE_FOLDED))
}

/// `float(value)` of an exact rational, as CPython rounds it; past the binary64 range CPython raises `OverflowError` (the reference's
/// domain fails there), so the tick declines and the reference answers.
fn shown(value: &Rat) -> Result<f64, Decline> {
    rat_to_f64(value).map_err(|_| Decline::Unsupported("ADMISSION_TEXT_OVERFLOW".to_owned()))
}

/// CPython's `format(value, f".{precision}e")` (C `%e`): the correctly rounded mantissa, then `e`, the exponent's sign and at least two
/// digits; `inf`, `-inf` and `nan` as CPython writes them. Rust's `{:e}` form that does not split as `<mantissa>e<exponent>` is a defect of
/// the port, named (`Internal`), never a guessed text.
pub fn py_exp(value: f64, precision: usize) -> Result<String, Decline> {
    if value.is_nan() {
        return Ok("nan".to_owned());
    }
    if value.is_infinite() {
        return Ok(if value > 0.0 { "inf" } else { "-inf" }.to_owned());
    }
    let rust = format!("{value:.precision$e}");
    let unread = || Decline::Internal(format!("PY_EXP: the form {rust:.40} of {value} does not read as <mantissa>e<exponent>"));
    let (mantissa, exponent) = rust.split_once('e').ok_or_else(unread)?;
    let exponent: i32 = exponent.parse().map_err(|_| unread())?;
    let sign = if exponent < 0 { '-' } else { '+' };
    Ok(format!("{mantissa}e{sign}{:02}", exponent.unsigned_abs()))
}

fn named(id: &Option<String>) -> &str {
    id.as_deref().unwrap_or("none")
}

/// `stretch_refusal_text(certificate.stretch)` (no worst vertex).
fn stretch_refusal_text(stretch: &Stretch) -> Result<String, Decline> {
    let (low, high) = band_bounds(&stretch.budget)?;
    Ok(format!(
        "developable stretch: worst_band_squared<={} allowed=[{}, {}] (stretch_budget={}, law={}, triangles_measured={}, worst_triangle={}); \
         outside_budget={} (first={}); chart_degenerate={}; chart_flipped={} (first={}); worst_vertex=none",
        py_exp(shown(&stretch.worst_band_squared_upper)?, 9)?,
        py_exp(shown(&low)?, 9)?,
        py_exp(shown(&high)?, 9)?,
        py_exp(shown(&stretch.budget)?, 6)?,
        stretch.law,
        stretch.measured,
        named(&stretch.worst),
        stretch.outside,
        named(&stretch.first_outside),
        stretch.degenerate,
        stretch.flipped,
        named(&stretch.first_flipped),
    ))
}

fn triangle_of(found: &Option<(String, String)>) -> String {
    match found {
        Some((triangle, face)) => format!("{triangle} (face {face})"),
        None => "none".to_owned(),
    }
}

/// `width_distortion_refusal_text(certificate.width_distortion)`.
fn width_refusal_text(width: &Width) -> Result<String, Decline> {
    let threshold = width_threshold(&width.budget)?;
    Ok(format!(
        "near-planar width distortion: min_cos_squared={} {} threshold={} (width_budget={}, law={}, triangles_measured={}, worst_triangle={}); \
         degenerate_triangles={} (first={}); folded_triangles={} (first={})",
        py_exp(shown(&width.min_cos_squared)?, 9)?,
        if width.min_cos_squared < threshold { "<" } else { ">=" },
        py_exp(shown(&threshold)?, 9)?,
        py_exp(shown(&width.budget)?, 6)?,
        width.law,
        width.measured,
        triangle_of(&width.worst),
        width.degenerate,
        named(&width.first_degenerate),
        width.folded,
        triangle_of(&width.first_folded),
    ))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn rat(numerator: i64, denominator: u64) -> Rat {
        Rat::reduced(numerator.into(), denominator.into())
    }

    fn admission(planarity: Option<&str>) -> Admission {
        Admission {
            planar_metric: true,
            certificate: "ExactSourcePlaneCertificateV1".to_owned(),
            planarity: planarity.map(str::to_owned),
            stretch: None,
            boundary_overlaps: 0,
            width: None,
        }
    }

    fn stretch() -> Stretch {
        Stretch {
            law: "EXACT_GRAM_SINGULAR_VALUE_BAND_V1".to_owned(),
            budget: rat(1, 10),
            measured: 12,
            outside: 0,
            first_outside: None,
            worst: Some("tri:a".to_owned()),
            worst_band_squared_upper: rat(6, 5),
            degenerate: 0,
            flipped: 0,
            first_flipped: None,
        }
    }

    fn width() -> Width {
        Width {
            law: "INTRINSIC_WIDTH_RELATIVE_V1".to_owned(),
            budget: rat(1, 20),
            min_cos_squared: rat(99, 100),
            measured: 4,
            worst: Some(("tri:b".to_owned(), "face:7".to_owned())),
            degenerate: 0,
            first_degenerate: None,
            folded: 0,
            first_folded: None,
        }
    }

    #[test]
    fn py_exp_is_the_c_e_form() {
        assert_eq!(py_exp(1.0, 9).unwrap(), "1.000000000e+00");
        assert_eq!(py_exp(0.000123456789012, 6).unwrap(), "1.234568e-04");
        assert_eq!(py_exp(-2.5e300, 6).unwrap(), "-2.500000e+300");
        assert_eq!(py_exp(0.0, 6).unwrap(), "0.000000e+00");
        assert_eq!(py_exp(f64::INFINITY, 6).unwrap(), "inf");
        // ties of the shortest decimal are not ties of the exact binary value: 0.125 is exact, so half-even applies
        assert_eq!(py_exp(0.125, 1).unwrap(), "1.2e-01");
    }

    #[test]
    fn a_planar_frame_is_admitted_on_its_plane() {
        let verdict = admit("RationalAffinePlanarMetricV2", &admission(Some("PLANAR_EXACT"))).expect("judged");
        assert_eq!(verdict, Verdict::Admitted(Admitted { planarity: "PLANAR_EXACT", lift_law: CERTIFIED_PLANE }));
        let mut other = admission(None);
        other.planar_metric = false;
        assert_eq!(admit("SomeFrame", &other).expect("judged"), Verdict::Refused(DOMAIN_IS_NOT_PLANAR_ADMITTED, "SomeFrame".into()));
        assert_eq!(admit("F", &admission(None)).expect("judged"), Verdict::Refused(DOMAIN_IS_NOT_PLANAR_ADMITTED, "ExactSourcePlaneCertificateV1".into()));
    }

    #[test]
    fn a_developable_chart_is_judged_by_its_stretch_record() {
        let mut item = admission(Some("DEVELOPABLE_UNFOLDED"));
        item.stretch = Some(stretch());
        assert_eq!(
            admit("F", &item).expect("judged"),
            Verdict::Admitted(Admitted { planarity: "DEVELOPABLE_UNFOLDED", lift_law: PRODUCT_LIFT_LAW })
        );
        item.boundary_overlaps = 2;
        assert_eq!(
            admit("F", &item).expect("judged"),
            Verdict::Refused(DEVELOPABLE_CHART_SELF_OVERLAP, "2 boundary edge pairs of the unfolded chart meet or overlap".into())
        );
        let mut outside = stretch();
        outside.outside = 3;
        outside.first_outside = Some("tri:c".to_owned());
        outside.flipped = 1;
        item.stretch = Some(outside);
        let Verdict::Refused(outcome, detail) = admit("F", &item).expect("judged") else { panic!("refused") };
        assert_eq!(outcome, DEVELOPABLE_STRETCH_BUDGET_EXCEEDED);
        // (1 + 1/10)^2 = 121/100; the low bound 100/121
        assert_eq!(
            detail,
            "developable stretch: worst_band_squared<=1.200000000e+00 allowed=[8.264462810e-01, 1.210000000e+00] (stretch_budget=1.000000e-01, \
             law=EXACT_GRAM_SINGULAR_VALUE_BAND_V1, triangles_measured=12, worst_triangle=tri:a); outside_budget=3 (first=tri:c); \
             chart_degenerate=0; chart_flipped=1 (first=none); worst_vertex=none"
        );
    }

    #[test]
    fn a_near_planar_frame_needs_its_width_record() {
        let mut item = admission(Some("NEAR_PLANAR"));
        let Verdict::Refused(outcome, _) = admit("F", &item).expect("judged") else { panic!("refused") };
        assert_eq!(outcome, SURFACE_LIFT_UNAVAILABLE);
        item.width = Some(width());
        assert_eq!(admit("F", &item).expect("judged"), Verdict::Admitted(Admitted { planarity: "NEAR_PLANAR", lift_law: PRODUCT_LIFT_LAW }));
        let mut narrow = width();
        narrow.min_cos_squared = rat(9, 10);
        item.width = Some(narrow);
        let Verdict::Refused(outcome, detail) = admit("F", &item).expect("judged") else { panic!("refused") };
        assert_eq!(outcome, NEAR_PLANAR_WIDTH_DISTORTION_BUDGET_EXCEEDED);
        assert_eq!(
            detail,
            "near-planar width distortion: min_cos_squared=9.000000000e-01 < threshold=9.070294785e-01 (width_budget=5.000000e-02, \
             law=INTRINSIC_WIDTH_RELATIVE_V1, triangles_measured=4, worst_triangle=tri:b (face face:7)); degenerate_triangles=0 (first=none); \
             folded_triangles=0 (first=none)"
        );
        let mut degenerate = width();
        degenerate.degenerate = 1;
        degenerate.folded = 1;
        item.width = Some(degenerate);
        let Verdict::Refused(outcome, _) = admit("F", &item).expect("judged") else { panic!("refused") };
        assert_eq!(outcome, NEAR_PLANAR_OWNER_TRIANGLE_DEGENERATE);
    }
}
