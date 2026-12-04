use crate::wire::*;
use num_bigint::BigInt;
use num_rational::BigRational as Q;
use num_traits::{One, ToPrimitive, Zero};
use serde_json::Value;
use std::collections::BTreeMap;

pub fn integer(n: i64) -> Q {
    Q::from_integer(BigInt::from(n))
}
pub fn decimal(s: &str) -> Check<Q> {
    let (whole, tail) = s.split_once('.').unwrap_or((s, ""));
    require(
        !whole.is_empty()
            && whole.len() + tail.len() <= 24
            && whole
                .bytes()
                .chain(tail.bytes())
                .all(|b| b.is_ascii_digit()),
        "WIDTH_OUTSIDE_SLICE_RANGE",
    )?;
    let n = format!("{whole}{tail}")
        .parse::<BigInt>()
        .map_err(|_| WIRE)?;
    Ok(Q::new(n, BigInt::from(10u8).pow(tail.len() as u32)))
}
/// The station contract writes a finite decimal, including digits beyond binary64 display precision.
pub fn station_decimal(value: &Q) -> Check<String> {
    require(value >= &Q::zero(), SHAPE)?;
    let mut text = (value.numer() / value.denom()).to_string();
    let mut rem = value.numer() % value.denom();
    if rem.is_zero() {
        return Ok(text);
    }
    text.push('.');
    // Request parsing admits at most 24 decimal digits. The contact bisector adds
    // at most one decimal digit to an integer patch height.
    for _ in 0..24 {
        rem *= 10;
        let digit = (&rem / value.denom()).to_u32().ok_or(SHAPE)?;
        text.push(char::from_digit(digit, 10).ok_or(SHAPE)?);
        rem %= value.denom();
        if rem.is_zero() {
            return Ok(text);
        }
    }
    Err("WIDTH_OUTSIDE_SLICE_RANGE")
}
fn rat(v: &Value) -> Check<Q> {
    let (n, d) = (
        v["numerator"].as_i64().ok_or(WIRE)?,
        v["denominator"].as_i64().ok_or(WIRE)?,
    );
    require(d > 0, INVALID)?;
    let q = Q::new(n.into(), d.into());
    require(q.denom() == &BigInt::from(d), INVALID)?;
    Ok(q)
}
fn exact3(v: &Value) -> Check<[Q; 3]> {
    Ok([rat(&v["x"])?, rat(&v["y"])?, rat(&v["z"])?])
}
pub type Point = [i64; 3];
pub fn point(v: &Value) -> Check<Point> {
    let mut p = [0; 3];
    for (x, k) in p.iter_mut().zip(["x", "y", "z"]) {
        let f = v[k].as_f64().ok_or(WIRE)?;
        require(f.fract() == 0.0 && f.abs() <= 65536., SHAPE)?;
        *x = f as i64;
    }
    Ok(p)
}

pub fn validate(s: &Value, domain: &Value, vertices: &[&str], pts: &[Point]) -> Check<()> {
    let m = one(s, "surface_metric_descriptors")?;
    let d = &domain["patch_domain_id"];
    require(
        m["patch_domain_id"] == *d
            && m["source_revision"] == s["source_revision"]
            && m["planarity_certificate"]["patch_domain_id"] == *d,
        INVALID,
    )?;
    require(
        m["chart_orientation"] == "COORDINATE_CCW_MATCHES_OWNER_PATCH"
            && m["frame_selection_law"] == "CANONICAL_SOURCE_VERTEX_BASIS_V1",
        SHAPE,
    )?;
    let p = pts[0];
    let w = pts[1][0] - p[0];
    let h = pts[3][1] - p[1];
    let a = [w, 0, 0];
    let b = [w, h, 0];
    require(
        exact3(&m["exact_origin"])? == p.map(integer)
            && exact3(&m["exact_basis_a"])? == a.map(integer)
            && exact3(&m["exact_basis_b"])? == b.map(integer),
        SHAPE,
    )?;
    let ww = integer(w * w);
    let hh = integer(h * h);
    let gm = &m["exact_gram_matrix"];
    let inv = &m["exact_inverse_gram_matrix"];
    let inverse_hh = hh.recip();
    for (key, expected, inverse) in [
        ("m00", ww.clone(), ww.recip() + &inverse_hh),
        ("m01", ww.clone(), -&inverse_hh),
        ("m10", ww.clone(), -&inverse_hh),
        ("m11", &ww + hh, inverse_hh),
    ] {
        require(
            rat(&gm[key])? == expected && rat(&inv[key])? == inverse,
            INVALID,
        )?;
    }
    let coords = rows(m, "exact_source_vertex_coordinates");
    require(coords.len() == 4, WIRE)?;
    let xyz: BTreeMap<_, _> = vertices.iter().copied().zip(pts.iter()).collect();
    let mut seen = std::collections::BTreeSet::new();
    for row in coords {
        let vertex = id(&row["source_vertex_id"]);
        let pos = xyz.get(vertex).ok_or(WIRE)?;
        require(seen.insert(vertex), WIRE)?;
        let val = &row["domain_coordinate"];
        let u = rat(&val["x"])?;
        let v = rat(&val["y"])?;
        require(
            integer(p[0]) + (&u + &v) * integer(w) == integer(pos[0])
                && integer(p[1]) + v * integer(h) == integer(pos[1]),
            WIRE,
        )?;
    }
    // Metric and plane identities are independently recomputable host certificates.
    let ordered_ids: Vec<_> = set(vertices.iter().copied()).into_iter().collect();
    require(ordered_ids == vertices, SHAPE)?;
    let authority = [id(&s["source_revision"]), id(d)];
    let mut parts = authority.to_vec();
    parts.push(ordered_ids[0]);
    parts.extend_from_slice(&ordered_ids);
    let plane = &m["planarity_certificate"];
    require(
        id(&m["reference_metric_id"]) == crate::stable_id("reference-metric", &parts)
            && id(&plane["certificate_id"]) == crate::stable_id("exact-source-plane", &authority),
        INVALID,
    )?;
    require(
        set(ids(plane, "source_vertex_ids")) == set(vertices.iter().copied()),
        INVALID,
    )?;
    require(
        plane["patch_domain_id"] == *d
            && plane["exact"] == true
            && plane["admission_law"] == "EXACT_SOURCE_PLANE_V1"
            && plane["reconstruction_law"] == "O_PLUS_U_A_PLUS_V_B_V1"
            && exact3(&plane["exact_plane_normal"])? == [0, 0, 1].map(integer)
            && ids(plane, "source_vertex_ids").len() == 4,
        WIRE,
    )?;
    let grid = &m["grid_certificate"];
    let extent = integer(w.max(h));
    let error = Q::new(7.into(), 1_000_000.into());
    let lower = &extent * &error * integer(2);
    let upper = Q::new(1.into(), 100.into());
    let scale = grid["source_scale"].as_i64().ok_or(WIRE)?;
    require(scale > 0 && (scale as u64).is_power_of_two(), WIRE)?;
    let step = integer(scale).recip();
    require(
        step >= lower
            && &step / integer(2) < lower
            && step <= upper
            && grid["snapping_law"] == "SOURCE_ONLY_GRID_SNAP_V1"
            && grid["search_order"] == "FINEST_ADMISSIBLE_FIRST_V1"
            && grid["window_outcome"] == "WINDOW_AVAILABLE"
            && grid["intended_right_corners"] == 0
            && grid["restored_right_corners"] == 0
            && grid["magnitude_bound"] == 25
            && rat(&grid["patch_extent"])? == extent
            && rat(&grid["window_step"])? == step
            && rat(&grid["author_angular_error"])? == error
            && rat(&grid["decal_detail"])? == upper
            && rat(&grid["window_lower_bound"])? == lower
            && rat(&grid["window_upper_bound"])? == upper,
        SHAPE,
    )?;
    let trial = one(grid, "scale_trials")?;
    require(
        trial["outcome"] == "RELATIONS_RESTORED"
            && trial["restored_right_corners"] == 0
            && trial["scale"] == scale
            && rat(&trial["step"])? == step,
        WIRE,
    )
}
pub fn binary(q: &Q) -> Check<f64> {
    let f = q.to_f64().ok_or(SHAPE)?;
    require(
        Q::from_float(f).is_some_and(|v| v == *q),
        "WIDTH_OUTSIDE_SLICE_RANGE",
    )?;
    Ok(f)
}
pub fn alpha_expression(q: &Q) -> String {
    if q.denom().is_one() {
        format!("Integer({})", q.numer())
    } else {
        format!("Rational({}, {})", q.numer(), q.denom())
    }
}
pub fn strictly_inside(q: &Q, height: i64) -> bool {
    q > &Q::zero() && q < &integer(height)
}
