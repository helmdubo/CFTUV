//! Kabsch seam residual on the reachable prefix and an exact bisector test.
use super::*;

type P = [Rat; 2];

fn cross(a: &P, b: &P) -> Rat {
    a[0].mul(&b[1]).sub(&a[1].mul(&b[0]))
}

fn prefix<'a>(chart: &Chart, path: &'a [String], cap: Option<&Rat>) -> &'a [String] {
    let Some(cap) = cap else {
        return path;
    };
    let distance = cap.mul(&Rat::from_i64(chart.chart_scale));
    let limit = distance.mul(&distance);
    let start = &chart.nodes[&path[0]];
    let count = path
        .iter()
        .take_while(|v| {
            let d = minus(&chart.nodes[*v], start);
            inner(&d, &d) <= limit
        })
        .count();
    &path[..count.max(2)]
}

fn rotation(dot: &Rat, wedge: &Rat) -> Result<P> {
    let norm = dot.mul(dot).add(&wedge.mul(wedge));
    if norm.is_zero() {
        return Err(refused(
            "PERIODIC_CUT_SEAM_RESIDUAL_EXCEEDED",
            "the two copies of the cut path define no rotation between them: the seam of the cut is undefined",
        ));
    }
    let n = magnitude(norm.numerator());
    let d = norm.denominator();
    let (a, b) = (isqrt(&n), isqrt(d));
    if &a * &a == n && &b * &b == *d {
        let length = Rat::reduced(IBig::from(a), b);
        return Ok([divide(dot, &length)?, divide(wedge, &length)?]);
    }
    let length = binary64(&norm)?.sqrt();
    Ok([
        fraction(binary64(dot)? / length)?,
        fraction(binary64(wedge)? / length)?,
    ])
}

fn seam_squared(chart: &Chart, path: &[String]) -> Result<Rat> {
    let pairs: Vec<_> = path
        .iter()
        .map(|v| [&chart.nodes[v], &chart.nodes[&right(v)]])
        .collect();
    let weight = Rat::reduced(IBig::ONE, UBig::from(pairs.len()));
    let center = |i: usize| -> P {
        std::array::from_fn(|axis| {
            pairs
                .iter()
                .fold(Rat::zero(), |s, p| s.add(&p[i][axis]))
                .mul(&weight)
        })
    };
    let (left, right) = (center(0), center(1));
    // Subtracting the centroids absorbs the optimal translation exactly.
    let centered: Vec<_> = pairs
        .iter()
        .map(|[a, b]| (minus(*a, &left), minus(*b, &right)))
        .collect();
    let (mut dot, mut wedge) = (Rat::zero(), Rat::zero());
    for (a, b) in &centered {
        dot = dot.add(&inner(a, b));
        wedge = wedge.add(&cross(a, b));
    }
    let [cos, sin] = rotation(&dot, &wedge)?;
    let mut worst = Rat::zero();
    for (a, b) in &centered {
        let rotated = [
            cos.mul(&a[0]).sub(&sin.mul(&a[1])),
            sin.mul(&a[0]).add(&cos.mul(&a[1])),
        ];
        let delta = minus(b, &rotated);
        worst = worst.max(inner(&delta, &delta));
    }
    let scale = Rat::from_i64(chart.chart_scale);
    divide(&worst, &scale.mul(&scale))
}

fn bisector(
    chart: &Chart,
    sides: &[BandSide],
    path: &[String],
    bound: &Rat,
) -> Result<(Rat, bool)> {
    let apex = &path[0];
    let uncut = sides
        .iter()
        .filter(|s| !matches!(s.role, BandRole::CutLeft | BandRole::CutRight));
    let out: Vec<_> = uncut.clone().filter(|s| source(&s.start) == apex).collect();
    let back: Vec<_> = uncut.filter(|s| source(&s.end) == apex).collect();
    if out.len() != 1 || back.len() != 1 {
        return Err(no_path(format!(
            "the cut vertex {apex} has {} outgoing and {} incoming sides of the strip boundary",
            out.len(),
            back.len()
        )));
    }
    let vectors = |v: &String, other: &String| {
        let next = if v.ends_with(COPY) {
            &chart.nodes[&right(&path[1])]
        } else {
            &chart.nodes[&path[1]]
        };
        let origin = &chart.nodes[v];
        (minus(&chart.nodes[other], origin), minus(next, origin))
    };
    let (a, b) = vectors(&out[0].start, &out[0].end);
    let (d, c) = vectors(&back[0].end, &back[0].start);
    let numerator = inner(&a, &b)
        .mul(&inner(&c, &d))
        .add(&cross(&a, &b).mul(&cross(&c, &d)));
    let denominator = [a, b, c, d]
        .iter()
        .fold(Rat::one(), |s, v| s.mul(&inner(v, v)));
    if denominator.is_zero() {
        return Err(no_path(
            "a side of the cut corner has zero length on the chart",
        ));
    }
    // Denominator is the square of the product of the four side lengths.
    // Report the upper bound at 2^-64. Decide on the unsquared sign and exact squares.
    let low =
        isqrt(&((magnitude(denominator.numerator()) << 128usize) / denominator.denominator()));
    if low == UBig::ZERO {
        return Err(no_path(
            "the cut corner is too small on the chart to measure",
        ));
    }
    let endpoint = if numerator.signum() >= 0 {
        low + UBig::ONE
    } else {
        low
    };
    let cosine = divide(
        &numerator,
        &Rat::reduced(IBig::from(endpoint), UBig::ONE << 64usize),
    )?;
    let upper = Rat::one()
        .sub(&cosine)
        .mul(&unfold::half())
        .max(Rat::zero());
    let limit = Rat::one().sub(&Rat::from_i64(2).mul(bound).mul(bound));
    let passes =
        numerator.signum() > 0 && numerator.mul(&numerator) >= limit.mul(&limit).mul(&denominator);
    Ok((upper, passes))
}

pub(super) fn certify(
    chart: &mut Chart,
    sides: &[BandSide],
    path: &[String],
    cap: Option<&Rat>,
) -> Result<()> {
    let apex = &path[0];
    let seam_bound = Rat::reduced(IBig::ONE, 500u32.into());
    let direction_bound = Rat::reduced(IBig::ONE, 400u32.into());
    let measured = prefix(chart, path, cap);
    let residual = seam_squared(chart, measured)?;
    let (upper, passes) = bisector(chart, sides, path, &direction_bound)?;
    if residual > seam_bound.mul(&seam_bound) {
        return Err(refused(
            "PERIODIC_CUT_SEAM_RESIDUAL_EXCEEDED",
            format!(
                "after the best rigid motion the two copies of the cut path differ by {} m, \
                 more than the seam bound {} m (cut vertex {apex}, {} of {} path vertices within the reach)",
                root(&residual)?, shown(&seam_bound)?, measured.len(), path.len()
            ),
        ));
    }
    if !passes {
        return Err(refused(
            "PERIODIC_CUT_BISECTOR_DEVIATION_EXCEEDED",
            format!(
                "the cut leaves {apex} at sin^2 d <= {} from the bisector of the glued corner, \
                 beyond the direction bound {}: the wedge left uncovered at the seam is no longer noise",
                shown(&upper)?, shown(&direction_bound.mul(&direction_bound))?
            ),
        ));
    }
    let location = format!("cut_vertex={apex} path_edges={}", path.len() - 1);
    note(
        chart,
        "PERIODIC_CUT_SEAM_RESIDUAL",
        format!("{location} seam_residual_m={}", root(&residual)?),
    );
    note(
        chart,
        "PERIODIC_CUT_BISECTOR_DEVIATION",
        format!("{location} bisector_sine={}", root(&upper)?),
    );
    Ok(())
}
