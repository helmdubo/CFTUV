//! Exact squared singular-value interval for every source-to-chart triangle map.
use super::*;
use cftuv_prepared::Stretch;

fn root_upper(value: &Rat) -> Rat {
    if value.signum() <= 0 {
        return Rat::zero();
    }
    let den = value.denominator();
    let scaled = (magnitude(value.numerator()) * den) << 128usize;
    Rat::reduced(IBig::from(isqrt(&scaled) + UBig::ONE), den << 64usize)
}

fn bounds(budget: &Rat) -> Result<(Rat, Rat)> {
    let factor = Rat::one().add(budget);
    let high = factor.mul(&factor);
    Ok((divide(&Rat::one(), &high)?, high))
}

pub(super) fn measure(mesh: &Mesh, chart: &Coordinates) -> Result<Stretch> {
    let mut record = Stretch {
        law: "EXACT_GRAM_SINGULAR_VALUE_BAND_V1".into(),
        budget: mesh.budget.clone(),
        measured: mesh.triangles.len() as u64,
        outside: 0,
        first_outside: None,
        worst: None,
        worst_band_squared_upper: Rat::one(),
        degenerate: 0,
        flipped: 0,
        first_flipped: None,
    };
    let (low, high) = bounds(&mesh.budget)?;
    let two = Rat::from_i64(2);
    for (id, _, keys) in &mesh.triangles {
        let points = keys.each_ref().map(|k| &chart[k]);
        let [a, b, c] = points;
        if b[0].sub(&a[0]).mul(&c[1].sub(&a[1])) < b[1].sub(&a[1]).mul(&c[0].sub(&a[0])) {
            record.flipped += 1;
            record.first_flipped.get_or_insert_with(|| id.clone());
        }
        let [s00, s01, s11] = gram(keys.each_ref().map(|k| &mesh.positions[k]));
        let [c00, c01, c11] = gram(points);
        let l = s00.mul(&s11).sub(&s01.mul(&s01));
        let m = c00
            .mul(&s11)
            .add(&c11.mul(&s00))
            .sub(&two.mul(&c01.mul(&s01)));
        let c = c00.mul(&c11).sub(&c01.mul(&c01));
        let at = |x: &Rat| l.mul(x).sub(&m).mul(x).add(&c);
        let twice = two.mul(&l);
        if at(&low).signum() < 0
            || at(&high).signum() < 0
            || twice.mul(&low) > m
            || twice.mul(&high) < m
        {
            record.outside += 1;
            record.first_outside.get_or_insert_with(|| id.clone());
        }
        if c.signum() <= 0 {
            record.degenerate += 1;
            continue;
        }
        let delta = m.mul(&m).sub(&Rat::from_i64(4).mul(&l).mul(&c));
        let largest = divide(&m.add(&root_upper(&delta)), &twice)?;
        let band = largest.mul(&Rat::one().max(divide(&l, &c)?));
        if record.worst.is_none() || band > record.worst_band_squared_upper {
            record.worst_band_squared_upper = band;
            record.worst = Some(id.clone());
        }
    }
    Ok(record)
}

pub(super) fn text(record: &Stretch, worst: Option<&str>) -> Result<String> {
    let (low, high) = bounds(&record.budget)?;
    let shown =
        |value: &Rat, digits| -> Result<_> { Ok(crate::admit::py_exp(binary64(value)?, digits)?) };
    Ok(format!("developable stretch: worst_band_squared<={} allowed=[{}, {}] (stretch_budget={}, law={}, triangles_measured={}, worst_triangle={}); outside_budget={} (first={}); chart_degenerate={}; chart_flipped={} (first={}); worst_vertex={}",
        shown(&record.worst_band_squared_upper,9)?,shown(&low,9)?,shown(&high,9)?,shown(&record.budget,6)?,record.law,record.measured,record.worst.as_deref().unwrap_or("none"),record.outside,record.first_outside.as_deref().unwrap_or("none"),record.degenerate,record.flipped,record.first_flipped.as_deref().unwrap_or("none"),worst.unwrap_or("none")))
}

pub(super) fn overlaps(mesh: &Mesh, topology: &Topology, chart: &Coordinates) -> (usize, String) {
    let (points, _) = integers(chart);
    let ranks: BTreeMap<_, _> = chart.keys().enumerate().map(|(i, v)| (v, i)).collect();
    let mut edges = Vec::new();
    for &(t, i) in &topology.boundary {
        let ids = &mesh.triangles[t].2;
        edges.push([&ids[i], &ids[(i + 1) % 3]]);
    }
    edges.sort_unstable();
    let mut count = 0;
    let mut first = String::new();
    for (i, &left) in edges.iter().enumerate() {
        for &right in &edges[i + 1..] {
            let p = left.map(|id| ranks[id]);
            let q = right.map(|id| ranks[id]);
            let adj = left.iter().any(|v| right.contains(v));
            let relation = exact::relation(&points, p, q);
            if relation == exact::Relation::Overlap || (!adj && relation == exact::Relation::Point)
            {
                if count == 0 {
                    first = format!("{}->{} vs {}->{}", left[0], left[1], right[0], right[1]);
                }
                count += 1;
            }
        }
    }
    if count == 0 {
        (0, "boundary simple".into())
    } else {
        (
            count,
            format!("{count} boundary edge pairs of the chart meet or overlap (first: {first})"),
        )
    }
}
