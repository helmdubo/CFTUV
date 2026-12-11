//! Enclosures of source vertex-fan angles and the separate bounded exact closure test.
use super::*;
use cftuv_core::{exact::radical, sqrt_sum::SqrtSum};

pub(super) struct Classes {
    pub labels: String,
    pub worst: Option<String>,
}

pub(super) fn squares(mesh: &Mesh, t: usize, vertex: &str) -> [Rat; 3] {
    let v = &mesh.triangles[t].2;
    let i = v
        .iter()
        .position(|s| s == vertex)
        .expect("incident triangle");
    let [a, b, c] = [i, (i + 1) % 3, (i + 2) % 3].map(|j| &mesh.positions[&v[j]]);
    [squared(a, b), squared(a, c), squared(b, c)]
}

fn cross(a: &[Rat; 3], b: &[Rat; 3]) -> [Rat; 3] {
    std::array::from_fn(|i| {
        a[(i + 1) % 3]
            .mul(&b[(i + 2) % 3])
            .sub(&a[(i + 2) % 3].mul(&b[(i + 1) % 3]))
    })
}

fn coplanar(mesh: &Mesh, fan: &[usize]) -> bool {
    let mut reference = None;
    for &t in fan {
        let [a, b, c] = mesh.triangles[t].2.each_ref().map(|id| &mesh.positions[id]);
        let n = cross(&minus(b, a), &minus(c, a));
        if n.iter().all(Rat::is_zero) {
            return false;
        }
        if let Some(ref r) = reference {
            if cross(r, &n).iter().any(|x| !x.is_zero()) {
                return false;
            }
        } else {
            reference = Some(n);
        }
    }
    reference.is_some()
}

fn exact_closure(triples: &[[Rat; 3]]) -> Result<Option<bool>> {
    if triples.len() > 8 {
        return Ok(None);
    }
    let mut budget = crate::export::preparation_budget("");
    budget.stage = "DEVELOPABLE_FAN_CLOSURE".into();
    let mut state = crate::planar::Exact::default();
    let mut ctx = state.ctx(&mut budget);
    let mut real = SqrtSum::rational(&Rat::one());
    let mut imaginary = SqrtSum::zero();
    for [a, b, c] in triples {
        let pivot = a.add(b).sub(c);
        let height = Rat::from_i64(4).mul(a).mul(b).sub(&pivot.mul(&pivot));
        let root = match radical(&mut ctx, &Rat::one(), &height) {
            Ok(root) => root,
            Err(cftuv_core::exact::ExactError::Canon(cftuv_canon::CanonError::Exhausted(_))) => {
                return Ok(None)
            }
            Err(e) => {
                return Err(Decline::Internal(format!("DEVELOPABLE_FAN_CLOSURE: {e:?}")).into())
            }
        };
        let r = real.scaled(&pivot).sub(&imaginary.mul(&root, ctx.products));
        imaginary = real.mul(&root, ctx.products).add(&imaginary.scaled(&pivot));
        real = r;
    }
    Ok(if imaginary.is_zero() {
        real.certified_sign(256).map(|s| s > 0)
    } else {
        imaginary.certified_sign(256).map(|_| false)
    })
}

// Consecutive 256-bit endpoints enclosing 2π, in units of 2^-253 (surface_cone_angle).
fn two_pi() -> [Rat; 2] {
    let high: IBig =
        "90942894222941581070058735694432465663348344332098107489693037779484723616547"
            .parse()
            .expect("2π bound");
    [&high - IBig::ONE, high].map(|n| Rat::reduced(n, UBig::ONE << 253usize))
}

fn decimal_scale() -> UBig {
    UBig::from(10u128.pow(24))
}

/// Outward bounds on cos(x), x in [0,π+10^-24]. Fixed point truncations in the
/// alternating series are bounded by 2^-240 (at most 64 terms, |x|² < 10).
fn cosine(x: &Rat) -> [Rat; 2] {
    if x.is_zero() {
        return [Rat::one(), Rat::one()];
    }
    let unit = IBig::ONE << 288usize;
    let u = (x.numerator() * &unit) / IBig::from(x.denominator().clone());
    let square = (&u * &u) >> 288usize;
    let mut sum = unit.clone();
    let mut term = unit;
    for k in 1..=64i64 {
        term = ((term * &square) >> 288usize) / IBig::from((2 * k - 1) * 2 * k);
        if term == IBig::ZERO {
            break;
        }
        if k % 2 == 0 {
            sum += &term;
        } else {
            sum -= &term;
        }
    }
    let err = IBig::ONE << 48usize;
    [&sum - &err, sum + err].map(|n| Rat::reduced(n, UBig::ONE << 288usize))
}

fn acos_seed(x: f64) -> Result<Rat> {
    if x == 1. {
        return Ok(Rat::zero());
    }
    let mut seed = x.acos();
    let target = fraction(x)?;
    for _ in 0..8 {
        let center = fraction(seed)?;
        let previous = f64::from_bits(seed.to_bits() - 1);
        let next = f64::from_bits(seed.to_bits() + 1);
        let mid = |v| -> Result<Rat> { Ok(center.add(&fraction(v)?).mul(&half())) };
        if cosine(&mid(previous)?)[1] < target {
            seed = previous;
            continue;
        }
        if cosine(&mid(next)?)[0] > target {
            seed = next;
            continue;
        }
        return Ok(center);
    }
    Err(Decline::Unsupported("DEVELOPABLE_ANGLE_SEED".into()).into())
}

fn angle([a, b, c]: &[Rat; 3]) -> Result<[Rat; 2]> {
    let num = a.add(b).sub(c);
    let product = a.mul(b);
    let scale = decimal_scale();
    let root = isqrt(&(magnitude(product.numerator()) * product.denominator() * &scale * &scale));
    if root == UBig::ZERO {
        return Err(unavailable("вырожденное произведение сторон"));
    }
    let d = product.denominator() * &scale;
    let lo = Rat::reduced(IBig::from(&root << 1usize), d.clone());
    let hi = Rat::reduced(IBig::from((&root + UBig::ONE) << 1usize), d);
    let x = divide(&num, &lo)?;
    let y = divide(&num, &hi)?;
    let min = x.clone().min(y.clone()).max(Rat::from_i64(-1));
    let max = x.max(y).min(Rat::one());
    let seed = acos_seed(binary64(&min.add(&max).mul(&half()))?.clamp(-1., 1.))?;
    let mut radius = Rat::reduced(IBig::ONE, scale);
    let limit = two_pi()[1].mul(&half()).add(&radius);
    for _ in 0..64 {
        let left = Rat::zero().max(seed.sub(&radius));
        let right = limit.clone().min(seed.add(&radius));
        if cosine(&right)[1] <= min && cosine(&left)[0] >= max {
            return Ok([left, right]);
        }
        radius = radius.mul(&Rat::from_i64(4));
    }
    Err(unavailable(
        "оболочка угла не подтвердилась ни на одном окне",
    ))
}

fn enclosure(triples: &[[Rat; 3]]) -> Result<[Rat; 2]> {
    let mut lo = Rat::zero();
    let mut hi = Rat::zero();
    for triple in triples {
        let [a, b] = angle(triple)?;
        lo = lo.add(&a);
        hi = hi.add(&b);
    }
    let scale = decimal_scale();
    let floor = |v: &Rat| {
        exact::floor(
            &(v.numerator() * IBig::from(scale.clone())),
            &IBig::from(v.denominator().clone()),
        )
    };
    Ok([
        Rat::reduced(floor(&lo), scale.clone()),
        Rat::reduced(-floor(&hi.neg()), scale),
    ])
}

pub(super) fn classify(mesh: &Mesh, topology: &Topology) -> Result<Classes> {
    let [low, high] = two_pi();
    let mut labels = BTreeMap::new();
    let mut worst = None;
    let mut error = Rat::zero();
    for (v, (fan, closed)) in &topology.fans {
        if !*closed {
            continue;
        }
        let verdict = if coplanar(mesh, fan) {
            Some(true)
        } else {
            let triples: Vec<_> = fan.iter().map(|&t| squares(mesh, t, v)).collect();
            let [a, b] = enclosure(&triples)?;
            let delta = a.sub(&high).max(low.sub(&b));
            if delta > error {
                worst = Some(v.clone());
                error = delta;
            }
            if a <= low && high <= b {
                exact_closure(&triples)?
            } else {
                Some(false)
            }
        };
        let name = match verdict {
            Some(true) => "EXACT_DEVELOPABLE",
            Some(false) => "NEAR_DEVELOPABLE",
            None => "UNDECIDED_WORK_BUDGET",
        };
        *labels.entry(name).or_insert(0usize) += 1;
    }
    let labels = if labels.is_empty() {
        "none".into()
    } else {
        labels
            .iter()
            .map(|(k, v)| format!("{k}={v}"))
            .collect::<Vec<_>>()
            .join(" ")
    };
    Ok(Classes { labels, worst })
}

fn decimal(x: &Rat) -> String {
    let scaled = x.numerator() * IBig::from(decimal_scale() / x.denominator());
    let text = format!("{scaled:025}");
    let i = text.len() - 24;
    format!("{}.{}", &text[..i], &text[i..])
}

pub(super) fn bent_chains(mesh: &Mesh, topology: &Topology) -> Result<String> {
    let [low, high] = two_pi().map(|bound| bound.mul(&half()));
    let mut lines = Vec::new();
    for chain in &mesh.straight {
        if chain.len() < 3 || !chain.iter().all(|id| mesh.positions.contains_key(id)) {
            continue;
        }
        let mut best = Rat::zero();
        let mut line = String::new();
        for item in chain.windows(3) {
            let v = &item[1];
            let (fan, closed) = &topology.fans[v];
            if *closed {
                continue;
            }
            let mut adjacent = BTreeSet::new();
            for &(t, i) in &topology.boundary {
                let keys = &mesh.triangles[t].2;
                let (a, b) = (&keys[i], &keys[(i + 1) % 3]);
                if a == v {
                    adjacent.insert(b);
                }
                if b == v {
                    adjacent.insert(a);
                }
            }
            if adjacent != BTreeSet::from([&item[0], &item[2]]) {
                continue;
            }
            let before = minus(&mesh.positions[v], &mesh.positions[&item[0]]);
            let after = minus(&mesh.positions[&item[2]], &mesh.positions[v]);
            if cross(&before, &after).iter().all(Rat::is_zero) && coplanar(mesh, fan) {
                continue;
            }
            let triples: Vec<_> = fan.iter().map(|&t| squares(mesh, t, v)).collect();
            let [a, b] = enclosure(&triples)?;
            let delta = a.sub(&high).max(low.sub(&b));
            if delta <= best {
                continue;
            }
            best = delta;
            line=format!("chain {}..{} ({} vertices): worst vertex {v}, side angle in [{}, {}] rad against pi, proven defect >= {} rad",chain[0],chain[chain.len()-1],chain.len(),decimal(&a),decimal(&b),crate::admit::py_exp(binary64(&best)?,6)?);
        }
        if !line.is_empty() {
            lines.push(line);
        }
    }
    if lines.is_empty() {
        return Ok(
            "no chain carries a side-angle proof (fans do not contract to the chain)".into(),
        );
    }
    let mut text = lines[..lines.len().min(3)].join("; ");
    if lines.len() > 3 {
        text.push_str(&format!("; +{} more", lines.len() - 3));
    }
    Ok(text)
}
