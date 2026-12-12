use super::*;
use cftuv_core::num::bit_length;

pub(in crate::export::metric) fn snap(value: &Rat) -> Rat {
    let (n, d) = (value.numerator(), IBig::from(value.denominator().clone()));
    Rat::from_int(exact::floor(&((n << 1usize) + &d), &(&d << 1usize)))
}

fn steps(params: &[Rat], span: &[Rat; 2]) -> Vec<Rat> {
    let mut bits =
        bit_length(&magnitude(span[0].numerator()).max(magnitude(span[1].numerator()))) + 3;
    loop {
        let unit = UBig::ONE << bits;
        let factor = Rat::from_int(IBig::from(unit.clone()));
        let nodes: Vec<_> = params
            .iter()
            .map(|p| Rat::reduced(snap(&p.mul(&factor)).numerator().clone(), unit.clone()))
            .collect();
        if increasing(&nodes) {
            return nodes;
        }
        bits += 1;
    }
}

fn increasing(parameters: &[Rat]) -> bool {
    let mut previous = &Rat::zero();
    for value in parameters {
        if value <= previous {
            return false;
        }
        previous = value;
    }
    previous < &Rat::one()
}

fn already_straight(chain: &[String], nodes: &Coordinates, span: &[Rat; 2], reach: &Rat) -> bool {
    let mut previous = Rat::zero();
    for vertex in &chain[1..chain.len() - 1] {
        let off = minus(&nodes[vertex], &nodes[&chain[0]]);
        let along = inner(&off, span);
        if span[0].mul(&off[1]) != span[1].mul(&off[0]) || along <= previous || along >= *reach {
            return false;
        }
        previous = along;
    }
    true
}

pub(super) fn bind(
    exact: &Coordinates,
    scale: i64,
    chains: &[Vec<String>],
) -> Result<std::result::Result<Coordinates, String>> {
    let factor = Rat::from_i64(scale);
    let raw: Coordinates = exact
        .iter()
        .map(|(v, p)| (v.clone(), p.clone().map(|x| snap(&x.mul(&factor)))))
        .collect();
    if chains.is_empty() {
        return Ok(Ok(raw));
    }
    let mut output = raw.clone();
    let mut endpoints = BTreeSet::new();
    let mut interiors = BTreeSet::new();
    let mut placed = BTreeSet::new();
    let mut clash = BTreeSet::new();
    for chain in chains {
        if chain.len() < 3 || !chain.iter().all(|v| raw.contains_key(v)) {
            continue;
        }
        let (a, b) = (&chain[0], &chain[chain.len() - 1]);
        endpoints.insert(a);
        endpoints.insert(b);
        let middle = &chain[1..chain.len() - 1];
        for v in middle {
            if !interiors.insert(v) {
                clash.insert(v);
            }
        }
        let reason = |why: &str| Ok(Err(format!("chain {a}..{b}: {why}")));
        let span = minus(&raw[b], &raw[a]);
        let reach = inner(&span, &span);
        if reach.is_zero() {
            return reason("the endpoints of the chain meet in one lattice node");
        }
        if already_straight(chain, &raw, &span, &reach) {
            continue;
        }
        let mut params = Vec::with_capacity(middle.len());
        for v in middle {
            let delta = minus(&exact[v].clone().map(|x| x.mul(&factor)), &raw[a]);
            params.push(divide(&inner(&delta, &span), &reach)?);
        }
        if !increasing(&params) {
            return reason("the chain does not run strictly forward along its endpoint chord");
        }
        for (v, step) in middle.iter().zip(steps(&params, &span)) {
            output.insert(
                v.clone(),
                std::array::from_fn(|i| raw[a][i].add(&step.mul(&span[i]))),
            );
            placed.insert(v);
        }
    }
    clash.extend(placed.intersection(&endpoints).copied());
    if !clash.is_empty() {
        let names = clash
            .into_iter()
            .take(3)
            .map(|id| format!("'{id}'"))
            .collect::<Vec<_>>()
            .join(", ");
        return Ok(Err(format!("vertices [{names}] belong to two declared straight chains, so the chains cannot be placed one at a time")));
    }
    Ok(Ok(output))
}

pub(super) fn displacement(exact: &Coordinates, chart: &Coordinates, scale: i64) -> (usize, Rat) {
    let factor = Rat::from_i64(scale);
    let mut moved = 0;
    let mut max = Rat::zero();
    for (id, p) in chart {
        let delta = minus(&exact[id].clone().map(|x| x.mul(&factor)), p);
        if delta.iter().any(|x| !x.is_zero()) {
            moved += 1;
        }
        for x in delta {
            max = max.max(if x.signum() < 0 { x.neg() } else { x });
        }
    }
    (moved, max)
}
