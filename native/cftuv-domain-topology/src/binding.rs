use crate::{chart::Chart, Index};
use cftuv_core::{
    num::{magnitude_le_bytes, to_sign_le_bytes},
    rat::Rat as Exact,
};
use num_bigint::BigInt as Int;
use num_integer::Integer;
use num_rational::BigRational as Rat;
use num_traits::{One, Signed, ToPrimitive, Zero};
use serde::Deserialize;
use serde_json::{json, Value};
use std::collections::BTreeSet;

type Pair = [Rat; 2];
type Node = [Int; 2];
type RatioWire = [String; 2];
type Result<T> = std::result::Result<T, Refusal>;
const MAX_POWER: u32 = 8;

#[derive(Deserialize)]
struct Facts {
    scale: Value,
    band: bool,
    gram: [RatioWire; 4],
    points: Index<[RatioWire; 2]>,
}

pub(super) struct Refusal(pub(super) &'static str, pub(super) String);

/// Source coordinates before the evaluation binding and before any refinement.
pub struct Metric<'a> {
    pub base_scale: i64,
    pub band: bool,
    pub gram: &'a [Exact; 4],
    pub coordinates: &'a [(String, Exact, Exact)],
}

pub struct StraightAssignment {
    pub ordinal: i64,
    pub vertex: String,
    pub projection: Exact,
    pub selected: i64,
    pub node: (i64, i64),
}

pub struct StraightChain {
    pub id: String,
    pub span: i64,
    pub start: (i64, i64),
    pub direction: (i64, i64),
    pub assignments: Vec<StraightAssignment>,
}

pub struct StraightBinding {
    pub power: u32,
    pub chains: Vec<StraightChain>,
}

pub(crate) fn big(value: &Exact) -> Rat {
    use num_bigint::Sign::{Minus, Plus};
    let (negative, limbs) = to_sign_le_bytes(value.numerator());
    Rat::new_raw(
        Int::from_bytes_le(if negative { Minus } else { Plus }, &limbs),
        Int::from_bytes_le(Plus, &magnitude_le_bytes(value.denominator())),
    )
}

fn narrow(n: &Int) -> Result<i64> {
    n.to_i64()
        .ok_or_else(|| Refusal::invalid("straight-chain coordinate outside lattice range"))
}

fn small_pair([x, y]: &Node) -> Result<(i64, i64)> {
    Ok((narrow(x)?, narrow(y)?))
}
impl Refusal {
    fn invalid(detail: &str) -> Self {
        Self("EvaluationGeometryBindingInvalid", detail.to_owned())
    }
    fn named(class: &'static str, detail: &'static str) -> Self {
        Self(class, detail.to_owned())
    }
    pub(super) fn response(&self) -> Value {
        json!({"outcome":"REFUSED","code":self.0,"detail":self.1})
    }
}

pub(super) struct Binding {
    pub(super) chart: Chart,
    pub(super) source: Chart,
    pub(super) gram: [Rat; 4],
    pub(super) response: Option<Value>,
    pub(super) straight: Option<StraightBinding>,
    pub(super) scale: Int,
    pub(super) residual: Rat,
}

fn ratio(wire: &RatioWire) -> Result<Rat> {
    crate::chart::ratio(&wire[0], &wire[1])
        .ok_or_else(|| Refusal::invalid("invalid rational metric fact"))
}
fn r(value: &Rat) -> RatioWire {
    [value.numer().to_string(), value.denom().to_string()]
}
fn pair(value: &Pair) -> [RatioWire; 2] {
    [r(&value[0]), r(&value[1])]
}
fn node(value: &Node) -> [String; 2] {
    [value[0].to_string(), value[1].to_string()]
}
fn delta(a: &Pair, b: &Pair) -> Pair {
    [&a[0] - &b[0], &a[1] - &b[1]]
}
fn gram_dot(a: &Pair, b: &Pair, gram: &[Rat; 4]) -> Rat {
    &a[0] * (&gram[0] * &b[0] + &gram[1] * &b[1]) + &a[1] * (&gram[2] * &b[0] + &gram[3] * &b[1])
}
fn half_up(x: &Rat) -> Int {
    (x.numer() * 2u8 + x.denom()).div_floor(&(x.denom() * 2u8))
}
fn coordinate(n: &Node, scale: &Int) -> Pair {
    n.each_ref().map(|v| Rat::new(v.clone(), scale.clone()))
}

struct Chain<'a> {
    id: &'a str,
    ids: &'a [String],
    direction: Node,
    start: Node,
    end: Node,
    span: Int,
}

impl<'a> Chain<'a> {
    fn read(
        id: &'a str,
        ids: &'a [String],
        source: &Index<Pair>,
        base: &Index<Node>,
    ) -> Result<Self> {
        if ids.iter().any(|id| !source.contains_key(id)) {
            return Err(Refusal::invalid(
                "declared straight chain references an unbound source vertex",
            ));
        }
        let first = &ids[0];
        let last = &ids[ids.len() - 1];
        let chord = delta(&source[last], &source[first]);
        if chord.iter().all(Zero::is_zero) {
            return Err(Refusal::named(
                "SourceDeclaredStraightEndpointsCoincide",
                "SOURCE_DECLARED_STRAIGHT_ENDPOINTS_COINCIDE",
            ));
        }
        for vertex in &ids[1..ids.len() - 1] {
            let d = delta(&source[vertex], &source[first]);
            if &chord[0] * &d[1] != &chord[1] * &d[0] {
                return Err(Refusal::named(
                    "SourceDeclaredStraightChainIsNotLinear",
                    "SOURCE_DECLARED_STRAIGHT_CHAIN_IS_NOT_LINEAR",
                ));
            }
        }
        let (start, end) = (&base[first], &base[last]);
        let dx = &end[0] - &start[0];
        let dy = &end[1] - &start[1];
        let span = dx.gcd(&dy);
        if span.is_zero() {
            return Err(Refusal::invalid(
                "declared straight chain base-bound endpoints coincide",
            ));
        }
        Ok(Self {
            id,
            ids,
            direction: [dx / &span, dy / &span],
            span,
            start: start.clone(),
            end: end.clone(),
        })
    }

    fn assignments(
        &self,
        source: &Index<Pair>,
        scale: &Int,
        factor: &Int,
        gram: &[Rat; 4],
    ) -> Result<Vec<Assignment>> {
        let anchor = self.start.each_ref().map(|v| v * factor);
        let endpoint = &self.span * factor;
        let direction = self.direction.clone().map(Rat::from_integer);
        let norm = gram_dot(&direction, &direction, gram);
        if norm <= Rat::zero() {
            return Err(Refusal::invalid(
                "straight-chain direction has non-positive Gram norm",
            ));
        }
        let half_gram = &norm / (scale * scale * 4u8);
        let mut previous = Int::zero();
        let mut assignments = Vec::new();
        for ordinal in 1..self.ids.len() - 1 {
            let vertex = &self.ids[ordinal];
            let p = &source[vertex];
            let offset: Pair = std::array::from_fn(|i| &p[i] * scale - &anchor[i]);
            let projection = gram_dot(&direction, &offset, gram) / &norm;
            let nearest = half_up(&projection);
            let lo = previous + 1u8;
            let hi = &endpoint - (self.ids.len() - 1 - ordinal);
            let selected = nearest.clone().clamp(lo.clone(), hi.clone());
            let assigned: Node =
                std::array::from_fn(|i| &anchor[i] + &selected * &self.direction[i]);
            let displacement = delta(&coordinate(&assigned, scale), p);
            let cost = gram_dot(&displacement, &displacement, gram);
            let longitudinal = (&projection - &selected).abs();
            let clamped = selected != nearest;
            let excess = clamped && (cost > half_gram || &longitudinal * Int::from(2) > Rat::one());
            previous = selected.clone();
            assignments.push(Assignment {
                ordinal,
                vertex: vertex.clone(),
                lo,
                hi,
                projection,
                nearest,
                selected,
                assigned,
                displacement,
                cost,
                half_gram: half_gram.clone(),
                longitudinal,
                clamped,
                excess,
            });
        }
        Ok(assignments)
    }
}

struct Assignment {
    ordinal: usize,
    vertex: String,
    lo: Int,
    hi: Int,
    projection: Rat,
    nearest: Int,
    selected: Int,
    assigned: Node,
    displacement: Pair,
    cost: Rat,
    half_gram: Rat,
    longitudinal: Rat,
    clamped: bool,
    excess: bool,
}
impl Assignment {
    fn wire(&self) -> Value {
        json!({
            "ordinal":self.ordinal,"source_vertex_id":self.vertex,"lower_k":self.lo.to_string(),
            "upper_k":self.hi.to_string(),"projection_k_gram": r(&self.projection),
            "unconstrained_canonical_k":self.nearest.to_string(),"selected_k":self.selected.to_string(),
            "clamped":self.clamped,"disposition":if self.clamped {"CLAMPED_WITHIN_HALF_STEP"}else{"UNCLAMPED_WITHIN_HALF_STEP"},
            "assigned_refined_node":node(&self.assigned),"exact_offset_from_source":pair(&self.displacement),
            "exact_gram_displacement_squared":r(&self.cost),"half_step_gram_squared_bound":r(&self.half_gram),
            "exact_longitudinal_displacement_k":r(&self.longitudinal),"longitudinal_half_step_bound_k":["1","2"]
        })
    }
}

// Python's .6g spelling for the existing human-readable refusal fields.
fn six_digits(x: f64) -> String {
    if x == 0.0 {
        return "0".into();
    }
    if !x.is_finite() {
        return x.to_string();
    }
    let scientific = format!("{x:.5e}");
    let (mantissa, exp) = scientific.split_once('e').unwrap();
    let exp: i32 = exp.parse().unwrap();
    if !(-4..6).contains(&exp) {
        format!(
            "{}e{:+03}",
            mantissa.trim_end_matches('0').trim_end_matches('.'),
            exp
        )
    } else {
        let digits = (5 - exp) as usize;
        let text = format!("{x:.digits$}");
        if digits == 0 {
            text
        } else {
            text.trim_end_matches('0').trim_end_matches('.').to_owned()
        }
    }
}

fn refine(
    chains: &[Chain],
    source: &Index<Pair>,
    base_scale: &Int,
    gram: &[Rat; 4],
) -> Result<(u32, Vec<Vec<Assignment>>)> {
    for power in 0..=MAX_POWER {
        let factor = Int::one() << power;
        if chains
            .iter()
            .any(|c| &c.span * &factor < Int::from(c.ids.len() - 1))
        {
            continue;
        }
        let scale = base_scale * &factor;
        let assignments = chains
            .iter()
            .map(|c| c.assignments(source, &scale, &factor, gram))
            .collect::<Result<Vec<_>>>()?;
        let mut count = 0;
        let mut worst: Option<(&str, &Assignment)> = None;
        for (chain, rows) in chains.iter().zip(&assignments) {
            for row in rows.iter().filter(|a| a.excess) {
                count += 1;
                if worst.is_none_or(|(_, w)| row.cost > w.cost) {
                    worst = Some((chain.id, row));
                }
            }
        }
        if let Some((id, w)) = worst {
            if power == MAX_POWER {
                let x = |v: &Rat| v.to_f64().unwrap_or(f64::INFINITY);
                return Err(Refusal("ChainStraightBindingDisplacementExceeded",format!(
                    "CHAIN_STRAIGHT_BINDING_DISPLACEMENT_EXCEEDED: {count} internal vertices stay clamped beyond the half step at the refinement ceiling r={power}; worst {} on {id}: selected k={} for unconstrained k={} in [{}, {}], Gram displacement {} against the half-step bound {} (chart units), longitudinal {} k",
                    w.vertex,w.selected,w.nearest,w.lo,w.hi,six_digits(x(&w.cost).sqrt()),six_digits(x(&w.half_gram).sqrt()),six_digits(x(&w.longitudinal)))));
            }
        } else {
            return Ok((power, assignments));
        }
    }
    Err(Refusal::named(
        "EvaluationGeometryRefinementBudgetExhausted",
        "REFINEMENT_BUDGET_EXHAUSTED",
    ))
}

pub(super) fn bind(chains: &Index<Vec<String>>, input: &[u8]) -> Result<Binding> {
    let facts: Facts = serde_json::from_slice(input)
        .map_err(|_| Refusal::invalid("invalid evaluation geometry metric facts"))?;
    let base_scale: Int = facts
        .scale
        .as_str()
        .map(str::to_owned)
        .unwrap_or_else(|| facts.scale.to_string())
        .parse()
        .map_err(|_| Refusal::invalid("invalid evaluation geometry lattice scale"))?;
    if base_scale <= Int::zero() {
        return Err(Refusal::invalid(
            "invalid evaluation geometry lattice scale",
        ));
    }
    let [g00, g01, g10, g11] = &facts.gram;
    let gram = [ratio(g00)?, ratio(g01)?, ratio(g10)?, ratio(g11)?];
    let source = facts
        .points
        .into_iter()
        .map(|(id, [x, y])| Ok((id, [ratio(&x)?, ratio(&y)?])))
        .collect::<Result<_>>()?;
    bind_chart(chains, base_scale, facts.band, gram, source, true)
}

pub(super) fn on_metric(chains: &Index<Vec<String>>, metric: Metric<'_>) -> Result<Binding> {
    if metric.base_scale <= 0 {
        return Err(Refusal::invalid(
            "invalid evaluation geometry lattice scale",
        ));
    }
    let mut source = Index::new();
    for (id, x, y) in metric.coordinates {
        if source.insert(id.clone(), [big(x), big(y)]).is_some() {
            return Err(Refusal::invalid("duplicate evaluation geometry vertex"));
        }
    }
    bind_chart(
        chains,
        metric.base_scale.into(),
        metric.band,
        metric.gram.each_ref().map(big),
        source,
        false,
    )
}

fn bind_chart(
    chains: &Index<Vec<String>>,
    base_scale: Int,
    band: bool,
    gram: [Rat; 4],
    source: Index<Pair>,
    export: bool,
) -> Result<Binding> {
    let base = source
        .iter()
        .map(|(id, p)| {
            (
                id.clone(),
                p.each_ref().map(|v| half_up(&(v * &base_scale))),
            )
        })
        .collect();
    let chains = chains
        .iter()
        .filter(|(_, ids)| !band || ids.iter().all(|v| source.contains_key(v)))
        .map(|(id, ids)| Chain::read(id, ids, &source, &base))
        .collect::<Result<Vec<_>>>()?;
    let v2 = !chains.is_empty();
    let (power, assignments) = refine(&chains, &source, &base_scale, &gram)?;
    let factor = Int::one() << power;
    let scale = &base_scale * &factor;
    let mut memberships = Index::<BTreeSet<&str>>::new();
    let mut internals = Index::new();
    let mut bindings = Index::new();
    let mut deficits = Index::new();
    let mut straight = (v2 && !export).then(|| StraightBinding {
        power,
        chains: Vec::with_capacity(chains.len()),
    });
    for (chain, rows) in chains.iter().zip(&assignments) {
        for id in chain.ids {
            memberships.entry(id.clone()).or_default().insert(chain.id);
        }
        for row in rows {
            if internals
                .insert(row.vertex.clone(), &row.assigned)
                .is_some()
            {
                return Err(Refusal::invalid(
                    "source vertex has multiple straight-chain internal authorities",
                ));
            }
        }
        let endpoint = &chain.span * &factor;
        if let Some(typed) = &mut straight {
            typed.chains.push(StraightChain {
                id: chain.id.to_owned(),
                span: narrow(&endpoint)?,
                start: small_pair(&chain.start)?,
                direction: small_pair(&chain.direction)?,
                assignments: rows
                    .iter()
                    .map(|row| {
                        Ok(StraightAssignment {
                            ordinal: row.ordinal as i64,
                            vertex: row.vertex.clone(),
                            projection: crate::bridge::exact_ratio(&row.projection),
                            selected: narrow(&row.selected)?,
                            node: small_pair(&row.assigned)?,
                        })
                    })
                    .collect::<Result<_>>()?,
            });
            continue;
        }
        if power > 0 {
            let previous = &endpoint / 2u8;
            let capacity = Int::from(chain.ids.len() - 1);
            if previous < capacity {
                deficits.insert(chain.id.to_owned(),json!({"previous_refinement_power":power-1,
                    "previous_endpoint_span_k":previous.to_string(),"capacity_required":capacity.to_string(),
                    "exact_deficit":(capacity-previous).to_string()}));
            }
        }
        bindings.insert(chain.id.to_owned(),json!({"ordered_source_vertex_ids":chain.ids,"primitive_direction":node(&chain.direction),
            "base_start_node":node(&chain.start),"base_end_node":node(&chain.end),"base_endpoint_span_k":chain.span.to_string(),
            "refined_endpoint_span_k":endpoint.to_string(),"internal_assignments":rows.iter().map(Assignment::wire).collect::<Vec<_>>() }));
    }
    if internals.keys().any(|v| memberships[v].len() != 1) {
        return Err(Refusal::invalid(
            "straight-chain endpoint and internal authorities overlap",
        ));
    }
    let mut chart = Index::new();
    let mut raw_chart = Index::new();
    let mut vertices = Index::new();
    let mut authorities = Index::new();
    let mut residual = Rat::zero();
    for (id, p) in source {
        let base_node = &base[&id];
        let base_point = coordinate(base_node, &base_scale);
        let default_node = base_node.each_ref().map(|v| v * &factor);
        let internal = internals.get(&id).copied();
        let assigned = internal.unwrap_or(&default_node);
        let assigned_point = if internal.is_some() {
            coordinate(assigned, &scale)
        } else {
            base_point.clone()
        };
        let offset = delta(&assigned_point, &p);
        residual = residual.max(offset[0].abs()).max(offset[1].abs());
        if !export {
            raw_chart.insert(id.clone(), p);
            chart.insert(id, assigned_point);
            continue;
        }
        let wire = pair(&assigned_point);
        if v2 {
            let chains = memberships.get(&id).cloned().unwrap_or_default();
            let authority = if internal.is_some() {
                "CHAIN_STRAIGHT_INTERNAL_REFINED_V2"
            } else if chains.is_empty() {
                "BASE_BOUND_NON_CHAIN_V1"
            } else {
                "BASE_BOUND_ENDPOINT_V1"
            };
            authorities.insert(id.clone(),json!({"authority":authority,"physical_chain_ids":chains,
                "source_domain_coordinate":pair(&p),"base_bound_node":node(base_node),"base_bound_coordinate":pair(&base_point),
                "assigned_refined_node":node(assigned),"assigned_domain_coordinate":wire,"exact_offset_from_source":pair(&offset)}));
        }
        vertices.insert(id.clone(), wire);
        raw_chart.insert(id.clone(), p);
        chart.insert(id, assigned_point);
    }
    let response = export.then(|| json!({"outcome":"EXACT","power":v2.then_some(power),"vertices":vertices,"authorities":authorities,
        "chains":bindings,"deficits":deficits,"residual":r(&residual)}));
    Ok(Binding {
        chart: Chart(chart),
        source: Chart(raw_chart),
        gram,
        response,
        straight,
        scale,
        residual,
    })
}
