//! RESOLVE_ALPHAS_NATIVE_V1: `reference.boundary.resolve_component_alphas` on the owner path, whole, in Rust.
//!
//! The answer the owner path reads is the strip instance names (and their certificate kinds) plus the window of requested widths in which no contact changes
//! side; the resolver's diagnostics are not read there. The resolver is one function of the domain's blocking boundary and the strip sources, and the
//! requested width enters it only through the sign of each contact's alpha against it. So the contacts are computed ONCE per (domain, supports, specs) and
//! kept here; a later width re-reads the signs.
//!
//! Same operations as the reference, on the same values:
//! * the continuous support intervals (`_continuous_support_intervals`): consecutive rows whose chart ends meet, whose tangents are collinear and point the
//!   same way and whose normals agree, merged into the first row's frame;
//! * the frame (`SourceContactFrame.ready`): the length `sqrt_of_rational(d.G.d)` and the covectors `G.t`, `G.n` of the unit vectors `v / sqrt(q)` built
//!   straight from the rows' rationals (no SymPy): one term per covector component, the square class written as SymPy writes `sqrt(q)` (the squarefree part
//!   found by trial division below `2^15`, a residual perfect square extracted; a face normal whose `q / q_t` is a rational square reads the tangent's
//!   class), so the terms, hence the integer enclosures that bound the step window, are the reference's;
//! * the contacts of every pair (`cftuv_alpha::contacts`, the leaf the reference already calls), the binary64 prefilter that only proves emptiness, the
//!   128-bit enclosures (`alpha_bounds`), the split / bypass / endpoint decision and `_not_above`.
//!
//! What the reference would compute differently (a SymPy fallback) or refuse is DEFERRED by name, and the reference resolves the domain: a leaf decline, a
//! refusal of the algebra, an alpha of two or more square classes that reaches the event key, a row the supports refuse, a zero source, a domain bound to
//! another chart. The decision itself never guesses.

use crate::{
    binding::Binding, owned::DomainPreparation, supports::PreparedSupports, Index,
};
use cftuv_alpha::{contacts, excludes, radical_entry, rational_entry, Entry, LeafFrame, Radical};
use cftuv_core::num::{self, IBig, UBig};
use cftuv_core::rat::Rat as Q;
use num_bigint::Sign;
use num_rational::BigRational;
use std::collections::HashMap;
use std::sync::{Arc, Mutex, OnceLock};

/// Precision of the contact enclosures (`alpha_bounds.BOUND_PRECISION_BITS`).
const BOUND_BITS: usize = 128;

/// One strip spec of the resolver: its id, the seed's ChainUse and the one front component of that use.
#[derive(Clone, PartialEq, Eq)]
pub struct AlphaSpec {
    pub spec: String,
    pub use_id: String,
    pub component: String,
}

/// The owner path's answer, or why the reference resolves.
pub enum Resolution {
    Names {
        names: Index<String>,
        kinds: Index<Option<String>>,
        /// `(low, high)` of the open window around the requested width in which every contact keeps its side; `None`: a contact's enclosure covers it.
        window: Option<(Q, Option<Q>)>,
    },
    Defer(String),
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Role {
    Outer,
    Hole,
    Barrier,
}

struct ContactFact {
    alpha: Radical,
    bounds: (Q, Q),
    /// `0 < station < length`; `None`: a sign the algebra did not decide (the reference raises when it asks)
    interior: Option<bool>,
    /// a HOLE or EXPLICIT_BARRIER, or a point among the concave vertices of its outer loop
    splits: bool,
    barrier: bool,
}

struct SourceFacts {
    component: String,
    contacts: Vec<ContactFact>,
}

type Plan = Result<Vec<SourceFacts>, String>;

/// The contacts of the last `(supports, specs)` the domain was asked about.
#[derive(Default)]
pub(crate) struct Memo(Mutex<Option<(u64, Vec<AlphaSpec>, Arc<Plan>)>>);

fn rat(value: &BigRational) -> Q {
    let (sign, bytes) = value.numer().to_bytes_le();
    let numerator = num::from_sign_le_bytes(sign == Sign::Minus, &bytes);
    let (_, bytes) = value.denom().to_bytes_le();
    Q::reduced(numerator, UBig::from_le_bytes(&bytes))
}

fn point(value: &[BigRational; 2]) -> (Q, Q) {
    (rat(&value[0]), rat(&value[1]))
}

fn primes() -> &'static [u32] {
    static PRIMES: OnceLock<Vec<u32>> = OnceLock::new();
    PRIMES.get_or_init(|| {
        let limit = 1usize << 15;
        let mut composite = vec![false; limit];
        let mut found = Vec::new();
        for candidate in 2..limit {
            if !composite[candidate] {
                found.push(candidate as u32);
                let mut multiple = candidate * candidate;
                while multiple < limit {
                    composite[multiple] = true;
                    multiple += candidate;
                }
            }
        }
        found
    })
}

/// `(s, k)` with `n = s * k^2` as SymPy's `sqrt` writes it: the primes below `2^15` by trial division (stopping once `p^2` exceeds what is left, which is
/// then prime), and a residual that is itself a perfect square extracted. Measured equal to SymPy's representative on every unit of both corpora.
fn square_class(mut n: UBig) -> (UBig, UBig) {
    let mut free = UBig::ONE;
    let mut root = UBig::ONE;
    for &prime in primes() {
        let p = UBig::from(prime);
        if &p * &p > n {
            break;
        }
        let remainder: u32 = (&n % prime) as u32;
        if remainder != 0 {
            continue;
        }
        let mut exponent = 0u32;
        while (&n % prime) as u32 == 0 {
            n = n / &p;
            exponent += 1;
        }
        for _ in 0..exponent / 2 {
            root = root * &p;
        }
        if exponent % 2 == 1 {
            free = free * &p;
        }
    }
    if !n.is_one() {
        let residual_root = num::isqrt(&n);
        if &residual_root * &residual_root == n {
            root = root * residual_root;
        } else {
            free = free * n;
        }
    }
    (free, root)
}

fn rational_root(value: &Q) -> Option<Q> {
    if value.signum() < 0 {
        return None;
    }
    let numerator = num::magnitude(value.numerator());
    let (top, bottom) = (num::isqrt(&numerator), num::isqrt(value.denominator()));
    (&top * &top == numerator && &bottom * &bottom == *value.denominator()).then(|| Q::reduced(IBig::from(top), bottom))
}

struct Classes(HashMap<UBig, (UBig, UBig)>);

impl Classes {
    /// `G.(v / sqrt(q))` written as `covector_g_native` writes it: one term per component in the square class of `sqrt(base)`, scaled by `1 / root`.
    fn covector(&mut self, gram: &[Q; 4], vector: &(Q, Q), base: &Q, root: &Q) -> Result<(Radical, Radical), String> {
        let product = num::magnitude(base.numerator()) * base.denominator();
        let (free, k) = self.0.entry(product.clone()).or_insert_with(|| square_class(product)).clone();
        // v / sqrt(n/d) = v * k / n * sqrt(s)  with  n * d = s * k^2
        let factor = Q::from_int(IBig::from(k))
            .div(&Q::from_int(base.numerator().clone()))
            .and_then(|value| value.div(root))
            .map_err(|_| "a zero unit square".to_owned())?;
        let component = |first: &Q, second: &Q| {
            let value = first.mul(&vector.0).add(&second.mul(&vector.1)).mul(&factor);
            if value.is_zero() {
                Radical::zero()
            } else {
                Radical::from_terms(vec![(free.clone(), value)])
            }
        };
        Ok((component(&gram[0], &gram[1]), component(&gram[2], &gram[3])))
    }
}

fn gram_dot(gram: &[Q; 4], left: &(Q, Q), right: &(Q, Q)) -> Q {
    let x = gram[0].mul(&right.0).add(&gram[1].mul(&right.1));
    let y = gram[2].mul(&right.0).add(&gram[3].mul(&right.1));
    left.0.mul(&x).add(&left.1.mul(&y))
}

fn cross(left: &(Q, Q), right: &(Q, Q)) -> Q {
    left.0.mul(&right.1).sub(&left.1.mul(&right.0))
}

/// `RadicalSumV1.sqrt_of_rational`.
fn sqrt_of_rational(value: &Q) -> Radical {
    let product = num::magnitude(value.numerator()) * value.denominator();
    let root = num::isqrt(&product);
    if &root * &root == product {
        Radical::rational(Q::reduced(IBig::from(root), value.denominator().clone()))
    } else {
        Radical::from_terms(vec![(product, Q::reduced(IBig::ONE, value.denominator().clone()))])
    }
}

struct Blocking {
    start: (Q, Q),
    end: (Q, Q),
    edge: String,
    role: Role,
    concave: usize,
}

/// One unit row of the supports, in the dashu rationals of the leaf.
struct Row {
    start: (Q, Q),
    end: (Q, Q),
    edge: String,
    tangent: (Q, Q),
    tangent_squared: Q,
    normal: (Q, Q),
    normal_squared: Q,
    face_normal: bool,
}

fn build(domain: &DomainPreparation, supports: &PreparedSupports, specs: &[AlphaSpec]) -> Plan {
    let bound = domain.bound().ok_or("the domain topology is not bound to a chart")?;
    if !Arc::ptr_eq(bound, supports.geometry()) {
        return Err("the domain and the supports are bound to different charts".into());
    }
    let (_, geometry) = domain.ready().map_err(str::to_owned)?;
    let (_, binding): (_, &Binding) = supports.geometry().support_inputs().map_err(str::to_owned)?;
    let chart = &binding.chart;
    let gram = [rat(&binding.gram[0]), rat(&binding.gram[1]), rat(&binding.gram[2]), rat(&binding.gram[3])];
    let at = |id: &str| chart.point(id).map(point).map_err(|failure| failure.detail);
    let mut concave_sets: Vec<Vec<(Q, Q)>> = vec![Vec::new()];
    let mut blocking = Vec::new();
    for outer in &geometry.outer {
        concave_sets.push(outer.concave.iter().map(|id| at(id)).collect::<Result<_, _>>()?);
        let set = concave_sets.len() - 1;
        for segment in &outer.segments {
            blocking.push(Blocking { start: at(&segment.start)?, end: at(&segment.end)?, edge: segment.edge.clone(), role: Role::Outer, concave: set });
        }
    }
    for hole in &geometry.holes {
        for segment in &hole.segments {
            blocking.push(Blocking { start: at(&segment.start)?, end: at(&segment.end)?, edge: segment.edge.clone(), role: Role::Hole, concave: 0 });
        }
    }
    for segment in &geometry.barriers {
        blocking.push(Blocking { start: at(&segment.start)?, end: at(&segment.end)?, edge: segment.edge.clone(), role: Role::Barrier, concave: 0 });
    }
    let mut classes = Classes(HashMap::new());
    let mut sources = Vec::new();
    for spec in specs {
        let rows = supports.unit_rows(&spec.use_id).map_err(|(code, detail)| format!("supports refused {code}: {detail}"))?;
        let rows: Vec<Row> = rows
            .into_iter()
            .map(|row| {
                Ok(Row {
                    start: at(row.chart_start)?,
                    end: at(row.chart_end)?,
                    edge: row.edge.to_owned(),
                    tangent: (rat(&row.tangent.0[0]), rat(&row.tangent.0[1])),
                    tangent_squared: rat(row.tangent.1),
                    normal: (rat(&row.normal.0[0]), rat(&row.normal.0[1])),
                    normal_squared: rat(row.normal.1),
                    face_normal: row.face_normal,
                })
            })
            .collect::<Result<_, String>>()?;
        // `_continuous_support_intervals`: the unit vectors are positive multiples of the rows' vectors, so the signs are the vectors' signs
        let mut groups: Vec<(usize, usize)> = Vec::new();
        for (index, row) in rows.iter().enumerate() {
            if let Some(group) = groups.last_mut() {
                let previous = &rows[group.1];
                let continues = previous.end == row.start
                    && cross(&previous.tangent, &row.tangent).is_zero()
                    && gram_dot(&gram, &previous.tangent, &row.tangent).signum() > 0
                    && cross(&previous.normal, &row.normal).is_zero()
                    && gram_dot(&gram, &previous.normal, &row.normal).signum() > 0;
                if continues {
                    group.1 = index;
                    continue;
                }
            }
            groups.push((index, index));
        }
        for (first, last) in groups {
            let head = &rows[first];
            let origin = head.start.clone();
            let end = rows[last].end.clone();
            let difference = (end.0.sub(&origin.0), end.1.sub(&origin.1));
            let squared = gram_dot(&gram, &difference, &difference);
            if squared.signum() <= 0 {
                return Err("zero vector has no metric length".into());
            }
            let length = sqrt_of_rational(&squared);
            let one = Q::one();
            let tangent = classes.covector(&gram, &head.tangent, &head.tangent_squared, &one)?;
            let normal = if head.face_normal {
                match head.normal_squared.div(&head.tangent_squared).ok().as_ref().and_then(rational_root) {
                    Some(root) => classes.covector(&gram, &head.normal, &head.tangent_squared, &root)?,
                    None => classes.covector(&gram, &head.normal, &head.normal_squared, &one)?,
                }
            } else {
                classes.covector(&gram, &head.normal, &head.normal_squared, &one)?
            };
            let floats: Option<[Entry; 7]> = (|| {
                Some([
                    rational_entry(&origin.0)?,
                    rational_entry(&origin.1)?,
                    radical_entry(&tangent.0)?,
                    radical_entry(&tangent.1)?,
                    radical_entry(&normal.0)?,
                    radical_entry(&normal.1)?,
                    radical_entry(&length)?,
                ])
            })();
            let frame = LeafFrame { origin: &origin, length: &length, tangent: &tangent, normal: &normal };
            let mut found = Vec::new();
            for boundary in blocking.iter().filter(|boundary| boundary.edge != head.edge) {
                if let Some(floats) = &floats {
                    if excludes(floats, [&boundary.start.0, &boundary.start.1], [&boundary.end.0, &boundary.end.1]) {
                        continue;
                    }
                }
                let pair = contacts(&frame, &boundary.start, &boundary.end).map_err(|decline| format!("the contact leaf declined: {}", decline.reason()))?;
                for contact in pair {
                    let interior = (|| {
                        Some(contact.station.signum().ok()? > 0 && contact.station.sub(&length).signum().ok()? < 0)
                    })();
                    let splits = match boundary.role {
                        Role::Hole | Role::Barrier => true,
                        Role::Outer => {
                            let set = &concave_sets[boundary.concave];
                            !set.is_empty() && {
                                let x = cftuv_alpha::parse_rational_text(&contact.x);
                                let y = cftuv_alpha::parse_rational_text(&contact.y);
                                match (x, y) {
                                    (Some(x), Some(y)) => set.iter().any(|vertex| vertex.0 == x && vertex.1 == y),
                                    _ => return Err("a contact point is not rational".into()),
                                }
                            }
                        }
                    };
                    let bounds = match contact.alpha.as_rational() {
                        Some(value) => (value.clone(), value),
                        None => contact.alpha.enclosure(BOUND_BITS),
                    };
                    found.push(ContactFact { alpha: contact.alpha, bounds, interior, splits, barrier: boundary.role == Role::Barrier });
                }
            }
            sources.push(SourceFacts { component: spec.component.clone(), contacts: found });
        }
    }
    Ok(sources)
}

/// `sign_against`: the enclosure decides when the requested width is outside it, the exact sign otherwise.
fn sign_against(fact: &ContactFact, requested: &Q) -> Result<i8, String> {
    if &fact.bounds.0 > requested {
        return Ok(1);
    }
    if &fact.bounds.1 < requested {
        return Ok(-1);
    }
    sign(&fact.alpha.sub(&Radical::rational(requested.clone())))
}

fn sign(value: &Radical) -> Result<i8, String> {
    value.signum().map_err(|_| "a sign the algebra did not decide".to_owned())
}

fn decide(domain: &DomainPreparation, plan: &[SourceFacts], requested: &Q, requested_text: &str) -> Result<Resolution, String> {
    let mut effective: Index<(Radical, String)> = Index::new();
    let (mut low, mut high, mut covered) = (Q::zero(), None::<Q>, false);
    for source in plan {
        let mut best_split: Option<&ContactFact> = None;
        let mut best_bypass: Option<&ContactFact> = None;
        let mut endpoints: Vec<&ContactFact> = Vec::new();
        for fact in &source.contacts {
            if fact.alpha.terms().is_empty() {
                continue;
            }
            // the step window: `_contact_window` over the trace of every contact whose side was asked
            if &fact.bounds.0 <= requested && requested <= &fact.bounds.1 {
                covered = true;
            } else if &fact.bounds.1 < requested {
                if fact.bounds.1 > low {
                    low = fact.bounds.1.clone();
                }
            } else if high.as_ref().is_none_or(|value| &fact.bounds.0 < value) {
                high = Some(fact.bounds.0.clone());
            }
            let side = sign_against(fact, requested)?;
            if side > 0 {
                continue;
            }
            // `ExactScalar.canonical(alpha)` of the event key
            fact.alpha.canonical_text().ok_or("an alpha of two or more square classes has no canonical text")?;
            let interior = fact.interior.ok_or("a station sign the algebra did not decide")?;
            if interior && fact.splits {
                let better = match best_split {
                    None => true,
                    Some(best) => sign(&fact.alpha.sub(&best.alpha))? < 0,
                };
                if better {
                    best_split = Some(fact);
                }
            } else if fact.barrier && !interior && side < 0 {
                let better = match best_bypass {
                    None => true,
                    Some(best) => sign(&fact.alpha.sub(&best.alpha))? < 0,
                };
                if better {
                    best_bypass = Some(fact);
                }
            } else {
                endpoints.push(fact);
            }
        }
        let chosen = match (best_bypass, best_split) {
            (Some(bypass), None) => Some(bypass),
            (Some(bypass), Some(split)) => Some(if sign(&bypass.alpha.sub(&split.alpha))? < 0 { bypass } else { split }),
            (None, split) => split,
        };
        if let Some(fact) = chosen {
            let current = effective.get(&source.component).map(|(value, _)| value.clone()).unwrap_or_else(|| Radical::rational(requested.clone()));
            if sign(&fact.alpha.sub(&current))? <= 0 {
                let text = fact.alpha.canonical_text().ok_or("an alpha of two or more square classes has no canonical text")?;
                effective.insert(source.component.clone(), (fact.alpha.clone(), text));
            }
        } else {
            // the endpoint events are sorted and compared by exact signs: a sign that refuses is the reference's exception
            for (index, first) in endpoints.iter().enumerate() {
                for second in &endpoints[index + 1..] {
                    sign(&first.alpha.sub(&second.alpha))?;
                }
            }
        }
    }
    let texts: Index<String> = effective.into_iter().map(|(component, (_, text))| (component, text)).collect();
    let (names, kinds) = domain.strip_instances(requested_text, &texts).map_err(str::to_owned)?;
    Ok(Resolution::Names { names, kinds, window: (!covered).then_some((low, high)) })
}

impl DomainPreparation {
    /// RESOLVE_ALPHAS_NATIVE_V1: the strip instance names at `requested` (`requested_text` is its `ExactScalar` text) with their certificate kinds and the
    /// step window, or `Defer` and why. The contacts are kept for the next width of the same supports and specs.
    pub fn resolve_alphas(&self, supports: &PreparedSupports, specs: &[AlphaSpec], requested: &Q, requested_text: &str) -> Resolution {
        let plan = {
            let mut memo = self.alphas().0.lock().unwrap_or_else(|poisoned| poisoned.into_inner());
            match memo.as_ref() {
                Some((id, kept, plan)) if *id == supports.id() && kept.as_slice() == specs => Arc::clone(plan),
                _ => {
                    let plan = Arc::new(build(self, supports, specs));
                    *memo = Some((supports.id(), specs.to_vec(), Arc::clone(&plan)));
                    plan
                }
            }
        };
        match plan.as_ref() {
            Ok(sources) => decide(self, sources, requested, requested_text).unwrap_or_else(Resolution::Defer),
            Err(why) => Resolution::Defer(why.clone()),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_square_class_is_sympys() {
        // 7/3 -> n*d = 21: squarefree
        assert_eq!(square_class(UBig::from(21u8)), (UBig::from(21u8), UBig::ONE));
        // 2310/676 reduced is 1155/338: n*d = 390390 = 2310 * 13^2
        assert_eq!(square_class(UBig::from(390390u32)), (UBig::from(2310u32), UBig::from(13u8)));
        // a perfect square residual of a large prime is extracted
        let p = UBig::from(1_000_003u32);
        assert_eq!(square_class(&p * &p * UBig::from(3u8)), (UBig::from(3u8), p.clone()));
        // a residual prime above 2^15 is kept
        assert_eq!(square_class(&p * UBig::from(4u8)), (p, UBig::from(2u8)));
        assert_eq!(square_class(UBig::ONE), (UBig::ONE, UBig::ONE));
    }

    #[test]
    fn the_sympy_factorint_defect_radicand_has_a_square_class() {
        // SymPy 1.14 `sqrt(Rational(93327806016, 850593689074072711657))` raises in `factorint` (ORACLE_SYMPY_FACTORINT); the class is still written
        let n: UBig = "93327806016".parse().unwrap();
        let d: UBig = "850593689074072711657".parse().unwrap();
        let product = &n * &d;
        let (free, root) = square_class(product.clone());
        assert_eq!(&free * &root * &root, product);
        for &prime in primes() {
            let square = UBig::from(prime) * UBig::from(prime);
            assert!((&free % &square) != UBig::ZERO, "{prime}^2 divides the class");
        }
    }

    #[test]
    fn the_length_is_sqrt_of_rational() {
        let q = |n: i64, d: i64| Q::new(IBig::from(n), IBig::from(d)).unwrap();
        assert_eq!(sqrt_of_rational(&q(9, 4)), Radical::rational(q(3, 2)));
        // 7/3: radicand 21, coefficient 1/3
        assert_eq!(sqrt_of_rational(&q(7, 3)).terms(), &[(UBig::from(21u8), q(1, 3))]);
    }

    #[test]
    fn a_face_normal_of_a_square_ratio_reads_the_tangent_class() {
        let q = |n: i64, d: i64| Q::new(IBig::from(n), IBig::from(d)).unwrap();
        let gram = [q(1, 1), q(0, 1), q(0, 1), q(1, 1)];
        let mut classes = Classes(HashMap::new());
        // tangent (1, 2), |t|^2 = 5: G.t / sqrt(5) = (1/5, 2/5) sqrt(5)
        let (x, y) = classes.covector(&gram, &(q(1, 1), q(2, 1)), &q(5, 1), &Q::one()).unwrap();
        assert_eq!(x.terms(), &[(UBig::from(5u8), q(1, 5))]);
        assert_eq!(y.terms(), &[(UBig::from(5u8), q(2, 5))]);
        // normal (-2, 1)*3 with |n|^2 = 45 = 9 * 5: root 3 over the tangent's class
        let (x, _) = classes.covector(&gram, &(q(-6, 1), q(3, 1)), &q(5, 1), &q(3, 1)).unwrap();
        assert_eq!(x.terms(), &[(UBig::from(5u8), q(-2, 5))]);
    }
}
