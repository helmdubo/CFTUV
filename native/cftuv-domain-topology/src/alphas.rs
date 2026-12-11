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
//!   straight from the rows' rationals (no SymPy): one term per covector component, its radicand the one SymPy 1.14 writes for `sqrt(q)` (SQUARE_CLASS_SYMPY_V1:
//!   `Rational._eval_power` takes the numerator and the denominator apart, `Integer._eval_power` reads a perfect square, `_perfect_power` or
//!   `factorint(limit=2**15)` - trial division with its 600-miss stop, prime and perfect-power checks of any exponent, a composite it cannot split kept
//!   whole - and evaluates the root of the odd part again; `Mul.flatten` multiplies the two radicands of a product, as of a face normal
//!   `x / sqrt(q_t) / sqrt(q / q_t)`, and evaluates again), so the terms, hence the integer enclosures that bound the step window, are the reference's
//!   in a process whose SymPy factor cache knows no factor of the radicand. After a Fermat split both parts must factor into primes within the same
//!   limit. A composite left in either part would make SymPy 1.14 raise (ORACLE_SYMPY_FACTORINT), so the domain defers;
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

/// `limit` of `Integer(m).factors(limit=2**15)` in `Integer._eval_power`.
const LIMIT: u64 = 1 << 15;
/// `fail_max` of `factorint`'s first trial division.
const FAIL_MAX: u32 = 600;
/// A part of a Fermat split has a composite residual. SymPy 1.14's `factor_cache.add` rejects it (ORACLE_SYMPY_FACTORINT).
const FERMAT_SPLIT: &str = "SQUARE_CLASS_FERMAT_SPLIT";
/// `Integer._eval_power` would recurse deeper than any radicand of a unit row needs.
const RECURSION: &str = "SQUARE_CLASS_RECURSION";

/// `(factor, exponent)` in the order SymPy's `factorint` dict collects them.
type Factors = Vec<(UBig, u32)>;

fn prime(n: &UBig) -> bool {
    // Below 2^78 the canonicalizer's fixed bases are a proof. Above that it also requires the reference's Baillie-PSW test.
    cftuv_canon::factor::is_prime(n, &mut cftuv_canon::WorkBudget::unlimited()).unwrap_or(false)
}

/// `(base, exponent)` with `n = base^exponent`, the exponent maximal and at least 2: `_perfect_power` (exactly; SymPy's float shortcut is
/// taken only where it is exact). A prime below `2^8` that divides `n` limits the exponent to divisors of its multiplicity.
fn perfect_power(n: &UBig) -> Option<(UBig, u32)> {
    if *n <= UBig::from(3u8) {
        return None;
    }
    let (mut base, mut exponent) = (n.clone(), 1u32);
    'root: loop {
        let mut multiplicity = None;
        for &p in primes().iter().take_while(|&&p| p < 256) {
            if (&base % p) == 0 {
                let mut rest = base.clone() / p;
                let mut count = 1u32;
                while (&rest % p) == 0 {
                    rest = rest / p;
                    count += 1;
                }
                multiplicity = Some(count);
                break;
            }
        }
        if multiplicity == Some(1) {
            break;
        }
        let bound = num::bit_length(&base) / if multiplicity.is_some() { 1 } else { 8 };
        for &p in primes().iter().take_while(|&&p| (p as usize) <= bound) {
            if multiplicity.is_some_and(|count| count % p != 0) {
                continue;
            }
            let root = base.nth_root(p as usize);
            if root.pow(p as usize) == base {
                base = root;
                exponent *= p;
                continue 'root;
            }
        }
        break;
    }
    (exponent > 1).then_some((base, exponent))
}

/// `_factorint_small(factors, n, limit, fail_max)`: trial division by 2, 3 and `6k +- 1` until `fail_max` misses in a row; `next == 0` when
/// what is left is 1 or a prime.
fn factorint_small(mut n: UBig, limit: u64) -> (Factors, UBig, u64) {
    let mut factors = Factors::new();
    let done = |n: UBig, d: u64| if UBig::from(d * d) <= n { (n, d) } else { (n, 0) };
    let limit2 = UBig::from(limit * limit);
    let threshold = |n: &UBig| if *n < limit2 { u64::try_from(n).unwrap_or(u64::MAX) } else { limit * limit };
    let mut threshold2 = threshold(&n);
    if let Some(zeros) = n.trailing_zeros().filter(|&zeros| zeros > 0) {
        factors.push((UBig::from(2u8), zeros as u32));
        n >>= zeros;
        threshold2 = threshold(&n);
    }
    if threshold2 < 9 {
        let (n, d) = done(n, 3);
        return (factors, n, d);
    }
    let divide = |n: &mut UBig, d: u64, factors: &mut Factors| {
        let mut count = 0u32;
        while (&*n % d) == 0 {
            *n = n.clone() / d;
            count += 1;
        }
        factors.push((UBig::from(d), count));
    };
    if (&n % 3u64) == 0 {
        divide(&mut n, 3, &mut factors);
        threshold2 = threshold(&n);
    }
    if threshold2 < 25 {
        let (n, d) = done(n, 5);
        return (factors, n, d);
    }
    let (mut next, mut fails) = (5u64, 0u32);
    while fails < FAIL_MAX {
        for step in [2u64, 4] {
            if (&n % next) != 0 {
                fails += 1;
            } else {
                divide(&mut n, next, &mut factors);
                fails = 0;
                threshold2 = threshold(&n);
            }
            next += step;
            if threshold2 < next * next {
                let (n, d) = done(n, next);
                return (factors, n, d);
            }
        }
    }
    let (n, d) = done(n, next);
    (factors, n, d)
}

/// `_check_termination`: `true` when `n` is 1, a prime or a perfect power, its factors collected.
fn check_termination(factors: &mut Factors, n: &UBig, next: u64) -> Result<bool, &'static str> {
    if n.is_one() {
        return Ok(true);
    }
    let square = UBig::from(next) * UBig::from(next);
    if *n < square || prime(n) {
        factors.push((n.clone(), 1));
        return Ok(true);
    }
    let Some((base, exponent)) = perfect_power(n) else {
        return Ok(false);
    };
    if base < square || prime(&base) {
        factors.push((base, exponent));
    } else {
        factors.extend(factorint(&base)?.into_iter().map(|(factor, inner)| (factor, exponent * inner)));
    }
    Ok(true)
}

/// `factorint(n, limit=2**15)` without Pollard rho, p-1 or ECM (`Integer.factors` disables them; a limit disables ECM), with a factor cache that
/// knows no factor of `n`. A factor it cannot split stays whole unless it occurs within a Fermat split.
fn factorint(n: &UBig) -> Result<Factors, &'static str> {
    if *n < UBig::from(10u8) {
        let pairs: Vec<(u8, u32)> = match u8::try_from(n).unwrap_or(0) {
            0 => vec![(0, 1)],
            1 => vec![],
            4 => vec![(2, 2)],
            6 => vec![(2, 1), (3, 1)],
            8 => vec![(2, 3)],
            9 => vec![(3, 2)],
            prime => vec![(prime, 1)],
        };
        return Ok(pairs.into_iter().map(|(factor, exponent)| (UBig::from(factor), exponent)).collect());
    }
    let (mut factors, mut n, next) = factorint_small(n.clone(), LIMIT);
    if next == 0 {
        if !n.is_one() {
            factors.push((n, 1));
        }
        return Ok(factors);
    }
    if next > LIMIT {
        if !check_termination(&mut factors, &n, next)? && !n.is_one() {
            factors.push((n, 1));
        }
        return Ok(factors);
    }
    if check_termination(&mut factors, &n, next)? {
        return Ok(factors);
    }
    // Fermat: three steps from `isqrt(n) + 1`, `a` odd exactly when `n % 4 == 1`
    let mut a = num::isqrt(&n) + UBig::ONE;
    if ((&n % 4u64) == 1) != ((&a % 2u64) == 1) {
        a += UBig::ONE;
    }
    let mut b2 = &a * &a - &n;
    for _ in 0..3 {
        let b = num::isqrt(&b2);
        if &b * &b == b2 {
            // SymPy factors a-b and a+b separately, then calls factor_cache.add(n, ...) on each list. A complete list of primes
            // passes that check since (a-b)(a+b) = n. The parts need not be coprime: combine multiplicities before extracting squares.
            for part in [&a - &b, &a + &b] {
                for (factor, exponent) in factorint(&part)? {
                    if !prime(&factor) {
                        return Err(FERMAT_SPLIT);
                    }
                    if let Some((_, count)) = factors.iter_mut().find(|(base, _)| *base == factor) {
                        *count += exponent;
                    } else {
                        factors.push((factor, exponent));
                    }
                }
            }
            return Ok(factors);
        }
        b2 += (&a + UBig::ONE) << 2usize;
        a += UBig::from(2u8);
    }
    // trial division by the primes of `[low, high)`, doubling, up to the limit; a found prime ends it if what is left is prime or a power
    let (mut low, mut high, bound) = (next, 2 * next, LIMIT + 1);
    loop {
        let top = high.min(bound);
        let mut found = false;
        let start = primes().partition_point(|&p| u64::from(p) < low);
        for &p in primes()[start..].iter().take_while(|&&p| u64::from(p) < top) {
            let p = u64::from(p);
            if (&n % p) == 0 {
                let mut count = 0u32;
                while (&n % p) == 0 {
                    n = n / p;
                    count += 1;
                }
                factors.push((UBig::from(p), count));
                found = true;
            }
        }
        if found && check_termination(&mut factors, &n, top)? {
            return Ok(factors);
        }
        if high > bound {
            if !n.is_one() {
                factors.push((n, 1));
            }
            return Ok(factors);
        }
        (low, high) = (high, 2 * high);
    }
}

fn rational_root(value: &Q) -> Option<Q> {
    if value.signum() < 0 {
        return None;
    }
    let numerator = num::magnitude(value.numerator());
    let (top, bottom) = (num::isqrt(&numerator), num::isqrt(value.denominator()));
    (&top * &top == numerator && &bottom * &bottom == *value.denominator()).then(|| Q::reduced(IBig::from(top), bottom))
}

/// The square classes SymPy writes, per integer (`Integer(m)**(1/2)` is a pure function of `m` once the factor cache is out of the picture).
#[derive(Default)]
struct Classes(HashMap<UBig, Result<UBig, &'static str>>);

impl Classes {
    /// The radicand `s` of `Integer(m)**(1/2) = k*sqrt(s)` (`Integer._eval_power`): a perfect square is an integer; otherwise the factors of
    /// `_perfect_power(m)` or of `factorint(m, limit=2**15)` give `k` (even exponents) and the product of the odd ones, whose own square root is
    /// evaluated again until it no longer changes.
    fn integer(&mut self, m: &UBig) -> Result<UBig, &'static str> {
        if let Some(found) = self.0.get(m) {
            return found.clone();
        }
        let found = self.evaluate(m, 0);
        self.0.insert(m.clone(), found.clone());
        found
    }

    fn evaluate(&mut self, m: &UBig, depth: u32) -> Result<UBig, &'static str> {
        if depth > 8 {
            return Err(RECURSION);
        }
        let root = num::isqrt(m);
        if &root * &root == *m {
            return Ok(UBig::ONE);
        }
        let factors = match perfect_power(m) {
            Some(power) => vec![power],
            None => factorint(m)?,
        };
        let (mut out, mut odd) = (UBig::ONE, UBig::ONE);
        for (factor, exponent) in &factors {
            out *= factor.pow((exponent / 2) as usize);
            if exponent % 2 == 1 {
                odd *= factor;
            }
        }
        if odd == *m && out.is_one() {
            return Ok(odd);
        }
        if odd.is_one() {
            return Ok(odd);
        }
        self.evaluate(&odd, depth + 1)
    }

    /// The radicand of `sqrt(a)*sqrt(b)` for two radicands SymPy wrote: `Mul.flatten` multiplies the bases of equal exponents and evaluates the
    /// square root of the product again (equal bases make a rational).
    fn product(&mut self, a: UBig, b: UBig) -> Result<UBig, &'static str> {
        if a.is_one() {
            return Ok(b);
        }
        if b.is_one() {
            return Ok(a);
        }
        if a == b {
            return Ok(UBig::ONE);
        }
        self.integer(&(a * b))
    }

    /// The radicand of `sqrt(Rational(n, d))`: `Rational._eval_power` writes `Integer(n)**(1/2) * Integer(d)**(1/2) / d`.
    fn rational(&mut self, q: &Q) -> Result<UBig, &'static str> {
        let numerator = num::magnitude(q.numerator());
        let top = if numerator.is_one() { UBig::ONE } else { self.integer(&numerator)? };
        let bottom = if q.denominator().is_one() { UBig::ONE } else { self.integer(q.denominator())? };
        self.product(top, bottom)
    }

    /// The radicand of `_project_unit`'s `x / sqrt(q)`, or of a face normal's `x / sqrt(q_t) / sqrt(q / q_t)`.
    fn radicand(&mut self, squared: &Q, tangent_squared: Option<&Q>) -> Result<UBig, &'static str> {
        let Some(tangent) = tangent_squared else {
            return self.rational(squared);
        };
        let ratio = squared.div(tangent).map_err(|_| "a zero unit square")?;
        let first = self.rational(tangent)?;
        let second = self.rational(&ratio)?;
        self.product(first, second)
    }

    /// `G.(v / sqrt(q))` as `covector_g_native` writes it on the reference's unit (`_project_unit`): one term per component in the square class
    /// SymPy gives `sqrt(q)`, or, for a face normal (`tangent_squared`), `x / sqrt(q_t) / sqrt(q / q_t)`, the product of the two classes. The
    /// coefficient is the value over that radical: `v / sqrt(q) = v / sqrt(q s) * sqrt(s)`, and `q s` is a rational square.
    fn covector(&mut self, gram: &[Q; 4], vector: &(Q, Q), squared: &Q, tangent_squared: Option<&Q>) -> Result<(Radical, Radical), String> {
        if squared.signum() <= 0 || tangent_squared.is_some_and(|value| value.signum() <= 0) {
            return Err("a zero unit square".to_owned());
        }
        let radicand = self.radicand(squared, tangent_squared).map_err(str::to_owned)?;
        let root = rational_root(&squared.mul(&Q::from_int(IBig::from(radicand.clone()))))
            .filter(|root| !root.is_zero())
            .ok_or("the square class does not divide the unit square")?;
        let component = |first: &Q, second: &Q| -> Result<Radical, String> {
            let value = first.mul(&vector.0).add(&second.mul(&vector.1)).div(&root).map_err(|_| "a zero unit square".to_owned())?;
            Ok(if value.is_zero() { Radical::zero() } else { Radical::from_terms(vec![(radicand.clone(), value)]) })
        };
        Ok((component(&gram[0], &gram[1])?, component(&gram[2], &gram[3])?))
    }
}

/// The radicand SymPy writes for `sqrt(Rational(n, d))` (`Rational._eval_power`), or the name of a failed class check.
pub fn sympy_sqrt_class(value: &Q) -> Result<UBig, &'static str> {
    Classes::default().rational(value)
}

/// DENSITY_BINDINGS_NATIVE_V1: `Ok` when SymPy writes every square root the reference takes while it projects a resident principal fan and reads
/// its rays (`angular_fan_native._project_fan` and `support_directions_native._project_unit`, then the B(w) check), else the name of the yield.
///
/// The roots SymPy takes of rationals: each unit's `sqrt(q)`, or a face normal's `sqrt(q_t)` and `sqrt(q / q_t)` (`units`: `(q, q_t)`), the lateral
/// scale `sqrt(left_ratio)` and the dual quarter turn's `sqrt(det G^-1)` (`ratios`), the principal turn's `sqrt(cos^2)` and `sqrt(1 - cos^2)`.
/// Then the roots of products, which `Mul.flatten` evaluates as it meets them: the radical of a ray is one of `U_in`, `U_out`, a ratio's class `L`,
/// `U_in L` (the lateral basis `G.J.in / sqrt(L)`) or `5` (the residual of `q = 5`); a dot, a slope or a ratio multiplies two of them, and the
/// expansion of a squared dot (`exact_quadratic_value(expand(..))` on a tie) multiplies two such products. The twelfth-turn surds `sqrt 2`,
/// `sqrt 3`, `sqrt 6` are left out of the products: trial division takes 2 and 3 out before its first miss, so `c x` meets the cofactor and the
/// Fermat step of `x`.
pub(crate) fn sympy_fan_classes(
    units: [(&BigRational, Option<&BigRational>); 2],
    ratios: &[&BigRational],
    cosine_squared: Option<&BigRational>,
    q: u8,
) -> Result<(), &'static str> {
    use num_traits::{One, Signed};
    let mut classes = Classes::default();
    let mut rays = Vec::with_capacity(6);
    for (squared, tangent) in units {
        if !squared.is_positive() || tangent.is_some_and(|tangent| !tangent.is_positive()) {
            return Err("UNIT_SQUARE_NOT_POSITIVE");
        }
        rays.push(classes.radicand(&rat(squared), tangent.map(rat).as_ref())?);
    }
    let incoming = rays[0].clone();
    for ratio in ratios {
        let class = classes.rational(&rat(ratio))?;
        let lateral = classes.product(incoming.clone(), class.clone())?;
        rays.extend([class, lateral]);
    }
    if let Some(squared) = cosine_squared {
        classes.rational(&rat(squared))?;
        classes.rational(&rat(&(BigRational::one() - squared)))?;
    }
    if q == 5 {
        rays.push(UBig::from(5u8));
    }
    let distinct = |mut items: Vec<UBig>| {
        items.retain(|item| !item.is_one());
        items.sort();
        items.dedup();
        items
    };
    let rays = distinct(rays);
    let mut pairs = rays.clone();
    for (index, first) in rays.iter().enumerate() {
        for second in &rays[index + 1..] {
            pairs.push(classes.product(first.clone(), second.clone())?);
        }
    }
    let pairs = distinct(pairs);
    for (index, first) in pairs.iter().enumerate() {
        for second in &pairs[index + 1..] {
            classes.product(first.clone(), second.clone())?;
        }
    }
    Ok(())
}

/// The covector `G.(v / sqrt(q))` of one unit row as the resolver writes it (`tangent_squared`: a face normal), or the name of the yield.
pub fn unit_covector(gram: &[Q; 4], vector: &(Q, Q), squared: &Q, tangent_squared: Option<&Q>) -> Result<(Radical, Radical), String> {
    Classes::default().covector(gram, vector, squared, tangent_squared)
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
    let mut classes = Classes::default();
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
            let tangent = classes.covector(&gram, &head.tangent, &head.tangent_squared, None)?;
            let normal = classes.covector(&gram, &head.normal, &head.normal_squared, head.face_normal.then_some(&head.tangent_squared))?;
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

    fn q(n: i64, d: i64) -> Q {
        Q::new(IBig::from(n), IBig::from(d)).unwrap()
    }

    #[test]
    fn the_square_class_is_sympys() {
        let mut classes = Classes::default();
        let mut class = |m: UBig| classes.integer(&m).unwrap();
        // sqrt(21), 13*sqrt(2310), 2*sqrt(15)
        assert_eq!(class(UBig::from(21u8)), UBig::from(21u8));
        assert_eq!(class(UBig::from(390390u32)), UBig::from(2310u32));
        assert_eq!(class(UBig::from(60u8)), UBig::from(15u8));
        let p = UBig::from(1_000_003u32);
        // a perfect square of a large prime, and a large prime kept
        assert_eq!(class(&p * &p * UBig::from(3u8)), UBig::from(3u8));
        assert_eq!(class(&p * UBig::from(4u8)), p);
        // a perfect power of any exponent: sqrt(p^3) = p*sqrt(p), sqrt(6 p^3) = p*sqrt(6 p), sqrt(p^5) = p^2*sqrt(p)
        assert_eq!(class(p.pow(3)), p);
        assert_eq!(class(UBig::from(6u8) * p.pow(3)), UBig::from(6u8) * &p);
        assert_eq!(class(p.pow(5)), p);
        // a composite `factorint(limit=2**15)` cannot split stays whole, its square factor included: sqrt(1000039000207000297)
        let whole = &p * &p * UBig::from(1_000_033u32);
        assert_eq!(class(whole.clone()), whole);
    }

    #[test]
    fn numerator_and_denominator_are_taken_apart() {
        // sqrt(1048583^2 / 1000003) = 1048583 * sqrt(1000003) / 1000003: the numerator is a perfect square of its own
        let p = 1_048_583i64;
        let mut classes = Classes::default();
        assert_eq!(classes.rational(&q(p * p, 1_000_003)), Ok(UBig::from(1_000_003u32)));
        let identity = [q(1, 1), q(0, 1), q(0, 1), q(1, 1)];
        let (x, y) = unit_covector(&identity, &(q(p, 1), q(0, 1)), &q(p * p, 1_000_003), None).unwrap();
        assert_eq!(x.terms(), &[(UBig::from(1_000_003u32), q(1, 1))]);
        assert!(y.terms().is_empty());
    }

    #[test]
    fn a_proven_fermat_split_preserves_the_reference_covector() {
        // sqrt(86802889 / 2^28) = sqrt(9257 * 9377) / 16384. The first Fermat step splits 9317^2 - 60^2.
        let squared = q(86_802_889, 268_435_456);
        let identity = [q(1, 1), q(0, 1), q(0, 1), q(1, 1)];
        let (x, y) = unit_covector(&identity, &(q(810, 1), q(-18_616, 1)), &squared, None).unwrap();
        assert_eq!(x.terms(), &[(UBig::from(86_802_889u32), q(13_271_040, 86_802_889))]);
        assert_eq!(y.terms(), &[(UBig::from(86_802_889u32), q(-305_004_544, 86_802_889))]);
    }

    #[test]
    fn fermat_parts_share_the_trial_limit_and_can_share_prime_factors() {
        let p = UBig::from(1_000_003u32);
        let mut classes = Classes::default();
        // A prime square beside a prime, both beyond trial division.
        let neighbor = UBig::from(1_000_006_000_093u64);
        assert_eq!(classes.integer(&(p.pow(2) * &neighbor)), Ok(neighbor));
        // The split is p*1000037 and p*1000039. Both split again. Each contains one p, which must come out of the root.
        let odd = UBig::from(1_000_037u32) * UBig::from(1_000_039u32);
        assert_eq!(classes.integer(&(p.pow(2) * &odd)), Ok(odd));
        // SymPy reaches these factors on the third Fermat step.
        let other = UBig::from(1_005_677u32);
        assert_eq!(factorint(&(&p * &other)), Ok(vec![(p, 1), (other, 1)]));
    }

    #[test]
    fn the_sympy_factorint_defect_radicand_is_a_fermat_split() {
        // SymPy 1.14 `sqrt(Rational(93327806016, 850593689074072711657))` raises in `factorint` (ORACLE_SYMPY_FACTORINT): its Fermat step splits
        // the denominator, and from there SymPy reads its factor cache. The class is not written; the domain defers and the reference decides.
        let mut classes = Classes::default();
        let value = Q::new(IBig::from(93_327_806_016i64), "850593689074072711657".parse().unwrap()).unwrap();
        assert_eq!(classes.rational(&value), Err(FERMAT_SPLIT));
    }

    #[test]
    fn a_twelfth_turn_surd_meets_the_fermat_step_of_its_atom() {
        // `sympy_fan_classes` leaves `sqrt 2`, `sqrt 3`, `sqrt 6` out of its products: trial division takes 2 and 3 out before its first miss
        let defect: UBig = "850593689074072711657".parse().unwrap();
        let (p, r) = (UBig::from(1_000_003u32), UBig::from(1_000_033u32));
        let far = UBig::from(1_000_000_007u32) * UBig::from(998_244_353u32);
        for atom in [defect.clone(), &p * &r, far, &p * UBig::from(30_011u32), UBig::from(30_011u32) * UBig::from(30_013u32)] {
            let alone = Classes::default().integer(&atom).is_err();
            for c in [2u8, 3, 6] {
                assert_eq!(Classes::default().integer(&(&atom * UBig::from(c))).is_err(), alone, "{atom} * {c}");
            }
        }
        // the fan's own guard: the defect radicand as a unit square, as `det G`, as `cos^2` of nothing (a plain fan is `Ok`)
        let big = |n: u64, d: &str| BigRational::new(n.into(), d.parse().unwrap());
        let (defect, plain) = (big(93_327_806_016, "850593689074072711657"), big(4, "1"));
        assert_eq!(sympy_fan_classes([(&plain, None), (&plain, None)], &[&plain], None, 4), Ok(()));
        assert_eq!(sympy_fan_classes([(&defect, None), (&plain, None)], &[&plain], None, 4), Err(FERMAT_SPLIT));
        assert_eq!(sympy_fan_classes([(&plain, None), (&plain, Some(&defect))], &[&plain], None, 4), Err(FERMAT_SPLIT));
        assert_eq!(sympy_fan_classes([(&plain, None), (&plain, None)], &[&defect], None, 4), Err(FERMAT_SPLIT));
        // The product of two plain atoms splits into primes. A product with the unresolved composite of the defect still defers.
        let (first, second) = (big(30_011 * 7, "1"), big(30_013 * 11, "1"));
        assert_eq!(sympy_fan_classes([(&first, None), (&plain, None)], &[&plain], None, 4), Ok(()));
        assert_eq!(sympy_fan_classes([(&first, None), (&second, None)], &[&plain], None, 4), Ok(()));
        let (left, right) = (big(29_164_786_633, "1"), big(29_165_092_129, "1"));
        assert_eq!(sympy_fan_classes([(&left, None), (&right, None)], &[&plain], None, 4), Err(FERMAT_SPLIT));
    }

    #[test]
    fn the_length_is_sqrt_of_rational() {
        assert_eq!(sqrt_of_rational(&q(9, 4)), Radical::rational(q(3, 2)));
        // 7/3: radicand 21, coefficient 1/3
        assert_eq!(sqrt_of_rational(&q(7, 3)).terms(), &[(UBig::from(21u8), q(1, 3))]);
    }

    #[test]
    fn a_face_normal_reads_the_product_of_the_two_classes() {
        let gram = [q(1, 1), q(0, 1), q(0, 1), q(1, 1)];
        let mut classes = Classes::default();
        // tangent (1, 2), |t|^2 = 5: G.t / sqrt(5) = (1/5, 2/5) sqrt(5)
        let (x, y) = classes.covector(&gram, &(q(1, 1), q(2, 1)), &q(5, 1), None).unwrap();
        assert_eq!(x.terms(), &[(UBig::from(5u8), q(1, 5))]);
        assert_eq!(y.terms(), &[(UBig::from(5u8), q(2, 5))]);
        // normal (-2, 1)*3 with |n|^2 = 45: x / sqrt(5) / sqrt(9) reads the tangent's class
        let (x, _) = classes.covector(&gram, &(q(-6, 1), q(3, 1)), &q(45, 1), Some(&q(5, 1))).unwrap();
        assert_eq!(x.terms(), &[(UBig::from(5u8), q(-2, 5))]);
        // q_t = 6, q = 60: sqrt(6)*sqrt(10) is evaluated as sqrt(60) = 2 sqrt(15), so x / sqrt(60) = x sqrt(15) / 30
        let (x, _) = classes.covector(&gram, &(q(3, 1), q(0, 1)), &q(60, 1), Some(&q(6, 1))).unwrap();
        assert_eq!(x.terms(), &[(UBig::from(15u8), q(1, 10))]);
        // a unit of the same class twice is rational: x / sqrt(6) / sqrt(6)
        let (x, _) = classes.covector(&gram, &(q(3, 1), q(0, 1)), &q(36, 1), Some(&q(6, 1))).unwrap();
        assert_eq!(x.terms(), &[(UBig::ONE, q(1, 2))]);
    }
}
