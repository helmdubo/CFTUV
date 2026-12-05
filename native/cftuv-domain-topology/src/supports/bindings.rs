//! The Density binding check of the reference on a resident principal fan (DENSITY_BINDINGS_NATIVE_V1).
//!
//! `direction_binding.verify_huber_density_direction_bindings` re-derives the B(w) winners of a Density fan
//! (`adaptive_density_fan.verify_legacy_density_bindings_factor_free`): it projects the fan into SymPy, builds its covectors,
//! the ordinal windows and their 27-digit slope envelopes, searches each window in Farey order for the best rational
//! direction and checks the whole fan twice (with the canonical winners and with the supplied certificates). Every predicate
//! it reads is a sign `_density_exact_sign` decides exactly (a 160-bit interval, else the field of square roots), that is
//! the sign of the number itself, and the numbers follow from the exact fan this handle already holds.
//!
//! THE FIELD. A hidden ray of a principal fan is `cos(phi) I + o sin(phi) L` with `I = x / sqrt(q_x)` and
//! `L = l / sqrt(q_x det G)`. When `theta / pi` is rational (`cos^2 in {0, 1/4, 1/2, 3/4}`) and every `phi / pi` is a
//! multiple of `1/12`, SymPy evaluates the cosines and sines into square roots, and `sqrt(q_x)` times each ray lies in
//! `Q(sqrt 2, sqrt 3, sqrt(det G))^2` (a common positive factor changes no sign, ratio or slope the check reads). A sign there
//! is exact: `sign(u + w sqrt r) = sign(u) * sign(u^2 - r w^2)` when `u` and `w` disagree. A fan without hidden rays needs
//! only its two boundary normals, which are rational.
//!
//! THE ENVELOPES. The reference rounds a 160-bit interval enclosure of each window slope outward to `10^-27`. Here the
//! slope is enclosed in 256-bit fixed point, and the envelope is `(m, m + 1) 10^-27` only when the slope keeps a margin of
//! `2^-100` of its term sums (the margin of `density_residual`) from both grid points; otherwise the fan is deferred.
//!
//! A FILTER THAT PROVES OR YIELDS. `Ok(())` exactly when every check of the reference passes on the fan; a failed check, a
//! number outside the field or within the margin, and a ratio SymPy may read either way are named deferrals, and the frozen
//! reference decides the fan unchanged (its refusal keeps its name, detail and order).
use super::{reasons::principal_turn_over_pi, resident::ResidentFan};
use num_bigint::BigInt;
use num_integer::Integer;
use num_rational::BigRational as Rat;
use num_traits::{One, Signed, ToPrimitive, Zero};

const SQRT2: u8 = 1;
const SQRT3: u8 = 2;
const SQRTD: u8 = 4;
const SQRT5: u8 = 8;
/// `DENSITY_FAN_PREPARATION_WORK_CAP` of `adaptive_density_atlas`: a longer Farey sweep is refused by the reference.
const PREPARATION_CAP: u64 = 1 << 16;
/// `_DECIMAL_DIGITS` of `density_binding_types`.
const DECIMAL_DIGITS: u32 = 27;
/// The fixed point of the slope enclosures.
const BITS: usize = 256;
/// The margin of a slope from a grid point, relative to its term sums (`density_residual._MARGIN_BITS`).
const MARGIN_BITS: usize = 100;

fn r(n: i64) -> Rat {
    Rat::from_integer(n.into())
}

/// The sign of a float `value` whose rounding is a tiny multiple of `scale` (a sum of the magnitudes it was computed from),
/// proven when the value is far above it; `None` otherwise (the exact path decides).
fn proven(value: f64, scale: f64) -> Option<i8> {
    let normal = scale.is_finite() && scale > 1e-250 && scale < 1e250 && value.is_finite();
    (normal && value.abs() > scale * 1e-9).then_some(if value > 0.0 { 1 } else { -1 })
}

fn rational_sign(value: &Rat) -> i8 {
    if value.is_zero() {
        0
    } else if value.is_positive() {
        1
    } else {
        -1
    }
}

/// `sum c_m prod_{i in m} sqrt(r_i)` over the radicals `sqrt 2, sqrt 3, sqrt(det G), sqrt 5`: sorted by mask, no zero coefficient.
#[derive(Clone, Debug, Default, PartialEq)]
struct Num(Vec<(u8, Rat)>);

impl Num {
    fn term(mask: u8, value: Rat) -> Num {
        if value.is_zero() {
            Num::default()
        } else {
            Num(vec![(mask, value)])
        }
    }

    fn rational(value: Rat) -> Num {
        Num::term(0, value)
    }

    fn as_rational(&self) -> Option<Rat> {
        match self.0.as_slice() {
            [] => Some(Rat::zero()),
            [(0, value)] => Some(value.clone()),
            _ => None,
        }
    }

    fn combine(&self, other: &Num, negate: bool) -> Num {
        let (a, b) = (&self.0, &other.0);
        let mut out = Vec::with_capacity(a.len() + b.len());
        let (mut i, mut j) = (0, 0);
        while i < a.len() || j < b.len() {
            if j == b.len() || (i < a.len() && a[i].0 < b[j].0) {
                out.push(a[i].clone());
                i += 1;
            } else if i == a.len() || b[j].0 < a[i].0 {
                let value = if negate { -&b[j].1 } else { b[j].1.clone() };
                out.push((b[j].0, value));
                j += 1;
            } else {
                let value = if negate { &a[i].1 - &b[j].1 } else { &a[i].1 + &b[j].1 };
                if !value.is_zero() {
                    out.push((a[i].0, value));
                }
                i += 1;
                j += 1;
            }
        }
        Num(out)
    }

    fn add(&self, other: &Num) -> Num {
        self.combine(other, false)
    }

    fn sub(&self, other: &Num) -> Num {
        self.combine(other, true)
    }

    fn scale(&self, factor: &Rat) -> Num {
        if factor.is_zero() {
            return Num::default();
        }
        Num(self.0.iter().map(|(m, c)| (*m, c * factor)).collect())
    }
}

/// The radicands, their float roots and their 256-bit fixed-point bounds (computed on the first envelope).
struct Field {
    radicands: [Rat; 4],
    roots: [f64; 4],
    fixed: std::cell::OnceCell<[(BigInt, BigInt); 4]>,
}

fn ceil_div(a: &BigInt, b: &BigInt) -> BigInt {
    -((-a).div_floor(b))
}

fn ceil_shift(a: &BigInt, bits: usize) -> BigInt {
    (a + ((BigInt::one() << bits) - 1)) >> bits
}

impl Field {
    fn new(det: Rat) -> Option<Field> {
        let radicands = [r(2), r(3), det, r(5)];
        let mut roots = [0.0; 4];
        for (root, value) in roots.iter_mut().zip(&radicands) {
            *root = value.to_f64().filter(|v| v.is_finite() && *v > 0.0)?.sqrt();
        }
        Some(Field {
            radicands,
            roots,
            fixed: std::cell::OnceCell::new(),
        })
    }

    fn mul(&self, a: &Num, b: &Num) -> Num {
        let mut slots: [Option<Rat>; 16] = Default::default();
        for (ma, ca) in &a.0 {
            for (mb, cb) in &b.0 {
                let mut value = ca * cb;
                let common = ma & mb;
                for (i, radicand) in self.radicands.iter().enumerate() {
                    if common & (1 << i) != 0 {
                        value *= radicand;
                    }
                }
                let slot = &mut slots[usize::from(ma ^ mb)];
                *slot = Some(match slot.take() {
                    Some(previous) => previous + value,
                    None => value,
                });
            }
        }
        Num(slots
            .into_iter()
            .enumerate()
            .filter_map(|(mask, value)| value.filter(|v| !v.is_zero()).map(|v| (mask as u8, v)))
            .collect())
    }

    /// The exact sign of the real number `a`.
    fn sign(&self, a: &Num) -> i8 {
        match a.0.as_slice() {
            [] => 0,
            // one term: the radicals are positive
            [(_, value)] => rational_sign(value),
            _ => self.float_sign(a).unwrap_or_else(|| self.exact_sign(a)),
        }
    }

    /// A float filter that proves the sign or yields: the value is far above the rounding of its term sum.
    fn float_sign(&self, a: &Num) -> Option<i8> {
        let (value, total) = self.float(a);
        proven(value, total)
    }

    /// `(value, sum of |terms|)` of `a` in floats; `(NaN, NaN)` when a coefficient does not convert.
    fn float(&self, a: &Num) -> (f64, f64) {
        let (mut value, mut total) = (0.0f64, 0.0f64);
        for (mask, coefficient) in &a.0 {
            let Some(mut term) = coefficient.to_f64() else {
                return (f64::NAN, f64::NAN);
            };
            for (i, root) in self.roots.iter().enumerate() {
                if mask & (1 << i) != 0 {
                    term *= root;
                }
            }
            value += term;
            total += term.abs();
        }
        (value, total)
    }

    fn exact_sign(&self, a: &Num) -> i8 {
        let all = a.0.iter().fold(0u8, |acc, (mask, _)| acc | mask);
        if all == 0 {
            return a.0.first().map_or(0, |(_, value)| rational_sign(value));
        }
        let top = 7 - all.leading_zeros() as usize;
        let bit = 1u8 << top;
        let u = Num(a.0.iter().filter(|(m, _)| m & bit == 0).cloned().collect());
        let w = Num(a
            .0
            .iter()
            .filter(|(m, _)| m & bit != 0)
            .map(|(m, c)| (m ^ bit, c.clone()))
            .collect());
        let (su, sw) = (self.sign(&u), self.sign(&w));
        if sw == 0 {
            return su;
        }
        if su == 0 {
            return sw;
        }
        if su == sw {
            return su;
        }
        let difference = self
            .mul(&u, &u)
            .sub(&self.mul(&w, &w).scale(&self.radicands[top]));
        su * self.sign(&difference)
    }

    fn fixed(&self) -> &[(BigInt, BigInt); 4] {
        self.fixed.get_or_init(|| {
            self.radicands.clone().map(|value| {
                // sqrt(n / d) 2^B = sqrt(n d 2^2B) / d, within [s / d, (s + 1) / d]
                let (n, d) = (value.numer(), value.denom());
                let s = ((n * d) << (2 * BITS)).sqrt();
                (s.div_floor(d), ceil_div(&(s + 1), d))
            })
        })
    }

    /// `(lower, upper, sum of |terms| upper)` of `a`, in units of `2^-256`.
    fn enclose(&self, a: &Num) -> (BigInt, BigInt, BigInt) {
        let fixed = self.fixed();
        let one = BigInt::one() << BITS;
        let (mut lower, mut upper, mut total) = (BigInt::zero(), BigInt::zero(), BigInt::zero());
        for (mask, coefficient) in &a.0 {
            let (mut low, mut high) = (one.clone(), one.clone());
            for (i, (root_low, root_high)) in fixed.iter().enumerate() {
                if mask & (1 << i) != 0 {
                    low = (&low * root_low) >> BITS;
                    high = ceil_shift(&(&high * root_high), BITS);
                }
            }
            let (p, q) = (coefficient.numer(), coefficient.denom());
            if p.is_positive() {
                lower += (p * &low).div_floor(q);
                upper += ceil_div(&(p * &high), q);
            } else {
                lower += (p * &high).div_floor(q);
                upper += ceil_div(&(p * &low), q);
            }
            total += ceil_div(&(p.abs() * &high), q);
        }
        (lower, upper, total)
    }

    /// `m` such that the slope `numerator / denominator` and the reference's enclosure of it lie strictly inside
    /// `(m, m + 1) 10^-27`, or `None`.
    fn envelope(&self, numerator: &Num, denominator: &Num) -> Option<BigInt> {
        let (nl, nh, nt) = self.enclose(numerator);
        let (dl, dh, dt) = self.enclose(denominator);
        // a positive denominator: flipping both signs keeps the slope
        let (nl, nh, dl, dh) = if dl.is_positive() {
            (nl, nh, dl, dh)
        } else if dh.is_negative() {
            (-nh, -nl, -dh, -dl)
        } else {
            return None;
        };
        // integers only (a rational here reduces 500-bit fractions by gcd): the slope lies in `[low, high] 2^-256`, the
        // margin is rounded up, and `m` is accepted only when the widened interval is strictly inside `(m, m + 1) 10^-27`
        let one = BigInt::one() << BITS;
        let low = (&nl * &one).div_floor(if nl.is_negative() { &dl } else { &dh });
        let high = ceil_div(&(&nh * &one), if nh.is_negative() { &dh } else { &dl });
        let largest = low.abs().max(high.abs());
        let margin = ceil_div(&(&nt * &one + &largest * &dt), &(&dl << MARGIN_BITS));
        let scale = BigInt::from(10).pow(DECIMAL_DIGITS);
        let low = (low - &margin) * &scale;
        let high = (high + margin) * &scale;
        let m = low.div_floor(&one);
        (&m * &one < low && high < (&m + 1) * &one).then_some(m)
    }
}

/// A float approximation `(value, sum of the magnitudes it was computed from)`: its rounding is a tiny multiple of the second.
type Approx = (f64, f64);

fn times(a: Approx, b: Approx) -> Approx {
    (a.0 * b.0, a.1 * b.1)
}

fn plus(a: Approx, b: Approx) -> Approx {
    (a.0 + b.0, a.1 + b.1)
}

fn minus(a: Approx, b: Approx) -> Approx {
    (a.0 - b.0, a.1 + b.1)
}

/// One vector of the check: `n` in the primal chart and its covector `c = G n` (a candidate: `c` integer, `n = G^-1 c`),
/// with their float shadows and its dual norm `n . c`.
#[derive(Clone)]
struct Element {
    n: [Num; 2],
    c: [Num; 2],
    nf: [Approx; 2],
    cf: [Approx; 2],
    norm: Num,
    normf: Approx,
}

/// The ordinal window of one hidden ray: its chart, the denominator sign and `m` of its lower and upper slope envelopes.
struct Window {
    use_x: bool,
    denominator_sign: i8,
    lower: BigInt,
    upper: BigInt,
}

struct Check<'a> {
    field: Field,
    gram: &'a [Rat; 4],
    inverse: &'a [Rat; 4],
    owner: i8,
    q: u8,
}

impl Check<'_> {
    fn element(&self, n: [Num; 2], c: [Num; 2]) -> Element {
        let f = &self.field;
        let nf = [f.float(&n[0]), f.float(&n[1])];
        let cf = [f.float(&c[0]), f.float(&c[1])];
        let norm = f.mul(&n[0], &c[0]).add(&f.mul(&n[1], &c[1]));
        let normf = plus(times(nf[0], cf[0]), times(nf[1], cf[1]));
        Element { n, c, nf, cf, norm, normf }
    }

    fn primal(&self, n: [Num; 2]) -> Element {
        let g = self.gram;
        let c = [
            n[0].scale(&g[0]).add(&n[1].scale(&g[1])),
            n[0].scale(&g[2]).add(&n[1].scale(&g[3])),
        ];
        self.element(n, c)
    }

    fn candidate(&self, v: &[BigInt; 2]) -> Element {
        let (x, y) = (Rat::from_integer(v[0].clone()), Rat::from_integer(v[1].clone()));
        let h = self.inverse;
        let n = [
            Num::rational(&h[0] * &x + &h[1] * &y),
            Num::rational(&h[2] * &x + &h[3] * &y),
        ];
        self.element(n, [Num::rational(x), Num::rational(y)])
    }

    /// The sign of a number from its float shadow, the exact number built only when the shadow does not prove it.
    fn decide(&self, approx: Approx, exact: impl FnOnce() -> Num) -> i8 {
        proven(approx.0, approx.1).unwrap_or_else(|| self.field.sign(&exact()))
    }

    /// `_dual_dot` of two covectors: `c_a^T G^-1 c_b = n_a . c_b`.
    fn dual(&self, a: &Element, b: &Element) -> Num {
        self.field.mul(&a.n[0], &b.c[0]).add(&self.field.mul(&a.n[1], &b.c[1]))
    }

    fn dual_float(a: &Element, b: &Element) -> Approx {
        plus(times(a.nf[0], b.cf[0]), times(a.nf[1], b.cf[1]))
    }

    /// The sign of `_oriented_cross` of two covectors.
    fn cross_sign(&self, a: &Element, b: &Element) -> i8 {
        let approx = minus(times(a.cf[0], b.cf[1]), times(a.cf[1], b.cf[0]));
        self.owner
            * self.decide(approx, || {
                self.field.mul(&a.c[0], &b.c[1]).sub(&self.field.mul(&a.c[1], &b.c[0]))
            })
    }

    /// `_subturn`: the turn from `a` to `b` is at most `pi / q`.
    fn subturn(&self, a: &Element, b: &Element) -> bool {
        let dot = Self::dual_float(a, b);
        let sign = self.decide(dot, || self.dual(a, b));
        if self.q == 2 {
            return sign >= 0;
        }
        if sign <= 0 {
            return false;
        }
        let (alpha, beta) = match self.q {
            3 => (4.0, 1.0),
            4 => (2.0, 1.0),
            5 => (8.0, 3.0 + 5f64.sqrt()),
            _ => (4.0, 3.0),
        };
        let approx = minus(
            times(times(dot, dot), (alpha, alpha)),
            times(times(a.normf, b.normf), (beta, beta)),
        );
        self.decide(approx, || {
            let exact = self.dual(a, b);
            let norms = self.field.mul(&a.norm, &b.norm);
            let squared = self.field.mul(&exact, &exact);
            match self.q {
                3 => squared.scale(&r(4)).sub(&norms),
                4 => squared.scale(&r(2)).sub(&norms),
                5 => {
                    let factor = Num(vec![(0, r(3)), (SQRT5, r(1))]);
                    squared.scale(&r(8)).sub(&self.field.mul(&factor, &norms))
                }
                _ => squared.scale(&r(4)).sub(&norms.scale(&r(3))),
            }
        }) >= 0
    }

    /// `_window_envelopes` for ordinal `k`: the chart of the window and its two slope envelopes.
    fn window(&self, rays: &[Element], k: usize) -> Result<Window, &'static str> {
        let (previous, center, following) = (&rays[k - 1], &rays[k], &rays[k + 1]);
        let left = [previous.c[0].add(&center.c[0]), previous.c[1].add(&center.c[1])];
        let right = [center.c[0].add(&following.c[0]), center.c[1].add(&following.c[1])];
        let field = &self.field;
        let preferred = field.sign(&field.mul(&center.c[0], &center.c[0]).sub(&field.mul(&center.c[1], &center.c[1]))) >= 0;
        for use_x in [preferred, !preferred] {
            let (d, o) = if use_x { (0, 1) } else { (1, 0) };
            let signs = [field.sign(&left[d]), field.sign(&center.c[d]), field.sign(&right[d])];
            if signs.contains(&0) || signs[0] != signs[1] || signs[1] != signs[2] {
                continue;
            }
            // both denominators have the window's sign, so the order of the slopes is the sign of the cross difference
            let order = field.sign(&field.mul(&right[o], &left[d]).sub(&field.mul(&left[o], &right[d])));
            let (low, high) = if order > 0 { (&left, &right) } else { (&right, &left) };
            let lower = field.envelope(&low[o], &low[d]).ok_or("DENSITY_ENVELOPE_WITHIN_MARGIN")?;
            let upper = field.envelope(&high[o], &high[d]).ok_or("DENSITY_ENVELOPE_WITHIN_MARGIN")?;
            if &lower + 1 >= upper {
                return Err("DENSITY_ENVELOPES_OVERLAP");
            }
            return Ok(Window {
                use_x,
                denominator_sign: signs[0],
                lower,
                upper,
            });
        }
        Err("DENSITY_WINDOW_ATLAS")
    }

    /// `_legacy_density_certificate` for ordinal `k`: the bound primitive integer vector of the B(w) winner, if any.
    fn certificate(&self, rays: &[Element], k: usize, window: &Window) -> Result<Option<[BigInt; 2]>, &'static str> {
        let scale = BigInt::from(10).pow(DECIMAL_DIGITS);
        let lower = Rat::new(&window.lower + 1, scale.clone());
        let upper = Rat::new(window.upper.clone(), scale);
        let budget = authority_budget(&(&upper - &lower));
        let budget = budget
            .to_u64()
            .filter(|b| *b <= PREPARATION_CAP)
            .ok_or("DENSITY_PREPARATION_CAP")?;
        let sign = BigInt::from(window.denominator_sign);
        // (candidate, its float dot with the ideal ray, its norm, its slope, its vector)
        let mut winner: Option<(Element, Approx, Rat, Rat, [BigInt; 2])> = None;
        for denominator in 1..=budget {
            let denominator = BigInt::from(denominator);
            let first: BigInt = (&lower * Rat::from_integer(denominator.clone())).floor().to_integer() + 1;
            let last = (&upper * Rat::from_integer(denominator.clone())).ceil().to_integer() - 1;
            let mut numerator = first;
            while numerator <= last {
                if numerator.gcd(&denominator).is_one() {
                    let (a, b) = (&numerator * &sign, &denominator * &sign);
                    let vector = if window.use_x { [b, a] } else { [a, b] };
                    let candidate = self.candidate(&vector);
                    if self.subturn(&rays[k - 1], &candidate) && self.subturn(&candidate, &rays[k + 1]) {
                        let dot = Self::dual_float(&candidate, &rays[k]);
                        let norm = candidate.norm.as_rational().ok_or("DENSITY_CANDIDATE_NORM")?;
                        let slope = Rat::new(numerator.clone(), denominator.clone());
                        let replace = match &winner {
                            None => true,
                            Some((best, best_dot, best_norm, best_slope, _)) => {
                                // sign(dot^2 / norm - best^2 / best_norm), both norms positive
                                let (nf, bf) = (norm.to_f64().unwrap_or(f64::NAN), best_norm.to_f64().unwrap_or(f64::NAN));
                                let approx = minus(times(times(dot, dot), (bf, bf)), times(times(*best_dot, *best_dot), (nf, nf)));
                                let order = self.decide(approx, || {
                                    let (d, e) = (self.dual(&candidate, &rays[k]), self.dual(best, &rays[k]));
                                    self.field.mul(&d, &d).scale(best_norm).sub(&self.field.mul(&e, &e).scale(&norm))
                                });
                                order > 0 || (order == 0 && slope > *best_slope)
                            }
                        };
                        if replace {
                            winner = Some((candidate, dot, norm, slope, vector));
                        }
                    }
                }
                numerator += 1;
            }
        }
        Ok(winner.map(|(_, _, _, _, vector)| vector))
    }

    /// `_legacy_full_fan_valid`: `Ok(false)` where the reference answers `False`, `Err` where it raises.
    fn fan_valid(
        &self,
        rays: &[Element],
        expected: i8,
        certificates: &[Option<[BigInt; 2]>],
        windows: &[Window],
    ) -> Result<bool, &'static str> {
        let resolved: Vec<Element> = certificates
            .iter()
            .enumerate()
            .map(|(index, certificate)| match certificate {
                Some(vector) => self.candidate(vector),
                None => rays[index + 1].clone(),
            })
            .collect();
        let mut sequence = vec![&rays[0]];
        sequence.extend(resolved.iter());
        sequence.push(&rays[rays.len() - 1]);
        for pair in sequence.windows(2) {
            if self.cross_sign(pair[0], pair[1]) != expected || !self.subturn(pair[0], pair[1]) {
                return Ok(false);
            }
        }
        let scale = BigInt::from(10).pow(DECIMAL_DIGITS);
        for (index, certificate) in certificates.iter().enumerate() {
            let Some(vector) = certificate else {
                continue;
            };
            let k = index + 1;
            let candidate = &resolved[index];
            for neighbour in [&rays[k - 1], &rays[k + 1]] {
                // `_inside_ordinal`: the dual dot of the candidate with `ideal - neighbour` is positive
                let center = &rays[k];
                let approx = plus(
                    times(candidate.nf[0], minus(center.cf[0], neighbour.cf[0])),
                    times(candidate.nf[1], minus(center.cf[1], neighbour.cf[1])),
                );
                let sign = self.decide(approx, || {
                    let toward = [center.c[0].sub(&neighbour.c[0]), center.c[1].sub(&neighbour.c[1])];
                    self.field.mul(&candidate.n[0], &toward[0]).add(&self.field.mul(&candidate.n[1], &toward[1]))
                });
                if sign <= 0 {
                    return Ok(false);
                }
            }
            let window = &windows[index];
            let (numerator, denominator) = if window.use_x {
                (&vector[1], &vector[0])
            } else {
                (&vector[0], &vector[1])
            };
            if denominator.is_zero() {
                return Err("DENSITY_CHART_DENOMINATOR_ZERO");
            }
            let slope = Rat::new(numerator.clone(), denominator.clone());
            let lower = Rat::new(&window.lower + 1, scale.clone());
            let upper = Rat::new(window.upper.clone(), scale.clone());
            if !(lower < slope && slope < upper) {
                return Ok(false);
            }
        }
        Ok(true)
    }
}

/// `_legacy_authority_budget`.
fn authority_budget(width: &Rat) -> BigInt {
    let (n, d) = (width.numer(), width.denom());
    let ceiling = (d + n - 1u8).div_floor(n);
    let mut budget = ceiling.sqrt();
    while &budget * &budget < ceiling {
        budget += 1;
    }
    while budget > BigInt::one() {
        let previous = &budget - 1;
        if &previous * &previous * n < *d {
            break;
        }
        budget = previous;
    }
    budget
}

/// `cos(j pi / 12)` in `Q(sqrt 2, sqrt 3)`, `0 <= j <= 12`.
fn cosine_twelfth(j: i64) -> Num {
    let q = |n: i64, d: i64| Rat::new(n.into(), d.into());
    match j {
        0 => Num::rational(r(1)),
        1 => Num(vec![(SQRT2, q(1, 4)), (SQRT2 | SQRT3, q(1, 4))]),
        2 => Num::term(SQRT3, q(1, 2)),
        3 => Num::term(SQRT2, q(1, 2)),
        4 => Num::rational(q(1, 2)),
        5 => Num(vec![(SQRT2, q(-1, 4)), (SQRT2 | SQRT3, q(1, 4))]),
        6 => Num::default(),
        _ => cosine_twelfth(12 - j).scale(&r(-1)),
    }
}

impl ResidentFan {
    /// DENSITY_BINDINGS_NATIVE_V1: `Ok(())` when `verify_legacy_density_bindings_factor_free(metric, fan, expected, (None,) *
    /// supplied, q)` passes, else the name of why the reference decides. `gram`, `inverse` and `owner` are the reference
    /// metric's; they must be the resident chart's.
    pub fn density_bindings(
        &self,
        gram: &[Rat; 4],
        inverse: &[Rat; 4],
        owner: i8,
        expected: i8,
        q: u8,
        supplied: usize,
    ) -> Result<(), &'static str> {
        if *gram != self.gram {
            return Err("GRAM_MISMATCH");
        }
        if owner != self.owner {
            return Err("OWNER_ORIENTATION_MISMATCH");
        }
        let product = [
            &gram[0] * &inverse[0] + &gram[1] * &inverse[2],
            &gram[0] * &inverse[1] + &gram[1] * &inverse[3],
            &gram[2] * &inverse[0] + &gram[3] * &inverse[2],
            &gram[2] * &inverse[1] + &gram[3] * &inverse[3],
        ];
        if !(product[0].is_one() && product[1].is_zero() && product[2].is_zero() && product[3].is_one()) {
            return Err("INVERSE_GRAM_MISMATCH");
        }
        if !(2..=6).contains(&q) || !matches!(expected, -1 | 1) || !matches!(owner, -1 | 1) {
            return Err("UNSUPPORTED_DECLARATION");
        }
        if self.fan.mode != "principal" || self.fan.exact.turns.len() != self.fan.turns.len() {
            return Err("FAN_NOT_PRINCIPAL");
        }
        let det = &gram[0] * &gram[3] - &gram[1] * &gram[2];
        if !det.is_positive() || !gram[0].is_positive() {
            return Err("GRAM_NOT_POSITIVE");
        }
        // The reference's first act is to project the fan (`_project_fan`): where one of its square roots meets SymPy's Fermat step, its
        // answer (or its ValueError) is SymPy's own, and the reference decides as it would without the port.
        let exact = &self.fan.exact;
        let mut ratios = vec![&det];
        ratios.extend(exact.left_ratio.as_ref().filter(|ratio| **ratio != det));
        crate::alphas::sympy_fan_classes(
            [
                (&self.fan.incoming.squared, exact.tangent_squared[0].as_ref()),
                (&self.fan.outgoing.squared, exact.tangent_squared[1].as_ref()),
            ],
            &ratios,
            exact.cosine_squared.as_ref(),
            q,
        )?;
        let hidden = self.fan.turns.len();
        let rational = |v: &[Rat; 2]| [Num::rational(v[0].clone()), Num::rational(v[1].clone())];
        let radicand = if hidden == 0 {
            det
        } else {
            self.fan.exact.left_ratio.clone().ok_or("FAN_WITHOUT_BASIS")?
        };
        let check = Check {
            field: Field::new(radicand).ok_or("FIELD_OUT_OF_RANGE")?,
            gram,
            inverse,
            owner,
            q,
        };
        if hidden == 0 {
            // two rays: `certify` answers `()` and only the supplied fan is checked
            if supplied != 0 {
                return Err("CARDINALITY_MISMATCH");
            }
            let rays = [
                check.primal(rational(&self.fan.incoming.vector)),
                check.primal(rational(&self.fan.outgoing.vector)),
            ];
            return match check.fan_valid(&rays, expected, &[], &[])? {
                true => Ok(()),
                false => Err("SUPPLIED_FAN_INVALID"),
            };
        }
        let rays = self.frame_rays(&check)?;
        let windows = (1..=hidden)
            .map(|k| check.window(&rays, k))
            .collect::<Result<Vec<_>, _>>()?;
        let canonical = (1..=hidden)
            .map(|k| check.certificate(&rays, k, &windows[k - 1]))
            .collect::<Result<Vec<_>, _>>()?;
        if !check.fan_valid(&rays, expected, &canonical, &windows)? {
            return Err("CANONICAL_FAN_INVALID");
        }
        if supplied != hidden {
            return Err("CARDINALITY_MISMATCH");
        }
        for (index, certificate) in canonical.iter().enumerate() {
            if certificate.is_none() {
                continue;
            }
            // A supplied EMPTY authority where B(w) has a winner: the reference asks SymPy whether the ray is
            // projectively rational (`cancel(y / x).is_Rational`). A zero `x` is exact; a quarter-turn ray is one radical
            // times rationals (RESIDENT_FAN_NATIVE_V1), so its ratio cancels to a rational; any other ray is SymPy's to read.
            let ray = &rays[index + 1];
            let vertical = check.field.sign(&ray.c[0]) == 0 && check.field.sign(&ray.c[1]) != 0;
            if !vertical && self.quarter_ray(index + 1).is_none() {
                return Err("EMPTY_AUTHORITY_RATIO_UNDECIDED");
            }
        }
        let supplied = vec![None; hidden];
        match check.fan_valid(&rays, expected, &supplied, &windows)? {
            true => Ok(()),
            false => Err("SUPPLIED_FAN_INVALID"),
        }
    }

    /// The rays `incoming, hidden..., outgoing` times `sqrt(q_x)`, in the field, when every turn is a twelfth of pi.
    fn frame_rays(&self, check: &Check<'_>) -> Result<Vec<Element>, &'static str> {
        let fan = &self.fan;
        let c2 = fan.exact.cosine_squared.as_ref().ok_or("FAN_WITHOUT_TURN")?;
        let over_pi = principal_turn_over_pi(c2, fan.dot_sign).ok_or("TURN_NOT_PI_RATIONAL")?;
        let left = fan.left.as_ref().ok_or("FAN_WITHOUT_BASIS")?;
        let ratio = fan.exact.left_ratio.as_ref().ok_or("FAN_WITHOUT_BASIS")?;
        let lateral = Num::term(SQRTD, Rat::from_integer(fan.orientation.into()) / ratio);
        let x = &fan.incoming.vector;
        let mut angles = vec![Rat::zero()];
        angles.extend(fan.exact.turns.iter().map(|turn| turn * &over_pi));
        angles.push(over_pi.clone());
        angles
            .iter()
            .map(|angle| {
                let twelfths = angle * r(12);
                let j = twelfths
                    .is_integer()
                    .then(|| twelfths.to_integer().to_i64())
                    .flatten()
                    .filter(|j| (0..=12).contains(j))
                    .ok_or("TURN_OUTSIDE_TWELFTHS")?;
                let cosine = cosine_twelfth(j);
                let sine = check.field.mul(&cosine_twelfth((6 - j).abs()), &lateral);
                Ok(check.primal([
                    cosine.scale(&x[0]).add(&sine.scale(&left.vector[0])),
                    cosine.scale(&x[1]).add(&sine.scale(&left.vector[1])),
                ]))
            })
            .collect()
    }
}

/// `density_bindings` on decimal text operands; an operand that does not parse is a named deferral.
impl ResidentFan {
    pub fn density_bindings_text(
        &self,
        gram: &[(String, String)],
        inverse: &[(String, String)],
        owner: i8,
        expected: i8,
        q: u8,
        supplied: usize,
    ) -> Result<(), &'static str> {
        let read = |items: &[(String, String)]| -> Option<[Rat; 4]> {
            let values: Vec<Rat> = items.iter().map(|(n, d)| crate::chart::ratio(n, d)).collect::<Option<_>>()?;
            <[Rat; 4]>::try_from(values).ok()
        };
        let (Some(gram), Some(inverse)) = (read(gram), read(inverse)) else {
            return Err("INVALID_OPERANDS");
        };
        self.density_bindings(&gram, &inverse, owner, expected, q, supplied)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn q(n: i64, d: i64) -> Rat {
        Rat::new(n.into(), d.into())
    }

    fn field(det: Rat) -> Field {
        Field::new(det).unwrap()
    }

    #[test]
    fn signs_in_the_field_are_exact() {
        let f = field(q(7, 3));
        // sqrt 2 + sqrt 3 - sqrt(2 + 3 + 2 sqrt 6) = 0
        let s = Num(vec![(SQRT2, r(1)), (SQRT3, r(1))]);
        let square = f.mul(&s, &s);
        assert_eq!(square, Num(vec![(0, r(5)), (SQRT2 | SQRT3, r(2))]));
        // cos^2 + sin^2 = 1 for every twelfth
        for j in 0..=12 {
            let c = cosine_twelfth(j);
            let s = cosine_twelfth((6 - j).abs());
            assert_eq!(f.mul(&c, &c).add(&f.mul(&s, &s)), Num::rational(r(1)), "j = {j}");
        }
        // cos(pi/12) - cos(5 pi/12) = sqrt 2 / 2 exactly
        let difference = cosine_twelfth(1).sub(&cosine_twelfth(5));
        assert_eq!(difference, Num::term(SQRT2, q(1, 2)));
        // a near tie the float filter cannot see: 99 sqrt 2 - 70 sqrt(det) with det = 2 (99^2 2 = 19602 > 9800 * 2)
        let g = field(r(2));
        assert_eq!(g.exact_sign(&Num(vec![(SQRT2, r(99)), (SQRTD, r(-70))])), 1);
        assert_eq!(g.exact_sign(&Num(vec![(SQRT2, r(1)), (SQRTD, r(-1))])), 0);
        // 1 + sqrt 2 - sqrt 3 - sqrt(det G) with det G = 3 - 2 sqrt 2 squared... use (sqrt 2 - 1)^2 = 3 - 2 sqrt 2 (not rational):
        // instead det G = 6: sqrt 2 sqrt 3 - sqrt 6 = 0
        let h = field(r(6));
        assert_eq!(h.sign(&Num(vec![(SQRT2 | SQRT3, r(1)), (SQRTD, r(-1))])), 0);
        assert_eq!(h.sign(&Num(vec![(0, q(-1, 10)), (SQRT2 | SQRT3, r(1)), (SQRTD, r(-1))])), -1);
        // q = 5: cos^2(pi/5) = (3 + sqrt 5) / 8
        assert_eq!(h.sign(&Num(vec![(0, r(3)), (SQRT5, r(1)), (SQRT2, r(-4))])), -1);
    }

    #[test]
    fn envelopes_are_the_outward_rounding_of_the_slope() {
        let f = field(r(5));
        // sqrt 2 / 2: 0.707106781186547524400844362|1...
        let m = f.envelope(&Num::term(SQRT2, r(1)), &Num::rational(r(2))).unwrap();
        assert_eq!(m.to_string(), "707106781186547524400844362");
        // (1 + sqrt 5) / -2
        let m = f
            .envelope(&Num(vec![(0, r(1)), (SQRTD, r(1))]), &Num::rational(r(-2)))
            .unwrap();
        assert_eq!(m.to_string(), "-1618033988749894848204586835");
        // a grid point is deferred
        assert!(f.envelope(&Num::rational(r(1)), &Num::rational(r(4))).is_none());
        assert!(f.envelope(&Num::rational(r(0)), &Num::rational(r(4))).is_none());
        // a denominator that is not bounded away from zero is deferred
        assert!(f.envelope(&Num::rational(r(1)), &Num::default()).is_none());
    }

    fn unit(v: [Rat; 2], g: &[Rat; 4]) -> crate::supports::Unit {
        let c = crate::supports::covector(g, &v);
        let squared = &c[0] * &v[0] + &c[1] * &v[1];
        crate::supports::Unit { vector: v, squared }
    }

    /// `G = 4 I`, CCW owner, incoming `(1, 0)`, outgoing `(0, 1)` (a right angle) with one hidden ray at its half, or the
    /// boundary pair `(1, 0)`, `(1, 1)` without hidden rays.
    fn fan(hidden: bool) -> ResidentFan {
        isotropic_fan(r(4), hidden)
    }

    /// `fan` on `G = g I`: the left basis is `J G (1, 0) = (0, g)`.
    fn isotropic_fan(g: Rat, hidden: bool) -> ResidentFan {
        use crate::supports::fan::{AngularFan, FanExact};
        let gram = [g.clone(), r(0), r(0), g.clone()];
        let incoming = unit([r(1), r(0)], &gram);
        if !hidden {
            let outgoing = unit([r(1), r(1)], &gram);
            let fan = AngularFan::for_tests("principal", 1, incoming, outgoing, None, FanExact::default());
            return ResidentFan { fan, gram, owner: 1 };
        }
        let outgoing = unit([r(0), r(1)], &gram);
        let left = unit([r(0), g], &gram);
        let exact = FanExact {
            cosine_squared: Some(r(0)),
            turns: vec![q(1, 2)],
            left_ratio: Some(&left.squared / &incoming.squared),
            ..FanExact::default()
        };
        let fan = AngularFan::for_tests("principal", 1, incoming, outgoing, Some(left), exact);
        ResidentFan { fan, gram, owner: 1 }
    }

    #[test]
    fn a_root_sympy_splits_by_fermat_yields_to_the_reference() {
        // SymPy 1.14 `sqrt(Rational(93327806016, 850593689074072711657))` raises in a fresh process (ORACLE_SYMPY_FACTORINT); the reference
        // takes that root first, projecting the fan, so the check yields and the reference falls as it would without the port
        let g = Rat::new(BigInt::from(93_327_806_016u64), "850593689074072711657".parse().unwrap());
        for hidden in [true, false] {
            let fan = isotropic_fan(g.clone(), hidden);
            let inverse = [g.recip(), r(0), r(0), g.recip()];
            let supplied = usize::from(hidden);
            assert_eq!(fan.density_bindings(&fan.gram, &inverse, 1, 1, 4, supplied), Err("SQUARE_CLASS_FERMAT_SPLIT"));
        }
        // the same fan on a Gram whose roots SymPy factors plainly is proven, also on a large prime square class
        for g in [q(93_327_806_016, 4), q(1_000_000_007, 3)] {
            let fan = isotropic_fan(g.clone(), true);
            let inverse = [g.recip(), r(0), r(0), g.recip()];
            assert_eq!(fan.density_bindings(&fan.gram, &inverse, 1, 1, 4, 1), Ok(()));
        }
    }

    #[test]
    fn a_face_normal_yields_on_its_tangent_root() {
        // `_project_unit` of a face normal takes `sqrt(q_t)` and `sqrt(q / q_t)`: a tangent square SymPy splits by Fermat yields though `q` is plain
        use crate::supports::fan::{AngularFan, FanExact};
        let gram = [r(4), r(0), r(0), r(4)];
        let incoming = unit([r(1), r(0)], &gram);
        let outgoing = unit([r(0), r(1)], &gram);
        let left = unit([r(0), r(4)], &gram);
        let tangent = Rat::new(BigInt::from(93_327_806_016u64), "850593689074072711657".parse().unwrap());
        let build = |tangent_squared: [Option<Rat>; 2]| {
            let exact = FanExact {
                cosine_squared: Some(r(0)),
                turns: vec![q(1, 2)],
                left_ratio: Some(&left.squared / &incoming.squared),
                tangent_squared,
            };
            let fan = AngularFan::for_tests("principal", 1, incoming.clone(), outgoing.clone(), Some(left.clone()), exact);
            ResidentFan { fan, gram: gram.clone(), owner: 1 }
        };
        let inverse = [q(1, 4), r(0), r(0), q(1, 4)];
        assert_eq!(build([None, None]).density_bindings(&gram, &inverse, 1, 1, 4, 1), Ok(()));
        for sides in [[Some(tangent.clone()), None], [None, Some(tangent.clone())]] {
            assert_eq!(build(sides).density_bindings(&gram, &inverse, 1, 1, 4, 1), Err("SQUARE_CLASS_FERMAT_SPLIT"));
        }
    }

    #[test]
    fn a_right_angle_fan_binds_its_rational_half_turn() {
        let fan = fan(true);
        let gram = fan.gram.clone();
        let inverse = [q(1, 4), r(0), r(0), q(1, 4)];
        let check = |expected, q, supplied| fan.density_bindings(&gram, &inverse, 1, expected, q, supplied);
        // the half turn (1, 1) is the B(w) winner: both sectors are exactly pi/4, the EMPTY authority reads a quarter-turn ray
        assert_eq!(check(1, 4, 1), Ok(()));
        assert_eq!(check(1, 3, 1), Ok(()));
        assert_eq!(check(1, 2, 1), Ok(()));
        // pi/5 is narrower than the sectors, and the opposite turn fails the orientation: the reference refuses both
        assert_eq!(check(1, 5, 1), Err("CANONICAL_FAN_INVALID"));
        assert_eq!(check(-1, 4, 1), Err("CANONICAL_FAN_INVALID"));
        assert_eq!(check(1, 4, 2), Err("CARDINALITY_MISMATCH"));
        assert_eq!(fan.density_bindings(&gram, &inverse, -1, 1, 4, 1), Err("OWNER_ORIENTATION_MISMATCH"));
        let doubled = [q(1, 2), r(0), r(0), q(1, 2)];
        assert_eq!(fan.density_bindings(&gram, &doubled, 1, 1, 4, 1), Err("INVERSE_GRAM_MISMATCH"));
        let other = [r(4), r(1), r(1), r(4)];
        assert_eq!(fan.density_bindings(&other, &inverse, 1, 1, 4, 1), Err("GRAM_MISMATCH"));
    }

    #[test]
    fn a_fan_without_hidden_rays_reads_its_boundary_turn() {
        let fan = fan(false);
        let gram = fan.gram.clone();
        let inverse = [q(1, 4), r(0), r(0), q(1, 4)];
        let check = |q| fan.density_bindings(&gram, &inverse, 1, 1, q, 0);
        // a turn of exactly pi/4: within pi/2 and pi/4, not within pi/5
        assert_eq!(check(2), Ok(()));
        assert_eq!(check(4), Ok(()));
        assert_eq!(check(5), Err("SUPPLIED_FAN_INVALID"));
        assert_eq!(fan.density_bindings(&gram, &inverse, 1, 1, 4, 1), Err("CARDINALITY_MISMATCH"));
        assert_eq!(fan.density_bindings(&gram, &inverse, 1, 1, 7, 0), Err("UNSUPPORTED_DECLARATION"));
    }

    #[test]
    fn the_authority_budget_is_the_reference_one() {
        // `_legacy_authority_budget`: ceil(sqrt(ceil(1/w))) lowered while (b - 1)^2 >= 1/w
        for (width, expected) in [(q(1, 1), 1), (q(1, 2), 2), (q(1, 4), 2), (q(1, 5), 3), (q(2, 9), 3), (q(1, 10), 4), (q(3, 1000), 19)] {
            assert_eq!(authority_budget(&width), BigInt::from(expected), "{width}");
        }
    }
}
