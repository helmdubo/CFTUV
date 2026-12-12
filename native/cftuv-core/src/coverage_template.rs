//! `wavefront.coverage_template.build_template` of the coverage run just made (TEMPLATE_RECORD_NATIVE_V1).
//!
//! The recording pass of a width step asks for the coverage with its sign trace and then builds, face by face, the affine form
//! `base + alpha * slope` of every cut point. Every number of that form comes from this run: the signs and values of the trace, the
//! clipped contour, the face's line and the prime universe. The oracle divides `-sqrt(q)` by `v(cur) - v(next)` with the universe on a
//! fork of the coverage budget whose price is discarded, so its answer is the canonical value and its only observable cost is a
//! refusal by exhaustion. Here the same division uses the conjugation plan of the divisor ([`exact::conjugation_plan`]) or, outside
//! the line universe, the oracle's full division on a private copy of the coverage memory with a zero budget. Both require every
//! split and prime support to be known already. Anything else, and every case where the oracle
//! returns `None` (a front on a vertex, a face of fewer than three points, a contour that disagrees), is a named [`Yield`]: the
//! host runs the oracle itself, unchanged.

use cftuv_canon::CanonMemory;

use crate::coverage::{Answer, Clipped, Partition, Point, Trace, Vertex};
use crate::exact;
use crate::num::{IBig, UBig};
use crate::products::ProductMemo;
use crate::pyfloat;
use crate::rat::{Coef, Rat};
use crate::sqrt_sum::{SqrtSum, Term};

/// Why the native recorder left a partition to the oracle.
pub type Yield = &'static str;

/// One cut point of a face template: `base + alpha * slope` and its arrival limits (`None`: the front does not move, `q = 0`).
#[derive(Debug, Clone, PartialEq)]
pub struct CutPoint {
    pub base: Point,
    pub slope: Point,
    pub limits: Option<(f64, f64)>,
}

#[derive(Debug, Clone, PartialEq)]
pub enum TemplateItem {
    /// The original point with this index.
    Kept(usize),
    Cut(CutPoint),
}

/// `FaceTemplateV1` without its owner and area (the host has both): behind the front, ahead of it, or cut.
#[derive(Debug, Clone, PartialEq)]
pub enum TemplateFace {
    Behind,
    Ahead,
    Cut(Vec<TemplateItem>),
}

/// `squarefree_split(n)` when the memory answers it for free.
fn known_split(memory: &CanonMemory, n: &IBig) -> Result<(UBig, UBig), Yield> {
    let unsigned = UBig::try_from(n.clone()).map_err(|_| "NEGATIVE_RADICAND")?;
    memory.squarefree_known(&unsigned).ok_or("RADICAND_NOT_IN_MEMORY")
}

/// `SqrtSumV1.radical(1, q)`: `sqrt(p/r) = sqrt(p*r)/r`, the split read from the memory.
fn known_root(memory: &CanonMemory, q: &Rat) -> Result<SqrtSum, Yield> {
    if q.is_zero() {
        return Ok(SqrtSum::zero());
    }
    let (integral, coefficient) = if q.denominator() == &UBig::ONE {
        (q.numerator().clone(), Rat::one())
    } else {
        (q.numerator() * IBig::from(q.denominator().clone()), Rat::reduced(IBig::ONE, q.denominator().clone()))
    };
    let (outside, inside) = known_split(memory, &integral)?;
    let term = Term { radicand: inside, coef: Coef::fraction(coefficient.mul(&Rat::from_int(IBig::from(outside)))) };
    Ok(SqrtSum::from_terms_unchecked(vec![term]))
}

/// `_divide_with_prime_universe(numerator, denominator, universe)` when the coverage has paid for all its memory requests.
fn known_quotient(memory: &CanonMemory, replay: &mut Option<CanonMemory>, products: &mut ProductMemo, numerator: &SqrtSum, denominator: &SqrtSum, universe: &[UBig]) -> Result<SqrtSum, Yield> {
    if denominator.is_zero() {
        return Err("ZERO_DIVISOR");
    }
    let Some(plan) = exact::conjugation_plan(denominator, universe, products) else {
        // A vertex may contain radicals absent from the lines. Coverage divided by this same divisor on the crossing edge.
        // Replay its exact fallback on the original operands. Even a hit touches the LRU, so isolate it once per partition.
        let mut ctx = exact::ExactCtx {
            memory: replay.get_or_insert_with(|| memory.clone()),
            budget: &mut cftuv_canon::WorkBudget::bounded(0),
            counts: &mut Default::default(),
            products,
        };
        return exact::divide_with_prime_universe(&mut ctx, numerator, denominator, universe).map_err(|_| "DIVISOR_OUTSIDE_THE_UNIVERSE");
    };
    for prime in &plan.primes {
        match memory.squarefree_known(prime) {
            Some((outside, inside)) if outside == UBig::ONE && inside == *prime => {}
            _ => return Err("PRIME_NOT_IN_MEMORY"),
        }
    }
    let inverse = Rat::one().div(&plan.rational).map_err(|_| "ZERO_DIVISOR")?;
    Ok(numerator.mul(&plan.conjugate, products).scaled(&inverse))
}

/// `_approximate(value)`: the left fold of `float(c) * math.sqrt(m)` over the terms (`0.0` for zero).
fn approximate(value: &SqrtSum) -> Result<f64, Yield> {
    let mut total = 0.0f64;
    for term in value.terms() {
        let coefficient = pyfloat::rat_to_f64(term.coef.value()).map_err(|_| "FLOAT_OVERFLOW")?;
        total += coefficient * pyfloat::math_sqrt(&term.radicand).map_err(|_| "FLOAT_OVERFLOW")?;
    }
    Ok(total)
}

/// `_arrival_limits(alpha, q, first, second)`.
fn arrival_limits(alpha: &Rat, q: &Rat, first: &SqrtSum, second: &SqrtSum) -> Result<(f64, f64), Yield> {
    let root = pyfloat::rat_to_f64(q).map_err(|_| "FLOAT_OVERFLOW")?.sqrt();
    if root == 0.0 {
        return Err("FLOAT_ROOT_ZERO"); // the oracle's `v / root` raises `ZeroDivisionError`
    }
    let alpha = pyfloat::rat_to_f64(alpha).map_err(|_| "FLOAT_OVERFLOW")?;
    let one = alpha + approximate(first)? / root;
    let two = alpha + approximate(second)? / root;
    Ok(if one <= two { (one, two) } else { (two, one) })
}

/// `build_template(partition, alpha, ...)` of an exact run with its traces: one [`TemplateFace`] per face, or the reason to yield.
pub fn record_template(memory: &CanonMemory, products: &mut ProductMemo, partition: &Partition, alpha: &Rat, universe: &[UBig], answer: &Answer, traces: &[Trace]) -> Result<Vec<TemplateFace>, Yield> {
    let Answer::Exact { faces: outs, .. } = answer else {
        return Err("COVERAGE_NOT_EXACT");
    };
    let faces = partition.faces();
    if !partition.is_exact() || outs.len() != faces.len() || traces.len() != faces.len() {
        return Err("TRACES_INCOMPLETE");
    }
    let mut template = Vec::with_capacity(faces.len());
    let mut replay = None;
    for ((face, out), trace) in faces.iter().zip(outs).zip(traces) {
        let line = face.line().ok_or("FACE_WITHOUT_LINE")?;
        let (points, signs) = (face.points(), &trace.signs);
        let moving = !line.q.is_zero();
        if moving && points.len() < 3 {
            return Err("FACE_BELOW_THREE_POINTS");
        }
        if signs.len() != points.len() || trace.values.len() != points.len() {
            return Err("TRACE_DISAGREES");
        }
        if signs.iter().all(|sign| *sign <= 0) {
            if out.clipped != Clipped::Unchanged {
                return Err("CONTOUR_DISAGREES");
            }
            template.push(TemplateFace::Behind);
            continue;
        }
        if signs.iter().all(|sign| *sign >= 0) {
            if out.clipped != Clipped::Empty {
                return Err("CONTOUR_DISAGREES");
            }
            template.push(TemplateFace::Ahead);
            continue;
        }
        if moving && signs.contains(&0) {
            return Err("FRONT_ON_A_VERTEX");
        }
        let Clipped::Polygon(vertices) = &out.clipped else {
            return Err("CONTOUR_DISAGREES");
        };
        let root = known_root(memory, &line.q)?;
        let negative_root = root.neg();
        let size = points.len();
        let mut items = Vec::with_capacity(vertices.len());
        let mut position = 0;
        for current in 0..size {
            let following = (current + 1) % size;
            if signs[current] <= 0 {
                if !matches!(vertices.get(position), Some(Vertex::Kept(index)) if *index == current) {
                    return Err("CONTOUR_DISAGREES");
                }
                items.push(TemplateItem::Kept(current));
                position += 1;
            }
            if signs[current] == 0 || signs[following] == 0 || (signs[current] > 0) == (signs[following] > 0) {
                continue;
            }
            let Some(Vertex::Cut(point)) = vertices.get(position) else {
                return Err("CONTOUR_DISAGREES");
            };
            let point: &Point = point;
            position += 1;
            let ((x0, y0), (x1, y1)) = (&points[current], &points[following]);
            let (share, limits) = if root.is_zero() {
                (SqrtSum::zero(), None)
            } else {
                let divisor = trace.values[current].sub(&trace.values[following]);
                let share = known_quotient(memory, &mut replay, products, &negative_root, &divisor, universe)?;
                (share, Some(arrival_limits(alpha, &line.q, &trace.values[current], &trace.values[following])?))
            };
            let slope = (x1.sub(x0).mul(&share, products), y1.sub(y0).mul(&share, products));
            let base = (point.0.sub(&slope.0.scaled(alpha)), point.1.sub(&slope.1.scaled(alpha)));
            // the oracle's own check: the template at `alpha` is the clipped contour
            // (`SqrtSumV1` equality is the dataclass's: the values, whatever the Python type of a coefficient)
            if !base.0.add(&slope.0.scaled(alpha)).difference_is_zero(&point.0) || !base.1.add(&slope.1.scaled(alpha)).difference_is_zero(&point.1) {
                return Err("SELF_CHECK_FAILED");
            }
            items.push(TemplateItem::Cut(CutPoint { base, slope, limits }));
        }
        if position != vertices.len() {
            return Err("CONTOUR_DISAGREES");
        }
        template.push(TemplateFace::Cut(items));
    }
    Ok(template)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::coverage::{coverage_at, Face, Line};
    use crate::exact::{ExactCtx, UniverseStore};
    use crate::sqrt_sum::SignCounts;
    use cftuv_canon::WorkBudget;

    fn rat(n: i64, d: u64) -> Rat {
        Rat::reduced(IBig::from(n), UBig::from(d))
    }

    fn point(x: i64, y: i64) -> Point {
        (SqrtSum::rational(&rat(x, 1)), SqrtSum::rational(&rat(y, 1)))
    }

    /// A square cut by `x = alpha * sqrt(q)` (`a = 1, b = 0, c = 0`) and a triangle far behind it.
    fn partition(q: Rat) -> Partition {
        let square = Face::new(vec![point(0, 0), point(4, 0), point(4, 4), point(0, 4)], Some(Line { a: rat(1, 1), b: rat(0, 1), c: rat(0, 1), q: q.clone() }));
        let behind = Face::new(vec![point(-9, 0), point(-8, 0), point(-8, 1)], Some(Line { a: rat(1, 1), b: rat(0, 1), c: rat(0, 1), q }));
        Partition::new(true, vec![square, behind])
    }

    fn recorded(partition: &Partition, alpha: &Rat) -> (Result<Vec<TemplateFace>, Yield>, Answer) {
        let (mut memory, mut budget, mut counts, mut products) = (CanonMemory::new(), WorkBudget::unlimited(), SignCounts::default(), ProductMemo::new());
        let run = {
            let mut ctx = ExactCtx { memory: &mut memory, budget: &mut budget, counts: &mut counts, products: &mut products };
            coverage_at(&mut ctx, partition, alpha, UniverseStore::Absent, false, true)
        };
        let answer = run.outcome.expect("an exact coverage");
        (record_template(&memory, &mut products, partition, alpha, &run.universe, &answer, &run.traces), answer)
    }

    #[test]
    fn a_cut_point_is_its_affine_form_at_the_recorded_alpha() {
        let partition = partition(rat(2, 1));
        let alpha = rat(3, 2);
        let (template, _) = recorded(&partition, &alpha);
        let template = template.expect("the memory the coverage left answers every split");
        assert_eq!(template[1], TemplateFace::Behind);
        let TemplateFace::Cut(items) = &template[0] else { panic!("the square is cut") };
        assert_eq!(items.iter().filter(|item| matches!(item, TemplateItem::Kept(_))).count(), 2);
        // the front x = (3/2) sqrt(2) moves at sqrt(2) per unit of alpha: both cut points slide by (sqrt(2), 0)
        for item in items {
            if let TemplateItem::Cut(cut) = item {
                assert_eq!(cut.slope.1, SqrtSum::zero());
                assert_eq!(cut.slope.0.terms().len(), 1);
                assert_eq!(cut.slope.0.terms()[0].radicand, UBig::from(2u8));
                assert_eq!(cut.slope.0.terms()[0].coef.value(), &rat(1, 1));
                let (low, high) = cut.limits.expect("a moving front has limits");
                assert!(low < 1.5 && 1.5 < high);
            }
        }
    }

    #[test]
    fn a_divisor_outside_the_line_universe_reuses_the_exact_coverage_division() {
        // x = alpha cuts the two sides of (0,0), (sqrt(3),3), (0,6). The line's q=1 supplies no prime 3.
        let root = SqrtSum::from_terms(vec![Term { radicand: UBig::from(3u8), coef: Coef::fraction(rat(1, 1)) }]).unwrap();
        let face = Face::new(
            vec![point(0, 0), (root.clone(), point(0, 3).1), point(0, 6)],
            Some(Line { a: rat(1, 1), b: rat(0, 1), c: rat(0, 1), q: rat(1, 1) }),
        );
        let (template, _) = recorded(&Partition::new(true, vec![face]), &rat(1, 1));
        let template = template.expect("the coverage already divided by both signed roots");
        let TemplateFace::Cut(items) = &template[0] else { panic!("the triangle is cut") };
        let cuts: Vec<_> = items.iter().filter_map(|item| match item {
            TemplateItem::Cut(cut) => Some((&cut.base, &cut.slope)),
            TemplateItem::Kept(_) => None,
        }).collect();
        assert_eq!(cuts, vec![(&point(0, 0), &(point(1, 0).0, root.clone())), (&point(0, 6), &(point(1, 0).0, root.neg()))]);

        // Without the coverage's memory even the first prime-support request would cost work.
        assert_eq!(known_quotient(&CanonMemory::new(), &mut None, &mut ProductMemo::new(), &point(1, 0).0, &root, &[]), Err("DIVISOR_OUTSIDE_THE_UNIVERSE"));
    }

    #[test]
    fn a_split_the_memory_does_not_hold_yields() {
        let partition = partition(rat(2, 1));
        let alpha = rat(3, 2);
        let (mut warm, mut budget, mut counts, mut products) = (CanonMemory::new(), WorkBudget::unlimited(), SignCounts::default(), ProductMemo::new());
        let run = {
            let mut ctx = ExactCtx { memory: &mut warm, budget: &mut budget, counts: &mut counts, products: &mut products };
            coverage_at(&mut ctx, &partition, &alpha, UniverseStore::Absent, false, true)
        };
        let answer = run.outcome.expect("an exact coverage");
        // a cold memory: the oracle would pay for the radical of sqrt(q), so the recorder yields by name
        let cold = CanonMemory::new();
        assert_eq!(record_template(&cold, &mut products, &partition, &alpha, &run.universe, &answer, &run.traces), Err("RADICAND_NOT_IN_MEMORY"));
        assert!(record_template(&warm, &mut products, &partition, &alpha, &run.universe, &answer, &run.traces).is_ok());
    }

    #[test]
    fn a_front_on_a_vertex_yields() {
        // a diamond whose left and right corners straddle `x = 2` and whose top and bottom corners sit on it
        let diamond = Face::new(vec![point(0, 2), point(2, 0), point(4, 2), point(2, 4)], Some(Line { a: rat(1, 1), b: rat(0, 1), c: rat(0, 1), q: rat(1, 1) }));
        let partition = Partition::new(true, vec![diamond]);
        let (template, _) = recorded(&partition, &rat(2, 1));
        assert_eq!(template, Err("FRONT_ON_A_VERTEX"));
    }
}
