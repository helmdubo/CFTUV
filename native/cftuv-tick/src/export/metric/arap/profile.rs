//! One profile Cholesky factorization per proposal. Row zero is the pin.
use super::{Triangle, ITERATIONS};

const WORK_CAP: u128 = 60_000_000;

struct Row {
    first: usize,
    below: Vec<f64>,
    diagonal: f64,
}

pub(super) struct Factor(Vec<Row>);

fn check_work(first: &[usize], triangles: usize) -> Result<(), String> {
    let mut work = ITERATIONS as u128 * 64 * triangles as u128;
    for (index, &start) in first.iter().enumerate() {
        let width = (index - start) as u128;
        work += width * width + ITERATIONS as u128 * 4 * width;
    }
    if work > WORK_CAP {
        return Err(format!(
            "the ARAP proposal was not tried: its structural work {work} exceeds the cap {WORK_CAP} ({} vertices, {triangles} triangles)",
            first.len()
        ));
    }
    Ok(())
}

impl Factor {
    pub(super) fn assemble(triangles: &[Triangle], count: usize) -> Result<Self, String> {
        // All structural entries, including zero cotangents, contribute to the
        // work cap. Check the profile before allocating its fill-in.
        let mut first: Vec<_> = (0..count).collect();
        for edge in triangles.iter().flatten() {
            let high = edge.a.max(edge.b);
            let low = edge.a.min(edge.b);
            if low != 0 {
                first[high] = first[high].min(low);
            }
        }
        check_work(&first, triangles.len())?;
        let mut rows: Vec<_> = first
            .into_iter()
            .enumerate()
            .map(|(i, start)| Row {
                first: start,
                below: vec![0.0; i - start],
                diagonal: 0.0,
            })
            .collect();
        for edge in triangles.iter().flatten() {
            let high = edge.a.max(edge.b);
            let low = edge.a.min(edge.b);
            rows[high].diagonal += edge.weight;
            if low != 0 {
                rows[low].diagonal += edge.weight;
                let row = &mut rows[high];
                row.below[low - row.first] -= edge.weight;
            }
        }
        Self::factor(rows)
    }

    fn factor(mut rows: Vec<Row>) -> Result<Self, String> {
        for i in 1..rows.len() {
            let (previous, tail) = rows.split_at_mut(i);
            let row = &mut tail[0];
            for j in row.first..i {
                let other = &previous[j];
                let mut value = row.below[j - row.first];
                for k in row.first.max(other.first)..j {
                    value -= row.below[k - row.first] * other.below[k - other.first];
                }
                row.below[j - row.first] = value / other.diagonal;
            }
            let mut pivot = row.diagonal;
            for &v in &row.below {
                pivot -= v * v;
            }
            if pivot <= 0.0 || pivot.is_nan() {
                return Err(format!(
                    "the ARAP system is not positive definite at unknown {} (pivot {}): the owner triangles are numerically degenerate",
                    i - 1, pivot_text(pivot)
                ));
            }
            row.diagonal = pivot.sqrt();
        }
        Ok(Self(rows))
    }

    pub(super) fn substitute(&self, rhs: &mut [[f64; 2]]) {
        for (i, row) in self.0.iter().enumerate().skip(1) {
            let [mut x, mut y] = rhs[i];
            for (v, [a, b]) in row.below.iter().zip(&rhs[row.first..i]) {
                x -= v * a;
                y -= v * b;
            }
            rhs[i] = [x / row.diagonal, y / row.diagonal];
        }
        for (i, row) in self.0.iter().enumerate().skip(1).rev() {
            let [x, y] = rhs[i].map(|v| v / row.diagonal);
            rhs[i] = [x, y];
            for (v, [a, b]) in row.below.iter().zip(&mut rhs[row.first..i]) {
                *a -= v * x;
                *b -= v * y;
            }
        }
    }
}

// CPython repr uses the shortest round-tripping, even-rounded decimal and
// signed exponents with at least two digits.
fn pivot_text(value: f64) -> String {
    let shortest = format!("{value:e}");
    let Some((mantissa, exponent)) = shortest.split_once('e') else {
        return shortest.to_ascii_lowercase();
    };
    let exp: i32 = exponent.parse().unwrap();
    let precision = mantissa.split_once('.').map_or(0, |(_, tail)| tail.len());
    if (-4..16).contains(&exp) {
        return format!("{value:.*}", (precision as i32 - exp).max(1) as usize);
    }
    // Near a power of two the nearest decimal at this precision can land
    // outside the shorter half of the rounding interval.
    let even = format!("{value:.precision$e}");
    let digits = if even.parse() == Ok(value) {
        even.split_once('e').unwrap().0
    } else {
        mantissa
    };
    format!("{digits}e{exp:+03}")
}

#[test]
fn pivot_text_rounds_ties_to_even_and_preserves_the_shortest_exponent_form() {
    assert_eq!(pivot_text(-1_000_000_000_000_000.25), "-1000000000000000.2");
    assert_eq!(pivot_text(-2.0f64.powi(-24)), "-5.960464477539063e-08");
    assert_eq!(pivot_text(-1.0e16), "-1e+16");
    assert_eq!(pivot_text(-0.0), "-0.0");
    assert_eq!(pivot_text(f64::NAN), "nan");
}
