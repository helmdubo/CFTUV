use crate::{invalid, Ids, Index, LoopKind, OrientedLoop, Result, Segment};
use num_bigint::BigInt;
use num_rational::BigRational;
use num_traits::{Signed, Zero};

type Point = [BigRational; 2];

pub(crate) fn ratio(n: &str, d: &str) -> Option<BigRational> {
    let numerator: BigInt = n.trim().parse().ok()?;
    let denominator: BigInt = d.trim().parse().ok()?;
    (!denominator.is_zero()).then(|| BigRational::new(numerator, denominator))
}

fn coordinate(text: &str) -> Option<BigRational> {
    if let Some(inner) = text
        .strip_prefix("Rational(")
        .and_then(|s| s.strip_suffix(')'))
    {
        let (n, d) = inner.split_once(',')?;
        ratio(n, d)
    } else if let Some(inner) = text
        .strip_prefix("Integer(")
        .and_then(|s| s.strip_suffix(')'))
    {
        ratio(inner, "1")
    } else if let Some((n, d)) = text.split_once('/') {
        ratio(n, d)
    } else {
        ratio(text, "1")
    }
}

pub(crate) struct Chart(pub(crate) Index<Point>);

impl Chart {
    pub(crate) fn read(points: &Index<[String; 2]>) -> Result<Self> {
        let mut chart = Index::new();
        for (vertex, [x, y]) in points {
            let parse = |s: &str| {
                coordinate(s).ok_or_else(|| {
                    invalid(format!("invalid rational chart coordinate for {vertex}"))
                })
            };
            chart.insert(vertex.clone(), [parse(x)?, parse(y)?]);
        }
        Ok(Self(chart))
    }

    pub(crate) fn point(&self, id: &str) -> Result<&Point> {
        self.0
            .get(id)
            .ok_or_else(|| invalid(format!("unknown chart vertex {id}")))
    }

    pub(crate) fn orient(
        &self,
        id: &str,
        kind: LoopKind,
        mut segments: Vec<Segment>,
    ) -> Result<OrientedLoop> {
        let count = segments.len();
        if count == 0 {
            return Err(invalid(format!(
                "BoundaryLoop {id} has no physical segments"
            )));
        }
        let mut area = BigRational::zero();
        for (index, segment) in segments.iter().enumerate() {
            let start = self.point(&segment.start)?;
            let end = self.point(&segment.end)?;
            if end != self.point(&segments[(index + 1) % count].start)? {
                return Err(invalid(format!(
                    "BoundaryLoop {id} is not closed in ordered ChainUse order"
                )));
            }
            area += &start[0] * &end[1] - &end[0] * &start[1];
        }
        if area.is_zero() {
            return Err(invalid(format!("BoundaryLoop {id} has zero planar area")));
        }
        if area.is_positive() != (kind == LoopKind::Outer) {
            segments.reverse();
            for segment in &mut segments {
                std::mem::swap(&mut segment.start, &mut segment.end);
            }
        }
        let mut concave = Ids::new();
        if kind == LoopKind::Outer {
            for (index, segment) in segments.iter().enumerate() {
                let previous = self.point(&segments[(index + count - 1) % count].start)?;
                let current = self.point(&segment.start)?;
                let next = self.point(&segment.end)?;
                let cross = (&current[0] - &previous[0]) * (&next[1] - &current[1])
                    - (&current[1] - &previous[1]) * (&next[0] - &current[0]);
                if cross.is_negative() {
                    concave.insert(segment.start.clone());
                }
            }
        }
        Ok(OrientedLoop {
            id: id.to_owned(),
            segments,
            concave,
        })
    }
}
