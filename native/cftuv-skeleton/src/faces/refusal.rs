//! A failed face proof carries the same evidence as the kernel's partition.
//! The drop-in bridge still declines to its caller with the original short code.
use super::*;

#[derive(Debug, Clone, PartialEq)]
pub enum FaceError {
    Refused {
        outcome: &'static str,
        detail: String,
    },
    Stage(SkelError),
}

impl From<SkelError> for FaceError {
    fn from(value: SkelError) -> Self {
        Self::Stage(value)
    }
}
impl From<cftuv_core::exact::ExactError> for FaceError {
    fn from(value: cftuv_core::exact::ExactError) -> Self {
        Self::Stage(SkelError::Exact(value))
    }
}

pub(super) type FaceResult<T> = Result<T, FaceError>;

#[derive(Clone, Copy, PartialEq, Eq)]
pub(super) enum Report {
    Decline,
    Detail,
}

impl Report {
    pub(super) fn refuse(
        self,
        code: &'static str,
        outcome: &'static str,
        evidence: impl FnOnce() -> String,
    ) -> FaceError {
        match self {
            Self::Decline => FaceError::Stage(decline(code)),
            Self::Detail => FaceError::Refused {
                outcome,
                detail: evidence(),
            },
        }
    }

    pub(super) fn named(
        self,
        outcome: &'static str,
        evidence: impl FnOnce() -> String,
    ) -> FaceError {
        self.refuse(outcome, outcome, evidence)
    }
}

impl FaceError {
    pub(super) fn after_crowded(self, first: Option<&str>) -> Self {
        match (self, first) {
            (Self::Refused { outcome, detail }, Some(why)) => Self::Refused {
                outcome: "FACE_CHAIN_DOES_NOT_CLOSE",
                detail: format!("{why}; затем отказ другого ребра ({outcome}): {detail}"),
            },
            (other, _) => other,
        }
    }
}

fn fraction(value: &Rat) -> String {
    if value.is_integer() {
        value.numerator().to_string()
    } else {
        format!("{}/{}", value.numerator(), value.denominator())
    }
}

fn number(value: &SqrtSum) -> String {
    if let Some(n) = value.as_rational() {
        return fraction(n.value());
    }
    value
        .terms()
        .iter()
        .map(|term| format!("{}*sqrt({})", fraction(term.coef.value()), term.radicand))
        .collect::<Vec<_>>()
        .join(" + ")
}

fn key(k: &EdgeKey) -> String {
    format!(
        "({})",
        k.iter().map(i64::to_string).collect::<Vec<_>>().join(", ")
    )
}

pub(super) fn duplicate_keys(repeated: &BTreeSet<EdgeKey>) -> String {
    format!(
        "{} вхождений на нескольких рёбрах: [{}]",
        repeated.len(),
        repeated
            .iter()
            .take(3)
            .map(key)
            .collect::<Vec<_>>()
            .join(", ")
    )
}

pub(super) fn crowded_reason(graph: &ChainGraph<'_>, f: &Front) -> String {
    let mut counts = std::collections::BTreeMap::new();
    for place in &graph.places {
        for &partner in &place.partners {
            *counts.entry(partner).or_insert(0usize) += 1;
        }
    }
    let crowded: Vec<_> = counts
        .into_iter()
        .filter(|(_, n)| *n > 2)
        .map(|(p, _)| p)
        .collect();
    let first = crowded
        .iter()
        .take(2)
        .map(|k| key(k))
        .collect::<Vec<_>>()
        .join(", ");
    format!(
        "ребро {:?} -> {:?}: {} участников в трёх и более точках из {}: [{first}]",
        f.start,
        f.end,
        crowded.len(),
        graph.places.len()
    )
}

pub(super) fn check_boundaries(
    ctx: &mut ExactCtx<'_>,
    faces: &[Face],
    doubled_area: &SqrtSum,
    polygon_doubled_area: &IBig,
    report: Report,
) -> FaceResult<()> {
    let mut crossings = 0;
    let mut twisted = 0;
    let mut examples = vec![];
    for face in faces {
        let pairs = contour_crossings(ctx, &face.points)?;
        if pairs.is_empty() {
            continue;
        }
        if report == Report::Decline {
            return Err(decline("FACE_CONTOUR_IS_NOT_SIMPLE").into());
        }
        // The reference checks the predicate and then records the witnesses.
        let pairs = contour_crossings(ctx, &face.points)?;
        crossings += pairs.len();
        twisted += 1;
        if examples.len() < 3 {
            examples.push(format!("{}: {pairs:?}", key(&face.owner)));
        }
    }
    if twisted != 0 {
        return Err(report.named("FACE_CONTOUR_IS_NOT_SIMPLE", || {
            format!(
                "{crossings} пересечений на {twisted} гранях из {}, пары сегментов: {}",
                faces.len(),
                examples.join("; ")
            )
        }));
    }
    for face in faces {
        if exact::sign(ctx, &face.doubled_area, SIGN_FILTER_BITS)? > 0 {
            continue;
        }
        if report == Report::Decline {
            return Err(decline("FACE_IS_NOT_POSITIVE").into());
        }
        let mut guilty = 0;
        let mut areas = vec![];
        for f in faces {
            if exact::sign(ctx, &f.doubled_area, SIGN_FILTER_BITS)? <= 0 {
                guilty += 1;
                if areas.len() < 3 {
                    areas.push(number(&f.doubled_area));
                }
            }
        }
        return Err(report.named("FACE_IS_NOT_POSITIVE", || {
            format!(
                "{guilty} из {}, удвоенные площади: {}",
                faces.len(),
                areas.join(", ")
            )
        }));
    }
    let defect = doubled_area.sub(&SqrtSum::rational(&Rat::from_int(
        polygon_doubled_area.clone(),
    )));
    if !defect.is_zero() {
        return Err(report.named("FACE_AREA_DOES_NOT_REPRODUCE_POLYGON", || number(&defect)));
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        builder::{level_budget, BuilderOptions},
        polygon::{unit_speed_squared, Loop},
        transaction::build_skeleton,
    };
    use cftuv_canon::{CanonMemory, WorkBudget};
    use cftuv_core::{products::ProductMemo, sqrt_sum::SignCounts};

    fn cross(f: impl FnOnce(&mut ExactCtx<'_>, Polygon, Skeleton)) {
        let points = vec![
            (4, 0),
            (10, 0),
            (10, 4),
            (18, 4),
            (18, 8),
            (10, 8),
            (10, 20),
            (4, 20),
            (4, 8),
            (0, 8),
            (0, 4),
            (4, 4),
        ];
        let speeds = (0..points.len())
            .map(|i| unit_speed_squared(points[i], points[(i + 1) % points.len()]))
            .collect();
        let polygon = Polygon::new(vec![Loop { points, speeds }], vec![]).unwrap();
        let mut ctx = ExactCtx {
            memory: &mut CanonMemory::new(),
            budget: &mut WorkBudget::unlimited(),
            counts: &mut SignCounts::default(),
            products: &mut ProductMemo::new(),
        };
        let skeleton = build_skeleton(
            &mut ctx,
            polygon.clone(),
            BuilderOptions::default(),
            level_budget(&polygon),
        )
        .unwrap();
        f(&mut ctx, polygon, skeleton);
    }
    fn refused(outcome: &'static str, detail: &str) -> FaceError {
        FaceError::Refused {
            outcome,
            detail: detail.into(),
        }
    }

    #[test]
    fn losing_the_crossing_node_reports_the_first_incomplete_walk() {
        cross(|ctx, p, mut s| {
            let intact = partition_faces(ctx, &p, &s).unwrap();
            assert_eq!(intact.faces.len(), 12);
            s.nodes.retain(|n| {
                let at = |x: &SqrtSum, k| {
                    x.as_rational()
                        .is_some_and(|n| n.value() == &Rat::from_i64(k))
                };
                !(at(&n.point.x, 7) && at(&n.point.y, 6))
            });
            assert_eq!(s.nodes.len(), 6);
            assert_eq!(
                partition_faces(ctx, &p, &s).unwrap_err(),
                refused(
                    "FACE_CHAIN_DOES_NOT_CLOSE",
                    "ребро (10, 0) -> (10, 4): цепочка 1 точек из 2"
                )
            );
            assert_eq!(
                build_faces(ctx, &p, &s).unwrap_err(),
                decline("FACE_CHAIN_DOES_NOT_CLOSE")
            );
        });
    }

    #[test]
    fn crowded_failures_report_the_counts_and_preserve_short_bridge_codes() {
        cross(|ctx, p, mut s| {
            let mut keys: Vec<_> = p.edges().into_iter().map(|(a, b, _)| edge(a, b)).collect();
            keys.sort();
            s.nodes.truncate(3);
            for node in &mut s.nodes {
                node.kind = EventKind::Edge;
                node.participants = keys.clone();
            }
            assert_eq!(partition_faces(ctx,&p,&s).unwrap_err(),refused("FACE_CHAIN_AMBIGUOUS",
                "ребро (4, 0) -> (10, 0): 11 участников в трёх и более точках из 3: [(0, 4, 4, 4), (0, 8, 0, 4)]; \
                 перебор оборван потолком (пути 16, шаги 20000, комбинации 256): путей на грань [6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6], \
                 пригодных [3, 3, 3, 6, 3, 3, 3, 3, 3, 6, 3, 3], пространство 2125764"));
            assert_eq!(
                build_faces(ctx, &p, &s).unwrap_err(),
                decline("CROWDED_COMBINATION_CAP")
            );
            for node in &mut s.nodes {
                node.participants = vec![vec![4, 0, 10, 0], vec![10, 4, 18, 4]];
            }
            assert_eq!(partition_faces(ctx,&p,&s).unwrap_err(),refused("FACE_CHAIN_DOES_NOT_CLOSE",
                "ребро (4, 0) -> (10, 0): 1 участников в трёх и более точках из 3: [(10, 4, 18, 4)]; \
                 затем отказ другого ребра (FACE_HAS_NO_SKELETON_NODE): ребро (10, 0) -> (10, 4) без узлов"));
            assert_eq!(
                build_faces(ctx, &p, &s).unwrap_err(),
                decline("FACE_HAS_NO_SKELETON_NODE")
            );
        });
    }

    #[test]
    fn a_missing_multiway_packet_and_repeated_span_keep_their_own_causes() {
        cross(|ctx, mut p, mut s| {
            s.nodes[0].kind = EventKind::Multiway;
            s.nodes[0].kinds = vec![EventKind::Edge];
            s.nodes[0].incidences.clear();
            assert_eq!(
                partition_faces(ctx, &p, &s).unwrap_err(),
                refused(
                    "MULTIWAY_NODE_INCIDENCE_UNAVAILABLE",
                    "MULTIWAY_NODE_INCIDENCE_UNAVAILABLE"
                )
            );
            assert_eq!(
                build_faces(ctx, &p, &s).unwrap_err(),
                SkelError::Value("MULTIWAY_NODE_INCIDENCE_UNAVAILABLE".into())
            );
            p.loops.push(p.loops[0].clone());
            assert_eq!(
                partition_faces(ctx, &p, &s).unwrap_err(),
                refused(
                    "TWO_EDGES_SHARE_ONE_SPAN",
                    "12 вхождений на нескольких рёбрах: [(0, 4, 4, 4), (0, 8, 0, 4), (4, 0, 10, 0)]",
                ),
            );
            assert_eq!(
                build_faces(ctx, &p, &s).unwrap_err(),
                decline("TWO_EDGES_SHARE_ONE_SPAN")
            );
        });
    }

    #[test]
    fn the_three_partition_checks_retain_exact_witnesses() {
        cross(|ctx, p, s| {
            let mut built = partition_faces(ctx, &p, &s).unwrap();
            let mut face = built.faces.remove(0);
            let total = built.doubled_area.sub(&face.doubled_area);
            let check = |ctx: &mut ExactCtx<'_>, faces: &[Face]| {
                check_boundaries(
                    ctx,
                    faces,
                    &total,
                    &built.polygon_doubled_area,
                    Report::Detail,
                )
                .unwrap_err()
            };
            assert_eq!(
                check(ctx, &built.faces),
                refused("FACE_AREA_DOES_NOT_REPRODUCE_POLYGON", "-18")
            );
            face.points = [(0, 0), (0, 2), (2, 2), (2, 0)].map(lattice_point).into();
            face.doubled_area = SqrtSum::rational(&Rat::from_i64(-8));
            assert_eq!(
                check(ctx, std::slice::from_ref(&face)),
                refused("FACE_IS_NOT_POSITIVE", "1 из 1, удвоенные площади: -8")
            );
            face.points.swap(2, 3);
            assert_eq!(
                check(ctx, &[face]),
                refused(
                    "FACE_CONTOUR_IS_NOT_SIMPLE",
                    "1 пересечений на 1 гранях из 1, пары сегментов: (4, 0, 10, 0): [(1, 3)]"
                )
            );
        });
    }
}
