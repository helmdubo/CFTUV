//! Joint selection of paths on crowded faces. The choice belongs to the full polygon:
//! only a single combination with paired interior segments, true boundary segments and exact area is admissible.
use super::*;
use std::collections::HashSet;

const PATH_CAP: usize = 16;
const STEP_CAP: usize = 20_000;
const COMBINATION_CAP: usize = 256;

fn paths(graph: &ChainGraph<'_>) -> (Vec<Vec<usize>>, Option<&'static str>) {
    let mut paths = vec![];
    let mut steps = 0;
    for &head in &graph.heads {
        let mut path = vec![head];
        let mut seen = vec![false; graph.links.len()];
        seen[head] = true;
        let mut options = vec![graph.links[head].iter()];
        while let Some(last) = options.last_mut() {
            steps += 1;
            if steps > STEP_CAP {
                return (paths, Some("CROWDED_STEP_CAP"));
            }
            let Some(&next) = last.find(|&&v| !seen[v]) else {
                options.pop();
                seen[path.pop().unwrap()] = false;
                continue;
            };
            path.push(next);
            seen[next] = true;
            if path.len() < graph.links.len() {
                options.push(graph.links[next].iter());
                continue;
            }
            if graph.tails.contains(&next) {
                if paths.len() == PATH_CAP {
                    return (paths, Some("CROWDED_PATH_CAP"));
                }
                paths.push(path.clone());
            }
            seen[next] = false;
            path.pop();
        }
    }
    (paths, None)
}

struct Segment {
    start: usize,
    end: usize,
    mirrored: bool,
}
struct Points {
    keys: HashMap<Val, usize>,
    points: Vec<Point>,
}
impl Points {
    fn index(&mut self, point: &Point) -> usize {
        let key = Val::tuple_of([Val::terms_of(&point.0), Val::terms_of(&point.1)]);
        *self.keys.entry(key).or_insert_with(|| {
            self.points.push(point.clone());
            self.points.len() - 1
        })
    }
}
fn segments(
    graph: &ChainGraph<'_>,
    path: &[usize],
    face: &Face,
    neighbours: &(EdgeKey, EdgeKey),
    faced: &HashSet<&EdgeKey>,
    points: &mut Points,
) -> Vec<Segment> {
    let start = points.index(&face.points[0]);
    let end = points.index(&face.points[1]);
    let mut result = Vec::with_capacity(path.len() + 2);
    if start != end {
        result.push(Segment {
            start,
            end,
            mirrored: false,
        });
    }
    let mut behind = end;
    let mut last_partners = BTreeSet::from([&neighbours.1]);
    for &i in path {
        let place = &graph.places[i];
        let p = &place.nodes[0].point;
        let at = points.index(&(p.x.clone(), p.y.clone()));
        if at != behind {
            result.push(Segment {
                start: behind,
                end: at,
                mirrored: last_partners
                    .intersection(&place.partners)
                    .any(|k| faced.contains(k)),
            });
        }
        behind = at;
        last_partners = place.partners.clone();
    }
    if behind != start {
        result.push(Segment {
            start: behind,
            end: start,
            mirrored: last_partners.contains(&neighbours.0) && faced.contains(&neighbours.0),
        });
    }
    result
}
struct Variant {
    face: Face,
    segments: Vec<Segment>,
}

fn dot(ctx: &mut ExactCtx<'_>, a: &Point, b: &Point, p: &Point) -> SkelResult<i8> {
    let x = p.0.sub(&a.0).mul(&b.0.sub(&a.0), ctx.products);
    let y = p.1.sub(&a.1).mul(&b.1.sub(&a.1), ctx.products);
    Ok(exact::sign(ctx, &x.add(&y), SIGN_FILTER_BITS)?)
}
struct Boundary {
    edges: Vec<(Point, Point)>,
    cache: HashMap<(usize, usize), bool>,
}
impl Boundary {
    fn holds(
        &mut self,
        ctx: &mut ExactCtx<'_>,
        points: &Points,
        i: usize,
        j: usize,
    ) -> SkelResult<bool> {
        if let Some(known) = self.cache.get(&(i, j)) {
            return Ok(*known);
        }
        let p = &points.points[i];
        let q = &points.points[j];
        let mut found = false;
        for (a, b) in &self.edges {
            if orientation(ctx, a, b, p)? != 0 || orientation(ctx, a, b, q)? != 0 {
                continue;
            }
            if dot(ctx, a, b, p)? >= 0
                && dot(ctx, b, a, p)? >= 0
                && dot(ctx, a, b, q)? >= 0
                && dot(ctx, b, a, q)? >= 0
            {
                found = true;
                break;
            }
        }
        self.cache.insert((i, j), found);
        Ok(found)
    }
}

pub(super) fn resolve(
    ctx: &mut ExactCtx<'_>,
    polygon: &Polygon,
    polygon_area: &IBig,
    fronts: &[Front],
    graphs: &[ChainGraph<'_>],
    neighbours: &HashMap<EdgeKey, (EdgeKey, EdgeKey)>,
    report: Report,
) -> FaceResult<(Vec<Face>, [usize; 4])> {
    let faced = fronts.iter().map(|f| &f.key).collect();
    let mut fixed = vec![];
    let mut options = vec![];
    let mut fixed_total = SqrtSum::zero();
    let mut points = Points {
        keys: HashMap::new(),
        points: vec![],
    };
    let mut sizes = vec![];
    let mut path_counts = vec![];
    let mut exhausted = false;
    let mut no_path = false;
    let mut first = None;
    for (i, (front, graph)) in fronts.iter().zip(graphs).enumerate() {
        let pair = &neighbours[&front.key];
        if !graph.crowded {
            let path = graph
                .simple_path(front, report)
                .map_err(|error| error.after_crowded(first.as_deref()))?;
            let face = graph.face(&path, front, ctx);
            fixed_total = fixed_total.add(&face.doubled_area);
            let segments = segments(graph, &path, &face, pair, &faced, &mut points);
            fixed.push((i, Variant { face, segments }));
            continue;
        }
        let (paths, cap) = paths(graph);
        if let Some(code) = cap {
            if report == Report::Decline {
                return Err(decline(code).into());
            }
            exhausted = true;
        }
        if first.is_none() && report == Report::Detail {
            first = Some(refusal::crowded_reason(graph, front));
        }
        path_counts.push(paths.len());
        let mut variants = vec![];
        for path in paths {
            let face = graph.face(&path, front, ctx);
            if !contour_crossings(ctx, &face.points)?.is_empty()
                || exact::sign(ctx, &face.doubled_area, SIGN_FILTER_BITS)? <= 0
            {
                continue;
            }
            let segments = segments(graph, &path, &face, pair, &faced, &mut points);
            variants.push(Variant { face, segments });
        }
        if variants.is_empty() && cap.is_none() {
            if report == Report::Decline {
                return Err(decline("CROWDED_NO_ADMISSIBLE_PATH").into());
            }
            no_path = true;
        }
        sizes.push(variants.len());
        options.push((i, variants));
    }

    let first = first.as_deref().unwrap_or_default();
    let numbers = || format!("путей на грань {path_counts:?}, пригодных {sizes:?}");
    if no_path {
        return Err(report.refuse(
            "CROWDED_NO_ADMISSIBLE_PATH",
            "FACE_CHAIN_DOES_NOT_CLOSE",
            || format!("{first}; перебор: {}, комбинаций 0", numbers()),
        ));
    }
    let area = SqrtSum::rational(&Rat::from_int(polygon_area.clone()));
    let space = sizes.iter().fold(1usize, |n, &size| n.saturating_mul(size));
    if exhausted || space > COMBINATION_CAP {
        return Err(
            report.refuse("CROWDED_COMBINATION_CAP", "FACE_CHAIN_AMBIGUOUS", || {
                let space = sizes
                    .iter()
                    .fold(IBig::ONE, |n, &size| n * IBig::from(size));
                format!(
                    "{first}; перебор оборван потолком (пути {PATH_CAP}, шаги {STEP_CAP}, \
                     комбинации {COMBINATION_CAP}): {}, пространство {space}",
                    numbers()
                )
            }),
        );
    }
    let mut boundary = Boundary {
        edges: polygon
            .edges()
            .iter()
            .filter(|(a, b, _)| a != b)
            .map(|(a, b, _)| (lattice_point(*a), lattice_point(*b)))
            .collect(),
        cache: HashMap::new(),
    };
    let mut cursor = vec![0; options.len()];
    let mut winner = None;
    let (mut paired, mut bounded, mut exact, mut admissible) = (0usize, 0usize, 0usize, 0usize);
    for _ in 0..space {
        let mut segments: Vec<_> = fixed.iter().flat_map(|(_, v)| &v.segments).collect();
        let mut total = fixed_total.clone();
        for ((_, variants), &index) in options.iter().zip(&cursor) {
            let v = &variants[index];
            segments.extend(&v.segments);
            total = total.add(&v.face.doubled_area);
        }
        let mut seen = HashMap::new();
        for s in &segments {
            *seen.entry((s.start, s.end)).or_insert(0usize) += 1;
        }
        let by_area = total.sub(&area).is_zero();
        let mut by_pairing = true;
        let mut by_boundary = true;
        for s in segments {
            let mirrored = seen.get(&(s.end, s.start)).copied().unwrap_or(0);
            by_pairing &= mirrored == usize::from(s.mirrored) && seen[&(s.start, s.end)] == 1;
            if mirrored == 0 && !boundary.holds(ctx, &points, s.start, s.end)? {
                by_boundary = false;
            }
        }
        paired += usize::from(by_pairing);
        bounded += usize::from(by_boundary);
        exact += usize::from(by_area);
        if by_area && by_pairing && by_boundary {
            if winner.is_some() && report == Report::Decline {
                return Err(decline("FACE_CHAIN_AMBIGUOUS").into());
            }
            admissible += 1;
            winner = Some(cursor.clone());
        }
        for ((_, variants), at) in options.iter().zip(&mut cursor).rev() {
            *at += 1;
            if *at < variants.len() {
                break;
            }
            *at = 0;
        }
    }
    let Some(winner) = winner.filter(|_| admissible == 1) else {
        let (code, outcome) = if admissible > 0 {
            ("FACE_CHAIN_AMBIGUOUS", "FACE_CHAIN_AMBIGUOUS")
        } else {
            (
                "CROWDED_NO_ADMISSIBLE_COMBINATION",
                "FACE_CHAIN_DOES_NOT_CLOSE",
            )
        };
        return Err(report.refuse(code, outcome, || {
            format!(
                "{first}; перебор: {}, комбинаций {space}, по парности {paired}, \
                 по границе области {bounded}, по площади {exact}, допустимых {admissible}",
                numbers()
            )
        }));
    };
    let crowded = [options.len(), path_counts.iter().sum(), space, 1];
    let mut result: Vec<_> = fixed.into_iter().map(|(i, v)| (i, v.face)).collect();
    result.extend(
        options
            .into_iter()
            .zip(winner)
            .map(|((i, mut variants), index)| (i, variants.swap_remove(index).face)),
    );
    result.sort_by_key(|(i, _)| *i);
    Ok((result.into_iter().map(|(_, f)| f).collect(), crowded))
}
