//! Binary64 line preview. Fans and first exits are fixed for a selection.
//! Only offsets, subsequent face crossings and display lines depend on the width.

use std::collections::HashSet;
use std::time::Instant;

use crate::frame_mesh::Point;

mod facts;
mod seed;

#[derive(Debug)]
struct Face {
    normal: Point,
    centroid: Point,
    size: f64,
    points: Vec<Point>,
    neighbours: Vec<Option<Crossing>>,
}

#[derive(Debug, Clone, Copy)]
struct Crossing {
    edge: usize,
    next: usize,
    entry: usize,
}

#[derive(Debug)]
struct Ray {
    face: usize,
    origin: Point,
    direction: Point,
    scale: f64,
    reach: f64,
    crossing: Option<Crossing>,
}

#[derive(Debug)]
struct Side {
    face: usize,
    start: Point,
    end: Point,
    rays: Vec<Ray>,
    gentle: bool,
    limited: bool,
}

#[derive(Debug)]
struct Run {
    patch: i64,
    sides: Vec<Side>,
    ends: Option<[Option<Ray>; 2]>,
}

#[derive(Debug)]
pub struct Contour {
    faces: Vec<Face>,
    runs: Vec<Run>,
    outcomes: Vec<(String, usize)>,
    step_limit: usize,
    straight_sine: f64,
}

#[derive(Debug)]
pub struct Lines {
    pub width: f64,
    pub lift: f64,
    pub starts: Vec<u64>,
    pub points: Vec<Point>,
    /// Clipped points, limited mitres, march limit, folds, skipped runs.
    pub counts: [usize; 5],
    pub original: Vec<(String, usize)>,
    pub seconds: f64,
}

#[derive(Clone, Copy)]
struct Placed {
    point: Point,
    normal: Point,
    side: usize,
    corner: bool,
    clipped: bool,
    gentle: bool,
}

fn sub(a: Point, b: Point) -> Point {
    std::array::from_fn(|i| a[i] - b[i])
}

fn along(point: Point, direction: Point, distance: f64) -> Point {
    std::array::from_fn(|i| point[i] + direction[i] * distance)
}

fn lift(point: Point, normal: Point, height: f64) -> Point {
    if height == 0.0 {
        point
    } else {
        along(point, normal, height)
    }
}

fn dot(a: Point, b: Point) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross(a: Point, b: Point) -> Point {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}

fn length(value: Point) -> f64 {
    dot(value, value).sqrt()
}

fn unit(value: Point) -> Option<Point> {
    let size = length(value);
    (size > 0.0 && size.is_finite()).then(|| value.map(|x| x / size))
}

impl Face {
    fn edge(&self, index: usize) -> Point {
        sub(self.points[(index + 1) % self.points.len()], self.points[index])
    }

    fn exit(&self, point: Point, direction: Point, entry: Option<usize>) -> (f64, Option<Crossing>) {
        let mut best = f64::INFINITY;
        let mut next = None;
        for (index, &origin) in self.points.iter().enumerate() {
            if Some(index) == entry {
                continue;
            }
            let edge = self.edge(index);
            let denominator = dot(cross(direction, edge), self.normal);
            if denominator.abs() <= 1e-12 * length(edge) {
                continue;
            }
            let offset = sub(origin, point);
            let distance = dot(cross(offset, edge), self.normal) / denominator;
            if distance <= 1e-10 * self.size || distance >= best {
                continue;
            }
            let across = dot(cross(offset, direction), self.normal) / denominator;
            if (-1e-9..=1.0 + 1e-9).contains(&across) {
                best = distance;
                next = self.neighbours[index];
            }
        }
        (best, next)
    }
}

impl Contour {
    fn place(&self, ray: &Ray, width: f64, counts: &mut [usize; 5]) -> (Point, Point, bool) {
        let mut face = &self.faces[ray.face];
        let distance = ray.scale * width;
        if distance <= ray.reach {
            return (along(ray.origin, ray.direction, distance), face.normal, false);
        }
        let mut point = along(ray.origin, ray.direction, ray.reach);
        let Some(mut crossing) = ray.crossing else { return (point, face.normal, true) };
        let mut direction = ray.direction;
        let mut remaining = distance - ray.reach;
        for _ in 0..self.step_limit {
            let following = &self.faces[crossing.next];
            let Some(hinge) = unit(face.edge(crossing.edge)) else { return (point, face.normal, true) };
            let Some(mut inward) = unit(cross(following.normal, hinge)) else { return (point, face.normal, true) };
            if dot(inward, sub(following.centroid, point)) < 0.0 {
                inward = inward.map(|v| -v);
            }
            let parallel = dot(direction, hinge);
            let perpendicular = (1.0 - parallel * parallel).max(0.0).sqrt();
            let Some(turned) = unit(std::array::from_fn(|i| hinge[i] * parallel + inward[i] * perpendicular)) else {
                return (point, face.normal, true);
            };
            let (travel, leaving) = following.exit(point, turned, Some(crossing.entry));
            if remaining <= travel {
                return (along(point, turned, remaining), following.normal, false);
            }
            point = along(point, turned, travel);
            remaining -= travel;
            let Some(next) = leaving else { return (point, following.normal, true) };
            face = following;
            direction = turned;
            crossing = next;
        }
        counts[2] += 1;
        (point, face.normal, true)
    }

    fn run(&self, run: &Run, width: f64, counts: &mut [usize; 5]) -> Vec<Placed> {
        let mut points = Vec::with_capacity(run.sides.len() + 2);
        let end = |index: usize, ray: &Option<Ray>, first: bool, counts: &mut [usize; 5]| {
            let side = &run.sides[index];
            let (point, normal, clipped) = match ray {
                Some(ray) => self.place(ray, width, counts),
                None => (if first { side.start } else { side.end }, self.faces[side.face].normal, false),
            };
            Placed { point, normal, side: index, corner: false, clipped, gentle: false }
        };
        if let Some([first, _]) = &run.ends {
            points.push(end(0, first, true, counts));
        }
        for (index, side) in run.sides.iter().enumerate() {
            counts[1] += usize::from(side.limited);
            for ray in &side.rays {
                let (point, normal, clipped) = self.place(ray, width, counts);
                points.push(Placed { point, normal, side: index, corner: true, clipped, gentle: side.gentle });
            }
        }
        if let Some([_, last]) = &run.ends {
            points.push(end(run.sides.len() - 1, last, false, counts));
        }
        let closed = run.ends.is_none();
        untangle(&mut points, &run.sides, closed, &mut counts[3]);
        let kept = straighten(points, closed, self.straight_sine);
        counts[0] += kept.iter().filter(|v| v.clipped).count();
        kept
    }

    pub fn preview(&self, width: f64, height: f64, skip: &HashSet<i64>) -> Lines {
        let start = Instant::now();
        let mut out =
            Lines { width, lift: height, starts: vec![0], points: Vec::new(), counts: [0; 5], original: self.outcomes.clone(), seconds: 0.0 };
        for run in &self.runs {
            if skip.contains(&run.patch) {
                out.counts[4] += 1;
                continue;
            }
            let placed = self.run(run, width, &mut out.counts);
            let closed = run.ends.is_none();
            if placed.is_empty() || (!closed && placed.len() < 2) {
                continue;
            }
            let at = out.points.len();
            out.points.extend(placed.iter().map(|v| lift(v.point, v.normal, height)));
            if closed {
                out.points.push(out.points[at]);
            }
            out.starts.push(out.points.len() as u64);
            if !closed {
                let first = &run.sides[0];
                let last = &run.sides[run.sides.len() - 1];
                let ends = [out.points[at], out.points[out.points.len() - 1]];
                out.points.extend([lift(first.start, self.faces[first.face].normal, height), ends[0]]);
                out.starts.push(out.points.len() as u64);
                out.points.extend([lift(last.end, self.faces[last.face].normal, height), ends[1]]);
                out.starts.push(out.points.len() as u64);
            }
        }
        out.seconds = start.elapsed().as_secs_f64();
        out
    }
}

fn swallowed(first: Placed, second: Placed, sides: &[Side]) -> bool {
    if first.side == second.side && first.corner == second.corner {
        return false;
    }
    let side = &sides[first.side];
    dot(sub(second.point, first.point), sub(side.end, side.start)) <= 0.0
}

// Rings are stored without their closing duplicate until the final write.
fn untangle(ring: &mut Vec<Placed>, sides: &[Side], closed: bool, folds: &mut usize) {
    if closed {
        let Some(anchor) = ring.iter().position(|point| !point.gentle) else { return };
        ring.rotate_left(anchor);
    }
    let mut index = 0;
    while index + 1 < ring.len() {
        let (left, right) = (ring[index], ring[index + 1]);
        if swallowed(left, right, sides) {
            if left.gentle {
                ring.remove(index);
                index = index.saturating_sub(1);
                continue;
            }
            if right.gentle {
                ring.remove(index + 1);
                continue;
            }
            *folds += 1;
        }
        index += 1;
    }
    while closed && ring.len() > 1 && swallowed(ring[ring.len() - 1], ring[0], sides) {
        if !ring[ring.len() - 1].gentle {
            *folds += 1;
            break;
        }
        ring.pop();
    }
}

fn straighten(ring: Vec<Placed>, closed: bool, tolerance: f64) -> Vec<Placed> {
    let size = ring.len();
    if size < 3 {
        return ring;
    }
    let mut kept = Vec::with_capacity(size);
    for (i, &point) in ring.iter().enumerate() {
        if !closed && (i == 0 || i == size - 1) {
            kept.push(point);
            continue;
        }
        let Some(before) = unit(sub(point.point, ring[(i + size - 1) % size].point)) else { continue };
        let Some(after) = unit(sub(ring[(i + 1) % size].point, point.point)) else { continue };
        if !(length(cross(before, after)) <= tolerance && dot(before, after) > 0.0) {
            kept.push(point);
        }
    }
    kept
}

#[cfg(test)]
mod tests;
