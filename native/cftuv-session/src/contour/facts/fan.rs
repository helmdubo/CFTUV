//! Unfold the incident face fan in walking order. A ray keeps the basis of the
//! face containing its angle, even where the adjacent face has a different normal.
use std::f64::consts::{FRAC_PI_2, PI, TAU};

use super::{cross, dot, sub, unit, Endpoint, Patch, Point, Ray, Segment, Side};

const FAN_EPSILON: f64 = 1e-9;
const MITRE_LIMIT: f64 = 4.0;
const GENTLE_TURN: f64 = 1.0;

struct Step {
    face: usize,
    toward: Point,
    across: Point,
    alpha: f64,
}

#[derive(PartialEq)]
enum Stop {
    Reached,
    Boundary,
    Closed,
    Broken,
}

impl Patch<'_> {
    fn step(&self, face: usize, vertex: i64, edge: i64) -> Option<(Step, usize)> {
        let cycle = self.cycle(face);
        let polygon = &self.faces[face];
        let i = cycle.source.vertices.iter().position(|&v| v == vertex)?;
        let n = polygon.points.len();
        let back = (i + n - 1) % n;
        let next = (i + 1) % n;
        let (entry_vertex, exit_vertex, leaving, sign) = if edge == cycle.source.edges[i] {
            (next, back, back, cycle.winding)
        } else if edge == cycle.source.edges[back] {
            (back, next, i, -cycle.winding)
        } else {
            return None;
        };
        let origin = polygon.points[i];
        let toward = unit(sub(polygon.points[entry_vertex], origin))?;
        let outward = unit(sub(polygon.points[exit_vertex], origin))?;
        let across = unit(cross(polygon.normal, toward).map(|x| x * sign))?;
        let alpha = (sign * dot(cross(toward, outward), polygon.normal)).atan2(dot(toward, outward));
        if alpha.abs() <= FAN_EPSILON {
            return None;
        }
        let alpha = if alpha < 0.0 { alpha + TAU } else { alpha };
        Some((Step { face, toward, across, alpha }, leaving))
    }

    fn fan(&self, side: Segment, vertex: i64, target: Option<i64>, steps: &mut Vec<Step>) -> Stop {
        let (mut face, mut edge) = (side.face, side.edge);
        for _ in 0..=self.cycles.len() {
            let Some((step, leaving)) = self.step(face, vertex, edge) else { return Stop::Broken };
            steps.push(step);
            edge = self.cycle(face).source.edges[leaving];
            if Some(edge) == target {
                return Stop::Reached;
            }
            if edge == side.edge {
                return Stop::Closed;
            }
            let Some(link) = self.faces[face].neighbours[leaving] else {
                return if self.owners[&edge].len() == 1 { Stop::Boundary } else { Stop::Broken };
            };
            face = link.next;
        }
        Stop::Closed
    }

    fn ray(&self, steps: &[Step], origin: Point, angle: f64, scale: f64) -> Option<Ray> {
        let mut start = 0.0;
        for (i, step) in steps.iter().enumerate() {
            if angle <= start + step.alpha + 1e-12 || i + 1 == steps.len() {
                let local = (angle - start).max(0.0).min(step.alpha);
                let (cos, sin) = (local.cos(), local.sin());
                let direction = std::array::from_fn(|k| step.toward[k] * cos + step.across[k] * sin);
                let (reach, crossing) = self.faces[step.face].exit(origin, direction, None);
                return Some(Ray { face: step.face, origin, direction, scale, reach, crossing });
            }
            start += step.alpha;
        }
        None
    }

    /// An empty ray list marks a cut in the path. Only reflex mitres can be limited.
    pub(super) fn corner(&self, previous: Segment, next: Segment, side: &mut Side) {
        let mut steps = Vec::new();
        if self.fan(previous, previous.end.vertex, Some(next.edge), &mut steps) != Stop::Reached {
            return;
        }
        let angle = steps.iter().fold(0.0, |sum, step| sum + step.alpha);
        if !(FAN_EPSILON < angle && angle < TAU - FAN_EPSILON) {
            return;
        }
        let origin = next.start.point;
        let scale = 1.0 / (angle / 2.0).sin();
        side.limited = angle >= PI && scale > MITRE_LIMIT;
        side.rays.reserve_exact(if side.limited { 2 } else { 1 });
        if !side.limited {
            side.rays.extend(self.ray(&steps, origin, angle / 2.0, scale));
            side.gentle = (angle - PI).abs() <= GENTLE_TURN;
        } else {
            side.rays.extend(self.ray(&steps, origin, FRAC_PI_2, 1.0));
            side.rays.extend(self.ray(&steps, origin, angle - FRAC_PI_2, 1.0));
        }
    }

    pub(super) fn end(&self, side: Segment, endpoint: Endpoint) -> Option<Ray> {
        let mut steps = Vec::new();
        let stop = self.fan(side, endpoint.vertex, None, &mut steps);
        let angle = steps.iter().fold(0.0, |sum, step| sum + step.alpha);
        if stop == Stop::Boundary && FAN_EPSILON < angle && angle < FRAC_PI_2 - FAN_EPSILON {
            self.ray(&steps, endpoint.point, angle, 1.0 / angle.sin())
        } else {
            self.ray(&steps, endpoint.point, FRAC_PI_2, 1.0)
        }
    }
}
