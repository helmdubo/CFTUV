//! Load the packed sample before the first width. Resolve same-patch neighbours and entry indices once.
use std::collections::HashMap;

use super::{Contour, Crossing, Face, Point, Ray, Run, Side};

type Input<T> = Result<T, &'static str>;
const TRUNCATED: &str = "PREVIEW_CONTOUR_SEED_TRUNCATED";
const INVALID: &str = "PREVIEW_CONTOUR_SEED_INVALID";
const MISSING_FACE: &str = "PREVIEW_CONTOUR_FACE_MISSING";
const EDGE_MISMATCH: &str = "PREVIEW_CONTOUR_EDGE_MISMATCH";

struct Cursor<'a>(&'a [u8]);

impl Cursor<'_> {
    fn take<const N: usize>(&mut self) -> Input<[u8; N]> {
        let (value, rest) = self.0.split_first_chunk::<N>().ok_or(TRUNCATED)?;
        self.0 = rest;
        Ok(*value)
    }

    fn flag(&mut self) -> Input<bool> {
        match self.take::<1>()? {
            [0] => Ok(false),
            [1] => Ok(true),
            _ => Err(INVALID),
        }
    }

    fn int(&mut self) -> Input<i64> {
        Ok(i64::from_le_bytes(self.take()?))
    }

    fn count(&mut self, minimum: usize) -> Input<usize> {
        let count = usize::try_from(self.int()?).map_err(|_| INVALID)?;
        (count <= self.0.len() / minimum).then_some(count).ok_or(TRUNCATED)
    }

    fn real(&mut self) -> Input<f64> {
        Ok(f64::from_le_bytes(self.take()?))
    }

    fn point(&mut self) -> Input<Point> {
        Ok([self.real()?, self.real()?, self.real()?])
    }

    fn index(&mut self, ids: &HashMap<i64, usize>) -> Input<usize> {
        ids.get(&self.int()?).copied().ok_or(MISSING_FACE)
    }

    fn ray(&mut self, ids: &HashMap<i64, usize>, faces: &[Face]) -> Input<Ray> {
        let face = self.index(ids)?;
        let edge = self.int()?;
        let neighbour = self.int()?;
        let crossing = if edge < 0 || neighbour < 0 {
            None
        } else {
            let link = faces[face].neighbours.get(edge as usize).copied().flatten().ok_or(EDGE_MISMATCH)?;
            if ids.get(&neighbour) != Some(&link.next) {
                return Err(EDGE_MISMATCH);
            }
            Some(link)
        };
        Ok(Ray { face, origin: self.point()?, direction: self.point()?, scale: self.real()?, reach: self.real()?, crossing })
    }

    fn end(&mut self, ids: &HashMap<i64, usize>, faces: &[Face]) -> Input<Option<Ray>> {
        self.flag()?.then(|| self.ray(ids, faces)).transpose()
    }

    fn run(&mut self, ids: &HashMap<i64, usize>, faces: &[Face]) -> Input<Run> {
        let patch = self.int()?;
        let closed = self.flag()?;
        let count = self.count(59)?;
        if count == 0 {
            return Err(INVALID);
        }
        let mut sides = Vec::with_capacity(count);
        for index in 0..count {
            let face = self.index(ids)?;
            let start = self.point()?;
            let end = self.point()?;
            let rays = self.take::<1>()?[0];
            if rays > 2 || (rays == 0) != (!closed && index == 0) {
                return Err(INVALID);
            }
            let limited = self.flag()?;
            let gentle = self.flag()?;
            let rays = (0..rays).map(|_| self.ray(ids, faces)).collect::<Input<_>>()?;
            sides.push(Side { face, start, end, rays, limited, gentle });
        }
        let ends = if closed { None } else { Some([self.end(ids, faces)?, self.end(ids, faces)?]) };
        Ok(Run { patch, sides, ends })
    }
}

impl Contour {
    pub fn read(bytes: &[u8], outcomes: Vec<(String, usize)>, step_limit: usize, straight_sine: f64) -> Input<Self> {
        let mut src = Cursor(bytes);
        let count = src.count(80)?;
        let mut ids = HashMap::with_capacity(count);
        let mut topology = Vec::with_capacity(count);
        let mut faces = Vec::with_capacity(count);
        for index in 0..count {
            let id = src.int()?;
            let patch = src.int()?;
            let number = src.count(32)?;
            if number < 3 || ids.insert(id, index).is_some() {
                return Err(INVALID);
            }
            let normal = src.point()?;
            let centroid = src.point()?;
            let size = src.real()?;
            let mut points = Vec::with_capacity(number);
            let mut edges = Vec::with_capacity(number);
            for _ in 0..number {
                edges.push(src.int()?);
                points.push(src.point()?);
            }
            faces.push(Face { normal, centroid, size, points, neighbours: Vec::with_capacity(number) });
            topology.push((patch, edges));
        }
        let edge_count = src.count(16)?;
        let mut owners = HashMap::with_capacity(edge_count);
        for _ in 0..edge_count {
            let edge = src.int()?;
            let size = src.count(8)?;
            let mut local = Vec::with_capacity(size);
            for _ in 0..size {
                if let Some(&index) = ids.get(&src.int()?) {
                    local.push(index);
                }
            }
            if owners.insert(edge, local).is_some() {
                return Err(INVALID);
            }
        }
        for (index, (patch, edges)) in topology.iter().enumerate() {
            for (edge, id) in edges.iter().enumerate() {
                let mut neighbours = owners.get(id).into_iter().flatten().copied().filter(|&other| other != index && topology[other].0 == *patch);
                let crossing = match (neighbours.next(), neighbours.next()) {
                    (Some(next), None) => {
                        let entry = topology[next].1.iter().position(|key| key == id).ok_or(EDGE_MISMATCH)?;
                        Some(Crossing { edge, next, entry })
                    }
                    _ => None,
                };
                faces[index].neighbours.push(crossing);
            }
        }
        let runs = (0..src.count(17)?).map(|_| src.run(&ids, &faces)).collect::<Input<_>>()?;
        if !src.0.is_empty() {
            return Err(INVALID);
        }
        Ok(Self { faces, runs, outcomes, step_limit, straight_sine })
    }
}
