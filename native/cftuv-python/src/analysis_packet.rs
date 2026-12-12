//! P2 bridge from the host analyzer. The compiler sees only typed topology facts.
use cftuv_tick::export::snapshot::{Chain, Face, Loop, Neighbour, PatchFacts, Triangle};
use std::slice::ChunksExact;

type Input<T> = Result<T, &'static str>;
const BAD: &str = "INPUT:ANALYSIS_PACKET_INVALID";

struct Packet<'a> {
    ids: ChunksExact<'a, u8>,
    points: ChunksExact<'a, u8>,
}

impl Packet<'_> {
    fn id(&mut self) -> Input<i64> {
        let raw = self.ids.next().ok_or(BAD)?;
        Ok(i64::from_ne_bytes(raw.try_into().map_err(|_| BAD)?))
    }

    fn flag(&mut self) -> Input<bool> {
        match self.id()? {
            0 => Ok(false),
            1 => Ok(true),
            _ => Err(BAD),
        }
    }

    fn scalar(&mut self) -> Input<f64> {
        let raw = self.points.next().ok_or(BAD)?;
        let x = f64::from_ne_bytes(raw.try_into().map_err(|_| BAD)?);
        x.is_finite().then_some(x).ok_or(BAD)
    }

    fn point(&mut self) -> Input<[f64; 3]> {
        Ok([self.scalar()?, self.scalar()?, self.scalar()?])
    }

    fn triple(&mut self) -> Input<[i64; 3]> {
        Ok([self.id()?, self.id()?, self.id()?])
    }

    fn list<T>(&mut self, read: impl Fn(&mut Self) -> Input<T>) -> Input<Vec<T>> {
        let n = usize::try_from(self.id()?).map_err(|_| BAD)?;
        if n > self.ids.len() {
            return Err(BAD);
        }
        (0..n).map(|_| read(self)).collect()
    }

    fn chain(&mut self) -> Input<Chain> {
        Ok(Chain {
            source: self.id()?,
            source_closed: self.flag()?,
            neighbour: match self.id()? {
                0 => "PATCH",
                1 => "MESH_BORDER",
                2 => "SEAM_SELF",
                _ => return Err(BAD),
            }
            .into(),
            closed: self.flag()?,
            vertices: self.list(Self::id)?,
            edges: self.list(Self::id)?,
        })
    }

    fn neighbour(&mut self) -> Input<Neighbour> {
        let id = self.id()?;
        let patch = self.id()?;
        let vertices = self.list(Self::id)?;
        let positions = (0..vertices.len()).map(|_| self.point()).collect::<Input<_>>()?;
        Ok(Neighbour { id, patch, vertices, positions })
    }

    fn patch(&mut self) -> Input<PatchFacts> {
        Ok(PatchFacts {
            id: self.id()?,
            section_vertices: Vec::new(),
            section_normals: Default::default(),
            selected: self.list(Self::id)?,
            vertices: self.list(|p| Ok((p.id()?, p.point()?)))?,
            edges: self.list(|p| Ok((p.id()?, [p.id()?, p.id()?])))?,
            faces: self.list(|p| {
                Ok(Face { id: p.id()?, vertices: p.list(Self::id)?, edges: p.list(Self::id)?, triangles: p.list(Self::id)?, normal: p.point()? })
            })?,
            triangles: self.list(|p| {
                Ok(Triangle {
                    id: p.id()?,
                    face: p.id()?,
                    vertices: p.triple()?,
                    edges: p.triple()?.map(|edge| (edge != -1).then_some(edge)),
                    normal: p.point()?,
                })
            })?,
            loops: self.list(|p| {
                Ok(Loop { kind: if p.flag()? { "HOLE" } else { "OUTER" }.into(), corners: p.list(Self::triple)?, chains: p.list(Self::chain)? })
            })?,
            neighbours: self.list(Self::neighbour)?,
        })
    }
}

pub fn read(indices: &[u8], xyz: &[u8]) -> Input<Vec<PatchFacts>> {
    let mut p = Packet { ids: indices.chunks_exact(8), points: xyz.chunks_exact(8) };
    if !p.ids.remainder().is_empty() || !p.points.remainder().is_empty() {
        return Err(BAD);
    }
    let patches = p.list(Packet::patch)?;
    if p.ids.len() != 0 || p.points.len() != 0 || patches.is_empty() {
        return Err(BAD);
    }
    Ok(patches)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn truncated_or_unconsumed_facts_are_rejected() {
        let ids: Vec<_> = [1_i64, 5, 1, 9, 1, 7, 0, 0, 0, 0, 0].into_iter().flat_map(i64::to_ne_bytes).collect();
        let xyz: Vec<_> = [0_f64, -1., 2.].into_iter().flat_map(f64::to_ne_bytes).collect();
        let patch = &read(&ids, &xyz).unwrap()[0];
        assert_eq!(patch.selected, [9]);
        assert_eq!(patch.vertices, [(7, [0., -1., 2.])]);
        for n in 0..ids.len() {
            assert!(read(&ids[..n], &xyz).is_err());
        }
        assert!(read(&ids, &xyz[..16]).is_err());
        assert!(read(&ids, &xyz.repeat(2)).is_err());
        assert!(read(&ids.repeat(2), &xyz).is_err());
    }
}
