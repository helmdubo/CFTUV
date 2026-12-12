//! Read-only mesh for Strip Borders. A transverse cut separates consecutive
//! junctions away from the turn. Both halves share the same edge midpoint,
//! including with the supporting panel on the other side of a rail.
pub mod normals;
pub mod turn_uv;
use crate::SourceBuffers;
use std::collections::{BTreeMap, BTreeSet, HashMap};

const INVALID: &str = "BEVEL_STRIP_BOUNDARIES_INVALID";
pub type Section = (usize, usize, usize);

pub struct StripSurface<'a> {
    base: SourceBuffers<'a>,
    flags: Vec<u8>,
    opened: BTreeSet<usize>,
    extra: Option<Subdivision>,
}

#[derive(Clone, Copy)]
pub(crate) struct StripRails<'a> {
    pub active: &'a [i64],
    opened: &'a BTreeSet<usize>,
}

impl StripRails<'_> {
    // Opening the contacts joins strips on the junction side only. On the
    // supporting panel, the two rails still belong to different strips.
    pub fn panel_corner(self, mesh: &crate::mesh::Mesh<'_>, before: usize, after: usize) -> bool {
        if self.opened.is_empty()
            || [before, after].iter().any(|&s| {
                self.active
                    .binary_search(&(mesh.loop_edges[s] as i64))
                    .is_err()
            })
        {
            return false;
        }
        let (Some(a), Some(b)) = (mesh.opposite(before), mesh.opposite(after)) else {
            return false;
        };
        let left = mesh.loop_edges[mesh.prev(a)];
        let right = mesh.loop_edges[mesh.next(b)];
        left != right && self.opened.contains(&left) && self.opened.contains(&right)
    }
}

#[derive(Default)]
struct Subdivision {
    xyz: Vec<f32>,
    edges: Vec<i32>,
    loops: Vec<i32>,
    sizes: Vec<i32>,
    starts: Vec<i32>,
    // Only appended rows have new indices.
    faces: Vec<usize>,
    halves: Vec<usize>,
}

fn key(a: i32, b: i32) -> (i32, i32) {
    (a.min(b), a.max(b))
}

impl<'a> StripSurface<'a> {
    pub fn new(
        base: SourceBuffers<'a>,
        cuts: &[usize],
        opened: &[usize],
        sections: &[Section],
    ) -> Result<Self, &'static str> {
        base.validate().map_err(|_| "BEVEL_SOURCE_INVALID")?;
        let mut flags = base.edge_seams.to_vec();
        for &id in cuts {
            *flags.get_mut(id).ok_or("BEVEL_CUT_EDGE_UNKNOWN")? = 1;
        }
        for &id in opened {
            if cuts.binary_search(&id).is_ok() {
                return Err(INVALID);
            }
            *flags.get_mut(id).ok_or("BEVEL_CUT_EDGE_UNKNOWN")? = 0;
        }
        let extra = if sections.is_empty() {
            None
        } else {
            Some(Subdivision::split(base, sections, &mut flags)?)
        };
        let mut contacts: BTreeSet<_> = opened.iter().copied().collect();
        if let Some(mesh) = &extra {
            for (i, original) in mesh.halves.iter().enumerate() {
                if contacts.contains(original) {
                    contacts.insert(base.edge_seams.len() + i);
                }
            }
        }
        Ok(Self {
            base,
            flags,
            extra,
            opened: contacts,
        })
    }

    pub fn source(&self) -> SourceBuffers<'_> {
        match &self.extra {
            Some(mesh) => SourceBuffers {
                positions: &mesh.xyz,
                edge_vertices: &mesh.edges,
                edge_seams: &self.flags,
                loop_vertices: &mesh.loops,
                face_sizes: &mesh.sizes,
                face_starts: &mesh.starts,
            },
            None => SourceBuffers {
                edge_seams: &self.flags,
                ..self.base
            },
        }
    }

    pub fn analyze(
        &self,
        name: &str,
        active: &[i64],
        classifier: impl FnOnce(
            &[crate::Unclassified<'_>],
        ) -> Result<Vec<Vec<usize>>, crate::InvalidSource>,
    ) -> Result<crate::AnalysisBundle, crate::InvalidSource> {
        if !active.windows(2).all(|pair| pair[0] < pair[1]) {
            return Err(crate::InvalidSource::EdgeCount);
        }
        crate::analyze_with_sections(
            self.source(),
            self.base.positions.len() / 3,
            name,
            None,
            Some(StripRails {
                active,
                opened: &self.opened,
            }),
            classifier,
        )
    }

    pub fn active_edges(&self, selected: &[i64]) -> Vec<i64> {
        let mut result = selected.to_vec();
        if let Some(mesh) = &self.extra {
            for (i, &original) in mesh.halves.iter().enumerate() {
                if selected.binary_search(&(original as i64)).is_ok() {
                    result.push((self.base.edge_seams.len() + i) as i64);
                }
            }
        }
        result
    }

    pub fn original_face(&self, id: usize) -> usize {
        if id < self.base.face_sizes.len() {
            return id;
        }
        self.extra.as_ref().unwrap().faces[id - self.base.face_sizes.len()]
    }

    // The UV classifier reads Blender rows. Never hand it virtual BMesh IDs.
    pub fn host_loop(
        &self,
        ring: &crate::BoundaryLoop,
    ) -> Result<(Vec<usize>, Vec<usize>, Vec<usize>), &'static str> {
        let mut out = (Vec::new(), Vec::new(), Vec::new());
        for ((&v, &e), &f) in ring
            .vert_indices
            .iter()
            .zip(&ring.edge_indices)
            .zip(&ring.side_face_indices)
        {
            if v >= self.base.positions.len() / 3 {
                continue;
            }
            let edge = if e < self.base.edge_seams.len() {
                e
            } else {
                let extra = self.extra.as_ref().ok_or(INVALID)?;
                *extra
                    .halves
                    .get(e - self.base.edge_seams.len())
                    .ok_or(INVALID)?
            };
            out.0.push(v);
            out.1.push(edge);
            out.2.push(self.original_face(f));
        }
        if out.0.len() < 2 {
            return Err("BEVEL_VIRTUAL_LOOP_UNCLASSIFIED");
        }
        Ok(out)
    }
}

impl Subdivision {
    fn push(&mut self, face: &[i32]) -> Result<(), &'static str> {
        self.starts
            .push(i32::try_from(self.loops.len()).map_err(|_| INVALID)?);
        self.sizes
            .push(i32::try_from(face.len()).map_err(|_| INVALID)?);
        self.loops.extend_from_slice(face);
        Ok(())
    }

    fn split(
        base: SourceBuffers<'_>,
        sections: &[Section],
        flags: &mut Vec<u8>,
    ) -> Result<Self, &'static str> {
        let mut split = BTreeMap::new();
        let mut sides = BTreeSet::new();
        for &(f, a, b) in sections {
            let pairs = split.entry(f).or_insert_with(Vec::new);
            if a == b
                || base.face_sizes.get(f) != Some(&4)
                || pairs.len() == 2
                || pairs
                    .iter()
                    .any(|&(x, y)| [x, y].contains(&a) || [x, y].contains(&b))
            {
                return Err(INVALID);
            }
            pairs.push((a, b));
            sides.extend([a, b]);
        }

        let mut out = Self {
            xyz: base.positions.to_vec(),
            edges: base.edge_vertices.to_vec(),
            loops: Vec::with_capacity(base.loop_vertices.len() + sections.len() * 6),
            ..Self::default()
        };
        let mut mids = HashMap::new();
        let edges = base.edge_vertices.as_chunks::<2>().0;
        let positions = base.positions.as_chunks::<3>().0;
        for e in sides {
            let &[a, b] = edges.get(e).ok_or(INVALID)?;
            let (p, q) = (positions[a as usize], positions[b as usize]);
            let v = i32::try_from(out.xyz.len() / 3).map_err(|_| INVALID)?;
            let mid: [f32; 3] =
                std::array::from_fn(|i| (0.5 * (f64::from(p[i]) + f64::from(q[i]))) as f32);
            if mid == p || mid == q || mids.insert(key(a, b), (e, v)).is_some() {
                return Err("BEVEL_STRIP_SECTION_COLLAPSED");
            }
            out.xyz.extend(mid);
            out.edges[2 * e + 1] = v;
            out.edges.extend([v, b]);
            flags.push(flags[e]);
            out.halves.push(e);
        }
        let mut new_faces = Vec::new();
        let mut revised = Vec::new();
        for (f, (&start, &size)) in base.face_starts.iter().zip(base.face_sizes).enumerate() {
            let cycle = &base.loop_vertices[start as usize..start as usize + size as usize];
            if let Some(pairs) = split.get(&f) {
                let (a, b) = pairs[0];
                let i = (0..4)
                    .find(|&i| {
                        mids.get(&key(cycle[i], cycle[(i + 1) % 4]))
                            .is_some_and(|p| p.0 == a)
                    })
                    .ok_or(INVALID)?;
                let [v, w, x, y] = std::array::from_fn(|j| cycle[(i + j) % 4]);
                let m = mids[&key(v, w)].1;
                let &(_, n) = mids.get(&key(x, y)).filter(|p| p.0 == b).ok_or(INVALID)?;
                if pairs.len() == 2 {
                    // On the center row of an odd profile the longitudinal
                    // and transverse cuts meet at one shared bilinear midpoint.
                    let &(c, p) = mids.get(&key(w, x)).ok_or(INVALID)?;
                    let &(d, q) = mids.get(&key(y, v)).ok_or(INVALID)?;
                    if pairs[1] != (c, d) && pairs[1] != (d, c) {
                        return Err(INVALID);
                    }
                    let center = i32::try_from(out.xyz.len() / 3).map_err(|_| INVALID)?;
                    let point: [f32; 3] = std::array::from_fn(|axis| {
                        (cycle
                            .iter()
                            .map(|&i| f64::from(positions[i as usize][axis]))
                            .sum::<f64>()
                            * 0.25) as f32
                    });
                    out.xyz.extend(point);
                    out.push(&[v, m, center, q])?;
                    new_faces.extend([[w, p, center, m], [x, n, center, p], [y, q, center, n]]);
                    out.faces.extend([f; 3]);
                    for mid in [m, p, n, q] {
                        out.edges.extend([mid, center]);
                        flags.push(1);
                    }
                    continue;
                }
                if mids.contains_key(&key(w, x)) || mids.contains_key(&key(y, v)) {
                    return Err(INVALID);
                }
                out.push(&[v, m, n, y])?;
                new_faces.push([m, w, x, n]);
                out.faces.push(f);
                out.edges.extend([m, n]);
                flags.push(1);
            } else {
                revised.clear();
                for (&v, &w) in cycle.iter().zip(cycle.iter().cycle().skip(1)) {
                    revised.push(v);
                    if let Some(&(_, m)) = mids.get(&key(v, w)) {
                        revised.push(m);
                    }
                }
                out.push(&revised)?;
            }
        }
        for face in new_faces {
            out.push(&face)?;
        }
        Ok(out)
    }
}
