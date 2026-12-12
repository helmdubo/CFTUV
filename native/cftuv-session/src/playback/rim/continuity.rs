//! Compile display UV continuity against the reduced mesh once. Only the
//! ordered loop operations survive into pointer previews.
use super::{Anchors, Mesh};
use std::collections::{BTreeMap, HashMap, HashSet};
use std::ops::Range;

mod sections;
mod turns;

type Edge = [usize; 2];
type Corner = (usize, usize); // face and local loop

struct Turn {
    apex: usize,
    fixed: usize,
    free: usize,
    // The corresponding loop on each strip if its end can be squared.
    square: [Option<usize>; 2],
    height: f64,
    along: f64,
    detached: Vec<Range<usize>>,
    shift: f64,
}

struct Arm {
    base: usize,
    ranges: Vec<Range<usize>>,
    tip: Vec<usize>,
}

#[derive(Default)]
pub(super) struct Plan {
    turns: Vec<Turn>,
    sections: Vec<[Arm; 2]>,
}

impl Plan {
    pub(super) fn is_empty(&self) -> bool {
        self.turns.is_empty() && self.sections.is_empty()
    }

    pub(super) fn compile(
        m: &mut Mesh,
        back: &[usize],
        anchors: &Anchors,
        stations: &HashSet<usize>,
    ) -> Self {
        if anchors.is_empty() && stations.is_empty() {
            return Self::default();
        }
        let topology = Topology::new(m, back, anchors, stations);
        let mut cuts = Cuts {
            barriers: m.seams.iter().map(|&[a, b]| key(a, b)).collect(),
            ..Default::default()
        };
        let turns = topology.turns(&mut cuts);
        let sections = topology.sections(&mut cuts);
        // All sections see the same barriers. Only remove their seams after
        // both wings have been planned, including any newly detached turns.
        m.seams.extend(cuts.add);
        m.seams.retain(|&[a, b]| !cuts.remove.contains(&key(a, b)));
        if !stations.is_empty() || !turns.is_empty() {
            m.seams.sort_unstable();
        }
        Self { turns, sections }
    }

    pub(super) fn apply<T: Copy + Into<f64> + From<f32>>(&self, uv: &mut [[T; 2]]) {
        // Square every terminal contact before moving any connected island.
        // Section stations are measured in the translated UVs.
        for j in &self.turns {
            let u = uv[j.apex][0];
            for &k in j.square.iter().flatten() {
                uv[k][0] = u;
            }
            if j.square[0].is_some() {
                uv[j.fixed][0] = u;
            }
            let base = u.into();
            let free = base + (uv[j.fixed][0].into() - base) * j.along + j.height;
            uv[j.free] = [(free as f32).into(), (j.along as f32).into()];
        }

        for turn in &self.turns {
            translate(uv, &turn.detached, turn.shift);
        }
        for pair in &self.sections {
            for arm in pair {
                let base: f64 = uv[arm.base][0].into();
                translate(uv, &arm.ranges, -base);
            }
            // Both ends must coincide, even when the rim was clipped to different V.
            let [a, b] = [0, 1].map(|i| uv[pair[i].tip[0]]);
            let common = std::array::from_fn(|k| ((a[k].into() + b[k].into()) * 0.5) as f32);
            for arm in pair {
                for &i in &arm.tip {
                    uv[i] = common.map(T::from);
                }
            }
        }
    }
}

fn translate<T: Copy + Into<f64> + From<f32>>(uv: &mut [[T; 2]], ranges: &[Range<usize>], du: f64) {
    for range in ranges {
        for p in &mut uv[range.clone()] {
            p[0] = ((p[0].into() + du) as f32).into();
        }
    }
}

#[derive(Default)]
struct Cuts {
    barriers: HashSet<Edge>,
    add: Vec<Edge>,
    remove: HashSet<Edge>,
}

fn key(a: usize, b: usize) -> [usize; 2] {
    [a.min(b), a.max(b)]
}
fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    (0..3).map(|i| a[i] * b[i]).sum()
}

struct Topology<'a> {
    m: &'a Mesh,
    starts: Vec<usize>,
    edges: HashMap<Edge, Vec<Corner>>,
    uses: Vec<usize>,
    stations: BTreeMap<usize, Vec<Corner>>,
    triangles: Vec<(Corner, [f64; 3])>,
    ends: BTreeMap<(i64, usize), Vec<End>>,
}

#[derive(Clone, Copy)]
struct End {
    face: usize,
    rail: usize,
    tip: usize,
    direction: [f64; 3],
}

// Order the two neighbours with the V=0 rail first, for either winding.
fn neighbours(uv: &[[f64; 2]], i: usize) -> [usize; 2] {
    let a = (i + 1) % uv.len();
    let b = (i + uv.len() - 1) % uv.len();
    if uv[a][1] == 0. {
        [a, b]
    } else {
        [b, a]
    }
}

impl<'a> Topology<'a> {
    fn new(m: &'a Mesh, back: &[usize], anchors: &Anchors, stations: &HashSet<usize>) -> Self {
        let mut t = Self {
            m,
            starts: Vec::with_capacity(m.f.len() + 1),
            edges: HashMap::with_capacity(m.f.len() * 2),
            uses: vec![0; m.v.len()],
            stations: BTreeMap::new(),
            triangles: Vec::new(),
            ends: BTreeMap::new(),
        };
        t.starts.push(0);
        for (f, ring) in m.f.iter().enumerate() {
            let uv = &m.uv[f];
            t.starts.push(t.starts[f] + ring.len());
            for (i, &v) in ring.iter().enumerate() {
                t.uses[v] += 1;
                t.edges
                    .entry(key(v, ring[(i + 1) % ring.len()]))
                    .or_default()
                    .push((f, i));
                let old = back.get(v).copied().unwrap_or(v);
                if stations.contains(&old) {
                    t.stations.entry(v).or_default().push((f, i));
                }
                if uv[i][1] != 0. {
                    continue;
                }
                let Some(&direction) = anchors.get(&(m.domains[f], old)) else {
                    continue;
                };
                let [a, b] = neighbours(uv, i);
                if ring.len() == 3 && uv[a][1] == 1. && uv[b][1] == 1. {
                    t.triangles.push(((f, i), direction));
                }
                if !stations.is_empty() && uv[a][1] == 0. && uv[b][1] > 0. {
                    t.ends.entry((m.domains[f], v)).or_default().push(End {
                        face: f,
                        rail: ring[a],
                        tip: ring[b],
                        direction,
                    });
                }
            }
        }
        t
    }

    fn range(&self, f: usize) -> Range<usize> {
        self.starts[f]..self.starts[f + 1]
    }

    fn delta(&self, v: usize, w: usize) -> [f64; 3] {
        std::array::from_fn(|k| self.m.v[w][k] - self.m.v[v][k])
    }

    // Match by vertex for a direct turn. Island walks also require the
    // opposite halfedge orientation.
    fn contact(&self, cuts: &Cuts, (f, i): Corner) -> Option<(usize, usize, usize)> {
        let m = self.m;
        let end = (i + 1) % m.f[f].len();
        let a = m.f[f][i];
        let edge = key(a, m.f[f][end]);
        let &[x, y] = self.edges[&edge].as_slice() else {
            return None;
        };
        let (g, j) = if x.0 == f { y } else { x };
        if cuts.barriers.contains(&edge)
            || m.domains[g] != m.domains[f]
            || m.owners[g] != m.owners[f]
        {
            return None;
        }
        let next = (j + 1) % m.f[g].len();
        let (p, q) = if m.f[g][j] == a { (j, next) } else { (next, j) };
        (m.uv[g][p] == m.uv[f][i] && m.uv[g][q] == m.uv[f][end]).then_some((g, p, q))
    }

    fn island(&self, cuts: &Cuts, start: usize, other: usize) -> Option<Vec<usize>> {
        let mut faces = vec![start];
        let mut seen = HashSet::from([start]);
        let mut pos = 0;
        while pos < faces.len() {
            let f = faces[pos];
            pos += 1;
            for i in 0..self.m.f[f].len() {
                let Some((g, p, q)) = self.contact(cuts, (f, i)) else {
                    continue;
                };
                if (q + 1) % self.m.f[g].len() != p || !seen.insert(g) {
                    continue;
                }
                if g == other {
                    return None;
                }
                faces.push(g);
            }
        }
        Some(faces)
    }

    // Direct and clipped contacts use the shortest contiguous cut that
    // isolates the loose strip. Roll back all trial edges on a second path.
    fn separate(
        &self,
        cuts: &mut Cuts,
        loose: usize,
        keep: usize,
        path: impl IntoIterator<Item = Edge>,
    ) -> Option<(Vec<Edge>, Vec<usize>)> {
        let mut trial = Vec::new();
        for edge in path {
            if self.edges[&edge].len() != 2 || !cuts.barriers.insert(edge) {
                break;
            }
            trial.push(edge);
            if let Some(faces) = self.island(cuts, loose, keep) {
                return Some((trial, faces));
            }
        }
        for edge in trial {
            cuts.barriers.remove(&edge);
        }
        None
    }
}
