//! Shared recognition and selected-face roles. Face numbers are Blender rows.
use std::collections::{BTreeMap, BTreeSet};

mod detect;
mod rails;
mod roles;
type RailPair = (String, Vec<usize>, Vec<usize>, Vec<usize>, Vec<usize>);
mod topology;
mod turns;
pub use topology::Topology;

type Point = [f64; 3];
type Edge = (usize, usize);
type Faces = BTreeSet<usize>;
type Events = BTreeMap<&'static str, usize>;

#[derive(Default)]
struct Detection {
    strip: Faces,
    node: Faces,
    ambiguous: Faces,
    events: Events,
    profiles: Vec<detect::Profile>,
}

struct Mesh {
    coords: Vec<Point>,
    faces: Vec<Vec<usize>>,
    table: BTreeMap<Edge, Vec<usize>>,
    ids: BTreeMap<Edge, usize>,
    hidden: Vec<bool>,
    seams: Vec<u8>,
}

fn edge(a: usize, b: usize) -> Edge {
    (a.min(b), a.max(b))
}
fn edges(cycle: &[usize]) -> impl Iterator<Item = Edge> + '_ {
    cycle
        .iter()
        .zip(cycle.iter().cycle().skip(1))
        .map(|(&a, &b)| edge(a, b))
}
fn opposite(cycle: &[usize], e: Edge) -> Option<Edge> {
    (cycle.len() == 4).then_some(())?;
    let i = edges(cycle).position(|x| x == e)?;
    Some(edge(cycle[(i + 2) % 4], cycle[(i + 3) % 4]))
}
fn sub(a: Point, b: Point) -> Point {
    std::array::from_fn(|i| a[i] - b[i])
}
fn dot(a: Point, b: Point) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn cross(a: Point, b: Point) -> Point {
    std::array::from_fn(|i| a[(i + 1) % 3] * b[(i + 2) % 3] - b[(i + 1) % 3] * a[(i + 2) % 3])
}
fn length(a: Point) -> f64 {
    dot(a, a).sqrt()
}
fn unit(a: Point) -> Option<Point> {
    let l = length(a);
    (l > 0.0 && l.is_finite()).then(|| a.map(|v| v / l))
}
fn newell(mesh: &Mesh, f: usize) -> Point {
    let cycle = &mesh.faces[f];
    let mut n = [0.; 3];
    for (&a, &b) in cycle.iter().zip(cycle.iter().cycle().skip(1)) {
        let (a, b) = (mesh.coords[a], mesh.coords[b]);
        for i in 0..3 {
            let (j, k) = ((i + 1) % 3, (i + 2) % 3);
            n[i] += (a[j] - b[j]) * (a[k] + b[k]);
        }
    }
    n
}

pub struct Input<'a> {
    pub xyz: &'a [f64],
    pub edge_vertices: &'a [i32],
    pub loops: &'a [i32],
    pub sizes: &'a [i32],
    pub flags: &'a [u8],
    pub seams: &'a [u8],
    pub strength: &'a [i32],
    pub overrides: &'a [i32],
}

impl Mesh {
    fn read(input: &Input<'_>) -> Result<Self, &'static str> {
        let count = input.sizes.len();
        if input.xyz.len() % 3 != 0
            || input.edge_vertices.len() % 2 != 0
            || input.xyz.iter().any(|x| !x.is_finite())
            || input.flags.len() != count
            || (!input.seams.is_empty() && input.seams.len() != input.edge_vertices.len() / 2)
            || (!input.strength.is_empty() && input.strength.len() != count)
            || (!input.overrides.is_empty() && input.overrides.len() != count)
        {
            return Err("BEVEL_INVALID_BUFFERS");
        }
        let coords = input.xyz.as_chunks::<3>().0.to_vec();
        let mut ids = BTreeMap::new();
        for (i, &[a, b]) in input.edge_vertices.as_chunks::<2>().0.iter().enumerate() {
            if a == b
                || a as usize >= coords.len()
                || b as usize >= coords.len()
                || ids.insert(edge(a as usize, b as usize), i).is_some()
            {
                return Err("BEVEL_INVALID_EDGE");
            }
        }
        let mut table = BTreeMap::<Edge, Vec<usize>>::new();
        let mut faces = Vec::with_capacity(count);
        let mut rest = input.loops;
        for (i, &n) in input.sizes.iter().enumerate() {
            if n < 3 || n as usize > rest.len() {
                return Err("BEVEL_INVALID_CYCLE");
            }
            let cycle = rest[..n as usize]
                .iter()
                .map(|&v| v as usize)
                .collect::<Vec<_>>();
            rest = &rest[n as usize..];
            for e in edges(&cycle) {
                if !ids.contains_key(&e) {
                    return Err("BEVEL_UNKNOWN_EDGE");
                }
                let neighbours = table.entry(e).or_default();
                if neighbours.last() == Some(&i) {
                    return Err("BEVEL_REPEATED_EDGE");
                }
                neighbours.push(i);
            }
            faces.push(cycle);
        }
        if !rest.is_empty() {
            return Err("BEVEL_INVALID_CYCLE");
        }
        Ok(Self {
            coords,
            faces,
            table,
            ids,
            seams: input.seams.to_vec(),
            hidden: input.flags.iter().map(|&x| x & 2 != 0).collect(),
        })
    }
    fn other(&self, e: Edge, f: usize) -> Option<usize> {
        match self.table.get(&e)?.as_slice() {
            &[a, b] if a == f => Some(b),
            &[a, b] if b == f => Some(a),
            _ => None,
        }
    }
}

#[derive(Default)]
pub struct Report {
    pub topology: Topology,
    pub strips: Vec<usize>,
    pub junctions: Vec<usize>,
    pub unresolved: Vec<usize>,
    pub boundary: Vec<usize>,
    pub cuts: Vec<usize>,
    /// Strip Borders only. Clear these contact seams on the analysis copy.
    pub opened: Vec<usize>,
    /// (source face, longitudinal entry edge, opposite longitudinal edge).
    pub bisected: Vec<(usize, usize, usize)>,
    pub events: Events,
    /// Face Strength proves every face of the answer.
    pub strength: bool,
    /// The faces of the answer that Face Strength proves.
    pub trusted: Vec<usize>,
}

pub fn analyze(input: Input<'_>, mode: &str, max_width: f64) -> Result<Report, &'static str> {
    let strip_borders = mode == "STRIP_BOUNDARIES";
    // A patch ends at the artist's seam, a decal runs on over it.
    let by_seams = mode == "PATCHES";
    let mode = if strip_borders || by_seams {
        "ROLES"
    } else {
        mode
    };
    if !matches!(mode, "SELECT" | "SELECT_PROFILES" | "GROW" | "ROLES")
        || !max_width.is_finite()
        || max_width <= 0.0
    {
        return Err("BEVEL_INVALID_REQUEST");
    }
    let mut mesh = Mesh::read(&input)?;
    let selected: Faces = input
        .flags
        .iter()
        .enumerate()
        .filter(|(_, x)| **x & 3 == 1)
        .map(|(i, _)| i)
        .collect();
    let seeds = selected.iter().copied().collect::<Vec<_>>();
    // The selected graph must see hidden continuations, but they may
    // never be emitted as selected rows, even for explicit assignments.
    let hidden = (mode == "ROLES")
        .then(|| std::mem::replace(&mut mesh.hidden, vec![false; mesh.faces.len()]));
    let detected = detect::detect(
        &mesh,
        max_width,
        (mode == "GROW").then_some(seeds.as_slice()),
    );
    if let Some(flags) = hidden {
        mesh.hidden = flags;
    }
    roles::resolve(
        &mesh,
        &input,
        &selected,
        detected,
        mode,
        strip_borders,
        by_seams,
    )
}

#[cfg(test)]
mod checks {
    use super::*;

    #[test]
    fn marked_flat_triangle_is_not_a_bevel_and_manual_overrides_are_scoped() {
        let xyz = [0., 0., 0., 1., 0., 0., 0., 1., 0., 0., -1., 0., -1., 0., 0.];
        let edge_vertices = [0, 1, 1, 2, 2, 0, 0, 3, 3, 1, 2, 4, 4, 0];
        let loops = [0, 1, 2, 1, 0, 3, 0, 2, 4];
        let request = |flags: &[u8], roles: &[i32], mode: &str| {
            analyze(
                Input {
                    xyz: &xyz,
                    edge_vertices: &edge_vertices,
                    loops: &loops,
                    sizes: &[3, 3, 3],
                    flags,
                    seams: &[],
                    strength: &[0, 16384, 16384],
                    overrides: roles,
                },
                mode,
                0.25,
            )
            .unwrap()
        };
        let d = request(&[1, 0, 0], &[], "SELECT");
        assert!(d.strips.is_empty() && d.junctions.is_empty());
        assert_eq!(request(&[1, 0, 0], &[], "ROLES").unresolved, [0]);
        assert_eq!(
            request(&[1, 0, 0], &[1, 1, 0], "ROLES")
                .topology
                .interrupted,
            [0]
        );
        assert_eq!(
            request(&[1, 0, 0], &[1, -1, 0], "ROLES")
                .topology
                .interrupted,
            []
        );
        assert!(request(&[3, 0, 0], &[2, 0, 0], "SELECT")
            .junctions
            .is_empty());
        let r = request(&[1, 1, 0], &[1, 2, 0], "ROLES");
        assert_eq!(r.topology.contacts, [(0, 0, vec![0])]);
        assert_eq!(r.cuts, [0]);
        assert_eq!(r.boundary, [2]);
        let borders = request(&[1, 1, 0], &[1, 2, 0], "STRIP_BOUNDARIES");
        assert_eq!(borders.boundary, [1, 2]);
        assert_eq!(borders.cuts, [0]);
        assert!(borders.opened.is_empty() && borders.bisected.is_empty());
        let strips = request(&[1, 1, 0], &[1, 1, 0], "STRIP_BOUNDARIES");
        assert_eq!(strips.boundary, [1, 2, 3, 4]);
    }

    #[test]
    fn bad_cycle_is_a_named_error() {
        let result = analyze(
            Input {
                xyz: &[0.; 9],
                edge_vertices: &[0, 1, 1, 2, 2, 0],
                loops: &[0, 1, -1],
                sizes: &[3],
                flags: &[1],
                seams: &[],
                strength: &[],
                overrides: &[],
            },
            "ROLES",
            0.2,
        );
        assert!(matches!(result, Err("BEVEL_UNKNOWN_EDGE")));
    }
}
