use super::{contacts, invalid, PatchFacts, Result, SnapshotInput};
use cftuv_prepared::{NeighbourFace, SourceFace};
use std::collections::{BTreeMap, BTreeSet};

pub(super) struct Source<'a> {
    pub revision: &'a str,
    edges: BTreeMap<i64, [i64; 2]>,
}

impl Source<'_> {
    pub fn vertex(&self, id: i64) -> String {
        format!("host-vertex:{}:{id}", self.revision)
    }
    pub fn edge(&self, id: i64) -> String {
        format!("host-edge:{}:{id}", self.revision)
    }
    fn face(&self, id: i64) -> String {
        format!("host-face:{}:{id}", self.revision)
    }

    pub fn verify(&self, edge: i64, a: i64, b: i64) -> Result<()> {
        match self.edges.get(&edge) {
            Some(&pair) if pair == [a, b] || pair == [b, a] => Ok(()),
            _ => Err(invalid(format!(
                "physical edge {edge} does not match endpoints {a}, {b}"
            ))),
        }
    }
    pub fn vertices(&self, ids: &[i64]) -> Vec<String> {
        ids.iter().map(|&v| self.vertex(v)).collect()
    }
    pub fn edges(&self, ids: &[i64]) -> Vec<String> {
        ids.iter().map(|&e| self.edge(e)).collect()
    }
}

fn check_vector(value: [f64; 3]) -> Result<()> {
    if value.into_iter().all(f64::is_finite) {
        Ok(())
    } else {
        Err(invalid("host vector must contain three finite components"))
    }
}

fn seam_interior(patch: &PatchFacts) -> BTreeSet<i64> {
    let mut ends = BTreeMap::<i64, usize>::new();
    let mut interior = BTreeSet::new();
    for chain in patch
        .loops
        .iter()
        .flat_map(|l| &l.chains)
        .filter(|c| c.neighbour == "PATCH")
    {
        let vertices = &chain.vertices;
        if chain.closed {
            interior.extend(vertices);
        } else if vertices.len() >= 2 {
            let (a, b) = (vertices[0], vertices[vertices.len() - 1]);
            *ends.entry(a).or_default() += 1;
            if b != a {
                *ends.entry(b).or_default() += 1;
            }
            interior.extend(&vertices[1..vertices.len() - 1]);
        }
    }
    interior.extend(ends.into_iter().filter_map(|(v, n)| (n == 2).then_some(v)));
    interior
}

pub(super) fn project<'a>(
    patch: &PatchFacts,
    revision: &'a str,
    input: &mut SnapshotInput,
) -> Result<Source<'a>> {
    let positions: BTreeMap<_, _> = patch.vertices.iter().copied().collect();
    let source = Source {
        revision,
        edges: patch.edges.iter().copied().collect(),
    };
    if positions.len() != patch.vertices.len() || source.edges.len() != patch.edges.len() {
        return Err(invalid("duplicate source vertex or edge id"));
    }
    let facts = &mut input.snapshot;
    for &(id, point) in &patch.vertices {
        check_vector(point)?;
        facts.vertices.push((source.vertex(id), Some(point)));
    }
    for &(id, [a, b]) in &patch.edges {
        if !positions.contains_key(&a) || !positions.contains_key(&b) {
            return Err(invalid(format!("edge {id} endpoint is absent")));
        }
        facts
            .edges
            .push((source.edge(id), source.vertex(a), source.vertex(b)));
    }
    let mut owners = BTreeMap::new();
    let mut faces = BTreeSet::new();
    for face in &patch.faces {
        check_vector(face.normal)?;
        let n = face.vertices.len();
        if !faces.insert(face.id) || n < 3 || n != face.edges.len() {
            return Err(invalid(format!("invalid or repeated face {}", face.id)));
        }
        for (i, &edge) in face.edges.iter().enumerate() {
            source.verify(edge, face.vertices[i], face.vertices[(i + 1) % n])?;
        }
        for &triangle in &face.triangles {
            if owners.insert(triangle, face.id).is_some() {
                return Err(invalid(format!(
                    "triangle {triangle} listed more than once"
                )));
            }
        }
        facts.faces.push((
            SourceFace {
                face_id: source.face(face.id),
                patch_id: input.identity.owner_patch_id.clone(),
                vertex_cycle: source.vertices(&face.vertices),
                edge_cycle: source.edges(&face.edges),
            },
            face.normal,
        ));
    }
    contacts::preflight(patch, &positions)?;
    for &(id, [a, b]) in &patch.edges {
        if positions[&a] == positions[&b] {
            return Err(invalid(format!(
                "ZERO_LENGTH_EDGE: edge {id} joins two vertices at one local position"
            )));
        }
    }
    for triangle in &patch.triangles {
        check_vector(triangle.normal)?;
        if owners.remove(&triangle.id) != Some(triangle.face)
            || triangle.vertices.iter().any(|v| !positions.contains_key(v))
        {
            return Err(invalid(format!(
                "invalid source references of triangle {}",
                triangle.id
            )));
        }
        // Analyzer edge i lies opposite vertex i. The snapshot reads directed side i -> i+1.
        for i in 0..3 {
            if let Some(edge) = triangle.edges[(i + 2) % 3] {
                source.verify(edge, triangle.vertices[i], triangle.vertices[(i + 1) % 3])?;
            }
        }
        input.topology.triangles.push((
            format!("host-triangle:{revision}:{}", triangle.id),
            source.face(triangle.face),
            triangle.vertices.map(|v| source.vertex(v)),
        ));
    }
    if !owners.is_empty() {
        return Err(invalid("source face lists an absent triangle"));
    }
    let interior = seam_interior(patch);
    for face in &patch.neighbours {
        if !face.vertices.iter().any(|v| interior.contains(v)) {
            continue;
        }
        if face.patch == patch.id
            || !faces.insert(face.id)
            || face.vertices.len() != face.positions.len()
            || face.vertices.len() < 3
            || face.vertices.iter().collect::<BTreeSet<_>>().len() != face.vertices.len()
        {
            return Err(invalid(format!("invalid seam neighbour face {}", face.id)));
        }
        for &p in &face.positions {
            check_vector(p)?;
        }
        input.station_law.neighbours.push(NeighbourFace {
            face_id: source.face(face.id).into(),
            patch_id: format!("host-patch:{revision}:{}", face.patch).into(),
            vertices: face
                .vertices
                .iter()
                .map(|&v| source.vertex(v).into())
                .collect(),
            positions: face.positions.iter().copied().map(Some).collect(),
        });
    }
    input
        .station_law
        .neighbours
        .sort_unstable_by(|a, b| a.face_id.cmp(&b.face_id));
    input.topology.triangles.sort_unstable();
    facts.vertices.sort_unstable_by(|a, b| a.0.cmp(&b.0));
    facts.edges.sort_unstable();
    facts
        .faces
        .sort_unstable_by(|a, b| a.0.face_id.cmp(&b.0.face_id));
    Ok(source)
}
