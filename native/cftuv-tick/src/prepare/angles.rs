//! Corner selection uses the source angle and the original one-ring, never the snapped chart.
use super::compiler::{geometry_failure, plan_failure, refused};
use super::*;
use num_traits::Zero;

type Vec3 = [BigRational; 3];

fn cross(a: &Vec3, b: &Vec3) -> Vec3 {
    std::array::from_fn(|i| {
        let (j, k) = ((i + 1) % 3, (i + 2) % 3);
        &a[j] * &b[k] - &a[k] * &b[j]
    })
}

fn norm(v: &Vec3) -> BigRational {
    v.iter().map(|x| x * x).sum()
}

fn point(snapshot: &SnapshotFacts, name: &str) -> Option<Vec3> {
    let at = snapshot
        .vertices
        .binary_search_by(|(id, _)| id.as_str().cmp(name))
        .ok()?;
    let [x, y, z] = snapshot.vertices[at].1?;
    Some([
        BigRational::from_float(x)?,
        BigRational::from_float(y)?,
        BigRational::from_float(z)?,
    ])
}

type OneRings<'a> = BTreeMap<&'a str, Vec<&'a [String; 3]>>;

fn one_rings<'a>(facts: &DomainFacts, topology: &'a TopologyFacts) -> Result<OneRings<'a>, Decline> {
    let mut rings: OneRings<'_> = topology
        .corners
        .iter()
        .map(|c| (c.vertex.as_str(), Vec::new()))
        .collect();
    if rings.is_empty() {
        return Ok(rings);
    }
    for (_, face, vertices) in &topology.triangles {
        let at = facts
            .snapshot
            .faces
            .binary_search_by(|(item, _)| item.face_id.cmp(face))
            .map_err(|_| Decline::Input(format!("TRIANGLE_SOURCE_FACE: {face}")))?;
        if facts.snapshot.faces[at].0.patch_id != facts.identity.owner_patch_id {
            continue;
        }
        for vertex in vertices {
            if let Some(ring) = rings.get_mut(vertex.as_str()) {
                ring.push(vertices);
            }
        }
    }
    Ok(rings)
}

fn folded(snapshot: &SnapshotFacts, rings: &OneRings<'_>, vertex: &str) -> Option<bool> {
    let mut normals = Vec::new();
    for vertices in rings.get(vertex)? {
        let [a, b, c] = vertices.each_ref().map(|name| point(snapshot, name));
        let a = a?;
        let delta = |b: Vec3| std::array::from_fn(|i| &b[i] - &a[i]);
        let normal = cross(&delta(b?), &delta(c?));
        let squared = norm(&normal);
        if !squared.is_zero() {
            normals.push((normal, squared));
        }
    }
    if normals.is_empty() {
        return None;
    }
    let limit = BigRational::new(3.into(), 10_000.into());
    for (at, (a, aa)) in normals.iter().enumerate() {
        for (b, bb) in &normals[at + 1..] {
            if norm(&cross(a, b)) > &limit * aa * bb {
                return Some(true);
            }
        }
    }
    Some(false)
}

fn unclear() -> RegionFailure {
    refused("PLAN_IS_NOT_COMPILED", "ANGULAR_PROFILE_SELECTION_UNCERTAIN")
}

fn decide(
    facts: &DomainFacts,
    topology: &TopologyFacts,
    rings: &OneRings<'_>,
    relations: &Relations,
    relation: &Corner,
    a: &str,
    b: &str,
) -> Result<Treatment, RegionFailure> {
    let (lo, hi, lo_open, hi_open) = relation
        .angle
        .as_ref()
        .and_then(|angle| angle.treatment_interval())
        .ok_or_else(unclear)?;
    let chain = |id: &str| {
        facts
            .snapshot
            .uses
            .binary_search_by(|u| u.use_id.as_str().cmp(id))
            .map(|at| facts.snapshot.uses[at].chain_id.as_str())
            .map_err(|_| Decline::Input(format!("ANGULAR_CHAIN_USE: {id}")))
    };
    let half = BigRational::new(1.into(), 2.into());
    if (hi < half || (hi == half && hi_open)) && relations.shared(&facts.identity.owner_patch_id, chain(a)?, chain(b)?)
    {
        return Ok(Treatment::Join);
    }
    // A split of one host edge has no physical opening angle. Rounding or
    // flattening the adjacent panel can nevertheless give it a reflex site.
    if hi <= half && topology.section_vertices.contains(&relation.vertex) {
        return Ok(Treatment::SectionMiter);
    }
    if hi <= half && folded(&facts.snapshot, rings, &relation.vertex) == Some(true) {
        return Ok(Treatment::FoldMiter);
    }
    if topology.profile_policy == graph::DENSITY && topology.max_subturn == "LINEAR_REFLEX_DENSITY_0_V1" {
        let bound = BigRational::new(91.into(), 180.into());
        if hi <= bound {
            return Ok(Treatment::ZeroMiter);
        }
        if lo > bound || (lo == bound && lo_open) {
            return Ok(Treatment::SharpBevel);
        }
        return Ok(Treatment::UnprovenBevel);
    }
    Ok(Treatment::Angular)
}

#[derive(Default)]
pub(super) struct Angular {
    pub fans: Vec<ArrivalFan>,
    pub shell_counters: Vec<(String, i64)>,
    pub shell_lines: Vec<String>,
    mitered: usize,
    folded: usize,
    sections: usize,
    zero: usize,
    sharp: usize,
    unproven: usize,
    bound: usize,
    lifted: usize,
    noise: usize,
    canonical: usize,
    refused: usize,
    narrow: usize,
}

impl Angular {
    pub(super) fn counters(&self, laws: &[ArrivalLaw]) -> Vec<(String, i64)> {
        let supports = self.fans.iter().flat_map(|fan| &fan.supports);
        let rescaled =
            laws.iter().filter(|law| law.rescaled).count() + supports.clone().filter(|row| row.rescaled).count();
        let mut rows = Vec::new();
        for (at, (name, count)) in [
            ("ARRIVAL_LAWS", laws.len()),
            ("RESCALED_ARRIVAL_LAWS", rescaled),
            ("RATIONAL_VERTEX_FANS", self.fans.len()),
            ("DEGRADED_MITER_CORNERS", 0),
            ("MITERED_CORNERS", self.mitered),
            ("BOUND_FAN_DIRECTIONS", self.bound),
            ("FAN_SUPPORTS", supports.count()),
            ("EXACT_LIMIT_LIFTED_FANS", self.lifted),
            ("BINDING_NOISE_LAW_REFUSED", self.noise),
            ("CANONICAL_FAN_RAYS_FANS", self.canonical),
            ("CANONICAL_FAN_RAYS_LAW_REFUSED", self.refused),
            ("FAN_NARROW_BAND_REFUSED", self.narrow),
            ("FOLD_MITERED_CORNERS", self.folded),
            ("STRIP_SECTION_MITERED_CORNERS", self.sections),
            ("DENSITY_ZERO_MITERED_CORNERS", self.zero),
            ("DENSITY_ZERO_SHARP_BEVELS", self.sharp),
            ("DENSITY_ZERO_UNPROVEN_BEVELS", self.unproven),
        ]
        .into_iter()
        .enumerate()
        {
            if at < 7 || count != 0 {
                rows.push((format!("CONVEYOR_{name}"), count as i64));
            }
        }
        rows
    }

    fn add(&mut self, input: &DensityInput<'_>, choice: DensityChoice) -> Result<(), RegionFailure> {
        let anchor = &input.relation.vertex;
        let canonical = choice.canonical.as_ref().map(|(n, d)| (n.as_str(), d.as_str()));
        let fan = input
            .supports
            .resident_fan(
                input.first,
                input.last,
                anchor,
                false,
                choice.count,
                input.orientation,
                canonical,
                choice.rays.as_deref(),
            )
            .map_err(|(outcome, detail)| geometry_failure(Failure { outcome, detail }))?;
        let arrival = input
            .supports
            .fan_arrival(
                &fan,
                input.spec_id,
                anchor,
                &input.facts.frame.inverse_gram,
                &choice.bound,
            )
            .map_err(|why| Decline::Unsupported(format!("FAN_ARRIVAL: {}: {why}", input.spec_id)))?;
        self.bound += choice.bound_count;
        self.lifted += usize::from(choice.exact_limit_lifted);
        self.noise += usize::from(choice.noise_refused);
        self.canonical += usize::from(choice.rays.is_some());
        self.refused += usize::from(choice.rays_refused);
        self.narrow += usize::from(choice.band_refused);
        self.fans.push(arrival);
        Ok(())
    }
}

/// A JOIN or fold miter needs an exact quarter-turn bound in the evaluation chart.
/// Density-zero miters use only the orientation verified by the fan constructor.
struct Miter<'a> {
    spec: &'a str,
    first: &'a str,
    last: &'a str,
    vertex: &'a str,
    orientation: i8,
    treatment: Treatment,
}

impl Miter<'_> {
    fn seal(self, supports: &PreparedSupports) -> Result<(), RegionFailure> {
        let Self {
            first,
            last,
            vertex,
            orientation,
            treatment,
            ..
        } = self;
        let fan = supports
            .resident_fan(first, last, vertex, false, 0, orientation, None, None)
            .map_err(|(outcome, detail)| geometry_failure(Failure { outcome, detail }))?;
        if matches!(treatment, Treatment::Join | Treatment::FoldMiter | Treatment::SectionMiter) && !fan.within_quarter_turn() {
            return Err(geometry_failure(Failure {
                outcome: "REFERENCE_CERTIFIED_PREDICATE_UNDECIDABLE",
                detail: "direction binding certificate is not proven: привязка: сертификат не доказан (BINDING_INSIDE_OWN_ORDINAL_WINDOW)".into(),
            }));
        }
        Ok(())
    }
}

pub(super) fn compile(
    facts: &DomainFacts,
    topology: &TopologyFacts,
    sources: &SourcePreparation,
    supports: &PreparedSupports,
    relations: &mut Relations,
    scale: i64,
    refinement: Option<u32>,
) -> Result<Angular, RegionFailure> {
    let mut angular = Angular::default();
    let rings = one_rings(facts, topology)?;
    let relations_by_id: BTreeMap<_, _> = topology
        .corners
        .iter()
        .map(|corner| (corner.id.as_str(), corner))
        .collect();
    let mut inputs = Vec::new();
    let mut miters = Vec::new();
    for corner in sources.angular().map_err(plan_failure)? {
        let (q, bucket, hidden, deviation) = corner.profile.ok_or_else(unclear)?;
        let relation = *relations_by_id.get(corner.id).ok_or_else(unclear)?;
        let (first, last) = corner.uses.first().zip(corner.uses.last()).ok_or_else(unclear)?;
        let treatment = decide(facts, topology, &rings, relations, relation, first, last)?;
        relations.corners.insert(
            corner.id.into(),
            CornerDecision {
                vertex: relation.vertex.clone(),
                incoming: first.clone(),
                outgoing: last.clone(),
                treatment,
            },
        );
        angular.sections += usize::from(treatment == Treatment::SectionMiter);
        angular.folded += usize::from(treatment == Treatment::FoldMiter);
        angular.zero += usize::from(treatment == Treatment::ZeroMiter);
        angular.sharp += usize::from(treatment == Treatment::SharpBevel);
        angular.unproven += usize::from(treatment == Treatment::UnprovenBevel);
        let orientation = *topology.turns.get(&relation.sector).ok_or_else(unclear)?;
        if hidden == 0 || matches!(treatment, Treatment::Join | Treatment::FoldMiter | Treatment::SectionMiter | Treatment::ZeroMiter) {
            angular.mitered += 1;
            miters.push(Miter {
                spec: corner.spec,
                first,
                last,
                vertex: &relation.vertex,
                orientation,
                treatment,
            });
            continue;
        }
        inputs.push(DensityInput {
            supports,
            facts,
            relation,
            first,
            last,
            orientation,
            spec_id: corner.spec,
            selection_id: corner.selection,
            q,
            bucket,
            hidden,
            deviation,
            base_scale: topology.base_scale,
            scale,
            refinement,
        });
    }
    sources.junctions_ready().map_err(plan_failure)?;
    inputs.sort_by(|a, b| a.spec_id.cmp(b.spec_id));
    let (choices, counters, lines) = if !inputs.is_empty() && topology.profile_policy == graph::DENSITY {
        super::density::resolve(&inputs)?
    } else {
        let choices: Vec<_> = inputs
            .iter()
            .map(|input| DensityChoice {
                count: input.hidden.into(),
                ..Default::default()
            })
            .collect();
        (choices, Vec::<(String, i64)>::new(), Vec::<String>::new())
    };
    if choices.len() != inputs.len() {
        return Err(Decline::Internal("DENSITY_FAN_COUNT".into()).into());
    }
    miters.sort_by_key(|m| m.spec);
    let mut pending = miters.into_iter().peekable();
    for (input, choice) in inputs.iter().zip(choices) {
        while let Some(miter) = pending.next_if(|m| m.spec < input.spec_id) {
            miter.seal(supports)?;
        }
        angular.add(input, choice)?;
    }
    for miter in pending {
        miter.seal(supports)?;
    }
    angular.shell_counters = counters;
    angular.shell_lines = lines;
    Ok(angular)
}
