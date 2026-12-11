//! TICK_CHORD_OFFSET_V1: the request's chord inside the tick (CHORD_BUDGET_FROM_OFFSET_V1). The chord budget of a request is its decal offset
//! times [`CHORD_FRACTION`] (`clip_cells.chord_budget`); the reference offset ([`crate::domain::DEFAULT_DECAL_OFFSET`]) gives the reference chord,
//! whose plans the compilation already carries (the wire's `free_vertices`) and which writes no chord counters. Another chord changes, for a
//! domain on the exact plane, exactly three things of the materialization (`domain._assemble`): the budget of the silhouette pass
//! (`SilhouetteInputV1.chord_budget`), the `FREE` vertices the pass dissolves (`free_vertices(_station_plans(prepared, chord))`, the chain
//! station plans recomputed under the chord on the preparation's snapshot) and the two counters of `_chord_counters`. The cut (`inert` pairs,
//! the cut's chord) belongs to a clipped lift, the offset normals to a surface lift; neither is on the exact plane. The coverage, the alpha
//! events, the chord stations of the straight-chain binding and the drag certificate of a plane read no chord, and the step memo of the
//! reference is keyed without it (`("step", lift law, topology law)`), as the tick's is.
//!
//! The plans are the law's (`cftuv_station::chain_station_plans`, the gate-approved mirror of `_chain_station.py` that the reference's native
//! backend runs) on the snapshot facts of the wire: the snapshot section (vertices and their positions, source faces, physical chains, chain
//! uses) and the MATERIALIZE section's [`StationLaw`] (payload mode, bend limit, chain kinds, relation vertices, seam neighbour faces). Every
//! input whose answer would depend on the iteration order of the snapshot's sets (a repeated vertex, face or neighbour face id, two positions
//! of one vertex) and every decline of the law is a named decline of the domain at that chord ([`CHORD_PLANS_DECLINED`]): the reference then
//! answers.

use std::collections::{BTreeSet, HashMap, HashSet};

use cftuv_core::num::IBig;
use cftuv_core::rat::Rat;
use cftuv_prepared::{PreparedDomainV1, StationLaw};
use cftuv_station::{chain_station_plans, ChainIn, ChainKind, Disposition, Input, Ix, NeighbourFace, SurfaceFace};

use crate::Decline;

/// `clip_cells.CLIP_DIAGONAL_CHORD_FRACTION`: the chord budget is this share of the decal offset.
pub const CHORD_FRACTION: (u32, u32) = (1, 4);
/// `domain.CHORD_BUDGET_NM`, `domain.STATION_PLANS_AT_REQUEST_BUDGET`: the counters of a request chord that is not the reference's (the second
/// one under the silhouette law only, which the tick ports alone).
pub const CHORD_BUDGET_NM: &str = "MATERIALIZE_CHORD_BUDGET_NM";
pub const STATION_PLANS_AT_REQUEST_BUDGET: &str = "MATERIALIZE_STATION_PLANS_AT_REQUEST_BUDGET";
/// The decline of a domain whose chain station plans the tick does not compute at the request chord (the law declines, or the answer would
/// depend on the order of the snapshot's sets): `NOT_PORTED:CHORD_OFFSET:STATION_PLANS: <why>`.
pub const CHORD_PLANS_DECLINED: &str = "NOT_PORTED:CHORD_OFFSET:STATION_PLANS";
/// `PhysicalChainKind` members the law distinguishes (the reader of the native port knows these three; another kind is declined).
pub const CHAIN_KINDS: [&str; 3] = ["PHYSICAL_DECAL_SOURCE", "PHYSICAL_SEAM", "SEAM_SELF"];

/// The chord budget of a lawful request offset (`chord_budget(offset)`, metres): `offset * 1/4`.
pub fn chord_of(offset: &Rat) -> Rat {
    let (numerator, denominator) = CHORD_FRACTION;
    offset.mul(&Rat::reduced(numerator.into(), denominator.into()))
}

/// `_chord_counters(prepared, chord, silhouette=True)` of a chord that is not the reference's: the budget in nanometres rounded up
/// (`int(-((-chord * 10**9) // 1))`) and the number of plans under it.
pub fn chord_counters(chord: &Rat, plans: usize) -> Result<Vec<(String, i64)>, Decline> {
    let scaled = chord.numerator() * IBig::from(1_000_000_000u32);
    let denominator = IBig::from(chord.denominator().clone());
    // the ceiling of a ratio of either sign, `-floor(-n / d)`; dashu's `/` and `%` truncate toward zero
    let floor = |n: &IBig| -> IBig {
        let (quotient, remainder) = (n / &denominator, n % &denominator);
        if remainder < IBig::ZERO {
            quotient - IBig::ONE
        } else {
            quotient
        }
    };
    let ceiling = -floor(&-scaled);
    let nanometres = i64::try_from(&ceiling).map_err(|_| Decline::Internal("the chord budget in nanometres overflows a counter".to_owned()))?;
    let plans = i64::try_from(plans).map_err(|_| Decline::Internal("the plan count overflows a counter".to_owned()))?;
    Ok(vec![(CHORD_BUDGET_NM.to_owned(), nanometres), (STATION_PLANS_AT_REQUEST_BUDGET.to_owned(), plans)])
}

/// The chain station plans of the domain under a request chord, as the materialization reads them: the `FREE` vertex ids (sorted), the
/// number of plans and the inert face pairs of the clip by faces (`inert_face_pairs`, each pair sorted, the pairs sorted, as the wire carries
/// the reference chord's).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ChordPlans {
    pub free: Vec<String>,
    pub plans: usize,
    pub inert: Vec<(String, String)>,
}

fn declined<T>(why: impl std::fmt::Display) -> Result<T, Decline> {
    Err(Decline::Unsupported(format!("{CHORD_PLANS_DECLINED}: {why}").chars().take(300).collect()))
}

/// The ids of one class, interned by their text (equal ids, equal index), with the ranks the law orders them by (`str` order is the byte
/// order of UTF-8).
#[derive(Default)]
struct Table<'a> {
    map: HashMap<&'a str, Ix>,
    values: Vec<&'a str>,
}

impl<'a> Table<'a> {
    fn intern(&mut self, text: &'a str) -> Ix {
        if let Some(found) = self.map.get(text) {
            return *found;
        }
        let next = self.values.len() as Ix;
        self.values.push(text);
        self.map.insert(text, next);
        next
    }

    fn ranks(&self) -> Vec<u32> {
        let mut order: Vec<u32> = (0..self.values.len() as u32).collect();
        order.sort_by(|a, b| self.values[*a as usize].as_bytes().cmp(self.values[*b as usize].as_bytes()));
        let mut rank = vec![0u32; order.len()];
        for (position, index) in order.into_iter().enumerate() {
            rank[index as usize] = position as u32;
        }
        rank
    }
}

/// `+0.0` for `-0.0`, as the law reads a coordinate (`float(Fraction(x))`); the exact path reads both as zero.
fn same_point(a: &[f64; 3], b: &[f64; 3]) -> bool {
    a.iter().zip(b).all(|(x, y)| x.to_bits() == y.to_bits() || (*x == 0.0 && *y == 0.0))
}

/// `chain_station_plans(snapshot, patch_domain_id, budget=chord)` on the wire's facts: see the module note.
pub fn station_plans_at(wire: &PreparedDomainV1<impl Sized>, law: &StationLaw, chord: &Rat) -> Result<ChordPlans, Decline> {
    let snapshot = &wire.snapshot;
    if law.kinds.len() != snapshot.chains.len() {
        return Err(Decline::Input(format!(
            "STATION_LAW_KINDS: {} chain kinds for {} physical chains on the wire",
            law.kinds.len(),
            snapshot.chains.len()
        )));
    }
    let (mut vertices, mut faces, mut patches, mut chains) = (Table::default(), Table::default(), Table::default(), Table::default());
    // `source_vertices` with a position: a repeated id would leave the position to the order of the snapshot's set
    if snapshot.vertices.windows(2).any(|pair| pair[0].0 == pair[1].0) {
        return declined("a source vertex id is repeated");
    }
    let mut source_positions = Vec::new();
    let mut positioned: HashMap<Ix, [f64; 3]> = HashMap::new();
    for (id, position) in &snapshot.vertices {
        let vertex = vertices.intern(id);
        if let Some(point) = position {
            source_positions.push((vertex, *point));
            positioned.insert(vertex, *point);
        }
    }
    if snapshot.faces.windows(2).any(|pair| pair[0].0.face_id == pair[1].0.face_id) {
        return declined("a source face id is repeated");
    }
    let mut surface_faces = Vec::with_capacity(snapshot.faces.len());
    for (face, _normal) in &snapshot.faces {
        let id = faces.intern(&face.face_id);
        let patch = patches.intern(&face.patch_id);
        let cycle = face.vertex_cycle.iter().map(|vertex| vertices.intern(vertex)).collect();
        surface_faces.push(SurfaceFace { id, patch, cycle });
    }
    // a neighbour face whose id is a source face's is skipped by the law; two neighbour faces of one id would leave the choice to the set's order,
    // and so would two neighbour positions of a vertex without a source position (the first fills it)
    if law.neighbours.windows(2).any(|pair| pair[0].face_id == pair[1].face_id) {
        return declined("a seam neighbour face id is repeated");
    }
    let surface_ids: HashSet<&str> = snapshot.faces.iter().map(|(face, _)| face.face_id.as_str()).collect();
    let mut filled: HashMap<Ix, [f64; 3]> = HashMap::new();
    let mut neighbours = Vec::with_capacity(law.neighbours.len());
    for face in &law.neighbours {
        let mut points = Vec::with_capacity(face.positions.len());
        for position in &face.positions {
            match position {
                Some(point) => points.push(*point),
                None => return declined(format!("the seam neighbour face {:.80} has a position that is not a LocalPoint3V1", face.face_id)),
            }
        }
        let id = faces.intern(&face.face_id);
        let patch = patches.intern(&face.patch_id);
        let corners: Vec<Ix> = face.vertices.iter().map(|vertex| vertices.intern(vertex)).collect();
        if !surface_ids.contains(&*face.face_id) {
            for (vertex, point) in corners.iter().zip(&points) {
                if positioned.contains_key(vertex) {
                    continue;
                }
                if let Some(first) = filled.insert(*vertex, *point) {
                    if !same_point(&first, point) {
                        return declined(format!("two seam neighbour positions of the vertex {:.80}", vertices.values[*vertex as usize]));
                    }
                }
            }
        }
        neighbours.push(NeighbourFace { id, patch, vertices: corners, positions: points });
    }
    let corner_vertices = law.corners.iter().map(|vertex| vertices.intern(vertex)).collect();
    let mut chain_rows = Vec::with_capacity(snapshot.chains.len());
    for (chain, kind) in snapshot.chains.iter().zip(&law.kinds) {
        let kind = match &**kind {
            "PHYSICAL_DECAL_SOURCE" => ChainKind::DecalSource,
            "PHYSICAL_SEAM" => ChainKind::Seam,
            "SEAM_SELF" => ChainKind::SeamSelf,
            other => return declined(format!("a chain kind the law's port does not know: {other:.60}")),
        };
        let id = chains.intern(&chain.chain_id);
        let ordered = chain.vertices.iter().map(|vertex| vertices.intern(vertex)).collect();
        chain_rows.push(ChainIn { id, kind, closed: chain.closed, vertices: ordered });
    }
    let domain = wire.identity.patch_domain_id.as_str();
    let domain_chains = snapshot.uses.iter().filter(|item| item.patch_domain_id == domain).map(|item| chains.intern(&item.chain_id)).collect();
    let fraction = |value: &Rat| (value.numerator().clone(), IBig::from(value.denominator().clone()));
    let square = chord.mul(chord);
    let float_limit = cftuv_core::pyfloat::rat_to_f64(&square).map_err(|_| Decline::Internal("the square of the chord budget overflows a float".to_owned()))?;
    let input = Input {
        vertex_rank: vertices.ranks(),
        face_rank: faces.ranks(),
        chain_rank: chains.ranks(),
        full: law.full,
        source_positions,
        surface_faces,
        neighbours,
        corner_vertices,
        chains: chain_rows,
        domain_chains,
        budget: fraction(chord),
        bend: fraction(&law.bend),
        float_limit,
    };
    let answer = match chain_station_plans(&input) {
        Ok(answer) => answer,
        Err(decline) => return declined(decline.0),
    };
    let mut free = BTreeSet::new();
    let mut inert = BTreeSet::new();
    for plan in &answer.plans {
        let chain = &input.chains[plan.chain];
        for station in &plan.stations {
            if station.disposition == Disposition::Free {
                let Some(vertex) = chain.vertices.get(station.ordinal) else {
                    return Err(Decline::Internal("a station past the end of its chain".to_owned()));
                };
                free.insert(vertices.values[*vertex as usize].to_owned());
                // `inert_face_pairs(plans)`: the pairs of face names of the FREE stations (a pair of one name is no pair the clip reads)
                for (first, second) in &station.pairs {
                    let name = |index: usize| answer.face_ids.get(index).and_then(|id| faces.values.get(*id as usize)).copied();
                    let (Some(first), Some(second)) = (name(*first), name(*second)) else {
                        return Err(Decline::Internal("an inert pair names a face the plans do not hold".to_owned()));
                    };
                    if first != second {
                        inert.insert((first.min(second).to_owned(), first.max(second).to_owned()));
                    }
                }
            }
        }
    }
    Ok(ChordPlans { free: free.into_iter().collect(), plans: answer.plans.len(), inert: inert.into_iter().collect() })
}
