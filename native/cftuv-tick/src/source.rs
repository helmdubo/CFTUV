//! `_at_host_positions` of a domain on the exact plane (MATERIALIZE_PREFIX_TICK_V1): the law `SOURCE_VERTEX_LIFTED_AT_HOST_POSITION_V1`
//! (`lift_source_vertices` over the canonical triangles, the host positions of the wire's snapshot and the source step of the wire's grid) and the
//! check of the emitted faces (`settle_emitted_faces`), on the cores of `cftuv_silhouette::source_lift` through the rows of [`crate::hot`]. On the
//! exact plane `rebind_offset_normals` does nothing (`PlaneLiftV1` has no `rebind_position`). The numbers are `SourceLiftV1.counters()` and
//! `SourceFacesV1.counters()`, the notes those `_lift_diagnostics` writes.

use std::collections::HashMap;

use cftuv_core::exact::ExactCtx;
use cftuv_core::rat::Rat;
use cftuv_silhouette::source_lift::{lift_source_vertices, settle_emitted_faces, FacesOutput, LiftOutput, Placed, Settled};

use crate::covered::format_g6;
use crate::hot::{source_lift_input, SourceLiftRows};
use crate::keys::{Key, KeyTable};
use crate::prefix::Prefix;
use crate::Decline;

pub const SOURCE_VERTEX_LIFT_LAW: &str = "SOURCE_VERTEX_LIFTED_AT_HOST_POSITION_V1";
/// The prefix of the declines of this module.
pub const SOURCE_DECLINE: &str = "NOT_PORTED:SOURCE_LIFT";

fn declined<T>(text: impl std::fmt::Display) -> Result<T, Decline> {
    Err(Decline::Unsupported(format!("{SOURCE_DECLINE}: {text}")))
}

/// What the law and the check answer: the positions after the law, the emitted faces after the check, and their numbers.
pub struct Sourced {
    pub keys: KeyTable,
    pub lift: LiftOutput,
    /// The position of every key after the law (`sourced.positions`).
    pub positions: Vec<[f64; 3]>,
    /// The emitted faces after the check (`final`): rings of keys.
    pub polygons: Vec<Vec<Vec<Key>>>,
    pub faces: FacesOutput,
}

impl Sourced {
    /// `(*sourced.counters(), *faces_after.counters())`.
    pub fn counters(&self) -> Vec<(String, i64)> {
        let lift = &self.lift;
        let mut found = vec![
            ("MATERIALIZE_SOURCE_VERTICES_LIFTED_AT_HOST".to_owned(), lift.lifted as i64),
            ("MATERIALIZE_SOURCE_VERTICES_DISPLACED_BY_LATTICE".to_owned(), lift.displaced as i64),
            ("MATERIALIZE_SOURCE_VERTICES_HOST_POSITION_UNAVAILABLE".to_owned(), lift.unavailable as i64),
            ("MATERIALIZE_SOURCE_VERTICES_LIFT_REFUSED_BY_FACE_ORIENTATION".to_owned(), lift.kept as i64),
        ];
        if lift.followed > 0 {
            found.push(("MATERIALIZE_NODES_FOLLOWED_SOURCE_LIFT".to_owned(), lift.followed as i64));
        }
        found.push(("MATERIALIZE_FACES_MAX_OFF_PLANE_NANOMETRES".to_owned(), (self.faces.max_off_plane * 1e9).round_ties_even() as i64));
        found.push(("MATERIALIZE_FACES_TRIANGULATED_AFTER_SOURCE_LIFT".to_owned(), self.faces.triangulated as i64));
        found.push(("MATERIALIZE_TRIANGLES_FLIPPED_BY_SOURCE_LIFT".to_owned(), self.faces.flipped as i64));
        found
    }

    fn budget_text(&self) -> String {
        // `f"{None:.6g}"` raises in the reference: a note that names the budget is only written when there is one
        format_g6(self.lift.budget.unwrap_or(f64::NAN))
    }

    /// `SourceLiftV1.lifted_note()`.
    pub fn lifted_note(&self) -> String {
        format!(
            "{} of {} source vertices lifted at the exact host position (law {SOURCE_VERTEX_LIFT_LAW}); largest move {} m against the budget {} m (1 source cell)",
            self.lift.moved,
            self.lift.total,
            format_g6(self.lift.max_lifted),
            self.budget_text()
        )
    }

    /// `SourceLiftV1.displaced_note()`: `None` without a worst vertex (the reference raises unpacking `None`).
    pub fn displaced_note(&self) -> Option<String> {
        let (key, distance) = self.lift.worst?;
        let name = self.keys.name(key as Key).ok()?;
        Some(format!(
            "{} of {} source vertices stay at their lattice lift, farther than the budget {} m from the host position; worst {name} is {} m away (declared \
             straight chains slide their internal vertices along the chord)",
            self.lift.displaced,
            self.lift.total,
            self.budget_text(),
            format_g6(distance)
        ))
    }

    /// `SourceLiftV1.orientation_note()`.
    pub fn orientation_note(&self) -> String {
        format!("{} source vertices stay at their lattice lift: the host position would turn a face contour over", self.lift.kept)
    }

    /// `SourceLiftV1.followed_note()`.
    pub fn followed_note(&self) -> String {
        format!(
            "{} domain nodes moved rigidly with {} lifted source vertices (largest move {} m, within the budget {} m): the host position would otherwise \
             turn a thin face over",
            self.lift.followed,
            self.lift.followed_drivers,
            format_g6(self.lift.max_follow),
            self.budget_text()
        )
    }
}

/// The keys of the mesh in their order, each once (the first keys of a domain's table).
pub fn mesh_keys(prefix: &Prefix) -> Result<KeyTable, Decline> {
    let mut keys = KeyTable::new();
    for key in &prefix.mesh.keys {
        let (_, fresh) = keys.intern(&key.name)?;
        if !fresh {
            return declined(format!("the key {} twice in the mesh", key.name));
        }
    }
    Ok(keys)
}

/// `_at_host_positions(prepared, plane, faces, (positions, polygons, None), canonical, budget, chart_cw)` on the prefix: `hosts` are the host
/// positions of the snapshot by vertex id, `step` the source step of the grid (`source_step_of`), `positions` the lift of the mesh's keys.
pub fn at_host_positions(
    ctx: &mut ExactCtx<'_>,
    prefix: &Prefix,
    positions: Vec<[f64; 3]>,
    hosts: &HashMap<&str, Option<[f64; 3]>>,
    step: Option<Rat>,
    chart_cw: bool,
) -> Result<Sourced, Decline> {
    let keys = mesh_keys(prefix)?;
    let lifted = HostLift {
        positions,
        triangles: prefix.canonical.iter().flatten().map(|triangle| triangle.iter().map(|key| *key as Key).collect()).collect(),
        polygons: prefix.mesh.polygons.iter().map(|face| face.iter().map(|ring| ring.iter().map(|key| *key as Key).collect()).collect()).collect(),
        // the chart points the check may read: every key's first point (the mesh's `points`)
        chart: prefix.mesh.keys.iter().map(|key| Some(prefix.faces[key.first.0 as usize].points[key.first.1 as usize].clone())).collect(),
    };
    lift_at_host(ctx, keys, lifted, hosts, step, chart_cw)
}

/// What the law reads of a domain besides the host: the lifted positions of the first keys of the table (the `positions` dict), the triangles
/// the orientation is checked on, the emitted faces and the chart point of every key the check may read.
pub struct HostLift {
    pub positions: Vec<[f64; 3]>,
    pub triangles: Vec<Vec<Key>>,
    pub polygons: Vec<Vec<Vec<Key>>>,
    pub chart: Vec<Option<(cftuv_core::sqrt_sum::SqrtSum, cftuv_core::sqrt_sum::SqrtSum)>>,
}

/// `_sourced(plane, positions, triangles, host_positions, step, polygons, points, budget, chart_cw)` without the rebind of offset normals
/// (the caller's: a plane has none): the law, then the check of the emitted faces.
pub fn lift_at_host(
    ctx: &mut ExactCtx<'_>,
    keys: KeyTable,
    lifted: HostLift,
    hosts: &HashMap<&str, Option<[f64; 3]>>,
    step: Option<Rat>,
    chart_cw: bool,
) -> Result<Sourced, Decline> {
    let HostLift { positions, triangles, polygons: faces, chart } = lifted;
    let rows = SourceLiftRows { positions, triangles, polygons: faces.clone(), step };
    let (input, polygons) = source_lift_input(&keys, "", rows, |_, name| -> Result<Option<[f64; 3]>, Decline> { Ok(hosts.get(name).copied().flatten()) })?;
    let Some(lift) = lift_source_vertices(&input) else {
        return declined("lift_source_vertices: a value the reference raises on (a followed position that is not finite, a distance beyond a float)");
    };
    let after: Vec<[f64; 3]> = (0..input.positions.len())
        .map(|key| match lift.placed[key] {
            Placed::Lift => input.positions[key],
            Placed::Host => input.host[key].unwrap_or(input.positions[key]),
            Placed::Followed(position) => position,
        })
        .collect();
    let checked = match settle_emitted_faces(ctx, &polygons, &input.positions, &after, &chart, chart_cw) {
        Ok(checked) => checked,
        Err(error) => return declined(format!("settle_emitted_faces: {error:?}")),
    };
    if !checked.changed_any {
        // `settle_emitted_faces` answers the faces as they were (the core keeps no fates then)
        return Ok(Sourced { keys, lift, positions: after, polygons: faces, faces: checked });
    }
    let mut settled = Vec::with_capacity(faces.len());
    for (face, fates) in faces.iter().zip(&checked.settled) {
        let mut kept = Vec::with_capacity(face.len());
        for (ring, fate) in face.iter().zip(fates) {
            match fate {
                Settled::Whole => kept.push(ring.clone()),
                Settled::Ears(ears) => kept.extend(ears.iter().map(|ear| vec![ring[ear[0]], ring[ear[1]], ring[ear[2]]])),
            }
        }
        settled.push(kept);
    }
    Ok(Sourced { keys, lift, positions: after, polygons: settled, faces: checked })
}
