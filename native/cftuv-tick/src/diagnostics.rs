//! `domain._diagnostics` of a domain on the exact plane without a cut (MATERIALIZE_PREFIX_TICK_V1): the ids of the batch's diagnostics
//! (`diagnostic:<outcome>:<token>`) and the lines of the build (`<outcome>: <text>`), in the reference's order. On the exact plane there is no
//! near-planar, developable or clip diagnostic; what is left is the chord law, the source lift, the station table and the degraded miters.

use std::collections::BTreeMap;

use cftuv_prepared::{Region, StationTable};

use crate::covered::ChordStations;
use crate::source::Sourced;

/// The diagnostics of a build: `GeometryDiagnosticV1` ids and the lines `add` appends.
#[derive(Debug, Default, Clone, PartialEq, Eq)]
pub struct Diagnostics {
    pub ids: Vec<String>,
    pub lines: Vec<String>,
}

impl Diagnostics {
    fn add(&mut self, outcome: &str, token: &str, text: &str) {
        self.ids.push(format!("diagnostic:{outcome}:{token}"));
        self.lines.push(format!("{outcome}: {text}"));
    }
}

fn shown(names: &[cftuv_prepared::Name]) -> String {
    let mut sorted: Vec<&str> = names.iter().map(|name| &**name).collect();
    sorted.sort_unstable();
    let mut text = sorted.iter().take(6).copied().collect::<Vec<_>>().join(", ");
    if sorted.len() > 6 {
        text.push_str(&format!(" (+{} more)", sorted.len() - 6));
    }
    text
}

/// `_table_diagnostics(table, add)`.
fn table_diagnostics(table: &StationTable, found: &mut Diagnostics) {
    let mut restarts: Vec<&str> = table.restart_chain_ids.iter().map(|name| &**name).collect();
    restarts.sort_unstable();
    for chain in restarts {
        found.add("U_RESTARTS_AT_DOMAIN_BORDER", chain, chain);
    }
    for [flow, closing, opening, _chain] in &table.cuts {
        found.add(
            "U_RESTARTS_AT_CLOSED_FLOW_OPENING",
            flow,
            &format!("{flow}: the closed flow is opened at {opening}; the corner {closing} -> {opening} is the cut"),
        );
    }
    let reasons = ["JOIN_BEND_BEYOND_QUARTER_TURN", "JOIN_CORNER_NOT_ADJACENT", "JOIN_WITHDRAWN_AT_STATION_CONFLICT"];
    let refused: Vec<(&str, usize)> = reasons.iter().map(|reason| (*reason, table.skips.iter().filter(|(_, name)| &**name == *reason).count())).collect();
    if !table.same_chain_joins.is_empty() || refused.iter().any(|(_, count)| *count > 0) {
        let mut kinds: BTreeMap<&str, usize> = BTreeMap::new();
        for [_vertex, _first, _second, kind] in &table.same_chain_joins {
            *kinds.entry(kind).or_default() += 1;
        }
        let kinds = if kinds.is_empty() { "none".to_owned() } else { kinds.iter().map(|(name, count)| format!("{name}={count}")).collect::<Vec<_>>().join(", ") };
        let kept = refused.iter().map(|(name, count)| format!("{name}={count}")).collect::<Vec<_>>().join(", ");
        found.add(
            "CORNER_JOIN_SAME_PCHAIN_V1",
            "domain",
            &format!("{} junctions of one host chain continued without a seam ({kinds}); kept as corners: {kept}", table.same_chain_joins.len()),
        );
    }
    if !table.fold_miters.is_empty() {
        found.add(
            "CORNER_MITER_ON_FOLD_V1",
            "domain",
            &format!(
                "{} concave corners on a folded neighbourhood mitered with a seam on the bisector, no flow: {}",
                table.fold_miters.len(),
                shown(&table.fold_miters)
            ),
        );
    }
    if !table.density_zero_miters.is_empty() {
        found.add(
            "CORNER_MITER_AT_DENSITY_ZERO_V1",
            "domain",
            &format!(
                "{} concave corners at fan density 0 mitered with a seam on the bisector instead of a bevel: {}",
                table.density_zero_miters.len(),
                shown(&table.density_zero_miters)
            ),
        );
    }
}

/// `_diagnostics(prepared, table, PLANAR_EXACT, lines, ..., sourced, "", chords)` of the exact plane: see the module note.
pub fn planar_diagnostics(chords: &ChordStations, sourced: &Sourced, table: &StationTable, regions: &[Region]) -> Diagnostics {
    let mut found = Diagnostics::default();
    if chords.placed > 0 {
        found.add("SOURCE_VERTEX_STATIONED_ON_CHORD_V1", "domain", &chords.placed_note());
    }
    if !chords.skipped.is_empty() || chords.not_in_coverage > 0 {
        found.add("SOURCE_VERTEX_CHORD_STATION_SKIPPED", "domain", &chords.skipped_note());
    }
    let lift = &sourced.lift;
    if lift.moved > 0 {
        found.add("SOURCE_VERTEX_LIFTED_AT_HOST_POSITION_V1", "domain", &sourced.lifted_note());
    }
    if lift.displaced > 0 {
        found.add("SOURCE_VERTEX_DISPLACED_BY_LATTICE", "domain", &sourced.displaced_note().unwrap_or_default());
    }
    if lift.kept > 0 {
        found.add("SOURCE_VERTEX_LIFT_REFUSED_BY_FACE_ORIENTATION", "domain", &sourced.orientation_note());
    }
    if lift.followed > 0 {
        found.add("SOURCE_VERTEX_LIFT_NODES_FOLLOWED", "domain", &sourced.followed_note());
    }
    table_diagnostics(table, &mut found);
    for region in regions {
        for corner in &region.degraded_miter_corners {
            found.add("DEGRADED_MITER_CORNER_IN_GEOMETRY", &corner.corner_relation_id, &format!("{}: {}", corner.corner_relation_id, corner.reason));
        }
    }
    found
}
