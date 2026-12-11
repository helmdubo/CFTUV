use super::{DomainTickBuffers, Slot, TickPolicy};

/// Only failures of source topology are independent of the target width.
pub(super) fn fixed(row: &DomainTickBuffers) -> bool {
    matches!(row.outcome.as_str(), "SOURCE_T_VERTEX" | "SOURCE_FACE_SELF_INTERSECTION" | "NO_GRID_SCALE_RESTORES_RELATIONS")
}

fn refusal(row: &DomainTickBuffers) -> &str {
    if row.outcome == "COVERAGE_IS_NOT_EXACT" && row.detail.starts_with("preparation:") {
        if let Some((_, reason)) = row.detail.split_once(": ") {
            let word =
                reason.trim_start().split(|ch: char| !(ch.is_ascii_uppercase() || ch.is_ascii_digit() || ch == '_')).next().unwrap_or_default();
            if word.starts_with(|c: char| c.is_ascii_uppercase()) {
                return word;
            }
        }
    }
    &row.outcome
}

impl Slot {
    pub(super) fn requires_export(&self) -> bool {
        self.source.as_ref().is_some_and(|source| source.rebuild)
    }

    pub(super) fn tick(&self, text: &str, policy: &TickPolicy) -> Result<DomainTickBuffers, String> {
        if let Some(source) = &self.source {
            if source.rebuild {
                return source.fresh(text, policy);
            }
        }
        let main = self.main.as_ref().ok_or("INPUT:PLAYBACK_UNPREPARED")?;
        let prepared = self.source.as_ref().filter(|_| policy.full_checks);
        let mut original = main.tick(text, policy).map_err(|e| format!("patch {}: {e}", self.patch))?;
        if let Some(source) = prepared {
            original.counters.extend_from_slice(&source.main_counters);
        }
        resolve(original, |name| {
            if let (None, Some(source)) = (&self.retry, &self.source) {
                return source.plane_preserving(text, policy);
            }
            let retry = self.retry.as_ref().ok_or_else(|| format!("PLAYBACK_RETRY_MISSING:{}:{name}", self.patch))?;
            let mut row = retry.tick(text, policy)?;
            if let Some(source) = prepared {
                row.counters.extend_from_slice(&source.retry_counters);
            }
            Ok(row)
        })
    }
}

pub(super) fn resolve(
    original: DomainTickBuffers,
    again: impl FnOnce(&str) -> Result<DomainTickBuffers, String>,
) -> Result<DomainTickBuffers, String> {
    let name = refusal(&original);
    if !matches!(
        name,
        "DENSITY_RATIONAL_AUTHORITY_EXHAUSTED" | "PLANAR_OWNER_INTERIOR_DIRECTION_REQUIRED" | "SURFACE_OFFSET_NORMAL_OPPOSES_TRIANGLE"
    ) {
        return Ok(original);
    }
    let mut result = again(name)?;
    if result.outcome == "MATERIALIZED" {
        let named = if name == original.outcome { name.to_owned() } else { format!("{name} ({})", original.outcome) };
        result.diagnostics.insert(0,format!("SOURCE_SNAP_PLANE_PRESERVED_RETRY_V1: the domain refused as {named} and was rebuilt under the plane-preserving scale law (PLANE_PRESERVING_V1)"));
    } else {
        let again = format!("SOURCE_SNAP_PLANE_PRESERVED_RETRY_V1: refused again as {}", refusal(&result));
        let first = if original.detail.is_empty() { original.outcome.clone() } else { format!("{}: {}", original.outcome, original.detail) };
        result.detail.push_str(&format!(" [{again}; cause {name}: {first}]"));
        result.diagnostics.push(format!("{again} (cause {name})"));
    }
    Ok(result)
}
