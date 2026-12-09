//! `interval.alpha_interval(prepared, alpha, triangles)` (TICK_PLANAR_ANSWER_V1): the alpha event table of the preparation (the arrivals of the
//! front at the vertices of the skeleton faces; for a domain clipped onto its source triangles also the clip events of the lift triangles'
//! charts, TICK_SURFACE_ANSWER_V1), computed ONCE per domain on the core of
//! EVENT_TABLE_NATIVE_V1 (`cftuv_core::event_table::build_table`, float for float with `_build_table`) from the partitions the coverage already
//! holds in the native form, and the two searches of `_interval_between` at the width. A table the reference refuses is the interval
//! `NOT_CERTIFIED` with the reference's reason; a table the port declines is a decline of the tick by name.

use cftuv_core::event_table::{build_table, Chart, EventTable, Refusal};
use cftuv_core::num::IBig;
use cftuv_core::products::ProductMemo;
use cftuv_core::pyfloat::rat_to_f64;
use cftuv_core::rat::Rat;

use crate::buffers::AlphaInterval;
use crate::coverage::CoverageMemo;
use crate::domain::PreparedDomain;
use crate::Decline;

/// The prefix of the declines of this module.
pub const EVENT_TABLE_DECLINE: &str = "NOT_PORTED:EVENT_TABLE";
/// `AlphaIntervalV1.status` values.
pub const CERTIFIED: &str = "CERTIFIED";
pub const AT_EVENT: &str = "AT_EVENT";
pub const NOT_CERTIFIED: &str = "NOT_CERTIFIED";

/// `interval.REASON_*` of a refused table, by the core's number.
pub fn reason_of(refusal: Refusal) -> &'static str {
    match refusal {
        Refusal::Partition => "PARTITION_NOT_EXACT",
        Refusal::Lines => "SOURCE_LINES_NOT_INTEGER_LATTICE",
        Refusal::Face => "FACE_NOT_REPRESENTABLE_IN_BINARY64",
        Refusal::Pairs => "CLIP_EVENT_PAIR_LIMIT",
        Refusal::Grid => "EVENT_GRID_CELL_LIMIT",
    }
}

/// `event_table(prepared, triangles, lift_key)`: `Ok(table or the reference's refusal)`, or the text of the port's decline.
pub type Events = Result<Result<EventTable, Refusal>, String>;

/// `_build_table(prepared, triangles, scale)`: a region without an EXACT partition refuses the table (`REASON_PARTITION`), as the reference
/// checks it before any face. `charts` are the charts of the lift triangles of a domain clipped onto its source triangles (`plane.triangles`,
/// TICK_SURFACE_ANSWER_V1: their edges and corners add the clip events); `None` without them.
pub fn event_table(prepared: &PreparedDomain, coverage: &mut CoverageMemo, scale: &IBig, charts: Option<&[Chart]>) -> Events {
    let wire = prepared.wire();
    if wire.regions.iter().any(|region| region.partition.as_ref().is_none_or(|partition| partition.outcome != "EXACT")) {
        return Ok(Err(Refusal::Partition));
    }
    let partitions = coverage.partitions(prepared);
    let mut faces = Vec::new();
    for partition in partitions {
        let Some(partition) = partition else {
            return Ok(Err(Refusal::Partition));
        };
        faces.extend(partition.faces().iter());
    }
    // `face.doubled_area.certified_sign(64)`, read for a clipped face only (never without lift triangles): the doubled shoelace of the face's
    // own contour, which is how the skeleton writes `doubled_area`; a sign the filter does not certify is the reference's `None` too
    let mut products = ProductMemo::default();
    let mut area_sign = |index: usize| -> Result<Option<i8>, String> {
        let face = faces.get(index).ok_or_else(|| format!("the area sign of the face {index} beyond the {} faces", faces.len()))?;
        Ok(face.original_area(&mut products).certified_sign(64))
    };
    build_table(&faces, charts.filter(|charts| !charts.is_empty()), scale, &mut area_sign)
}

/// `alpha_interval(prepared, alpha)` on the table: `float(alpha)`, then the reference's refusal or `_interval_between(lo, running_hi, exact,
/// clip_events)`.
pub fn alpha_interval(events: &Events, alpha: &Rat) -> Result<AlphaInterval, Decline> {
    let exact = rat_to_f64(alpha).map_err(|_| Decline::Unsupported(format!("{EVENT_TABLE_DECLINE}: float(alpha) overflows")))?;
    let table = match events {
        Err(text) => return Err(Decline::Unsupported(format!("{EVENT_TABLE_DECLINE}: {text}").chars().take(300).collect())),
        Ok(Err(refusal)) => {
            return Ok(AlphaInterval {
                status: NOT_CERTIFIED.to_owned(),
                reason: reason_of(*refusal).to_owned(),
                alpha: exact,
                low: exact,
                high: Some(exact),
                events: 0,
                clip_events: 0,
            })
        }
        Ok(Ok(table)) => table,
    };
    Ok(interval_between(&table.lo, &table.running_hi, exact, table.clip_events as i64))
}

/// `coverage_interval(prepared, alpha)` on the table (the step memo's `coverage_bounds`, TICK_CERTIFICATE_FLAT_V1): the arrivals of the front only,
/// `_interval_between(arrival_lo, arrival_running_hi, exact, 0)`; a refused table is `NOT_CERTIFIED` with its reason, as in [`alpha_interval`].
pub fn coverage_bounds(events: &Events, alpha: &Rat) -> Result<AlphaInterval, Decline> {
    let exact = rat_to_f64(alpha).map_err(|_| Decline::Unsupported(format!("{EVENT_TABLE_DECLINE}: float(alpha) overflows")))?;
    match events {
        Err(text) => Err(Decline::Unsupported(format!("{EVENT_TABLE_DECLINE}: {text}").chars().take(300).collect())),
        Ok(Err(refusal)) => Ok(AlphaInterval {
            status: NOT_CERTIFIED.to_owned(),
            reason: reason_of(*refusal).to_owned(),
            alpha: exact,
            low: exact,
            high: Some(exact),
            events: 0,
            clip_events: 0,
        }),
        Ok(Ok(table)) => Ok(interval_between(&table.arrival_lo, &table.arrival_running_hi, exact, 0)),
    }
}

/// `_interval_between(lo, running_hi, exact, clip_events)`: the nearest events on both sides of `exact`, or the event that covers it.
pub fn interval_between(lo: &[f64], running_hi: &[f64], exact: f64, clip_events: i64) -> AlphaInterval {
    let near = (exact.next_down(), exact.next_up());
    // `bisect_right(lo, near[1])`
    let covered = lo.partition_point(|value| *value <= near.1);
    let events = lo.len() as i64;
    if covered > 0 && running_hi[covered - 1] >= near.0 {
        return AlphaInterval { status: AT_EVENT.to_owned(), reason: String::new(), alpha: exact, low: exact, high: Some(exact), events, clip_events };
    }
    let low = if covered > 0 { running_hi[covered - 1] } else { 0.0 };
    let high = lo.get(covered).copied();
    // `max(low, 0.0)`: the first item stays unless the second compares above it
    let low = if 0.0 > low { 0.0 } else { low };
    AlphaInterval { status: CERTIFIED.to_owned(), reason: String::new(), alpha: exact, low, high, events, clip_events }
}

#[cfg(test)]
mod tests {
    use super::{interval_between, AT_EVENT, CERTIFIED};

    #[test]
    fn the_interval_is_between_the_nearest_events() {
        let lo = [0.1, 0.2, 0.5];
        let running = [0.15, 0.3, 0.6];
        let found = interval_between(&lo, &running, 0.4, 0);
        assert_eq!((found.status.as_str(), found.low, found.high, found.events), (CERTIFIED, 0.3, Some(0.5), 3));
        // above every event: no upper end
        let found = interval_between(&lo, &running, 0.7, 2);
        assert_eq!((found.low, found.high, found.clip_events), (0.6, None, 2));
        // below every event: from zero
        let found = interval_between(&lo, &running, 0.05, 0);
        assert_eq!((found.low, found.high), (0.0, Some(0.1)));
        // inside an event's bounds: the point itself
        let found = interval_between(&lo, &running, 0.25, 0);
        assert_eq!((found.status.as_str(), found.low, found.high), (AT_EVENT, 0.25, Some(0.25)));
        // no events at all
        let found = interval_between(&[], &[], 0.25, 0);
        assert_eq!((found.status.as_str(), found.low, found.high, found.events), (CERTIFIED, 0.0, None, 0));
    }
}
