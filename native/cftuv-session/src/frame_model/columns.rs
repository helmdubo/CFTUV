//! Shared numeric pass for PREVIEW_MODEL_NATIVE_V1 and the resident drag.

use std::borrow::Cow;

/// The Python `max(a, b)` of two floats: `a` unless `b > a`.
pub(super) fn py_max(a: f64, b: f64) -> f64 {
    if b > a {
        b
    } else {
        a
    }
}

/// The Python `min(a, b)` of two floats: `a` unless `b < a`.
fn py_min(a: f64, b: f64) -> f64 {
    if b < a {
        b
    } else {
        a
    }
}

/// `np.maximum(a, b)`: NaN propagates, else `a` when `a >= b`.
pub(super) fn np_max(a: f64, b: f64) -> f64 {
    if a >= b || a.is_nan() {
        a
    } else {
        b
    }
}

/// `np.minimum(a, b)`: NaN propagates, else `a` when `a <= b`.
pub(super) fn np_min(a: f64, b: f64) -> f64 {
    if a <= b || a.is_nan() {
        a
    } else {
        b
    }
}

/// Parameters for a standalone session or the compatibility adapter.
pub struct Law {
    pub readmit_reach: f64,
    pub reach_ratio: f64,
    pub error_limit: f64,
    pub error_safety: f64,
    pub weld_tolerance: f64,
}

fn display_reach(law: &Law, offset: f64, rate: f64, alpha: f64) -> f64 {
    let per_width = offset * rate * law.error_safety;
    if per_width.is_nan() {
        return 0.0;
    }
    if per_width <= 0.0 {
        return law.reach_ratio;
    }
    py_min(law.reach_ratio, law.error_limit / (per_width * alpha))
}

#[derive(Clone, Copy, PartialEq)]
pub enum Reason {
    None,
    NotMaterialized,
    NoInterval,
    Marker,
    WeldPartner,
    WeldDisagrees,
    Approximate,
    Quarantined,
    Abandoned,
}

pub struct Row<'a> {
    pub trust: Option<Trust>,
    pub reason: Reason,
    pub no_certificate: bool,
    pub approximate: bool,
    pub rate: f64,
    pub partners: Vec<usize>,
    pub low: f64,
    pub high: f64,
    pub normal_alpha: f64,
    pub slopes: Option<Cow<'a, [f64]>>,
    pub uv_slopes: Option<Cow<'a, [f64]>>,
    pub loop_start: i64,
    pub loop_count: i64,
    pub vertices: Vec<i64>,
}

#[derive(Clone, Copy, Debug)]
pub struct Trust {
    pub quarantined: bool,
    pub abandoned: bool,
    pub scale: f64,
    pub reach_cap: f64,
}

/// The entries of the layout (`_EntriesV1`): records `(domain, mesh vertex)` domain by domain, and their stable order by vertex.
#[derive(Default)]
pub struct Entries {
    pub domain: Vec<i64>,
    pub vertex: Vec<i64>,
    pub bounds: Vec<i64>,
    pub total: Vec<i64>,
    pub order: Vec<i64>,
    pub starts: Vec<i64>,
    pub groups: Vec<i64>,
}

fn entries_of(rows: &[Row], vertex_count: usize) -> Result<Entries, String> {
    let mut domain = Vec::new();
    let mut vertex = Vec::new();
    let mut bounds = vec![0i64];
    for (number, row) in rows.iter().enumerate() {
        for &item in &row.vertices {
            if item < 0 || item as usize >= vertex_count {
                return Err("a mesh vertex of a domain is outside the sample".to_string());
            }
            domain.push(number as i64);
            vertex.push(item);
        }
        bounds.push(vertex.len() as i64);
    }
    let mut total = vec![0i64; vertex_count];
    for &item in &vertex {
        total[item as usize] += 1;
    }
    // the stable argsort by vertex: a counting sort keeps the order of the records of one vertex
    let mut first = vec![0i64; vertex_count + 1];
    for v in 0..vertex_count {
        first[v + 1] = first[v] + total[v];
    }
    let mut cursor = first.clone();
    let mut order = vec![0i64; vertex.len()];
    for (at, &item) in vertex.iter().enumerate() {
        let slot = &mut cursor[item as usize];
        order[*slot as usize] = at as i64;
        *slot += 1;
    }
    let mut starts = Vec::new();
    let mut groups = Vec::new();
    for v in 0..vertex_count {
        if total[v] > 0 {
            starts.push(first[v]);
            groups.push(v as i64);
        }
    }
    Ok(Entries { domain, vertex, bounds, total, order, starts, groups })
}

/// `_weld_conflicts`: the domains (of `live`) with a welded vertex whose slopes from the live domains differ above the tolerance.
fn weld_conflicts(rows: &[Row], entries: &Entries, live: &[bool], tolerance: f64) -> Vec<bool> {
    let count = rows.len();
    let mut found = vec![false; count];
    let valid: Vec<bool> = entries.domain.iter().map(|&d| live[d as usize]).collect();
    if !valid.iter().any(|&v| v) {
        return found;
    }
    let slope = |at: usize| -> [f64; 3] {
        let d = entries.domain[at] as usize;
        let local = at - entries.bounds[d] as usize;
        let s = rows[d].slopes.as_ref().expect("a live domain has slopes");
        [s[3 * local], s[3 * local + 1], s[3 * local + 2]]
    };
    let mut broken_vertex = vec![false; entries.total.len()];
    let size = entries.order.len();
    for (group, &start) in entries.starts.iter().enumerate() {
        let end = if group + 1 < entries.starts.len() { entries.starts[group + 1] as usize } else { size };
        let mut low = [0.0f64; 3];
        let mut high = [0.0f64; 3];
        for (k, position) in (start as usize..end).enumerate() {
            let at = entries.order[position] as usize;
            let (lo, hi) = if valid[at] {
                let s = slope(at);
                (s, s)
            } else {
                ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3])
            };
            for axis in 0..3 {
                if k == 0 {
                    low[axis] = lo[axis];
                    high[axis] = hi[axis];
                } else {
                    low[axis] = np_min(low[axis], lo[axis]);
                    high[axis] = np_max(high[axis], hi[axis]);
                }
            }
        }
        let mut widest = high[0] - low[0];
        for axis in 1..3 {
            widest = np_max(widest, high[axis] - low[axis]);
        }
        if widest > tolerance {
            broken_vertex[entries.groups[group] as usize] = true;
        }
    }
    for (at, &v) in entries.vertex.iter().enumerate() {
        if valid[at] && broken_vertex[v as usize] {
            found[entries.domain[at] as usize] = true;
        }
    }
    found
}

pub struct Outcome {
    pub reason: Reason,
    pub modelled: bool,
    pub reach: Option<f64>,
}

#[derive(Default)]
pub struct Columns {
    pub entries: Entries,
    pub outcomes: Vec<Outcome>,
    pub a1: Vec<f64>,
    pub e1: Vec<f64>,
    pub vlow: Vec<f64>,
    pub vhigh: Vec<f64>,
    pub dlow: Vec<f64>,
    pub dhigh: Vec<f64>,
    pub quarantined: Vec<bool>,
    pub vertex_quarantined: Vec<bool>,
    pub shadow_low: Vec<f64>,
    pub shadow_high: Vec<f64>,
    pub approximate: Vec<bool>,
    pub any_approximate: bool,
}

pub fn build(rows: &[Row], vertex_count: usize, base_uvs: &[f64], alpha0: f64, offset: f64, law: Law) -> Result<Columns, String> {
    let count = rows.len();
    let loop_total = base_uvs.len() / 2;
    for row in rows {
        if row.partners.iter().any(|&other| other >= count) {
            return Err(String::from("a wall partner is outside the rows"));
        }
    }
    // the first pass: the reason of each domain, its partners' state
    let mut approximate = vec![false; count];
    let mut normal_rate = vec![0.0f64; count];
    let mut reasons: Vec<Reason> = rows.iter().map(|row| row.reason).collect();
    for number in 0..count {
        if reasons[number] != Reason::None {
            continue;
        }
        let row = &rows[number];
        let (mut blocked, mut near, mut rate) = (false, false, 0.0f64);
        for &other in &row.partners {
            let neighbour = &rows[other];
            if neighbour.no_certificate {
                blocked = true;
            } else if neighbour.approximate {
                near = true;
                rate = py_max(rate, neighbour.rate);
            }
        }
        if blocked {
            reasons[number] = Reason::WeldPartner;
        }
        approximate[number] = row.approximate || near;
        normal_rate[number] = py_max(if row.approximate { row.rate } else { 0.0 }, rate);
    }
    let live: Vec<bool> = reasons.iter().map(|&reason| reason == Reason::None).collect();
    for (number, row) in rows.iter().enumerate() {
        if live[number] {
            match &row.slopes {
                Some(slopes) if slopes.len() == 3 * row.vertices.len() => {}
                _ => return Err(String::from("the position slopes of a domain are not one per vertex")),
            }
        }
    }
    let entries = entries_of(rows, vertex_count)?;
    if live.iter().any(|&v| v) {
        let conflicts = weld_conflicts(rows, &entries, &live, law.weld_tolerance);
        for number in 0..count {
            if conflicts[number] {
                reasons[number] = Reason::WeldDisagrees;
            }
        }
    }
    // the second pass: the windows and the rows
    let mut dlow = vec![f64::INFINITY; count];
    let mut dhigh = vec![f64::NEG_INFINITY; count];
    let mut quarantined = vec![false; count];
    let mut shadow_low = vec![f64::INFINITY; count];
    let mut shadow_high = vec![f64::NEG_INFINITY; count];
    let mut out_rows = Vec::with_capacity(count);
    let mut modelled = vec![false; count];
    for number in 0..count {
        let row = &rows[number];
        let reason = reasons[number];
        if reason != Reason::None {
            out_rows.push(Outcome { reason, modelled: false, reach: None });
            continue;
        }
        let entry = row.trust;
        let near = approximate[number];
        let base_reach = if near { Some(display_reach(&law, offset, normal_rate[number], alpha0)) } else { None };
        let reach = match &entry {
            None => base_reach,
            Some(entry) => {
                let nominal = base_reach.unwrap_or(law.readmit_reach);
                Some(py_min(nominal * entry.scale, entry.reach_cap))
            }
        };
        let mut outcome = if near { Reason::Approximate } else { Reason::None };
        let mut low = row.low;
        let mut high = row.high;
        if let Some(entry) = &entry {
            if entry.quarantined || entry.abandoned {
                outcome = if entry.quarantined { Reason::Quarantined } else { Reason::Abandoned };
                quarantined[number] = true;
                shadow_low[number] = py_max(low, alpha0 * (1.0 - law.readmit_reach));
                shadow_high[number] = py_min(high, alpha0 * (1.0 + law.readmit_reach));
            }
        }
        if let Some(reach) = reach {
            low = py_max(low, alpha0 * (1.0 - reach));
            high = py_min(high, alpha0 * (1.0 + reach));
        }
        if near {
            let sources = std::iter::once(row).chain(row.partners.iter().map(|&other| &rows[other]));
            for item in sources {
                if !item.approximate {
                    continue;
                }
                let frozen = if item.normal_alpha.is_nan() { alpha0 } else { item.normal_alpha };
                if frozen != alpha0 {
                    let span = display_reach(&law, offset, item.rate, frozen);
                    low = py_max(low, frozen * (1.0 - span));
                    high = py_min(high, frozen * (1.0 + span));
                }
            }
        }
        dlow[number] = low;
        dhigh[number] = high;
        out_rows.push(Outcome { reason: outcome, modelled: true, reach });
        modelled[number] = true;
    }
    // A sample exactly on an event may have no usable model. Keep the
    // empty intervals so playback can still publish its exact geometry.
    // the arrays
    let loop_counts: Vec<i64> = rows.iter().map(|row| row.loop_count).collect();
    if loop_counts.iter().any(|&c| c < 0) || loop_counts.iter().sum::<i64>() as usize != loop_total || base_uvs.len() != 2 * loop_total {
        return Err(String::from("the loops of the domains do not tile the sample"));
    }
    let mut uv_slopes = vec![0.0f64; 2 * loop_total];
    for (number, row) in rows.iter().enumerate() {
        if !modelled[number] {
            continue;
        }
        let (start, size) = (row.loop_start, row.loop_count);
        let values = match &row.uv_slopes {
            Some(values) if values.len() == 2 * size as usize => values,
            _ => return Err(String::from("the loop slopes of a domain are not one per loop")),
        };
        if start < 0 || (start + size) as usize > loop_total {
            return Err(String::from("the loops of a domain are outside the sample"));
        }
        uv_slopes[2 * start as usize..2 * (start + size) as usize].copy_from_slice(values);
    }
    let mut a1 = vec![0.0f64; 3 * vertex_count];
    for (at, &v) in entries.vertex.iter().enumerate() {
        let d = entries.domain[at] as usize;
        if modelled[d] {
            let local = at - entries.bounds[d] as usize;
            let s = rows[d].slopes.as_deref().expect("a modelled domain has slopes");
            a1[3 * v as usize..3 * v as usize + 3].copy_from_slice(&s[3 * local..3 * local + 3]);
        }
    }
    let mut e1 = vec![0.0f64; 2 * loop_total];
    let mut at = 0usize;
    for (number, &size) in loop_counts.iter().enumerate() {
        for _ in 0..size {
            if modelled[number] {
                e1[2 * at] = uv_slopes[2 * at] - base_uvs[2 * at];
                e1[2 * at + 1] = uv_slopes[2 * at + 1] - base_uvs[2 * at + 1];
            }
            at += 1;
        }
    }
    // `_vertex_windows`
    let mut alive = vec![0i64; vertex_count];
    let mut vertex_quarantined = vec![false; vertex_count];
    for (at, &v) in entries.vertex.iter().enumerate() {
        let d = entries.domain[at] as usize;
        if modelled[d] {
            alive[v as usize] += 1;
            if quarantined[d] {
                vertex_quarantined[v as usize] = true;
            }
        }
    }
    let mut vlow = vec![f64::NEG_INFINITY; vertex_count];
    let mut vhigh = vec![f64::INFINITY; vertex_count];
    let size = entries.order.len();
    for (group, &start) in entries.starts.iter().enumerate() {
        let end = if group + 1 < entries.starts.len() { entries.starts[group + 1] as usize } else { size };
        let (mut low, mut high) = (0.0f64, 0.0f64);
        for (k, position) in (start as usize..end).enumerate() {
            let at = entries.order[position] as usize;
            let d = entries.domain[at] as usize;
            let (lo, hi) = if modelled[d] { (dlow[d], dhigh[d]) } else { (f64::NEG_INFINITY, f64::INFINITY) };
            if k == 0 {
                low = lo;
                high = hi;
            } else {
                low = np_max(low, lo);
                high = np_min(high, hi);
            }
        }
        let v = entries.groups[group] as usize;
        vlow[v] = low;
        vhigh[v] = high;
    }
    for v in 0..vertex_count {
        if alive[v] != entries.total[v] {
            vlow[v] = f64::INFINITY;
            vhigh[v] = f64::NEG_INFINITY;
            a1[3 * v] = 0.0;
            a1[3 * v + 1] = 0.0;
            a1[3 * v + 2] = 0.0;
        }
    }
    let any_approximate = (0..count).any(|number| modelled[number] && approximate[number]);
    Ok(Columns {
        entries,
        outcomes: out_rows,
        a1,
        e1,
        vlow,
        vhigh,
        dlow,
        dhigh,
        quarantined,
        vertex_quarantined,
        shadow_low,
        shadow_high,
        approximate,
        any_approximate,
    })
}
