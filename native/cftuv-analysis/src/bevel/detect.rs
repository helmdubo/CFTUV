//! A row crosses the profile from one supporting surface to the other.
//! Junctions and short end pieces need evidence from already accepted rows.
use super::{
    cross, dot, edge, edges, length, newell, opposite, sub, unit, Detection, Edge, Mesh, Point,
};
use std::collections::{BTreeMap, BTreeSet, VecDeque};

mod grow;
mod miters;
mod nodes;
mod profile;
pub(super) use profile::Profile;
mod rows;
#[cfg(test)]
mod tests;

type Events = BTreeMap<&'static str, usize>;
fn count(events: &mut Events, name: &'static str) {
    *events.entry(name).or_default() += 1;
}

#[derive(Clone, Copy)]
struct Candidate {
    rails: [Edge; 2],
    width: f64,
    short: bool,
    tapered: bool,
}

#[derive(Clone)]
pub(super) struct Row {
    pub(super) faces: Vec<usize>,
    width: f64,
    turn: f64,
}

struct Geometry<'a> {
    mesh: &'a Mesh,
    profiles: Vec<Profile>,
    profile_of: BTreeMap<usize, usize>,
    supports: BTreeSet<usize>,
    normal: Vec<Option<Point>>,
    diameter: Vec<f64>,
    turns: BTreeMap<Edge, f64>,
    through: BTreeSet<Edge>,
    candidates: Vec<Option<Candidate>>,
}

fn angle(cosine: f64) -> f64 {
    cosine.clamp(-1.0, 1.0).acos().to_degrees()
}

impl<'a> Geometry<'a> {
    fn new(mesh: &'a Mesh) -> Self {
        let mut g = Self {
            mesh,
            profiles: Vec::new(),
            profile_of: BTreeMap::new(),
            supports: BTreeSet::new(),
            normal: Vec::new(),
            diameter: Vec::new(),
            turns: BTreeMap::new(),
            through: BTreeSet::new(),
            candidates: Vec::new(),
        };
        for (f, cycle) in mesh.faces.iter().enumerate() {
            let mut diameter2 = 0.0_f64;
            for (i, &a) in cycle.iter().enumerate() {
                for &b in &cycle[..i] {
                    let d = sub(mesh.coords[a], mesh.coords[b]);
                    diameter2 = diameter2.max(dot(d, d));
                }
            }
            g.diameter.push(diameter2.sqrt());
            let n = newell(mesh, f);
            // A clamp-overlap sliver has an unstable normal. Look through
            // that quad at each of its long rails, but never select it.
            g.normal.push(if 0.5 * length(n) <= 1e-5 * diameter2 {
                None
            } else {
                unit(n)
            });
        }
        for (&key, faces) in &mesh.table {
            let &[mut a, mut b] = faces.as_slice() else {
                continue;
            };
            if g.normal[a].is_none() {
                std::mem::swap(&mut a, &mut b);
            }
            let Some(na) = g.normal[a] else { continue };
            let nb = match g.normal[b] {
                Some(n) => n,
                None => {
                    let Some(n) = opposite(&mesh.faces[b], key)
                        .and_then(|e| g.other(b, e))
                        .and_then(|f| g.normal[f])
                    else {
                        continue;
                    };
                    g.through.insert(key);
                    n
                }
            };
            // The traversal of the first face also works for a concave
            // polygon, where a centroid can lie on the wrong side.
            let cycle = &mesh.faces[a];
            let Some(i) = edges(cycle).position(|e| e == key) else {
                continue;
            };
            let d = sub(
                mesh.coords[cycle[(i + 1) % cycle.len()]],
                mesh.coords[cycle[i]],
            );
            let turn = angle(dot(na, nb));
            g.turns.insert(
                key,
                if dot(cross(na, nb), d) > 0.0 {
                    turn
                } else {
                    -turn
                },
            );
        }
        g.candidates = (0..mesh.faces.len()).map(|f| g.candidate(f)).collect();
        g.index_profiles();
        g
    }

    fn other(&self, f: usize, e: Edge) -> Option<usize> {
        match self.mesh.table.get(&e)?.as_slice() {
            &[a, b] if a == f && b != f => Some(b),
            &[a, b] if b == f && a != f => Some(a),
            _ => None,
        }
    }

    fn neighbours(&self, f: usize) -> impl Iterator<Item = (Edge, usize)> + '_ {
        edges(&self.mesh.faces[f]).filter_map(move |e| self.other(f, e).map(|other| (e, other)))
    }

    fn visible(&self, f: usize) -> bool {
        !self.mesh.hidden[f]
            && self.normal[f].is_some()
            && edges(&self.mesh.faces[f]).all(|e| self.mesh.table[&e].len() <= 2)
    }

    fn node_candidate(&self, f: usize) -> bool {
        !self.supports.contains(&f) && !self.profile_of.contains_key(&f) && self.visible(f)
    }

    fn candidate(&self, f: usize) -> Option<Candidate> {
        let cycle = &self.mesh.faces[f];
        if cycle.len() != 4 || !self.visible(f) {
            return None;
        }
        let p = |i: usize| self.mesh.coords[cycle[i % 4]];
        let mut best = None;
        let mut ratio = f64::INFINITY;
        for k in 0..2 {
            let a = sub(p(k + 1), p(k));
            let b = sub(p(k + 3), p(k + 2));
            let (Some(u), Some(v)) = (unit(a), unit(b)) else {
                continue;
            };
            let perp = |i| length(cross(sub(p(i), p(k)), u));
            let width = (perp(k + 2) + perp(k + 3)) * 0.5;
            let span = length(a).min(length(b));
            if width / span.max(1e-9) < ratio {
                ratio = width / span.max(1e-9);
                let rails = [
                    edge(cycle[k], cycle[k + 1]),
                    edge(cycle[k + 2], cycle[(k + 3) % 4]),
                ];
                let deviation = angle(dot(u, v).abs());
                let tapered = deviation > 5.0;
                best = (width > 0.0
                    && width <= span
                    && deviation <= 20.0
                    && rails.iter().all(|e| self.turns.contains_key(e)))
                .then_some(Candidate {
                    rails,
                    width,
                    tapered,
                    short: tapered || width > 0.5 * span,
                });
            }
        }
        best
    }

    fn rail(&self, f: usize) -> Candidate {
        self.candidates[f].expect("band members have two supported rails")
    }
}

struct Found {
    rows: Vec<Row>,
    // A node inherits its scale from a neighbouring strip or another node.
    strip: BTreeMap<usize, f64>,
    node: BTreeMap<usize, f64>,
    events: Events,
}

impl Found {
    fn taken(&self, f: usize) -> bool {
        self.strip.contains_key(&f) || self.node.contains_key(&f)
    }

    fn scan(g: &Geometry, max_width: f64, scope: &[usize], seeded: bool) -> Self {
        let mut found = Self {
            rows: Vec::new(),
            strip: BTreeMap::new(),
            node: BTreeMap::new(),
            events: Events::new(),
        };
        let mut full = BTreeSet::new();
        let mut pieces = BTreeSet::new();
        let mut through = BTreeSet::new();
        let mut rows = Vec::new();
        for &f in scope {
            if let Some(&id) = g.profile_of.get(&f) {
                let profile = &g.profiles[id];
                if profile.row.faces[0] == f {
                    let width = if seeded || profile.row.faces.len() == 1 {
                        profile.row.width
                    } else {
                        profile.offset
                    };
                    if width <= max_width * 1.0001 {
                        rows.push(profile.row.clone());
                        count(&mut found.events, "BEVEL_PROFILE_RESTORED");
                        if profile.hinted {
                            count(&mut found.events, "BEVEL_PROFILE_SEAM_HINT");
                        }
                    } else {
                        count(&mut found.events, "BEVEL_PROFILE_OVER_WIDTH");
                    }
                }
                continue;
            }
            if g.supports.contains(&f) {
                continue;
            }
            let Some(c) = g.candidates[f] else { continue };
            through.extend(c.rails.into_iter().filter(|e| g.through.contains(e)));
            if c.width <= max_width {
                if c.short {
                    pieces.insert(f);
                } else {
                    full.insert(f);
                }
            } else if !c.short && c.width <= 2.0 * max_width {
                count(&mut found.events, "BEVEL_FACE_WIDER_THAN_MAX");
            }
        }
        while let Some(start) = full.pop_first() {
            let band = g.band(start, |f| full.contains(&f));
            for f in &band {
                full.remove(f);
            }
            rows.extend(g.rows(&band, max_width, &mut found.events));
        }
        while !rows.is_empty() {
            for row in rows.drain(..) {
                found
                    .strip
                    .extend(row.faces.iter().map(|&f| (f, row.width)));
                found.rows.push(row);
            }
            found.grow_nodes(g);
            pieces.retain(|&f| !found.taken(f));
            let mut left = pieces.clone();
            while let Some(start) = left.pop_first() {
                let band = g.band(start, |f| left.contains(&f));
                for f in &band {
                    left.remove(f);
                }
                let mut reference = 0.0_f64;
                for &f in &band {
                    for (e, other) in g.neighbours(f) {
                        if g.rail(f).rails.contains(&e) {
                            continue;
                        }
                        if let Some(&width) = found.strip.get(&other) {
                            reference = reference.max(width);
                        } else if found.node.contains_key(&other) {
                            for (_, n) in g.neighbours(other) {
                                if let Some(&width) = found.strip.get(&n) {
                                    reference = reference.max(width);
                                }
                            }
                        }
                    }
                }
                if reference == 0.0 {
                    continue;
                }
                for row in g.rows(&band, max_width, &mut found.events) {
                    if row.width > 1.5 * reference {
                        count(&mut found.events, "BEVEL_END_PIECE_WIDER");
                        continue;
                    }
                    for &f in &row.faces {
                        count(
                            &mut found.events,
                            if g.rail(f).tapered {
                                "BEVEL_FACE_TAPERED"
                            } else {
                                "BEVEL_ROW_SHORT_STRIP"
                            },
                        );
                    }
                    rows.push(row);
                }
            }
        }
        found.node_misses(g);
        // A lone compact quad surrounded by junctions and strips lacks
        // external supports. Treat it as part of the junction.
        found.rows.retain(|row| {
            let &[f] = row.faces.as_slice() else {
                return true;
            };
            if g.diameter[f] > 6.0 * row.width {
                return true;
            }
            let mut touch = 0;
            for (_, n) in g.neighbours(f) {
                if found.node.contains_key(&n) || found.strip.contains_key(&n) {
                    touch += 1;
                }
            }
            if touch != 4 || !g.neighbours(f).any(|(_, n)| found.node.contains_key(&n)) {
                return true;
            }
            found.strip.remove(&f);
            found.node.insert(f, row.width);
            count(&mut found.events, "BEVEL_ROW_INSIDE_JUNCTION");
            false
        });
        found.complete_miters(g);
        if !through.is_empty() {
            found
                .events
                .insert("BEVEL_EDGE_THROUGH_DEGENERATE_FACE", through.len());
        }
        found
    }
}

pub(super) fn detect(mesh: &Mesh, max_width: f64, seeds: Option<&[usize]>) -> Detection {
    let g = Geometry::new(mesh);
    if let Some(seeds) = seeds {
        let mut result = grow::from_seeds(&g, seeds);
        restore_clamped_strips(&g, &mut result);
        return result;
    }
    let found = Found::scan(
        &g,
        max_width,
        &(0..mesh.faces.len()).collect::<Vec<_>>(),
        false,
    );
    let mut result = Detection {
        strip: found.strip.into_keys().collect(),
        node: found.node.into_keys().collect(),
        events: found.events,
        ..Detection::default()
    };
    for row in found.rows {
        if let &[f] = row.faces.as_slice() {
            // An isolated open chamfer and a manually folded panel can be
            // identical. Keep that evidence available for owner review.
            if g.neighbours(f).count() == 2
                && g.neighbours(f)
                    .all(|(_, support)| g.neighbours(support).count() == 1)
                && g.rail(f).rails.iter().all(|e| !g.through.contains(e))
            {
                result.strip.remove(&f);
                result.ambiguous.insert(f);
                count(&mut result.events, "BEVEL_OPEN_PROFILE_AMBIGUOUS");
            }
        }
    }
    restore_clamped_strips(&g, &mut result);
    result.profiles = g.profiles;
    result
}

// Clamp overlap can squeeze a supporting face to a sliver, leaving short
// quads between two junctions. Walk across them to the opposite support.
fn restore_clamped_strips(g: &Geometry, result: &mut Detection) {
    let mut restore = BTreeSet::new();
    for &start in &result.node {
        for (mut entry, outside) in g.neighbours(start) {
            if !g.through.contains(&entry) || g.normal[outside].is_some() {
                continue;
            }
            let mut path = BTreeSet::new();
            let mut f = start;
            while path.insert(f) {
                let Some(exit) = opposite(&g.mesh.faces[f], entry) else {
                    break;
                };
                let Some(n) = g.other(f, exit) else {
                    break;
                };
                if result.node.contains(&n) {
                    f = n;
                    entry = exit;
                } else {
                    if !result.strip.contains(&n)
                        && g.normal[n].is_some()
                        && g.turns.contains_key(&exit)
                    {
                        restore.extend(path);
                    }
                    break;
                }
            }
        }
    }
    for f in restore {
        result.node.remove(&f);
        result.strip.insert(f);
        count(&mut result.events, "BEVEL_STRIP_CLAMPED_SUPPORT");
    }
}
