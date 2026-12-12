use super::*;

#[derive(Clone, Copy)]
struct Measure {
    segments: usize,
    chord: f64,
    bend: f64,
    offset: f64,
}

impl Row {
    fn measure(&self) -> Measure {
        let n = self.faces.len() as f64;
        let chord = self.width / n;
        let turn = self.turn.to_radians();
        let bend = turn / n;
        let offset = chord * (turn / 2.0).tan() / (2.0 * (bend / 2.0).sin());
        Measure {
            segments: self.faces.len(),
            chord,
            bend,
            offset,
        }
    }
}

fn ratio(a: f64, b: f64) -> f64 {
    a.max(b) / a.min(b).max(1e-12)
}

enum Step {
    Full,
    Partial,
    Refused,
}

impl Measure {
    fn across(self, previous: Self, seed: Self, origin: bool) -> Step {
        if ratio(self.offset, previous.offset) <= 1.3 && ratio(self.offset, seed.offset) <= 1.6 {
            return Step::Full;
        }
        let (part, whole, low) = if self.segments < previous.segments {
            (self, previous, 1.0 / 1.75)
        } else if self.segments > previous.segments && origin {
            (previous, self, 1.0)
        } else {
            return Step::Refused;
        };
        if ratio(part.chord, whole.chord) <= 1.3 && (low..=1.75).contains(&(part.bend / whole.bend))
        {
            Step::Partial
        } else {
            Step::Refused
        }
    }
}

impl Geometry<'_> {
    fn probe(&self, f: usize) -> Option<Row> {
        if let Some(&id) = self.profile_of.get(&f) {
            return Some(self.profiles[id].row.clone());
        }
        if self.supports.contains(&f) {
            return None;
        }
        let c = self.candidates[f]?;
        if c.short
            || (self.diameter[f] <= 6.0 * c.width
                && self.turns[&c.rails[0]] * self.turns[&c.rails[1]] < 0.0)
        {
            return None;
        }
        let band = self.band(f, |n| {
            !self.supports.contains(&n)
                && !self.profile_of.contains_key(&n)
                && self.candidates[n].is_some_and(|p| !p.short && p.width <= 2.0 * c.width)
        });
        self.rows(&band, f64::INFINITY, &mut Events::new())
            .into_iter()
            .find(|r| r.faces.contains(&f))
    }

    fn reference(&self, seed: usize) -> Option<Row> {
        let mut fallback = self.probe(seed);
        if self.profile_of.contains_key(&seed) || self.supports.contains(&seed) {
            return fallback;
        }
        // A miter cell can look like a tiny independent chamfer. Prefer
        // the nearest complete profile which can span that cell.
        let mut ring = BTreeSet::from([seed]);
        let mut seen = ring.clone();
        for depth in 1..=5 {
            ring = ring
                .into_iter()
                .flat_map(|f| self.neighbours(f))
                .filter_map(|(_, other)| {
                    (self.visible(other) && !self.supports.contains(&other) && seen.insert(other))
                        .then_some(other)
                })
                .collect();
            if let Some(row) = ring
                .iter()
                .filter_map(|f| self.profile_of.get(f).map(|&i| &self.profiles[i].row))
                .filter(|r| r.faces.len() >= 4 && self.diameter[seed] <= r.width)
                .min_by(|a, b| a.width.total_cmp(&b.width))
            {
                return Some(row.clone());
            }
            if depth <= 3 && fallback.is_none() {
                fallback = ring
                    .iter()
                    .filter_map(|&f| self.probe(f))
                    .min_by(|a, b| a.width.total_cmp(&b.width));
            }
        }
        fallback
    }

    fn scope(&self, seed: usize, limit: f64) -> Vec<usize> {
        // Geometry on the far side of a supporting surface cannot affect
        // this group. It still supplies the rail's signed dihedral.
        let mut scope = BTreeSet::from([seed]);
        let mut stack = vec![seed];
        while let Some(f) = stack.pop() {
            for (_, n) in self.neighbours(f) {
                if !scope.contains(&n)
                    && self.visible(n)
                    && (self.diameter[n] <= 3.75 * limit
                        || self.candidates[n].is_some_and(|c| c.width <= limit))
                {
                    scope.insert(n);
                    stack.push(n);
                }
            }
        }
        scope.into_iter().collect()
    }
}

impl Found {
    fn grow(&self, g: &Geometry, seed: usize, reference: Measure, result: &mut Detection) {
        let mut row_of = BTreeMap::new();
        for (i, row) in self.rows.iter().enumerate() {
            row_of.extend(row.faces.iter().map(|&f| (f, i)));
        }
        let mut queue = VecDeque::new();
        let mut visited = BTreeSet::from([seed]);
        let mut refused = BTreeSet::new();
        let mut origin = reference;
        if let Some(&i) = row_of.get(&seed) {
            let row = &self.rows[i];
            if row.faces.len() >= origin.segments {
                origin = row.measure();
            }
            visited.extend(&row.faces);
            queue.push_back((row.faces.as_slice(), origin, true));
        } else if self.node.contains_key(&seed) {
            queue.push_back((std::slice::from_ref(&seed), origin, true));
        } else {
            return;
        }
        while let Some((members, previous, first)) = queue.pop_front() {
            for &f in members {
                for (e, n) in g.neighbours(f) {
                    if visited.contains(&n) {
                        continue;
                    }
                    if let Some(&index) = row_of.get(&n) {
                        let row = &self.rows[index];
                        let next = row.measure();
                        let along = self.strip.contains_key(&f)
                            && g.rail(f).rails.contains(&e) == g.rail(n).rails.contains(&e);
                        let step = if along {
                            Step::Full
                        } else {
                            next.across(previous, origin, first)
                        };
                        match step {
                            Step::Refused => {
                                refused.insert(index);
                                continue;
                            }
                            Step::Partial => count(&mut result.events, "BEVEL_SEED_PARTIAL_ROW"),
                            Step::Full => {}
                        }
                        visited.extend(&row.faces);
                        refused.remove(&index);
                        if next.segments > origin.segments {
                            origin = next;
                        }
                        let (reference, first) = if next.segments >= previous.segments {
                            (next, false)
                        } else {
                            (previous, first)
                        };
                        queue.push_back((row.faces.as_slice(), reference, first));
                    } else if let Some((node, _)) = self.node.get_key_value(&n) {
                        visited.insert(n);
                        queue.push_back((std::slice::from_ref(node), previous, first));
                    }
                }
            }
        }
        if !refused.is_empty() {
            *result
                .events
                .entry("BEVEL_SEED_OFFSET_MISMATCH")
                .or_default() += refused.len();
        }
        for f in visited {
            if self.strip.contains_key(&f) {
                result.strip.insert(f);
            } else {
                result.node.insert(f);
            }
        }
    }
}

pub(super) fn from_seeds(g: &Geometry, seeds: &[usize]) -> Detection {
    let mut result = Detection::default();
    for &seed in seeds {
        if !g.visible(seed) || result.strip.contains(&seed) || result.node.contains(&seed) {
            continue;
        }
        let Some(reference) = g.reference(seed) else {
            continue;
        };
        // Around a miter a single short quad can be a partial profile.
        // A nearby complete row of matching chords supplies its missing width.
        let mut reference = reference;
        if reference.faces.len() == 1 && g.diameter[reference.faces[0]] <= 6.0 * reference.width {
            let partial = reference.measure();
            let mut ring = BTreeSet::from([seed]);
            let mut seen = ring.clone();
            for _ in 0..3 {
                ring = ring
                    .into_iter()
                    .flat_map(|f| g.neighbours(f))
                    .filter_map(|(_, n)| (g.visible(n) && seen.insert(n)).then_some(n))
                    .collect();
                let full = ring
                    .iter()
                    .filter_map(|&f| g.probe(f))
                    .filter(|r| {
                        r.faces.len() > 1
                            && ratio(r.measure().chord, partial.chord) <= 1.5
                            && ratio(r.measure().bend, partial.bend) <= 2.5
                    })
                    .min_by(|a, b| {
                        ratio(a.measure().chord, partial.chord)
                            .total_cmp(&ratio(b.measure().chord, partial.chord))
                    });
                if let Some(row) = full {
                    count(&mut result.events, "BEVEL_SEED_PARTIAL_ROW");
                    reference = row;
                    break;
                }
                ring.retain(|&n| g.diameter[n] <= 6.0 * partial.chord);
            }
        }
        let limit = 2.5 * reference.width;
        let found = Found::scan(g, limit, &g.scope(seed, limit), true);
        found.grow(g, seed, reference.measure(), &mut result);
        for (name, count) in found.events {
            *result.events.entry(name).or_default() += count;
        }
    }
    result.node.retain(|f| !result.strip.contains(f));
    result
}
