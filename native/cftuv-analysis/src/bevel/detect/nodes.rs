use super::*;

const MIN_TURN: f64 = 2.0;
const MAX_CLUSTER: usize = 64;
const NODE_SCALE: f64 = 2.5 * 1.5;

impl Found {
    fn frontier(&self, g: &Geometry) -> BTreeSet<usize> {
        self.strip
            .keys()
            .chain(self.node.keys())
            .flat_map(|&f| g.neighbours(f))
            .filter_map(|(_, n)| (!self.taken(n) && g.node_candidate(n)).then_some(n))
            .collect()
    }

    fn contacts(&self, g: &Geometry, f: usize) -> BTreeSet<usize> {
        g.neighbours(f)
            .filter_map(|(_, n)| self.taken(n).then_some(n))
            .collect()
    }

    fn scale(&self, touch: &BTreeSet<usize>) -> f64 {
        touch
            .iter()
            .filter_map(|f| self.strip.get(f).copied())
            .reduce(f64::max)
            .or_else(|| {
                touch
                    .iter()
                    .filter_map(|f| self.node.get(f).copied())
                    .reduce(f64::min)
            })
            .unwrap_or_default()
            .max(1e-6)
    }

    fn supported(&self, g: &Geometry, f: usize, inside: &BTreeSet<usize>) -> bool {
        edges(&g.mesh.faces[f]).all(|e| {
            g.other(f, e).is_some_and(|other| {
                self.taken(other)
                    || inside.contains(&other)
                    || g.turns.get(&e).is_some_and(|a| a.abs() >= MIN_TURN)
            })
        })
    }

    fn cluster(&self, g: &Geometry, start: usize, limit: f64) -> Option<BTreeSet<usize>> {
        let mut cluster = BTreeSet::from([start]);
        let mut stack = vec![start];
        let mut points = g.mesh.faces[start].clone();
        let mut touch = BTreeSet::new();
        while let Some(f) = stack.pop() {
            for (e, n) in g.neighbours(f) {
                if self.taken(n) {
                    touch.insert(n);
                    continue;
                }
                if cluster.contains(&n)
                    || g.diameter[n] > limit
                    || !g.node_candidate(n)
                    || !g.turns.get(&e).is_some_and(|a| a.abs() >= MIN_TURN)
                {
                    continue;
                }
                if cluster.len() >= MAX_CLUSTER
                    || g.mesh.faces[n].iter().any(|&a| {
                        points
                            .iter()
                            .any(|&b| length(sub(g.mesh.coords[a], g.mesh.coords[b])) > limit)
                    })
                {
                    return None;
                }
                points.extend_from_slice(&g.mesh.faces[n]);
                cluster.insert(n);
                stack.push(n);
            }
        }
        (touch.len() >= 2 && cluster.iter().all(|&f| self.supported(g, f, &cluster)))
            .then_some(cluster)
    }

    pub(super) fn grow_nodes(&mut self, g: &Geometry) {
        loop {
            let frontier = self.frontier(g);
            let before = self.node.len();
            for &f in &frontier {
                let touch = self.contacts(g, f);
                let width = self.scale(&touch);
                // A shallow three-way intersection can span more than the
                // usual node diameter. Every side must end on a strip.
                if touch.len() == 3
                    && g.mesh.faces[f].len() == 3
                    && touch.iter().all(|n| self.strip.contains_key(n))
                    && edges(&g.mesh.faces[f])
                        .all(|e| g.turns.get(&e).is_some_and(|a| a.abs() >= MIN_TURN))
                    && g.diameter[f] > NODE_SCALE * width
                    && g.diameter[f] <= 4.5 * width
                {
                    self.node.insert(f, width);
                    count(&mut self.events, "BEVEL_NODE_THREE_STRIPS");
                    continue;
                }
                if touch.len() >= 2
                    && g.diameter[f] <= NODE_SCALE * width
                    && self.supported(g, f, &BTreeSet::new())
                {
                    self.node.insert(f, width);
                }
            }
            if before != self.node.len() {
                continue;
            }
            for f in frontier {
                if self.taken(f) {
                    continue;
                }
                let width = self.scale(&self.contacts(g, f));
                let limit = NODE_SCALE * width;
                if g.diameter[f] > limit {
                    continue;
                }
                // Two small quads enclosed by accepted faces can share a nearly
                // flat internal edge. The outer contour must be fully covered.
                if g.mesh.faces[f].len() == 4 && self.contacts(g, f).len() == 3 {
                    if let Some((_, n)) = g.neighbours(f).find(|&(e, n)| {
                        !self.taken(n)
                            && g.node_candidate(n)
                            && g.diameter[n] <= limit
                            && g.mesh.faces[n].len() == 4
                            && self.contacts(g, n).len() == 3
                            && g.turns
                                .get(&e)
                                .is_some_and(|a| (0.5..MIN_TURN).contains(&a.abs()))
                    }) {
                        self.node.insert(f, width);
                        self.node.insert(n, width);
                        *self.events.entry("BEVEL_NODE_ENCLOSED_PAIR").or_default() += 2;
                        continue;
                    }
                }
                if let Some(cluster) = self.cluster(g, f, limit) {
                    *self.events.entry("BEVEL_NODE_CLUSTER").or_default() += cluster.len();
                    self.node.extend(cluster.into_iter().map(|n| (n, width)));
                }
            }
            if before == self.node.len() {
                break;
            }
        }
    }

    pub(super) fn node_misses(&mut self, g: &Geometry) {
        for f in self.frontier(g) {
            if g.diameter[f] <= NODE_SCALE * self.scale(&self.contacts(g, f)) {
                let supported = self.supported(g, f, &BTreeSet::new());
                count(
                    &mut self.events,
                    if supported {
                        "BEVEL_NODE_ONE_CONTACT"
                    } else {
                        "BEVEL_NODE_FLAT_EDGE"
                    },
                );
            }
        }
    }
}
