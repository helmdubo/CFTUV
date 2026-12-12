//! A three-way miter is enclosed by three complete strip cross sections.
//! Fine segments inside it can look like short rows, or escape the width
//! heuristic altogether. Repair only a closed, matching Blender grid.
use super::*;

impl Found {
    pub(super) fn complete_miters(&mut self, g: &Geometry) {
        let mut rows = BTreeMap::new();
        for (i, row) in self.rows.iter().enumerate() {
            if (4..=64).contains(&row.faces.len()) {
                rows.extend(row.faces.iter().map(|&f| (f, i)));
            }
        }
        if rows.is_empty() {
            return;
        }
        let mut seen = BTreeSet::<usize>::new();
        let mut corrected = BTreeMap::new();
        for &start in self.node.keys() {
            if seen.contains(&start) {
                continue;
            }
            let Some(id) = g.neighbours(start).find_map(|(_, n)| rows.get(&n)) else {
                continue;
            };
            let n = self.rows[*id].faces.len();
            let width = self.rows[*id].width;
            // Three rectangular sectors and one central triangle for odd n.
            let size = 3 * (n / 2) * n.div_ceil(2) + n % 2;
            let mut patch = BTreeSet::from([start]);
            let mut stack = vec![start];
            let mut contacts = BTreeMap::<usize, BTreeSet<usize>>::new();
            let mut triangles = 0;
            let mut valid = true;
            'walk: while let Some(f) = stack.pop() {
                let cycle = &g.mesh.faces[f];
                if !g.node_candidate(f)
                    || !matches!(cycle.len(), 3 | 4)
                    || g.diameter[f] > width
                    || patch.len() > size
                {
                    valid = false;
                    break;
                }
                triangles += usize::from(cycle.len() == 3);
                for e in edges(cycle) {
                    let Some(other) = g.other(f, e) else {
                        valid = false;
                        break 'walk;
                    };
                    if let Some(&i) = rows.get(&other) {
                        if self.rows[i].faces.len() != n
                            || g.rail(other).rails.contains(&e)
                            || !contacts.entry(i).or_default().insert(other)
                        {
                            valid = false;
                            break 'walk;
                        }
                    } else if patch.insert(other) {
                        stack.push(other);
                    }
                }
            }
            seen.extend(&patch);
            if valid
                && patch.len() == size
                && triangles == n % 2
                && contacts.len() == 3
                && contacts.values().all(|faces| faces.len() == n)
                && patch.iter().any(|f| !self.node.contains_key(f))
            {
                count(&mut self.events, "BEVEL_MITER_THREE_PROFILES");
                corrected.extend(patch.into_iter().map(|f| (f, width)));
            }
        }
        if !corrected.is_empty() {
            self.rows
                .retain(|row| !row.faces.iter().any(|f| corrected.contains_key(f)));
            for (f, width) in corrected {
                self.strip.remove(&f);
                self.node.insert(f, width);
            }
        }
    }
}
