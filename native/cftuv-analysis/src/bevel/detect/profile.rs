//! Inverse test on opposite rails. Reconstruct the setback on both support
//! planes without collapsing anything or following the current UV cuts.
use super::*;

// Bound the extra work on grids and long faceted cylinders. Longer profiles
// still go through the ordinary row detector.
const MAX_SEGMENTS: usize = 64;
const FLAT: f64 = 0.15;

pub(in crate::bevel) struct Profile {
    pub(in crate::bevel) row: Row,
    pub(in crate::bevel) supports: [usize; 2],
    pub(super) offset: f64,
    pub(super) hinted: bool,
    pub(in crate::bevel) continuous_wall: bool,
}

impl Geometry<'_> {
    fn setback(&self, rails: &[Edge], supports: [usize; 2]) -> Option<(f64, bool)> {
        let [a, b] = supports;
        let (na, nb) = (self.normal[a]?, self.normal[b]?);
        let axis = cross(na, nb);
        let sine = length(axis);
        if sine < 10_f64.to_radians().sin() {
            return None;
        }
        let [left, right] = [rails[0], *rails.last()?];
        let p = &self.mesh.coords;
        let mid = |(u, v): Edge| std::array::from_fn(|k| (p[u][k] + p[v][k]) * 0.5);
        let delta = sub(mid(right), mid(left));
        // Distance to the opposite plane divided by sin(dihedral) is
        // the in-plane distance to the original edge.
        let x = dot(delta, na).abs() / sine;
        let y = dot(delta, nb).abs() / sine;
        let offset = x.max(y);
        let hint = [left, right]
            .iter()
            .any(|e| self.mesh.seams.get(self.mesh.ids[e]) == Some(&1));
        if offset <= 0.0 || (x - y).abs() > offset * if hint { 0.02 } else { 0.01 } {
            return None;
        }
        let axis = unit(axis)?;
        for &(u, v) in rails {
            if dot(unit(sub(p[u], p[v]))?, axis).abs() < 1_f64.to_radians().cos() {
                return None;
            }
        }
        Some((offset, hint))
    }

    fn fit(&self, faces: &[usize], rails: &[Edge], angles: &[f64]) -> Option<Profile> {
        let n = faces.len();
        let start = angles[0];
        let end = angles[n];
        // With a near-tangent profile the rail turns may round to zero or
        // change sign in float32. Require a gradual transition on both sides.
        if start.abs().min(end.abs()) <= FLAT
            && (n < 4
                || start.abs().max(end.abs()) < 0.001
                || angles[1].abs() >= angles[2].abs()
                || angles[n - 1].abs() >= angles[n - 2].abs())
        {
            return None;
        }
        if (start - end).abs() > 0.5 {
            return None;
        }
        let turn: f64 = angles.iter().sum();
        if !(10.0..=170.0).contains(&turn.abs())
            || angles.iter().any(|a| a.abs() > FLAT && a * turn < 0.0)
        {
            return None;
        }
        // A cylinder sector also has equal setbacks. Require a transition
        // into each support or a subdivided flat chamfer between two folds.
        let flat = angles[1..n].iter().all(|a| a.abs() <= FLAT);
        if !flat && (start.abs() > 0.8 * angles[1].abs() || end.abs() > 0.8 * angles[n - 1].abs()) {
            return None;
        }
        for i in 0..n / 2 {
            let x = self.rail(faces[i]).width;
            let y = self.rail(faces[n - 1 - i]).width;
            if (x - y).abs() > 0.05 * x.max(y) || (angles[i + 1] - angles[n - 1 - i]).abs() > 0.75 {
                return None;
            }
        }
        let supports = [
            self.other(faces[0], rails[0])?,
            self.other(faces[n - 1], rails[n])?,
        ];
        if supports[0] == supports[1] || supports.iter().any(|s| faces.contains(s)) {
            return None;
        }
        // A subdivided wall between two small chamfers has the same
        // symmetry as a flat profile, but the chamfers are narrower.
        if flat
            && supports
                .iter()
                .zip([faces[0], faces[n - 1]])
                .any(|(&s, f)| {
                    self.candidates[s].is_some_and(|c| c.width < 0.5 * self.rail(f).width)
                })
        {
            return None;
        }
        let (offset, hinted) = self.setback(rails, supports)?;
        let width = faces.iter().map(|&f| self.rail(f).width).sum();
        // A varying-radius wall can have a symmetric middle with equal
        // setbacks. Look one chord beyond both supports before using a pick
        // as permission to exceed the search limit.
        let continues = |support: usize, rail: Edge, f: usize, turn: f64| {
            self.candidates[support].is_some_and(|outer| {
                let chord = self.rail(f).width;
                outer.rails.contains(&rail)
                    && (outer.width - chord).abs() <= 0.02 * chord
                    && outer.rails.iter().any(|e| {
                        let a = self.turns[e];
                        *e != rail && a * turn > 0. && a.abs() <= turn.abs()
                    })
            })
        };
        let continuous_wall = n > 1
            && continues(supports[0], rails[0], faces[0], start)
            && continues(supports[1], rails[n], faces[n - 1], end);
        Some(Profile {
            continuous_wall,
            row: Row {
                faces: faces.to_vec(),
                width,
                turn: turn.abs(),
            },
            supports,
            offset,
            hinted,
        })
    }

    fn trace(&self, start: usize, mut entry: Edge) -> Option<Profile> {
        let first = self.turns[&entry].abs();
        let mut f = start;
        let mut rails = vec![entry];
        let mut angles = vec![self.turns[&entry]];
        let mut faces = Vec::new();
        let mut best = None;
        let mut bend = angles[0].abs();
        while faces.len() < MAX_SEGMENTS {
            let Some(c) = self.candidates[f] else { break };
            if c.short || !c.rails.contains(&entry) {
                break;
            }
            let exit = if entry == c.rails[0] {
                c.rails[1]
            } else {
                c.rails[0]
            };
            let a = self.turns[&exit];
            bend += a.abs();
            if bend > 171.0
                || (f == start
                    && ((a.abs() > FLAT && first > 0.8 * a.abs())
                        || (first < 0.001 && a.abs() < 0.001)))
            {
                break;
            }
            faces.push(f);
            rails.push(exit);
            angles.push(a);
            if faces.len() >= 2 && start < f && (angles[0] - a).abs() <= 0.5 {
                if let Some(profile) = self.fit(&faces, &rails, &angles) {
                    best = Some(profile);
                }
            }
            let Some(next) = self.other(f, exit) else {
                break;
            };
            if next == start {
                break;
            }
            f = next;
            entry = exit;
        }
        best
    }

    // A single chamfer needs a sharp, equal turn to both supports and
    // a definite change of curvature beyond them. A regular polygon or
    // a chord inside a multi-segment arc cannot supply that evidence.
    fn chamfer(&self, f: usize, c: Candidate) -> Option<Profile> {
        let [a, b] = c.rails.map(|e| self.turns[&e]);
        if a.abs() < 20.0 || (a - b).abs() > 0.5 {
            return None;
        }
        for e in c.rails {
            let side = self.candidates[self.other(f, e)?]?;
            let far = *side.rails.iter().find(|&&r| r != e)?;
            if !side.rails.contains(&e)
                || (self.turns[&far] - a).abs() < 2.0
                || (side.width - c.width).abs() < 0.2 * c.width
            {
                return None;
            }
        }
        self.fit(&[f], &c.rails, &[a, b])
    }

    pub(super) fn index_profiles(&mut self) {
        let mut candidates = Vec::new();
        for (f, c) in self.candidates.iter().enumerate() {
            if let Some(c) = c.filter(|c| !c.short) {
                if let Some(profile) = self.chamfer(f, c) {
                    candidates.push(profile);
                }
                for &e in &c.rails {
                    if let Some(profile) = self.trace(f, e) {
                        candidates.push(profile);
                    }
                }
            }
        }
        // The inner part of a symmetric profile can itself be symmetric.
        // Only the outermost complete explanation can own its supports.
        candidates.sort_by_key(|p| std::cmp::Reverse(p.row.faces.len()));
        for profile in candidates {
            if profile
                .row
                .faces
                .iter()
                .any(|f| self.profile_of.contains_key(f) || self.supports.contains(f))
                || profile
                    .supports
                    .iter()
                    .any(|f| self.profile_of.contains_key(f))
            {
                continue;
            }
            self.supports.extend(profile.supports);
            for &f in &profile.row.faces {
                self.profile_of.insert(f, self.profiles.len());
            }
            self.profiles.push(profile);
        }
    }
}
