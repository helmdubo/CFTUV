use super::*;

const FLAT: f64 = 0.5;
const UNEVEN: f64 = 1.75;

// What each chord takes of the two setbacks of its bevel. `turns[i]` stands before it.
fn setbacks(widths: &[f64], turns: &[f64], corner: f64) -> Vec<[f64; 2]> {
    let mut dir = 0.0;
    let part = |w: f64, a: f64| w * a.to_radians().sin() / corner.to_radians().sin();
    let chords = widths.iter().zip(turns).map(|(&w, &t)| {
        dir += t;
        [part(w, corner - dir), part(w, dir)]
    });
    chords.collect()
}

// A bevel lays one symmetric profile on its corner: the first and the last chord take equal
// shares of their setbacks, however unequal these are. The row without its wide first face
// is a bevel of its own, with equal setbacks. The reading with the smaller miss holds.
fn outside(widths: &[f64], turns: &[f64], corner: f64) -> bool {
    let sum = |rows: &[[f64; 2]], k: usize| rows.iter().map(|r| r[k]).sum::<f64>();
    let whole = setbacks(widths, turns, corner);
    let rest = setbacks(&widths[1..], &turns[1..], corner - turns[0]);
    let mirror = whole[whole.len() - 1][1] / sum(&whole, 1);
    let (a, b) = (sum(&rest, 0), sum(&rest, 1));
    (whole[0][0] / sum(&whole, 0) - mirror).abs() > 1.0 - a.min(b) / a.max(b)
}

impl Geometry<'_> {
    pub(super) fn band(&self, start: usize, eligible: impl Fn(usize) -> bool) -> BTreeSet<usize> {
        let mut band = BTreeSet::from([start]);
        let mut stack = vec![start];
        while let Some(f) = stack.pop() {
            for e in self.rail(f).rails {
                let Some(other) = self.other(f, e) else {
                    continue;
                };
                if eligible(other) && self.rail(other).rails.contains(&e) && band.insert(other) {
                    stack.push(other);
                }
            }
        }
        band
    }

    pub(super) fn rows(&self, band: &BTreeSet<usize>, limit: f64, events: &mut Events) -> Vec<Row> {
        let mut out = Vec::new();
        let Some((mut f, mut entry)) = band.iter().find_map(|&f| {
            self.rail(f)
                .rails
                .into_iter()
                .find(|&e| {
                    !self
                        .other(f, e)
                        .is_some_and(|n| band.contains(&n) && self.rail(n).rails.contains(&e))
                })
                .map(|e| (f, e))
        }) else {
            count(events, "BEVEL_ROW_WRAPS");
            return out;
        };
        let mut row = Vec::with_capacity(band.len());
        let mut rails = vec![entry];
        loop {
            row.push(f);
            let [a, b] = self.rail(f).rails;
            entry = if a == entry { b } else { a };
            rails.push(entry);
            let Some(other) = self.other(f, entry) else {
                break;
            };
            if !band.contains(&other) || !self.rail(other).rails.contains(&entry) {
                break;
            }
            f = other;
        }
        let turns: Vec<_> = rails.iter().map(|e| self.turns[e]).collect();
        let direction =
            |(a, b): Edge| unit(sub(self.mesh.coords[b], self.mesh.coords[a])).unwrap_or_default();
        let mut begin = 0;
        for end in 1..=row.len() {
            if end < row.len() {
                let parallel = dot(direction(rails[begin]), direction(rails[end + 1])).abs();
                if angle(parallel) < 20.0 {
                    continue;
                }
                count(events, "BEVEL_BAND_NOT_PARALLEL");
            }
            self.accept(
                &row[begin..end],
                &turns[begin..=end],
                limit,
                events,
                &mut out,
            );
            begin = end;
        }
        out
    }

    fn circular(&self, faces: &[usize], turns: &[f64]) -> bool {
        // Equal chords of a circular fillet have equal interior turns
        // and half-turns where the profile meets each tangent plane.
        let first = turns[0];
        let last = turns[faces.len()];
        let chord = self.rail(faces[0]).width;
        first.abs() >= 5.0 / faces.len() as f64
            && (first - last).abs() <= 0.5
            && turns[1..faces.len()]
                .iter()
                .all(|&a| (a - 2.0 * first).abs() <= 1.0)
            && faces
                .iter()
                .all(|&f| (self.rail(f).width - chord).abs() <= 0.05 * chord)
    }

    // A uniform tessellation continuing through a support has no profile
    // endpoint there. Splitting at a widest chord must not turn rounding
    // noise into isolated bevel faces. Check beyond an earlier split too.
    fn continuous_arc(&self, faces: &[usize], turns: &[f64]) -> bool {
        let n = faces.len();
        let bend = turns[1];
        let same = |a: f64| (a - bend).abs() <= 0.02 * bend.abs();
        let c = self.rail(faces[0]);
        let chord = |p: Candidate| (p.width - c.width).abs() <= 0.02 * c.width;
        if n == 1 {
            return same(turns[0])
                && c.rails.iter().any(|&e| {
                    self.other(faces[0], e)
                        .and_then(|f| self.candidates[f])
                        .is_some_and(|p| {
                            chord(p)
                                && p.rails.contains(&e)
                                && p.rails.iter().all(|r| same(self.turns[r]))
                        })
                });
        }
        bend.abs() >= FLAT
            && (same(turns[0]) || same(turns[n]))
            && [turns[0], turns[n]]
                .into_iter()
                .all(|a| same(a) || same(2.0 * a))
            && turns[1..n].iter().all(|&a| same(a))
            && faces.iter().all(|&f| chord(self.rail(f)))
    }

    fn accept(
        &self,
        row: &[usize],
        angles: &[f64],
        limit: f64,
        events: &mut Events,
        out: &mut Vec<Row>,
    ) {
        // Work ranges keep even a long faceted wall off the call stack.
        let mut pending = vec![(0, row.len())];
        while let Some((mut lo, mut hi)) = pending.pop() {
            while lo < hi && angles[lo].abs() < FLAT {
                lo += 1;
                count(events, "BEVEL_ROW_TRIMMED_FLAT_END");
            }
            while hi > lo && angles[hi].abs() < FLAT {
                hi -= 1;
                count(events, "BEVEL_ROW_TRIMMED_FLAT_END");
            }
            if hi == lo {
                continue;
            }
            let faces = &row[lo..hi];
            let turns = &angles[lo..=hi];
            let n = faces.len();
            let total: f64 = turns.iter().sum();
            let w = |i: usize| self.rail(faces[i]).width;
            let mut split = None;
            if self.continuous_arc(faces, turns) {
                count(events, "BEVEL_CONTINUOUS_ARC");
                continue;
            }
            if n > 1 {
                // An adjacent reveal may be narrower than a chord. Removing
                // just one side must yield a unique tangent-supported arc.
                let left = self.circular(&faces[1..], &turns[1..]);
                let right = self.circular(&faces[..n - 1], &turns[..n]);
                if left != right && !self.circular(faces, turns) {
                    let i = if left { 0 } else { n - 1 };
                    let outer = if left { 0 } else { n };
                    let shared = if left { 1 } else { n - 1 };
                    if (n > 2 || (w(i) - w(n - 1 - i)).abs() > 0.12 * w(n - 1 - i))
                        && turns[outer] * turns[shared] > 0.0
                        && (turns[outer] - turns[shared]).abs() > 1.0
                    {
                        split = Some(i);
                        count(events, "BEVEL_ROW_ADJACENT_PANEL");
                    }
                }
                if split.is_none() {
                    for (end, outer, shared) in [(0, 0, 1), (n - 1, n, n - 1)] {
                        // The profile read from its wide end.
                        let from = |i: usize, len: usize| if end == 0 { i } else { len - i };
                        if (0..n).all(|i| i == end || w(end) >= UNEVEN * w(i))
                            && (total * turns[outer] >= total * turns[shared]
                                || outside(
                                    &(0..n).map(|i| w(from(i, n - 1))).collect::<Vec<_>>(),
                                    &(0..n).map(|i| turns[from(i, n)]).collect::<Vec<_>>(),
                                    total,
                                ))
                        {
                            split = Some(end);
                            break;
                        }
                    }
                    if split.is_none() {
                        split = (1..n - 1).find(|&i| {
                            w(i) >= UNEVEN * w(i - 1).max(w(i + 1))
                                || UNEVEN * w(i) <= w(i - 1).min(w(i + 1))
                        });
                    }
                    if split.is_some() {
                        count(events, "BEVEL_ROW_UNEVEN_FACE");
                    }
                }
            }
            if split.is_none() {
                let mut counter = false;
                let aligned = turns.iter().enumerate().all(|(i, &a)| {
                    if a.abs() < FLAT || a * total > 0.0 {
                        return true;
                    }
                    if (i == 0 || i == n) && a.abs() <= 15.0 {
                        counter = true;
                        return true;
                    }
                    false
                });
                let width = (0..n).map(w).sum();
                if aligned && (10.0..=170.0).contains(&total.abs()) && width <= limit {
                    if counter {
                        count(events, "BEVEL_ROW_END_COUNTER_TURN");
                    }
                    out.push(Row {
                        faces: faces.to_vec(),
                        width,
                        turn: total.abs(),
                    });
                    continue;
                }
                if n == 1 {
                    count(events, "BEVEL_ROW_REJECTED");
                    continue;
                }
                split = Some((1..n).fold(0, |a, b| if w(b) > w(a) { b } else { a }));
                count(events, "BEVEL_ROW_SPLIT_AT_WIDEST_FACE");
            }
            if let Some(i) = split {
                let middle = lo + i;
                if middle + 1 < hi {
                    pending.push((middle + 1, hi));
                }
                if middle > lo {
                    pending.push((lo, middle));
                }
            }
        }
    }
}
