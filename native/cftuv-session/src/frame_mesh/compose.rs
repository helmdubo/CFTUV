//! Local composition in sample order. A failed local proof falls through to a complete assembly.
use std::collections::{BTreeSet, HashMap};
use std::ops::Range;

use super::sample::{assemble_rows, source_refs, sources, Source};
use super::{weld, weld_inputs, FrameInput, FrameSample, Law, ParsedView, Point, Uv, WeldAnswer};

mod splice;

const SET_CHANGED: &str = "INCREMENTAL_COMPOSITE_DOMAIN_SET_CHANGED";
const LAYOUT_CHANGED: &str = "INCREMENTAL_COMPOSITE_LAYOUT_CHANGED";
const HELD: &str = "INCREMENTAL_COMPOSITE_HELD_NOT_RECOMPUTED";
const WELD_CHANGED: &str = "INCREMENTAL_COMPOSITE_WELD_CHANGED";
const NO_VIEW: &str = "INCREMENTAL_COMPOSITE_NO_VIEW";
const WALL_SPLIT: &str = "INCREMENTAL_COMPOSITE_WALL_SPLIT";
const UNSETTLED: &str = "INCREMENTAL_COMPOSITE_SPLICE_UNSETTLED";
const OUTSIDE: &str = "INCREMENTAL_COMPOSITE_SPLICE_CLASS_OUTSIDE_GROUP";
const UNREADABLE: &str = "INCREMENTAL_COMPOSITE_SPLICE_LAYOUT_UNREADABLE";
const SPLICE_ROUNDS: usize = 3;
type Attempt<T> = Result<T, &'static str>;

#[derive(Debug)]
pub struct Composed {
    pub sample: FrameSample,
    pub fallback: Option<&'static str>,
    pub spliced: Option<&'static str>,
    pub group_size: usize,
    pub adopted: usize,
    pub edge: bool,
}

struct Update<'a> {
    base: &'a FrameSample,
    rows: &'a [Source<'a>],
    views: Vec<Option<ParsedView<'a>>>,
    alpha: f64,
    offset: f64,
    law: &'a Law,
    faces: Vec<Range<usize>>,
}

struct Group {
    /// The domains whose weld classes are adopted. The others only contribute to the weld.
    taken: BTreeSet<usize>,
    order: Vec<usize>,
    weld: WeldAnswer,
}

impl Group {
    fn partners(&self) -> HashMap<usize, Vec<usize>> {
        let mut partners = HashMap::<usize, Vec<usize>>::new();
        for &(a, b) in &self.weld.partners {
            partners.entry(self.order[a]).or_default().push(self.order[b]);
        }
        partners
    }
}

impl Update<'_> {
    /// Fresh views already have the requested width. Only neighboring members of the group need a rebase.
    fn group(&mut self, expand: bool) -> Attempt<Group> {
        let base = self.base;
        let mut refs: HashMap<&str, Vec<usize>> = HashMap::new();
        let mut taken = BTreeSet::new();
        for (i, old) in base.domains.iter().enumerate() {
            if self.rows[i].fresh || old.partners.iter().any(|&p| self.rows[p].fresh) {
                taken.insert(i);
            }
            for text in old.refs.iter() {
                refs.entry(text).or_default().push(i);
            }
        }

        for _ in 0..SPLICE_ROUNDS {
            let mut group = taken.clone();
            if expand {
                let mut touched = vec![false; base.positions.len()];
                for &i in &taken {
                    for &v in &base.domains[i].vertices {
                        touched[v] = true;
                    }
                }
                for (i, old) in base.domains.iter().enumerate() {
                    if old.vertices.iter().any(|&v| touched[v]) {
                        group.insert(i);
                    }
                }
            }
            for &i in &taken {
                let old = &base.domains[i];
                group.extend(old.partners.iter().copied());
                let mut include = |text: &str| {
                    if let Some(found) = refs.get(text) {
                        group.extend(found.iter().copied());
                    }
                };
                if self.rows[i].fresh {
                    source_refs(self.views[i].as_ref().ok_or(NO_VIEW)?).for_each(include);
                } else {
                    for text in old.refs.iter() {
                        include(text);
                    }
                }
            }
            let order: Vec<_> = group.into_iter().collect();
            for &i in &order {
                if self.views[i].is_none() {
                    self.views[i] = Some(self.rows[i].view(self.alpha).map_err(|_| HELD)?);
                }
            }
            let inputs = weld_inputs(order.iter().map(|&i| self.views[i].as_ref().expect("loaded group view")));
            let welded = weld(&inputs, self.offset, self.law);
            if welded.positions.iter().flatten().any(|value| !value.is_finite()) {
                return Err(WELD_CHANGED);
            }
            if welded.splits.iter().any(|&(i, _, _, j, _, _)| taken.contains(&order[i]) || taken.contains(&order[j])) {
                return Err(WALL_SPLIT);
            }
            if expand {
                let grown: Vec<_> = welded.partners.iter().filter_map(|&(i, j)| {
                    (taken.contains(&order[j]) && !taken.contains(&order[i])).then_some(order[i])
                }).collect();
                if !grown.is_empty() {
                    taken.extend(grown);
                    continue;
                }
            }
            return Ok(Group { taken, order, weld: welded });
        }
        Err(UNSETTLED)
    }

    /// Bijection of weld classes. A change restricted to the outer edge of the group keeps the displayed classes.
    fn stable(&self, group: &Group) -> Attempt<bool> {
        let partners = group.partners();
        let mut mesh = vec![false; self.base.positions.len()];
        let mut local = vec![false; group.weld.positions.len()];
        for (&i, mapping) in group.order.iter().zip(&group.weld.index) {
            let old = &self.base.domains[i];
            if mapping.len() != old.vertices.len() {
                return Err(WELD_CHANGED);
            }
            if group.taken.contains(&i) {
                if old.partners != partners.get(&i).map(Vec::as_slice).unwrap_or_default() {
                    return Err(WELD_CHANGED);
                }
                for (&a, &b) in old.vertices.iter().zip(mapping) {
                    mesh[a] = true;
                    local[b] = true;
                }
            }
        }
        let same = |only_adopted: bool| {
            let mut old_to_new = vec![usize::MAX; mesh.len()];
            let mut new_to_old = vec![usize::MAX; local.len()];
            for (&i, mapping) in group.order.iter().zip(&group.weld.index) {
                for (&a, &b) in self.base.domains[i].vertices.iter().zip(mapping) {
                    if only_adopted && !mesh[a] && !local[b] {
                        continue;
                    }
                    if (old_to_new[a] != usize::MAX && old_to_new[a] != b) || (new_to_old[b] != usize::MAX && new_to_old[b] != a) {
                        return false;
                    }
                    old_to_new[a] = b;
                    new_to_old[b] = a;
                }
            }
            true
        };
        if same(false) {
            Ok(false)
        } else if same(true) {
            Ok(true)
        } else {
            Err(WELD_CHANGED)
        }
    }

    fn overlay(&self, group: Group, edge: bool, mut positions: Vec<Point>, mut uvs: Vec<Uv>) -> Attempt<Composed> {
        let mut domains = self.base.domains.clone();
        let mut face_owner = self.base.face_owner.clone();
        let mut adopted = 0;
        for (&i, mapping) in group.order.iter().zip(&group.weld.index) {
            let domain = &mut domains[i];
            if group.taken.contains(&i) {
                for (&v, &index) in domain.vertices.iter().zip(mapping) {
                    positions[v] = group.weld.positions[index];
                }
                adopted += mapping.len();
            }
            if self.rows[i].fresh {
                let view = self.views[i].as_ref().ok_or(NO_VIEW)?;
                uvs[domain.loop_start..domain.loop_start + domain.loop_count].copy_from_slice(&view.uvs);
                for (owner, &value) in face_owner[self.faces[i].clone()].iter_mut().zip(&view.owners) {
                    *owner = value as i32;
                }
                domain.update_origin(self.rows[i], view);
            }
        }
        let sample = FrameSample {
            receipt: None, alpha: self.alpha, positions, uvs, layout: self.base.layout.clone(), face_owner,
            domains, means: self.base.means.clone(),
        };
        Ok(Composed { sample, fallback: None, spliced: None, group_size: group.order.len(), adopted, edge })
    }

    fn compose(mut self, positions: Vec<Point>, uvs: Vec<Uv>, splice: bool) -> Attempt<Composed> {
        let base = self.base;
        if self.rows.len() != base.domains.len() || self.rows.iter().zip(&base.domains).any(|(row, old)| {
            row.patch_id != old.patch_id || row.domain_id != old.domain_id
        }) {
            return Err(SET_CHANGED);
        }
        let mut changed = false;
        let mut first = 0;
        for (i, old) in base.domains.iter().enumerate() {
            let end = old.loop_start + old.loop_count;
            let starts = &base.layout.face_starts;
            let last = first + starts[first..].partition_point(|&v| (v as usize) < end);
            self.faces.push(first..last);
            let row = self.rows[i];
            if row.fresh {
                if !old.wall_splits.is_empty() || old.partners.iter().any(|&p| !base.domains[p].wall_splits.is_empty()) {
                    return Err(WALL_SPLIT);
                }
                let view = row.view(self.alpha).map_err(|_| NO_VIEW)?;
                changed |= view.positions.len() != old.vertices.len() || view.uvs.len() != old.loop_count
                    || view.token != old.token || view.owners.len() != last - first;
                self.views[i] = Some(view);
            }
            first = last;
        }
        let reason = if changed {
            LAYOUT_CHANGED
        } else {
            let group = self.group(false)?;
            match self.stable(&group) {
                Ok(edge) => return self.overlay(group, edge, positions, uvs),
                Err(reason) => reason,
            }
        };
        if !splice {
            return Err(reason);
        }
        let group = self.group(true)?;
        self.splice(group, reason, positions, uvs)
    }
}

/// Inputs include fresh refusals. Untouched positions and UVs come from the model's binary64 prediction.
/// A held domain must have an exact answer, even if that answer removes it from the new frame.
#[allow(clippy::too_many_arguments)]
pub fn compose_sample(
    base: &FrameSample, fresh: &[FrameInput], alpha: f64, offset: f64, law: &Law,
    positions: Vec<Point>, uvs: Vec<Uv>, live: &[bool], splice: bool,
) -> Result<Composed, String> {
    let rows = sources(Some(base), fresh, alpha)?;
    if live.len() != base.domains.len() || positions.len() != base.positions.len() || uvs.len() != base.uvs.len() {
        return Err(UNREADABLE.into());
    }
    for row in &rows {
        if !row.fresh {
            let i = base.domains.binary_search_by(|d| (d.patch_id, d.domain_id.as_str()).cmp(&(row.patch_id, row.domain_id)))
                .map_err(|_| UNREADABLE)?;
            if !live[i] {
                return Err(HELD.into());
            }
        }
    }
    let update = Update {
        base, rows: &rows, views: (0..rows.len()).map(|_| None).collect(),
        alpha, offset, law, faces: Vec::with_capacity(rows.len()),
    };
    match update.compose(positions, uvs, splice) {
        Ok(result) => Ok(result),
        Err(reason) => {
            let sample = assemble_rows(&rows, alpha, offset, law, None).map_err(|error| format!("{reason}: {error}"))?;
            Ok(Composed { sample, fallback: Some(reason), spliced: None, group_size: 0, adopted: 0, edge: false })
        }
    }
}
