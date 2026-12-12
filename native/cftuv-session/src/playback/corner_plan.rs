//! Build a deterministic breadth-first alignment plan for the two wings of a corner mark.
use std::collections::BTreeMap;

#[derive(Debug, Default, PartialEq, Eq)]
pub struct Plan {
    pub groups: Vec<i64>,
    pub loop_slot_group: Vec<i64>,
    pub seam_loops: Vec<i64>,
    pub seam_slot: Vec<i64>,
    pub slot_group: Vec<i64>,
    pub slot_vertex: Vec<i64>,
    pub colour: Vec<i64>,
    pub component: Vec<i64>,
    /// Parent groups, children, parent slots, child slots and the edge index of each slot pair.
    pub levels: Vec<[Vec<i64>; 5]>,
    pub pairs: usize,
    pub unpaired: usize,
    pub not_two_sided: usize,
}

pub fn plan(vertices: &[i64], groups: &[i64], seam: &[u8]) -> Result<Plan, String> {
    if vertices.len() != groups.len() || groups.len() != seam.len() {
        return Err("INPUT:CORNER_PLAN_COLUMNS".into());
    }
    if vertices.iter().any(|&v| v < 0) || seam.iter().any(|&flag| flag > 1) {
        return Err("INPUT:CORNER_PLAN_LOOP".into());
    }
    let mut out = Plan {
        groups: groups.to_vec(),
        ..Plan::default()
    };
    out.groups.sort_unstable();
    out.groups.dedup();
    let count = out.groups.len();
    out.colour = vec![-1; count];
    out.component = vec![-1; count];
    let mut slots = BTreeMap::new();
    for (i, &group) in groups.iter().enumerate() {
        let g = out.groups.partition_point(|&id| id < group) as i64;
        out.loop_slot_group.push(g);
        if seam[i] != 0 {
            out.seam_loops.push(i as i64);
            slots.insert((g, vertices[i]), 0);
        }
    }

    // Slots are unique (group, vertex) pairs. Repeated loops at a tip only count once.
    let mut by_vertex = BTreeMap::<i64, Vec<usize>>::new();
    let mut sizes = vec![0; count];
    for (i, (&(g, vertex), index)) in slots.iter_mut().enumerate() {
        *index = i as i64;
        out.slot_group.push(g);
        out.slot_vertex.push(vertex);
        sizes[g as usize] += 1;
        by_vertex.entry(vertex).or_default().push(i);
    }
    for &i in &out.seam_loops {
        let key = (out.loop_slot_group[i as usize], vertices[i as usize]);
        out.seam_slot.push(slots[&key]);
    }
    drop(slots);

    // Both the shared vertices of each pair and the neighbours of each group
    // must be visited in ascending order for reproducible alignment offsets.
    let mut shared = BTreeMap::<(usize, usize), Vec<(i64, i64)>>::new();
    for mut members in by_vertex.into_values() {
        members.retain(|&s| sizes[out.slot_group[s] as usize] >= 2);
        for (i, &a) in members.iter().enumerate() {
            for &b in &members[i + 1..] {
                let pair = (out.slot_group[a] as usize, out.slot_group[b] as usize);
                shared.entry(pair).or_default().push((a as i64, b as i64));
            }
        }
    }
    let mut neighbours = vec![Vec::new(); count];
    for (&(a, b), pairs) in &shared {
        if pairs.len() >= 2 {
            neighbours[a].push((b, pairs));
            neighbours[b].push((a, pairs));
        }
    }
    for root in 0..count {
        if sizes[root] == 0 || out.colour[root] != -1 {
            continue;
        }
        out.colour[root] = 0;
        out.component[root] = root as i64;
        if neighbours[root].is_empty() {
            out.unpaired += 1;
            continue;
        }
        let mut frontier = vec![root];
        let mut depth = 0;
        while !frontier.is_empty() {
            let mut following = Vec::new();
            for group in frontier {
                for &(other, slots) in &neighbours[group] {
                    if out.colour[other] != -1 {
                        if out.colour[other] == out.colour[group] && group < other {
                            out.not_two_sided += 1;
                        }
                        continue;
                    }
                    out.colour[other] = 1 - out.colour[group];
                    out.component[other] = root as i64;
                    following.push(other);
                    out.pairs += 1;
                    if depth == out.levels.len() {
                        out.levels.push(Default::default());
                    }
                    let [parents, children, mine, theirs, edges] = &mut out.levels[depth];
                    let edge = parents.len() as i64;
                    parents.push(group as i64);
                    children.push(other as i64);
                    for &(a, b) in slots {
                        let (u, v) = if group < other { (a, b) } else { (b, a) };
                        mine.push(u);
                        theirs.push(v);
                        edges.push(edge);
                    }
                }
            }
            frontier = following;
            depth += 1;
        }
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_single_shared_vertex_is_not_a_pair_and_non_seam_groups_have_no_colour() {
        let p = plan(&[3, 2, 2, 1, 2, 3, 8], &[8, 8, 8, -1, -1, -1, 9], &[1, 1, 1, 1, 1, 0, 0]).unwrap();
        assert_eq!(p.groups, [-1, 8, 9]);
        assert_eq!(p.loop_slot_group, [1, 1, 1, 0, 0, 0, 2]);
        assert_eq!(p.seam_loops, [0, 1, 2, 3, 4]);
        assert_eq!(p.seam_slot, [3, 2, 2, 0, 1]);
        assert_eq!(p.slot_group, [0, 0, 1, 1]);
        assert_eq!(p.slot_vertex, [1, 2, 2, 3]);
        assert_eq!(p.colour, [0, 0, -1]);
        assert_eq!(p.component, [0, 1, -1]);
        assert_eq!((p.pairs, p.unpaired, p.not_two_sided), (0, 2, 0));
        assert!(p.levels.is_empty());
    }

    #[test]
    fn levels_preserve_component_order_and_reverse_descending_pairs() {
        // 0 -> 2 -> 1, plus the independent 3 -> 4. Both start at depth zero.
        let vertices = [2, 1, 3, 4, 1, 2, 3, 4, 4, 5, 5, 4];
        let groups = [0, 0, 1, 1, 2, 2, 2, 2, 3, 3, 4, 4];
        let p = plan(&vertices, &groups, &[1; 12]).unwrap();
        assert_eq!(p.colour, [0, 0, 1, 0, 1]);
        assert_eq!(p.component, [0, 0, 0, 3, 3]);
        assert_eq!((p.pairs, p.unpaired, p.not_two_sided), (3, 0, 0));
        assert_eq!(
            p.levels,
            vec![
                [vec![0, 3], vec![2, 4], vec![0, 1, 8, 9], vec![4, 5, 10, 11], vec![0, 0, 1, 1]],
                [vec![2], vec![1], vec![6, 7], vec![2, 3], vec![0, 0]],
            ]
        );
    }

    #[test]
    fn odd_cycle_names_one_colour_conflict_and_uses_sorted_neighbours() {
        let p = plan(&[1, 0, 0, 1, 1, 0], &[5, 5, 4, 4, 3, 3], &[1; 6]).unwrap();
        assert_eq!((p.pairs, p.unpaired, p.not_two_sided), (2, 0, 1));
        assert_eq!(p.colour, [0, 1, 1]);
        assert_eq!(
            p.levels[0],
            [vec![0, 0], vec![1, 2], vec![0, 1, 0, 1], vec![2, 3, 4, 5], vec![0, 0, 1, 1]]
        );
    }

    #[test]
    fn accepts_empty_input_and_rejects_invalid_columns() {
        assert_eq!(plan(&[], &[], &[]).unwrap(), Plan::default());
        assert!(plan(&[0], &[], &[1]).is_err());
        assert!(plan(&[-1], &[1], &[1]).is_err());
        assert!(plan(&[0], &[1], &[2]).is_err());
    }
}
