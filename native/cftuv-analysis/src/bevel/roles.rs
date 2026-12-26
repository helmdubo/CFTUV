use super::*;

const STRONG: i32 = 16384;
const WEAK: i32 = -16384;

fn event(events: &mut Events, key: &'static str, n: usize) {
    if n != 0 {
        *events.entry(key).or_default() += n;
    }
}

// Only cross manifold edges. Hidden faces may support a profile but are never taken.
fn adjacent(mesh: &Mesh, f: usize) -> impl Iterator<Item = usize> + '_ {
    edges(&mesh.faces[f]).filter_map(move |e| mesh.other(e, f))
}
fn component(mesh: &Mesh, start: usize, available: &mut Faces) -> Faces {
    let mut queue = vec![start];
    let mut found = Faces::new();
    available.remove(&start);
    while let Some(f) = queue.pop() {
        found.insert(f);
        for g in adjacent(mesh, f) {
            if available.remove(&g) {
                queue.push(g)
            }
        }
    }
    found
}

fn rail(mesh: &Mesh, e: Edge) -> Option<Point> {
    unit(sub(mesh.coords[e.0], mesh.coords[e.1]))
}

// Walk between two supports through opposite edges of the selected quads.
// No decision about the remaining triangles follows from touching a column.
fn columns(mesh: &Mesh, region: &Faces) -> Faces {
    let mut strips = Faces::new();
    for &start in region {
        if mesh.faces[start].len() != 4 {
            continue;
        }
        for entry in edges(&mesh.faces[start]) {
            let Some(a) = mesh.other(entry, start) else {
                continue;
            };
            if region.contains(&a) {
                continue;
            }
            let mut f = start;
            let mut e = entry;
            let mut path = Vec::new();
            while let Some(exit) = opposite(&mesh.faces[f], e) {
                path.push(f);
                let Some(b) = mesh.other(exit, f) else { break };
                if region.contains(&b) {
                    if path.len() >= region.len() {
                        break;
                    }
                    f = b;
                    e = exit;
                    continue;
                }
                let (Some(na), Some(nb), Some(u), Some(v)) = (
                    unit(newell(mesh, a)),
                    unit(newell(mesh, b)),
                    rail(mesh, entry),
                    rail(mesh, exit),
                ) else {
                    break;
                };
                let axis = cross(na, nb);
                if length(axis) >= 5_f64.to_radians().sin() {
                    let axis = unit(axis).unwrap();
                    if length(cross(axis, u)).min(length(cross(axis, v)))
                        <= 20_f64.to_radians().sin()
                    {
                        strips.extend(path);
                    }
                }
                break;
            }
        }
    }
    strips
}

fn narrow(mesh: &Mesh, f: usize) -> bool {
    let lengths = edges(&mesh.faces[f]).map(|(a, b)| length(sub(mesh.coords[a], mesh.coords[b])));
    let (lo, hi) = lengths.fold((f64::INFINITY, 0_f64), |(lo, hi), v| (lo.min(v), hi.max(v)));
    lo > 0. && lo <= 0.5 * hi
}

fn turned_supports(mesh: &Mesh, supports: &Faces) -> bool {
    let mut normals = supports.iter().filter_map(|&f| unit(newell(mesh, f)));
    let Some(a) = normals.next() else {
        return false;
    };
    normals.any(|b| length(cross(a, b)) >= 5_f64.to_radians().sin())
}

// AFFECTED leaves ordinary faces at zero. ALL can be stale after a Join
// or second bevel. Require local support, never promote every zero globally.
fn marked(
    mesh: &Mesh,
    input: &Input<'_>,
    d: &mut Detection,
    seeds: Option<&Faces>,
    scope: Option<&Faces>,
) -> Faces {
    let w = input.strength;
    let mut trusted = Faces::new();
    if !w.contains(&STRONG) && !(scope.is_some() && w.contains(&WEAK)) {
        return trusted;
    }
    let mut available = (0..w.len())
        .filter(|&i| {
            !mesh.hidden[i] && matches!(w[i], 0 | WEAK) && scope.is_none_or(|sel| sel.contains(&i))
        })
        .collect::<Faces>();
    while let Some(&start) = available.first() {
        let group = component(mesh, start, &mut available);
        if seeds.is_some_and(|s| s.is_disjoint(&group)) {
            continue;
        }
        let mut supports = Faces::new();
        let weak = group.iter().any(|&i| w[i] == WEAK);
        for &i in &group {
            supports.extend(adjacent(mesh, i).filter(|&j| {
                w[j] == STRONG || (weak && scope.is_some_and(|sel| !sel.contains(&j)))
            }));
        }
        if supports.len() < 2 {
            continue;
        }
        let profile = columns(mesh, &group);
        let triangulated = group.len() > 1
            && group.iter().all(|&i| mesh.faces[i].len() == 3)
            && group.iter().any(|&i| w[i] == 0 && narrow(mesh, i))
            && turned_supports(mesh, &supports);
        // A single all-zero panel next to STRONG supports has no provenance.
        // Even on a mixed group every promoted quad needs a profile.
        if !triangulated
            && !group
                .iter()
                .any(|i| d.strip.contains(i) || (profile.contains(i) && narrow(mesh, *i)))
        {
            continue;
        }
        if group.iter().all(|&i| w[i] == WEAK) {
            continue;
        }
        for &i in &group {
            if w[i] == WEAK {
                if profile.contains(&i) && d.strip.contains(&i) {
                    event(&mut d.events, "BEVEL_STRENGTH_CONFLICT", 1);
                    continue;
                }
                d.strip.remove(&i);
                d.node.insert(i);
            } else if d.node.contains(&i) && !profile.contains(&i) {
                event(&mut d.events, "BEVEL_STRENGTH_CONFLICT", 1);
                continue;
            } else if d.strip.contains(&i)
                || triangulated
                || (profile.contains(&i) && (weak || narrow(mesh, i)))
            {
                d.node.remove(&i);
                d.strip.insert(i);
            } else {
                continue;
            }
            trusted.insert(i);
            d.ambiguous.remove(&i);
        }
    }
    trusted
}

// A miter can shorten the last quad of just one profile segment.
// A complete column between the two supports beats the local node guess
// only when its two neighbours continue the same rectangular strip.
fn recover_end_quads(mesh: &Mesh, d: &mut Detection) {
    let mut candidates = Faces::new();
    for &f in &d.node {
        if mesh.faces[f].len() != 4 || !narrow(mesh, f) {
            continue;
        }
        for e in edges(&mesh.faces[f]) {
            let Some(g) = mesh.other(e, f) else { continue };
            if !d.node.contains(&g) {
                continue;
            }
            let opposite = opposite(&mesh.faces[f], e).unwrap();
            if !mesh
                .other(opposite, f)
                .is_some_and(|h| d.strip.contains(&h))
            {
                continue;
            }
            let sides = edges(&mesh.faces[f])
                .filter(|&k| k != e && k != opposite)
                .filter_map(|k| mesh.other(k, f))
                .collect::<Vec<_>>();
            if sides.len() == 2
                && sides.iter().all(|h| !d.node.contains(h))
                && sides.iter().filter(|h| d.strip.contains(h)).count() == 1
            {
                candidates.insert(f);
            }
        }
    }
    if candidates.is_empty() {
        return;
    }
    let region = d.strip.union(&d.node).copied().collect();
    let proved = columns(mesh, &region);
    for &f in candidates.intersection(&proved) {
        d.node.remove(&f);
        d.strip.insert(f);
        event(&mut d.events, "BEVEL_STRIP_END_COLUMN", 1);
    }
}

pub(super) fn resolve(
    mesh: &Mesh,
    input: &Input<'_>,
    selected: &Faces,
    mut d: Detection,
    mode: &str,
    strip_borders: bool,
    by_seams: bool,
) -> Result<Report, &'static str> {
    let mut conflicts = Faces::new();
    if mode == "ROLES" {
        // The user's selection is the entire edit scope. Include the other
        // segments only as evidence for the interruption check, even on
        // profiles that exceed the whole-mesh search limit.
        for p in &d.profiles {
            if p.row.faces.iter().any(|f| selected.contains(f)) {
                d.strip.extend(&p.row.faces);
                conflicts.extend(p.supports.iter().filter(|f| selected.contains(f)));
            }
        }
    }
    recover_end_quads(mesh, &mut d);
    let trusted = marked(
        mesh,
        input,
        &mut d,
        (mode == "GROW").then_some(selected),
        (mode == "ROLES").then_some(selected),
    );
    if mode == "SELECT_PROFILES" && !selected.is_empty() {
        // Only an inverse-fit row may exceed the automatic width limit.
        // Add it after the global search so its width cannot recruit other
        // rows or turn a neighboring panel into a junction.
        for p in &d.profiles {
            let row = &p.row.faces;
            if row.len() < 2
                || !row.iter().any(|f| selected.contains(f))
                || p.supports.iter().any(|f| selected.contains(f))
                || row.iter().any(|f| {
                    d.strip.contains(f)
                        || d.node.contains(f)
                        || input.overrides.get(*f).is_some_and(|&role| role != 0)
                })
            {
                continue;
            }
            if p.continuous_wall {
                event(&mut d.events, "BEVEL_SELECTED_PROFILE_WALL_CONTINUES", 1);
                continue;
            }
            d.strip.extend(row);
            event(&mut d.events, "BEVEL_SELECTED_PROFILE_OVER_WIDTH", 1);
        }
    }
    let mut out = Report::default();
    if mode == "ROLES" {
        let columns = columns(mesh, selected);
        for &i in selected {
            if trusted.contains(&i) {
                continue;
            }
            if !d.node.contains(&i)
                && columns.contains(&i)
                && (narrow(mesh, i) || d.strip.contains(&i))
            {
                d.strip.insert(i);
                d.ambiguous.remove(&i);
            }
        }
    }
    let mut invalid = Faces::new();
    for (&e, faces) in &mesh.table {
        if faces.len() > 2 {
            invalid.extend(faces.iter().copied());
        }
        if mode == "ROLES"
            && faces.len() == 2
            && selected.contains(&faces[0]) != selected.contains(&faces[1])
        {
            out.boundary.push(mesh.ids[&e]);
        }
    }
    let mut included = Faces::new();
    for i in 0..mesh.faces.len() {
        let manual = input.overrides.get(i).copied().unwrap_or(0);
        if manual != 0 {
            event(&mut d.events, "BEVEL_MANUAL_ROLE", 1);
            d.strip.remove(&i);
            d.node.remove(&i);
            if manual == 1 {
                d.strip.insert(i);
            }
            if manual == 2 {
                d.node.insert(i);
            }
            d.ambiguous.remove(&i);
        }
        if mesh.hidden[i] || (mode == "ROLES" && !selected.contains(&i)) {
            continue;
        }
        if manual == 0 && conflicts.contains(&i) && !trusted.contains(&i) {
            d.strip.remove(&i);
            d.node.remove(&i);
            d.ambiguous.insert(i);
            event(&mut d.events, "BEVEL_PROFILE_CONFLICT", 1);
        }
        if invalid.contains(&i) {
            d.strip.remove(&i);
            d.node.remove(&i);
            d.ambiguous.insert(i);
            event(&mut d.events, "BEVEL_NON_MANIFOLD", 1);
        }
        if d.strip.contains(&i) || d.node.contains(&i) {
            included.insert(i);
        } else if mode == "ROLES" || d.ambiguous.contains(&i) {
            out.unresolved.push(i);
        }
    }
    if mode == "GROW" {
        let mut rest = std::mem::take(&mut included);
        for &s in selected {
            if rest.contains(&s) {
                included.extend(component(mesh, s, &mut rest));
            }
        }
        event(
            &mut d.events,
            "BEVEL_SEED_NOT_BEVEL",
            selected.difference(&included).count(),
        );
    }
    out.trusted = included.intersection(&trusted).copied().collect();
    out.strength = !included.is_empty() && out.trusted.len() == included.len();
    if !input.strength.is_empty() && !out.strength {
        event(&mut d.events, "BEVEL_STRENGTH_UNVERIFIED", 1);
    }
    for &f in &included {
        if d.node.contains(&f) {
            out.junctions.push(f)
        } else {
            out.strips.push(f)
        }
    }
    if mode == "ROLES" {
        topology::build(mesh, &mut out, selected, &mut d, by_seams);
        for (&e, faces) in &mesh.table {
            if let &[a, b] = faces.as_slice() {
                if mesh.seams.get(mesh.ids[&e]) == Some(&1)
                    && included.contains(&a)
                    && included.contains(&b)
                    && d.strip.contains(&a)
                    && d.strip.contains(&b)
                {
                    event(&mut d.events, "BEVEL_INTERNAL_SEAM_PRESERVED", 1);
                }
            }
        }
        event(
            &mut d.events,
            "BEVEL_STRIP_CHAINS",
            out.topology.chains.len(),
        );
        event(
            &mut d.events,
            "BEVEL_JUNCTIONS",
            out.topology.junctions.len(),
        );
        event(
            &mut d.events,
            "BEVEL_INTERRUPTED_STRIP",
            out.topology.interrupted.len(),
        );
    }
    out.events = d.events;
    if strip_borders {
        turns::plan(mesh, &mut out, &d.strip, &d.node)?;
    } else {
        out.boundary.sort_unstable();
    }
    Ok(out)
}
