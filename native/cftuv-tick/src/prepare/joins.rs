//! Join explicit angular continuations first, then soft bends on the same host chain.
use std::collections::{BTreeMap, BTreeSet};

use cftuv_core::num::IBig;
use cftuv_core::rat::Rat;
use cftuv_prepared::{Name, StationTable};

use super::stations::{skip, BoundaryUse, Counters, Uses};
use super::{Relations, Treatment};

#[derive(Default)]
pub(super) struct Successors {
    pub next: BTreeMap<Name, Name>,
    pub previous: BTreeSet<Name>,
}

impl Successors {
    fn vacant(&self, a: &Name, b: &Name) -> bool {
        !self.next.contains_key(a) && !self.previous.contains(b)
    }
    fn insert(&mut self, a: &Name, b: &Name) {
        self.next.insert(a.clone(), b.clone());
        self.previous.insert(b.clone());
    }
}

const GAP: &str = "JOIN_CORNER_NOT_ADJACENT";

fn endpoints(usage: &BoundaryUse) -> Option<(&str, &str)> {
    let vertices = usage.vertices.as_ref()?;
    Some((vertices.first()?, vertices.last()?))
}

fn planned(table: &mut StationTable, uses: &Uses, relations: &Relations, counts: &mut Counters) -> Successors {
    let mut links = Successors::default();
    for (id, corner) in &relations.corners {
        let first = uses.get_key_value(corner.incoming.as_str());
        let second = uses.get_key_value(corner.outgoing.as_str());
        if first.is_none() && second.is_none() {
            counts.outside += usize::from(corner.treatment == Treatment::Join);
            continue;
        }
        let vertex: Name = corner.vertex.as_str().into();
        match corner.treatment {
            Treatment::FoldMiter => table.fold_miters.push(vertex.clone()),
            Treatment::ZeroMiter => table.density_zero_miters.push(vertex.clone()),
            Treatment::SharpBevel => counts.sharp += 1,
            Treatment::UnprovenBevel => counts.unproven += 1,
            Treatment::Angular | Treatment::Join | Treatment::SectionMiter => {}
        }
        if corner.treatment != Treatment::Join {
            continue;
        }
        if corner.incoming == corner.outgoing {
            skip(table, id, "JOIN_CYCLE_OF_ONE_USE");
            continue;
        }
        let (Some(a), Some(b)) = (first, second) else {
            skip(table, id, "JOIN_USE_NOT_IN_DOMAIN_LOOPS");
            continue;
        };
        let mut pair = None;
        for ((before, source), (after, target)) in [(a, b), (b, a)] {
            if let (Some((_, end)), Some((start, _))) = (endpoints(source), endpoints(target)) {
                if end == &*vertex && start == &*vertex {
                    pair = Some((before, after));
                }
            }
        }
        if let Some((before, after)) = pair.filter(|(a, b)| links.vacant(a, b)) {
            links.insert(before, after);
            table.plan_joins.push([vertex, before.clone(), after.clone()]);
        } else {
            skip(table, id, GAP);
        }
    }
    links
}

type Arm<'a> = (&'a [IBig; 2], [IBig; 2]);

fn arm<'a>(usage: &'a BoundaryUse, vertex: &str) -> Option<Arm<'a>> {
    let mut found = usage.edges.iter().filter_map(|edge| {
        match (
            edge.start_name.as_deref() == Some(vertex),
            edge.end_name.as_deref() == Some(vertex),
        ) {
            (true, false) => Some((
                &edge.start,
                [&edge.end[0] - &edge.start[0], &edge.end[1] - &edge.start[1]],
            )),
            (false, true) => Some((
                &edge.end,
                [&edge.start[0] - &edge.end[0], &edge.start[1] - &edge.end[1]],
            )),
            _ => None,
        }
    });
    let first = found.next()?;
    found.next().is_none().then_some(first)
}

fn bend(gram: &[Rat; 3], from: &BoundaryUse, to: &BoundaryUse, vertex: &str) -> Result<&'static str, &'static str> {
    let (Some((a, [x, y])), Some((b, [u, v]))) = (arm(from, vertex), arm(to, vertex)) else {
        return Err(GAP);
    };
    if a != b {
        return Err(GAP);
    }
    // Both arms point away from the corner. The exact dot must be strictly negative.
    let dot = gram[0]
        .mul(&Rat::from_int(&x * &u))
        .add(&gram[1].mul(&Rat::from_int(&x * &v + &y * &u)))
        .add(&gram[2].mul(&Rat::from_int(&y * &v)));
    if dot.signum() >= 0 {
        return Err("JOIN_BEND_BEYOND_QUARTER_TURN");
    }
    Ok(if x * v == y * u { "COLLINEAR" } else { "CONVEX" })
}

pub(super) fn successors(
    table: &mut StationTable,
    uses: &Uses,
    relations: &Relations,
    counts: &mut Counters,
) -> Successors {
    let mut links = planned(table, uses, relations, counts);
    let mut starts = BTreeMap::<&str, Vec<&Name>>::new();
    let mut ends = BTreeMap::<&str, Vec<&Name>>::new();
    for (id, usage) in uses {
        if let Some((start, end)) = endpoints(usage) {
            starts.entry(start).or_default().push(id);
            ends.entry(end).or_default().push(id);
        }
    }
    for (at, before) in ends {
        let Some(after) = starts.get(at) else { continue };
        for &a in &before {
            let first = &uses[a];
            let mut matches = after.iter().copied().filter(|&b| {
                a != b
                    && !relations
                        .reflex
                        .get(&**a)
                        .is_some_and(|neighbours| neighbours.contains(&**b))
                    && relations.shared(&first.owner, &first.chain, &uses[b].chain)
            });
            let Some(b) = matches.next() else { continue };
            if matches.next().is_some() || before.len() != 1 || !links.vacant(a, b) {
                skip(table, at, GAP);
                continue;
            }
            match bend(&table.gram, first, &uses[b], at) {
                Ok(kind) => {
                    links.insert(a, b);
                    table
                        .same_chain_joins
                        .push([at.into(), a.clone(), b.clone(), kind.into()]);
                }
                Err(reason) => skip(table, at, reason),
            }
        }
    }
    links
}
