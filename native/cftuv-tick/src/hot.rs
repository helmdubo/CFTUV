//! The base of the materializer's hot stages as rows (the TICK-1 value model, `materialize_hot` base): the inputs of the silhouette pass
//! (`apply_silhouette`) and of the source lift (`lift_source_vertices` + `settle_emitted_faces`) built from rows over a [`KeyTable`], with no
//! Python object. The reader of `cftuv-python` (`materialize_hot.rs`) turns the Python containers into these rows and calls the same
//! functions, so the product path and the tick share one law of what the port carries; an input it does not carry is [`Decline::Input`] with
//! the text the reader has always named.

use std::collections::{HashMap, HashSet};

use cftuv_canon::fxhash::FxBuild;
use cftuv_core::coverage::Point;
use cftuv_core::rat::Rat;
use cftuv_core::sqrt_sum::SqrtSum;
use cftuv_silhouette::silhouette::SilInput;
use cftuv_silhouette::source_lift::LiftInput;

use crate::keys::{Key, KeyTable};
use crate::Decline;

/// A table of exact facts `(region, key) -> point` (`facts` and the UV numerators of the silhouette input).
pub type FactTable = HashMap<(u32, Key), Point, FxBuild>;

fn input<T>(text: impl Into<String>) -> Result<T, Decline> {
    Err(Decline::Input(text.into()))
}

/// The silhouette pass's input as rows; every key is a key of the table the rows are built over.
#[derive(Clone, Debug)]
pub struct SilhouetteRows {
    /// The rings of every merged face.
    pub polygons: Vec<Vec<Vec<Key>>>,
    /// The contour keys of every merged face (the first item of every contour item).
    pub cycles: Vec<Vec<Key>>,
    /// The region of every merged face.
    pub regions: Vec<u32>,
    /// `layout.cut_pairs(frame_faces)` in any order (a pair is unordered).
    pub cut_pairs: Vec<(u32, u32)>,
    /// `positions` in its order.
    pub positions: Vec<(Key, [f64; 3])>,
    /// The chart points in their order.
    pub points: Vec<(Key, Point)>,
    pub facts: FactTable,
    /// The separate UV numerators beside the physical facts, if any.
    pub uv_facts: Option<FactTable>,
    pub freeze_geometry: bool,
    /// The `FREE` station vertices.
    pub free: Vec<Key>,
    pub lattice_alpha: Rat,
    pub uv_slide: Rat,
    pub chord_budget: Rat,
    pub reverse: bool,
}

/// The faces, their contours and their regions are one list each (`apply_silhouette` zips them).
pub fn faces_agree(polygons: usize, cycles: usize, regions: usize) -> Result<(), Decline> {
    if regions != polygons || cycles != polygons {
        return input("polygons, cycles and regions must have one length");
    }
    Ok(())
}

/// `SilhouetteInputV1` as the Rust law reads it. `mark` is the location mark of the keys (`audit.location_key`).
pub fn silhouette_input(keys: &KeyTable, mark: &str, rows: SilhouetteRows) -> Result<SilInput, Decline> {
    faces_agree(rows.polygons.len(), rows.cycles.len(), rows.regions.len())?;
    if rows.lattice_alpha.is_zero() {
        return input("lattice_alpha is zero");
    }
    let inverse_alpha = Rat::one().div(&rows.lattice_alpha).map_err(|_| Decline::Input("lattice_alpha is zero".to_owned()))?;
    let count = keys.len();
    let within = |key: Key| -> Result<usize, Decline> {
        if (key as usize) < count {
            Ok(key as usize)
        } else {
            input(format!("the key {key} is not in the table of {count} keys"))
        }
    };
    for key in rows.polygons.iter().flatten().flatten().chain(rows.cycles.iter().flatten()).chain(rows.free.iter()) {
        within(*key)?;
    }
    let mut positions = vec![None; count];
    for (key, value) in rows.positions {
        positions[within(key)?] = Some(value);
    }
    let mut points = vec![None; count];
    for (key, value) in rows.points {
        points[within(key)?] = Some(value);
    }
    // a fact table is a map: its keys are checked by the largest, so the decline names the same key whatever the order of the map
    if let Some(largest) = rows.facts.keys().chain(rows.uv_facts.iter().flat_map(|table| table.keys())).map(|(_, key)| *key).max() {
        within(largest)?;
    }
    let mut free = vec![false; count];
    for key in &rows.free {
        free[*key as usize] = true;
    }
    let cut_pairs: HashSet<(u32, u32), FxBuild> = rows.cut_pairs.iter().map(|(a, b)| (*a.min(b), *a.max(b))).collect();
    Ok(SilInput {
        rank: keys.ranks(),
        place: keys.places(mark),
        polygons: rows.polygons,
        cycles: rows.cycles,
        regions: rows.regions,
        cut_pairs,
        positions,
        points,
        facts: rows.facts,
        uv_facts: rows.uv_facts,
        freeze_geometry: rows.freeze_geometry,
        front: SqrtSum::rational(&rows.lattice_alpha),
        inverse_alpha,
        uv_slide: rows.uv_slide,
        chord_budget: rows.chord_budget,
        reverse: rows.reverse,
        free_any: !rows.free.is_empty(),
        free,
    })
}

/// The index of a vertex of a face or a triangle among the `lifted` positions of the source lift (the oracle raises `KeyError` without one).
pub fn lifted_index(key: Key, lifted: usize) -> Result<usize, Decline> {
    if (key as usize) < lifted {
        Ok(key as usize)
    } else {
        input("a vertex of a face or a triangle has no lifted position (the oracle raises KeyError)")
    }
}

/// The source lift's input as rows: the lifted positions are the first `positions.len()` keys of the table, in key order (`positions` is the
/// dict the keys were first seen in).
#[derive(Clone, Debug)]
pub struct SourceLiftRows {
    pub positions: Vec<[f64; 3]>,
    pub triangles: Vec<Vec<Key>>,
    /// The rings of every emitted face.
    pub polygons: Vec<Vec<Vec<Key>>>,
    /// `Fraction(step)`, or `None`.
    pub step: Option<Rat>,
}

/// `lift_source_vertices`'s input and the faces by lifted index. `host(index, name)` answers the host position of the source vertex `name`
/// (`src:<name><mark>`): `Ok(None)` when the host has none; its error is the caller's (the reader of `cftuv-python` reads a Python dict there).
pub fn source_lift_input<E: From<Decline>>(
    keys: &KeyTable,
    mark: &str,
    rows: SourceLiftRows,
    mut host: impl FnMut(usize, &str) -> Result<Option<[f64; 3]>, E>,
) -> Result<(LiftInput, Vec<Vec<Vec<usize>>>), E> {
    let count = rows.positions.len();
    if count > keys.len() {
        return Err(Decline::Input(format!("{count} lifted positions for {} keys", keys.len())).into());
    }
    let mut triangles = Vec::with_capacity(rows.triangles.len());
    for triangle in rows.triangles {
        triangles.push(triangle.into_iter().map(|key| lifted_index(key, count)).collect::<Result<Vec<_>, Decline>>()?);
    }
    let mut polygons = Vec::with_capacity(rows.polygons.len());
    for face in rows.polygons {
        let mut rings = Vec::with_capacity(face.len());
        for ring in face {
            rings.push(ring.into_iter().map(|key| lifted_index(key, count)).collect::<Result<Vec<_>, Decline>>()?);
        }
        polygons.push(rings);
    }
    let mut source = vec![false; count];
    let mut node = vec![false; count];
    let mut hosts = vec![None; count];
    for index in 0..count {
        let name = keys.name(index as Key)?;
        node[index] = name.starts_with("node:");
        let Some(vertex) = name.strip_prefix("src:") else { continue };
        source[index] = true;
        let vertex = if mark.is_empty() { vertex } else { vertex.strip_suffix(mark).unwrap_or(vertex) };
        hosts[index] = host(index, vertex)?;
    }
    Ok((LiftInput { positions: rows.positions, source, node, host: hosts, triangles, step: rows.step }, polygons))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn rat(numerator: i64, denominator: u64) -> Rat {
        Rat::reduced(numerator.into(), denominator.into())
    }

    fn point(x: i64, y: i64) -> Point {
        (SqrtSum::rational(&rat(x, 1)), SqrtSum::rational(&rat(y, 1)))
    }

    fn rows(table: &mut KeyTable) -> SilhouetteRows {
        let a = table.key("src:b#m").unwrap();
        let b = table.key("node:a").unwrap();
        let c = table.key("src:a").unwrap();
        SilhouetteRows {
            polygons: vec![vec![vec![a, b, c]]],
            cycles: vec![vec![a, b, c]],
            regions: vec![0],
            cut_pairs: vec![(3, 1)],
            positions: vec![(b, [1.0, 2.0, 3.0])],
            points: vec![(a, point(0, 0)), (c, point(1, 0))],
            facts: [((0, a), point(0, 0))].into_iter().collect(),
            uv_facts: None,
            freeze_geometry: false,
            free: vec![c],
            lattice_alpha: rat(1, 4),
            uv_slide: rat(0, 1),
            chord_budget: rat(1, 100),
            reverse: false,
        }
    }

    #[test]
    fn the_silhouette_input_is_built_over_the_table() {
        let mut table = KeyTable::new();
        let found = silhouette_input(&table.clone(), "", rows(&mut table)).map(|_| ());
        // built over a table without the keys: named, not a panic
        assert!(matches!(found, Err(Decline::Input(text)) if text.contains("not in the table")));
        let built = rows(&mut table);
        let input = silhouette_input(&table, "#m", built).expect("carried");
        assert_eq!(input.rank, [2, 0, 1]);
        assert_eq!(input.place, [0, 1, 2]);
        assert_eq!(input.positions, [None, Some([1.0, 2.0, 3.0]), None]);
        assert!(input.points[0].is_some() && input.points[1].is_none() && input.points[2].is_some());
        assert_eq!(input.free, [false, false, true]);
        assert!(input.free_any);
        assert!(input.cut_pairs.contains(&(1, 3)) && input.cut_pairs.len() == 1);
        assert_eq!(input.inverse_alpha, rat(4, 1));
        assert_eq!(input.front, SqrtSum::rational(&rat(1, 4)));
    }

    #[test]
    fn the_silhouette_input_names_what_it_does_not_carry() {
        let mut table = KeyTable::new();
        let mut uneven = rows(&mut table);
        uneven.regions.push(1);
        assert_eq!(silhouette_input(&table, "", uneven).err(), Some(Decline::Input("polygons, cycles and regions must have one length".into())));
        let mut zero = rows(&mut table);
        zero.lattice_alpha = rat(0, 1);
        assert_eq!(silhouette_input(&table, "", zero).err(), Some(Decline::Input("lattice_alpha is zero".into())));
        // facts outside the table: the largest key is named, whatever the order of the map
        for order in [[5, 9, 7], [9, 7, 5], [7, 5, 9]] {
            let mut outside = rows(&mut table);
            outside.facts = order.iter().enumerate().map(|(region, key)| ((region as u32, *key), point(0, 0))).collect();
            assert_eq!(silhouette_input(&table, "", outside).err(), Some(Decline::Input("the key 9 is not in the table of 3 keys".into())));
        }
    }

    #[test]
    fn the_source_lift_input_reads_hosts_by_vertex_name() {
        let mut table = KeyTable::new();
        let a = table.key("src:7#m").unwrap();
        let b = table.key("node:1").unwrap();
        let c = table.key("src:8").unwrap();
        let d = table.key("clip:x").unwrap();
        let lifted = SourceLiftRows { positions: vec![[0.0; 3]; 3], triangles: vec![vec![a, b, c]], polygons: vec![vec![vec![c, b, a]]], step: None };
        let mut asked = Vec::new();
        let (input, polygons) = source_lift_input::<Decline>(&table, "#m", lifted.clone(), |index, name| {
            asked.push((index, name.to_owned()));
            Ok((name == "7").then_some([1.0, 1.0, 1.0]))
        })
        .expect("carried");
        assert_eq!(asked, [(0, "7".to_owned()), (2, "8".to_owned())]);
        assert_eq!(input.source, [true, false, true]);
        assert_eq!(input.node, [false, true, false]);
        assert_eq!(input.host, [Some([1.0; 3]), None, None]);
        assert_eq!(input.triangles, [vec![0, 1, 2]]);
        assert_eq!(polygons, [vec![vec![2, 1, 0]]]);
        // a vertex past the lifted positions: the oracle raises KeyError, the port names it
        let mut past = lifted;
        past.triangles = vec![vec![a, b, d]];
        let refused = source_lift_input::<Decline>(&table, "#m", past, |_, _| Ok(None)).err();
        assert_eq!(refused, Some(Decline::Input("a vertex of a face or a triangle has no lifted position (the oracle raises KeyError)".into())));
    }
}
