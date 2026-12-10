//! `parametric._fact_slopes_of(...)` with `_fact_floats` of its answer as rows (the TICK-1 value model, slice B3c, FACT_SLOPES_ROWS_V1): the slopes
//! `(s, r)` of the facts before the cut, by the formulas of the faces (`run`, fan, line), checked at a rung and between equal answers, and their
//! binary64s. The roots of the lines (`transverse_root`, the only effect of `_fact_slopes`) are the reference's, computed before the call
//! (`_fact_roots`), so this is a pure function over a [`KeyTable`]'s keys with no Python object. The reader of `cftuv-python` (`fact_slopes.rs`)
//! turns the Python containers into [`FactRows`], calls [`fact_slopes`] and rebuilds the reference's objects from [`FactSlopes`].
//!
//! The answer keeps what the reference shares: a station is computed once per `(run id, key)` and a transverse once per `(line, key)` (the line
//! numbered by IDENTITY at the edge: a copy of a line is another formula, as in the reference); every slot that reads one names the same index.

use std::collections::{HashMap, HashSet};

use cftuv_canon::fxhash::FxBuild;
use cftuv_clip::numeric::ENCLOSURE_BITS;
use cftuv_core::products::ProductMemo;
use cftuv_core::pyfloat::ratio_to_f64;
use cftuv_core::rat::Rat;
use cftuv_core::sqrt_sum::SqrtSum;

use crate::keys::Key;
use crate::Decline;

/// One frame face: its region, fan flag, run (`run_id`: the formula's number by run id; `run`: the index of its values by identity), line (index by
/// identity) and root (index by `line.q`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FactFace {
    pub region: u32,
    pub fan: bool,
    pub run_id: u32,
    pub run: u32,
    pub line: u32,
    pub root: u32,
}

/// Everything `_fact_slopes_of` reads.
#[derive(Clone, Debug, Default)]
pub struct FactRows {
    pub faces: Vec<FactFace>,
    /// The keys of every face's cycle, parallel to `faces`.
    pub cycles: Vec<Vec<Key>>,
    /// `(covector x, covector y, inverse length)` of every run.
    pub runs: Vec<(Rat, Rat, SqrtSum)>,
    /// `(a, b)` of every line.
    pub lines: Vec<(Rat, Rat)>,
    pub roots: Vec<SqrtSum>,
    /// `key_slope.get(key)` by key (`None`: no slope); every key of a cycle has an entry.
    pub key_slope: Vec<Option<(SqrtSum, SqrtSum)>>,
    /// The JOIN rungs `(region, key)`.
    pub rungs: HashSet<(u32, Key), FxBuild>,
}

/// `s` of a pair: the module's zero (a fan) or a computed station.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Station {
    Zero,
    At(usize),
}

/// One answer of a slot: `_ZERO_PAIR` (no slope) or `(station, transverse)`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Pair {
    ZeroPair,
    Computed(Station, usize),
}

/// The answer of a slot: its first pair; at a rung the station is the module's zero (`(_ZERO, r)`, a fresh tuple).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FactSlope {
    pub slot: (u32, Key),
    pub pair: Pair,
    pub rung: bool,
}

/// `_fact_slopes_of`'s answer: the slots in the reference's order and the values they share.
#[derive(Clone, Debug)]
pub struct FactSlopes {
    pub slopes: Vec<FactSlope>,
    pub stations: Vec<SqrtSum>,
    pub transverses: Vec<SqrtSum>,
    /// The module's `_ZERO` (a fan's station, the value of `_ZERO_PAIR`).
    zero: SqrtSum,
}

/// The kind of a refusal (`parametric._IDENTITY_TEXTS`).
pub const RUNG_R_DIFFERS: u8 = 0;
pub const RUNG_STATION_SUM_MOVES: u8 = 1;
pub const EQUAL_ANSWERS_DIFFER: u8 = 2;

/// `ParametricRefusal(PARAM_IDENTITY_AT_POINT, ...)` of the first slot the reference refuses.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Refusal {
    pub kind: u8,
    pub slot: (u32, Key),
}

fn input<T>(text: impl Into<String>) -> Result<T, Decline> {
    Err(Decline::Input(text.into()))
}

/// `_float(value)`: zero for no terms, else the midpoint of the enclosure as a correctly rounded `int / int`.
pub fn binary64(value: &SqrtSum) -> Result<f64, Decline> {
    if value.is_zero() {
        return Ok(0.0);
    }
    let (low, high, denominator) = value.enclosure_parts(ENCLOSURE_BITS);
    ratio_to_f64(&(low + high), &(denominator << 1usize)).map_err(|_| Decline::Input("a slope without a binary64 (OverflowError in the reference)".to_owned()))
}

/// `a == b` of two `SqrtSumV1`: the same terms by value (an `int` coefficient equals the same `Fraction`).
pub fn same(a: &SqrtSum, b: &SqrtSum) -> bool {
    let (left, right) = (a.terms(), b.terms());
    left.len() == right.len() && left.iter().zip(right).all(|(x, y)| x.radicand == y.radicand && x.coef.value() == y.coef.value())
}

/// `a == b` of two `(s, r)` pairs of `SqrtSumV1` (a fact, a chart point, a slope), each entry by value as the oracle's tuple comparison reads them.
pub fn same_pair(a: &(SqrtSum, SqrtSum), b: &(SqrtSum, SqrtSum)) -> bool {
    same(&a.0, &b.0) && same(&a.1, &b.1)
}

impl FactSlopes {
    fn station(&self, station: Station) -> &SqrtSum {
        match station {
            Station::Zero => &self.zero,
            Station::At(index) => &self.stations[index],
        }
    }

    fn pair_values(&self, pair: Pair) -> (&SqrtSum, &SqrtSum) {
        match pair {
            Pair::ZeroPair => (&self.zero, &self.zero),
            Pair::Computed(station, transverse) => (self.station(station), &self.transverses[transverse]),
        }
    }

    /// `found[slot]` of the `index`-th slot as values: `(s, r)` (`s` is zero at a rung).
    pub fn value(&self, index: usize) -> (SqrtSum, SqrtSum) {
        let slope = &self.slopes[index];
        let (s, r) = self.pair_values(slope.pair);
        (if slope.rung { SqrtSum::zero() } else { s.clone() }, r.clone())
    }

    /// `_fact_floats(found)` in slot order: the binary64 of every value a slot holds, each shared value converted once. Only the values the answer
    /// holds are converted (a rung's station is not), so a value without a binary64 that the answer does not hold is no decline, as in the reference.
    pub fn floats(&self) -> Result<Vec<(f64, f64)>, Decline> {
        let mut stations: Vec<Option<f64>> = vec![None; self.stations.len()];
        let mut transverses: Vec<Option<f64>> = vec![None; self.transverses.len()];
        let mut found = Vec::with_capacity(self.slopes.len());
        for slope in &self.slopes {
            let (station, transverse) = match slope.pair {
                Pair::ZeroPair => {
                    found.push((0.0, 0.0));
                    continue;
                }
                Pair::Computed(station, transverse) => (station, transverse),
            };
            let s = match (station, slope.rung) {
                (Station::At(index), false) => match stations[index] {
                    Some(value) => value,
                    None => *stations[index].insert(binary64(&self.stations[index])?),
                },
                _ => 0.0,
            };
            let r = match transverses[transverse] {
                Some(value) => value,
                None => *transverses[transverse].insert(binary64(&self.transverses[transverse])?),
            };
            found.push((s, r));
        }
        Ok(found)
    }
}

/// `_fact_slopes_of(frame_faces, cycles, layout, key_slope, rungs, roots)`: the answer, the reference's refusal, or an input the rows do not carry.
pub fn fact_slopes(rows: &FactRows) -> Result<Result<FactSlopes, Refusal>, Decline> {
    let faces = rows.faces.len();
    if rows.cycles.len() != faces {
        return input("the frame faces and their cycles are not parallel");
    }
    if rows.faces.iter().any(|face| face.run as usize >= rows.runs.len() || face.line as usize >= rows.lines.len() || face.root as usize >= rows.roots.len()) {
        return input("a face names a run, line or root that is not there");
    }
    if rows.cycles.iter().flatten().any(|key| *key as usize >= rows.key_slope.len()) {
        return input("a vertex key of a cycle has no entry in the key slopes");
    }
    let mut slot_of: HashMap<(u32, Key), usize, FxBuild> = HashMap::default();
    let mut slots: Vec<(u32, Key)> = Vec::new();
    let mut given: Vec<Vec<((u32, bool, u32), Pair)>> = Vec::new();
    let mut station_of: HashMap<(u32, Key), usize, FxBuild> = HashMap::default();
    let mut transverse_of: HashMap<(u32, Key), usize, FxBuild> = HashMap::default();
    let mut answer = FactSlopes { slopes: Vec::new(), stations: Vec::new(), transverses: Vec::new(), zero: SqrtSum::zero() };
    let mut memo = ProductMemo::default();
    for (face, cycle) in rows.faces.iter().zip(&rows.cycles) {
        let formula = (face.run_id, face.fan, face.line);
        for &key in cycle {
            let slot = (face.region, key);
            let index = *slot_of.entry(slot).or_insert_with(|| {
                slots.push(slot);
                given.push(Vec::new());
                slots.len() - 1
            });
            if given[index].iter().any(|(seen, _)| *seen == formula) {
                continue;
            }
            let Some((x1, y1)) = &rows.key_slope[key as usize] else {
                given[index].push((formula, Pair::ZeroPair));
                continue;
            };
            let station = if face.fan {
                Station::Zero
            } else {
                let at = match station_of.get(&(face.run_id, key)) {
                    Some(at) => *at,
                    None => {
                        let (cx, cy, inverse) = &rows.runs[face.run as usize];
                        answer.stations.push(x1.scaled(cx).add(&y1.scaled(cy)).mul(inverse, &mut memo));
                        station_of.insert((face.run_id, key), answer.stations.len() - 1);
                        answer.stations.len() - 1
                    }
                };
                Station::At(at)
            };
            let transverse = match transverse_of.get(&(face.line, key)) {
                Some(at) => *at,
                None => {
                    let (a, b) = &rows.lines[face.line as usize];
                    answer.transverses.push(x1.scaled(a).add(&y1.scaled(b)).mul(&rows.roots[face.root as usize], &mut memo));
                    transverse_of.insert((face.line, key), answer.transverses.len() - 1);
                    answer.transverses.len() - 1
                }
            };
            given[index].push((formula, Pair::Computed(station, transverse)));
        }
    }
    answer.slopes.reserve(slots.len());
    for (index, slot) in slots.iter().enumerate() {
        let answers = &given[index];
        let first = answers[0].1;
        if rows.rungs.contains(slot) {
            // a JOIN rung: the station is a constant of the table; `r` is shared by both answers; the two runs stand on either side of the bisector
            let r = answer.pair_values(first).1;
            if answers.iter().any(|(_, item)| !same(answer.pair_values(*item).1, r)) {
                return Ok(Err(Refusal { kind: RUNG_R_DIFFERS, slot: *slot }));
            }
            if answers.len() == 2 && !answer.pair_values(first).0.add(answer.pair_values(answers[1].1).0).is_zero() {
                return Ok(Err(Refusal { kind: RUNG_STATION_SUM_MOVES, slot: *slot }));
            }
            answer.slopes.push(FactSlope { slot: *slot, pair: first, rung: true });
            continue;
        }
        let (s, r) = answer.pair_values(first);
        if answers[1..].iter().any(|(_, item)| {
            let (s2, r2) = answer.pair_values(*item);
            !(same(s2, s) && same(r2, r))
        }) {
            return Ok(Err(Refusal { kind: EQUAL_ANSWERS_DIFFER, slot: *slot }));
        }
        answer.slopes.push(FactSlope { slot: *slot, pair: first, rung: false });
    }
    Ok(Ok(answer))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn rat(numerator: i64, denominator: u64) -> Rat {
        Rat::reduced(numerator.into(), denominator.into())
    }

    fn value(numerator: i64, denominator: u64) -> SqrtSum {
        SqrtSum::rational(&rat(numerator, denominator))
    }

    /// Two faces of one region over keys 0..3: a run face (run id 0, line 0) and a fan face (run id 1, line 1); key 2 has no slope.
    fn rows() -> FactRows {
        FactRows {
            faces: vec![
                FactFace { region: 5, fan: false, run_id: 0, run: 0, line: 0, root: 0 },
                FactFace { region: 5, fan: true, run_id: 1, run: 1, line: 1, root: 0 },
            ],
            cycles: vec![vec![0, 1, 2], vec![1, 3]],
            runs: vec![(rat(1, 1), rat(0, 1), value(1, 2)), (rat(0, 1), rat(1, 1), value(1, 1))],
            lines: vec![(rat(0, 1), rat(1, 1)), (rat(0, 1), rat(1, 1))],
            roots: vec![value(2, 1)],
            key_slope: vec![Some((value(1, 1), value(3, 1))), Some((value(0, 1), value(1, 1))), None, Some((value(1, 1), value(1, 1)))],
            rungs: HashSet::default(),
        }
    }

    #[test]
    fn stations_and_transverses_are_computed_once_and_shared() {
        let found = fact_slopes(&rows()).expect("carried").expect("answered");
        let slots: Vec<_> = found.slopes.iter().map(|slope| slope.slot).collect();
        assert_eq!(slots, [(5, 0), (5, 1), (5, 2), (5, 3)]);
        // key 0: s = (1*1 + 3*0) * 1/2, r = (1*0 + 3*1) * 2
        assert_eq!(found.value(0), (value(1, 2), value(6, 1)));
        // key 2: no slope
        assert_eq!(found.slopes[2].pair, Pair::ZeroPair);
        // key 1 is on both faces: the run face's answer (s = 0, r = 2) and the fan's (the zero, r = 2) are equal; the first one is kept
        assert_eq!(found.slopes[1].pair, Pair::Computed(Station::At(1), 1));
        assert_eq!(found.value(1), (SqrtSum::zero(), value(2, 1)));
        // key 3: the fan, s is the zero
        assert_eq!(found.slopes[3].pair, Pair::Computed(Station::Zero, 3));
        assert_eq!(found.floats().expect("floats")[0], (0.5, 6.0));
    }

    #[test]
    fn equal_answers_with_different_slopes_are_refused() {
        let mut moved = rows();
        moved.lines[1] = (rat(1, 1), rat(0, 1));
        // key 1 now answers r = 2 on the run face and r = 0 on the fan face
        assert_eq!(fact_slopes(&moved).expect("carried").err(), Some(Refusal { kind: EQUAL_ANSWERS_DIFFER, slot: (5, 1) }));
    }

    #[test]
    fn a_rung_keeps_r_and_a_zero_station_and_refuses_by_its_texts() {
        let mut rung = rows();
        rung.rungs.insert((5, 1));
        let found = fact_slopes(&rung).expect("carried").expect("answered");
        assert!(found.slopes[1].rung);
        assert_eq!(found.value(1), (SqrtSum::zero(), value(2, 1)));
        assert_eq!(found.floats().expect("floats")[1], (0.0, 2.0));
        // a rung whose two answers have different r
        let mut differs = rung;
        differs.lines[1] = (rat(1, 1), rat(0, 1));
        assert_eq!(fact_slopes(&differs).expect("carried").err(), Some(Refusal { kind: RUNG_R_DIFFERS, slot: (5, 1) }));
        // a rung of two run faces with one station (a copy of the line is another formula): the station sum 2 s = 1 moves
        let mut sum = rows();
        sum.rungs.insert((5, 0));
        sum.faces.push(FactFace { region: 5, fan: false, run_id: 0, run: 0, line: 2, root: 0 });
        sum.cycles.push(vec![0]);
        sum.lines.push(sum.lines[0].clone());
        assert_eq!(fact_slopes(&sum).expect("carried").err(), Some(Refusal { kind: RUNG_STATION_SUM_MOVES, slot: (5, 0) }));
    }

    #[test]
    fn an_input_the_rows_do_not_carry_is_named() {
        let mut uneven = rows();
        uneven.cycles.pop();
        assert_eq!(fact_slopes(&uneven).err(), Some(Decline::Input("the frame faces and their cycles are not parallel".into())));
        let mut missing = rows();
        missing.faces[0].root = 3;
        assert_eq!(fact_slopes(&missing).err(), Some(Decline::Input("a face names a run, line or root that is not there".into())));
        let mut short = rows();
        short.key_slope.pop();
        assert_eq!(fact_slopes(&short).err(), Some(Decline::Input("a vertex key of a cycle has no entry in the key slopes".into())));
    }
}
