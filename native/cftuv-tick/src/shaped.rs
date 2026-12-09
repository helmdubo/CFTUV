//! SHAPED_TAIL_CORE_V1 (TICK-1 slice B3f): the tail of `domain._assemble` under `SILHOUETTE_TOPOLOGY_V1` and `UV_DIRECT_STRIP_V1`
//! (`domain._staged_tail`) as a pyo3-free core: the silhouette pass (`_shaped`), `map_straight_uv` on the faces it leaves (`crate::straight_uv`), the
//! frozen pass that samples that UV on them (`_uniform_shaped`) and the rows of `assemble_batch` (`crate::assemble::collect`).
//!
//! The exact work runs on an [`ExactCtx`] the caller owns: the pyo3 edge (`cftuv-python/src/shaped_tail.rs`) hands the session's memory and the budget of
//! its call, the tick a memory of its own and the inner budget its MATERIALIZE budget gives the tail ([`TailBudget`]). The two passes run on the budgets
//! the staged path would give them ([`pass_budget`], [`frozen_budget`]); the caller settles their articles in the order of the staged path.
//!
//! What only the caller has comes through [`TailEdge`]: the tables of the UV law the pass does not hold (the lattice positions and the runs) and what it
//! keeps of the law's answer (the edge: the reference's dicts). The lifted positions come through [`Positions`] in the order of their dict; the rows name
//! only the keys the pass left (a position of a dissolved key is never read).
//!
//! A decline is `Decline::Input` with the text the fused tail has always named (a violation of the law included: the staged path raises the oracle's
//! refusal), and the staged path answers on the same state.

use std::collections::HashMap;
use std::time::Instant;

use cftuv_canon::budget::WorkBudget;
use cftuv_canon::fxhash::FxBuild;
use cftuv_core::exact::ExactCtx;
use cftuv_core::num::IBig;
use cftuv_silhouette::silhouette::{apply_silhouette, SilError, SilInput, SilOutput, CONTINUOUS_INTERFACE_EDGES};

use crate::assemble::{chains_of, collect, Assembly, BatchRows, Chains, FactMap, Frame, Mesh, Positions};
use crate::keys::{Key, KeyTable};
use crate::straight_uv::{straight, Frame as FaceRows, Knobs, Resident, Scale, Straight, StraightTables, UvCounters};
use crate::Decline;

/// The six articles of a budget (`spent_by_article`).
pub type Articles = [u64; 6];

fn refuse<T, E: From<Decline>>(text: impl Into<String>) -> Result<T, E> {
    Err(Decline::Input(text.into()).into())
}

/// What only the caller of the tail has.
pub trait TailEdge {
    type Error: From<Decline>;
    /// The tables `map_straight_uv` reads.
    type Tables<'t>: StraightTables<Error = Self::Error>
    where
        Self: 't;
    /// What the caller keeps of the law's answer.
    type Captured;
    /// The tables of the UV law over the pass's own: `pass` holds its chart points, its facts and the keys it dissolved (no lattice position, no run).
    fn tables<'t>(&'t self, pass: Resident<'t>) -> Self::Tables<'t>;
    /// The law has answered (before the frozen pass reads its numerators): the tables it read and its answer.
    fn straightened(&self, tables: Self::Tables<'_>, found: &Straight) -> Result<Self::Captured, Self::Error>;
}

/// The tail's input besides the tables: the pass's `SilhouetteInputV1` (read as for `apply_silhouette`), what `assemble_batch` reads of the frame faces,
/// the vertex contours and the order of the facts, and what `map_straight_uv` reads of the frame faces.
pub struct TailInput<'r> {
    pub source: SilInput,
    pub frames: Vec<Frame>,
    pub vertex_cycles: Option<Vec<Vec<Key>>>,
    /// The facts `(region, key)` in the order of their dict (the station facts of the records).
    pub fact_order: Vec<(u32, Key)>,
    pub faces: FaceRows<'r>,
    pub canonical: &'r [Vec<Vec<Key>>],
    pub knobs: Knobs,
    pub scale: &'r Scale,
    pub scale_int: &'r IBig,
    /// The copy mark of a cut vertex (`audit.CUT_RIGHT_COPY_MARK`).
    pub mark: &'r str,
    pub capture_mesh: bool,
}

/// What the tail answers: the rows of the batch (and the mesh of the view when captured), the keys the pass dissolved, what the caller kept of the UV
/// law, the law's counters, the counters and the note `_uniform_shaped` leaves on the shaped mesh, the articles and kinds of the two passes, the
/// nanoseconds of the pass, the law, the frozen pass and the rows.
pub struct Shaped<C> {
    pub rows: BatchRows,
    pub mesh: Option<Mesh>,
    pub gone: Vec<bool>,
    pub captured: C,
    pub uv_counters: UvCounters,
    pub counters: Vec<(&'static str, u64)>,
    pub note: String,
    pub articles: [Articles; 2],
    pub kinds: (u8, u8),
    pub nanos: [u64; 4],
}

fn nanos(since: Instant) -> u64 {
    u64::try_from(since.elapsed().as_nanos()).unwrap_or(u64::MAX)
}

/// The budget the pass runs on, made from the caller's `(cap, articles)`: bounded by the cap, or unlimited, with the articles set.
pub fn pass_budget(cap: Option<u64>, given: Articles) -> WorkBudget {
    let mut budget = cap.map_or_else(WorkBudget::unlimited, WorkBudget::bounded);
    budget.set_articles(given);
    budget
}

/// The budget the frozen pass runs on: the cap left after the pass's price is replayed (a bounded call), or the articles the pass settled (an
/// unbounded one); a pass that did not run (`kind` not 0) settled nothing.
pub fn frozen_budget(cap: Option<u64>, given: Articles, kind: u8, first: Articles) -> WorkBudget {
    match cap {
        Some(cap) => WorkBudget::bounded(if kind == 0 { cap.saturating_sub(first.iter().sum()) } else { cap }),
        None => {
            let mut budget = WorkBudget::unlimited();
            budget.set_articles(if kind == 0 { first } else { given });
            budget
        }
    }
}

/// The tail's budget made from a MATERIALIZE budget, as the shim makes it (`materialize_hot_op.shaped_tail`): a bounded budget gives its remaining cap
/// and replays the price of each pass that ran; an unbounded one gives its articles and takes back the articles each pass that ran settled.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct TailBudget {
    pub cap: Option<u64>,
    pub given: Articles,
}

impl TailBudget {
    pub fn of(budget: &WorkBudget) -> TailBudget {
        match budget.remaining() {
            Some(remaining) => TailBudget { cap: Some(u64::try_from(remaining.max(0)).unwrap_or(u64::MAX)), given: [0; 6] },
            None => TailBudget { cap: None, given: budget.articles() },
        }
    }

    /// The articles of the passes that ran, into `budget`, in their order.
    pub fn settle(&self, budget: &mut WorkBudget, kinds: (u8, u8), articles: [Articles; 2]) {
        for (kind, spent) in [(kinds.0, articles[0]), (kinds.1, articles[1])] {
            if kind != 0 {
                continue;
            }
            if self.cap.is_some() {
                // a pass that ran fits the cap it ran under (the shim's replay is not checked either)
                budget.replay(spent);
            } else {
                budget.set_articles(spent);
            }
        }
    }
}

fn pass_failed(error: SilError) -> Decline {
    Decline::Input(match error {
        SilError::Exhausted => "an exhaustion outside the pass".to_owned(),
        SilError::HalfEdgeShared(..) => "HALF_EDGE_SHARED_IN_ONE_DIRECTION: the oracle names it".to_owned(),
        SilError::Unsupported(text) => text.to_string(),
    })
}

/// One silhouette pass on `ctx`; a violation of the law is declined (the staged path raises the oracle's refusal).
fn pass<E: From<Decline>>(ctx: &mut ExactCtx<'_>, source: &SilInput, which: &str) -> Result<(SilOutput, Articles), E> {
    let out = apply_silhouette(ctx, source).map_err(|error| E::from(pass_failed(error)))?;
    if !out.problems.is_empty() {
        return refuse(format!("the {which} violates the law ({}): the staged path raises the oracle's refusal", out.problems.join(",")));
    }
    Ok((out, ctx.budget.articles()))
}

/// The lifted positions of the keys the pass left, in the order of the caller's.
struct KeptPositions<'p, P> {
    inner: &'p mut P,
    at: Vec<usize>,
}

impl<P: Positions> Positions for KeptPositions<'_, P> {
    type Error = P::Error;

    fn len(&self) -> usize {
        self.at.len()
    }

    fn key(&self, at: usize) -> Key {
        self.inner.key(self.at[at])
    }

    fn read(&mut self, at: usize) -> Result<([f64; 3], bool), P::Error> {
        self.inner.read(self.at[at])
    }
}

fn is_gone(gone: &[bool], key: Key) -> bool {
    gone.get(key as usize).copied().unwrap_or(false)
}

/// The tail (see the module note): `ctx.budget` is set to the pass's budget made from `budget`, then to the frozen pass's.
pub fn tail<E: TailEdge, P: Positions<Error = E::Error>>(
    ctx: &mut ExactCtx<'_>,
    table: &KeyTable,
    edge: &E,
    positions: &mut P,
    source: TailInput<'_>,
    (cap, given): (Option<u64>, Articles),
) -> Result<Shaped<E::Captured>, E::Error> {
    let TailInput { source: mut input, frames, vertex_cycles, fact_order, faces, canonical, knobs, scale, scale_int, mark, capture_mesh } = source;

    // the pass (`_shaped`)
    let started = Instant::now();
    *ctx.budget = pass_budget(cap, given);
    let (first, articles_first) = pass::<E::Error>(ctx, &input, "silhouette pass")?;
    let pass_ns = nanos(started);
    let mut gone = vec![false; table.len()];
    let mut merged: HashMap<(u32, Vec<Key>), Vec<usize>, FxBuild> = HashMap::default();
    let polygons = if first.kind == 0 {
        for key in &first.gone {
            match gone.get_mut(*key as usize) {
                Some(slot) => *slot = true,
                None => return Err(Decline::Internal(format!("the pass dissolved the key {key} of a table of {}", table.len())).into()),
            }
        }
        let mut polygons: Vec<Vec<Vec<Key>>> = vec![Vec::new(); input.polygons.len()];
        for face in &first.faces {
            let Some(rings) = polygons.get_mut(face.index as usize) else {
                return Err(Decline::Internal(format!("the pass left a face {} of {}", face.index, input.polygons.len())).into());
            };
            rings.push(face.ring.clone());
            if !face.others.is_empty() {
                let mut others = Vec::with_capacity(face.others.len());
                for other in &face.others {
                    if *other as usize >= frames.len() {
                        return refuse("a merged face beyond the frame faces (the oracle raises IndexError)");
                    }
                    others.push(*other as usize);
                }
                merged.insert((face.index, face.ring.clone()), others);
            }
        }
        polygons
    } else {
        std::mem::take(&mut input.polygons)
    };

    // `map_straight_uv(frame_faces, layout, canonical, shaped.polygons, points, facts, shaped.facts, lattice, scale)`
    let straightening = Instant::now();
    let resident = Resident { points: &input.points, facts: &input.facts, gone: &gone, positions: &[], runs: &[] };
    let mut tables = edge.tables(resident);
    let found = straight(&mut tables, &knobs, &faces, canonical, &polygons, scale)?;
    let captured = edge.straightened(tables, &found)?;
    let uv_counters = found.counters();
    let uv: FactMap = found.values.into_iter().map(|(slot, item)| (slot, item.exact)).collect();
    let straight_ns = nanos(straightening);

    // the frozen pass (`_uniform_shaped`): the shaped faces, contours, positions and facts, the same points, the UV numerators, no free vertices
    let freezing = Instant::now();
    let count = table.len();
    let SilInput { mut rank, mut place, cycles, regions, cut_pairs, positions: mut lifted, mut points, facts, front, inverse_alpha, uv_slide, chord_budget, reverse, .. } = input;
    if rank.len() != count {
        rank = table.ranks();
        place = table.places(mark);
    }
    lifted.resize(count, None);
    points.resize(count, None);
    for (key, removed) in gone.iter().enumerate() {
        if *removed {
            lifted[key] = None;
        }
    }
    let kept_key = |key: &Key| !is_gone(&gone, *key);
    let cycles: Vec<Vec<Key>> = cycles.into_iter().map(|cycle| cycle.into_iter().filter(kept_key).collect()).collect();
    let facts: FactMap = facts.into_iter().filter(|((_, key), _)| kept_key(key)).collect();
    let frozen = SilInput {
        rank,
        place,
        polygons,
        cycles,
        regions,
        cut_pairs,
        positions: lifted,
        points,
        facts,
        uv_facts: Some(uv),
        freeze_geometry: true,
        front,
        inverse_alpha,
        uv_slide,
        chord_budget,
        reverse,
        free: vec![false; count],
        free_any: false,
    };
    *ctx.budget = frozen_budget(cap, given, first.kind, articles_first);
    let (second, articles_second) = pass::<E::Error>(ctx, &frozen, "frozen pass")?;
    let frozen_ns = nanos(freezing);

    // `assemble_batch` on the shaped mesh
    let assembling = Instant::now();
    let vertex_cycles = vertex_cycles.map(|cycles| cycles.into_iter().map(|cycle| cycle.into_iter().filter(kept_key).collect::<Vec<Key>>()).collect::<Vec<_>>());
    let fact_order: Vec<(u32, Key)> = fact_order.into_iter().filter(|(_, key)| kept_key(key)).collect();
    let chains = match second.chains {
        Some((boundary, interface)) => Chains::Rows(boundary, interface),
        None => Chains::Compute(Box::new(|| chains_of(&frozen).map_err(E::Error::from))),
    };
    let assembly = Assembly {
        frames,
        cycles: &frozen.cycles,
        vertex_cycles: vertex_cycles.as_deref(),
        polygons: &frozen.polygons,
        fact_order: &fact_order,
        facts: &frozen.facts,
        uv: frozen.uv_facts.as_ref(),
        merged: &merged,
        inverse_alpha: &frozen.inverse_alpha,
        scale: scale_int,
        mark: mark.as_bytes(),
        capture_mesh,
    };
    let at = (0..positions.len()).filter(|at| kept_key(&positions.key(*at))).collect();
    let mut kept = KeptPositions { inner: positions, at };
    let (rows, mesh) = collect(table, assembly, &mut kept, chains)?;
    let assemble_ns = nanos(assembling);

    // what `_uniform_shaped` leaves on the shaped mesh
    let counters = first.counters.iter().filter(|(name, _)| *name != CONTINUOUS_INTERFACE_EDGES).chain(second.counters.iter()).copied().collect();
    let note = format!("{} {}", if first.kind == 0 { first.note.as_str() } else { "" }, second.note).trim().to_owned();
    Ok(Shaped {
        rows,
        mesh,
        gone,
        captured,
        uv_counters,
        counters,
        note,
        articles: [articles_first, articles_second],
        kinds: (first.kind, second.kind),
        nanos: [pass_ns, straight_ns, frozen_ns, assemble_ns],
    })
}

/// The tick's edge: every table resident (the lattice positions and the runs of the frame faces as rows); of the law's answer it keeps the UV form
/// of every emitted slot when the drag certificate reads them (`capture_forms`: `uv_forms` of `map_straight_uv`, TICK_CERTIFICATE_FLAT_V1).
pub struct ResidentEdge<'r> {
    pub positions: &'r [Option<[f64; 3]>],
    pub runs: &'r [crate::straight_uv::RunRow],
    pub capture_forms: bool,
}

/// The UV form of every emitted slot (`uv_forms`: one form per slot).
pub type Forms = HashMap<crate::straight_uv::Slot, crate::straight_uv::Form, FxBuild>;

impl TailEdge for ResidentEdge<'_> {
    type Error = Decline;
    type Tables<'t>
        = Resident<'t>
    where
        Self: 't;
    type Captured = Option<Forms>;

    fn tables<'t>(&'t self, pass: Resident<'t>) -> Resident<'t> {
        Resident { positions: self.positions, runs: self.runs, ..pass }
    }

    fn straightened(&self, _tables: Resident<'_>, found: &Straight) -> Result<Option<Forms>, Decline> {
        Ok(self.capture_forms.then(|| found.values.iter().map(|(slot, item)| (*slot, item.form.clone())).collect()))
    }
}


#[cfg(test)]
pub(crate) mod tests {
    use std::collections::BTreeSet;

    use cftuv_canon::budget::WorkBudget;
    use cftuv_canon::memory::CanonMemory;
    use cftuv_core::exact::ExactCtx;
    use cftuv_core::num::IBig;
    use cftuv_core::products::ProductMemo;
    use cftuv_core::rat::Rat;
    use cftuv_core::sqrt_sum::{SignCounts, SqrtSum};
    use cftuv_silhouette::silhouette::SilInput;

    use super::{frozen_budget, pass_budget, tail, KeptPositions, ResidentEdge, Shaped, TailBudget, TailInput};
    use crate::assemble::{FactMap, Frame, Positions};
    use crate::keys::{Key, KeyTable};
    use crate::straight_uv::{scale_of, Frame as FaceRows, Knobs, RunRow};
    use crate::Decline;

    struct Lifted {
        rows: Vec<(Key, [f64; 3])>,
        read: Vec<usize>,
    }

    impl Positions for Lifted {
        type Error = Decline;
        fn len(&self) -> usize {
            self.rows.len()
        }
        fn key(&self, at: usize) -> Key {
            self.rows[at].0
        }
        fn read(&mut self, at: usize) -> Result<([f64; 3], bool), Decline> {
            self.read.push(at);
            Ok((self.rows[at].1, true))
        }
    }

    fn exact(value: i64) -> SqrtSum {
        SqrtSum::rational(&Rat::from_i64(value))
    }

    /// One right triangle `a b c` of region 0 (claim 4): chart points, facts and lattice positions at its corners, one run along x.
    struct Case {
        table: KeyTable,
        frames: Vec<Frame>,
        canonical: Vec<Vec<Vec<Key>>>,
        lattice: Vec<Option<[f64; 3]>>,
        runs: Vec<RunRow>,
        lifted: Lifted,
    }

    fn triangle() -> (Case, SilInput) {
        let mut table = KeyTable::new();
        let corners = [("v:a", 0, 0), ("v:b", 1, 0), ("v:c", 0, 1)];
        let keys: Vec<Key> = corners.iter().map(|(name, _, _)| table.key(name).unwrap()).collect();
        let mut facts = FactMap::default();
        let mut points = Vec::new();
        let mut positions = Vec::new();
        for (_, x, y) in corners {
            points.push(Some((exact(x), exact(y))));
            positions.push(Some([x as f64, y as f64, 0.0]));
        }
        for (key, (_, x, y)) in keys.iter().zip(corners) {
            facts.insert((0, *key), (exact(x), exact(y)));
        }
        let ring = keys.clone();
        let source = SilInput {
            rank: table.ranks(),
            place: table.places("#m"),
            polygons: vec![vec![ring.clone()]],
            cycles: vec![ring.clone()],
            regions: vec![0],
            cut_pairs: Default::default(),
            positions: positions.clone(),
            points,
            facts,
            uv_facts: None,
            freeze_geometry: false,
            front: exact(1),
            inverse_alpha: Rat::one(),
            uv_slide: Rat::zero(),
            chord_budget: Rat::reduced(IBig::from(1), 1000u32.into()),
            reverse: false,
            free: vec![false; keys.len()],
            free_any: false,
        };
        let set = |text: &str| BTreeSet::from([text.to_string()]);
        let frames = vec![Frame { region: 0, claim: 4, sets: [set("src:0"), set("edge:0"), set("use:0"), set("lineage:0")], run_lineage: set("lineage:run") }];
        let runs = vec![RunRow { inverse_length: exact(1), s_origin: exact(0), origin: [Rat::zero(), Rat::zero()], covector: [Rat::one(), Rat::zero()] }];
        let lifted = Lifted { rows: keys.iter().rev().map(|key| (*key, positions[*key as usize].unwrap())).collect(), read: Vec::new() };
        (Case { table, frames, canonical: vec![vec![ring]], lattice: positions, runs, lifted }, source)
    }

    fn run(case: &mut Case, source: SilInput, memory: &mut CanonMemory, budget: (Option<u64>, [u64; 6])) -> Result<Shaped<Option<super::Forms>>, Decline> {
        let scale = scale_of(&IBig::from(1)).unwrap();
        let scale_int = IBig::from(1);
        let (regions, fans, numbers) = (vec![0u32], vec![false], vec![0u32]);
        let fact_order = {
            let mut order: Vec<(u32, Key)> = source.facts.keys().copied().collect();
            order.sort_unstable();
            order
        };
        let source = TailInput {
            source,
            frames: case.frames.clone(),
            vertex_cycles: None,
            fact_order,
            faces: FaceRows { regions: &regions, fans: &fans, runs: &numbers },
            canonical: &case.canonical,
            knobs: Knobs { hold_source: true, iterations: 5, guard_rounds: 4 },
            scale: &scale,
            scale_int: &scale_int,
            mark: "#m",
            capture_mesh: true,
        };
        let edge = ResidentEdge { positions: &case.lattice, runs: &case.runs, capture_forms: false };
        // the tick's context: a memory and a product cache of its own, a scratch budget the tail sets
        let mut scratch = WorkBudget::unlimited();
        let mut counts = SignCounts::default();
        let mut products = ProductMemo::new();
        let mut ctx = ExactCtx { memory, budget: &mut scratch, counts: &mut counts, products: &mut products };
        tail(&mut ctx, &case.table, &edge, &mut case.lifted, source, budget)
    }

    /// The tail's answer for the triangle (both passes, the mesh captured): the batch the answer of a width is written from.
    pub(crate) fn shaped_triangle() -> Shaped<Option<super::Forms>> {
        let (mut case, source) = triangle();
        let mut memory = CanonMemory::new();
        run(&mut case, source, &mut memory, (None, [0; 6])).unwrap_or_else(|decline| panic!("{decline:?}"))
    }

    #[test]
    fn the_tail_of_a_triangle_runs_on_a_memory_of_its_own() {
        let (mut case, source) = triangle();
        let mut memory = CanonMemory::new();
        let shaped = run(&mut case, source, &mut memory, (Some(1_000_000), [0; 6])).unwrap_or_else(|decline| panic!("{decline:?}"));
        assert_eq!(shaped.kinds, (0, 0), "both passes ran");
        assert!(shaped.gone.iter().all(|gone| !gone), "a triangle has no vertex to dissolve");
        assert_eq!(shaped.rows.faces.len(), 1);
        assert_eq!(shaped.rows.vertices.len(), 3);
        assert_eq!(case.lifted.read, [0, 1, 2], "every lifted position read once, in the order of the dict");
        let mesh = shaped.mesh.expect("the mesh is captured");
        assert_eq!(mesh.owners, [4]);
        assert_eq!(shaped.rows.uvs.len(), 3);
        assert!(shaped.rows.uvs.iter().all(|uv| uv.uv.iter().all(|value| value.is_finite())));
        assert_eq!(shaped.rows.stations.len(), 3);
    }

    #[test]
    fn a_decline_of_the_records_keeps_its_text() {
        let (mut case, source) = triangle();
        let lone = case.table.key("v:lone").unwrap();
        case.lifted.rows.push((lone, [9.0, 9.0, 9.0]));
        let mut memory = CanonMemory::new();
        match run(&mut case, source, &mut memory, (None, [0; 6])) {
            Err(Decline::Input(text)) => assert_eq!(text, "a lifted vertex in no cycle (the oracle raises KeyError)"),
            other => panic!("not the records' decline: {:?}", other.map(|shaped| shaped.kinds)),
        }
    }

    #[test]
    fn the_frozen_pass_runs_on_what_the_pass_left() {
        let first = [1, 2, 3, 0, 0, 4];
        assert_eq!(pass_budget(Some(50), [0; 6]).cap, Some(50));
        assert_eq!(pass_budget(None, first).articles(), first);
        assert_eq!(frozen_budget(Some(50), [0; 6], 0, first).cap, Some(40), "the cap left after the pass's price");
        assert_eq!(frozen_budget(Some(50), [0; 6], 2, first).cap, Some(50), "a pass that did not run paid nothing");
        let unbounded = frozen_budget(None, [7; 6], 0, first);
        assert_eq!((unbounded.cap, unbounded.articles()), (None, first), "the articles the pass settled");
        assert_eq!(frozen_budget(None, [7; 6], 1, first).articles(), [7; 6]);
    }

    #[test]
    fn the_tail_budget_of_a_materialize_budget_is_the_shims() {
        let mut bounded = WorkBudget::bounded(100);
        bounded.set_articles([10, 0, 0, 0, 0, 5]);
        let inner = TailBudget::of(&bounded);
        assert_eq!(inner, TailBudget { cap: Some(85), given: [0; 6] });
        inner.settle(&mut bounded, (0, 2), [[1, 0, 0, 0, 0, 0], [50, 0, 0, 0, 0, 0]]);
        assert_eq!(bounded.articles(), [11, 0, 0, 0, 0, 5], "the price of a pass that ran is replayed, a skipped one is not");
        let mut over = WorkBudget::bounded(10);
        over.set_articles([20, 0, 0, 0, 0, 0]);
        assert_eq!(TailBudget::of(&over).cap, Some(0), "an exhausted budget leaves no cap");

        let mut unbounded = WorkBudget::unlimited();
        unbounded.set_articles([3, 1, 0, 0, 0, 0]);
        let inner = TailBudget::of(&unbounded);
        assert_eq!(inner, TailBudget { cap: None, given: [3, 1, 0, 0, 0, 0] });
        inner.settle(&mut unbounded, (0, 0), [[4, 1, 0, 0, 0, 0], [6, 2, 0, 0, 0, 0]]);
        assert_eq!(unbounded.articles(), [6, 2, 0, 0, 0, 0], "an unbounded budget takes the articles the last pass settled");
    }

    #[test]
    fn the_kept_positions_skip_the_dissolved_keys_in_order() {
        let mut lifted = Lifted { rows: vec![(2, [2.0; 3]), (0, [0.0; 3]), (1, [1.0; 3])], read: Vec::new() };
        let gone = [false, true, false];
        let at = (0..lifted.len()).filter(|at| !super::is_gone(&gone, lifted.key(*at))).collect();
        let mut kept = KeptPositions { inner: &mut lifted, at };
        assert_eq!((kept.len(), kept.key(0), kept.key(1)), (2, 2, 0));
        assert_eq!(kept.read(1).unwrap(), ([0.0; 3], true));
        assert_eq!(lifted.read, [1]);
    }
}