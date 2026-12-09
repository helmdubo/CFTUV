//! PREPARED_DOMAIN_WIRE_V1 at the boundary: the worker encodes `PreparedDomainV1` (`cftuv-prepared`) from rows the host reads off the live
//! preparation and from the facts its resident handles were built from; the parent keeps the bytes; Rust decodes them with no Python object.
//!
//! The rows are plain tuples (strings, `int`, `Fraction`, `float`, `SqrtSumV1`, `None`), in exactly the shape [`PreparedWire::rows`] gives
//! back, so the host checks a round trip by `==`. Every refusal is named: `PREPARED_WIRE_ENCODE_REFUSED: ...` (a row the wire does not carry),
//! the container's `PREPARED_WIRE_*` names on decode, `PREPARED_WIRE_PROGRAM_REFUSED: ...` when the facts do not replay.

use std::sync::Arc;
use std::time::Instant;

use pyo3::exceptions::PyValueError;
use pyo3::prelude::*;
use pyo3::types::{PyBool, PyBytes, PyFloat, PyInt, PyString, PyTuple};

use cftuv_core::codec::Value;
use cftuv_core::num::UBig;
use cftuv_core::rat::Rat;
use cftuv_prepared as wire;

use crate::domain_preparation::{check_process, OwnedDomain, OwnedSupports, ProgramFacts};
use crate::pyobj::{self, Pool};

type Obj<'py> = Bound<'py, PyAny>;

fn refused(what: impl std::fmt::Display) -> PyErr {
    PyValueError::new_err(format!("PREPARED_WIRE_ENCODE_REFUSED: {what}"))
}

fn named(refusal: impl std::fmt::Display) -> PyErr {
    PyValueError::new_err(refusal.to_string())
}

// ---- reading the rows ------------------------------------------------------------------------------------------

fn items<'py>(obj: &Obj<'py>) -> PyResult<Vec<Obj<'py>>> {
    obj.try_iter()?.collect()
}

fn fields<'py, const N: usize>(obj: &Obj<'py>, what: &str) -> PyResult<[Obj<'py>; N]> {
    let found = items(obj)?;
    let count = found.len();
    found.try_into().map_err(|_| refused(format!("{what}: {count} fields, expected {N}")))
}

fn text(obj: &Obj<'_>) -> PyResult<String> {
    obj.extract()
}

fn texts(obj: &Obj<'_>) -> PyResult<Vec<String>> {
    items(obj)?.iter().map(text).collect()
}

fn optional<'py, T>(obj: &Obj<'py>, read: impl FnOnce(&Obj<'py>) -> PyResult<T>) -> PyResult<Option<T>> {
    if obj.is_none() {
        Ok(None)
    } else {
        read(obj).map(Some)
    }
}

fn key(obj: &Obj<'_>) -> PyResult<Vec<i64>> {
    items(obj)?.iter().map(|item| item.extract::<i64>()).collect()
}

fn keys(obj: &Obj<'_>) -> PyResult<Vec<Vec<i64>>> {
    items(obj)?.iter().map(key).collect()
}

fn lattice_point(obj: &Obj<'_>) -> PyResult<(i64, i64)> {
    let [x, y] = fields(obj, "lattice point")?;
    Ok((x.extract()?, y.extract()?))
}

fn vector(obj: &Obj<'_>) -> PyResult<[f64; 3]> {
    let [x, y, z] = fields(obj, "vector")?;
    Ok([x.extract()?, y.extract()?, z.extract()?])
}

fn rats<const N: usize>(pool: &Pool, obj: &Obj<'_>, what: &str) -> PyResult<[Rat; N]> {
    let found: [Obj<'_>; N] = fields(obj, what)?;
    let mut out = Vec::with_capacity(N);
    for item in &found {
        out.push(pyobj::rat_from_number(pool, item)?);
    }
    Ok(out.try_into().unwrap_or_else(|_| unreachable!("N rationals")))
}

fn read_identity(obj: &Obj<'_>, budget: &Obj<'_>) -> PyResult<wire::Identity> {
    let [domain, patch, revision, request, code, orders] = fields(obj, "identity")?;
    let budget = optional(budget, |budget| {
        let [mode, cap, stage, domain_id, superlevel, spent] = fields(budget, "work budget")?;
        let spent: Vec<u64> = items(&spent)?.iter().map(|item| item.extract()).collect::<PyResult<_>>()?;
        let spent: [u64; 6] = spent.try_into().map_err(|_| refused("work budget: six spent articles"))?;
        Ok(wire::WorkBudget {
            mode: text(&mode)?,
            cap: optional(&cap, |cap| cap.extract::<u64>())?,
            stage: text(&stage)?,
            domain_id: text(&domain_id)?,
            superlevel: text(&superlevel)?,
            spent,
        })
    })?;
    Ok(wire::Identity {
        patch_domain_id: text(&domain)?,
        owner_patch_id: text(&patch)?,
        source_revision: text(&revision)?,
        decal_request_id: text(&request)?,
        code_identity: text(&code)?,
        orders: texts(&orders)?,
        budget,
    })
}

fn read_face(pool: &Pool, obj: &Obj<'_>) -> PyResult<wire::Face> {
    let [owner, start, end, points, area, line] = fields(obj, "face")?;
    let points = items(&points)?
        .iter()
        .map(|point| {
            let [x, y] = fields(point, "face point")?;
            Ok((pyobj::sqrt_sum_from_py(pool, &x)?, pyobj::sqrt_sum_from_py(pool, &y)?))
        })
        .collect::<PyResult<_>>()?;
    let line = optional(&line, |line| {
        let [a, b, c, q] = rats::<4>(pool, line, "support line")?;
        Ok(wire::Line { a, b, c, q })
    })?;
    Ok(wire::Face {
        owner: key(&owner)?,
        source_start: lattice_point(&start)?,
        source_end: lattice_point(&end)?,
        points,
        doubled_area: pyobj::sqrt_sum_from_py(pool, &area)?,
        line,
    })
}

fn read_partition(pool: &Pool, obj: &Obj<'_>) -> PyResult<wire::Partition> {
    let [outcome, faces, area, polygon_area, detail] = fields(obj, "partition")?;
    Ok(wire::Partition {
        outcome: text(&outcome)?,
        faces: items(&faces)?.iter().map(|face| read_face(pool, face)).collect::<PyResult<_>>()?,
        doubled_area: pyobj::sqrt_sum_from_py(pool, &area)?,
        polygon_doubled_area: pyobj::ibig_from_int(&polygon_area)?,
        detail: text(&detail)?,
    })
}

fn read_region(pool: &Pool, obj: &Obj<'_>) -> PyResult<wire::Region> {
    let [region_id, bridge, skeleton, faces, owners, walls, wall_count, ambiguous, corners, crowded, spec_ids, partition] = fields(obj, "region")?;
    let owner_by_edge = items(&owners)?
        .iter()
        .map(|pair| {
            let [edge, spec] = fields(pair, "owner by edge")?;
            Ok((key(&edge)?, text(&spec)?))
        })
        .collect::<PyResult<_>>()?;
    let degraded_miter_corners = items(&corners)?
        .iter()
        .map(|corner| {
            let [spec, relation, anchor, reason] = fields(corner, "degraded miter corner")?;
            let anchor = optional(&anchor, |anchor| {
                let [x, y] = rats::<2>(pool, anchor, "corner anchor")?;
                Ok((x, y))
            })?;
            Ok(wire::MiterCorner { envelope_spec_id: text(&spec)?, corner_relation_id: text(&relation)?, anchor, reason: text(&reason)? })
        })
        .collect::<PyResult<_>>()?;
    let crowded_chains = optional(&crowded, |crowded| {
        let [a, b, c, d] = fields(crowded, "crowded chains")?;
        Ok([a.extract()?, b.extract()?, c.extract()?, d.extract()?])
    })?;
    Ok(wire::Region {
        region_id: text(&region_id)?,
        bridge_outcome: text(&bridge)?,
        skeleton_outcome: optional(&skeleton, text)?,
        face_outcome: optional(&faces, text)?,
        owner_by_edge,
        wall_spans: keys(&walls)?,
        wall_edge_count: wall_count.extract()?,
        ambiguous_owner_spans: keys(&ambiguous)?,
        degraded_miter_corners,
        crowded_chains,
        face_spec_ids: optional(&spec_ids, texts)?,
        partition: optional(&partition, |partition| read_partition(pool, partition))?,
    })
}

fn read_frame(pool: &Pool, obj: &Obj<'_>) -> PyResult<wire::Frame> {
    let [kind, orientation, origin, basis_a, basis_b, gram, inverse, plane_normal, source_normal, lattice_scale, coordinates] = fields(obj, "frame")?;
    let coordinates = items(&coordinates)?
        .iter()
        .map(|row| {
            let [id, x, y] = fields(row, "chart coordinate")?;
            Ok((text(&id)?, pyobj::rat_from_number(pool, &x)?, pyobj::rat_from_number(pool, &y)?))
        })
        .collect::<PyResult<_>>()?;
    Ok(wire::Frame {
        kind: text(&kind)?,
        chart_orientation: text(&orientation)?,
        origin: rats(pool, &origin, "origin")?,
        basis_a: rats(pool, &basis_a, "basis a")?,
        basis_b: rats(pool, &basis_b, "basis b")?,
        gram: rats(pool, &gram, "gram")?,
        inverse_gram: rats(pool, &inverse, "inverse gram")?,
        plane_normal: optional(&plane_normal, vector)?,
        source_normal: optional(&source_normal, vector)?,
        lattice_scale: optional(&lattice_scale, |scale| pyobj::rat_from_number(pool, scale))?,
        coordinates,
    })
}

fn read_law(pool: &Pool, obj: &Obj<'_>) -> PyResult<wire::Law> {
    Ok(if obj.is_none() {
        wire::Law::Value(Value::None)
    } else if obj.is_instance_of::<PyBool>() {
        wire::Law::Value(Value::Bool(obj.extract()?))
    } else if obj.is_instance_of::<PyString>() {
        wire::Law::Str(text(obj)?)
    } else if obj.is_instance_of::<PyFloat>() {
        wire::Law::Value(Value::Float(obj.extract()?))
    } else if pyobj::is_exactly(obj, &pool.int_type) {
        wire::Law::Value(Value::Int(pyobj::ibig_from_int(obj)?))
    } else {
        wire::Law::Value(Value::Frac(pyobj::rat_from_number(pool, obj)?))
    })
}

fn read_plan(pool: &Pool, obj: &Obj<'_>) -> PyResult<wire::PlanFacts> {
    let [laws, strips, free, inert, counters, lines] = fields(obj, "plan facts")?;
    Ok(wire::PlanFacts {
        laws: items(&laws)?
            .iter()
            .map(|row| {
                let [name, value] = fields(row, "law")?;
                Ok((text(&name)?, read_law(pool, &value)?))
            })
            .collect::<PyResult<_>>()?,
        strips: items(&strips)?
            .iter()
            .map(|row| {
                let [spec, use_id, component] = fields(row, "strip")?;
                Ok((text(&spec)?, text(&use_id)?, text(&component)?))
            })
            .collect::<PyResult<_>>()?,
        free_vertices: texts(&free)?,
        inert_face_pairs: items(&inert)?
            .iter()
            .map(|row| {
                let [first, second] = fields(row, "inert face pair")?;
                Ok((text(&first)?, text(&second)?))
            })
            .collect::<PyResult<_>>()?,
        shell_counters: items(&counters)?
            .iter()
            .map(|row| {
                let [name, count] = fields(row, "shell counter")?;
                Ok((text(&name)?, count.extract()?))
            })
            .collect::<PyResult<_>>()?,
        shell_lines: texts(&lines)?,
    })
}

fn read_snapshot(obj: &Obj<'_>) -> PyResult<wire::SnapshotFacts> {
    let [vertices, edges, faces, chains, uses, loops] = fields(obj, "snapshot facts")?;
    let mut out = wire::SnapshotFacts::default();
    for row in items(&vertices)? {
        let [id, position] = fields(&row, "vertex")?;
        out.vertices.push((text(&id)?, optional(&position, vector)?));
    }
    for row in items(&edges)? {
        let [id, a, b] = fields(&row, "edge")?;
        out.edges.push((text(&id)?, text(&a)?, text(&b)?));
    }
    for row in items(&faces)? {
        let [id, patch, vertex_cycle, edge_cycle, normal] = fields(&row, "source face")?;
        let face = wire::SourceFace { face_id: text(&id)?, patch_id: text(&patch)?, vertex_cycle: texts(&vertex_cycle)?, edge_cycle: texts(&edge_cycle)? };
        out.faces.push((face, vector(&normal)?));
    }
    for row in items(&chains)? {
        let [id, closed, vertices, edges] = fields(&row, "chain")?;
        out.chains.push(wire::Chain { chain_id: text(&id)?, closed: closed.extract()?, vertices: texts(&vertices)?, edges: texts(&edges)? });
    }
    for row in items(&uses)? {
        let [id, chain, owner, domain, loop_id, orientation] = fields(&row, "chain use")?;
        out.uses.push(wire::ChainUse {
            use_id: text(&id)?,
            chain_id: text(&chain)?,
            owner_patch_id: text(&owner)?,
            patch_domain_id: text(&domain)?,
            loop_id: optional(&loop_id, text)?,
            orientation: text(&orientation)?,
        });
    }
    for row in items(&loops)? {
        let [id, domain, kind, uses] = fields(&row, "boundary loop")?;
        out.loops.push(wire::BoundaryLoop { loop_id: text(&id)?, patch_domain_id: text(&domain)?, kind: text(&kind)?, uses: texts(&uses)? });
    }
    Ok(out)
}

fn opt_text(obj: &Obj<'_>) -> PyResult<Option<String>> {
    optional(obj, text)
}

fn pair_texts(obj: &Obj<'_>, what: &str) -> PyResult<(String, String)> {
    let [first, second] = fields(obj, what)?;
    Ok((text(&first)?, text(&second)?))
}

/// An id of the station table (`wire::Name`).
fn name(obj: &Obj<'_>) -> PyResult<wire::Name> {
    text(obj).map(wire::Name::from)
}

fn names(obj: &Obj<'_>) -> PyResult<Vec<wire::Name>> {
    items(obj)?.iter().map(name).collect()
}

fn opt_name(obj: &Obj<'_>) -> PyResult<Option<wire::Name>> {
    optional(obj, name)
}

fn name_pair(obj: &Obj<'_>, what: &str) -> PyResult<(wire::Name, wire::Name)> {
    let [first, second] = fields(obj, what)?;
    Ok((name(&first)?, name(&second)?))
}

fn pairs_of(obj: &Obj<'_>, what: &str) -> PyResult<Vec<(wire::Name, wire::Name)>> {
    items(obj)?.iter().map(|row| name_pair(row, what)).collect()
}

fn quad(obj: &Obj<'_>, what: &str) -> PyResult<[i64; 4]> {
    let [a, b, c, d] = fields(obj, what)?;
    Ok([a.extract()?, b.extract()?, c.extract()?, d.extract()?])
}

fn text_rows<const N: usize>(obj: &Obj<'_>, what: &str) -> PyResult<Vec<[wire::Name; N]>> {
    items(obj)?
        .iter()
        .map(|row| {
            let found: [Obj<'_>; N] = fields(row, what)?;
            let out = found.iter().map(name).collect::<PyResult<Vec<_>>>()?;
            out.try_into().map_err(|_| refused(format!("{what}: {N} names")))
        })
        .collect()
}

fn region_node(obj: &Obj<'_>, what: &str) -> PyResult<(wire::Name, wire::Node)> {
    let [region, node] = fields(obj, what)?;
    Ok((name(&region)?, lattice_point(&node)?))
}

/// `(planar_metric, certificate, planarity, stretch, boundary_overlaps, width)` (`envelope_prepared_wire.admission_row`).
pub(crate) fn read_admission(pool: &Pool, obj: &Obj<'_>) -> PyResult<wire::Admission> {
    let [planar_metric, certificate, planarity, stretch, overlaps, width] = fields(obj, "admission")?;
    let stretch = optional(&stretch, |row| {
        let [law, budget, measured, outside, first_outside, worst, upper, degenerate, flipped, first_flipped] = fields(row, "stretch record")?;
        Ok(wire::Stretch {
            law: text(&law)?,
            budget: pyobj::rat_from_number(pool, &budget)?,
            measured: measured.extract()?,
            outside: outside.extract()?,
            first_outside: opt_text(&first_outside)?,
            worst: opt_text(&worst)?,
            worst_band_squared_upper: pyobj::rat_from_number(pool, &upper)?,
            degenerate: degenerate.extract()?,
            flipped: flipped.extract()?,
            first_flipped: opt_text(&first_flipped)?,
        })
    })?;
    let width = optional(&width, |row| {
        let [law, budget, min_cos_squared, measured, worst, degenerate, first_degenerate, folded, first_folded] = fields(row, "width-distortion record")?;
        Ok(wire::Width {
            law: text(&law)?,
            budget: pyobj::rat_from_number(pool, &budget)?,
            min_cos_squared: pyobj::rat_from_number(pool, &min_cos_squared)?,
            measured: measured.extract()?,
            worst: optional(&worst, |pair| pair_texts(pair, "worst triangle"))?,
            degenerate: degenerate.extract()?,
            first_degenerate: opt_text(&first_degenerate)?,
            folded: folded.extract()?,
            first_folded: optional(&first_folded, |pair| pair_texts(pair, "first folded triangle"))?,
        })
    })?;
    Ok(wire::Admission {
        planar_metric: planar_metric.extract()?,
        certificate: text(&certificate)?,
        planarity: opt_text(&planarity)?,
        stretch,
        boundary_overlaps: overlaps.extract()?,
        width,
    })
}

fn read_station_table(pool: &Pool, obj: &Obj<'_>) -> PyResult<wire::StationTable> {
    let [scale, gram, runs, edges, corners, nodes, unnamed, restart, counters, skips, flows, joins, frames, cuts, same_chain, plan_joins, fold, density_zero] =
        fields(obj, "station table")?;
    let runs = items(&runs)?
        .iter()
        .map(|row| {
            let [run_id, chain_id, use_id, index, origin, direction, s_origin, inverse, covector, edges, lineage] = fields(row, "station run")?;
            let [a, b] = rats::<2>(pool, &covector, "covector")?;
            Ok(wire::StationRun {
                run_id: name(&run_id)?,
                chain_id: name(&chain_id)?,
                chain_use_id: name(&use_id)?,
                run_index: index.extract()?,
                origin: lattice_point(&origin)?,
                direction: lattice_point(&direction)?,
                s_origin: pyobj::sqrt_sum_from_py(pool, &s_origin)?,
                inverse_length: pyobj::sqrt_sum_from_py(pool, &inverse)?,
                covector: (a, b),
                physical_edge_ids: names(&edges)?,
                lineage_ids: names(&lineage)?,
            })
        })
        .collect::<PyResult<_>>()?;
    let edges = items(&edges)?
        .iter()
        .map(|row| {
            let [region, key, run_id, chain_id, use_id, edge_id, start, end, start_vertex, end_vertex, along] = fields(row, "station edge")?;
            Ok(wire::StationEdge {
                region_id: name(&region)?,
                key: quad(&key, "station edge key")?,
                run_id: name(&run_id)?,
                chain_id: name(&chain_id)?,
                chain_use_id: name(&use_id)?,
                physical_edge_id: name(&edge_id)?,
                start: lattice_point(&start)?,
                end: lattice_point(&end)?,
                start_vertex_id: opt_name(&start_vertex)?,
                end_vertex_id: opt_name(&end_vertex)?,
                along_chain_use: along.extract()?,
            })
        })
        .collect::<PyResult<_>>()?;
    let corners = items(&corners)?
        .iter()
        .map(|row| {
            let [at, found] = fields(row, "station corners")?;
            let found = items(&found)?
                .iter()
                .map(|corner| {
                    let [region, node, vertex, incoming, outgoing] = fields(corner, "station corner")?;
                    Ok(wire::StationCorner {
                        region_id: name(&region)?,
                        node: lattice_point(&node)?,
                        vertex_id: opt_name(&vertex)?,
                        incoming: quad(&incoming, "incoming edge")?,
                        outgoing: quad(&outgoing, "outgoing edge")?,
                    })
                })
                .collect::<PyResult<_>>()?;
            Ok((region_node(&at, "corner key")?, found))
        })
        .collect::<PyResult<_>>()?;
    let nodes = items(&nodes)?
        .iter()
        .map(|row| {
            let [at, vertex] = fields(row, "node vertex")?;
            Ok((region_node(&at, "node key")?, opt_name(&vertex)?))
        })
        .collect::<PyResult<_>>()?;
    let counters = items(&counters)?
        .iter()
        .map(|row| {
            let [counter, count] = fields(row, "station counter")?;
            Ok((name(&counter)?, count.extract()?))
        })
        .collect::<PyResult<_>>()?;
    let joins = items(&joins)?
        .iter()
        .map(|row| {
            let [runs, station] = fields(row, "station join")?;
            Ok((name_pair(&runs, "join runs")?, pyobj::sqrt_sum_from_py(pool, &station)?))
        })
        .collect::<PyResult<_>>()?;
    Ok(wire::StationTable {
        scale: scale.extract()?,
        gram: rats(pool, &gram, "station gram")?,
        runs,
        edges,
        corners,
        node_vertex_ids: nodes,
        unnamed_chain_ids: names(&unnamed)?,
        restart_chain_ids: names(&restart)?,
        counters,
        skips: pairs_of(&skips, "station skip")?,
        flow_of_run: pairs_of(&flows, "flow of run")?,
        joins,
        frame_of_run: pairs_of(&frames, "frame of run")?,
        cuts: text_rows(&cuts, "flow cut")?,
        same_chain_joins: text_rows(&same_chain, "same-chain join")?,
        plan_joins: text_rows(&plan_joins, "plan join")?,
        fold_miters: names(&fold)?,
        density_zero_miters: names(&density_zero)?,
    })
}

/// `(window_step, snap_notes)` (`envelope_prepared_wire.grid_row`).
fn read_grid(pool: &Pool, obj: &Obj<'_>) -> PyResult<wire::Grid> {
    let [step, notes] = fields(obj, "grid")?;
    Ok(wire::Grid { window_step: optional(&step, |step| pyobj::rat_from_number(pool, step))?, snap_notes: texts(&notes)? })
}

/// `None` or `(refinement_power, chains)` (`envelope_prepared_wire.chord_row`).
fn read_chords(pool: &Pool, obj: &Obj<'_>) -> PyResult<Option<wire::ChordBinding>> {
    optional(obj, |row| {
        let [power, chains] = fields(row, "chords")?;
        let chains = items(&chains)?
            .iter()
            .map(|chain| {
                let [chain_id, span, start, direction, assignments] = fields(chain, "chord chain")?;
                let assignments = items(&assignments)?
                    .iter()
                    .map(|item| {
                        let [ordinal, vertex, projection, selected, node] = fields(item, "chord assignment")?;
                        Ok(wire::ChordAssignment {
                            ordinal: ordinal.extract()?,
                            vertex_id: name(&vertex)?,
                            projection: pyobj::rat_from_number(pool, &projection)?,
                            selected: selected.extract()?,
                            node: lattice_point(&node)?,
                        })
                    })
                    .collect::<PyResult<_>>()?;
                Ok(wire::ChordChain {
                    chain_id: name(&chain_id)?,
                    refined_span: span.extract()?,
                    base_start: lattice_point(&start)?,
                    direction: lattice_point(&direction)?,
                    assignments,
                })
            })
            .collect::<PyResult<_>>()?;
        Ok(wire::ChordBinding { refinement_power: power.extract()?, chains })
    })
}

/// `(full, bend, kinds, corners, neighbours)` (`envelope_prepared_wire.station_law_row`, MATERIALIZE schema 4); a neighbour face is
/// `(face id, patch id, vertex ids, positions)`, a position `(x, y, z)` or `None`.
fn read_station_law(pool: &Pool, obj: &Obj<'_>) -> PyResult<wire::StationLaw> {
    let [full, bend, kinds, corners, neighbours] = fields(obj, "station law")?;
    let neighbours = items(&neighbours)?
        .iter()
        .map(|face| {
            let [face_id, patch_id, vertices, positions] = fields(face, "neighbour face")?;
            let positions = items(&positions)?.iter().map(|point| optional(point, vector)).collect::<PyResult<_>>()?;
            let vertices = items(&vertices)?.iter().map(name).collect::<PyResult<_>>()?;
            Ok(wire::NeighbourFace { face_id: name(&face_id)?, patch_id: name(&patch_id)?, vertices, positions })
        })
        .collect::<PyResult<_>>()?;
    Ok(wire::StationLaw {
        full: full.extract()?,
        bend: pyobj::rat_from_number(pool, &bend)?,
        kinds: items(&kinds)?.iter().map(name).collect::<PyResult<_>>()?,
        corners: items(&corners)?.iter().map(name).collect::<PyResult<_>>()?,
        neighbours,
    })
}

/// `surface_notes_row` (SURFACE_NOTES_ON_WIRE_V1): `(outcome, text without the lift's note, ((outcome, token, text), ...), opposition)`, the
/// opposition line's place `(at, outcome, token)` or `None` (OPPOSITION_FACTS_ON_WIRE_V1).
fn surface_notes(obj: &Obj<'_>) -> PyResult<wire::SurfaceNotes> {
    let [outcome, head, after, opposition] = fields(obj, "surface notes")?;
    let after = items(&after)?
        .iter()
        .map(|line| {
            let [outcome, token, body] = fields(line, "surface note")?;
            Ok([text(&outcome)?, text(&token)?, text(&body)?])
        })
        .collect::<PyResult<_>>()?;
    let opposition = optional(&opposition, |row| {
        let [at, outcome, token] = fields(row, "opposition line")?;
        Ok(wire::OppositionLine { at: at.extract()?, outcome: text(&outcome)?, token: text(&token)? })
    })?;
    Ok(wire::SurfaceNotes { head: [text(&outcome)?, text(&head)?], after, opposition })
}

/// The row of `surface_notes` back.
fn notes_row<'py>(py: Python<'py>, notes: &wire::SurfaceNotes) -> PyResult<Obj<'py>> {
    let after = notes.after.iter().map(|line| tuple(py, line.iter().map(|item| string(py, item)).collect::<Vec<_>>())).collect::<PyResult<Vec<_>>>()?;
    let opposition = match &notes.opposition {
        Some(line) => tuple(py, [uint(py, line.at), string(py, &line.outcome), string(py, &line.token)])?,
        None => none(py),
    };
    tuple(py, [string(py, &notes.head[0]), string(py, &notes.head[1]), tuple(py, after)?, opposition])
}

/// `envelope_prepared_wire.opposed_row` (MATERIALIZE schema 8, OPPOSITION_FACTS_ON_WIRE_V1): `((triangle, vertex, worst, floor | None), ...)`.
fn read_opposed(obj: &Obj<'_>) -> PyResult<Vec<wire::OpposedTriangle>> {
    items(obj)?
        .iter()
        .map(|item| {
            let [triangle, vertex, worst, floor] = fields(item, "opposed triangle")?;
            Ok(wire::OpposedTriangle {
                triangle: name(&triangle)?,
                vertex: name(&vertex)?,
                worst: worst.extract()?,
                floor: optional(&floor, |value| value.extract())?,
            })
        })
        .collect()
}

/// `envelope_prepared_wire.surface_row` (MATERIALIZE schema 8, SURFACE_LIFT_ON_WIRE_V1, SURFACE_NOTES_ON_WIRE_V1): `None`, `("LIFT", scale,
/// triangles, degenerate, snapped, residual, collapsed, notes)` with a triangle `(name, chart, corners, normals | None, face)` and the notes of
/// `surface_notes`, `("REFUSED", outcome, detail)` or `("UNAVAILABLE", name)`.
fn read_surface(pool: &Pool, obj: &Obj<'_>) -> PyResult<Option<wire::SurfaceLift>> {
    if obj.is_none() {
        return Ok(None);
    }
    let row = items(obj)?;
    let kind = text(row.first().ok_or_else(|| refused("surface: an empty row"))?)?;
    Ok(Some(match (kind.as_str(), row.len()) {
        ("LIFT", 8) => {
            let triangles = items(&row[2])?
                .iter()
                .map(|triangle| {
                    let [triangle_name, chart, corners, normals, face] = fields(triangle, "surface triangle")?;
                    let [a, b, c] = fields(&chart, "chart")?;
                    let point = |item: &Obj<'_>| -> PyResult<(Rat, Rat)> {
                        let [x, y] = rats::<2>(pool, item, "chart point")?;
                        Ok((x, y))
                    };
                    let [p, q, r] = fields(&corners, "corners")?;
                    let normals = optional(&normals, |rows| {
                        let [first, second, third] = fields(rows, "normals")?;
                        Ok([vector(&first)?, vector(&second)?, vector(&third)?])
                    })?;
                    Ok(wire::SurfaceTriangle {
                        name: name(&triangle_name)?,
                        chart: [point(&a)?, point(&b)?, point(&c)?],
                        corners: [rats::<3>(pool, &p, "corner")?, rats::<3>(pool, &q, "corner")?, rats::<3>(pool, &r, "corner")?],
                        normals,
                        face: name(&face)?,
                    })
                })
                .collect::<PyResult<_>>()?;
            wire::SurfaceLift::Lift(wire::SurfaceFacts {
                scale: row[1].extract()?,
                triangles,
                degenerate: row[3].extract()?,
                snapped: row[4].extract()?,
                residual: pyobj::rat_from_number(pool, &row[5])?,
                collapsed: row[6].extract()?,
                notes: surface_notes(&row[7])?,
            })
        }
        ("REFUSED", 3) => wire::SurfaceLift::Refused { outcome: text(&row[1])?, detail: text(&row[2])? },
        ("UNAVAILABLE", 2) => wire::SurfaceLift::Unavailable(text(&row[1])?),
        (other, size) => return Err(refused(format!("surface: a row of the kind {other:.40} with {size} fields"))),
    }))
}

/// `(factorizations, squarefree, supports, primes)` (`envelope_prepared_wire.stations_memory_row`, STATIONS_MEMORY_ON_WIRE_V1): the fields of
/// `FactorizationMemoryDeltaV1`, integers as Python ints.
fn read_stations_memory(obj: &Obj<'_>) -> PyResult<wire::StationsMemory> {
    let [factorizations, squarefree, supports, primes] = fields(obj, "stations memory")?;
    let natural = |item: &Obj<'_>| pyobj::ubig_from_int(item);
    let naturals = |obj: &Obj<'_>| items(obj)?.iter().map(natural).collect::<PyResult<Vec<_>>>();
    let factorizations = items(&factorizations)?
        .iter()
        .map(|row| {
            let [key, pairs] = fields(row, "memory factorization")?;
            let pairs = items(&pairs)?
                .iter()
                .map(|pair| {
                    let [prime, power] = fields(pair, "memory factor")?;
                    Ok((natural(&prime)?, power.extract::<u64>()?))
                })
                .collect::<PyResult<_>>()?;
            Ok((natural(&key)?, pairs))
        })
        .collect::<PyResult<_>>()?;
    let squarefree = items(&squarefree)?
        .iter()
        .map(|row| {
            let [key, split] = fields(row, "memory squarefree split")?;
            let [outside, inside] = fields(&split, "memory squarefree split")?;
            Ok((natural(&key)?, (natural(&outside)?, natural(&inside)?)))
        })
        .collect::<PyResult<_>>()?;
    let supports = items(&supports)?
        .iter()
        .map(|row| {
            let [key, primes] = fields(row, "memory support")?;
            Ok((natural(&key)?, naturals(&primes)?))
        })
        .collect::<PyResult<_>>()?;
    Ok(wire::StationsMemory { factorizations, squarefree, supports, primes: naturals(&primes)? })
}

/// `(admission, stations, grid, chords, station_law, surface, opposed)`, the stations `(price, nested, table, spans, memory)`
/// (`envelope_prepared_wire.materialize_row`): every section carries its table (MATERIALIZE schema 2 on), so `None` is refused by name.
fn read_materialize(pool: &Pool, obj: &Obj<'_>) -> PyResult<wire::MaterializeFacts> {
    let [admission, stations, grid, chords, station_law, surface, opposed] = fields(obj, "materialize facts")?;
    if stations.is_none() {
        return Err(refused("stations: the MATERIALIZE facts carry no station table"));
    }
    let stations = {
        let row = &stations;
        let [price, nested, table, spans, memory] = fields(row, "stations")?;
        let price: Vec<u64> = items(&price)?.iter().map(|item| item.extract()).collect::<PyResult<_>>()?;
        let price: [u64; 6] = price.try_into().map_err(|_| refused("stations: six price articles"))?;
        let spans = items(&spans)?
            .iter()
            .map(|row| {
                let [region, by_span] = fields(row, "span map")?;
                let by_span = items(&by_span)?
                    .iter()
                    .map(|pair| {
                        let [span, chain] = fields(pair, "span")?;
                        Ok((quad(&span, "span")?, name(&chain)?))
                    })
                    .collect::<PyResult<_>>()?;
                Ok((name(&region)?, by_span))
            })
            .collect::<PyResult<_>>()?;
        wire::Stations { price, nested: texts(&nested)?, table: read_station_table(pool, &table)?, spans, memory: read_stations_memory(&memory)? }
    };
    Ok(wire::MaterializeFacts {
        admission: read_admission(pool, &admission)?,
        stations,
        grid: read_grid(pool, &grid)?,
        chords: read_chords(pool, &chords)?,
        station_law: read_station_law(pool, &station_law)?,
        surface: read_surface(pool, &surface)?,
        opposed: read_opposed(&opposed)?,
    })
}

/// The coverage program of a resident owner, with the support facts of `supports` when the owner itself was not bound from them.
fn program(owner: &OwnedDomain, supports: Option<&OwnedSupports>) -> PyResult<wire::CoverageProgram> {
    let facts = &owner.facts;
    let Some((topology, operand)) = &facts.topology else {
        return Err(refused("the owner carries no topology facts"));
    };
    let mut support_facts = facts.supports.clone();
    if let Some(supports) = supports {
        check_process(supports.pid)?;
        let same = |left: &Option<Arc<[u8]>>, right: &Option<Arc<[u8]>>| left.as_deref() == right.as_deref();
        if supports.facts.sources != facts.sources || !same(&supports.facts.geometry, &facts.geometry) {
            return Err(refused("the supports were not prepared from the owner's geometry"));
        }
        if support_facts.is_some() && !same(&support_facts, &supports.facts.supports) {
            return Err(refused("the owner and the supports name two support facts"));
        }
        support_facts = supports.facts.supports.clone();
    }
    Ok(wire::CoverageProgram {
        sources: facts.sources.to_vec(),
        geometry: facts.geometry.as_deref().map(<[u8]>::to_vec),
        supports: support_facts.as_deref().map(<[u8]>::to_vec),
        topology: topology.to_vec(),
        operand: *operand,
    })
}

/// The wire of one prepared domain. `rows` is `(identity, budget, regions, frame, plan, snapshot, recovery, materialize)` in the shape
/// [`PreparedWire::rows`] gives back; `supports` is the resident support owner of the chart (`SupportView.owner`), if any.
#[pyfunction]
#[pyo3(signature = (owner, supports, fraction, sqrt_sum, rows))]
pub fn prepared_wire_encode_v1<'py>(
    py: Python<'py>,
    owner: PyRef<'_, OwnedDomain>,
    supports: Option<PyRef<'_, OwnedSupports>>,
    fraction: &Obj<'py>,
    sqrt_sum: &Obj<'py>,
    rows: &Obj<'py>,
) -> PyResult<Bound<'py, PyBytes>> {
    check_process(owner.pid)?;
    let pool = Pool::new(py, fraction, sqrt_sum, pyobj::process_mode())?;
    let [identity, budget, regions, frame, plan, snapshot, recovery, materialize] = fields(rows, "prepared rows")?;
    let recovery = optional(&recovery, |recovery| {
        let [snapshot, request] = fields(recovery, "recovery")?;
        Ok(wire::Recovery { snapshot: snapshot.extract()?, request: request.extract()? })
    })?;
    let value = wire::PreparedDomainV1 {
        identity: read_identity(&identity, &budget)?,
        program: program(&owner, supports.as_deref())?,
        regions: items(&regions)?.iter().map(|region| read_region(&pool, region)).collect::<PyResult<_>>()?,
        frame: read_frame(&pool, &frame)?,
        plan: read_plan(&pool, &plan)?,
        snapshot: read_snapshot(&snapshot)?,
        recovery,
        materialize: optional(&materialize, |row| read_materialize(&pool, row))?,
    };
    let bytes = py.detach(|| wire::encode(&value)).map_err(named)?;
    Ok(PyBytes::new(py, &bytes))
}

/// PREPARED_WIRE_REFUSAL_V1: the wire of a preparation PREPARE refused, `(outcome, detail)` as the domain's answer reads them
/// (`admit_domain`: `preparation:<outcome>[: <detail>]`). A refusal its reader would refuse (no outcome, `EXACT`) is
/// `PREPARED_WIRE_SECTION_MALFORMED`.
#[pyfunction]
pub fn prepared_wire_refusal_encode_v1<'py>(py: Python<'py>, outcome: &str, detail: &str) -> PyResult<Bound<'py, PyBytes>> {
    let refusal = wire::PreparationRefusalV1 { outcome: outcome.to_owned(), detail: detail.to_owned() };
    let bytes = wire::encode_refusal(&refusal).map_err(named)?;
    Ok(PyBytes::new(py, &bytes))
}

/// PREPARED_WIRE_REFUSAL_V1: what a wire carries, read without the tick - `(outcome, detail)` of a refusal wire, `None` for the wire of a
/// prepared domain; a wire that decodes as neither is a `ValueError` by its `PREPARED_WIRE_*` name.
#[pyfunction]
pub fn prepared_wire_refusal_decode_v1(py: Python<'_>, data: &[u8]) -> PyResult<Option<(String, String)>> {
    match py.detach(|| wire::decode_wire(data)).map_err(named)? {
        wire::Wire::Refused(refusal) => Ok(Some((refusal.outcome, refusal.detail))),
        wire::Wire::Prepared(_) => Ok(None),
    }
}

// ---- the decoded wire ------------------------------------------------------------------------------------------

/// A decoded wire: the plain Rust value, readable as the rows it was encoded from and as the resident program it carries.
#[pyclass(frozen, module = "cftuv_native._core")]
pub struct PreparedWire {
    value: Arc<wire::PreparedDomainV1>,
}

#[pyfunction]
pub fn prepared_wire_decode_v1(py: Python<'_>, data: &[u8]) -> PyResult<PreparedWire> {
    let value = py.detach(|| wire::decode(data)).map_err(named)?;
    Ok(PreparedWire { value: Arc::new(value) })
}

fn none(py: Python<'_>) -> Obj<'_> {
    py.None().into_bound(py)
}

fn string<'py>(py: Python<'py>, text: &str) -> Obj<'py> {
    PyString::new(py, text).into_any()
}

fn tuple<'py>(py: Python<'py>, items: impl IntoIterator<Item = Obj<'py>>) -> PyResult<Obj<'py>> {
    Ok(PyTuple::new(py, items.into_iter().collect::<Vec<_>>())?.into_any())
}

fn strings<'py, S: AsRef<str>>(py: Python<'py>, texts: &[S]) -> PyResult<Obj<'py>> {
    tuple(py, texts.iter().map(|item| string(py, item.as_ref())))
}

fn int<'py>(py: Python<'py>, value: i64) -> Obj<'py> {
    PyInt::new(py, value).into_any()
}

fn uint<'py>(py: Python<'py>, value: u64) -> Obj<'py> {
    PyInt::new(py, value).into_any()
}

fn float3<'py>(py: Python<'py>, value: &[f64; 3]) -> PyResult<Obj<'py>> {
    tuple(py, value.iter().map(|item| PyFloat::new(py, *item).into_any()))
}

fn edge_key<'py>(py: Python<'py>, key: &[i64]) -> PyResult<Obj<'py>> {
    tuple(py, key.iter().map(|item| int(py, *item)))
}

fn fraction<'py>(py: Python<'py>, pool: &Pool, value: &Rat) -> PyResult<Obj<'py>> {
    pyobj::fraction_from_rat(py, pool, value)
}

fn fractions<'py>(py: Python<'py>, pool: &Pool, values: &[Rat]) -> PyResult<Obj<'py>> {
    tuple(py, values.iter().map(|item| fraction(py, pool, item)).collect::<PyResult<Vec<_>>>()?)
}

fn face_row<'py>(py: Python<'py>, pool: &Pool, face: &wire::Face) -> PyResult<Obj<'py>> {
    let points = face
        .points
        .iter()
        .map(|(x, y)| tuple(py, [pyobj::fresh_sqrt_sum_to_py(py, pool, x)?, pyobj::fresh_sqrt_sum_to_py(py, pool, y)?]))
        .collect::<PyResult<Vec<_>>>()?;
    let line = match &face.line {
        Some(line) => fractions(py, pool, &[line.a.clone(), line.b.clone(), line.c.clone(), line.q.clone()])?,
        None => none(py),
    };
    tuple(
        py,
        [
            edge_key(py, &face.owner)?,
            tuple(py, [int(py, face.source_start.0), int(py, face.source_start.1)])?,
            tuple(py, [int(py, face.source_end.0), int(py, face.source_end.1)])?,
            tuple(py, points)?,
            pyobj::fresh_sqrt_sum_to_py(py, pool, &face.doubled_area)?,
            line,
        ],
    )
}

fn region_row<'py>(py: Python<'py>, pool: &Pool, region: &wire::Region) -> PyResult<Obj<'py>> {
    let opt_string = |value: &Option<String>| value.as_deref().map_or_else(|| none(py), |item| string(py, item));
    let keys = |values: &[Vec<i64>]| -> PyResult<Obj<'py>> { tuple(py, values.iter().map(|key| edge_key(py, key)).collect::<PyResult<Vec<_>>>()?) };
    let owners = region.owner_by_edge.iter().map(|(key, spec)| tuple(py, [edge_key(py, key)?, string(py, spec)])).collect::<PyResult<Vec<_>>>()?;
    let corners = region
        .degraded_miter_corners
        .iter()
        .map(|corner| {
            let anchor = match &corner.anchor {
                Some((x, y)) => fractions(py, pool, &[x.clone(), y.clone()])?,
                None => none(py),
            };
            tuple(py, [string(py, &corner.envelope_spec_id), string(py, &corner.corner_relation_id), anchor, string(py, &corner.reason)])
        })
        .collect::<PyResult<Vec<_>>>()?;
    let crowded = match &region.crowded_chains {
        Some(counts) => tuple(py, counts.iter().map(|count| uint(py, *count)))?,
        None => none(py),
    };
    let spec_ids = match &region.face_spec_ids {
        Some(ids) => strings(py, ids)?,
        None => none(py),
    };
    let partition = match &region.partition {
        Some(partition) => tuple(
            py,
            [
                string(py, &partition.outcome),
                tuple(py, partition.faces.iter().map(|face| face_row(py, pool, face)).collect::<PyResult<Vec<_>>>()?)?,
                pyobj::fresh_sqrt_sum_to_py(py, pool, &partition.doubled_area)?,
                pyobj::int_of_ibig(py, &partition.polygon_doubled_area)?,
                string(py, &partition.detail),
            ],
        )?,
        None => none(py),
    };
    tuple(
        py,
        [
            string(py, &region.region_id),
            string(py, &region.bridge_outcome),
            opt_string(&region.skeleton_outcome),
            opt_string(&region.face_outcome),
            tuple(py, owners)?,
            keys(&region.wall_spans)?,
            uint(py, region.wall_edge_count),
            keys(&region.ambiguous_owner_spans)?,
            tuple(py, corners)?,
            crowded,
            spec_ids,
            partition,
        ],
    )
}

fn frame_row<'py>(py: Python<'py>, pool: &Pool, frame: &wire::Frame) -> PyResult<Obj<'py>> {
    let coordinates = frame
        .coordinates
        .iter()
        .map(|(id, x, y)| tuple(py, [string(py, id), fraction(py, pool, x)?, fraction(py, pool, y)?]))
        .collect::<PyResult<Vec<_>>>()?;
    tuple(
        py,
        [
            string(py, &frame.kind),
            string(py, &frame.chart_orientation),
            fractions(py, pool, &frame.origin)?,
            fractions(py, pool, &frame.basis_a)?,
            fractions(py, pool, &frame.basis_b)?,
            fractions(py, pool, &frame.gram)?,
            fractions(py, pool, &frame.inverse_gram)?,
            frame.plane_normal.as_ref().map_or_else(|| Ok(none(py)), |normal| float3(py, normal))?,
            frame.source_normal.as_ref().map_or_else(|| Ok(none(py)), |normal| float3(py, normal))?,
            frame.lattice_scale.as_ref().map_or_else(|| Ok(none(py)), |scale| fraction(py, pool, scale))?,
            tuple(py, coordinates)?,
        ],
    )
}

fn law_value<'py>(py: Python<'py>, pool: &Pool, law: &wire::Law) -> PyResult<Obj<'py>> {
    Ok(match law {
        wire::Law::Str(text) => string(py, text),
        wire::Law::Value(Value::None) => none(py),
        wire::Law::Value(Value::Bool(flag)) => PyBool::new(py, *flag).to_owned().into_any(),
        wire::Law::Value(Value::Int(value)) => pyobj::int_of_ibig(py, value)?,
        wire::Law::Value(Value::Frac(value)) => fraction(py, pool, value)?,
        wire::Law::Value(Value::Float(value)) => PyFloat::new(py, *value).into_any(),
        wire::Law::Value(other) => return Err(named(format!("PREPARED_WIRE_LAW_UNSUPPORTED: {other:?}"))),
    })
}

fn plan_row<'py>(py: Python<'py>, pool: &Pool, plan: &wire::PlanFacts) -> PyResult<Obj<'py>> {
    let laws = plan.laws.iter().map(|(name, law)| tuple(py, [string(py, name), law_value(py, pool, law)?])).collect::<PyResult<Vec<_>>>()?;
    let strips = plan.strips.iter().map(|(spec, use_id, component)| tuple(py, [string(py, spec), string(py, use_id), string(py, component)])).collect::<PyResult<Vec<_>>>()?;
    let inert = plan.inert_face_pairs.iter().map(|(first, second)| tuple(py, [string(py, first), string(py, second)])).collect::<PyResult<Vec<_>>>()?;
    let counters = plan.shell_counters.iter().map(|(name, count)| tuple(py, [string(py, name), int(py, *count)])).collect::<PyResult<Vec<_>>>()?;
    tuple(py, [tuple(py, laws)?, tuple(py, strips)?, strings(py, &plan.free_vertices)?, tuple(py, inert)?, tuple(py, counters)?, strings(py, &plan.shell_lines)?])
}

fn snapshot_row<'py>(py: Python<'py>, facts: &wire::SnapshotFacts) -> PyResult<Obj<'py>> {
    let vertices = facts
        .vertices
        .iter()
        .map(|(id, position)| tuple(py, [string(py, id), position.as_ref().map_or_else(|| Ok(none(py)), |position| float3(py, position))?]))
        .collect::<PyResult<Vec<_>>>()?;
    let edges = facts.edges.iter().map(|(id, a, b)| tuple(py, [string(py, id), string(py, a), string(py, b)])).collect::<PyResult<Vec<_>>>()?;
    let faces = facts
        .faces
        .iter()
        .map(|(face, normal)| tuple(py, [string(py, &face.face_id), string(py, &face.patch_id), strings(py, &face.vertex_cycle)?, strings(py, &face.edge_cycle)?, float3(py, normal)?]))
        .collect::<PyResult<Vec<_>>>()?;
    let chains = facts
        .chains
        .iter()
        .map(|chain| tuple(py, [string(py, &chain.chain_id), PyBool::new(py, chain.closed).to_owned().into_any(), strings(py, &chain.vertices)?, strings(py, &chain.edges)?]))
        .collect::<PyResult<Vec<_>>>()?;
    let uses = facts
        .uses
        .iter()
        .map(|item| {
            let loop_id = item.loop_id.as_deref().map_or_else(|| none(py), |id| string(py, id));
            tuple(py, [string(py, &item.use_id), string(py, &item.chain_id), string(py, &item.owner_patch_id), string(py, &item.patch_domain_id), loop_id, string(py, &item.orientation)])
        })
        .collect::<PyResult<Vec<_>>>()?;
    let loops = facts
        .loops
        .iter()
        .map(|item| tuple(py, [string(py, &item.loop_id), string(py, &item.patch_domain_id), string(py, &item.kind), strings(py, &item.uses)?]))
        .collect::<PyResult<Vec<_>>>()?;
    tuple(py, [tuple(py, vertices)?, tuple(py, edges)?, tuple(py, faces)?, tuple(py, chains)?, tuple(py, uses)?, tuple(py, loops)?])
}

fn opt_string<'py, S: std::ops::Deref<Target = str>>(py: Python<'py>, value: &Option<S>) -> Obj<'py> {
    value.as_deref().map_or_else(|| none(py), |item| string(py, item))
}

fn pair_row<'py>(py: Python<'py>, first: &str, second: &str) -> PyResult<Obj<'py>> {
    tuple(py, [string(py, first), string(py, second)])
}

fn opt_pair<'py>(py: Python<'py>, value: &Option<(String, String)>) -> PyResult<Obj<'py>> {
    value.as_ref().map_or_else(|| Ok(none(py)), |(first, second)| pair_row(py, first, second))
}

fn pairs_row<'py>(py: Python<'py>, rows: &[(wire::Name, wire::Name)]) -> PyResult<Obj<'py>> {
    tuple(py, rows.iter().map(|(first, second)| pair_row(py, first, second)).collect::<PyResult<Vec<_>>>()?)
}

fn text_rows_row<'py, const N: usize>(py: Python<'py>, rows: &[[wire::Name; N]]) -> PyResult<Obj<'py>> {
    tuple(py, rows.iter().map(|row| strings(py, row)).collect::<PyResult<Vec<_>>>()?)
}

fn node_row<'py>(py: Python<'py>, node: &wire::Node) -> PyResult<Obj<'py>> {
    tuple(py, [int(py, node.0), int(py, node.1)])
}

fn admission_row<'py>(py: Python<'py>, pool: &Pool, admission: &wire::Admission) -> PyResult<Obj<'py>> {
    let stretch = match &admission.stretch {
        Some(item) => tuple(
            py,
            [
                string(py, &item.law),
                fraction(py, pool, &item.budget)?,
                uint(py, item.measured),
                uint(py, item.outside),
                opt_string(py, &item.first_outside),
                opt_string(py, &item.worst),
                fraction(py, pool, &item.worst_band_squared_upper)?,
                uint(py, item.degenerate),
                uint(py, item.flipped),
                opt_string(py, &item.first_flipped),
            ],
        )?,
        None => none(py),
    };
    let width = match &admission.width {
        Some(item) => tuple(
            py,
            [
                string(py, &item.law),
                fraction(py, pool, &item.budget)?,
                fraction(py, pool, &item.min_cos_squared)?,
                uint(py, item.measured),
                opt_pair(py, &item.worst)?,
                uint(py, item.degenerate),
                opt_string(py, &item.first_degenerate),
                uint(py, item.folded),
                opt_pair(py, &item.first_folded)?,
            ],
        )?,
        None => none(py),
    };
    tuple(
        py,
        [
            PyBool::new(py, admission.planar_metric).to_owned().into_any(),
            string(py, &admission.certificate),
            opt_string(py, &admission.planarity),
            stretch,
            uint(py, admission.boundary_overlaps),
            width,
        ],
    )
}

fn station_table_row<'py>(py: Python<'py>, pool: &Pool, table: &wire::StationTable) -> PyResult<Obj<'py>> {
    let sum = |value: &cftuv_core::sqrt_sum::SqrtSum| pyobj::fresh_sqrt_sum_to_py(py, pool, value);
    let runs = table
        .runs
        .iter()
        .map(|run| {
            tuple(
                py,
                [
                    string(py, &run.run_id),
                    string(py, &run.chain_id),
                    string(py, &run.chain_use_id),
                    int(py, run.run_index),
                    node_row(py, &run.origin)?,
                    node_row(py, &run.direction)?,
                    sum(&run.s_origin)?,
                    sum(&run.inverse_length)?,
                    fractions(py, pool, &[run.covector.0.clone(), run.covector.1.clone()])?,
                    strings(py, &run.physical_edge_ids)?,
                    strings(py, &run.lineage_ids)?,
                ],
            )
        })
        .collect::<PyResult<Vec<_>>>()?;
    let edges = table
        .edges
        .iter()
        .map(|edge| {
            tuple(
                py,
                [
                    string(py, &edge.region_id),
                    edge_key(py, &edge.key)?,
                    string(py, &edge.run_id),
                    string(py, &edge.chain_id),
                    string(py, &edge.chain_use_id),
                    string(py, &edge.physical_edge_id),
                    node_row(py, &edge.start)?,
                    node_row(py, &edge.end)?,
                    opt_string(py, &edge.start_vertex_id),
                    opt_string(py, &edge.end_vertex_id),
                    PyBool::new(py, edge.along_chain_use).to_owned().into_any(),
                ],
            )
        })
        .collect::<PyResult<Vec<_>>>()?;
    let at = |(region, node): &(wire::Name, wire::Node)| tuple(py, [string(py, region), node_row(py, node)?]);
    let corners = table
        .corners
        .iter()
        .map(|(key, found)| {
            let found = found
                .iter()
                .map(|corner| {
                    tuple(
                        py,
                        [
                            string(py, &corner.region_id),
                            node_row(py, &corner.node)?,
                            opt_string(py, &corner.vertex_id),
                            edge_key(py, &corner.incoming)?,
                            edge_key(py, &corner.outgoing)?,
                        ],
                    )
                })
                .collect::<PyResult<Vec<_>>>()?;
            tuple(py, [at(key)?, tuple(py, found)?])
        })
        .collect::<PyResult<Vec<_>>>()?;
    let nodes = table.node_vertex_ids.iter().map(|(key, vertex)| tuple(py, [at(key)?, opt_string(py, vertex)])).collect::<PyResult<Vec<_>>>()?;
    let counters = table.counters.iter().map(|(name, count)| tuple(py, [string(py, name), int(py, *count)])).collect::<PyResult<Vec<_>>>()?;
    let joins = table
        .joins
        .iter()
        .map(|((first, second), station)| tuple(py, [pair_row(py, first, second)?, sum(station)?]))
        .collect::<PyResult<Vec<_>>>()?;
    tuple(
        py,
        [
            int(py, table.scale),
            fractions(py, pool, &table.gram)?,
            tuple(py, runs)?,
            tuple(py, edges)?,
            tuple(py, corners)?,
            tuple(py, nodes)?,
            strings(py, &table.unnamed_chain_ids)?,
            strings(py, &table.restart_chain_ids)?,
            tuple(py, counters)?,
            pairs_row(py, &table.skips)?,
            pairs_row(py, &table.flow_of_run)?,
            tuple(py, joins)?,
            pairs_row(py, &table.frame_of_run)?,
            text_rows_row(py, &table.cuts)?,
            text_rows_row(py, &table.same_chain_joins)?,
            text_rows_row(py, &table.plan_joins)?,
            strings(py, &table.fold_miters)?,
            strings(py, &table.density_zero_miters)?,
        ],
    )
}

fn materialize_row<'py>(py: Python<'py>, pool: &Pool, facts: &wire::MaterializeFacts) -> PyResult<Obj<'py>> {
    let stations = &facts.stations;
    let spans = stations
        .spans
        .iter()
        .map(|(region, by_span)| {
            let by_span = by_span.iter().map(|(span, chain)| tuple(py, [edge_key(py, span)?, string(py, chain)])).collect::<PyResult<Vec<_>>>()?;
            tuple(py, [string(py, region), tuple(py, by_span)?])
        })
        .collect::<PyResult<Vec<_>>>()?;
    let stations = tuple(
        py,
        [
            tuple(py, stations.price.iter().map(|article| uint(py, *article)))?,
            strings(py, &stations.nested)?,
            station_table_row(py, pool, &stations.table)?,
            tuple(py, spans)?,
            stations_memory_row(py, &stations.memory)?,
        ],
    )?;
    let step = match &facts.grid.window_step {
        Some(step) => fraction(py, pool, step)?,
        None => none(py),
    };
    let grid = tuple(py, [step, strings(py, &facts.grid.snap_notes)?])?;
    let chords = chords_row(py, pool, facts.chords.as_ref())?;
    let surface = surface_row(py, pool, facts.surface.as_ref())?;
    let opposed = facts
        .opposed
        .iter()
        .map(|item| {
            let floor = match item.floor {
                Some(floor) => PyFloat::new(py, floor).into_any(),
                None => none(py),
            };
            tuple(py, [string(py, &item.triangle), string(py, &item.vertex), PyFloat::new(py, item.worst).into_any(), floor])
        })
        .collect::<PyResult<Vec<_>>>()?;
    let parts = [admission_row(py, pool, &facts.admission)?, stations, grid, chords, station_law_row(py, pool, &facts.station_law)?, surface, tuple(py, opposed)?];
    tuple(py, parts)
}

/// The row of `read_stations_memory` back (STATIONS_MEMORY_ON_WIRE_V1).
fn stations_memory_row<'py>(py: Python<'py>, memory: &wire::StationsMemory) -> PyResult<Obj<'py>> {
    let naturals = |values: &[UBig]| -> PyResult<Obj<'py>> { tuple(py, values.iter().map(|value| pyobj::int_of_ubig(py, value)).collect::<PyResult<Vec<_>>>()?) };
    let factorizations = memory
        .factorizations
        .iter()
        .map(|(key, pairs)| {
            let pairs = pairs.iter().map(|(prime, power)| tuple(py, [pyobj::int_of_ubig(py, prime)?, uint(py, *power)])).collect::<PyResult<Vec<_>>>()?;
            tuple(py, [pyobj::int_of_ubig(py, key)?, tuple(py, pairs)?])
        })
        .collect::<PyResult<Vec<_>>>()?;
    let squarefree = memory
        .squarefree
        .iter()
        .map(|(key, (outside, inside))| {
            tuple(py, [pyobj::int_of_ubig(py, key)?, tuple(py, [pyobj::int_of_ubig(py, outside)?, pyobj::int_of_ubig(py, inside)?])?])
        })
        .collect::<PyResult<Vec<_>>>()?;
    let supports = memory.supports.iter().map(|(key, primes)| tuple(py, [pyobj::int_of_ubig(py, key)?, naturals(primes)?])).collect::<PyResult<Vec<_>>>()?;
    tuple(py, [tuple(py, factorizations)?, tuple(py, squarefree)?, tuple(py, supports)?, naturals(&memory.primes)?])
}

/// The row of `read_surface` back (SURFACE_LIFT_ON_WIRE_V1).
fn surface_row<'py>(py: Python<'py>, pool: &Pool, surface: Option<&wire::SurfaceLift>) -> PyResult<Obj<'py>> {
    let Some(surface) = surface else {
        return Ok(none(py));
    };
    match surface {
        wire::SurfaceLift::Lift(facts) => {
            let triangles = facts
                .triangles
                .iter()
                .map(|triangle| {
                    let chart = triangle.chart.iter().map(|(x, y)| tuple(py, [fraction(py, pool, x)?, fraction(py, pool, y)?])).collect::<PyResult<Vec<_>>>()?;
                    let corners = triangle.corners.iter().map(|corner| fractions(py, pool, corner)).collect::<PyResult<Vec<_>>>()?;
                    let normals = match &triangle.normals {
                        Some(rows) => tuple(py, rows.iter().map(|row| float3(py, row)).collect::<PyResult<Vec<_>>>()?)?,
                        None => none(py),
                    };
                    tuple(py, [string(py, &triangle.name), tuple(py, chart)?, tuple(py, corners)?, normals, string(py, &triangle.face)])
                })
                .collect::<PyResult<Vec<_>>>()?;
            let parts = [
                string(py, "LIFT"),
                int(py, facts.scale),
                tuple(py, triangles)?,
                uint(py, facts.degenerate),
                uint(py, facts.snapped),
                fraction(py, pool, &facts.residual)?,
                uint(py, facts.collapsed),
                notes_row(py, &facts.notes)?,
            ];
            tuple(py, parts)
        }
        wire::SurfaceLift::Refused { outcome, detail } => tuple(py, [string(py, "REFUSED"), string(py, outcome), string(py, detail)]),
        wire::SurfaceLift::Unavailable(name) => tuple(py, [string(py, "UNAVAILABLE"), string(py, name)]),
    }
}

fn station_law_row<'py>(py: Python<'py>, pool: &Pool, law: &wire::StationLaw) -> PyResult<Obj<'py>> {
    let neighbours = law
        .neighbours
        .iter()
        .map(|face| {
            let positions = face
                .positions
                .iter()
                .map(|point| match point {
                    Some(point) => float3(py, point),
                    None => Ok(none(py)),
                })
                .collect::<PyResult<Vec<_>>>()?;
            tuple(py, [string(py, &face.face_id), string(py, &face.patch_id), strings(py, &face.vertices)?, tuple(py, positions)?])
        })
        .collect::<PyResult<Vec<_>>>()?;
    let full = PyBool::new(py, law.full).to_owned().into_any();
    tuple(py, [full, fraction(py, pool, &law.bend)?, strings(py, &law.kinds)?, strings(py, &law.corners)?, tuple(py, neighbours)?])
}

fn chords_row<'py>(py: Python<'py>, pool: &Pool, binding: Option<&wire::ChordBinding>) -> PyResult<Obj<'py>> {
    let Some(binding) = binding else {
        return Ok(none(py));
    };
    let chains = binding
        .chains
        .iter()
        .map(|chain| {
            let assignments = chain
                .assignments
                .iter()
                .map(|item| {
                    let parts = [int(py, item.ordinal), string(py, &item.vertex_id), fraction(py, pool, &item.projection)?, int(py, item.selected), node_row(py, &item.node)?];
                    tuple(py, parts)
                })
                .collect::<PyResult<Vec<_>>>()?;
            let parts = [string(py, &chain.chain_id), int(py, chain.refined_span), node_row(py, &chain.base_start)?, node_row(py, &chain.direction)?, tuple(py, assignments)?];
            tuple(py, parts)
        })
        .collect::<PyResult<Vec<_>>>()?;
    tuple(py, [uint(py, u64::from(binding.refinement_power)), tuple(py, chains)?])
}
fn program_facts(program: &wire::CoverageProgram) -> ProgramFacts {
    ProgramFacts {
        sources: Arc::from(program.sources.as_slice()),
        geometry: program.geometry.as_deref().map(Arc::from),
        supports: program.supports.as_deref().map(Arc::from),
        topology: Some((Arc::from(program.topology.as_slice()), program.operand)),
    }
}

#[pymethods]
impl PreparedWire {
    pub fn patch_domain_id(&self) -> String {
        self.value.identity.patch_domain_id.clone()
    }

    /// The rows the wire was encoded from: `(identity, budget, regions, frame, plan, snapshot, recovery, materialize)`.
    pub fn rows<'py>(&self, py: Python<'py>, fraction: &Obj<'py>, sqrt_sum: &Obj<'py>) -> PyResult<Obj<'py>> {
        let pool = Pool::new(py, fraction, sqrt_sum, pyobj::process_mode())?;
        let value = &self.value;
        let identity = &value.identity;
        let identity_row = tuple(
            py,
            [
                string(py, &identity.patch_domain_id),
                string(py, &identity.owner_patch_id),
                string(py, &identity.source_revision),
                string(py, &identity.decal_request_id),
                string(py, &identity.code_identity),
                strings(py, &identity.orders)?,
            ],
        )?;
        let budget = match &identity.budget {
            Some(budget) => tuple(
                py,
                [
                    string(py, &budget.mode),
                    budget.cap.map_or_else(|| none(py), |cap| uint(py, cap)),
                    string(py, &budget.stage),
                    string(py, &budget.domain_id),
                    string(py, &budget.superlevel),
                    tuple(py, budget.spent.iter().map(|article| uint(py, *article)))?,
                ],
            )?,
            None => none(py),
        };
        let regions = value.regions.iter().map(|region| region_row(py, &pool, region)).collect::<PyResult<Vec<_>>>()?;
        let recovery = match &value.recovery {
            Some(recovery) => tuple(py, [PyBytes::new(py, &recovery.snapshot).into_any(), PyBytes::new(py, &recovery.request).into_any()])?,
            None => none(py),
        };
        let materialize = value.materialize.as_ref().map_or_else(|| Ok(none(py)), |facts| materialize_row(py, &pool, facts))?;
        tuple(
            py,
            [
                identity_row,
                budget,
                tuple(py, regions)?,
                frame_row(py, &pool, &value.frame)?,
                plan_row(py, &pool, &value.plan)?,
                snapshot_row(py, &value.snapshot)?,
                recovery,
                materialize,
            ],
        )
    }

    /// The coverage program replayed in Rust from the wire's facts, as resident handles of this process: `(OwnedDomain, OwnedSupports | None)`.
    pub fn program(&self, py: Python<'_>) -> PyResult<(OwnedDomain, Option<OwnedSupports>)> {
        let program = &self.value.program;
        let replayed = py.detach(|| program.replay()).map_err(named)?;
        let facts = program_facts(program);
        let pid = std::process::id();
        let supports = replayed.supports.map(|prepared| OwnedSupports { prepared, pid, facts: facts.clone() });
        let owner = OwnedDomain { faces: Default::default(), domain: Arc::new(replayed.domain), pid, facts };
        Ok((owner, supports))
    }
}

/// The measurement of a batch of wires (PREPARED_DOMAIN_WIRE_V1): every wire decoded, and replayed when `replay`, with no Python object between
/// them: `(decoded, replayed, refusals as (index, name and detail), decode nanoseconds, replay nanoseconds)`.
#[pyfunction]
#[allow(clippy::type_complexity)]
pub fn prepared_wire_decode_all_v1(py: Python<'_>, wires: Vec<Bound<'_, PyBytes>>, replay: bool) -> (usize, usize, Vec<(usize, String)>, u64, u64) {
    let slices: Vec<&[u8]> = wires.iter().map(|item| item.as_bytes()).collect();
    py.detach(|| {
        let (mut decoded, mut replayed, mut refusals, mut decode_nanos, mut replay_nanos) = (0, 0, Vec::new(), 0u64, 0u64);
        for (index, bytes) in slices.iter().enumerate() {
            let started = Instant::now();
            let value = wire::decode(bytes);
            decode_nanos += u64::try_from(started.elapsed().as_nanos()).unwrap_or(u64::MAX);
            let value = match value {
                Ok(value) => value,
                Err(refusal) => {
                    refusals.push((index, refusal.to_string()));
                    continue;
                }
            };
            decoded += 1;
            if replay {
                let started = Instant::now();
                let program = value.program.replay();
                replay_nanos += u64::try_from(started.elapsed().as_nanos()).unwrap_or(u64::MAX);
                match program {
                    Ok(_) => replayed += 1,
                    Err(refusal) => refusals.push((index, refusal.to_string())),
                }
            }
        }
        (decoded, replayed, refusals, decode_nanos, replay_nanos)
    })
}
