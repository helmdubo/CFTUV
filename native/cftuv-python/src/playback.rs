//! One frame crosses the language boundary. Geometry and verification history stay
//! under the same immutable handle until the host accepts a later frame.
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::sync::mpsc::{channel, Receiver, TryRecvError};
use std::sync::{
    atomic::{AtomicBool, Ordering},
    Arc, Mutex,
};

use cftuv_session::contour::Contour;
use cftuv_session::frame_mesh::Law;
use cftuv_session::playback::cold::ColdRequest;
use cftuv_session::playback::rim;
use cftuv_session::playback::{Frame, Refresh, Seed, StartPlayback};
use cftuv_tick::engine::panic_name;
use cftuv_tick::export::snapshot::Request;
use cftuv_tick::{AlphaInterval, Certificate, DomainTickBuffers};
use pyo3::exceptions::{PyRuntimeError, PyValueError};
use pyo3::prelude::*;
use pyo3::types::{PyBytes, PyDict};

use crate::engine_session::EngineSessionV1;
use crate::mesh_assembly::bytes_of;
use crate::tick_batch::{batch_policy, checked_threads, pool_of};

mod owner;
use owner::FrameOwner;

type PyValue<'py> = Bound<'py, PyAny>;
type Ratio = Option<[i64; 2]>;
type PolicyFacts = (String, Vec<String>, String, Option<u8>, Ratio, Ratio, Ratio);
type Facts = (
    String,
    Option<String>,
    String,
    Vec<String>,
    String,
    Option<u8>,
    Ratio,
    Ratio,
    Ratio,
);
type Source<'py> = (
    Option<String>,
    Option<String>,
    PyValue<'py>,
    Option<Bound<'py, PyBytes>>,
);

fn slopes(row: &PyValue<'_>, name: &str) -> PyResult<Vec<f64>> {
    let column = row.getattr(name)?;
    if column.hasattr("tobytes")? && column.getattr("typecode")?.extract::<char>()? == 'd' {
        let raw = column.call_method0("tobytes")?;
        let data = raw.cast::<PyBytes>()?.as_bytes();
        if !data.len().is_multiple_of(8) {
            return Err(PyValueError::new_err("PLAYBACK_COLUMN_SIZE"));
        }
        Ok(data
            .chunks_exact(8)
            .map(|chunk| f64::from_ne_bytes(chunk.try_into().expect("eight bytes")))
            .collect())
    } else {
        column.extract()
    }
}

fn seed((main, retry, row, data): Source<'_>) -> PyResult<Seed> {
    let interval = row.getattr("alpha_interval")?;
    let alpha_interval = if interval.is_none() {
        None
    } else {
        Some(AlphaInterval {
            status: interval.getattr("status")?.extract()?,
            reason: interval.getattr("reason")?.extract()?,
            alpha: interval.getattr("alpha")?.extract()?,
            low: interval.getattr("low")?.extract()?,
            high: interval.getattr("high")?.extract()?,
            events: interval.getattr("events")?.extract()?,
            clip_events: interval.getattr("clip_events")?.extract()?,
        })
    };
    let c = row.getattr("parametric")?;
    let certificate = if c.is_none() {
        None
    } else {
        Some(Certificate {
            law: c.getattr("law")?.extract()?,
            alpha_numerator: c.getattr("alpha")?.getattr("numerator")?.str()?.extract()?,
            alpha_denominator: c
                .getattr("alpha")?
                .getattr("denominator")?
                .str()?
                .extract()?,
            scale: c.getattr("scale")?.str()?.extract()?,
            markers: c.getattr("markers")?.extract()?,
            detail: c.getattr("detail")?.extract()?,
            vertex_count: c.getattr("vertex_count")?.extract()?,
            loop_count: c.getattr("loop_count")?.extract()?,
            position_slopes: slopes(&c, "position_slopes")?,
            loop_slopes: slopes(&c, "loop_slopes")?,
            counters: c.getattr("counters")?.extract()?,
            approximate: c.getattr("approximate")?.extract()?,
            approximate_rate: c.getattr("approximate_rate")?.extract()?,
            memo: c.getattr("memo")?.extract()?,
            vertex_limit_widths: slopes(&c, "vertex_limit_widths")?,
            vertex_floor_widths: slopes(&c, "vertex_floor_widths")?,
        })
    };
    let origin = DomainTickBuffers {
        view: data.map(|bytes| bytes.as_bytes().to_vec()),
        outcome: row.getattr("outcome")?.extract()?,
        detail: row.getattr("detail")?.extract()?,
        counters: row.getattr("counters")?.extract()?,
        diagnostics: row.getattr("diagnostics")?.extract()?,
        structure_digest: row.getattr("structure_digest")?.extract()?,
        alpha_interval,
        certificate,
        ..Default::default()
    };
    Ok(Seed {
        patch: row.getattr("patch_id")?.extract()?,
        id: row.getattr("domain_id")?.extract()?,
        main,
        retry,
        source: None,
        origin: Arc::new(origin),
    })
}

#[pyclass(frozen, module = "cftuv_native._core")]
pub struct PlaybackV1 {
    frame: Arc<FrameOwner>,
    lines: Option<Arc<Contour>>,
}

fn floats<'py>(py: Python<'py>, data: &[f32]) -> PyResult<Bound<'py, PyBytes>> {
    bytes_of(py, data.iter().copied(), f32::to_ne_bytes)
}

fn integers<'py>(py: Python<'py>, data: &[i32]) -> PyResult<Bound<'py, PyBytes>> {
    bytes_of(py, data.iter().copied(), i32::to_ne_bytes)
}

#[pyclass(frozen, module = "cftuv_native._core")]
struct NativeContoursV1 {
    lines: Arc<Contour>,
}

#[pymethods]
impl NativeContoursV1 {
    #[getter]
    fn runs(&self) -> bool {
        self.lines.has_runs()
    }

    fn centroid_v1(&self) -> Option<[f64; 3]> {
        self.lines.chain_centroid()
    }

    fn lines_v1<'py>(
        &self,
        py: Python<'py>,
        alpha: f64,
        offset: f64,
        skip: Vec<i64>,
    ) -> PyResult<PyValue<'py>> {
        crate::contour::preview(py, &self.lines, alpha, offset, &skip.into_iter().collect())
    }
}

#[pymethods]
impl PlaybackV1 {
    #[staticmethod]
    #[allow(clippy::too_many_arguments)]
    #[pyo3(signature=(name, data, selected, facts, policy, offset, weld, threads, generation, scope=None, cancel=None, classify=None, face=None, rim_cleanup=None, strip_turns=None, cover_cuts=None))]
    fn from_mesh_v1<'py>(
        py: Python<'py>,
        name: &str,
        data: crate::source_mesh::Buffers<'_>,
        selected: Vec<i64>,
        facts: PolicyFacts,
        policy: (&str, &str, &str, &str),
        offset: f64,
        weld: [f64; 7],
        threads: usize,
        generation: u64,
        scope: Option<Vec<i32>>,
        cancel: Option<&crate::tick_batch::TickCancelV1>,
        classify: Option<Py<PyAny>>,
        face: Option<crate::source_mesh::FaceRequest>,
        rim_cleanup: Option<String>,
        strip_turns: Option<crate::source_mesh::StripTurns>,
        cover_cuts: Option<Py<PyAny>>,
    ) -> PyResult<PyValue<'py>> {
        let (code_identity, orders, alpha, density, stretch, reach, slide) = facts;
        let policy = batch_policy(policy.0, policy.1, policy.2, policy.3, false);
        let weld = Law {
            limit: weld[0],
            pivot: weld[1],
            residual: weld[2],
            sine: weld[3],
            node: weld[4],
            split: weld[5] != 0.,
            mean: weld[6] != 0.,
        };
        let pool = checked_threads(threads)
            .and_then(pool_of)
            .map_err(PyValueError::new_err)?;
        let idle = AtomicBool::new(false);
        let stop = cancel.map_or(&idle, |token| &token.flag);
        let (scene, lines, metadata, faces, display, retry) = py
            .detach(|| {
                catch_unwind(AssertUnwindSafe(|| {
                    if stop.load(Ordering::Acquire) {
                        return Err("RUN:COLD_CANCELLED".to_owned());
                    }
                    let (inputs, digest, faces, turns, retry) = crate::source_mesh::inputs(
                        name,
                        data,
                        scope.as_deref(),
                        &selected,
                        classify,
                        face,
                        strip_turns,
                        cover_cuts,
                    )?;
                    let metadata = (
                        digest,
                        inputs.request_id.clone(),
                        inputs.added,
                        inputs.completed,
                    );
                    let request = Request {
                        revision: inputs.revision,
                        request_id: Some(inputs.request_id),
                        code_identity,
                        orders,
                        alpha,
                        density,
                        stretch,
                        reach,
                        slide,
                    };
                    let patches = inputs.patches;
                    let lines = Arc::new(Contour::from_facts(&patches)?);
                    let mut scene = ColdRequest {
                        request,
                        patches,
                        policy,
                        offset,
                        weld,
                    }
                    .build(generation, pool, stop)?;
                    Frame::bind_turns(&mut scene.frame, turns)?;
                    let display = rim::project(&scene.frame, rim_cleanup.as_deref())?;
                    if let Some((patch, _)) = &retry {
                        let failures = scene.frame.named_failures();
                        if scene.frame.model.base.domains.is_empty() || !failures.is_empty() {
                            return Err(format!(
                                "BEVEL_COVER_VIRTUAL_SEAMS_REFUSED after patch {patch}: incomplete wings {failures:?}"
                            ));
                        }
                    }
                    Ok((scene, lines, metadata, faces, display, retry))
                }))
                .unwrap_or_else(|panic| Err(panic_name(panic.as_ref())))
            })
            .map_err(PyRuntimeError::new_err)?;
        let engine = EngineSessionV1 {
            inner: scene.frame.session().clone(),
        };
        let answer = frame_answer(py, scene.frame, None, None, display)?;
        if let Some(retry) = retry {
            answer.get_item(1)?.set_item("cover_retry", retry)?;
        }
        if let Some(faces) = faces {
            answer.get_item(1)?.set_item("faces", faces)?;
        }
        Ok((engine, answer, NativeContoursV1 { lines }, metadata)
            .into_pyobject(py)?
            .into_any())
    }

    fn with_lines_v1(&self, contour: &NativeContoursV1) -> Self {
        Self {
            frame: self.frame.clone(),
            lines: Some(contour.lines.clone()),
        }
    }

    fn with_bevel_v1<'py>(
        &self,
        py: Python<'py>,
        patch: i64,
        domain: String,
        view: &[u8],
        boundary: Vec<usize>,
        normal: [f64; 3],
    ) -> PyResult<PyValue<'py>> {
        let frame = py
            .detach(|| {
                catch_unwind(AssertUnwindSafe(|| {
                    self.frame
                        .with_bevel(patch, domain, view.to_vec(), boundary, normal)
                }))
                .unwrap_or_else(|panic| Err(panic_name(panic.as_ref())))
            })
            .map_err(PyRuntimeError::new_err)?;
        frame_answer(py, frame, self.lines.clone(), None, None)
    }

    #[staticmethod]
    #[allow(clippy::too_many_arguments)]
    fn seed_v1<'py>(
        py: Python<'py>,
        engine: &EngineSessionV1,
        sources: Vec<Source<'py>>,
        alpha: f64,
        offset: f64,
        weld: [f64; 7],
        policy: (&str, &str, &str, &str),
        threads: usize,
    ) -> PyResult<PyValue<'py>> {
        let inputs = sources
            .into_iter()
            .map(seed)
            .collect::<PyResult<Vec<_>>>()?;
        let domain_policy = batch_policy(policy.0, policy.1, policy.2, policy.3, false);
        let law = Law {
            limit: weld[0],
            pivot: weld[1],
            residual: weld[2],
            sine: weld[3],
            node: weld[4],
            split: weld[5] != 0.,
            mean: weld[6] != 0.,
        };
        let pool = checked_threads(threads)
            .and_then(pool_of)
            .map_err(PyValueError::new_err)?;
        let frame = py
            .detach(|| {
                engine
                    .inner
                    .playback(inputs, alpha, offset, law, domain_policy, pool)
            })
            .map_err(PyRuntimeError::new_err)?;
        let digest = frame.layout_digest.clone();
        let count = frame.model.base.domains.len();
        Ok((
            Self {
                frame: FrameOwner::new(frame),
                lines: None,
            },
            digest,
            count,
        )
            .into_pyobject(py)?
            .into_any())
    }

    #[staticmethod]
    #[allow(clippy::too_many_arguments)]
    #[pyo3(signature=(packet, facts, policy, offset, weld, threads, generation, cancel=None))]
    fn cold_v1<'py>(
        py: Python<'py>,
        packet: (&[u8], &[u8]),
        facts: Facts,
        policy: (&str, &str, &str, &str),
        offset: f64,
        weld: [f64; 7],
        threads: usize,
        generation: u64,
        cancel: Option<&crate::tick_batch::TickCancelV1>,
    ) -> PyResult<PyValue<'py>> {
        let (revision, request_id, code_identity, orders, alpha, density, stretch, reach, slide) =
            facts;
        let request = Request {
            revision,
            request_id,
            code_identity,
            orders,
            alpha,
            density,
            stretch,
            reach,
            slide,
        };
        let policy = batch_policy(policy.0, policy.1, policy.2, policy.3, false);
        let weld = Law {
            limit: weld[0],
            pivot: weld[1],
            residual: weld[2],
            sine: weld[3],
            node: weld[4],
            split: weld[5] != 0.,
            mean: weld[6] != 0.,
        };
        let pool = checked_threads(threads)
            .and_then(pool_of)
            .map_err(PyValueError::new_err)?;
        let idle = AtomicBool::new(false);
        let stop = cancel.map_or(&idle, |token| &token.flag);
        let scene = py
            .detach(|| {
                let patches = crate::analysis_packet::read(packet.0, packet.1)?;
                ColdRequest {
                    request,
                    patches,
                    policy,
                    offset,
                    weld,
                }
                .build(generation, pool, stop)
            })
            .map_err(PyRuntimeError::new_err)?;
        let engine = EngineSessionV1 {
            inner: scene.frame.session().clone(),
        };
        let answer = frame_answer(py, scene.frame, None, None, None)?;
        Ok((engine, answer).into_pyobject(py)?.into_any())
    }

    #[pyo3(signature=(event,alpha,offset=None,rim_cleanup=None))]
    fn commit_v1(
        &self,
        event: u64,
        alpha: f64,
        offset: Option<(f64, String)>,
        rim_cleanup: Option<String>,
    ) -> PyResult<FrameJobV1> {
        self.frame
            .session()
            .check()
            .map_err(PyRuntimeError::new_err)?;
        let order = Refresh {
            stream: false,
            batch: 0,
            full: true,
            commit: true,
        };
        Ok(FrameJobV1::launch(
            self.frame.clone(),
            None,
            event,
            alpha,
            order,
            offset,
            rim_cleanup,
        ))
    }

    fn with_contour_v1(&self, inputs: &PyValue<'_>) -> PyResult<Self> {
        Ok(Self {
            frame: self.frame.clone(),
            lines: Some(Arc::new(crate::contour::read(inputs)?)),
        })
    }

    fn failures_v1<'py>(&self, py: Python<'py>) -> PyResult<PyValue<'py>> {
        Ok(self.frame.named_failures().into_pyobject(py)?.into_any())
    }

    fn diagnostics_v1<'py>(&self, py: Python<'py>, patch: i64) -> PyResult<PyValue<'py>> {
        let (_, row) = self
            .frame
            .patch_outcomes()
            .find(|(id, _)| *id == patch)
            .ok_or_else(|| PyValueError::new_err("INPUT:UNKNOWN_PATCH"))?;
        Ok((&row.outcome, &row.detail, &row.counters, &row.diagnostics)
            .into_pyobject(py)?
            .into_any())
    }

    fn model_counts_v1(&self) -> (usize, usize) {
        let rows = &self.frame.model.rows;
        (rows.iter().filter(|row| row.modelled).count(), rows.len())
    }

    fn checked_against_v1<'py>(&self, py: Python<'py>, prior: &Self) -> PyResult<PyValue<'py>> {
        let (frame, d) = py
            .detach(|| self.frame.checked_against(&prior.frame))
            .map_err(PyRuntimeError::new_err)?;
        let check = (
            d.alpha,
            d.worst_position,
            d.worst_uv,
            d.checked,
            d.skipped,
            d.worst_patch,
            d.refuted,
            d.refusal,
            d.shadow_clean,
            d.shadow_refuted,
            d.relative_distance,
            d.worst_ratio,
        );
        let events = frame.plan.trust_events.clone();
        Ok((
            Self {
                frame: self.frame.checked(frame),
                lines: None,
            },
            check,
            events,
        )
            .into_pyobject(py)?
            .into_any())
    }

    #[pyo3(signature=(alpha, coherent, order=None, render=true))]
    fn advance_v1<'py>(
        &self,
        py: Python<'py>,
        alpha: f64,
        coherent: bool,
        order: Option<(u64, bool, usize, bool)>,
        render: bool,
    ) -> PyResult<PyValue<'py>> {
        self.frame
            .session()
            .check()
            .map_err(PyRuntimeError::new_err)?;
        let job = order.map(|(event, stream, batch, full)| {
            FrameJobV1::launch(
                self.frame.clone(),
                self.lines.clone(),
                event,
                alpha,
                Refresh {
                    stream,
                    batch,
                    full,
                    commit: false,
                },
                None,
                None,
            )
        });
        if !render {
            return Ok((py.None(), job).into_pyobject(py)?.into_any());
        }
        let frame = py
            .detach(|| {
                let mut frame = self.frame.preview(alpha, coherent)?;
                if let Some(map) = &self.frame.gather {
                    map.preview(&mut frame)?;
                }
                Ok::<_, String>(frame)
            })
            .map_err(PyRuntimeError::new_err)?;
        let lines = if let Some(contour) = &self.lines {
            let mut skip = std::collections::HashSet::new();
            if frame.refusal.is_empty() {
                skip.extend(self.frame.model.base.domains.iter().map(|d| d.patch_id));
                for (patch, _) in &frame.held {
                    skip.remove(patch);
                }
            }
            crate::contour::preview(py, contour, alpha, self.frame.offset(), &skip)?
        } else {
            py.None().into_bound(py)
        };
        let held: Vec<_> = frame.held.iter().take(8).map(|(patch, _)| *patch).collect();
        let summary = (
            frame.live,
            frame.held.len(),
            held,
            frame.refusal,
            frame.approximate,
            frame.extrapolated,
            frame.estimated,
            frame.clamped,
            frame.reasons,
            self.frame.structure_as_of(alpha),
        );
        let rendered = (
            floats(py, &frame.positions)?,
            floats(py, &frame.uvs)?,
            summary,
            lines,
        );
        Ok((rendered, job).into_pyobject(py)?.into_any())
    }
}

type Answer = Result<(Arc<Frame>, Option<rim::Display>), String>;

#[pyclass(frozen, module = "cftuv_native._core")]
struct FrameJobV1 {
    lines: Option<Arc<Contour>>,
    cancel: Arc<AtomicBool>,
    answer: Mutex<Receiver<Answer>>,
    base: Arc<FrameOwner>,
}

impl FrameJobV1 {
    fn launch(
        base: Arc<FrameOwner>,
        lines: Option<Arc<Contour>>,
        event: u64,
        alpha: f64,
        order: Refresh,
        offset: Option<(f64, String)>,
        rim_cleanup: Option<String>,
    ) -> Self {
        let (send, recv) = channel();
        let cancel = Arc::new(AtomicBool::new(false));
        let stop = cancel.clone();
        let parent = base.clone();
        base.pool().spawn(move || {
            let result = catch_unwind(AssertUnwindSafe(|| {
                let frame = parent.refresh_at(event, alpha, order, &stop, offset)?;
                let display = rim::project(&frame, rim_cleanup.as_deref())?;
                Ok((frame, display))
            }))
            .unwrap_or_else(|panic| Err(panic_name(panic.as_ref())));
            let _ = send.send(result);
        });
        Self {
            cancel,
            answer: Mutex::new(recv),
            base,
            lines,
        }
    }
}

impl Drop for FrameJobV1 {
    fn drop(&mut self) {
        self.cancel.store(true, Ordering::Release);
    }
}

#[pymethods]
impl FrameJobV1 {
    fn cancel(&self) {
        self.cancel.store(true, Ordering::Release);
    }

    fn poll_v1<'py>(&self, py: Python<'py>, wait: bool) -> PyResult<Option<PyValue<'py>>> {
        let reply = py.detach(|| {
            let channel = self
                .answer
                .lock()
                .unwrap_or_else(|poison| poison.into_inner());
            if wait {
                channel.recv().map_err(|_| TryRecvError::Disconnected)
            } else {
                channel.try_recv()
            }
        });
        let (frame, display) = match reply {
            Ok(reply) => reply.map_err(PyRuntimeError::new_err)?,
            Err(TryRecvError::Empty) => return Ok(None),
            Err(_) => return Err(PyRuntimeError::new_err("PLAYBACK_JOB_CLOSED")),
        };
        frame.session().check().map_err(PyRuntimeError::new_err)?;
        if self.cancel.load(Ordering::Acquire) {
            return Err(PyRuntimeError::new_err("RUN:PLAYBACK_SUPERSEDED"));
        }
        // A lean frame following a reduced display must resend the original layout,
        // even when the two internal model layouts happen to match.
        let prior = (frame.plan.reason != "COMMIT").then_some(self.base.visible_layout());
        let answer = frame_answer(py, frame, self.lines.clone(), prior, display)?;
        if prior.is_none() {
            self.base.commit_answered();
        }
        Ok(Some(answer))
    }
}

fn frame_answer<'py>(
    py: Python<'py>,
    frame: Arc<Frame>,
    lines: Option<Arc<Contour>>,
    previous: Option<&str>,
    display: Option<rim::Display>,
) -> PyResult<PyValue<'py>> {
    let sample = display
        .as_ref()
        .and_then(|r| r.sample.as_ref())
        .unwrap_or(&frame.model.base);
    let p = &frame.plan;
    let summary = PyDict::new(py);
    summary.set_item("event", frame.event)?;
    summary.set_item("verification", (frame.ticks, frame.verified_alpha))?;
    summary.set_item("alpha", sample.alpha)?;
    let digest = display
        .as_ref()
        .filter(|r| r.sample.is_some())
        .map_or(&frame.layout_digest, |r| &r.digest);
    summary.set_item("layout_digest", digest)?;
    if let Some(r) = &display {
        if r.rim_enabled {
            summary.set_item("rim_removed", r.removed - r.turns)?;
            summary.set_item("rim_kept", &r.kept)?;
        }
        if r.turns != 0 {
            summary.set_item("bevel_turns", r.turns)?;
        }
    }
    summary.set_item(
        "domains",
        sample.domains.len() - usize::from(frame.has_bevel()),
    )?;
    summary.set_item("unverified", p.unverified)?;
    summary.set_item("structure_as_of", frame.structure_as_of(sample.alpha))?;
    summary.set_item("reason", p.reason)?;
    summary.set_item("deferred", p.deferred)?;
    summary.set_item("spliced", p.spliced)?;
    summary.set_item("fallback", p.fallback)?;
    summary.set_item("served", p.served)?;
    summary.set_item("recomputed", p.recomputed)?;
    summary.set_item("group_size", p.group_size)?;
    summary.set_item("adopted", p.adopted)?;
    summary.set_item("edge", p.edge)?;
    summary.set_item("held", &p.held)?;
    summary.set_item("checks", &p.checks)?;
    let mut events = std::collections::BTreeMap::new();
    for (_, _, outcome) in &p.trust_events {
        *events.entry(outcome).or_insert(0_usize) += 1;
    }
    summary.set_item("trust_events", events)?;
    summary.set_item(
        "failure_count",
        frame
            .outcomes
            .iter()
            .filter(|row| row.outcome != "MATERIALIZED")
            .count(),
    )?;
    if previous.is_none() {
        summary.set_item("receipt", crate::mesh_assembly::receipt(py, sample)?)?;
        if let Some([added, refused, fallback]) = sample.receipt.as_ref().and_then(|r| r.bevel) {
            summary.set_item("bevel", (added, refused, fallback))?;
        }
        let mut diagnostics = std::collections::BTreeMap::<_, Vec<i64>>::new();
        let mut budgets = std::collections::BTreeMap::<_, usize>::new();
        let mut stretches = Vec::new();
        let mut conveyor = std::collections::BTreeMap::new();
        for (id, row) in frame.patch_outcomes() {
            for detail in &row.diagnostics {
                let name = detail.split(':').next().unwrap_or_default();
                diagnostics.entry(name).or_default().push(id);
                if name == "DEVELOPABLE_LIFT_ONTO_UNFOLDED_SOURCE_TRIANGLES" {
                    stretches.push((id, detail));
                }
            }
            for (key, value) in &row.counters {
                if key == "MATERIALIZE_CHORD_BUDGET_NM" {
                    *budgets.entry(value).or_default() += 1;
                } else if key.starts_with("CONVEYOR_") {
                    conveyor
                        .entry(key)
                        .and_modify(|n| {
                            *n = match key.as_str() {
                                "CONVEYOR_HOLE_CHANNEL_V1_MIN_DISTANCE_MICRO" => {
                                    std::cmp::min(*n, *value)
                                }
                                "CONVEYOR_WALL_CREEP_V1_T_NOTCH_MAX_ERROR_MICRODEG" => {
                                    std::cmp::max(*n, *value)
                                }
                                _ => *n + *value,
                            }
                        })
                        .or_insert(*value);
                }
            }
        }
        summary.set_item("stretches", stretches)?;
        summary.set_item("conveyor", conveyor)?;
        summary.set_item("diagnostics", diagnostics)?;
        summary.set_item("budgets", budgets)?;
    }
    let layout = &sample.layout;
    let topology = if previous == Some(digest.as_str()) {
        None
    } else {
        summary.set_item(
            "edge_buffers",
            crate::mesh_assembly::edge_buffers(
                py, layout, sample.positions.len(),
                frame.is_strip_border().then_some(sample.face_owner.as_slice()), &summary,
            )?,
        )?;
        Some((
            integers(py, &layout.face_starts)?,
            integers(py, &layout.face_vertices)?,
            integers(py, &layout.face_domain)?,
            integers(py, layout.seams.as_flattened())?,
        ))
    };
    let positions = bytes_of(
        py,
        sample.positions.as_flattened().iter().map(|x| *x as f32),
        f32::to_ne_bytes,
    )?;
    let uvs = bytes_of(
        py,
        sample.uvs.as_flattened().iter().map(|x| *x as f32),
        f32::to_ne_bytes,
    )?;
    let owners = integers(py, &sample.face_owner)?;
    let owner = FrameOwner::display(frame, display);
    Ok((
        PlaybackV1 {
            frame: owner,
            lines,
        },
        summary,
        positions,
        uvs,
        owners,
        topology,
    )
        .into_pyobject(py)?
        .into_any())
}
