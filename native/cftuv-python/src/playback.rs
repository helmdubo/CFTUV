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

type PyValue<'py> = Bound<'py, PyAny>;
type Ratio = Option<[i64; 2]>;
type Facts = (String, Option<String>, String, Vec<String>, String, Option<u8>, Ratio, Ratio, Ratio);
type Source<'py> = (Option<String>, Option<String>, PyValue<'py>, Option<Bound<'py, PyBytes>>);

fn slopes(row: &PyValue<'_>, name: &str) -> PyResult<Vec<f64>> {
    let column = row.getattr(name)?;
    if column.hasattr("tobytes")? && column.getattr("typecode")?.extract::<char>()? == 'd' {
        let raw = column.call_method0("tobytes")?;
        let data = raw.cast::<PyBytes>()?.as_bytes();
        if !data.len().is_multiple_of(8) {
            return Err(PyValueError::new_err("PLAYBACK_COLUMN_SIZE"));
        }
        Ok(data.chunks_exact(8).map(|chunk| f64::from_ne_bytes(chunk.try_into().expect("eight bytes"))).collect())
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
            alpha_denominator: c.getattr("alpha")?.getattr("denominator")?.str()?.extract()?,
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
    frame: Arc<Frame>,
    lines: Option<Arc<Contour>>,
}

fn floats<'py>(py: Python<'py>, data: &[f32]) -> PyResult<Bound<'py, PyBytes>> {
    bytes_of(py, data.iter().copied(), f32::to_ne_bytes)
}

fn integers<'py>(py: Python<'py>, data: &[i32]) -> PyResult<Bound<'py, PyBytes>> {
    bytes_of(py, data.iter().copied(), i32::to_ne_bytes)
}

#[pymethods]
impl PlaybackV1 {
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
        let inputs = sources.into_iter().map(seed).collect::<PyResult<Vec<_>>>()?;
        let domain_policy = batch_policy(policy.0, policy.1, policy.2, policy.3, false);
        let law = Law { limit: weld[0], pivot: weld[1], residual: weld[2], sine: weld[3], node: weld[4], split: weld[5] != 0., mean: weld[6] != 0. };
        let pool = checked_threads(threads).and_then(pool_of).map_err(PyValueError::new_err)?;
        let frame = py.detach(|| engine.inner.playback(inputs, alpha, offset, law, domain_policy, pool)).map_err(PyRuntimeError::new_err)?;
        let digest = frame.layout_digest.clone();
        let count = frame.model.base.domains.len();
        Ok((Self { frame, lines: None }, digest, count).into_pyobject(py)?.into_any())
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
        let (revision, request_id, code_identity, orders, alpha, density, stretch, reach, slide) = facts;
        let request = Request { revision, request_id, code_identity, orders, alpha, density, stretch, reach, slide };
        let policy = batch_policy(policy.0, policy.1, policy.2, policy.3, false);
        let weld = Law { limit: weld[0], pivot: weld[1], residual: weld[2], sine: weld[3], node: weld[4], split: weld[5] != 0., mean: weld[6] != 0. };
        let pool = checked_threads(threads).and_then(pool_of).map_err(PyValueError::new_err)?;
        let idle = AtomicBool::new(false);
        let stop = cancel.map_or(&idle, |token| &token.flag);
        let scene = py
            .detach(|| {
                let patches = crate::analysis_packet::read(packet.0, packet.1)?;
                ColdRequest { request, patches, policy, offset, weld }.build(generation, pool, stop)
            })
            .map_err(PyRuntimeError::new_err)?;
        let engine = EngineSessionV1 { inner: scene.frame.session().clone() };
        let answer = frame_answer(py, scene.frame, None, None)?;
        Ok((engine, answer).into_pyobject(py)?.into_any())
    }

    fn commit_v1(&self, event: u64, alpha: f64) -> PyResult<FrameJobV1> {
        self.frame.session().check().map_err(PyRuntimeError::new_err)?;
        let order = Refresh { stream: false, batch: 0, full: true, commit: true };
        Ok(FrameJobV1::launch(self.frame.clone(), None, event, alpha, order))
    }

    fn with_contour_v1(&self, inputs: &PyValue<'_>) -> PyResult<Self> {
        Ok(Self { frame: self.frame.clone(), lines: Some(Arc::new(crate::contour::read(inputs)?)) })
    }

    fn failures_v1<'py>(&self, py: Python<'py>) -> PyResult<PyValue<'py>> {
        Ok(self.frame.named_failures().into_pyobject(py)?.into_any())
    }

    fn model_counts_v1(&self) -> (usize, usize) {
        let rows = &self.frame.model.rows;
        (rows.iter().filter(|row| row.modelled).count(), rows.len())
    }

    fn checked_against_v1<'py>(&self, py: Python<'py>, prior: &Self) -> PyResult<PyValue<'py>> {
        let (frame, d) = py.detach(|| self.frame.checked_against(&prior.frame)).map_err(PyRuntimeError::new_err)?;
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
        Ok((Self { frame, lines: None }, check, events).into_pyobject(py)?.into_any())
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
        self.frame.session().check().map_err(PyRuntimeError::new_err)?;
        let job = order.map(|(event, stream, batch, full)| {
            FrameJobV1::launch(self.frame.clone(), self.lines.clone(), event, alpha, Refresh { stream, batch, full, commit: false })
        });
        if !render {
            return Ok((py.None(), job).into_pyobject(py)?.into_any());
        }
        let frame = py.detach(|| self.frame.preview(alpha, coherent)).map_err(PyRuntimeError::new_err)?;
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
        let rendered = (floats(py, &frame.positions)?, floats(py, &frame.uvs)?, summary, lines);
        Ok((rendered, job).into_pyobject(py)?.into_any())
    }
}

type Answer = Result<Arc<Frame>, String>;

#[pyclass(frozen, module = "cftuv_native._core")]
struct FrameJobV1 {
    lines: Option<Arc<Contour>>,
    cancel: Arc<AtomicBool>,
    answer: Mutex<Receiver<Answer>>,
    base: Arc<Frame>,
}

impl FrameJobV1 {
    fn launch(base: Arc<Frame>, lines: Option<Arc<Contour>>, event: u64, alpha: f64, order: Refresh) -> Self {
        let (send, recv) = channel();
        let cancel = Arc::new(AtomicBool::new(false));
        let stop = cancel.clone();
        let parent = base.clone();
        base.pool().spawn(move || {
            let result =
                catch_unwind(AssertUnwindSafe(|| parent.refresh(event, alpha, order, &stop))).unwrap_or_else(|panic| Err(panic_name(panic.as_ref())));
            let _ = send.send(result);
        });
        Self { cancel, answer: Mutex::new(recv), base, lines }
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
            let channel = self.answer.lock().unwrap_or_else(|poison| poison.into_inner());
            if wait {
                channel.recv().map_err(|_| TryRecvError::Disconnected)
            } else {
                channel.try_recv()
            }
        });
        let frame = match reply {
            Ok(reply) => reply.map_err(PyRuntimeError::new_err)?,
            Err(TryRecvError::Empty) => return Ok(None),
            Err(_) => return Err(PyRuntimeError::new_err("PLAYBACK_JOB_CLOSED")),
        };
        frame.session().check().map_err(PyRuntimeError::new_err)?;
        if self.cancel.load(Ordering::Acquire) {
            return Err(PyRuntimeError::new_err("RUN:PLAYBACK_SUPERSEDED"));
        }
        let prior = (frame.plan.reason != "COMMIT").then_some(self.base.layout_digest.as_str());
        frame_answer(py, frame, self.lines.clone(), prior).map(Some)
    }
}

fn frame_answer<'py>(py: Python<'py>, frame: Arc<Frame>, lines: Option<Arc<Contour>>, previous: Option<&str>) -> PyResult<PyValue<'py>> {
    let sample = &frame.model.base;
    let p = &frame.plan;
    let summary = PyDict::new(py);
    summary.set_item("event", frame.event)?;
    summary.set_item("verification", (frame.ticks, frame.verified_alpha))?;
    summary.set_item("alpha", sample.alpha)?;
    summary.set_item("layout_digest", &frame.layout_digest)?;
    summary.set_item("domains", sample.domains.len())?;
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
    summary.set_item("failure_count", frame.outcomes.iter().filter(|row| row.outcome != "MATERIALIZED").count())?;
    let layout = &sample.layout;
    let topology = if previous == Some(frame.layout_digest.as_str()) {
        None
    } else {
        Some((
            integers(py, &layout.face_starts)?,
            integers(py, &layout.face_vertices)?,
            integers(py, &layout.face_domain)?,
            integers(py, layout.seams.as_flattened())?,
        ))
    };
    let positions = bytes_of(py, sample.positions.as_flattened().iter().map(|x| *x as f32), f32::to_ne_bytes)?;
    let uvs = bytes_of(py, sample.uvs.as_flattened().iter().map(|x| *x as f32), f32::to_ne_bytes)?;
    let owners = integers(py, &sample.face_owner)?;
    Ok((PlaybackV1 { frame, lines }, summary, positions, uvs, owners, topology).into_pyobject(py)?.into_any())
}
