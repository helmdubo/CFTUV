//! DRAG_FRAME_FAST_LANE_V1 (DRAG-FULL, part 2b): the run half of a steady lean drag frame as ONE call over the handles the frame holds.
//!
//! The host captures a frame after a full lean run whose every computed domain the tick answered (`cftuv/envelope_drag_frame.py`); the open
//! handles of those domains stay here, in the order of the run's domains, with their patch and domain ids. `DragFrameV1.tick` is that frame's
//! batch and settle in one crossing: the batch of `tick_batch_v1` (`tick_all_kept`: the same stickiness, cancel flag, threads and tag) and,
//! per kept answer, the read of `tick_settle_v1` (`_read_answer`), with the fields the parent's path writes over the result after it
//! (`_placed`, `with_preparation_record`) set where the result is built (`extras`). A domain without a result - a decline of this call or of
//! its handle, an answer that does not read, a view of another patch - is listed by name and nothing of it is kept by the host's side: the
//! host takes the full path for the frame, which ticks it again and keeps what it keeps.
//!
//! `select` ticks a part of the frame (the snap-lottery retry ticks only the domains that refused by the lottery, in the host's order).

use std::sync::Arc;

use cftuv_tick::TickPolicy;
use pyo3::exceptions::{PyTypeError, PyValueError};
use pyo3::prelude::*;
use pyo3::types::{PyDict, PyList};

use crate::tick_batch::{tick_all_kept, Slot, TickCancelV1};
use crate::tick_domain::TickDomain;
use crate::tick_frame::{FrameLaws, FrameTag, TickFrameV1};
use crate::tick_settle::{settle_one, with_shared, Kinds};

/// The version of `DragFrameV1` the host shim is written for (its `DRAG_FRAME_SCHEMA`).
pub(crate) const DRAG_FRAME_SCHEMA: u32 = 1;

/// The handles of a captured frame and the ids of their domains, in the order of the run's domains.
#[pyclass(frozen, module = "cftuv_native._core", name = "DragFrameV1")]
pub struct DragFrameV1 {
    handles: Vec<Py<TickDomain>>,
    patch_ids: Vec<i64>,
    domain_ids: Vec<Py<PyAny>>,
}

/// What one call answers: the results (`None` where a domain has none), the domains without a result `(position, reason, kept decline)`, the
/// positions whose result is not a materialized one, and how many results keep their answer.
type Answered<'py> = (Bound<'py, PyList>, Vec<(usize, String, String)>, Vec<usize>, usize);

#[pymethods]
impl DragFrameV1 {
    #[new]
    fn new(handles: Vec<Py<TickDomain>>, patch_ids: Vec<i64>, domain_ids: Vec<Py<PyAny>>) -> PyResult<Self> {
        if handles.len() != patch_ids.len() || handles.len() != domain_ids.len() {
            return Err(PyTypeError::new_err("DRAG_FRAME: the handles, patch ids and domain ids differ in length"));
        }
        Ok(DragFrameV1 { handles, patch_ids, domain_ids })
    }

    fn __len__(&self) -> usize {
        self.handles.len()
    }

    /// The batch and the settle of the frame (or of the positions `select`, in that order) at one width and one policy: `(results, declined,
    /// refused, kept)`. `kinds` are the classes `tick_settle_v1` reads with; `extras` the fields set over every result. A call that fails as a
    /// whole (threads out of range, a pool that does not start) is a `ValueError` and ticks nothing.
    #[pyo3(signature = (alpha_text, uv_policy_id, topology_law, lift_law, decal_offset, kinds, extras, *, threads, frame, cancel = None, select = None))]
    #[allow(clippy::too_many_arguments)]
    fn tick<'py>(
        &self,
        py: Python<'py>,
        alpha_text: &str,
        uv_policy_id: &str,
        topology_law: &str,
        lift_law: &str,
        decal_offset: &str,
        kinds: &Bound<'py, PyAny>,
        extras: &Bound<'py, PyDict>,
        threads: usize,
        frame: Bound<'py, TickFrameV1>,
        cancel: Option<Bound<'py, TickCancelV1>>,
        select: Option<Vec<usize>>,
    ) -> PyResult<Answered<'py>> {
        let positions: Vec<usize> = match select {
            Some(positions) => positions,
            None => (0..self.handles.len()).collect(),
        };
        if let Some(position) = positions.iter().find(|&&position| position >= self.handles.len()) {
            return Err(PyValueError::new_err(format!("DRAG_FRAME: position {position} is outside a frame of {}", self.handles.len())));
        }
        let kinds = Kinds::read(kinds)?;
        let policy = TickPolicy {
            uv_policy_id: uv_policy_id.to_owned(),
            topology_law: topology_law.to_owned(),
            lift_law: lift_law.to_owned(),
            decal_offset: decal_offset.to_owned(),
            certificate: crate::tick_domain::certificate_order(),
            full_checks: false,
        };
        // M3: the tag is what THIS call ticks under, as the batch's; the frame gives only its id
        let tag = Arc::new(FrameTag {
            id: frame.get().id,
            laws: FrameLaws {
                alpha_text: alpha_text.to_owned(),
                uv_policy_id: policy.uv_policy_id.clone(),
                topology_law: policy.topology_law.clone(),
                lift_law: policy.lift_law.clone(),
                decal_offset: policy.decal_offset.clone(),
            },
        });
        let slots: Vec<Slot> = positions.iter().map(|&position| Slot::Handle(self.handles[position].get())).collect();
        let flag = cancel.as_ref().map(|cancel| cancel.get());
        let answers = py.detach(|| tick_all_kept(&slots, alpha_text, &policy, threads, flag, Some(&tag))).map_err(PyValueError::new_err)?;
        let results = PyList::empty(py);
        let mut declined = Vec::new();
        let mut refused = Vec::new();
        let mut kept = 0usize;
        with_shared(|shared| -> PyResult<()> {
            for (at, (answer, &position)) in answers.into_iter().zip(&positions).enumerate() {
                let Some(answer_kept) = answer.answer else {
                    declined.push((at, answer.reason, answer.kept));
                    results.append(py.None())?;
                    continue;
                };
                let answer_kept = Bound::new(py, answer_kept)?;
                let domain_id = self.domain_ids[position].bind(py);
                let (result, reason, materialized) = settle_one(py, shared, &kinds, &answer_kept, self.patch_ids[position], domain_id, Some(extras))?;
                match result {
                    Some(result) => {
                        if materialized {
                            kept += 1;
                        } else {
                            refused.push(at);
                        }
                        results.append(result)?;
                    }
                    None => {
                        declined.push((at, reason, String::new()));
                        results.append(py.None())?;
                    }
                }
            }
            Ok(())
        })?;
        Ok((results, declined, refused, kept))
    }
}
