//! Resident face partition, its downstream coverage operand, and projections for Python consumers.
use std::sync::{Arc, Mutex};

use crate::saved_skeleton::SavedSkeleton;
use cftuv_core::{
    coverage::{Face, Line, Partition},
    rat::Rat,
};
use cftuv_domain_topology::RegionBridge;
use cftuv_skeleton::faces::Faces;
use pyo3::{exceptions::PyValueError, prelude::*, types::PyTuple};

use crate::pyobj::{fraction_from_rat, int_from_ibig, sqrt_sum_to_py, Pool};

#[derive(Default, Clone)]
pub(crate) struct DomainFaces(Arc<Mutex<Option<(Py<PyAny>, Arc<Partition>)>>>);

impl DomainFaces {
    pub(crate) fn find(&self, operand: &Bound<'_, PyAny>) -> Option<Arc<Partition>> {
        self.0
            .lock()
            .unwrap()
            .as_ref()
            .filter(|(object, _)| object.is(operand))
            .map(|(_, core)| core.clone())
    }
}

#[derive(Default)]
pub(crate) enum FaceStage {
    #[default]
    Disabled,
    Requested,
    Declined(String),
    Ready {
        value: Py<PyAny>,
        budget: Py<PyAny>,
        skeleton: Arc<SavedSkeleton>,
    },
}

impl FaceStage {
    pub(crate) fn status(&self) -> &str {
        match self {
            Self::Disabled => "NOT_REQUESTED",
            Self::Requested => "FACES_REQUESTED",
            Self::Declined(reason) => reason,
            Self::Ready { .. } => "EXACT",
        }
    }
    pub(crate) fn saved(&self) -> PyResult<Arc<SavedSkeleton>> {
        match self {
            Self::Ready { skeleton, .. } => Ok(skeleton.clone()),
            _ => Err(PyValueError::new_err("FACE_PARTITION_SKELETON_UNAVAILABLE")),
        }
    }
    pub(crate) fn result(
        &self,
        py: Python<'_>,
        work_budget: &Bound<'_, PyAny>,
    ) -> PyResult<Option<Py<PyAny>>> {
        match self {
            Self::Ready { value, budget, .. } if budget.is(work_budget) => {
                Ok(Some(value.clone_ref(py)))
            }
            Self::Ready { .. } => Err(PyValueError::new_err("FACE_PARTITION_WORK_BUDGET_MISMATCH")),
            _ => Ok(None),
        }
    }
}

/// Project finished faces and retain their original exact operands for width evaluation.
pub(crate) fn publish<'py>(
    py: Python<'py>,
    pool: &Pool,
    bridge: &RegionBridge,
    result: Faces,
    classes: &Bound<'py, PyTuple>,
    budget: &Bound<'py, PyAny>,
    cache: &DomainFaces,
    saved: SavedSkeleton,
) -> PyResult<FaceStage> {
    let line_cls = classes.get_item(0)?;
    let face_cls = classes.get_item(1)?;
    let partition_cls = classes.get_item(2)?;
    let exact = classes.get_item(3)?;
    let crowded_cls = classes.get_item(4)?;
    let mut native = Vec::with_capacity(result.faces.len());
    let mut projections = Vec::with_capacity(result.faces.len());
    let mut names = Vec::with_capacity(result.faces.len());
    for face in result.faces {
        let line = face.line;
        let speed = if line.q.is_integer() {
            int_from_ibig(py, pool, line.q.numerator())?
        } else {
            fraction_from_rat(py, pool, &line.q)?
        };
        let mapped_line = line_cls.call1((line.a, line.b, line.c, speed))?;
        let mut points = Vec::with_capacity(face.points.len());
        for (x, y) in &face.points {
            points.push((sqrt_sum_to_py(py, pool, x)?, sqrt_sum_to_py(py, pool, y)?));
        }
        let mapped_points = PyTuple::new(py, points)?;
        let mapped_area = sqrt_sum_to_py(py, pool, &face.doubled_area)?;
        let key = PyTuple::new(py, &face.owner)?;
        names.push(bridge.owner_spec(&face.owner).unwrap_or(""));
        projections.push(face_cls.call1((
            key,
            face.start,
            face.end,
            mapped_points,
            mapped_area,
            mapped_line,
        ))?);
        native.push(Face::new(
            face.points,
            Some(Line {
                a: Rat::from_i64(line.a),
                b: Rat::from_i64(line.b),
                c: Rat::from_int(line.c.into()),
                q: line.q,
            }),
        ));
    }
    let total = sqrt_sum_to_py(py, pool, &result.doubled_area)?;
    let area = int_from_ibig(py, pool, &result.polygon_doubled_area)?;
    let partition = partition_cls.call1((
        exact,
        PyTuple::new(py, projections)?,
        total,
        area,
        "",
        budget,
    ))?;
    let [faces, paths, combinations, selected] = result.crowded;
    let crowded = crowded_cls.call1((faces, paths, combinations, selected))?;
    let value = PyTuple::new(
        py,
        [
            partition.clone(),
            crowded,
            PyTuple::new(py, names)?.into_any(),
        ],
    )?;
    *cache.0.lock().unwrap() = Some((partition.unbind(), Arc::new(Partition::new(true, native))));
    Ok(FaceStage::Ready {
        value: value.into_any().unbind(),
        budget: budget.clone().unbind(),
        skeleton: Arc::new(saved),
    })
}
