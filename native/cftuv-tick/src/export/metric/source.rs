use super::*;

pub(super) fn snap_notes(grid: &cftuv_frame::GridFacts) -> Vec<String> {
    let skipped: Vec<_> = grid
        .trials
        .iter()
        .filter(|t| t.passed && t.exponent != grid.exponent)
        .map(|t| (UBig::ONE << t.exponent as usize).to_string())
        .collect();
    if skipped.is_empty() {
        return Vec::new();
    }
    let scale = UBig::ONE << grid.exponent as usize;
    vec![format!("SOURCE_SNAP_PLANE_PRESERVED_SCALE_V1: source scale {scale} (step 1/{scale}) chosen over {} finer scale(s) that restore the intended right angles but tear the patch plane (skipped_scales=[{}], reason=RELATIONS_RESTORED_PLANE_TORN, trials={})",skipped.len(),skipped.join(","),grid.trials.len())]
}

/// CPython's g format uses the exponent *after* rounding to significant digits.
pub(super) fn general(value: f64, digits: usize) -> Result<String> {
    let scientific = crate::admit::py_exp(value, digits - 1)?;
    let Some((mantissa, exponent)) = scientific.split_once('e') else {
        return Ok(scientific);
    };
    let power = exponent
        .parse::<i32>()
        .map_err(|_| Decline::Internal("FRAME_FMT".into()))?;
    let trim = |value: &str| {
        if value.contains('.') {
            value.trim_end_matches('0').trim_end_matches('.').to_owned()
        } else {
            value.to_owned()
        }
    };
    if power < -4 || power >= digits as i32 {
        return Ok(format!("{}e{exponent}", trim(mantissa)));
    }
    let precision = (digits as i32 - power - 1) as usize;
    Ok(trim(&format!("{value:.precision$}")))
}

pub(super) fn grid_failure(error: cftuv_frame::Decline, search: grid::Search) -> MetricFailure {
    if let Some((extent, lower, upper)) = search.window {
        let shown = |x| binary64(x).and_then(|v| general(v, 6));
        return match (shown(&extent),shown(&lower),shown(&upper)){
            (Ok(e),Ok(l),Ok(u))=>refused(&error.detail,format!("шага решётки для этого патча не существует: габарит={e}, нижняя={l}, верхняя={u}")),
            (Err(e),_,_)|(_,Err(e),_)|(_,_,Err(e))=>e,
        };
    }
    if let Some((intended, trials)) = search.attempted {
        let tried = trials
            .iter()
            .map(|t| format!("{}→{}", UBig::ONE << t.exponent as usize, t.restored))
            .collect::<Vec<_>>()
            .join(", ");
        return refused(&error.detail,format!("ни один масштаб окна не восстановил задуманные отношения: задумано прямых={intended}, пробы (масштаб→восстановлено): {tried}"));
    }
    frame_failure(error)
}
