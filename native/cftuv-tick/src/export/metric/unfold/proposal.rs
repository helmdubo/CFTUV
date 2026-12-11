//! Hinge, competing ARAP, relief and mean-plane restart. Every proposal faces the same judge.
use super::*;

const ARAP: &str = "ARAP_LOCAL_GLOBAL_80_BINARY64_V1";
const PLANE: &str = "ARAP_FROM_PLANE_PROJECTION_80_BINARY64_V1";
const RELIEF: &str = "ARAP_CONE_RELIEF_80_BINARY64_V1";
type Rest = BTreeMap<String, [Rat; 3]>;
type Defect = (&'static str, String);

fn corner([a, b, c]: &[Rat; 3]) -> Result<(f64, f64, f64)> {
    let dot = a.add(b).sub(c).mul(&half());
    let square = a.mul(b);
    let norm = binary64(&square)?.sqrt();
    let cross = binary64(&square.sub(&dot.mul(&dot)))?.sqrt();
    Ok((binary64(&dot)?, cross, norm))
}

fn cone_relief(mesh: &Mesh, topology: &Topology) -> Result<(Rest, String)> {
    use std::f64::consts::PI;
    let allowed = 2. * PI - (1. / 90.) * PI;
    let mut steps = BTreeMap::new();
    let mut names = Vec::new();
    for (vertex, (fan, closed)) in &topology.fans {
        if *closed {
            continue;
        }
        let (mut sum, mut sines) = (0., 0.);
        for &t in fan {
            let (d, c, n) = corner(&fans::squares(mesh, t, vertex))?;
            sum += c.atan2(d);
            sines += c / n;
        }
        if sum > allowed && sines > 0. {
            let ticks = (((sum - allowed) / sines * 1024.).ceil() as i64).clamp(1, 512);
            steps.insert(vertex, ticks);
            names.push(format!(
                "{vertex} (angle_sum={:.6} deg, relief={ticks}/1024)",
                sum.to_degrees()
            ));
        }
    }
    let mut result = Rest::new();
    for (id, _, v) in &mesh.triangles {
        if !v.iter().any(|x| steps.contains_key(x)) {
            continue;
        }
        let [a, b, c] = v.each_ref().map(|k| &mesh.positions[k]);
        let mut sq = [squared(a, b), squared(a, c), squared(b, c)];
        for i in 0..3 {
            let Some(&ticks) = steps.get(&v[i]) else {
                continue;
            };
            // Indices into [01, 02, 12] for the two incident sides, then the opposite side.
            let [l, r, f] = [[0, 1, 2], [2, 0, 1], [1, 2, 0]][i];
            let (dot, cross, norm) = corner(&[l, r, f].map(|j| sq[j].clone()))?;
            let fraction_of_gap = ticks as f64 / 1024.;
            let keep = 1. - fraction_of_gap;
            let along = keep * (dot / norm) + fraction_of_gap;
            let across = keep * (cross / norm);
            let cos = along / (along * along + across * across).sqrt();
            sq[f] = fraction(binary64(&sq[l])? + binary64(&sq[r])? - 2. * (norm * cos))?;
        }
        result.insert(id.clone(), sq);
    }
    let note = format!(
        "; cone relief CONE_RELIEF_NLERP_V1 gap=2 deg for {} boundary vertices: {}",
        names.len(),
        names.join(", ")
    );
    Ok((result, note))
}

struct Judge<'a> {
    mesh: &'a Mesh,
    topology: &'a Topology,
    classes: &'a fans::Classes,
    hinge: &'a Proposal,
}

impl Judge<'_> {
    fn after(&self, chart: Candidate, previous: Vec<String>, note: &str) -> Result<Selection> {
        let accepted = chart_of(self.mesh, self.topology, self.classes, &chart, note)?;
        Ok(Selection {
            arap_band: Some(accepted.stretch.worst_band_squared_upper.clone()),
            accepted,
            arap: true,
            law: "ARAP_AFTER_HINGE_REFUSED_V1",
            hinge_band: None,
            arap_refusal: None,
            previous,
        })
    }

    fn retry(&self, raw: &Stretch, hinge: Defect) -> Result<Selection> {
        let (targets, extra, law, name) = if raw.outside == 0 && raw.flipped == 0 {
            let (targets, note) = cone_relief(self.mesh, self.topology)?;
            if targets.is_empty() {
                return Err(refused(hinge.0, hinge.1));
            }
            (targets, note, RELIEF, "cone-relief ARAP")
        } else {
            (Rest::new(), String::new(), ARAP, "ARAP")
        };
        let result = arap::solve(self.mesh, self.hinge, &targets)
            .map_err(|why| refused(hinge.0, format!("{}; {why}", hinge.1)))?;
        let trial = Candidate::measure(self.mesh, self.topology, &result)?;
        let numbers = if hinge.0 == "DEVELOPABLE_CHART_SELF_OVERLAP" {
            format!(
                "; the hinge proposal's {}",
                stretch::text(raw, self.classes.worst.as_deref())?
            )
        } else {
            String::new()
        };
        let note = format!(
            " [{law} after the hinge proposal was refused: {}: {}{numbers}{extra}]",
            hinge.0, hinge.1
        );
        let mut previous = self.mesh.previous_refusals.clone();
        previous.push(hinge.0.into());
        let Some((outcome, reason)) = trial.defect(name, self.classes)? else {
            return self.after(trial, previous, &note);
        };
        let reason = reason + &note;
        if law == RELIEF {
            return Err(refused(outcome, reason));
        }
        let skipped = |defect: &str| {
            refused(outcome,format!("{reason}; {PLANE} skipped: the mean-plane projection is not an embedding ({defect})"))
        };
        let Some(start) = arap::plane_projection(self.mesh, self.hinge) else {
            return Err(skipped("the Newell normal of the owner triangles is zero"));
        };
        let check = Candidate::measure(self.mesh, self.topology, &start)?;
        if check.raw.flipped != 0 || check.overlap.0 != 0 {
            return Err(skipped(&format!(
                "{} flipped triangles, {} boundary edge pairs meet or overlap",
                check.raw.flipped, check.overlap.0
            )));
        }
        let result = arap::solve(self.mesh, &start, &Rest::new())
            .map_err(|why| refused(outcome, format!("{reason}; {why}")))?;
        let trial = Candidate::measure(self.mesh, self.topology, &result)?;
        let note = format!(" [{PLANE} after the ARAP proposal was refused: {outcome}: {reason}]");
        if let Some((outcome, why)) = trial.defect("plane-start ARAP", self.classes)? {
            return Err(refused(outcome, why + &note));
        }
        previous.push(outcome.into());
        self.after(trial, previous, &note)
    }

    fn compete(&self, accepted: Accepted) -> Result<Selection> {
        let band = accepted.stretch.worst_band_squared_upper.clone();
        let mut selection = Selection {
            accepted,
            arap: false,
            law: "HINGE_ISOMETRIC_ENOUGH_V1",
            hinge_band: Some(band.clone()),
            arap_band: None,
            arap_refusal: None,
            previous: self.mesh.previous_refusals.clone(),
        };
        if band <= Rat::reduced(2601.into(), 2500u32.into()) {
            return Ok(selection);
        }
        let Ok(result) = arap::solve(self.mesh, self.hinge, &Rest::new()) else {
            selection.law = "HINGE_KEPT_ARAP_UNAVAILABLE_V1";
            return Ok(selection);
        };
        let rival = Candidate::measure(self.mesh, self.topology, &result)?;
        let accepted = match rival.defect("ARAP", self.classes)? {
            Some((outcome, reason)) => Err(refused(outcome, reason)),
            None => chart_of(self.mesh, self.topology, self.classes, &rival, ""),
        };
        match accepted {
            Ok(rival) => {
                let other = rival.stretch.worst_band_squared_upper.clone();
                if other < band {
                    selection.law = "BEST_ARAP_WON_V1";
                    selection.arap = true;
                    selection.accepted = rival;
                } else {
                    selection.law = "BEST_HINGE_WON_V1";
                }
                selection.arap_band = Some(other);
            }
            Err(MetricFailure::Refused { outcome, .. }) => {
                selection.law = "HINGE_KEPT_ARAP_REFUSED_V1";
                selection.arap_refusal = Some(outcome);
            }
            Err(e) => return Err(e),
        }
        Ok(selection)
    }
}

pub(super) fn select(
    mesh: &Mesh,
    topology: &Topology,
    classes: &fans::Classes,
    hinge: &Proposal,
    raw: Candidate,
) -> Result<Selection> {
    let judge = Judge {
        mesh,
        topology,
        classes,
        hinge,
    };
    if let Some(defect) = raw.defect("hinge", classes)? {
        return judge.retry(&raw.raw, defect);
    }
    judge.compete(chart_of(mesh, topology, classes, &raw, "")?)
}
