use crate::wire;
use crate::{failure, PreparedDomain, INPUT_LIMIT};
use serde_json::{json, Value};
use std::hash::{BuildHasher, RandomState};
use std::io::{self, BufRead, Read, Write};

const COMMAND: &str = "SESSION_COMMAND_INVALID";
const HANDLE: &str = "SESSION_HANDLE_INVALID";
const STALE: &str = "SESSION_HANDLE_STALE";
const CLOSED: &str = "SESSION_HANDLE_CLOSED";

struct Installed {
    generation: u64,
    handle: Value,
    domain: Option<PreparedDomain>,
}
struct Session {
    id: String,
    current: Option<Installed>,
}
impl Default for Session {
    fn default() -> Self {
        // A per-instance randomly keyed hash distinguishes handles after a process
        // restart even if the host reuses its generation and all scene identities.
        let random = RandomState::new();
        let pid = std::process::id();
        let id = format!(
            "{:016x}{:016x}",
            random.hash_one((pid, 0u8)),
            random.hash_one((pid, 1u8))
        );
        Self { id, current: None }
    }
}
fn fields(object: &Value, names: &[&str]) -> bool {
    object
        .as_object()
        .is_some_and(|v| v.len() == names.len() && names.iter().all(|name| v.contains_key(*name)))
}
fn session_refusal(reason: &str) -> Value {
    json!({"status":"REFUSED","stage":"session","outcome":reason})
}
impl Session {
    fn prepare(&mut self, command: &Value, topology: &str) -> Result<Value, &'static str> {
        if !fields(command, &["op", "generation", "snapshot", "request"]) {
            return Err(COMMAND);
        }
        let generation = command["generation"].as_u64().ok_or(COMMAND)?;
        if self
            .current
            .as_ref()
            .is_some_and(|prior| generation <= prior.generation)
        {
            return Err(STALE);
        }
        let (domain, width) = PreparedDomain::prepare(&command["snapshot"], &command["request"])?;
        // Install only after its initial width succeeds; an unsupported replacement
        // leaves the previously installed handle usable.
        let initial = domain.materialize(width, topology)?;
        let (request_id, domain_id) = domain.identity();
        let handle = json!({"session_id":self.id,"generation":generation,"request_id":request_id,"domain_id":domain_id,"source_revision":domain.revision});
        let mut answer = json!({"status":"PREPARED","handle":handle});
        answer["initial"] = initial;
        self.current = Some(Installed {
            generation,
            handle,
            domain: Some(domain),
        });
        Ok(answer)
    }
    fn active(&mut self, handle: &Value) -> Result<&mut Installed, &'static str> {
        if !fields(
            handle,
            &[
                "session_id",
                "generation",
                "request_id",
                "domain_id",
                "source_revision",
            ],
        ) || handle["generation"].as_u64().is_none()
            || ["session_id", "request_id", "domain_id", "source_revision"]
                .iter()
                .any(|field| !handle[field].as_str().is_some_and(|s| !s.is_empty()))
        {
            return Err(HANDLE);
        }
        let installed = self.current.as_mut().ok_or(STALE)?;
        if installed.handle != *handle {
            return Err(STALE);
        }
        if installed.domain.is_none() {
            return Err(CLOSED);
        }
        Ok(installed)
    }
    fn command(&mut self, command: &Value, topology: &str) -> Result<Value, &'static str> {
        match command["op"].as_str() {
            Some("prepare") => self.prepare(command, topology),
            Some("width") if fields(command, &["op", "handle", "alpha"]) => {
                let installed = self.active(&command["handle"])?;
                let text = command["alpha"].as_str().ok_or(wire::WIRE)?;
                let domain = installed.domain.as_ref().ok_or(CLOSED)?;
                domain.materialize(domain.parse_width(text)?, topology)
            }
            Some("close") if fields(command, &["op", "handle"]) => {
                let installed = self.active(&command["handle"])?;
                installed.domain = None;
                Ok(json!({"status":"CLOSED"}))
            }
            _ => Err(COMMAND),
        }
    }
    fn reply(&mut self, bytes: &[u8], topology: &str) -> Value {
        let result = wire::parse(bytes)
            .map_err(|_| COMMAND)
            .and_then(|v| self.command(&v, topology));
        match result {
            Ok(v) => v,
            Err(reason @ (COMMAND | HANDLE | STALE | CLOSED)) => session_refusal(reason),
            Err(reason) => failure(reason),
        }
    }
}

pub fn serve<R: BufRead, W: Write>(mut reader: R, mut writer: W, topology: &str) -> io::Result<()> {
    let mut session = Session::default();
    let mut line = Vec::new();
    loop {
        line.clear();
        let count = reader
            .by_ref()
            .take(INPUT_LIMIT + 2)
            .read_until(b'\n', &mut line)?;
        if count == 0 {
            return Ok(());
        }
        if line.last() == Some(&b'\n') {
            line.pop();
            if line.last() == Some(&b'\r') {
                line.pop();
            }
        } else if line.len() > INPUT_LIMIT as usize {
            reader.skip_until(b'\n')?;
        }
        let answer = if line.len() > INPUT_LIMIT as usize {
            session_refusal("SESSION_FRAME_TOO_LARGE")
        } else {
            session.reply(&line, topology)
        };
        serde_json::to_writer(&mut writer, &answer)?;
        writer.write_all(b"\n")?;
        writer.flush()?;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample(opposed: bool) -> Value {
        let raw = if opposed {
            include_str!("../../../tools/binary_kernel_oracle/fixtures/host_opposed_at.json")
        } else {
            include_str!("../../../tools/binary_kernel_oracle/fixtures/host_straight.json")
        };
        serde_json::from_str(raw).unwrap()
    }
    fn prepare_command(payload: &Value, generation: u64) -> Value {
        json!({"op":"prepare","generation":generation,"snapshot":payload["snapshot"],"request":payload["request"]})
    }
    fn width(handle: &Value, text: &str) -> Value {
        json!({"op":"width","handle":handle,"alpha":text})
    }
    #[test]
    fn repeated_widths_use_one_admission_and_equal_cold_materialization() {
        for topology in [crate::TRI, crate::SILHOUETTE] {
            for opposed in [false, true] {
                let mut payload = sample(opposed);
                let widths = ["0.375", "2", "3", "1", "0.058868885040283203125", "0.375"];
                let references: Vec<_> = widths
                    .iter()
                    .map(|alpha| {
                        payload["request"]["requested_alpha"]["value"] = json!(alpha);
                        crate::evaluate(&payload, topology).unwrap()
                    })
                    .collect();
                crate::admission::ADMISSION_CALLS.with(|count| count.set(0));
                let mut session = Session::default();
                let prepared = session
                    .command(&prepare_command(&payload, 10), topology)
                    .unwrap();
                assert_eq!(&prepared["initial"], references.last().unwrap());
                let handle = &prepared["handle"];
                for (alpha, expected) in widths.iter().zip(references) {
                    assert_eq!(
                        session.command(&width(handle, alpha), topology).unwrap(),
                        expected
                    );
                }
                crate::admission::ADMISSION_CALLS.with(|count| assert_eq!(count.get(), 1));
            }
        }
    }
    #[test]
    fn newer_generation_installs_atomically_and_close_rejects_reuse() {
        let correct = sample(false);
        let topo = crate::TRI;
        let mut s = Session::default();
        let handle = s.command(&prepare_command(&correct, 20), topo).unwrap()["handle"].clone();
        for key in ["request_id", "source_revision", "domain_id"] {
            let mut other = handle.clone();
            other[key] = json!("other");
            assert_eq!(s.command(&width(&other, "1"), topo), Err(STALE));
        }
        let mut invalid = prepare_command(&correct, 300);
        invalid["snapshot"]["surface_ir"]["source_revision"]["value"] = json!("wrong");
        assert_eq!(s.command(&invalid, topo), Err(wire::INVALID));
        let mut impossible = prepare_command(&correct, 300);
        impossible["request"]["requested_alpha"]["value"] = json!("0.1");
        assert_eq!(
            s.command(&impossible, topo),
            Err("WIDTH_OUTSIDE_SLICE_RANGE")
        );
        assert!(s.command(&width(&handle, "0.5"), topo).is_ok());
        let current = s
            .command(&prepare_command(&sample(true), 21), topo)
            .unwrap()["handle"]
            .clone();
        assert_eq!(s.command(&prepare_command(&correct, 20), topo), Err(STALE));
        assert_eq!(s.command(&width(&handle, "1"), topo), Err(STALE));
        assert_eq!(
            s.command(&json!({"op":"close","handle":handle}), topo),
            Err(STALE)
        );
        assert_eq!(
            s.command(&json!({"op":"close","handle":current}), topo),
            Ok(json!({"status":"CLOSED"}))
        );
        assert_eq!(s.command(&width(&current, "1"), topo), Err(CLOSED));
        assert_eq!(s.command(&prepare_command(&correct, 21), topo), Err(STALE));
        assert!(s.command(&prepare_command(&correct, 22), topo).is_ok());
    }
    #[test]
    fn two_independent_sessions_do_not_accept_each_others_handles() {
        let mut first = Session::default();
        let mut second = Session::default();
        let command = prepare_command(&sample(false), 1);
        let a = first.command(&command, crate::TRI).unwrap()["handle"].clone();
        let b = second.command(&command, crate::TRI).unwrap()["handle"].clone();
        assert_ne!(a["session_id"], b["session_id"]);
        assert_eq!(second.command(&width(&a, "1"), crate::TRI), Err(STALE));
        let next = first
            .command(&prepare_command(&sample(true), 2), crate::TRI)
            .unwrap()["handle"]
            .clone();
        assert_eq!(a["session_id"], next["session_id"]);
    }
    #[test]
    fn malformed_widths_and_unsolicited_input_leave_the_domain_usable() {
        let topo = crate::SILHOUETTE;
        let mut s = Session::default();
        let handle = s
            .command(&prepare_command(&sample(false), 1), topo)
            .unwrap()["handle"]
            .clone();
        for text in [
            "", "1.", "01", " 1", "NaN", "1e-2", "-1", "+1", ".1", "0.1", "1..0",
        ] {
            assert_eq!(
                s.command(&width(&handle, text), topo),
                Err("WIDTH_OUTSIDE_SLICE_RANGE"),
                "{text}"
            );
        }
        assert_eq!(
            s.command(&width(&handle, "4"), topo),
            Err("WIDTH_REQUIRES_BOUNDARY_EVENT")
        );
        assert_eq!(
            s.command(&json!({"op":"width","handle":handle,"alpha":0.5}), topo),
            Err(wire::WIRE)
        );
        let mut injected = width(&handle, "1");
        injected["snapshot"] = json!({});
        assert_eq!(s.command(&injected, topo), Err(COMMAND));
        assert_eq!(
            s.command(&width(&handle, "1"), topo).unwrap()["status"],
            "EXACT"
        );
    }
    #[test]
    fn oversized_or_broken_lines_cannot_poison_the_following_frame() {
        let mut input = vec![b'x'; INPUT_LIMIT as usize + 64];
        input.extend_from_slice(b"\n{\r\n");
        input.extend_from_slice(&serde_json::to_vec(&prepare_command(&sample(false), 1)).unwrap());
        let mut output = Vec::new();
        serve(io::Cursor::new(input), &mut output, crate::TRI).unwrap();
        let answers: Vec<Value> = output
            .split(|&c| c == b'\n')
            .filter(|line| !line.is_empty())
            .map(|line| serde_json::from_slice(line).unwrap())
            .collect();
        assert_eq!(answers.len(), 3);
        assert_eq!(answers[0], session_refusal("SESSION_FRAME_TOO_LARGE"));
        assert_eq!(answers[1], session_refusal(COMMAND));
        assert_eq!(answers[2]["status"], "PREPARED");
    }
}
