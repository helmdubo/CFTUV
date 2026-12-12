import pytest

from cftuv.envelope_alpha_preview import PREPARE_SECONDS, PreviewCancelled, PreviewUnavailable
from test_envelope_alpha_preview import FakeJob, Harness


def _ok(job):
    return None


def test_latest_request_excludes_preparation_retired_and_superseded_work():
    h = Harness()
    s = h.scheduler
    s.prepare(0.3, lambda: FakeJob(finished=True))
    s.settle()
    assert s.latest_request is None
    commit = s.adopt(0.3, "commit", _ok)
    assert s.latest_request is commit
    s.settle()
    assert s.latest_request is None
    pending = s.request(0.4, "commit")
    assert s.latest_request is pending
    h.at(1).step()
    assert s.latest_request is pending
    newer = s.request(0.5, stream=True)
    assert s.latest_request is newer
    assert s.retire_stream("end") and s.latest_request is None
    h.jobs[0].finished = True
    stream = s.request(0.6, stream=True)
    h.step()
    assert s.latest_request is stream
    assert s.retire_stream("end") and s.latest_request is None
    with pytest.raises(AttributeError):
        s.latest_request = pending


@pytest.mark.parametrize("state", ["READY", "IN_FLIGHT"])
def test_confirm_reuses_the_job_once_and_times_latency_from_confirm(state):
    h = Harness()
    s = h.scheduler
    s.request(0.2)
    h.at(0.2).timers.fire()
    h.jobs[0].finished = True
    h.timers.fire()
    before = (s.counters, s.last_applied, s.status_text, list(h.applied), list(h.statuses))
    starts, checked = [], []
    job = FakeJob(value=object(), finished=state == "READY")
    s.prepare(0.4, lambda: starts.append(h.clock()) or job)
    assert s.busy and not s.in_flight
    h.at(0.2 + PREPARE_SECONDS - 0.001).timers.fire()
    assert not starts
    h.at(0.2 + PREPARE_SECONDS).timers.fire()
    assert s.in_flight == s.busy == bool(h.timers.registered) == (state == "IN_FLIGHT")
    assert s.preparation_outcome == state
    assert not s.retire_stream("released")
    assert before == (s.counters, s.last_applied, s.status_text, h.applied, h.statuses)

    target = object()
    request = h.at(2).scheduler.adopt(0.4, target, checked.append)
    assert request.payload is target and not request.stream and request.requested_at == 2
    assert checked == [job] and h.applied == before[3] and s.busy
    assert len(h.timers.registered) == 1
    job.finished = True
    h.at(2.125).timers.fire()
    assert h.applied == [*before[3], (0.4, job.value)]
    assert len(starts) == len(h.begun) == 1 and not job.cancelled
    assert s.last_applied.latency_seconds == 0.125 and s.preparation_outcome == state
    assert (s.counters.requested, s.counters.started, s.counters.applied) == (2, 2, 2)
    assert not s.busy and not h.timers.registered
    assert s.adopt(0.4, target, _ok) is None


def test_early_release_drops_the_deadline_and_runs_the_ordinary_order():
    h = Harness()
    s = h.scheduler
    s.prepare(0.3, lambda: pytest.fail("too early"))
    h.at(0.2).step()
    assert s.adopt(0.3, "commit", _ok) is None
    assert s.preparation_outcome == "NOT_STARTED"
    request = s.request(0.3, "commit")
    h.at(1).step()
    h.jobs[0].finished = True
    s.settle()
    assert h.begun == [request] and s.counters.applied == 1
    assert s.preparation_outcome == "NOT_STARTED"


def test_new_motion_cancels_old_work_even_when_width_returns_to_the_same_value():
    h = Harness()
    s = h.scheduler
    old, new = FakeJob(value="old"), FakeJob(value="new", finished=True)
    s.prepare(0.3, lambda: old)
    h.at(0.3).step()
    s.prepare(0.4, lambda: pytest.fail("intermediate width"))
    h.at(0.4).scheduler.prepare(0.3, lambda: new)
    assert old.cancelled and s.in_flight
    h.at(1).step()
    assert s.preparation_outcome == "NOT_STARTED"
    old.finished = True
    assert h.step() is None and not s.busy and not h.applied
    assert s.adopt(0.3, "commit", _ok)
    s.settle()
    assert h.applied == [(0.3, "new")] and s.counters.requested == 1


def test_early_idle_survives_but_the_due_commit_precedes_further_idle_verification():
    holding = False
    h = Harness(idle=lambda: (0.4, "idle"), settle=lambda req, now: holding)
    s = h.scheduler
    starts = []
    s.request(0.4, "lean", stream=True)
    s.prepare(0.4, lambda: starts.append(len(h.applied)) or FakeJob(finished=True))
    h.step()
    h.jobs[0].finished = True
    h.at(0.1).step()
    assert [req.payload for req in h.begun] == ["lean", "idle"]
    h.jobs[1].finished = holding = True
    h.at(0.3).step()
    assert s.settling and not starts
    holding = False
    assert h.step() is None
    assert starts == [2] and len(h.begun) == 2 and not s.busy


def test_preparation_waits_for_the_preempted_worker_and_the_shared_pool():
    held = False
    h = Harness(hold=lambda: held, preempt=lambda *args: True, start_past_preempted=True)
    s = h.scheduler
    s.request(0.3, stream=True)
    h.step()
    s.request(0.4, stream=True)
    s.prepare(0.4, lambda: FakeJob(finished=True))
    h.step()
    h.jobs[1].finished = True
    assert h.at(0.3).step() and s.preparation_outcome == "NOT_STARTED"
    h.jobs[0].finished = held = True
    assert h.step() and s.preparation_outcome == "NOT_STARTED"
    held = False
    assert h.step() is None and s.preparation_outcome == "READY"


@pytest.mark.parametrize("action", ["quiesce", "supersede", "drop_preparation"])
def test_cancel_before_adoption_never_changes_public_state(action):
    h = Harness()
    s = h.scheduler
    job = FakeJob()
    before = s.counters
    s.prepare(0.3, lambda: job)
    h.at(1).step()
    getattr(s, action)("ESC")
    assert job.cancelled and s.busy and s.in_flight
    assert bool(job.joined) == (action == "quiesce")
    job.finished = True
    assert h.step() is None and not s.busy and not s.in_flight
    assert s.adopt(0.3, "commit", _ok) is None and s.preparation_outcome == "ESC"
    assert not h.applied and not h.statuses and s.counters == before


@pytest.mark.parametrize("adopted", [True, False])
@pytest.mark.parametrize("stream", [True, False])
def test_a_new_request_blocks_late_publication_and_retries(adopted, stream):
    h = Harness()
    s = h.scheduler
    old = FakeJob()
    s.prepare(0.3, lambda: old)
    h.at(1).step()
    if adopted:
        assert s.adopt(0.3, "commit", _ok)
    fresh = s.request(0.4, stream=stream)
    h.at(2).step()
    assert not h.begun and old.cancelled
    old.finished = True
    h.step()
    h.jobs[0].finished = True
    s.settle()
    assert h.begun == [fresh] and h.applied == [(0.4, ("scene", 0.4))]


@pytest.mark.parametrize("alpha, reason", [(0.3000000001, "WIDTH_CHANGED"), (0.3, "SOURCE_CHANGED")])
def test_exact_width_and_target_are_required(alpha, reason):
    h = Harness()
    s = h.scheduler
    job = FakeJob()
    s.prepare(0.3, lambda: job)
    h.at(1).step()
    assert s.adopt(alpha, "commit", lambda j: "SOURCE_CHANGED") is None
    assert s.preparation_outcome == reason and job.cancelled and not h.applied


@pytest.mark.parametrize("failure", ["START_FAILED", "UNAVAILABLE", "COMPUTE_FAILED", "COMPUTE_CANCELLED"])
def test_settle_names_preparation_failures_without_publication(failure):
    def start():
        if failure == "START_FAILED":
            raise RuntimeError()
        if failure == "UNAVAILABLE":
            raise PreviewUnavailable(failure)
        error = PreviewCancelled() if failure == "COMPUTE_CANCELLED" else RuntimeError()
        return FakeJob(error=error, finished=True)

    h = Harness()
    s = h.scheduler
    before = s.counters
    s.prepare(0.3, start)
    s.settle()
    assert s.adopt(0.3, "commit", _ok) is None and s.preparation_outcome == failure
    assert s.counters == before and not h.statuses and not h.applied and not s.busy


def test_failed_resident_preparation_preserves_the_named_reason_without_publishing():
    h = Harness()
    h.scheduler.prepare(0.3, lambda: FakeJob(finished=True, error=PreviewUnavailable("INTERNAL:TICK_DOMAIN_PANIC:7")))
    h.scheduler.settle()
    assert h.scheduler.adopt(0.3, "commit", _ok) is None
    assert h.scheduler.preparation_outcome == "INTERNAL:TICK_DOMAIN_PANIC:7"
    assert not h.applied


@pytest.mark.parametrize("failure", ["COMPUTE_FAILED", "COMPUTE_CANCELLED", "POLICY_CHANGED"])
def test_failure_after_confirm_retries_once_without_reordering_the_confirmation(failure):
    job = FakeJob()

    def valid(request, current):
        if current is job and failure == "POLICY_CHANGED":
            raise PreviewUnavailable("POLICY_CHANGED")

    h = Harness(valid=valid)
    s = h.scheduler
    s.prepare(0.3, lambda: job)
    h.at(1).step()
    request = s.adopt(0.3, "commit", _ok)
    job.error = {"COMPUTE_FAILED": RuntimeError(), "COMPUTE_CANCELLED": PreviewCancelled()}.get(failure)
    job.finished = True
    h.at(2).step()
    assert h.begun == [request] and not h.applied and s.preparation_outcome == failure
    h.jobs[0].finished = True
    s.settle()
    assert (s.counters.requested, s.counters.started, s.counters.applied) == (1, 2, 1)
    assert s.last_applied.latency_seconds == 1 and h.applied == [(0.3, ("scene", 0.3))]


@pytest.mark.parametrize("changed", [True, False])
def test_invalidated_target_or_failed_write_never_retries(changed):
    h = Harness(valid=lambda req, job: "NEW_SESSION" if changed else None, apply_error=PreviewUnavailable("write"))
    s = h.scheduler
    s.prepare(0.3, lambda: FakeJob(finished=True))
    s.settle()
    assert not s.busy and s.adopt(0.3, "commit", _ok)
    s.settle()
    assert s.counters.invalid == 1 and not h.begun and not h.applied
    assert ("NEW_SESSION" if changed else "write") in s.status_text


def test_a_failed_worker_cannot_retry_on_a_replaced_target():
    h = Harness(valid=lambda req, job: "BUILD_REPLACED")
    s = h.scheduler
    job = FakeJob(error=RuntimeError())
    s.prepare(0.3, lambda: job)
    h.at(1).step()
    assert s.adopt(0.3, "commit", _ok)
    job.finished = True
    s.settle()
    assert s.preparation_outcome == "BUILD_REPLACED"
    assert s.counters.invalid == 1 and not h.begun and not h.applied


@pytest.mark.parametrize("phase", ["begin", "check", "valid"])
def test_supersession_while_reading_the_host_prevents_late_publication(phase):
    def read(name):
        if phase == name:
            s.supersede("NEW_SESSION")

    h = Harness(valid=lambda req, job: read("valid"))
    s = h.scheduler
    job = FakeJob()
    s.prepare(0.3, lambda: read("begin") or job)
    h.at(1).step()
    adopted = s.adopt(0.3, "commit", lambda job: read("check"))
    assert bool(adopted) == (phase == "valid")
    job.finished = True
    s.settle()
    assert not s.busy and not h.begun and not h.applied
