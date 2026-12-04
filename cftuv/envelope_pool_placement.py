"""Placement of domain tasks on an existing process pool, using each worker's current cache."""
def plan_first_round(ordered, workers, last_worker) -> dict[int, int]:
    """`{индекс воркера: позиция в ordered}`: первая задача каждого воркера.

    `ordered` — пары `(задача, кадр)`, тяжёлые первыми; `workers` — индексы воркеров прогона; `last_worker` — `{ключ привязки:
    индекс воркера}` прошлых прогонов. Первые `len(workers)` задач стартуют одновременно, поэтому между воркерами их можно
    раздать как угодно без потери в длине прогона; задача, чей прежний воркер среди `workers` и ещё не взят, идёт к нему,
    остальные — свободным воркерам по порядку.
    """

    free = list(workers)
    plan: dict[int, int] = {}
    unmatched: list[int] = []
    for position in range(min(len(free), len(ordered))):
        affinity = ordered[position][0].affinity
        owner = last_worker.get(affinity) if affinity else None
        if owner in free:
            plan[owner] = position
            free.remove(owner)
        else:
            unmatched.append(position)
    plan.update(zip(free, unmatched))
    return plan


def _is_native_preparation(task):
    value = task.production
    return (task.backend == "NATIVE" and task.cold is None and task.export is None
            and task.coverage is None and value is not None and getattr(value, "carried", None) is False
            and bool(getattr(value, "key", "")) and getattr(value, "blob", None) is not None)


def other_worker_holds(workers, worker, key):
    """A foreign resident head can stay for its owner when this worker can do local work."""
    return bool(workers and key and key not in worker.held
                and any(not getattr(other, "dead", False) and key in other.held for other in workers))


def _match_heads(choices):
    # Augmenting paths allow a heavier task with two holders to move without a miss.
    # Process heads in descending cost, so an incompatible lighter task cannot displace a heavy one.
    assigned = {}

    def place(pos, visited):
        for i in sorted(choices[pos], key=assigned.__contains__):
            if i in visited:
                continue
            visited.add(i)
            if i not in assigned or place(assigned[i], visited):
                assigned[i] = pos
                return True
        return False

    for pos in choices:
        place(pos, set())
    return assigned


def plan_resident_round(ordered, participants, last_worker):
    workers = {worker.index: worker for worker in participants}
    if not ordered or not all(_is_native_preparation(task) for task, _ in ordered):
        return plan_first_round(ordered, workers, last_worker), ()

    def holders(task, eligible):
        candidates = [i for i in eligible if not getattr(workers[i], "dead", False) and task.production.key in workers[i].held]
        preferred = last_worker.get(task.affinity)
        return sorted(candidates, key=lambda i: i != preferred)

    count = min(len(workers), len(ordered))
    choices = {pos: holders(ordered[pos][0], workers) for pos in range(count)}
    assigned = _match_heads(choices)
    free = [i for i in workers if i not in assigned]
    unmatched = [pos for pos in choices if pos not in assigned.values()]
    # A head missing everywhere gains nothing from waiting.
    for pos in tuple(unmatched):
        if not choices[pos]:
            preferred = last_worker.get(ordered[pos][0].affinity)
            i = preferred if preferred in free else free[0]
            assigned[i] = pos
            free.remove(i)
            unmatched.remove(pos)
    # Conflicting heavy heads stay on the queue when another worker can start its own
    # highest-ranked local task. An idle worker with no local work steals immediately.
    for pos in range(count, len(ordered)):
        if not free:
            break
        candidates = holders(ordered[pos][0], free)
        if candidates:
            i = candidates[0]
            assigned[i] = pos
            free.remove(i)
    assigned.update(zip(free, unmatched))
    return assigned, participants
