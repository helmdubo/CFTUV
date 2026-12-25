"""The plan of a press on bevel faces and the answer of Select Bevel, in names and words. The roles come from Rust (bevel_native)."""

from __future__ import annotations

from dataclasses import dataclass, field
from hashlib import sha256
from typing import Mapping

FACE_STRENGTH_ATTRIBUTE = "__mod_weightednormals_faceweight"

BOTH = "BOTH"
INWARD = "INWARD"
OUTWARD = "OUTWARD"
STRIP_BOUNDARIES = "STRIP_BOUNDARIES"
FACE_SIDES = (BOTH, INWARD, OUTWARD, STRIP_BOUNDARIES)

#: Закон ревизии анализа по граням: меняется, если меняется то, что входит в отпечаток.
BEVEL_REVISION_LAW = "BEVEL_FACES_SCOPE_V1"

# Отказы всего нажатия (меш не трогается).
BEVEL_FACES_EMPTY_SELECTION = "BEVEL_FACES_EMPTY_SELECTION"
BEVEL_FACES_NOTHING_OUTSIDE = "BEVEL_FACES_NOTHING_OUTSIDE"
BEVEL_FACES_NO_SOURCE = "BEVEL_FACES_NO_SOURCE"
# Отказ граней (они вне анализа, число названо) и отказ нажатия, если не осталось ни одной.
BEVEL_SPLIT_UNRESOLVED = "BEVEL_SPLIT_UNRESOLVED"
# Чем получено разбиение.
BEVEL_SPLIT_FACE_STRENGTH = "BEVEL_SPLIT_FACE_STRENGTH"
BEVEL_SPLIT_GEOMETRIC = "BEVEL_SPLIT_GEOMETRIC"


@dataclass(frozen=True, slots=True)
class BevelFacesViewV1:
    """Локальный вид меша вокруг выделения.

    `faces` - циклы вершин выделенных граней и ВСЕХ их соседей по рёбрам (у ребра выделенной грани все грани ребра в виде);
    `edge_ids` - номер ребра меша по паре вершин.
    """

    coords: Mapping[int, tuple[float, float, float]]
    faces: Mapping[int, tuple[int, ...]]
    selected: frozenset[int]
    edge_ids: Mapping[frozenset, int]


@dataclass(frozen=True, slots=True)
class BevelTopology:
    """Face chains and shared junctions. Each contact names both groups and all their common edges."""

    chains: tuple[frozenset[int], ...]
    junctions: tuple[frozenset[int], ...]
    contacts: tuple[tuple[int, int, tuple[int, ...]], ...]
    interrupted: tuple[int, ...]
    rails: tuple[tuple[str, tuple, tuple, tuple, tuple], ...]
    opened: tuple[int, ...] = ()
    bisected: tuple[tuple[int, int, int], ...] = ()


@dataclass(frozen=True, slots=True)
class BevelSplitV1:
    """Разбиение выделения: полосы, узлы, неразрешённые грани, источник и события (имя, число)."""

    strip: frozenset[int]
    node: frozenset[int]
    unresolved: frozenset[int]
    source: str
    events: tuple[tuple[str, int], ...] = ()
    topology: BevelTopology | None = None


@dataclass(frozen=True, slots=True)
class BevelFacesPlanV1:
    """План анализа одного нажатия по граням: сторона, грани анализа, рёбра разреза, события и отказ (пусто - нет)."""

    side: str
    selected: frozenset[int]
    scope: tuple[int, ...]
    cut_edges: frozenset[int] = frozenset()
    outward_sources: frozenset[int] = frozenset()
    split: BevelSplitV1 | None = None
    refusal: str = ""
    detail: str = ""
    events: tuple[tuple[str, int], ...] = field(default=())
    role_signature: bytes = b""
    strip_sides_only: bool = False

    @property
    def native_side(self) -> str:
        # Strip Borders already accepts a subset of the virtual cuts as
        # active rails. Its native mode grows on both sides of each rail.
        if self.strip_sides_only and self.side != STRIP_BOUNDARIES:
            return self.side + "_STRIP"
        return self.side


def plan_from_roles(side, selected, all_faces, boundary, cuts, split) -> BevelFacesPlanV1:
    """Keep the user's scope independent of automatic discovery and physical seams."""

    if side not in FACE_SIDES:
        raise ValueError(f"unknown face side {side!r}")
    if not selected:
        return BevelFacesPlanV1(side, selected, (), refusal=BEVEL_FACES_EMPTY_SELECTION, detail="select the bevel faces")
    events = ((split.source, len(selected)), *split.events)
    if split.unresolved:
        events = (*events, (BEVEL_SPLIT_UNRESOLVED, len(split.unresolved)))
    if side == STRIP_BOUNDARIES:
        if split.unresolved:
            return BevelFacesPlanV1(side, selected, (), refusal=BEVEL_SPLIT_UNRESOLVED, detail="Review unresolved bevel faces before applying")
        if not boundary:
            return BevelFacesPlanV1(side, selected, (), refusal="BEVEL_STRIP_NO_SOURCE", detail="Select at least one complete bevel strip")
        return BevelFacesPlanV1(
            side, selected, tuple(all_faces), cut_edges=boundary.union(cuts), outward_sources=boundary, split=split,
            events=(*events, ("BEVEL_STRIP_BOUNDARIES", len(boundary))),
        )
    if side in (BOTH, OUTWARD):
        scope = tuple(sorted(int(i) for i in all_faces if i not in selected))
        if not scope:
            return BevelFacesPlanV1(side, selected, (), refusal=BEVEL_FACES_NOTHING_OUTSIDE, detail="every face is selected")
        if not boundary:
            return BevelFacesPlanV1(side, selected, scope, refusal=BEVEL_FACES_NO_SOURCE, detail="the selection leaves no edge to the other faces")
        if side == OUTWARD:
            return BevelFacesPlanV1(side, selected, scope, outward_sources=boundary)
        return BevelFacesPlanV1(side, selected, scope, outward_sources=boundary, split=split, events=events)
    scope = tuple(sorted(selected - split.unresolved))
    if not scope:
        return BevelFacesPlanV1(
            side, selected, (), split=split, events=events, refusal=BEVEL_SPLIT_UNRESOLVED,
            detail=f"no selected face splits into strip and node faces ({len(selected)} faces); review the bevel roles",
        )
    return BevelFacesPlanV1(side, selected, scope, cut_edges=cuts, split=split, events=events)


def scope_digest(base_digest: str, plan: BevelFacesPlanV1) -> str:
    """Отпечаток входа анализа по граням: отпечаток меша, закон, сторона, грани анализа и рёбра разреза (шов в отпечатке - разрез)."""

    if plan.side == STRIP_BOUNDARIES:
        raise ValueError("Strip Borders uses the mesh revision with virtual seams")
    digest = sha256()
    digest.update(f"{base_digest}|{BEVEL_REVISION_LAW}|{plan.native_side}|".encode("ascii"))
    digest.update(("scope:" + ",".join(map(str, plan.scope)) + ";").encode("ascii"))
    digest.update(("cuts:" + ",".join(map(str, sorted(plan.cut_edges))) + ";").encode("ascii"))
    if plan.strip_sides_only:
        digest.update(("rails:" + ",".join(map(str, sorted(plan.outward_sources))) + ";").encode("ascii"))
    return digest.hexdigest()


def plan_summary(plan: BevelFacesPlanV1) -> str:
    """Короткая строка панели: сторона, грани, полосы и узлы, неразрешённые."""

    name = "Cover Faces" if plan.side == BOTH else f"faces {plan.side.lower()}"
    head = f"{name}: {len(plan.selected)} selected"
    if plan.side == STRIP_BOUNDARIES:
        head = f"Strip Borders: {len(plan.outward_sources)} edges"
    if plan.strip_sides_only:
        head += ", strip sides only"
        if plan.side != STRIP_BOUNDARIES:
            head += f" ({len(plan.outward_sources)} edges)"
    if plan.split is None:
        return head
    split = plan.split
    text = f"{head}, {len(split.strip)} strip / {len(split.node)} node ({split.source})"
    if split.unresolved:
        text += f", {BEVEL_SPLIT_UNRESOLVED} {len(split.unresolved)}"
    return text


def plan_console_lines(plan: BevelFacesPlanV1) -> list[str]:
    """Каждое событие плана - строкой консоли (имя и число): ни одно решение эвристики не молчит."""

    lines = [f"[CFTUV][BevelFaces] {plan_summary(plan)}"]
    lines.extend(f"[CFTUV][BevelFaces] {name} {count}" for name, count in plan.events)
    if plan.refusal:
        lines.append(f"[CFTUV][BevelFaces] REFUSED {plan.refusal}: {plan.detail}")
    return lines


# --- Ответ кнопок «Select Bevel» и «Grow Bevel» -------------------------------------------------------------------------------
#
# Кнопка предлагает выделение, владелец правит его руками, нажатие по граням считает выделение правдой. Чем найдено:
# точный ответ Face Strength в режиме All; Face Strength в другом режиме - форма, с этим именем; атрибута нет - форма.

BEVEL_SELECT_FACE_STRENGTH = "BEVEL_SELECT_FACE_STRENGTH"
BEVEL_SELECT_FACE_STRENGTH_AMBIGUOUS = "BEVEL_SELECT_FACE_STRENGTH_AMBIGUOUS"
BEVEL_SELECT_GEOMETRIC = "BEVEL_SELECT_GEOMETRIC"
BEVEL_SELECT_NONE_FOUND = "BEVEL_SELECT_NONE_FOUND"
# Группа, выросшая от выделенных граней, и выделенные грани, которые не бевел (их число).
BEVEL_SELECT_FROM_SEED = "BEVEL_SELECT_FROM_SEED"
BEVEL_SEED_NOT_BEVEL = "BEVEL_SEED_NOT_BEVEL"

#: Наибольшая ширина полосы бевела по умолчанию (метры мира; кнопка даёт её править): шире - стена или уступ, а не фаска.
#: Фикстуры Unbevel владельца: 0.25 - P 0.977 R 0.985, 0.10 - P 0.991 R 0.983; 0.10 уже фаски 0.08 в один сегмент (полоса 0.113).
BEVEL_SELECT_MAX_WIDTH = 0.25


@dataclass(frozen=True, slots=True)
class BevelSelectionV1:
    """Предложение выделения: исход (`BEVEL_SELECT_*`), каким путём искали, полосы, узлы, события (имя, число),
    семена (выделение владельца, от которого росла группа; пусто - поиск по всему мешу)."""

    outcome: str
    source: str
    strip: frozenset[int] = frozenset()
    node: frozenset[int] = frozenset()
    events: tuple[tuple[str, int], ...] = ()
    seeds: frozenset[int] = frozenset()

    @property
    def faces(self) -> frozenset[int]:
        return self.strip | self.node


_SOURCE_WORD = {
    BEVEL_SELECT_FACE_STRENGTH: "face strength",
    BEVEL_SELECT_FACE_STRENGTH_AMBIGUOUS: "face strength not All, geometric",
    BEVEL_SELECT_GEOMETRIC: "geometric",
}


def selection_line(name: str, selection: BevelSelectionV1) -> str:
    """Строка объекта: исход и числа (от семян - и число семян); неоднозначный атрибут называет, что даёт точный ответ."""

    if selection.seeds:
        text = f"{name}: {selection.outcome} {len(selection.seeds)} seeds"
        if selection.faces:
            text += f" -> {len(selection.strip)} strip / {len(selection.node)} node"
        text += f" ({_SOURCE_WORD[selection.source]})"
    elif selection.outcome == BEVEL_SELECT_NONE_FOUND:
        text = f"{name}: {BEVEL_SELECT_NONE_FOUND} ({_SOURCE_WORD[selection.source]})"
    else:
        text = f"{name}: {selection.outcome} {len(selection.strip)} strip / {len(selection.node)} node"
    if selection.source == BEVEL_SELECT_FACE_STRENGTH_AMBIGUOUS:
        text += " - review the roles. Setting Face Strength mode to All on a new bevel provides extra evidence"
    events = dict(selection.events)
    if events.get("BEVEL_SELECTED_PROFILE_OVER_WIDTH"):
        text += f" | wider profiles from selection {events['BEVEL_SELECTED_PROFILE_OVER_WIDTH']}"
    elif selection.outcome == BEVEL_SELECT_NONE_FOUND and events.get("BEVEL_PROFILE_OVER_WIDTH"):
        text += " | profiles exceed Max Bevel Width. Pick a bevel face and use Grow Bevel"
    uncertain = events.get("BEVEL_REVIEW_NEEDED")
    if uncertain:
        text += f" | {uncertain} uncertain, check with Review Bevel"
    return text


def selection_console_lines(name: str, selection: BevelSelectionV1) -> list[str]:
    """Строка объекта и каждое событие эвристики - строкой консоли с префиксом `[CFTUV]`."""

    lines = [f"[CFTUV][BevelSelect] {selection_line(name, selection)}"]
    lines.extend(f"[CFTUV][BevelSelect] {name}: {event} {count}" for event, count in selection.events)
    return lines


__all__ = (
    "BEVEL_FACES_EMPTY_SELECTION",
    "BEVEL_FACES_NOTHING_OUTSIDE",
    "BEVEL_FACES_NO_SOURCE",
    "BEVEL_SEED_NOT_BEVEL",
    "BEVEL_SELECT_FACE_STRENGTH",
    "BEVEL_SELECT_FACE_STRENGTH_AMBIGUOUS",
    "BEVEL_SELECT_FROM_SEED",
    "BEVEL_SELECT_GEOMETRIC",
    "BEVEL_SELECT_MAX_WIDTH",
    "BEVEL_SELECT_NONE_FOUND",
    "BEVEL_SPLIT_FACE_STRENGTH",
    "BEVEL_SPLIT_GEOMETRIC",
    "BEVEL_SPLIT_UNRESOLVED",
    "BevelFacesPlanV1",
    "BevelFacesViewV1",
    "BevelSelectionV1",
    "BevelSplitV1",
    "FACE_SIDES",
    "FACE_STRENGTH_ATTRIBUTE",
    "INWARD",
    "OUTWARD",
    "STRIP_BOUNDARIES",
    "plan_console_lines",
    "plan_summary",
    "scope_digest",
    "selection_console_lines",
    "selection_line",
)
