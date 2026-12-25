"""
Layer: user filters - model

Rules:
- Frozen filter model only: options, patch classes, seam and line directives, snapshot.
- The world vertical (FilterOptions.world_up) is a user option of this stage
  and never an input of Layers 1-4; nothing here is written back to them. It
  is a direction in the mesh's own space (the Layer 0 vertex positions).
- SeamDirectives and LineDirectives are the only channels into Layer 5: island
  assembly reads the first to split or join one seam; Layer 5 never reads the
  patch classes or the world vertical.
"""

from __future__ import annotations

from dataclasses import dataclass, replace
from enum import Enum

from scaffold_core.core.diagnostics import Diagnostic
from scaffold_core.ids import ChainId, PatchChainId, PatchId, SourceEdgeId

RULE_WALL_FRAME = "wall axes disagree across the hinge"
RULE_VERTICAL_APART_FROM_HORIZONTAL = "vertical apart from horizontal"
RULE_BEVEL_WITH_ITS_SURFACES = "a bevel lies with its surfaces"
RULE_PREFER_HORIZONTAL = "transition prefers its horizontal support"
RULE_USER_CUT = "cut by the user"


class PatchClass(str, Enum):
    HORIZONTAL = "HORIZONTAL"
    VERTICAL = "VERTICAL"
    UNRESOLVED = "UNRESOLVED"


class PatchClassRule(str, Enum):
    """How a patch got its class."""

    BY_NORMAL = "by its normal"
    BY_LOCAL_SUPPORT = "at the angle boundary: by face normals and adjacent patches"
    UNRESOLVED = "at the angle boundary: insufficient or conflicting support"
    BEVEL_STRIP_BY_RAIL_NEIGHBOURS = "bevel strip: by its rail neighbours"
    BEVEL_STRIP_BY_ADJACENT_PATCHES = "bevel strip without rails: by its adjacent patches"
    BEVEL_JUNCTION_BY_STRIPS = "bevel junction: by the strips it joins"


class SeamDirectiveKind(str, Enum):
    SPLIT = "SPLIT"
    JOIN = "JOIN"


@dataclass(frozen=True)
class FilterOptions:
    """User options of the over filter.

    Without an explicit axis there is no filter: no class, no directive, only a diagnostic that says so, and
    every output equals a run without this stage. With a world_up a patch is
    HORIZONTAL when its normal lies within horizontal_angle_degrees of +up or
    -up, else VERTICAL.

    world_up is a direction in the mesh's own space, the space of the Layer 0
    vertex positions (Blender's vertex.co), not in world space: a tool that
    has the object's transform turns the world axis into that space first.

    walls_apart splits a VERTICAL patch from a HORIZONTAL one; off, such a
    seam is left to the structure. cut_inner_corners cuts every upright inner
    corner of two walls, as the user's own word.
    """

    world_up: tuple[float, float, float] | None = None
    horizontal_angle_degrees: float = 45.0
    walls_apart: bool = True
    cut_inner_corners: bool = False


@dataclass(frozen=True)
class PatchClassRecord:
    """The class of one patch and why.

    angle_degrees is the measured angle between the patch's Layer 2 normal
    (PatchGeometryFacts.normal) and the up line (0 = facing up or down);
    None when the normal is degenerate. A bevel patch by mark takes its class
    by rule, and its own measured angle is kept for inspection. uncertain is
    the rule C mark: the rounding of the normal could move the angle over the
    edge of the tie at the class boundary.
    """

    patch_id: PatchId
    patch_class: PatchClass
    rule: PatchClassRule
    angle_degrees: float | None
    is_bevel: bool = False
    face_angle_range_degrees: tuple[float, float] | None = None
    supporting_patch_ids: tuple[PatchId, ...] = ()
    uncertain: bool = False


@dataclass(frozen=True)
class SeamDirective:
    """What the filter says about one Chain shared by two different patches."""

    chain_id: ChainId
    first_patch_id: PatchId
    second_patch_id: PatchId
    kind: SeamDirectiveKind
    rule: str

    @property
    def seam(self):
        return self.chain_id, frozenset((self.first_patch_id, self.second_patch_id))

    @property
    def by_user(self):
        """The user's own word: a SPLIT with exactly the rule of the user's cut."""
        return self.kind is SeamDirectiveKind.SPLIT and self.rule == RULE_USER_CUT


@dataclass(frozen=True)
class LineDirective:
    """The user's word on one side of a Chain: these source edges, in the order of the Chain, lie on a straight line."""

    patch_chain_id: PatchChainId
    source_edge_ids: tuple[SourceEdgeId, ...]
    upright_run_ids: tuple[str, ...] = ()  # of the same patch, by the up axis: Layer 5 may ask which side stands, not where up is


@dataclass(frozen=True)
class SeamDirectiveChange:
    """A planner may supply, replace or release a directive on one shared seam."""

    stage: str
    before: SeamDirective | None
    after: SeamDirective | None


@dataclass(frozen=True)
class FilterSnapshot:
    options: FilterOptions = FilterOptions()
    patch_classes: tuple[PatchClassRecord, ...] = ()
    directives: tuple[SeamDirective, ...] = ()
    diagnostics: tuple[Diagnostic, ...] = ()
    directive_changes: tuple[SeamDirectiveChange, ...] = ()
    lines: tuple[LineDirective, ...] = ()

    def with_directives(self, stage: str, directives: tuple[SeamDirective, ...]) -> FilterSnapshot:
        before = {d.seam: d for d in self.directives}
        after = {d.seam: d for d in directives}
        changes = tuple(
            SeamDirectiveChange(stage, before.get(key), after.get(key))
            for key in before | after if before.get(key) != after.get(key)
        )
        return replace(self, directives=directives, directive_changes=self.directive_changes + changes)
