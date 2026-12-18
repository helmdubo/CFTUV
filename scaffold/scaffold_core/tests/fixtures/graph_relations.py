"""
Layer: tests

Rules:
- One record for tests that read the stored relations together with the scaffold graph, which is rebuilt on request.
- graph_records of the inspection builds the graph. Nothing is measured or decided here.
"""

from dataclasses import fields
from types import SimpleNamespace

from scaffold_core.pipeline.inspection import graph_records


def reported_relations(context):
    relations = context.relation_snapshot
    graph = graph_records(context.topology_snapshot, context.geometry_facts, relations)
    return SimpleNamespace(**{f.name: getattr(relations, f.name) for f in fields(relations)}, **vars(graph))
