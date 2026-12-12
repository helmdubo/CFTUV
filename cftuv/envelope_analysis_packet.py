"""One flat analyzer packet, shared by every domain of the same request."""

from array import array


def _patch(indices, points, patch, surface, node, chains, selection):
    put = indices.extend

    def ids(values):
        indices.append(len(values))
        put(values)

    indices.append(patch)
    ids(sorted(selection))
    indices.append(len(surface.vertices))
    for v in surface.vertices:
        indices.append(v.vertex_id)
        points.extend(v.position)
    indices.append(len(surface.edges))
    for e in surface.edges:
        put((e.edge_id, *e.vertex_ids))
    indices.append(len(surface.faces))
    for face in surface.faces:
        indices.append(face.face_id)
        ids(face.vertex_cycle)
        ids(face.edge_cycle)
        ids(face.triangle_ids)
        points.extend(face.polygon_normal)
    indices.append(len(surface.triangles))
    for tri in surface.triangles:
        put((tri.triangle_id, tri.source_face_id, *tri.vertex_ids))
        put(-1 if edge is None else edge for edge in tri.physical_edge_ids)
        points.extend(tri.triangle_normal)

    by_loop = [[] for _ in node.boundary_loops]
    for record in chains:
        by_loop[record.loop_index].append(record)
    indices.append(len(by_loop))
    for loop, group in zip(node.boundary_loops, by_loop, strict=True):
        put((("OUTER", "HOLE").index(loop.kind.value), len(loop.corners)))
        for corner in loop.corners:
            put((corner.prev_chain_index, corner.next_chain_index, corner.vert_index))
        indices.append(len(group))
        for i, record in enumerate(sorted(group, key=lambda r: r.chain_index)):
            if record.chain_index != i:
                raise ValueError("ANALYSIS_CHAIN_ORDER_INVALID")
            chain = record.chain
            neighbour = ("PATCH", "MESH_BORDER", "SEAM_SELF").index(chain.neighbor_kind.value)
            put((record.source_chain_index, record.source_is_closed, neighbour, chain.is_closed))
            ids(chain.vert_indices)
            ids(chain.edge_indices)
    ring = getattr(surface, "neighbour_faces", ())
    indices.append(len(ring))
    for face in ring:
        put((face.face_id, face.patch_id))
        ids(face.vertex_cycle)
        if len(face.positions) != len(face.vertex_cycle):
            raise ValueError("ANALYSIS_NEIGHBOUR_SIZE_INVALID")
        for point in face.positions:
            points.extend(point)


def analysis_packet(run, selection=None):
    from .envelope_scan_memo import patch_domain_id

    topology = run.topology_export
    indices, points = array("q", (len(run.patch_ids),)), array("d")
    for patch in run.patch_ids:
        view = topology.patch_view(patch)
        selected = run.selected_by_domain[patch_domain_id(run.revision, patch)]
        if selection is not None:
            selection.append((patch, tuple(sorted(selected))))
        _patch(indices, points, patch, view.patch_surface, view.patch_graph.nodes[patch], topology.patch_chains(patch), selected)
    return indices.tobytes(), points.tobytes()


def request_facts(run):
    from .envelope_native_preparation import _identity
    from .envelope_request_policy import topology_chart_reach_cap

    def ratio(value):
        return None if value is None else (value.numerator, value.denominator)

    t = run.topology_export
    orders = (run.backend, run.skeleton_backend, run.embedding_backend, run.density_backend)
    return (run.revision, run.request_id, repr(_identity(orders)), orders, run.alpha_text,
            None if run.density is None else int(run.density),
            ratio(t.developable_stretch_budget), ratio(topology_chart_reach_cap(t)), ratio(t.silhouette_uv_slide))
