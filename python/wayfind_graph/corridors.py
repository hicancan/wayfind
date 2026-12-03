"""Compact through-nodes on traced indoor corridors without changing access."""
from collections import defaultdict
from math import dist, isfinite

from shapely.geometry import LineString, Point

from .outdoor import WALK


def _shorten(trace, boundary, interior, tolerance):
    """Remove small bends only when the whole shortcut retains wall clearance."""
    kept = {0, len(trace) - 1}
    pending = [(0, len(trace) - 1)]
    deviation = 0.
    while pending:
        lo, hi = pending.pop()
        if hi <= lo + 1:
            continue
        line = LineString((trace[lo], trace[hi]))
        points = [Point(xy) for xy in trace[lo + 1:hi]]
        far, split = max((line.distance(p), -i) for i, p in enumerate(points, lo + 1))
        split = -split
        if far <= tolerance and line.length > 0 and interior.covers(line):
            progress = [line.project(p) for p in points]
            if all(b >= a - 1e-8 for a, b in zip(progress, progress[1:])):
                previous = LineString(trace[lo:hi + 1])
                # A variant must not drag a previously marginal path away from
                # its exact trace, even if the proposed chord would clear it.
                if (interior.covers(previous)
                        and boundary.distance(line) + 1e-8 >= boundary.distance(previous)
                        and previous.length - line.length <= .025 * previous.length + .002):
                    deviation = max(deviation, far)
                    continue
        if far <= 1e-8:
            split = (lo + hi) // 2
        kept.add(split)
        pending.extend(((lo, split), (split, hi)))
    return [trace[i] for i in sorted(kept)], deviation


def simplify_corridors(draft, floors, live, outdoor_edge_count, tolerance, clearance):
    """Contract same-storey walk-only chains, keeping branch and access nodes.

    Stored shapes retain real bends, so position/level snapping still uses the
    segments rather than jumping between junctions. Edges through doors, stairs,
    lifts, and the untouched outdoor prefix keep their exact geometry and cost.
    Closed chains (including a lollipop loop) keep their original topology.
    """
    if not (isfinite(tolerance) and isfinite(clearance) and tolerance >= 0. and clearance >= 0.):
        raise ValueError('indoor corridor tolerances must be nonnegative finite metres')
    result = dict(chains_compacted=0, nodes_removed=0, edges_removed=0,
                  shape_vertices_removed=0, max_shortcut_offset_m=0.)
    if tolerance == 0.:
        return result

    graph = draft.graph
    adjacency, candidates = defaultdict(list), set()
    protected = {i for ids in graph['targets'].values() for i in ids}
    protected.update(graph['entrances'].values())
    for i, (a, b, _, flags, name, kind) in enumerate(graph['edges']):
        if a not in live or b not in live:
            continue
        adjacency[a].append(i)
        adjacency[b].append(i)
        u, v = graph['nodes'][a], graph['nodes'][b]
        if (i >= outdoor_edge_count and kind == 'path' and flags == WALK and name == -1
                and u[2] != 0 and u[2:] == v[2:] and not floors[u[4], u[2]].walkable.is_empty):
            candidates.add(i)
    internal = {i for i, edges in adjacency.items() if i not in protected and len(edges) == 2
                and all(e in candidates for e in edges)}
    seen, replaced, insertions = set(), set(), {}
    guarded_floors = {}
    for i in sorted(candidates):
        a, b = graph['edges'][i][:2]
        if i in seen or (a in internal and b in internal):
            continue  # Later visit from the other end, or leave a closed ring alone.
        start = b if a in internal else a
        before, edge = start, i
        path, remove, chain = [draft.xy[start]], [], []
        while edge not in seen:
            seen.add(edge)
            chain.append(edge)
            u, v = graph['edges'][edge][:2]
            shape = graph['shapes'][edge]
            stop = v if before == u else u
            path.extend(draft.project(*point) for point in (shape if before == u else reversed(shape)))
            path.append(draft.xy[stop])
            if stop not in internal:
                break
            remove.append(stop)
            first, second = adjacency[stop]
            before, edge = stop, second if first == edge else first
        if len(chain) < 2 or stop == start:
            continue
        key = (graph['nodes'][start][4], graph['nodes'][start][2])
        if key not in guarded_floors:
            surface = floors[key].walkable
            guarded_floors[key] = (surface.boundary, surface.buffer(-clearance) if clearance else surface)
        boundary, interior = guarded_floors[key]
        points, deviation = _shorten(path, boundary, interior, tolerance)
        removed_length = (sum(dist(a, b) for a, b in zip(path, path[1:]))
                          - sum(dist(a, b) for a, b in zip(points, points[1:])))
        metres = sum(graph['edges'][i][2] for i in chain) - max(0., removed_length)
        # If unusually coarse input weights cannot represent the adjusted length,
        # keep the unshortened path and its original cost instead.
        if metres <= 0.:
            points, deviation = path, 0.
            metres = sum(graph['edges'][i][2] for i in chain)
        insertions[min(chain)] = (
            [start, stop, round(metres, 3), WALK, -1, 'path'],
            [[round(c, 7) for c in draft.unproject(*point)] for point in points[1:-1]],
        )
        replaced.update(chain)
        live.difference_update(remove)
        result['chains_compacted'] += 1
        result['nodes_removed'] += len(remove)
        result['edges_removed'] += len(chain) - 1
        result['shape_vertices_removed'] += len(path) - len(points)
        result['max_shortcut_offset_m'] = max(result['max_shortcut_offset_m'], deviation)
    if replaced:
        records = [insertions.get(i, (edge, trace))
                   for i, (edge, trace) in enumerate(zip(graph['edges'], graph['shapes'], strict=True))
                   if i not in replaced or i in insertions]
        graph['edges'] = [e for e, _ in records]
        graph['shapes'] = [s for _, s in records]
    result['max_shortcut_offset_m'] = round(result['max_shortcut_offset_m'], 6)
    return result
