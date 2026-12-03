"""Compile authored walkable plates, accesses and vertical cores into one graph."""
from __future__ import annotations

from collections import defaultdict
from copy import deepcopy
from dataclasses import dataclass, field
from itertools import combinations
from math import dist, hypot, isfinite

from shapely import constrained_delaunay_triangles, make_valid
from shapely.geometry import LineString, Point, mapping, shape
from shapely.ops import nearest_points, transform, unary_union
from shapely.strtree import STRtree

from .corridors import simplify_corridors
from .outdoor import STEPS, WALK


def parts(geometry, kinds):
    if geometry.is_empty:
        return []
    if geometry.geom_type in kinds:
        return [geometry]
    return [p for component in getattr(geometry, 'geoms', ()) for p in parts(component, kinds)]


def metric(geometry, project):
    source = geometry if hasattr(geometry, 'geom_type') else shape(geometry)
    return make_valid(transform(project, source))


@dataclass(frozen=True)
class IndoorPolicy:
    """Metric tolerances for authoring, not surveyed positional accuracy."""
    min_walkable_area_m2: float = 0.01
    min_shared_wall_m: float = 0.55
    provided_door_tolerance_m: float = 0.25
    entrance_tolerance_m: float = 1.5
    max_road_link_m: float = 35.0
    min_core_overlap: float = 0.5
    corridor_simplify_m: float = 0.
    corridor_clearance_m: float = 0.


class Draft:
    def __init__(self, outdoor, project, unproject, outdoor_height):
        self.graph = deepcopy(outdoor)
        self.project = project
        self.unproject = unproject
        self.outdoor_height = outdoor_height
        self.original_nodes = len(outdoor['nodes'])
        self.graph['format'] = 'wayfind-graph/2'
        self.xy = []
        self.graph['nodes'] = []
        self.graph['edges'] = [edge + ['stairs' if edge[3] & STEPS else 'path'] for edge in outdoor['edges']]
        self.graph['room_targets'] = []
        for lon, lat in outdoor['nodes']:
            height = outdoor_height(lon, lat) if outdoor_height else 0.0
            self.add_node(project(lon, lat), 0, height, coords=(lon, lat))

    def add_node(self, xy, level, height, building=None, coords=None):
        if not isfinite(height):
            raise ValueError('route node height must be finite')
        lng, lat = coords if coords is not None else self.unproject(*xy)
        self.xy.append(tuple(xy))
        nodes = self.graph['nodes']
        nodes.append([round(lng, 7), round(lat, 7), level, round(height, 3), *([building] if building else [])])
        return len(nodes) - 1

    def connect(self, a, b, kind='path', points=()):
        if a == b:
            return
        nodes = self.graph['nodes']
        path = [self.xy[a], *points, self.xy[b]]
        horizontal = sum(dist(p, q) for p, q in zip(path, path[1:]))
        metres = hypot(horizontal, nodes[b][3] - nodes[a][3])
        flags = WALK | (STEPS if kind == 'stairs' else 0)
        self.graph['edges'].append([a, b, round(metres, 3), flags, -1, kind])
        self.graph['shapes'].append([list(map(lambda v: round(v, 7), self.unproject(*xy))) for xy in points])


@dataclass
class Floor:
    draft: Draft
    building: str
    level: int
    height: float
    walkable: object
    triangles: list = field(default_factory=list)
    centres: list = field(default_factory=list)
    explicit: list = field(default_factory=list)
    rectangular: set = field(default_factory=set)
    tree: object = None

    def node(self, p):
        return self.draft.add_node(p.coords[0], self.level, self.height, self.building)

    def skeleton(self, corridors):
        if corridors:
            lines = [line for g in corridors for line in parts(metric(g, self.draft.project), {'LineString'})]
            if not self.walkable.is_empty:
                lines = [contained for line in lines for contained in parts(line.intersection(self.walkable), {'LineString'})]
            count = {}
            for line in parts(unary_union(lines), {'LineString'}):
                for a, b in zip(line.coords, list(line.coords)[1:]):
                    if a == b:
                        continue
                    for xy in (a, b):
                        if xy not in count:
                            count[xy] = self.node(Point(xy))
                    self.draft.connect(count[a], count[b])
                    self.explicit.append((LineString((a, b)), count[a], count[b]))
            return
        portal_triangles = defaultdict(list)
        for polygon in parts(self.walkable, {'Polygon'}):
            rectangle = polygon.minimum_rotated_rectangle
            if not polygon.interiors and polygon.symmetric_difference(rectangle).area <= 1e-8:
                points = list(rectangle.exterior.coords)[:4]
                start = min(range(4), key=lambda i: (dist(points[i], points[(i + 1) % 4]), points[i]))
                ends = [Point((points[i][0] + points[(i + 1) % 4][0]) / 2,
                              (points[i][1] + points[(i + 1) % 4][1]) / 2)
                        for i in (start, (start + 2) % 4)]
                centres = [self.node(p) for p in ends]
                self.draft.connect(*centres)
                self.rectangular.add(len(self.explicit))
                self.explicit.append((LineString(ends), *centres))
                continue
            for triangle in parts(constrained_delaunay_triangles(polygon), {'Polygon'}):
                if triangle.area <= 1e-9:
                    continue
                index = len(self.triangles)
                self.triangles.append(triangle)
                coords = list(triangle.exterior.coords)
                for a, b in zip(coords, coords[1:]):
                    portal_triangles[tuple(sorted((a, b)))].append(index)
        portals = defaultdict(list)
        for (a, b), neighbours in sorted(portal_triangles.items()):
            if len(neighbours) != 2:
                continue
            knot = self.node(Point((a[0] + b[0]) / 2.0, (a[1] + b[1]) / 2.0))
            for neighbour in neighbours:
                portals[neighbour].append(knot)
        for index, triangle in enumerate(self.triangles):
            shared = portals[index]
            if len(shared) == 2:
                a, b = [self.draft.xy[knot] for knot in shared]
                centre = Point((a[0] + b[0]) / 2, (a[1] + b[1]) / 2)
            else:
                a, b, c = list(triangle.exterior.coords)[:3]
                weights = (dist(b, c), dist(a, c), dist(a, b))
                centre = Point(*(sum(p[axis] * w for p, w in zip((a, b, c), weights)) / sum(weights)
                                 for axis in (0, 1)))
            anchor = self.node(centre)
            self.centres.append(anchor)
            for knot in shared:
                self.draft.connect(anchor, knot)
        if self.triangles:
            self.tree = STRtree(self.triangles)

    def approach(self, proposed, tolerance):
        if not self.walkable.is_empty:
            on = nearest_points(proposed, self.walkable)[1]
            if proposed.distance(on) > tolerance:
                return None
        else:
            on = proposed
        if self.explicit:
            matches = []
            for i, (segment, _, _) in enumerate(self.explicit):
                q = nearest_points(on, segment)[1]
                if (i in self.rectangular or on.distance(q) <= tolerance) and (
                    on.equals(q) or self.walkable.is_empty or self.walkable.buffer(1e-7).covers(LineString((on, q)))):
                    matches.append((on.distance(q), i, q))
            if matches:
                _, i, q = min(matches, key=lambda item: item[:2])
                _, left, right = self.explicit[i]
                knot = self.node(q)
                self.draft.connect(knot, left)
                self.draft.connect(knot, right)
                if not on.equals(q):
                    end = self.node(on)
                    self.draft.connect(end, knot)
                    return end, on
                return knot, q
        if self.tree is None:
            return None
        found = [
            int(i) for i in self.tree.query(on.buffer(1e-6))
            if self.triangles[i].buffer(1e-7).covers(on)
        ]
        if not found:
            return None
        node = self.node(on)
        for i in sorted(found):
            self.draft.connect(node, self.centres[i])
        return node, on


def boundary_sites(shape, walkable, policy):
    if shape.is_empty or walkable.is_empty:
        return []
    contacts = parts(shape.boundary.intersection(walkable.boundary), {'LineString'})
    return [
        contact.interpolate(0.5, normalized=True)
        for contact in sorted(contacts, key=lambda p: (-p.length, p.bounds, p.wkb))
        if contact.length >= policy.min_shared_wall_m
    ]


def outdoor_component(graph, original):
    links = [[] for _ in graph['nodes']]
    for a, b, _, flags, _, _ in graph['edges']:
        if flags & WALK:
            links[a].append(b)
            links[b].append(a)
    seen = set()
    best = set()
    best_count = 0
    for root in range(original):
        if root in seen:
            continue
        component, pending = {root}, [root]
        while pending:
            for n in links[pending.pop()]:
                if n not in component:
                    component.add(n)
                    pending.append(n)
        seen.update(component)
        count = sum(n < original for n in component)
        if count > best_count:
            best, best_count = component, count
    return best


def with_indoor(outdoor, floors=(), entrances=(), *, to_metric, from_metric, outdoor_height=None, policy=IndoorPolicy()):
    """Return (v2 graph, evidence/coverage report) from the outdoor topology.

    Shapes and positions are WGS84, transforms operate in metres, and all
    heights use the same walking-surface datum. A missing room door list
    permits shared-wall inference; an explicit empty list forbids it. A positive
    corridor simplification tolerance compacts through-chains and only shortens
    safe bends meeting the chosen wall clearance.
    """
    draft = Draft(outdoor, to_metric, from_metric, outdoor_height)
    floor_by_key = {}
    core_by_building = defaultdict(list)
    approach_nodes = {}
    rooms, room_qa, floor_qa, entrance_qa = {}, {}, [], []
    for definition in sorted(floors, key=lambda f: (f['building'], f['level'])):
        building, level, height = definition['building'], definition['level'], definition['height_m']
        if not building or type(level) is not int or level == 0 or not isfinite(height) or (building, level) in floor_by_key:
            raise ValueError('invalid or duplicated indoor floor')
        plate = metric(definition['plate'], to_metric) if definition.get('plate') is not None else unary_union([])
        room_shapes = [(r, metric(r['geometry'], to_metric) if r.get('geometry') is not None else None)
                       for r in sorted(definition.get('rooms', ()), key=lambda r: r['id'])]
        core_shapes = [(c, metric(c['geometry'], to_metric)) for c in definition.get('cores', ())]
        cutouts = unary_union([g for _, g in room_shapes if g is not None] + [g for _, g in core_shapes])
        walkable = unary_union([g for g in parts(plate.difference(cutouts), {'Polygon'})
                               if g.area >= policy.min_walkable_area_m2])
        floor = Floor(draft, building, level, height, walkable)
        floor_by_key[(building, level)] = floor
        before = len(draft.graph['nodes'])
        floor.skeleton(definition.get('corridors'))
        floor_qa.append({'building': building, 'level': level, 'skeleton_nodes': len(draft.graph['nodes']) - before,
                         'walkable_area_m2': walkable.area, 'walkable': mapping(transform(from_metric, walkable))})
        for room, geometry in room_shapes:
            rid = room['id']
            if not rid or rid in rooms:
                raise ValueError('empty or duplicate room identity')
            rooms[rid] = []
            record = room_qa[rid] = {'building': building, 'level': level, 'doors': []}
            supplied = 'doors' in room
            sites = [Point(to_metric(*xy)) for xy in room['doors']] if supplied else (
                boundary_sites(geometry, walkable, policy) if geometry is not None else [])
            for site in sites:
                if geometry is not None and site.distance(geometry.boundary) > policy.provided_door_tolerance_m:
                    continue
                before_access = len(draft.graph['nodes'])
                access = floor.approach(site, policy.provided_door_tolerance_m)
                if access is None:
                    continue
                corridor, actual = access
                room_node = floor.node(site)
                draft.connect(corridor, room_node, 'door')
                rooms[rid].append(room_node)
                approach_nodes[room_node] = range(before_access, room_node + 1)
                record['doors'].append({'position': list(from_metric(*actual.coords[0])),
                                        'confidence': 'provided' if supplied else 'inferred', 'node': room_node})
            if not rooms[rid]:
                record['reason'] = 'no_usable_provided_door' if supplied else 'no_shared_walkable_boundary'
        for core, geometry in core_shapes:
            if core['kind'] not in {'stairs', 'lift'} or core.get('connect') is False:
                continue
            access = next((a for point in boundary_sites(geometry, walkable, policy)
                           if (a := floor.approach(point, policy.provided_door_tolerance_m)) is not None), None)
            if access is not None:
                core_by_building[(building, core['kind'])].append((level, core.get('shaft'), geometry, access[0], core.get('id')))
    vertical = []
    for (building, kind), cores in sorted(core_by_building.items()):
        def overlaps(a, b):
            _, sa, ga, _, _ = a
            _, sb, gb, _, _ = b
            if sa is not None or sb is not None:
                return sa is not None and sa == sb
            return ga.intersection(gb).area >= max(1e-9, policy.min_core_overlap * min(ga.area, gb.area))
        for a, b in combinations(cores, 2):
            if a[0] == b[0] or not overlaps(a, b):
                continue
            if any(c[0] == b[0] and c is not b and overlaps(a, c) for c in cores) or any(
                c[0] == a[0] and c is not a and overlaps(b, c) for c in cores
            ):
                continue
            if kind == 'stairs':
                ordinal = lambda n: n if n < 0 else n - 1
                if abs(ordinal(a[0]) - ordinal(b[0])) != 1:
                    continue
            if abs(draft.graph['nodes'][a[3]][3] - draft.graph['nodes'][b[3]][3]) <= 0.01:
                continue
            draft.connect(a[3], b[3], kind)
            vertical.append({'building': building, 'kind': kind, 'levels': [a[0], b[0]],
                             'stops': [{'node': stop[3], 'shaft': stop[1], 'id': stop[4]} for stop in (a, b)]})

    for entry in entrances:
        evidence = {'id': entry.get('id'), 'building': entry['building'], 'level': entry['level']}
        entrance_qa.append(evidence)
        floor = floor_by_key.get((entry['building'], entry['level']))
        approach = entry.get('outdoor_node')
        if floor is None or type(approach) is not int or not 0 <= approach < draft.original_nodes:
            evidence['reason'] = 'missing_floor_or_road'
            continue
        site = Point(to_metric(*entry['position']))
        link = LineString((draft.xy[approach], site.coords[0]))
        if link.length > policy.max_road_link_m:
            evidence['reason'] = 'road_too_far'
            continue
        ground = (outdoor_height(*entry['position']) if outdoor_height
                  else draft.graph['nodes'][approach][3])
        if not isfinite(ground) or abs(ground - floor.height) > 0.30 + 1e-8:
            evidence['reason'] = 'not_at_grade'
            continue
        attached = floor.approach(site, policy.entrance_tolerance_m)
        if attached is None:
            evidence['reason'] = 'no_walkable_entrance'
            continue
        inside, actual = attached
        if not actual.equals(site) and not floor.walkable.is_empty:
            boundary = LineString((site, actual))
            if boundary.length > policy.provided_door_tolerance_m:
                evidence['reason'] = 'entrance_not_on_walkable_boundary'
                continue
        if outdoor_height and abs(outdoor_height(*from_metric(*actual.coords[0])) - floor.height) > 0.30 + 1e-8:
            evidence['reason'] = 'walkable_threshold_not_at_grade'
            continue
        outside = draft.add_node(actual.coords[0], 0, floor.height)
        draft.connect(approach, outside, points=[site.coords[0]])
        draft.connect(outside, inside, 'door')
        evidence['door_nodes'] = [outside, inside]

    reachable = outdoor_component(draft.graph, draft.original_nodes)
    for rid, candidates in rooms.items():
        record = room_qa[rid]
        available = [node for node in candidates if node in reachable]
        if candidates and record['doors'][0]['confidence'] == 'inferred':
            # Several shared walls are candidates, not several known doors.
            # Keep exactly one, preferring a reachable candidate in width order.
            chosen = (available or candidates)[0]
            record['candidate_contacts'] = len(candidates)
            record['doors'] = [d for d in record['doors'] if d['node'] == chosen]
            for other in candidates:
                if other != chosen:
                    reachable.difference_update(approach_nodes[other])
            available = [chosen] if available else []
        if available:
            draft.graph['targets'][rid] = sorted(available)
            draft.graph['room_targets'].append(rid)
        elif candidates:
            room_qa[rid]['reason'] = 'not_connected_to_outdoor_network'
        for door in room_qa[rid]['doors']:
            door['reachable'] = door['node'] in reachable
    # Keep all original outdoor nodes/edges, even in separate components.
    # An indoor component with no viable exit is QA evidence, never a live
    # snap target or a dead-end way to a room.
    simplification = simplify_corridors(draft, floor_by_key, reachable, len(outdoor['edges']),
                                        policy.corridor_simplify_m, policy.corridor_clearance_m)
    draft.graph, remap = published_graph(draft.graph, draft.original_nodes, reachable)
    for record in room_qa.values():
        for door in record['doors']:
            door['node'] = remap.get(door['node'])
    for evidence in entrance_qa:
        if 'door_nodes' in evidence:
            evidence['door_nodes'] = [remap.get(n) for n in evidence['door_nodes']]
    for link in vertical:
        for stop in link['stops']:
            stop['node'] = remap.get(stop['node'])
        link['published'] = all(stop['node'] is not None for stop in link['stops'])
    counts = defaultdict(int)
    for node in draft.graph['nodes'][draft.original_nodes:]:
        if node[2] != 0:
            counts[(node[4], node[2])] += 1
    for report in floor_qa:
        report['published_nodes'] = counts[(report['building'], report['level'])]
    draft.graph['room_targets'].sort()
    stats = draft.graph.setdefault('stats', {})
    stats.update(nodes=len(draft.graph['nodes']), edges=len(draft.graph['edges']),
                 indoor_nodes=len(draft.graph['nodes']) - draft.original_nodes,
                 indoor_rooms=len(draft.graph['room_targets']))
    return draft.graph, {'floors': floor_qa, 'rooms': room_qa, 'entrances': entrance_qa,
                         'vertical': vertical, 'simplification': simplification}


def published_graph(graph, original, reachable):
    keep = [i for i in range(len(graph['nodes'])) if i < original or i in reachable]
    remap = {old: new for new, old in enumerate(keep)}
    graph['nodes'] = [graph['nodes'][i] for i in keep]
    edges, shapes = [], []
    for (a, b, *metadata), trace in zip(graph['edges'], graph['shapes'], strict=True):
        if a in remap and b in remap:
            edges.append([remap[a], remap[b], *metadata])
            shapes.append(trace)
    graph['edges'], graph['shapes'] = edges, shapes
    graph['targets'] = {key: [remap[i] for i in ids if i in remap]
                        for key, ids in graph['targets'].items() if any(i in remap for i in ids)}
    return graph, remap
