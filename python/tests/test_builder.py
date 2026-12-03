from copy import deepcopy
import unittest

from shapely.geometry import LineString, Point, box, mapping
from shapely.ops import transform

from wayfind_graph import IndoorPolicy, build_outdoor, pedestrian_crossing, with_indoor
from wayfind_graph.corridors import simplify_corridors
from wayfind_graph.indoor import Draft, Floor


def project(x, y):
    if not isinstance(x, (int, float)):
        raise TypeError("scalar projection")
    return x * 100_000, y * 100_000


def unproject(x, y):
    if not isinstance(x, (int, float)):
        raise TypeError("scalar projection")
    return x / 100_000, y / 100_000


def xy(x, y):
    return list(unproject(x, y))


def geo(geometry):
    return mapping(transform(unproject, geometry))


def feature(i, kind, geometry, **props):
    return {'type': 'Feature', 'geometry': geo(geometry), 'properties': {'id': i, 'kind': kind, **props}}


def outdoors():
    ways = [
        feature('line', 'path', LineString(((-10, 3), (0, 3)))),
        feature('stub', 'path', LineString(((-5, 3.5), (-5, 8)))),
    ]
    door = feature('door', 'entrance', Point(0, 3), parent='building')
    building = feature('building', 'building', box(0, 0, 12, 6), name='楼')
    return build_outdoor(ways, [door], [building], to_metric=project, entities=[building, door])[0]


def levels():
    def floor(level):
        return {'building': 'building', 'level': level, 'height_m': 3 * (level - 1),
                'plate': geo(box(0, 0, 12, 6)), 'rooms': [
                    {'id': f'room-{level}', 'geometry': geo(box(1, 0, 8, 2)),
                     'doors': [xy(2, 2), xy(7, 2)]},
                    {'id': f'closed-{level}', 'geometry': geo(box(8, 0, 12, 2)), 'doors': []},
                ], 'cores': [
                    {'kind': 'stairs', 'id': f'stairs-{level}', 'shaft': 'stairs', 'geometry': geo(box(1, 5, 3, 6))},
                    {'kind': 'lift', 'id': f'lift-{level}', 'shaft': 'lift', 'geometry': geo(box(7, 5, 9, 6))},
                    {'kind': 'wc', 'geometry': geo(box(10, 5, 12, 6))},
                ]}
    return [floor(1), floor(2), floor(3)]


class BuilderTests(unittest.TestCase):
    def test_extraction_merges_nearby_dangling_junctions_without_changing_artifacts(self):
        graph = outdoors()
        self.assertEqual(len(graph['nodes']), 4)
        self.assertEqual(len(graph['edges']), 3)
        self.assertIn(xy(-5, 3.5), graph['nodes'])
        self.assertNotIn('format', graph)
        self.assertEqual(graph['targets']['building'], [graph['entrances']['door']])

    def test_only_explicit_anchored_crossings_can_join_parallel_carriageways(self):
        left, right = (geo(LineString(((0, -20), (0, 20)))), geo(LineString(((9, -20), (9, 20)))))
        rule = dict(identifier='cross', to_metric=project, from_metric=unproject)
        crossing = pedestrian_crossing(left, right, xy(4, 1), **rule)
        self.assertEqual(crossing['properties'], {'id': 'cross', 'kind': 'crossing', 'walk': True, 'bike': False})
        self.assertEqual(list(crossing['geometry']['coordinates']), [tuple(xy(0, 1)), tuple(xy(9, 1))])
        self.assertIsNone(pedestrian_crossing(left, right, xy(4, 1), barriers=[geo(box(4, 0, 5, 2))], **rule))
        self.assertIsNone(pedestrian_crossing(left, right, xy(40, 1), **rule))

    def test_v2_preserves_outdoor_and_adds_rooms_and_only_valid_vertical_access(self):
        out = outdoors()
        before = deepcopy(out)
        floor_inputs = levels()
        unlinked = deepcopy(floor_inputs[0])
        unlinked['building'] = 'annex'
        unlinked['rooms'] = [{'id': 'annex-room', 'geometry': geo(box(1, 0, 8, 2))}]
        graph, qa = with_indoor(out, floor_inputs + [unlinked], [
            {'building': 'building', 'level': 1, 'position': xy(0, 3), 'outdoor_node': out['entrances']['door']},
        ], to_metric=project, from_metric=unproject)
        self.assertEqual(out, before)
        self.assertEqual(graph['format'], 'wayfind-graph/2')
        self.assertEqual([n[:2] for n in graph['nodes'][:len(out['nodes'])]], out['nodes'])
        self.assertEqual([e[:5] for e in graph['edges'][:len(out['edges'])]], out['edges'])
        self.assertEqual(graph['shapes'][:len(out['shapes'])], out['shapes'])
        self.assertEqual(graph['room_targets'], ['room-1', 'room-2', 'room-3'])
        self.assertTrue(all(len(graph['targets'][room]) == 2 for room in graph['room_targets']))
        verified = [e for e in qa['vertical'] if e['published']]
        self.assertEqual([(a['kind'], a['levels']) for a in verified],
                        [('lift', [1, 2]), ('lift', [1, 3]), ('lift', [2, 3]), ('stairs', [1, 2]), ('stairs', [2, 3])])
        self.assertEqual(qa['rooms']['annex-room']['reason'], 'not_connected_to_outdoor_network')
        self.assertFalse(any(len(n) == 5 and n[4] == 'annex' for n in graph['nodes']))
        self.assertEqual(qa['rooms']['closed-1']['reason'], 'no_usable_provided_door')
        for a, b, _, _, _, kind in graph['edges']:
            x, y = graph['nodes'][a], graph['nodes'][b]
            if x[2] != y[2]:
                self.assertTrue(kind in {'stairs', 'lift'} or (kind == 'door' and 0 in (x[2], y[2]) and x[3] == y[3]))

    def test_rectangular_corridor_uses_its_centre_axis(self):
        out = outdoors()
        floor = {'building': 'building', 'level': 1, 'height_m': 0,
                 'plate': geo(box(0, 0, 12, 6))}
        graph, _ = with_indoor(out, [floor], [
            {'building': 'building', 'level': 1, 'position': xy(0, 3), 'outdoor_node': out['entrances']['door']},
        ], to_metric=project, from_metric=unproject)
        centreline = [n[:2] for n in graph['nodes'] if n[2] == 1]
        self.assertEqual(set(map(tuple, centreline)), {tuple(xy(0, 3)), tuple(xy(12, 3))})

    def test_multiple_shared_walls_publish_one_inferred_contact(self):
        out = outdoors()
        floor = {'building': 'building', 'level': 1, 'height_m': 0,
                 'plate': geo(box(0, 0, 12, 6)),
                 'rooms': [{'id': 'unmeasured', 'geometry': geo(box(4, 2, 8, 4))}]}
        graph, qa = with_indoor(out, [floor], [
            {'building': 'building', 'level': 1, 'position': xy(0, 3), 'outdoor_node': out['entrances']['door']},
        ], to_metric=project, from_metric=unproject)
        room = qa['rooms']['unmeasured']
        self.assertGreater(room['candidate_contacts'], 1)
        self.assertEqual(len(room['doors']), 1)
        self.assertEqual(room['doors'][0]['confidence'], 'inferred')
        self.assertEqual(graph['targets']['unmeasured'], [room['doors'][0]['node']])

    def test_corridor_chains_shorten_only_when_the_entire_line_clears_walls(self):
        for obstacle in (False, True):
            with self.subTest(obstacle=obstacle):
                draft = Draft(outdoors(), project, unproject, None)
                surface = box(0, 0, 11, 7)
                if obstacle:
                    surface = surface.difference(box(4.95, 0, 5.05, 3.055))
                floor = Floor(draft, 'building', 1, 0., surface)
                a, turn, b, door = [floor.node(Point(p)) for p in [(1, 3), (5, 3.13), (10, 3), (10.2, 3)]]
                prefix = len(draft.graph['edges'])
                draft.connect(a, turn)
                draft.connect(turn, b)
                draft.connect(b, door, 'door')
                threshold = draft.graph['edges'][-1][:]
                live = set(range(len(draft.graph['nodes'])))
                receipt = simplify_corridors(draft, {('building', 1): floor}, live, prefix, .20, .03)
                self.assertEqual(receipt['nodes_removed'], 1)
                self.assertEqual(receipt['shape_vertices_removed'], int(not obstacle))
                self.assertEqual(draft.graph['edges'][prefix][:2], [a, b])
                self.assertEqual(draft.graph['edges'][-1], threshold)
                self.assertEqual(draft.graph['shapes'][prefix], [xy(5, 3.13)] if obstacle else [])
                self.assertNotIn(turn, live)

    def test_corridor_compaction_keeps_cycles_and_all_access_geometry(self):
        out = outdoors()
        draft = Draft(out, project, unproject, None)
        floor = Floor(draft, 'building', 1, 0., box(0, 0, 12, 6))
        a, b, c, stop = [floor.node(Point(p)) for p in [(1, 1), (4, 1), (4, 4), (1, 0)]]
        draft.connect(a, b)
        draft.connect(b, c)
        draft.connect(c, a)
        draft.connect(stop, a)
        draft.graph['targets']['stop'] = [stop]
        live = set(range(len(draft.graph['nodes'])))
        before = deepcopy(draft.graph)
        receipt = simplify_corridors(draft, {('building', 1): floor}, live, len(out['edges']), 2., .03)
        self.assertEqual(receipt['nodes_removed'], 0)
        self.assertEqual(draft.graph, before)

        at_grade = [{'building': 'building', 'level': 1, 'position': xy(0, 3),
                     'outdoor_node': out['entrances']['door']}]
        first, _ = with_indoor(out, levels(), at_grade, to_metric=project, from_metric=unproject)
        second, _ = with_indoor(out, levels(), at_grade, to_metric=project, from_metric=unproject,
                               policy=IndoorPolicy(corridor_simplify_m=.20, corridor_clearance_m=.24))
        self.assertEqual(first['edges'][:len(out['edges'])], second['edges'][:len(out['edges'])])
        physical = lambda g: [(g['nodes'][a], g['nodes'][b], metres, flags, kind, trace)
                              for (a, b, metres, flags, _, kind), trace in zip(g['edges'], g['shapes'])
                              if kind != 'path']
        self.assertEqual(physical(first), physical(second))
        self.assertEqual(first['room_targets'], second['room_targets'])
        for room in first['room_targets']:
            self.assertEqual([first['nodes'][i] for i in first['targets'][room]],
                             [second['nodes'][i] for i in second['targets'][room]])

    def test_unproven_vertical_entrance_does_not_create_a_live_room(self):
        out = outdoors()
        graph, qa = with_indoor(out, levels(), [
            {'building': 'building', 'level': 1, 'position': xy(0, 3), 'outdoor_node': out['entrances']['door']},
        ], to_metric=project, from_metric=unproject, outdoor_height=lambda x, y: 4.0)
        self.assertEqual(qa['entrances'][0]['reason'], 'not_at_grade')
        self.assertEqual(graph['room_targets'], [])
        self.assertEqual(len(graph['nodes']), len(out['nodes']))
