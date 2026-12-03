"""Outdoor topology; no assumptions on the site or its metric projection."""
from collections import defaultdict
from dataclasses import dataclass
import heapq
import math

from shapely.geometry import LineString, Point, shape
from shapely.ops import transform
from shapely.strtree import STRtree

WALK, BIKE, STEPS, CONNECTOR, PUBLIC = 1, 2, 4, 8, 16


@dataclass(frozen=True)
class OutdoorPolicy:
    snap_m: float = 1.0
    search_deg: float = 1.2e-5
    wall_inset_m: float = 15.0
    gate_reach_m: float = 90.0
    public_kinds: frozenset[str] = frozenset({"secondary", "tertiary", "residential", "unclassified"})


def feature_id(feature):
    return feature['properties']['id']

def routing_target_id(entity_id, entities):
    """Resolve an entity to its outdoor-network target."""
    current=entities[entity_id]
    if current['properties'].get('kind')=='entrance':
        return entity_id
    seen=set()
    while current is not None:
        current_id=feature_id(current)
        if current_id in seen:
            raise ValueError(f'entity parent cycle: {current_id}')
        seen.add(current_id)
        if current['properties'].get('kind')=='building':
            return current_id
        parent=current['properties'].get('parent')
        if parent and parent not in entities:
            raise ValueError(f'unknown entity parent: {parent}')
        current=entities.get(parent) if parent else None
    if entities[entity_id]['properties'].get('kind') in {'floor','room'}:
        raise ValueError(f'indoor entity has no building: {entity_id}')
    return entity_id


def dist(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def nearest_node(coordinate, nodes_m, to_metric):
    xy = to_metric(*coordinate)
    return min(nodes_m, key=lambda node: dist(xy, nodes_m[node]))


def metric_gap(line,point,metric_point):
    near=line.interpolate(line.project(point))
    return dist(metric_point(near.coords[0]),metric_point(point.coords[0]))

def merge_points(points,metric_point,policy):
    """Map every point to one coordinate per junction drawn within SNAP_M."""
    unique=sorted(set(points)); geoms=[Point(c) for c in unique]
    tree=STRtree(geoms); parent=list(range(len(unique)))
    def root(i):
        while parent[i]!=i: parent[i]=parent[parent[i]]; i=parent[i]
        return i
    for i,p in enumerate(geoms):
        for j in tree.query(p,predicate='dwithin',distance=policy.search_deg):
            j=int(j)
            if j>i and dist(metric_point(unique[i]),metric_point(unique[j]))<=policy.snap_m: parent[root(j)]=root(i)
    return {c:unique[root(i)] for i,c in enumerate(unique)}

def cut_way(line,stops):
    """Split a way at its stops, passing through each stop's exact coordinate."""
    inner=sorted({(d,c) for d,c in stops if 1e-7<d<line.length-1e-7})
    if not inner: return [line]
    pieces=[]; current=[line.coords[0]]; along=0.0; coords=list(line.coords); at=0
    for a,b in zip(coords,coords[1:]):
        seg=dist(a,b)
        while at<len(inner) and inner[at][0]<=along+seg:
            stop=inner[at][1]; at+=1
            if stop!=current[-1]: current.append(stop); pieces.append(LineString(current)); current=[stop]
        if b!=current[-1]: current.append(b)
        along+=seg
    if len(current)>1: pieces.append(LineString(current))
    return pieces

def campus_wall(way_segments,junction,campus,gates,to_metric,metric_point,policy):
    """A campus is walled from the public roads around it: nothing joins one except at a gate.
    Returns the test for one edge, given its way and the junction coordinates of its ends."""
    if campus is None:
        def open_ground(*_): return False
        open_ground.public=open_ground
        return open_ground
    campus_m=transform(to_metric,campus)
    inner=campus_m.buffer(-policy.wall_inset_m)
    gate_points=[metric_point(c) for c in gates]
    def public(p,g): return p.get('kind') in policy.public_kinds and not inner.contains(Point(metric_point(g.interpolate(.5,normalized=True).coords[0])))
    on_road=set()
    for g,p in way_segments:
        if public(p,g): on_road.update(junction[c] for c in (g.coords[0],g.coords[-1]))
    def at_gate(c): return any(dist(metric_point(c),gate)<=policy.gate_reach_m for gate in gate_points)
    def walled(p,g,a,b):
        if public(p,g) or (a in on_road)==(b in on_road): return False
        road,other=(a,b) if a in on_road else (b,a)
        return campus_m.contains(Point(metric_point(other))) and not at_gate(road)
    walled.public=public
    return walled

def build_outdoor(ways, entrances, buildings=(), obstacles=(), *, to_metric, entities=(), campus=None, gates=(), wall=OutdoorPolicy()):
    """Return outdoor topology plus metric node positions, without a graph version.

    Roads and authored crossings share the same topological split/merge. Gates
    are coordinates, independent of how the author identified them. A future
    graph version is applied only after all authored networks have been joined.
    """
    def metric_point(coordinate):
        return to_metric(*coordinate)

    policy = wall
    coord_to_node={}; nodes=[]; nodes_m={}; edges=[]
    def node(c):
        key=(round(c[0],7),round(c[1],7))
        if key not in coord_to_node:
            i=len(nodes); coord_to_node[key]=i; nodes.append([key[0],key[1]]); nodes_m[i]=metric_point(key)
        return coord_to_node[key]
    # Linework meets at crossings and at T-junctions whose end sits a hair off the
    # other way.  Node both once at build time, so a junction is never lost to
    # coordinate rounding; anything wider than SNAP_M is authored as a way.
    geometries=[shape(f['geometry']) for f in ways]
    tree=STRtree(geometries)
    ends=[Point(c) for g in geometries for c in (g.coords[0],g.coords[-1])]
    end_tree=STRtree(ends)
    way_segments=[]
    for index,(f,g) in enumerate(zip(ways,geometries)):
        stops=[]
        for candidate_index in tree.query(g):
            if int(candidate_index)==index: continue
            intersection=g.intersection(geometries[int(candidate_index)])
            if intersection.is_empty: continue
            stack=[intersection]
            while stack:
                item=stack.pop()
                if item.geom_type=='Point': stops.append((g.project(item),g.interpolate(g.project(item)).coords[0]))
                elif item.geom_type in {'MultiPoint','GeometryCollection'}: stack.extend(item.geoms)
                elif item.geom_type in {'LineString','MultiLineString'}:
                    stack.extend(item.boundary.geoms if hasattr(item.boundary,'geoms') else [item.boundary])
        for end_index in end_tree.query(g,predicate='dwithin',distance=policy.search_deg):
            end=ends[int(end_index)]
            if int(end_index)//2!=index and metric_gap(g,end,metric_point)<=policy.snap_m: stops.append((g.project(end),end.coords[0]))
        way_segments.extend((piece,f['properties']) for piece in cut_way(g,stops))
    junction=merge_points([c for g,_ in way_segments for c in (g.coords[0],g.coords[-1])],metric_point,policy)
    drawn=set()
    wall=campus_wall(way_segments,junction,campus,gates,to_metric,metric_point,policy)
    for g,p in way_segments:
        coords=list(g.coords); coords[0]=junction[coords[0]]; coords[-1]=junction[coords[-1]]
        flags=(WALK if p.get('walk',True) else 0)|(BIKE if p.get('bike',True) else 0)|(STEPS if p.get('steps',False) else 0)
        if p.get('kind') in {'connector','access_connector'}: flags |= 8
        if wall.public(p,g): flags |= 16
        source=p.get('name') or None
        for a,b in zip(coords,coords[1:]):
            ia,ib=node(a),node(b); d=dist(nodes_m[ia],nodes_m[ib])
            pair=(min(ia,ib),max(ia,ib),flags)
            if wall(p,g,a,b): continue
            if ia!=ib and d>0 and pair not in drawn: drawn.add(pair); edges.append([ia,ib,round(d,3),flags,source])
    targets=defaultdict(list); ent_nodes={}
    for f in entrances:
        p=f['properties']; c=f['geometry']['coordinates']; n=nearest_node(c,nodes_m,to_metric)
        ent_nodes[p['id']]=n; targets[p['parent']].append(n)

    route_nodes_m=dict(nodes_m)
    # Only actual road access has a graph target. Contained entities refer to
    # their building's target instead of claiming an independent indoor route.
    entity_by_id={feature_id(f):f for f in entities}

    def point_target(feature):
        geometry=shape(feature.get('geometry')) if feature.get('geometry') else None
        if geometry is None or geometry.is_empty:
            raise ValueError(f'entity has no routable geometry: {feature_id(feature)}')
        point=geometry if geometry.geom_type=='Point' else geometry.representative_point()
        coordinate=(float(point.x),float(point.y))
        road=nearest_node(coordinate,nodes_m,to_metric)
        # The target is deliberately the nearest authored road node.  The
        # previous build created a synthetic edge from every place centroid;
        # those edges looked like roads to wayfind and polluted instructions.
        return road

    all_entrance_nodes=sorted({n for ns in targets.values() for n in ns})
    for feature in entities:
        entity_id=feature_id(feature)
        kind=feature['properties'].get('kind')
        if routing_target_id(entity_id,entity_by_id)!=entity_id:
            continue
        if kind=='entrance':
            target_nodes=[ent_nodes[entity_id]] if entity_id in ent_nodes else []
        elif kind=='campus':
            target_nodes=all_entrance_nodes
        elif kind=='building':
            target_nodes=targets.get(entity_id,[])
        elif kind in {'place','area'}:
            target_nodes=[point_target(feature)]
        else:
            target_nodes=[]
        if not target_nodes:
            raise ValueError(f'entity has no routable target: {entity_id}')
        targets[entity_id]=sorted(set(target_nodes))
    # Materialize the single wayfind graph contract. Each edge carries a small
    # two-point shape, so the router can return authored geometry without a
    # second linework file.
    names=[]; name_ids={}; compact=[]; shapes=[]
    for a,b,w,f,source in edges:
        if source is not None and source not in name_ids:
            name_ids[source]=len(names); names.append(source)
        compact.append([a,b,w,f,name_ids.get(source,-1)])
        shapes.append([nodes[a],nodes[b]])
    landmarks=[]; seen_landmarks=set()
    for feature in entities:
        props=feature.get('properties') or {}; label=(props.get('name') or '').strip()
        if props.get('kind') not in {'building','place'}:
            continue
        if not label or label in seen_landmarks: continue
        geometry=shape(feature.get('geometry')) if feature.get('geometry') else None
        if geometry is None or geometry.is_empty: continue
        point=geometry if geometry.geom_type=='Point' else geometry.representative_point()
        landmarks.append({'name':label,'at':[float(point.x),float(point.y)]}); seen_landmarks.add(label)
    network={'nodes':nodes,'edges':compact,'shapes':shapes,'names':names,
             'flags':{'walk':WALK,'bike':BIKE,'steps':STEPS,'connector':8,'public':16},
             'targets':{k:sorted(v) for k,v in sorted(targets.items())},
             'entrances':{k:ent_nodes[k] for k in sorted(ent_nodes)},
             'landmarks':landmarks,
             'stats':{'nodes':len(nodes),'edges':len(edges),'connector_edges':sum(1 for edge in edges if edge[3] & 8)}}
    return network,nodes_m,route_nodes_m

def shortest_distances(network,start,flag):
    edges=network['edges']; adj=defaultdict(list)
    for edge in edges:
        a,b,w,f=edge[:4]
        if f&flag: adj[a].append((b,w)); adj[b].append((a,w))
    d={start:0.0}; q=[(0.0,start)]
    while q:
        cost,x=heapq.heappop(q)
        if cost!=d[x]:continue
        for y,w in adj[x]:
            n=cost+w
            if n<d.get(y,float('inf')):d[y]=n;heapq.heappush(q,(n,y))
    return d
