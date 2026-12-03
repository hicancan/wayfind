use std::{
    cmp::Ordering,
    collections::{BTreeMap, BinaryHeap},
};

use crate::{
    geo,
    graph::{Edge, PUBLIC},
    maneuvers::{self, TrailEnd},
    EdgeKind, Endpoint, Error, Graph, Mode, Position, Result, Route, RoutePoint, RouteRequest,
    RouteResponse, RouteSegment, Snap,
};

mod quality;
mod transfer;
use quality::Rejection;

#[derive(Clone, Debug)]
pub(crate) struct Traversal {
    pub edge: usize,
    pub from: f64,
    pub to: f64,
}

impl Traversal {
    fn distance(&self, graph: &Graph) -> f64 {
        (self.to - self.from).abs() * graph.edges[self.edge].metres
    }
    fn duration(&self, graph: &Graph, mode: Mode) -> f64 {
        graph.edges[self.edge].seconds(mode, self.from, self.to)
    }
    fn cost(&self, graph: &Graph, mode: Mode, penalties: &[f64]) -> f64 {
        self.duration(graph, mode) * penalties[self.edge]
    }
}

struct Resolved {
    true_position: Option<Position>,
    snap: Option<Snap>,
    nodes: Vec<usize>,
}

struct Terminal {
    node: usize,
    traversal: Option<Traversal>,
    cost: f64,
}

#[derive(Clone)]
struct Entry {
    node: usize,
    cost: f64,
    estimate: f64,
}
impl PartialEq for Entry {
    fn eq(&self, other: &Self) -> bool {
        self.estimate == other.estimate && self.node == other.node
    }
}
impl Eq for Entry {}
impl Ord for Entry {
    fn cmp(&self, other: &Self) -> Ordering {
        other
            .estimate
            .total_cmp(&self.estimate)
            .then_with(|| other.node.cmp(&self.node))
    }
}
impl PartialOrd for Entry {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

impl Graph {
    fn resolve(&self, endpoint: &Endpoint, request: &RouteRequest) -> Result<Resolved> {
        match endpoint {
            Endpoint::Target { id } => Ok(Resolved {
                true_position: None,
                snap: None,
                nodes: self
                    .targets
                    .get(id)
                    .ok_or_else(|| Error::UnknownTarget(id.clone()))?
                    .clone(),
            }),
            Endpoint::Position { position, level } => Ok(Resolved {
                true_position: Some(*position),
                nodes: vec![],
                snap: Some(self.snap(
                    *position,
                    *level,
                    request.mode,
                    request.avoid_steps,
                    request.max_snap_distance_m,
                )?),
            }),
        }
    }

    fn terminals(
        &self,
        endpoint: &Resolved,
        origin: bool,
        mode: Mode,
        penalties: &[f64],
    ) -> Vec<Terminal> {
        if let Some(snap) = &endpoint.snap {
            let edge = &self.edges[snap.edge];
            [(edge.a, 0.0), (edge.b, 1.0)]
                .into_iter()
                .map(|(node, fraction)| {
                    let traversal = if origin {
                        Traversal {
                            edge: snap.edge,
                            from: snap.fraction,
                            to: fraction,
                        }
                    } else {
                        Traversal {
                            edge: snap.edge,
                            from: fraction,
                            to: snap.fraction,
                        }
                    };
                    let cost = traversal.cost(self, mode, penalties) + snap.distance_m / 1.25;
                    Terminal {
                        node,
                        traversal: Some(traversal),
                        cost,
                    }
                })
                .collect()
        } else {
            endpoint
                .nodes
                .iter()
                .map(|node| Terminal {
                    node: *node,
                    traversal: None,
                    cost: 0.0,
                })
                .collect()
        }
    }

    fn search(
        &self,
        origin: &Resolved,
        destination: &Resolved,
        request: &RouteRequest,
        penalties: &[f64],
    ) -> Result<Vec<Traversal>> {
        let starts = self.terminals(origin, true, request.mode, penalties);
        let goals = self.terminals(destination, false, request.mode, penalties);
        let speed = if request.mode == Mode::Bike {
            4.2
        } else {
            1.25
        };
        let heuristic = |node: usize| {
            goals
                .iter()
                .map(|goal| {
                    geo::haversine(self.nodes[node], self.nodes[goal.node]) * self.heuristic_scale
                        / speed
                        + goal.cost
                })
                .fold(f64::INFINITY, f64::min)
        };
        let mut best_cost = f64::INFINITY;
        let mut best_path = None;
        if let (Some(a), Some(b)) = (&origin.snap, &destination.snap) {
            if a.edge == b.edge {
                let path = Traversal {
                    edge: a.edge,
                    from: a.fraction,
                    to: b.fraction,
                };
                best_cost =
                    path.cost(self, request.mode, penalties) + (a.distance_m + b.distance_m) / 1.25;
                best_path = Some(vec![path]);
            }
        }
        let mut distance = vec![f64::INFINITY; self.nodes.len()];
        let mut parents: Vec<Option<(usize, Traversal)>> = vec![None; self.nodes.len()];
        let mut seeds: Vec<Option<Traversal>> = vec![None; self.nodes.len()];
        let mut queue = BinaryHeap::new();
        for start in starts {
            if start.cost < distance[start.node] {
                distance[start.node] = start.cost;
                seeds[start.node] = start.traversal;
                queue.push(Entry {
                    node: start.node,
                    cost: start.cost,
                    estimate: start.cost + heuristic(start.node),
                });
            }
        }
        while let Some(entry) = queue.pop() {
            if entry.estimate >= best_cost {
                break;
            }
            if entry.cost > distance[entry.node] {
                continue;
            }
            for goal in goals.iter().filter(|goal| goal.node == entry.node) {
                let cost = entry.cost + goal.cost;
                if cost < best_cost {
                    let mut path = Vec::new();
                    let mut at = entry.node;
                    while let Some((previous, traversal)) = &parents[at] {
                        path.push(traversal.clone());
                        at = *previous;
                    }
                    if let Some(seed) = &seeds[at] {
                        path.push(seed.clone());
                    }
                    path.reverse();
                    if let Some(last) = &goal.traversal {
                        path.push(last.clone());
                    }
                    best_cost = cost;
                    best_path = Some(path);
                }
            }
            for &(next, edge_id) in &self.adjacency[entry.node] {
                let edge = &self.edges[edge_id];
                if !edge.usable(request.mode, request.avoid_steps) {
                    continue;
                }
                let from = if edge.a == entry.node { 0.0 } else { 1.0 };
                let traversal = Traversal {
                    edge: edge_id,
                    from,
                    to: 1.0 - from,
                };
                let cost = entry.cost + traversal.cost(self, request.mode, penalties);
                if cost < distance[next] {
                    distance[next] = cost;
                    parents[next] = Some((entry.node, traversal));
                    queue.push(Entry {
                        node: next,
                        cost,
                        estimate: cost + heuristic(next),
                    });
                }
            }
        }
        best_path.ok_or(Error::NoRoute)
    }

    pub fn route(&self, request: &RouteRequest) -> Result<RouteResponse> {
        self.route_observed(request, |_, _| {})
    }

    // Private observer lets regression tests audit candidates without exposing
    // diagnostics or routing policy through the shared JSON protocol.
    fn route_observed(
        &self,
        request: &RouteRequest,
        mut observe: impl FnMut(&[Traversal], Option<Rejection>),
    ) -> Result<RouteResponse> {
        if !(1..=3).contains(&request.alternatives)
            || !request.max_snap_distance_m.is_finite()
            || request.max_snap_distance_m < 0.0
        {
            return Err(Error::Invalid(
                "alternatives must be 1..=3 and snap distance finite and nonnegative".into(),
            ));
        }
        let walk_request;
        let request = if request.mode == Mode::Bike && self.is_indoor(&request.origin)? {
            walk_request = RouteRequest {
                mode: Mode::Walk,
                ..request.clone()
            };
            &walk_request
        } else {
            request
        };
        let origin = self.resolve(&request.origin, request)?;
        if request.mode == Mode::Bike && self.is_indoor(&request.destination)? {
            return Ok(RouteResponse {
                routes: vec![self.bike_to_indoor(&origin, request)?],
            });
        }
        let destination = self.resolve(&request.destination, request)?;
        let mut penalties = vec![1.0; self.edges.len()];
        let best = self.search(&origin, &destination, request, &penalties)?;
        let first = self.materialize(&best, &origin, &destination, request);
        let best_duration = first.duration_s;
        let mut routes = vec![first];
        let mut paths = vec![best.clone()];
        let mut last = best;
        // Bounded penalty searches keep requests predictable on dense graphs.
        for _ in 0..16 {
            if routes.len() >= request.alternatives as usize {
                break;
            }
            for traversal in &last {
                penalties[traversal.edge] += 1.0;
            }
            let candidate = self.search(&origin, &destination, request, &penalties)?;
            let route = self.materialize(&candidate, &origin, &destination, request);
            let rejection = if route.duration_s > best_duration * 1.4 + 1e-6 {
                Some(Rejection::Stretch)
            } else if paths
                .iter()
                .any(|earlier| self.overlap(&candidate, earlier) > 0.75)
            {
                Some(Rejection::Sharing)
            } else if self.public_metres(&candidate) > self.public_metres(&paths[0]) + 1.0 {
                // A route that can stay inside is never offered one that goes out on the road.
                Some(Rejection::PublicRoad)
            } else {
                self.alternative_quality(&candidate, &route, request, best_duration)
            };
            observe(&candidate, rejection);
            last = candidate.clone();
            if rejection.is_none() {
                paths.push(candidate);
                routes.push(route);
            }
        }
        Ok(RouteResponse { routes })
    }

    fn public_metres(&self, path: &[Traversal]) -> f64 {
        path.iter()
            .filter(|t| self.edges[t.edge].flags & PUBLIC != 0)
            .map(|t| self.edges[t.edge].metres * (t.to - t.from).abs())
            .sum()
    }

    fn overlap(&self, a: &[Traversal], b: &[Traversal]) -> f64 {
        // A shortest positive-cost path cannot repeat an edge, except terminal
        // partials. Merge intervals so those partials never double count.
        let intervals = |path: &[Traversal]| {
            let mut map: BTreeMap<usize, Vec<(f64, f64)>> = BTreeMap::new();
            for t in path {
                map.entry(t.edge)
                    .or_default()
                    .push((t.from.min(t.to), t.from.max(t.to)));
            }
            for values in map.values_mut() {
                values.sort_by(|a, b| a.0.total_cmp(&b.0));
                let mut merged: Vec<(f64, f64)> = Vec::new();
                for &(low, high) in values.iter() {
                    if let Some(last) = merged.last_mut().filter(|last| last.1 >= low) {
                        last.1 = last.1.max(high);
                    } else {
                        merged.push((low, high));
                    }
                }
                *values = merged;
            }
            map
        };
        let (a, b) = (intervals(a), intervals(b));
        let length = |map: &BTreeMap<usize, Vec<(f64, f64)>>| {
            map.iter()
                .map(|(id, items)| {
                    items
                        .iter()
                        .map(|(x, y)| (y - x) * self.edges[*id].metres)
                        .sum::<f64>()
                })
                .sum::<f64>()
        };
        let denominator = length(&a).min(length(&b));
        if denominator < 1e-6 {
            return 1.0;
        }
        let mut shared = 0.0;
        for (id, left) in &a {
            if let Some(right) = b.get(id) {
                for &(lo, hi) in left {
                    for &(rl, rh) in right {
                        shared += (hi.min(rh) - lo.max(rl)).max(0.0) * self.edges[*id].metres;
                    }
                }
            }
        }
        shared / denominator
    }

    fn materialize(
        &self,
        path: &[Traversal],
        origin: &Resolved,
        destination: &Resolved,
        request: &RouteRequest,
    ) -> Route {
        let (mut route, trail) = self.materialize_geometry(path, origin, destination, request.mode);
        self.finalize(&mut route, &trail, request);
        route
    }

    fn finalize(&self, route: &mut Route, trail: &[TrailEnd], request: &RouteRequest) {
        route.maneuvers = maneuvers::generate(self, route, trail, request);
        route.via = crate::summary::via(self, route, request);
    }

    fn materialize_geometry(
        &self,
        path: &[Traversal],
        origin: &Resolved,
        destination: &Resolved,
        mode: Mode,
    ) -> (Route, Vec<TrailEnd>) {
        let mut trail = Vec::new();
        let mut route = Route {
            mode,
            via: String::new(),
            geometry: Vec::new(),
            path: Vec::new(),
            geometry_offsets_m: Vec::new(),
            distance_m: 0.0,
            duration_s: 0.0,
            mode_change: None,
            segments: Vec::new(),
            maneuvers: Vec::new(),
        };
        let start = origin
            .snap
            .as_ref()
            .map(|snap| {
                let mut point = self.snap_point(snap);
                point.position = origin.true_position.unwrap_or(snap.position);
                point
            })
            .or_else(|| {
                path.first().map(|t| {
                    let edge = &self.edges[t.edge];
                    self.path_point(edge, edge.point(t.from), t.from, t.from)
                })
            })
            .or_else(|| destination.snap.as_ref().map(|s| self.snap_point(s)))
            .unwrap_or_else(|| {
                self.node_data[origin
                    .nodes
                    .iter()
                    .find(|n| destination.nodes.contains(n))
                    .copied()
                    .unwrap_or(origin.nodes[0])]
                .route_point()
            });
        route.geometry.push(start.position);
        route.path.push(start.clone());
        route.geometry_offsets_m.push(0.0);
        if let Some(snap) = &origin.snap {
            let previous = route.segments.len();
            append(
                &mut route,
                vec![start, self.snap_point(snap)],
                snap.distance_m,
                snap.distance_m / 1.25,
                None,
                None,
                EdgeKind::Path,
            );
            if route.segments.len() > previous {
                trail.push(TrailEnd::default());
            }
        }
        for traversal in path {
            if (traversal.to - traversal.from).abs() < 1e-12 {
                continue;
            }
            let edge = &self.edges[traversal.edge];
            let distance = traversal.distance(self);
            let previous = route.segments.len();
            append(
                &mut route,
                edge.slice(traversal.from, traversal.to)
                    .into_iter()
                    .map(|(p, f)| self.path_point(edge, p, f, traversal.from))
                    .collect(),
                distance,
                traversal.duration(self, mode),
                Some(traversal.edge),
                edge.name.clone(),
                edge.kind,
            );
            if route.segments.len() > previous {
                let end = |fraction: f64| {
                    if fraction <= 1e-12 {
                        Some(edge.a)
                    } else if fraction >= 1.0 - 1e-12 {
                        Some(edge.b)
                    } else {
                        None
                    }
                };
                trail.push(TrailEnd {
                    start: end(traversal.from),
                    end: end(traversal.to),
                });
            }
        }
        if let (Some(true_point), Some(snap)) = (destination.true_position, &destination.snap) {
            let point = self.snap_point(snap);
            let previous = route.segments.len();
            append(
                &mut route,
                vec![
                    point.clone(),
                    RoutePoint {
                        position: true_point,
                        ..point
                    },
                ],
                snap.distance_m,
                snap.distance_m / 1.25,
                None,
                None,
                EdgeKind::Path,
            );
            if route.segments.len() > previous {
                trail.push(TrailEnd::default());
            }
        }
        (route, trail)
    }

    fn snap_point(&self, snap: &Snap) -> RoutePoint {
        self.path_point(
            &self.edges[snap.edge],
            snap.position,
            snap.fraction,
            snap.fraction,
        )
    }

    fn path_point(&self, edge: &Edge, position: Position, fraction: f64, from: f64) -> RoutePoint {
        let a = &self.node_data[edge.a];
        let b = &self.node_data[edge.b];
        // Crossing samples stay on the starting level until the next landing.
        // Endpoint vertices always retain their own level, even with equal XY.
        let owner = if fraction <= 1e-12 {
            a
        } else if fraction >= 1.0 - 1e-12 || from >= 1.0 - 1e-12 {
            b
        } else {
            a
        };
        RoutePoint {
            position,
            level: owner.2,
            height_m: a.3 * (1.0 - fraction) + b.3 * fraction,
            building: owner.4.clone(),
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn append(
    route: &mut Route,
    points: Vec<RoutePoint>,
    distance_m: f64,
    duration_s: f64,
    edge: Option<usize>,
    name: Option<String>,
    kind: EdgeKind,
) {
    if distance_m < 1e-8 && duration_s < 1e-8 && points.iter().all(|p| p == &points[0]) {
        return;
    }
    let start = route.geometry.len() - 1;
    let xy: Vec<_> = points.iter().map(|p| p.position).collect();
    let cumulative = geo::cumulative(&xy);
    let length = cumulative.last().copied().unwrap_or(0.0);
    for (i, p) in points.iter().enumerate().skip(1) {
        route.geometry.push(p.position);
        route.path.push(p.clone());
        let fraction = if length > 0.0 {
            cumulative[i] / length
        } else {
            i as f64 / (points.len() - 1) as f64
        };
        route
            .geometry_offsets_m
            .push(route.distance_m + distance_m * fraction);
    }
    route.segments.push(RouteSegment {
        geometry_start: start,
        geometry_end: route.geometry.len() - 1,
        distance_m,
        duration_s,
        edge,
        name,
        steps: kind == EdgeKind::Stairs,
        kind,
        from_level: points[0].level,
        to_level: points[points.len() - 1].level,
        mode: None,
    });
    route.distance_m += distance_m;
    route.duration_s += duration_s;
}

#[cfg(test)]
mod tests;
