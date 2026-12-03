//! One legal exterior cycle-to-walk boundary, without inventing parking data.
use std::collections::{BTreeSet, BinaryHeap};

use crate::{EdgeKind, Endpoint, Error, Graph, Mode, ModeChange, Result, Route, RouteRequest};

use super::{Entry, Resolved, Terminal, Traversal, PUBLIC};

/// Longer alternatives are not inferred from an arbitrary nearby road.
const MAX_WALK_TO_ENTRANCE_M: f64 = 20.0;

struct TransferNodes {
    at_entrance: BTreeSet<usize>,
    on_approach: BTreeSet<usize>,
}

struct MixedPath {
    bicycle: Vec<Traversal>,
    walk: Vec<Traversal>,
    boundary: usize,
}

impl Graph {
    pub(super) fn is_indoor(&self, endpoint: &Endpoint) -> Result<bool> {
        match endpoint {
            Endpoint::Position { level, .. } => Ok(*level != 0),
            Endpoint::Target { id } => self
                .targets
                .get(id)
                .map(|nodes| nodes.iter().all(|&node| self.node_data[node].2 != 0))
                .ok_or_else(|| Error::UnknownTarget(id.clone())),
        }
    }

    pub(super) fn bike_to_indoor(
        &self,
        origin: &Resolved,
        request: &RouteRequest,
    ) -> Result<Route> {
        let walk_request = RouteRequest {
            mode: Mode::Walk,
            ..request.clone()
        };
        let destination = self.resolve(&request.destination, &walk_request)?;
        let penalties = vec![1.0; self.edges.len()];
        let goals = self.terminals(&destination, false, Mode::Walk, &penalties);
        let transfers = self.transfer_nodes(&goals, request.avoid_steps);
        let best = self
            .search_mixed(origin, &goals, request, &penalties, &transfers.at_entrance)
            .or_else(|| {
                self.search_mixed(origin, &goals, request, &penalties, &transfers.on_approach)
            })
            .ok_or(Error::NoRoute)?;
        let boundary = Resolved {
            true_position: None,
            snap: None,
            nodes: vec![best.boundary],
        };
        let (mut route, mut trail) =
            self.materialize_geometry(&best.bicycle, origin, &boundary, Mode::Bike);
        let (walking, walking_trail) =
            self.materialize_geometry(&best.walk, &boundary, &destination, Mode::Walk);
        // Prefer the building actually entered on the selected legal walking leg.
        // Never imply a marked bicycle rack from an exterior road or walk spur.
        let entrance = walking
            .segments
            .iter()
            .find(|s| s.kind == EdgeKind::Door && s.from_level == 0 && s.to_level != 0)
            .ok_or(Error::NoRoute)?;
        let change = ModeChange {
            from: Mode::Bike,
            to: Mode::Walk,
            geometry_index: route.geometry.len() - 1,
            offset_m: route.distance_m,
            building: walking.path[entrance.geometry_end].building.clone(),
            walk_to_entrance_m: walking.geometry_offsets_m[entrance.geometry_start],
        };
        for segment in &mut route.segments {
            segment.mode = Some(Mode::Bike);
        }
        route.geometry.extend(walking.geometry.into_iter().skip(1));
        route.path.extend(walking.path.into_iter().skip(1));
        route.geometry_offsets_m.extend(
            walking
                .geometry_offsets_m
                .into_iter()
                .skip(1)
                .map(|d| d + change.offset_m),
        );
        route
            .segments
            .extend(walking.segments.into_iter().map(|mut s| {
                s.geometry_start += change.geometry_index;
                s.geometry_end += change.geometry_index;
                s.mode = Some(Mode::Walk);
                s
            }));
        route.distance_m += walking.distance_m;
        route.duration_s += walking.duration_s;
        route.mode_change = Some(change);
        trail.extend(walking_trail);
        self.finalize(&mut route, &trail, request);
        Ok(route)
    }

    fn transfer_nodes(&self, goals: &[Terminal], avoid_steps: bool) -> TransferNodes {
        // An entrance is eligible only if it reaches the final indoor target
        // via the indoor walking network using the caller's accessibility flags.
        let mut indoors = vec![false; self.nodes.len()];
        let mut stack = Vec::new();
        for goal in goals {
            if self.node_data[goal.node].2 != 0 && !indoors[goal.node] {
                indoors[goal.node] = true;
                stack.push(goal.node);
            }
        }
        while let Some(node) = stack.pop() {
            for &(next, edge) in &self.adjacency[node] {
                if !indoors[next]
                    && self.node_data[next].2 != 0
                    && self.edges[edge].usable(Mode::Walk, avoid_steps)
                {
                    indoors[next] = true;
                    stack.push(next);
                }
            }
        }
        let eligible = |node: usize| {
            self.adjacency[node].iter().any(|&(_, edge)| {
                let edge = &self.edges[edge];
                edge.kind == EdgeKind::Path
                    && edge.flags & PUBLIC == 0
                    && edge.usable(Mode::Bike, avoid_steps)
            })
        };
        let mut exact = BTreeSet::new();
        let mut approaches = BTreeSet::new();
        let mut exterior = BTreeSet::new();
        for edge in self
            .edges
            .iter()
            .filter(|e| e.kind == EdgeKind::Door && e.usable(Mode::Walk, avoid_steps))
        {
            let pair = match edge.levels {
                [0, inside] if inside != 0 => Some((edge.a, edge.b)),
                [inside, 0] if inside != 0 => Some((edge.b, edge.a)),
                _ => None,
            };
            if let Some((outer, inner)) = pair {
                if indoors[inner] {
                    exterior.insert(outer);
                    if eligible(outer) {
                        exact.insert(outer);
                    }
                }
            }
        }
        // Walk a bounded, authored outdoor approach. Don't draw an unproven
        // connector to an arbitrary bike road or through a barrier.
        for gate in exterior {
            let mut queue = BinaryHeap::from([Entry {
                node: gate,
                cost: 0.0,
                estimate: 0.0,
            }]);
            let mut seen = BTreeSet::new();
            while let Some(entry) = queue.pop() {
                if !seen.insert(entry.node) {
                    continue;
                }
                if eligible(entry.node) {
                    approaches.insert(entry.node);
                    continue;
                }
                for &(node, id) in &self.adjacency[entry.node] {
                    let edge = &self.edges[id];
                    let cost = entry.cost + edge.metres;
                    if edge.levels == [0, 0]
                        && edge.kind == EdgeKind::Path
                        && edge.usable(Mode::Walk, avoid_steps)
                        && cost <= MAX_WALK_TO_ENTRANCE_M
                        && !seen.contains(&node)
                    {
                        queue.push(Entry {
                            node,
                            cost,
                            estimate: cost,
                        });
                    }
                }
            }
        }
        TransferNodes {
            at_entrance: exact,
            on_approach: approaches,
        }
    }

    fn search_mixed(
        &self,
        origin: &Resolved,
        goals: &[Terminal],
        request: &RouteRequest,
        penalties: &[f64],
        transfers: &BTreeSet<usize>,
    ) -> Option<MixedPath> {
        if transfers.is_empty() {
            return None;
        }
        // Dijkstra over two copies of the graph. Cycling can switch once on
        // a legal approach, but walking cannot acquire a bike from mid-route.
        let n = self.nodes.len();
        let mut distance = vec![f64::INFINITY; n.checked_mul(2)?];
        let mut parents: Vec<Option<(usize, Option<Traversal>)>> = vec![None; distance.len()];
        let mut seeds = vec![None; n];
        let mut queue = BinaryHeap::new();
        for start in self.terminals(origin, true, Mode::Bike, penalties) {
            if self.node_data[start.node].2 == 0 && start.cost < distance[start.node] {
                distance[start.node] = start.cost;
                seeds[start.node] = start.traversal;
                queue.push(Entry {
                    node: start.node,
                    cost: start.cost,
                    estimate: start.cost,
                });
            }
        }
        let mut best = f64::INFINITY;
        let mut selected = None;
        while let Some(entry) = queue.pop() {
            if entry.cost >= best {
                break;
            }
            if entry.cost > distance[entry.node] {
                continue;
            }
            let walking = entry.node >= n;
            let node = entry.node % n;
            let mode = if walking { Mode::Walk } else { Mode::Bike };
            if walking {
                for goal in goals.iter().filter(|goal| goal.node == node) {
                    let cost = entry.cost + goal.cost;
                    if cost < best {
                        best = cost;
                        selected = Some((entry.node, goal.traversal.clone()));
                    }
                }
            } else if transfers.contains(&node) && entry.cost < distance[node + n] {
                distance[node + n] = entry.cost;
                parents[node + n] = Some((entry.node, None));
                queue.push(Entry {
                    node: node + n,
                    cost: entry.cost,
                    estimate: entry.cost,
                });
            }
            for &(next, edge_id) in &self.adjacency[node] {
                let edge = &self.edges[edge_id];
                if !edge.usable(mode, request.avoid_steps)
                    || (walking
                        && edge.kind != EdgeKind::Door
                        && edge.levels.contains(&0)
                        && edge.reaches_another_level())
                {
                    continue;
                }
                let from = if edge.a == node { 0.0 } else { 1.0 };
                let traversal = Traversal {
                    edge: edge_id,
                    from,
                    to: 1.0 - from,
                };
                let cost = entry.cost + traversal.cost(self, mode, penalties);
                let next = next + if walking { n } else { 0 };
                if cost < distance[next] {
                    distance[next] = cost;
                    parents[next] = Some((entry.node, Some(traversal)));
                    queue.push(Entry {
                        node: next,
                        cost,
                        estimate: cost,
                    });
                }
            }
        }
        let (mut at, goal) = selected?;
        let mut bicycle = Vec::new();
        let mut walk: Vec<_> = goal.into_iter().collect();
        let mut boundary = None;
        while let Some((previous, traversal)) = &parents[at] {
            match traversal {
                Some(t) if at >= n => walk.push(t.clone()),
                Some(t) => bicycle.push(t.clone()),
                None => boundary = Some(*previous),
            }
            at = *previous;
        }
        if let Some(seed) = seeds.get(at).and_then(|s| s.as_ref()) {
            bicycle.push(seed.clone());
        }
        bicycle.reverse();
        walk.reverse();
        Some(MixedPath {
            bicycle,
            walk,
            boundary: boundary?,
        })
    }
}
