//! Branch orientation is read at the current arm, not from a bend later on
//! the route. Graph edge IDs are never a spoken discriminator.
use crate::{geo, BranchChoice, BranchReference, EdgeKind, Graph, Mode, Position};

const BEARING_M: f64 = 2.0;
// Same direction must be visibly preferable to use the shorter "forward"
// wording. These are wording criteria only, never a junction filter.
const FORWARD_MAX_DEG: f64 = 45.0;
const FORWARD_GAP_DEG: f64 = 15.0;
const ORDER_STEP_DEG: f64 = 1.0;
// This is only a graph representation cutoff for untyped, unlabelled
// dead-end terminal noise (< a single step); it never suppresses a door,
// target, continuing branch or the current route.
const POINT_STUB_M: f64 = 0.10;
const NAMED_LANE_M: f64 = 30.0;
const SAME_LINE_M: f64 = 0.05;

pub(super) struct Chosen {
    pub outward: Option<f64>,
    pub choice: Option<BranchChoice>,
}

// An exact same physical arm can have duplicate graph records (e.g. each
// allowed mode supplied separately). Different branches to the same node
// remain different arms, even if their opening bearings match.
fn exact_same_arm(graph: &Graph, a: usize, b: usize, node: usize) -> bool {
    let (a, b) = (&graph.edges[a], &graph.edges[b]);
    let (rev_a, rev_b) = (a.a != node, b.a != node);
    let (to_a, to_b) = (if rev_a { a.a } else { a.b }, if rev_b { b.a } else { b.b });
    let at =
        |points: &[Position], reverse, i| points[if reverse { points.len() - 1 - i } else { i }];
    to_a == to_b
        && a.kind == b.kind
        && a.points.len() == b.points.len()
        && (0..a.points.len()).all(|i| at(&a.points, rev_a, i) == at(&b.points, rev_b, i))
}

fn same_arm(graph: &Graph, a: usize, b: usize, node: usize) -> bool {
    exact_same_arm(graph, a, b, node) || same_named_lane(graph, a, b, node)
}

fn other(graph: &Graph, id: usize, node: usize) -> usize {
    let e = &graph.edges[id];
    if e.a == node {
        e.b
    } else {
        e.a
    }
}

fn trace(graph: &Graph, id: usize, from: usize) -> impl Iterator<Item = Position> + '_ {
    let e = &graph.edges[id];
    let forward = e.a == from;
    (0..e.points.len()).map(move |i| e.points[if forward { i } else { e.points.len() - 1 - i }])
}

/// A named continuous lane can be encoded twice: one arc plus several
/// successive sub-arcs. Never collapse across a third legal or illegal arm,
/// target, different surface level/building, or intervening typed feature.
/// This only normalizes the human choice; the graph/path/cost are untouched.
fn same_named_lane(graph: &Graph, x: usize, y: usize, from: usize) -> bool {
    let (long, short) = if graph.edges[x].geometric_length() >= graph.edges[y].geometric_length() {
        (x, y)
    } else {
        (y, x)
    };
    let edge = &graph.edges[long];
    let len = edge.geometric_length();
    let name = edge.name.as_deref().filter(|s| !s.trim().is_empty());
    if len > NAMED_LANE_M || name.is_none() || edge.kind != EdgeKind::Path {
        return false;
    }
    let destination = other(graph, long, from);
    let level = graph.node_data[from].2;
    let building = &graph.node_data[from].4;
    let usable_piece = |id, next: usize| {
        let e: &crate::graph::Edge = &graph.edges[id];
        e.kind == EdgeKind::Path
            && e.flags == edge.flags
            && e.name.as_deref() == name
            && graph.node_data[next].2 == level
            && &graph.node_data[next].4 == building
    };
    if !usable_piece(long, destination) {
        return false;
    }
    let long_trace: Vec<_> = trace(graph, long, from).collect();
    let mut chain = vec![graph.nodes[from]];
    let mut previous = from;
    let mut current = from;
    let mut id = short;
    let mut accumulated = 0.0;
    for _ in 0..graph.nodes.len() {
        let next = other(graph, id, current);
        if next == previous && current != from || next == from || !usable_piece(id, next) {
            return false;
        }
        accumulated += graph.edges[id].geometric_length();
        if accumulated > len + SAME_LINE_M {
            return false;
        }
        chain.extend(trace(graph, id, current).skip(1));
        let f = if len <= 1e-7 {
            0.
        } else {
            (accumulated / len).clamp(0.0, 1.0)
        };
        let z = graph.node_data[from].3 * (1.0 - f) + graph.node_data[destination].3 * f;
        if (graph.node_data[next].3 - z).abs() > SAME_LINE_M {
            return false;
        }
        if next == destination {
            let long_arc = geo::cumulative(&long_trace);
            let chain_arc = geo::cumulative(&chain);
            if (len - accumulated).abs() > SAME_LINE_M {
                return false;
            }
            let samples = (len / 0.20).ceil().max(1.0) as usize;
            // Check vertices from both traces as well as regular arc samples.
            let fractions = (0..=samples)
                .map(|i| i as f64 / samples as f64)
                .chain(long_arc.iter().filter(|_| len > 1e-7).map(|&m| m / len))
                .chain(
                    chain_arc
                        .iter()
                        .filter(|_| accumulated > 1e-7)
                        .map(|&m| m / accumulated),
                );
            return fractions.into_iter().all(|f| {
                geo::haversine(
                    geo::point_at(&long_trace, &long_arc, f * len),
                    geo::point_at(&chain, &chain_arc, f * accumulated),
                ) <= SAME_LINE_M
            });
        }
        if graph.target_nodes.contains(&next) || graph.adjacency[next].len() != 2 {
            return false;
        }
        let Some((_, next_id)) = graph.adjacency[next].iter().find(|&&(_, e)| e != id) else {
            return false;
        };
        previous = current;
        current = next;
        id = *next_id;
    }
    false
}

fn outward(graph: &Graph, edge: usize, node: usize, metres: f64) -> Option<f64> {
    let e = &graph.edges[edge];
    let length = e.geometric_length();
    if length <= 1e-7 {
        return None;
    }
    let fraction = (metres / length).min(1.0);
    let local = if e.a == node {
        fraction
    } else {
        1.0 - fraction
    };
    let start = graph.nodes[node];
    let point = e.point(local);
    (geo::haversine(start, point) > 1e-7).then(|| geo::bearing(start, point))
}

pub(super) fn route_bearing(points: &[Position], offsets: &[f64], forward: bool) -> Option<f64> {
    let length = offsets.last().copied().unwrap_or(0.0);
    if length <= 1e-7 {
        return None;
    }
    let distance = BEARING_M.min(length);
    let (a, b) = if forward {
        (points[0], geo::point_at(points, offsets, distance))
    } else {
        (
            geo::point_at(points, offsets, length - distance),
            points[points.len() - 1],
        )
    };
    (geo::haversine(a, b) > 1e-7).then(|| geo::bearing(a, b))
}

#[allow(clippy::too_many_arguments)]
pub(super) fn choose(
    graph: &Graph,
    node: usize,
    incoming: Option<usize>,
    selected: usize,
    mode: Mode,
    avoid_steps: bool,
    approach: Option<f64>,
    to_level: i32,
) -> Chosen {
    let kind = graph.edges[selected].kind;
    let recrossing = incoming.is_some_and(|id| same_arm(graph, id, selected, node));
    let mut arms = Vec::new();
    for &(next, id) in &graph.adjacency[node] {
        let edge = &graph.edges[id];
        let point_stub = id != selected
            && edge.kind == EdgeKind::Path
            && edge.metres <= POINT_STUB_M
            && edge.geometric_length() <= POINT_STUB_M
            && graph.adjacency[next].len() == 1
            && !graph.target_nodes.contains(&next);
        if point_stub
            || edge.kind != kind
            || graph.node_data[next].2 != to_level
            || !edge.usable(mode, avoid_steps)
            || (!recrossing && incoming.is_some_and(|old| same_arm(graph, old, id, node)))
        {
            continue;
        }
        if !arms.iter().any(|old| same_arm(graph, *old, id, node)) {
            arms.push(id);
        }
    }
    let selected_heading = outward(graph, selected, node, BEARING_M);
    if arms.len() < 2 && !recrossing {
        return Chosen {
            outward: selected_heading,
            choice: None,
        };
    }

    let angle = |bearing: f64| approach.map_or(bearing, |heading| geo::angle(heading, bearing));
    let order = |id: usize| {
        let bearing_key = |m| {
            outward(graph, id, node, m)
                .map_or(i32::MAX, |a| (angle(a) / ORDER_STEP_DEG).round() as i32)
        };
        [BEARING_M, 4.0, 8.0, 16.0, 32.0, f64::INFINITY].map(bearing_key)
    };
    // In a shared-mouth fork the farther bearings, not incidental edge
    // indexing, distinguish arms. Most graphs have a distinct first key.
    arms.sort_by(|&left, &right| {
        let endpoint = |id: usize| {
            let e = &graph.edges[id];
            let other = if e.a == node { e.b } else { e.a };
            (&graph.node_data[other], e)
        };
        let (a, ea) = endpoint(left);
        let (b, eb) = endpoint(right);
        order(left)
            .cmp(&order(right))
            .then_with(|| a.0.total_cmp(&b.0))
            .then_with(|| a.1.total_cmp(&b.1))
            .then_with(|| a.3.total_cmp(&b.3))
            .then_with(|| a.4.cmp(&b.4))
            .then_with(|| ea.name.cmp(&eb.name))
    });
    let Some(selected_index) = arms
        .iter()
        .position(|&id| same_arm(graph, selected, id, node))
    else {
        return Chosen {
            outward: selected_heading,
            choice: None,
        };
    };
    let gap = selected_heading.map_or(f64::INFINITY, |a| angle(a).abs());
    let forward = !recrossing
        && kind == EdgeKind::Path
        && approach.is_some()
        && gap <= FORWARD_MAX_DEG
        && arms.iter().enumerate().all(|(i, &id)| {
            i == selected_index
                || outward(graph, id, node, BEARING_M)
                    .is_some_and(|b| angle(b).abs() >= gap + FORWARD_GAP_DEG)
        });
    let backward = kind == EdgeKind::Path && approach.is_some() && gap >= 135.0;
    let shared_mouth = selected_heading.is_some_and(|selected_bearing| {
        arms.iter().enumerate().any(|(i, &id)| {
            i != selected_index
                && outward(graph, id, node, BEARING_M).is_some_and(|b| {
                    (angle(b) / ORDER_STEP_DEG).round()
                        == (angle(selected_bearing) / ORDER_STEP_DEG).round()
                })
        })
    });
    Chosen {
        outward: selected_heading,
        choice: Some(BranchChoice {
            reference: if approach.is_some() {
                BranchReference::Approach
            } else {
                BranchReference::North
            },
            arm_kind: kind,
            ordinal: selected_index + 1,
            count: arms.len(),
            forward,
            backward,
            turn_back: recrossing,
            shared_mouth,
        }),
    }
}
