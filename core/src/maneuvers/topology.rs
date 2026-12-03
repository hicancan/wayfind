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

pub(super) struct Chosen {
    pub outward: Option<f64>,
    pub choice: Option<BranchChoice>,
}

// An exact same physical arm can have duplicate graph records (e.g. each
// allowed mode supplied separately). Different branches to the same node
// remain different arms, even if their opening bearings match.
fn same_arm(graph: &Graph, a: usize, b: usize, node: usize) -> bool {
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
