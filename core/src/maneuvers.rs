use crate::{
    geo, graph::CONNECTOR, instructions, EdgeKind, Endpoint, Graph, LandmarkRelation, Maneuver,
    ManeuverAction, ManeuverLandmark, ManeuverType, Modifier, Route, RouteRequest, RouteSegment,
};

pub(crate) fn classify(degrees: f64) -> Modifier {
    match (degrees < 0.0, degrees.abs()) {
        (_, d) if d < 15.0 => Modifier::Ahead,
        (true, d) if d < 45.0 => Modifier::SlightLeft,
        (false, d) if d < 45.0 => Modifier::SlightRight,
        (true, d) if d < 135.0 => Modifier::Left,
        (false, d) if d < 135.0 => Modifier::Right,
        (true, _) => Modifier::SharpLeft,
        (false, _) => Modifier::SharpRight,
    }
}

pub(crate) fn generate(graph: &Graph, route: &Route, request: &RouteRequest) -> Vec<Maneuver> {
    let geometry_offsets = geo::cumulative(&route.geometry);
    let total = geometry_offsets.last().copied().unwrap_or(0.0);
    let bearings = |index: usize| {
        let at = geometry_offsets[index];
        // Do not sample across a neighbouring decision on a tiny join: that
        // would smear two opposite turns into unrelated slight turns.
        let low = route
            .segments
            .iter()
            .find(|s| s.geometry_end == index)
            .map_or(0.0, |s| geometry_offsets[s.geometry_start]);
        let high = route
            .segments
            .iter()
            .find(|s| s.geometry_start == index)
            .map_or(total, |s| geometry_offsets[s.geometry_end]);
        let before = geo::point_at(&route.geometry, &geometry_offsets, (at - 10.0).max(low));
        let after = geo::point_at(&route.geometry, &geometry_offsets, (at + 10.0).min(high));
        let p = route.geometry[index];
        let incoming = if at > 1e-6 {
            geo::bearing(before, p)
        } else {
            geo::bearing(p, after)
        };
        let outgoing = if at < total - 1e-6 {
            geo::bearing(p, after)
        } else {
            incoming
        };
        (incoming, outgoing)
    };
    let make = |kind, modifier, index: usize, name: Option<String>| {
        let (before, after) = bearings(index);
        Maneuver {
            kind,
            modifier,
            position: route.geometry[index],
            bearing_before: before,
            bearing_after: after,
            offset_m: route.geometry_offsets_m[index],
            distance_to_next_m: 0.0,
            way_name: name,
            target_id: None,
            target_label: None,
            walk_to_entrance_m: None,
            from_level: None,
            to_level: None,
            room: false,
            landmark: None,
            leads_to_arrival: false,
            following_actions: Vec::new(),
            instruction: String::new(),
        }
    };
    let first_name = route.segments.first().and_then(|s| s.name.clone());
    let mut result = vec![make(ManeuverType::Depart, Modifier::Ahead, 0, first_name)];
    let mut minor_joins = Vec::new();
    let mut protected = Vec::new();
    let (stair_end, stair_continuation) = stair_runs(route);
    let mode_change = |index| {
        let at = route
            .mode_change
            .as_ref()
            .filter(|at| at.geometry_index == index)?;
        let mut m = make(ManeuverType::ModeChange, Modifier::Ahead, index, None);
        m.from_level = Some(0);
        m.to_level = Some(0);
        m.target_id = at.building.clone();
        m.target_label = at
            .building
            .as_deref()
            .and_then(|id| graph.target_label(id))
            .map(str::to_owned);
        m.walk_to_entrance_m = Some(at.walk_to_entrance_m);
        Some(m)
    };
    if let Some(m) = mode_change(0) {
        result[0].from_level = Some(0);
        result.push(m);
    }
    let entry = |i: usize, segment: &RouteSegment| {
        if stair_continuation[i] {
            return None;
        }
        let kind = match segment.kind {
            EdgeKind::Door => ManeuverType::Door,
            EdgeKind::Stairs => ManeuverType::Stairs,
            EdgeKind::Lift => ManeuverType::Lift,
            EdgeKind::Path => return None,
        };
        let mut m = make(
            kind,
            Modifier::Ahead,
            segment.geometry_start,
            segment.name.clone(),
        );
        if segment.kind != EdgeKind::Stairs || segment.from_level != segment.to_level {
            m.from_level = Some(segment.from_level);
            m.to_level = Some(stair_end[i].unwrap_or(segment.to_level));
        }
        Some(m)
    };
    if let Some(m) = route.segments.first().and_then(|segment| entry(0, segment)) {
        // A direct transfer provides no horizontal departure bearing.
        result[0].from_level = m.from_level;
        result.push(m);
    }
    for (i, pair) in route.segments.windows(2).enumerate() {
        let (incoming, outgoing) = (&pair[0], &pair[1]);
        let index = outgoing.geometry_start;
        let (before, after) = bearings(index);
        let modifier = classify(geo::angle(before, after));
        let mode = route.mode_at_vertex(index);
        let changes_mode = route
            .mode_change
            .as_ref()
            .is_some_and(|at| at.geometry_index == index);
        if index != 0 {
            if let Some(m) = mode_change(index) {
                result.push(m);
            }
        }
        let leaving = match incoming.kind {
            EdgeKind::Lift if outgoing.kind != EdgeKind::Lift => Some(ManeuverType::ExitLift),
            EdgeKind::Stairs
                if incoming.from_level != incoming.to_level
                    && outgoing.kind != EdgeKind::Stairs =>
            {
                Some(ManeuverType::ExitStairs)
            }
            _ => None,
        };
        if let Some(kind) = leaving {
            // A vertical or coincident transfer does not tell us which way the
            // rider faces. Give an absolute outgoing heading in that case.
            let turn = if geo::haversine(
                route.geometry[incoming.geometry_start],
                route.geometry[index],
            ) < 0.1
            {
                Modifier::Ahead
            } else {
                modifier
            };
            let mut m = make(kind, turn, index, outgoing.name.clone());
            m.from_level = Some(incoming.to_level);
            m.to_level = Some(incoming.to_level);
            result.push(m);
        }
        if outgoing.kind != EdgeKind::Path {
            if outgoing.kind != EdgeKind::Stairs
                || !incoming.steps
                || outgoing.from_level != outgoing.to_level
            {
                if let Some(m) = entry(i + 1, outgoing) {
                    result.push(m);
                }
            }
            continue;
        }
        if changes_mode || leaving.is_some() || incoming.kind == EdgeKind::Door {
            continue;
        }
        // True-position connectors have no network decision to announce.
        if incoming.edge.is_none() || outgoing.edge.is_none() {
            continue;
        }
        let delta = geo::angle(before, after).abs();
        // Small entrance spurs and short unnamed links are joins rather than
        // independent junctions. Keep substantial changes of direction.
        let short_join = |id: usize| {
            let edge = &graph.edges[id];
            edge.flags & CONNECTOR != 0
                || edge.metres <= 10.0
                || (edge.metres <= 25.0 && (edge.name.is_none() || incoming.name == outgoing.name))
        };
        let node = incoming.edge.and_then(|id| {
            let edge = &graph.edges[id];
            [edge.a, edge.b].into_iter().find(|n| {
                graph.node_data[*n].2 == route.path[index].level
                    && geo::haversine(graph.nodes[*n], route.geometry[index]) < 0.05
            })
        });
        let only_joins = incoming.edge.is_some_and(short_join)
            || outgoing.edge.is_some_and(short_join)
            || node.is_some_and(|n| {
                let branches: Vec<_> = graph.adjacency[n]
                    .iter()
                    .filter(|(_, id)| {
                        Some(*id) != incoming.edge
                            && Some(*id) != outgoing.edge
                            && graph.edges[*id].usable(mode, request.avoid_steps)
                    })
                    .collect();
                !branches.is_empty() && branches.iter().all(|(_, id)| short_join(*id))
            });
        let ambiguous = incoming.edge.is_some_and(|id| {
            let edge = &graph.edges[id];
            let p = route.geometry[index];
            let node = if graph.node_data[edge.a].2 == route.path[index].level
                && geo::haversine(p, graph.nodes[edge.a]) < 0.05
            {
                Some(edge.a)
            } else if graph.node_data[edge.b].2 == route.path[index].level
                && geo::haversine(p, graph.nodes[edge.b]) < 0.05
            {
                Some(edge.b)
            } else {
                None
            };
            node.is_some_and(|node| {
                graph.adjacency[node]
                    .iter()
                    .filter(|(_, candidate)| {
                        if Some(*candidate) == incoming.edge {
                            return false;
                        }
                        let edge = &graph.edges[*candidate];
                        if edge.reaches_another_level()
                            || (route.path[index].level != 0 && edge.kind != EdgeKind::Path)
                            || !edge.usable(mode, request.avoid_steps)
                        {
                            return false;
                        }
                        let fraction = if edge.a == node { 0.0 } else { 1.0 };
                        let step = (10.0 / edge.geometric_length().max(1e-6)).min(1.0);
                        let to = if fraction == 0.0 { step } else { 1.0 - step };
                        geo::angle(before, geo::bearing(p, edge.point(to))).abs() < 45.0
                    })
                    .count()
                    >= 2
            })
        });
        let indoors = route.path[index].level != 0;
        // A room door we pass without entering is not a same-corridor
        // fork. Actual taken door/stair/lift edges are always independent.
        let significant_fork = indoors && ambiguous;
        if significant_fork {
            protected.push(route.geometry_offsets_m[index]);
        }
        if only_joins && !significant_fork && delta < if indoors { 30.0 } else { 60.0 - 1e-6 } {
            minor_joins.push(route.geometry_offsets_m[index]);
        }
        if modifier != Modifier::Ahead {
            result.push(make(
                ManeuverType::Turn,
                modifier,
                index,
                outgoing.name.clone(),
            ));
        } else if (!indoors && incoming.name != outgoing.name) || ambiguous {
            result.push(make(
                ManeuverType::Continue,
                Modifier::Ahead,
                index,
                outgoing.name.clone(),
            ));
        }
    }
    let mut side = Modifier::Ahead;
    if let Some(last) = route.segments.last().filter(|s| {
        s.edge.is_none()
            || s.edge
                .is_some_and(|id| graph.edges[id].flags & CONNECTOR != 0)
    }) {
        let index = last.geometry_start;
        let at = geometry_offsets[index];
        if at > 0.1 && last.distance_m > 0.1 {
            let before = geo::point_at(&route.geometry, &geometry_offsets, (at - 10.0).max(0.0));
            let turn = geo::angle(
                geo::bearing(before, route.geometry[index]),
                geo::bearing(route.geometry[index], route.geometry[last.geometry_end]),
            );
            if turn < -15.0 {
                side = Modifier::Left;
            } else if turn > 15.0 {
                side = Modifier::Right;
            }
        }
    }
    result.push(make(
        ManeuverType::Arrive,
        side,
        route.geometry.len() - 1,
        None,
    ));
    if let Endpoint::Target { id } = &request.origin {
        result[0].target_id = Some(id.clone());
        result[0].target_label = graph.target_label(id).map(str::to_owned);
    }
    simplify(&mut result, route, &minor_joins, &protected, graph);
    if let Endpoint::Target { id } = &request.destination {
        if let Some(last) = result.last_mut() {
            last.target_id = Some(id.clone());
            last.target_label = graph.target_label(id).map(str::to_owned);
            last.room = graph.room_targets.contains(id);
        }
    }
    for index in 0..result.len() {
        result[index].distance_to_next_m = result
            .get(index + 1)
            .map_or(0.0, |next| next.offset_m - result[index].offset_m);
        result[index].leads_to_arrival = result
            .get(index + 1)
            .is_some_and(|m| m.kind == ManeuverType::Arrive);
        let indoors = !outdoor_at(route, result[index].offset_m);
        if result[index].kind == ManeuverType::Turn {
            if !indoors {
                result[index].landmark = landmark(graph, &result[index], None);
            } else if let Some(next) = result.get(index + 1).filter(|next| {
                next.kind == ManeuverType::Stairs
                    && (0.0..=1.5).contains(&(next.offset_m - result[index].offset_m))
                    && next.from_level
                        == Some(route.path[vertex_at(route, result[index].offset_m)].level)
            }) {
                // The typed next route edge places the stair, not a nearby
                // guess or the name of an unrelated floor; its own prompt remains.
                result[index].landmark = Some(ManeuverLandmark {
                    name: "楼梯口".into(),
                    at: next.position,
                    relation: LandmarkRelation::Ahead,
                });
            }
        }
        result[index].instruction = instructions::chinese_in_context(
            &result[index],
            route.mode_at(result[index].offset_m),
            indoors,
        );
    }
    result
}

/// Group only directly consecutive floor-changing edges in the same stair
/// chain and direction. True corridor, door, lift, reversal, and building
/// boundaries all break it. Physical edges/landings and costs stay intact.
fn stair_runs(route: &Route) -> (Vec<Option<i32>>, Vec<bool>) {
    let mut end_level = vec![None; route.segments.len()];
    let mut continuation = vec![false; route.segments.len()];
    let mut i = 0;
    while i < route.segments.len() {
        let first = &route.segments[i];
        if first.kind != EdgeKind::Stairs || first.from_level == first.to_level {
            i += 1;
            continue;
        }
        let direction = first.to_level.cmp(&first.from_level);
        let building = &route.path[first.geometry_start].building;
        let mut level = first.to_level;
        let mut end = i + 1;
        if route.path[first.geometry_end].building == *building {
            while let Some(next) = route.segments.get(end).filter(|next| {
                next.kind == EdgeKind::Stairs
                    && next.from_level == level
                    && next.to_level.cmp(&next.from_level) == direction
                    && route.path[next.geometry_end].building == *building
            }) {
                level = next.to_level;
                continuation[end] = true;
                end += 1;
            }
        }
        end_level[i] = Some(level);
        i = end;
    }
    (end_level, continuation)
}

fn vertex_at(route: &Route, offset: f64) -> usize {
    route
        .geometry_offsets_m
        .partition_point(|sample| *sample <= offset + 1e-6)
        .saturating_sub(1)
}

fn outdoor_at(route: &Route, offset: f64) -> bool {
    route.path[vertex_at(route, offset)].level == 0
}

fn same_corridor(route: &Route, a: &Maneuver, b: &Maneuver) -> bool {
    let start = &route.path[vertex_at(route, a.offset_m)];
    let end = &route.path[vertex_at(route, b.offset_m)];
    let stays =
        |item: &crate::RoutePoint| item.level == start.level && item.building == start.building;
    let between = route.segments.iter().filter(|s| {
        route.geometry_offsets_m[s.geometry_end] >= a.offset_m - 1e-6
            && route.geometry_offsets_m[s.geometry_start] <= b.offset_m + 1e-6
    });
    start.level != 0
        && stays(end)
        && a.way_name == b.way_name
        && between.into_iter().all(|s| {
            s.kind == EdgeKind::Path
                && stays(&route.path[s.geometry_start])
                && stays(&route.path[s.geometry_end])
        })
}

fn corridor_offset_m(route: &Route, a: &Maneuver, b: &Maneuver) -> f64 {
    // Suppress a small same-corridor wiggle, not a real perpendicular
    // cross-corridor move with a misleadingly small net turn. Check every
    // authored vertex between the two turns against the incoming bearing.
    route
        .geometry
        .iter()
        .zip(&route.geometry_offsets_m)
        .filter(|(_, offset)| **offset >= a.offset_m - 1e-6 && **offset <= b.offset_m + 1e-6)
        .map(|(&point, _)| {
            geo::haversine(a.position, point)
                * geo::angle(a.bearing_before, geo::bearing(a.position, point))
                    .to_radians()
                    .sin()
                    .abs()
        })
        .fold(0.0, f64::max)
}

fn landmark(graph: &Graph, maneuver: &Maneuver, exclude: Option<&str>) -> Option<ManeuverLandmark> {
    // Distance is primary. At effectively the same distance, a fuller name
    // gives the walker more context; lexical order makes ties deterministic.
    let (_, selected) = graph
        .landmarks
        .iter()
        .filter(|landmark| Some(landmark.name.as_str()) != exclude)
        .filter_map(|landmark| {
            let distance = geo::haversine(maneuver.position, landmark.at);
            (distance <= 35.0).then_some((distance, landmark))
        })
        .min_by(|(a, x), (b, y)| {
            a.total_cmp(b)
                .then_with(|| y.name.chars().count().cmp(&x.name.chars().count()))
                .then_with(|| x.name.cmp(&y.name))
        })?;
    let angle = geo::angle(
        maneuver.bearing_before,
        geo::bearing(maneuver.position, selected.at),
    );
    let relation = if angle.abs() <= 45.0 {
        LandmarkRelation::Ahead
    } else if angle.abs() >= 135.0 {
        LandmarkRelation::Passed
    } else {
        match ((geo::bearing(selected.at, maneuver.position) + 45.0) / 90.0) as usize % 4 {
            0 => LandmarkRelation::North,
            1 => LandmarkRelation::East,
            2 => LandmarkRelation::South,
            _ => LandmarkRelation::West,
        }
    };
    Some(ManeuverLandmark {
        name: selected.name.clone(),
        at: selected.at,
        relation,
    })
}

fn simplify(
    result: &mut Vec<Maneuver>,
    route: &Route,
    minor_joins: &[f64],
    protected: &[f64],
    graph: &Graph,
) {
    let mut collapsed_jogs = Vec::new();
    let mut i = 1;
    while i + 1 < result.len() {
        let (a, b) = (&result[i], &result[i + 1]);
        let first = geo::angle(a.bearing_before, a.bearing_after);
        let second = geo::angle(b.bearing_before, b.bearing_after);
        let net = geo::angle(a.bearing_before, b.bearing_after);
        let gap = b.offset_m - a.offset_m;
        // A slightly longer unnamed join can also be a crossing between
        // parallel paths. Only collapse it when the arms nearly align.
        let unnamed_join = gap <= 25.0
            && a.way_name == b.way_name
            && route
                .segments
                .iter()
                .filter(|s| {
                    let start = route.geometry_offsets_m[s.geometry_start];
                    start >= a.offset_m - 1e-6 && start < b.offset_m - 1e-6
                })
                .all(|s| s.name.is_none() && !s.steps && s.distance_m <= 25.0);
        let outside = outdoor_at(route, a.offset_m) && outdoor_at(route, b.offset_m);
        let bounded_indoor = !outside
            && gap <= 8.0
            && net.abs() < 25.0
            && first.abs() < 105.0
            && second.abs() < 105.0
            && corridor_offset_m(route, a, b) <= 1.25
            && !protected.contains(&a.offset_m)
            && !protected.contains(&b.offset_m)
            && same_corridor(route, a, b);
        if a.kind == ManeuverType::Turn
            && b.kind == ManeuverType::Turn
            && first * second < 0.0
            && ((outside && net.abs() < 45.0 && (gap <= 8.0 || unnamed_join)) || bounded_indoor)
        {
            if classify(net) == Modifier::Ahead {
                result.drain(i..=i + 1);
                i = i.saturating_sub(1).max(1);
            } else {
                collapsed_jogs.push(result[i].offset_m);
                result[i].bearing_after = result[i + 1].bearing_after;
                result[i].modifier = classify(net);
                result[i].way_name = result[i + 1].way_name.clone();
                result.remove(i + 1);
            }
            continue;
        }
        i += 1;
    }
    // Cancel pairs before suppressing shallow joins so a small residual angle
    // does not accidentally leave the first, larger turn behind.
    result.retain(|m| {
        !minor_joins.contains(&m.offset_m)
            || collapsed_jogs.contains(&m.offset_m)
            || protected.contains(&m.offset_m)
            || m.from_level.is_some()
            || matches!(
                m.kind,
                ManeuverType::Depart | ManeuverType::Arrive | ManeuverType::Stairs
            )
    });
    // Fold close decisions into one instruction, retaining stairs and both
    // actions when they cannot safely be cancelled. Arrival remains separate.
    let mut spaced: Vec<Maneuver> = Vec::with_capacity(result.len());
    for maneuver in result.drain(..) {
        if let Some(previous) = spaced.last_mut() {
            if maneuver.kind != ManeuverType::Arrive
                && maneuver.from_level.is_none()
                && previous.from_level.is_none()
                && maneuver.offset_m - previous.offset_m < 10.0
                && (outdoor_at(route, previous.offset_m) || previous.following_actions.is_empty())
            {
                previous.following_actions.push(ManeuverAction {
                    kind: maneuver.kind,
                    modifier: maneuver.modifier,
                    offset_m: maneuver.offset_m,
                    way_name: maneuver.way_name.clone(),
                    landmark: if maneuver.kind == ManeuverType::Turn
                        && outdoor_at(route, maneuver.offset_m)
                    {
                        landmark(
                            graph,
                            &maneuver,
                            if previous.kind == ManeuverType::Depart {
                                previous
                                    .target_label
                                    .as_deref()
                                    .or(previous.target_id.as_deref())
                            } else {
                                None
                            },
                        )
                    } else {
                        None
                    },
                });
                continue;
            }
        }
        spaced.push(maneuver);
    }
    *result = spaced;
}

#[cfg(test)]
mod guidance_tests;

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn angle_bands_both_directions_and_boundaries() {
        for (a, expected) in [
            (0.0, Modifier::Ahead),
            (14.9, Modifier::Ahead),
            (15.0, Modifier::SlightRight),
            (44.9, Modifier::SlightRight),
            (45.0, Modifier::Right),
            (134.9, Modifier::Right),
            (135.0, Modifier::SharpRight),
            (-15.0, Modifier::SlightLeft),
            (-45.0, Modifier::Left),
            (-135.0, Modifier::SharpLeft),
            (-179.0, Modifier::SharpLeft),
        ] {
            assert_eq!(classify(a), expected);
        }
        assert_eq!(geo::angle(350.0, 10.0), 20.0);
        assert_eq!(geo::angle(10.0, 350.0), -20.0);
    }
}
