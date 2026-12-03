use crate::{
    geo, graph::CONNECTOR, instructions, BranchChoice, EdgeKind, Endpoint, Graph, GuidanceAnchor,
    LandmarkRelation, Maneuver, ManeuverAction, ManeuverLandmark, ManeuverType, Modifier, Route,
    RouteRequest,
};

mod topology;

#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct TrailEnd {
    pub start: Option<usize>,
    pub end: Option<usize>,
}

fn branch_modifier(branch: &BranchChoice, degrees: f64) -> Modifier {
    // A large heading change into a different arm is not a call to make
    // a sharp turn or U-turn on the incoming arm.
    if branch.turn_back {
        return if degrees < 0.0 {
            Modifier::SharpLeft
        } else {
            Modifier::SharpRight
        };
    }
    if branch.forward || branch.reference == crate::BranchReference::North {
        Modifier::Ahead
    } else if degrees < -1.0 {
        Modifier::Left
    } else if degrees > 1.0 {
        Modifier::Right
    } else {
        Modifier::Ahead
    }
}

pub(crate) fn generate(
    graph: &Graph,
    route: &Route,
    trail: &[TrailEnd],
    request: &RouteRequest,
) -> Vec<Maneuver> {
    let bearings: Vec<_> = route
        .segments
        .iter()
        .map(|s| {
            let points = &route.geometry[s.geometry_start..=s.geometry_end];
            let offsets = geo::cumulative(points);
            (
                topology::route_bearing(points, &offsets, true),
                topology::route_bearing(points, &offsets, false),
            )
        })
        .collect();
    let make = |kind, idx: usize, bearing_before, bearing_after, name| Maneuver {
        kind,
        modifier: Modifier::Ahead,
        position: route.geometry[idx],
        bearing_before,
        bearing_after,
        offset_m: route.geometry_offsets_m[idx],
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
        choice: None,
        guidance_level: Some(route.path[idx].level),
        instruction: String::new(),
    };
    let first_heading = bearings.first().and_then(|b| b.0).unwrap_or(0.0);
    let first_name = route.segments.first().and_then(|s| s.name.clone());
    let mut depart = make(
        ManeuverType::Depart,
        0,
        first_heading,
        first_heading,
        first_name,
    );
    if let Endpoint::Target { id } = &request.origin {
        depart.target_id = Some(id.clone());
        depart.target_label = graph.target_label(id).map(str::to_owned);
    }
    let mut result = vec![depart];

    let (stair_end, stair_continuation) = stair_runs(graph, route, trail, request);
    let mut approach = None;
    for (i, seg) in route.segments.iter().enumerate() {
        let idx = seg.geometry_start;
        let previous = i.checked_sub(1).map(|j| &route.segments[j]);
        if let Some(prev) = previous {
            if prev.from_level != prev.to_level {
                // The outside face of a threshold and a new vertical landing
                // cannot inherit the heading on the preceding floor.
                approach = if prev.kind == EdgeKind::Door {
                    bearings[i - 1].1
                } else {
                    None
                };
            } else {
                approach = bearings[i - 1].1.or(approach);
            }
        }
        let initial = i == 0 || previous.is_some_and(|s| s.edge.is_none());
        let travel_mode = route.mode_at_vertex(idx);
        let before = approach;
        let incoming = previous
            .zip(i.checked_sub(1).and_then(|j| trail.get(j)))
            .filter(|(_, t)| trail.get(i).is_some_and(|out| t.end == out.start))
            .and_then(|(s, _)| s.edge);
        let chosen = trail
            .get(i)
            .and_then(|t| t.start)
            .zip(seg.edge)
            .map(|(node, id)| {
                topology::choose(
                    graph,
                    node,
                    incoming,
                    id,
                    travel_mode,
                    request.avoid_steps,
                    if initial { None } else { before },
                    seg.to_level,
                )
            });
        let after = chosen.as_ref().and_then(|c| c.outward).or(bearings[i].0);
        let facing = (
            before.or(after).unwrap_or(0.0),
            after.or(before).unwrap_or(0.0),
        );
        let mut choice = chosen.and_then(|c| c.choice);
        let change = route
            .mode_change
            .as_ref()
            .filter(|at| at.geometry_index == idx);
        if let Some(at) = change {
            let mut m = make(
                ManeuverType::ModeChange,
                idx,
                facing.0,
                facing.1,
                seg.name.clone(),
            );
            m.from_level = Some(0);
            m.to_level = Some(0);
            m.target_id = at.building.clone();
            m.target_label = at
                .building
                .as_deref()
                .and_then(|id| graph.target_label(id))
                .map(str::to_owned);
            m.walk_to_entrance_m = Some(at.walk_to_entrance_m);
            if seg.kind == EdgeKind::Path {
                m.choice = choice.take();
            }
            result.push(m);
        }
        let leaving = previous.and_then(|p| match p.kind {
            EdgeKind::Lift => Some(ManeuverType::ExitLift),
            EdgeKind::Stairs if seg.kind != EdgeKind::Stairs => Some(ManeuverType::ExitStairs),
            _ => None,
        });
        if let Some(kind) = leaving {
            let mut m = make(kind, idx, facing.0, facing.1, seg.name.clone());
            m.from_level = Some(seg.from_level);
            m.to_level = Some(seg.from_level);
            if seg.kind == EdgeKind::Path {
                m.choice = choice.take();
            }
            result.push(m);
        }
        if seg.kind != EdgeKind::Path {
            if stair_continuation[i] {
                continue;
            }
            let kind = match seg.kind {
                EdgeKind::Door => ManeuverType::Door,
                EdgeKind::Stairs => ManeuverType::Stairs,
                EdgeKind::Lift => ManeuverType::Lift,
                EdgeKind::Path => continue,
            };
            let mut m = make(kind, idx, facing.0, facing.1, seg.name.clone());
            m.from_level = Some(seg.from_level);
            m.to_level = Some(stair_end[i].unwrap_or(seg.to_level));
            m.choice = choice.take();
            if idx == 0 {
                result[0].from_level = Some(seg.from_level);
            }
            result.push(m);
            continue;
        }
        let Some(branch) = choice else {
            continue;
        };
        if idx == 0 {
            result[0].choice = Some(branch);
            result[0].bearing_after = facing.1;
            continue;
        }
        let modifier = branch_modifier(&branch, geo::angle(facing.0, facing.1));
        let kind = if modifier == Modifier::Ahead {
            ManeuverType::Continue
        } else {
            ManeuverType::Turn
        };
        let mut m = make(kind, idx, facing.0, facing.1, seg.name.clone());
        m.modifier = modifier;
        m.choice = Some(branch);
        if seg.from_level == 0 && modifier != Modifier::Ahead {
            m.landmark = landmark(
                graph,
                &m,
                result[0]
                    .target_label
                    .as_deref()
                    .or(result[0].target_id.as_deref()),
            );
        }
        result.push(m);
    }

    let last_idx = route.geometry.len() - 1;
    let mut arrived = make(ManeuverType::Arrive, last_idx, 0.0, 0.0, None);
    if let Some(i) = route.segments.len().checked_sub(1) {
        let last = &route.segments[i];
        if last.edge.is_none()
            || last
                .edge
                .is_some_and(|id| graph.edges[id].flags & CONNECTOR != 0)
        {
            if let (Some((_, Some(before))), Some((Some(after), _))) = (
                i.checked_sub(1).and_then(|j| bearings.get(j)),
                bearings.get(i),
            ) {
                arrived.modifier = match geo::angle(*before, *after) {
                    angle if angle < -15.0 => Modifier::Left,
                    angle if angle > 15.0 => Modifier::Right,
                    _ => Modifier::Ahead,
                };
            }
        }
    }
    if let Endpoint::Target { id } = &request.destination {
        arrived.target_id = Some(id.clone());
        arrived.target_label = graph.target_label(id).map(str::to_owned);
        arrived.room = graph.room_targets.contains(id);
    }
    result.push(arrived);
    let mut result = spoken_sequences(result, route);
    for index in 0..result.len() {
        result[index].distance_to_next_m = result
            .get(index + 1)
            .map_or(0.0, |next| next.offset_m - result[index].offset_m);
        result[index].leads_to_arrival = result
            .get(index + 1)
            .is_some_and(|m| m.kind == ManeuverType::Arrive);
        result[index].instruction = instructions::chinese_in_context(
            &result[index],
            route.mode_at(result[index].offset_m),
            result[index].guidance_level != Some(0),
        );
    }
    result
}

fn horizontal(m: &Maneuver) -> bool {
    matches!(m.kind, ManeuverType::Turn | ManeuverType::Continue)
}

fn forward(choice: Option<&BranchChoice>) -> bool {
    choice.is_some_and(|c| c.forward)
}

/// A forward rule can describe a sequence explicitly by junction count.
/// Different close decisions are only combined into one local utterance;
/// each still has its physical offset, order and visible branch selection.
/// Door/floor/mode boundaries are never crossed by one such sequence.
fn spoken_sequences(events: Vec<Maneuver>, route: &Route) -> Vec<Maneuver> {
    let mut groups: Vec<Maneuver> = Vec::with_capacity(events.len());
    for event in events {
        if let Some(prev) = groups.last_mut() {
            let last = prev.following_actions.last();
            let prev_offset = last.map_or(prev.offset_m, |a| a.offset_m);
            let context_level = if prev.kind == ManeuverType::Door {
                prev.to_level.or(prev.guidance_level)
            } else {
                prev.guidance_level
            };
            let same_context = context_level == event.guidance_level
                && route.mode_at(prev.offset_m) == route.mode_at(event.offset_m);
            // A single preannouncement explicitly covers the next N legal
            // forks, however far apart. No fresh broadcast happens at each.
            let forward_run = horizontal(&event) && forward(event.choice.as_ref());
            let compound = horizontal(&event)
                && event.offset_m - prev.offset_m <= 12.0
                && event.offset_m - prev_offset > 1e-6;
            if same_context
                && (forward_run || compound)
                && matches!(
                    prev.kind,
                    ManeuverType::Depart
                        | ManeuverType::Turn
                        | ManeuverType::Continue
                        | ManeuverType::Door
                        | ManeuverType::ExitStairs
                        | ManeuverType::ExitLift
                )
            {
                prev.following_actions.push(ManeuverAction {
                    kind: event.kind,
                    modifier: event.modifier,
                    offset_m: event.offset_m,
                    way_name: event.way_name,
                    landmark: event.landmark,
                    choice: event.choice,
                    anchor: Some(GuidanceAnchor {
                        position: event.position,
                        level: event.guidance_level.unwrap_or(0),
                        bearing_before: event.bearing_before,
                        bearing_after: event.bearing_after,
                    }),
                });
                continue;
            }
        }
        groups.push(event);
    }
    groups
}

/// Group only directly consecutive floor-changing edges in the same stair
/// chain and direction. Another legal flight in the same direction makes
/// that landing a choice, and stops grouping. Geometry/costs never change.
fn stair_runs(
    graph: &Graph,
    route: &Route,
    trail: &[TrailEnd],
    request: &RouteRequest,
) -> (Vec<Option<i32>>, Vec<bool>) {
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
        let mode = route.mode_at_vertex(first.geometry_start);
        let unambiguous_start = trail[i].start.zip(first.edge).is_some_and(|(node, id)| {
            !graph.adjacency[node].iter().any(|&(to, other)| {
                other != id
                    && graph.edges[other].kind == EdgeKind::Stairs
                    && graph.edges[other].usable(mode, request.avoid_steps)
                    && graph.node_data[to].2.cmp(&first.from_level) == direction
            })
        });
        let mut level = first.to_level;
        let mut end = i + 1;
        if unambiguous_start && route.path[first.geometry_end].building == *building {
            while let Some(next) = route.segments.get(end).filter(|next| {
                next.kind == EdgeKind::Stairs
                    && next.from_level == level
                    && next.to_level.cmp(&next.from_level) == direction
                    && route.path[next.geometry_end].building == *building
            }) {
                let (Some(node), Some(selected)) = (trail[end].start, next.edge) else {
                    break;
                };
                let mode = route.mode_at_vertex(next.geometry_start);
                if graph.adjacency[node].iter().any(|&(to, id)| {
                    id != selected
                        && graph.edges[id].kind == EdgeKind::Stairs
                        && graph.edges[id].usable(mode, request.avoid_steps)
                        && graph.node_data[to].2.cmp(&level) == direction
                }) {
                    break;
                }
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

#[cfg(test)]
mod guidance_tests;
