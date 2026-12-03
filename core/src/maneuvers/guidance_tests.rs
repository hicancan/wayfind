use super::*;
use crate::{testutil::*, BranchReference, EdgeKind, Landmark, Mode, Navigator};

fn arrows(route: &Route) -> impl Iterator<Item = &BranchChoice> {
    route.maneuvers.iter().flat_map(|m| {
        m.choice
            .iter()
            .chain(m.following_actions.iter().filter_map(|a| a.choice.as_ref()))
    })
}

#[test]
fn strong_wiggles_and_changes_of_road_name_without_a_fork_do_not_speak() {
    let g = graph(
        &[(0., 0.), (30., 0.), (3., 1.), (3., -8.), (20., 9.)],
        &[
            (0, 1, 30., 3, 0),
            (1, 2, 27., 3, 0),
            (2, 3, 9., 3, 1),
            (3, 4, 24., 3, -1),
        ],
    );
    let r = one(&g, &request(target("start"), target("end")));
    assert_eq!(r.maneuvers.len(), 2);
    assert_eq!(r.geometry.len(), 5);
    close(r.maneuvers[0].distance_to_next_m, 90.0, 1e-6);
    assert!(r.maneuvers[0].instruction.contains("90 米"));
    assert_eq!(arrows(&r).count(), 0);
}

#[test]
fn symmetric_fork_ordinals_and_approach_are_permutation_independent() {
    let mut d = data(
        &[(0., 0.), (20., 0.), (32., 12.), (32., -12.)],
        &[(0, 1, 20., 3, -1), (1, 2, 17., 3, -1), (1, 3, 17., 3, -1)],
    );
    d.targets.insert("left".to_string(), vec![2]);
    for _ in 0..2 {
        let g = Graph::from_data(d.clone()).unwrap();
        for (goal, order) in [("left", 1), ("end", 2)] {
            let r = one(&g, &request(target("start"), target(goal)));
            let a = arrows(&r).next().unwrap();
            assert_eq!(a.reference, BranchReference::Approach);
            assert_eq!((a.ordinal, a.count, a.forward), (order, 2, false));
            assert!(r.maneuvers[1]
                .instruction
                .contains(&format!("从左数第{order}条支路")));
            assert_eq!(r.maneuvers[1].position, p(20., 0.));
            close(r.maneuvers[1].offset_m, 20.0, 1e-6);
        }
        d.edges.reverse();
        d.shapes.reverse();
    }
}

#[test]
fn a_distinct_arm_toward_the_approach_is_not_an_instruction_to_make_a_uturn() {
    let g = graph(
        &[(0., 0.), (20., 0.), (40., 0.), (2., 1.)],
        &[(0, 1, 20., 3, -1), (1, 2, 20., 3, -1), (1, 3, 18., 3, -1)],
    );
    let r = one(&g, &request(target("start"), target("end")));
    let m = &r.maneuvers[1];
    let c = m.choice.as_ref().unwrap();
    assert!(c.backward && !c.turn_back && !c.forward);
    assert!(m.instruction.contains("靠来路方向") && !m.instruction.contains("掉头"));
    assert!(!matches!(
        m.modifier,
        Modifier::SharpLeft | Modifier::SharpRight
    ));

    let recross = topology::choose(&g, 1, Some(0), 0, Mode::Walk, false, Some(90.), 0);
    assert!(recross.choice.unwrap().turn_back);
}

#[test]
fn only_currently_legal_arms_count_as_horizontal_choices() {
    let d = data(
        &[(0., 0.), (20., 0.), (20., -10.), (40., 0.)],
        &[(0, 1, 20., 3, -1), (1, 2, 10., 1, -1), (1, 3, 20., 3, -1)],
    );
    let g = Graph::from_data(d).unwrap();
    let mut req = request(target("start"), target("end"));
    assert!(arrows(&one(&g, &req)).next().unwrap().forward);
    req.mode = Mode::Bike;
    assert_eq!(arrows(&one(&g, &req)).count(), 0);
}

#[test]
fn zero_width_terminal_noise_never_hides_a_real_door_target_or_continuation() {
    let d = data(
        &[(0., 0.), (20., 0.), (20., -0.04), (40., 0.)],
        &[(0, 1, 20., 3, -1), (1, 2, 0.04, 3, -1), (1, 3, 20., 3, -1)],
    );
    let req = request(target("start"), target("end"));
    assert_eq!(
        arrows(&one(&Graph::from_data(d.clone()).unwrap(), &req)).count(),
        0
    );
    let mut branded = d.clone();
    branded.targets.insert("target".into(), vec![2]);
    assert_eq!(
        arrows(&one(&Graph::from_data(branded).unwrap(), &req)).count(),
        1
    );
    let mut junction = d.clone();
    junction.nodes.push(node(20., -10.));
    junction.edges.push((2, 4, 10., 3, -1, EdgeKind::Path));
    junction.shapes.push(vec![]);
    assert_eq!(
        arrows(&one(&Graph::from_data(junction).unwrap(), &req)).count(),
        1
    );
    let mut door = d;
    door.edges[1].5 = EdgeKind::Door;
    door.targets.insert("room".into(), vec![2]);
    let room = one(
        &Graph::from_data(door).unwrap(),
        &request(target("start"), target("room")),
    );
    assert!(room.maneuvers.iter().any(|m| m.kind == ManeuverType::Door));
}

#[test]
fn exact_duplicates_are_one_spur_but_shared_mouth_with_visible_split_stays_two() {
    let mut d = data(
        &[(0., 0.), (20., 0.), (40., 0.)],
        &[(0, 1, 20., 3, -1), (1, 2, 20., 3, -1), (1, 2, 22., 3, -1)],
    );
    let req = request(target("start"), target("end"));
    assert_eq!(
        arrows(&one(&Graph::from_data(d.clone()).unwrap(), &req)).count(),
        0
    );
    d.shapes[2] = vec![p(24., 0.), p(30., 2.)];
    let r = one(&Graph::from_data(d).unwrap(), &req);
    let c = arrows(&r).next().unwrap();
    assert!(!c.forward && c.shared_mouth);
    assert_eq!(c.count, 2);
    assert!(r.maneuvers[1].instruction.contains("按分开后的方位"));
}

#[test]
fn reconverging_named_subarcs_are_one_lane_only_without_a_feature_or_separation() {
    let d = data(
        &[(0., 0.), (20., 0.), (24., 0.015), (28., 0.), (40., 0.)],
        &[
            (0, 1, 20., 3, 0),
            (1, 2, 4., 3, 0),
            (2, 3, 4., 3, 0),
            (1, 3, 8., 3, 0),
            (3, 4, 12., 3, 0),
        ],
    );
    let req = request(target("start"), target("end"));
    assert_eq!(
        arrows(&one(&Graph::from_data(d.clone()).unwrap(), &req)).count(),
        0
    );
    for edit in [
        |d: &mut crate::GraphData| {
            d.targets.insert("other".into(), vec![2]);
        },
        |d: &mut crate::GraphData| {
            d.nodes[2].1 = p(0.0, 0.3)[1];
        },
        |d: &mut crate::GraphData| {
            d.nodes[2].3 = 0.15;
        },
        |d: &mut crate::GraphData| {
            d.edges[2].3 = 1;
        },
        |d: &mut crate::GraphData| {
            d.edges[2].5 = EdgeKind::Door;
        },
    ] {
        let mut altered = d.clone();
        edit(&mut altered);
        assert_ne!(
            arrows(&one(&Graph::from_data(altered).unwrap(), &req)).count(),
            0
        );
    }
}

#[test]
fn forward_runs_are_one_instruction_with_each_real_junction_anchored() {
    let mut d = data(
        &[
            (0., 0.),
            (50., 0.),
            (90., 0.),
            (150., 0.),
            (180., 0.),
            (50., -10.),
            (90., -10.),
            (150., -10.),
        ],
        &[
            (0, 1, 50., 3, -1),
            (1, 2, 40., 3, -1),
            (2, 3, 60., 3, -1),
            (3, 4, 30., 3, -1),
            (1, 5, 10., 3, -1),
            (2, 6, 10., 3, -1),
            (3, 7, 10., 3, -1),
        ],
    );
    d.targets.insert("end".into(), vec![4]);
    let r = one(
        &Graph::from_data(d).unwrap(),
        &request(target("start"), target("end")),
    );
    assert_eq!(r.maneuvers.len(), 2);
    assert!(r.maneuvers[0].instruction.contains("连续3个岔口"));
    assert_eq!(
        r.maneuvers[0]
            .following_actions
            .iter()
            .map(|a| a.offset_m)
            .collect::<Vec<_>>(),
        vec![50., 90., 150.]
    );
    let mut nav = Navigator::new(r).unwrap();
    let mut voices = vec![];
    for x in 0..=180 {
        let [lon, lat] = p(x as f64, 0.0);
        voices.extend(
            nav.update(lon, lat, 0, 0.1, Some(90.), x as f64 * 800.)
                .unwrap()
                .voice_prompts,
        );
    }
    assert_eq!(voices.len(), 2);
    assert!(voices[0].text.contains("连续3个岔口"));
    assert_eq!(voices[1].stage, crate::PromptStage::Arrive);
}

#[test]
fn a_true_fork_can_name_a_landmark_but_not_an_unbranched_bend() {
    let mut d = data(
        &[(0., 0.), (100., 0.), (100., -100.), (200., 0.)],
        &[
            (0, 1, 100., 3, -1),
            (1, 2, 100., 3, -1),
            (1, 3, 100., 3, -1),
        ],
    );
    d.targets.insert("end".into(), vec![2]);
    d.landmarks = vec![
        Landmark {
            name: "甲".into(),
            at: p(100., 10.),
        },
        Landmark {
            name: "甲广场".into(),
            at: p(100., 10.),
        },
    ];
    let req = request(target("start"), target("end"));
    let r = one(&Graph::from_data(d.clone()).unwrap(), &req);
    assert!(r.maneuvers[1].instruction.contains("在甲广场南侧"));
    assert!(r.maneuvers[1].landmark.is_some());
    d.edges.pop();
    d.shapes.pop();
    let r = one(&Graph::from_data(d).unwrap(), &req);
    assert_eq!(r.maneuvers.len(), 2);
    assert!(r.maneuvers.iter().all(|m| m.landmark.is_none()));
}

#[test]
fn zero_length_trip_has_no_zero_metre_instruction() {
    let g = line();
    let r = one(&g, &request(target("start"), target("start")));
    assert_eq!(r.distance_m, 0.0);
    assert!(r.maneuvers.iter().all(|m| !m.instruction.contains("0 米")));
}
