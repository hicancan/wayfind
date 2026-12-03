use serde_json::{json, Value};
use wayfind_core::{EdgeKind, Graph, ManeuverType, Mode, Navigator, Route, RouteResponse, Router};

fn graph() -> Value {
    json!({
        "format": "wayfind-graph/2",
        "nodes": [
            [0, 0, 0, 0], [0.0001, 0, 0, 0],
            [0.0001, 0, 1, 0, "hall"], [0.0002, 0, 1, 0, "hall"],
            [0.0002, 0, 2, 3, "hall"], [0.0003, 0, 2, 3, "hall"],
            [0.0003, 0, 2, 3, "hall"], [0.0004, 0, 2, 3, "hall"], [0.0004, 0, 2, 3, "hall"],
            [0.0002, 0, -1, -3, "hall"], [0.0003, 0, -1, -3, "hall"]
        ],
        "edges": [
            [0, 1, 11.1, 3, -1, "path"], [1, 2, 0, 1, -1, "door"],
            [2, 3, 11.1, 1, -1, "path"], [3, 4, 3, 5, -1, "stairs"],
            [3, 4, 3, 1, -1, "lift"], [4, 5, 11.1, 1, -1, "path"],
            [5, 6, 0, 1, -1, "door"], [5, 7, 11.1, 1, -1, "path"],
            [7, 8, 0, 1, -1, "door"], [9, 3, 3, 5, -1, "stairs"],
            [9, 10, 11.1, 1, -1, "path"]
        ],
        "shapes": vec![Vec::<[f64; 2]>::new(); 11],
        "names": [],
        "flags": {"walk": 1, "bike": 2, "steps": 4, "connector": 8, "public": 16},
        "targets": {"gate": [0], "landing": [3], "upper": [4], "阅读室": [8, 6]},
        "room_targets": ["阅读室"]
    })
}

fn target(id: &str) -> Value {
    json!({"type": "target", "id": id})
}

fn route(router: &Router, origin: Value, destination: Value, avoid_steps: bool) -> Route {
    let response = router
        .route_json(
            &json!({"origin": origin, "destination": destination, "avoid_steps": avoid_steps})
                .to_string(),
        )
        .unwrap();
    serde_json::from_str::<RouteResponse>(&response)
        .unwrap()
        .routes
        .remove(0)
}

#[test]
fn coincident_floors_require_signed_integer_snap_levels() {
    let router = Router::new(&graph().to_string()).unwrap();
    for (level, height) in [(-1, -3.0), (2, 3.0)] {
        let snapped = router
            .graph
            .snap([0.00025, 0.0], level, Mode::Walk, false, 1.0)
            .unwrap();
        assert_eq!((snapped.level, snapped.height_m), (level, height));
    }
    let uphill = route(
        &router,
        json!({"position": [0.00025, 0], "level": -1}),
        target("upper"),
        false,
    );
    assert_eq!(uphill.path[0].level, -1);
    assert_eq!(uphill.path.last().unwrap().level, 2);
    let downhill = route(
        &router,
        target("upper"),
        json!({"position": [0.00025, 0], "level": -1}),
        false,
    );
    assert!(downhill
        .maneuvers
        .iter()
        .any(|m| m.instruction.contains("下到地下1层")));

    for origin in [
        json!({"position": [0.00025, 0]}),
        json!({"position": [0.00025, 0], "level": 1.5}),
        json!({"position": [0.00025, 0], "level": 12}),
        json!({"type": "other", "position": [0.00025, 0], "level": 2}),
    ] {
        let request = json!({"origin": origin, "destination": target("upper")}).to_string();
        assert!(router.route_json(&request).is_err(), "{request}");
    }
}

#[test]
fn typed_transitions_are_validated_without_a_graph_one_fallback() {
    let mut source = graph();
    source["format"] = json!("wayfind-graph/1");
    assert!(Graph::from_json(&source.to_string()).is_err());
    for (edge, value) in [
        (3, json!([3, 4, 3, 1, -1, "path"])),
        (3, json!([3, 4, 3, 1, -1, "door"])),
        (3, json!([3, 4, 0, 5, -1, "stairs"])),
        (3, json!([3, 4, 3, 5, -1, "unknown"])),
        (4, json!([2, 3, 3, 1, -1, "lift"])),
    ] {
        let mut malformed = graph();
        malformed["edges"][edge] = value;
        assert!(Graph::from_json(&malformed.to_string()).is_err());
    }
    let mut raised_threshold = graph();
    raised_threshold["nodes"][2][3] = json!(0.301);
    assert!(Graph::from_json(&raised_threshold.to_string()).is_err());
}

#[test]
fn travel_time_distinguishes_stair_direction_and_lift_boarding() {
    let router = Router::new(&graph().to_string()).unwrap();
    let uphill = route(&router, target("landing"), target("upper"), false);
    let downhill = route(&router, target("upper"), target("landing"), false);
    let lift = route(&router, target("landing"), target("upper"), true);
    assert_eq!(uphill.segments[0].kind, EdgeKind::Stairs);
    assert_eq!(downhill.segments[0].kind, EdgeKind::Stairs);
    assert_eq!(lift.segments[0].kind, EdgeKind::Lift);
    assert!((uphill.duration_s - 3.0 / 0.55).abs() < 1e-8);
    assert!((downhill.duration_s - 3.0 / 0.75).abs() < 1e-8);
    assert!((lift.duration_s - (25.0 + 3.0 / 1.2)).abs() < 1e-8);
    assert_eq!(lift.geometry[0], lift.geometry[1]);
    assert_eq!((lift.path[0].level, lift.path[1].level), (1, 2));
    assert!(!lift.maneuvers[0].instruction.contains("向北"));
    let mut vertical_nav = Navigator::new(lift).unwrap();
    let departure = vertical_nav.update(0.0002, 0.0, 1, 0.0, None, 0.0).unwrap();
    assert!(departure.voice_prompts[0].text.contains("乘电梯上到2层"));

    let accessible = route(&router, target("gate"), target("阅读室"), true);
    let steps: Vec<_> = accessible.maneuvers.iter().map(|m| m.kind).collect();
    for kind in [
        ManeuverType::Door,
        ManeuverType::Lift,
        ManeuverType::ExitLift,
    ] {
        assert!(steps.contains(&kind));
    }
    assert!(accessible
        .maneuvers
        .iter()
        .any(|m| m.instruction.contains("电梯") && m.to_level == Some(2)));
}

#[test]
fn multi_door_room_uses_best_entrance_and_does_not_arrive_on_another_floor() {
    let router = Router::new(&graph().to_string()).unwrap();
    let route = route(&router, target("gate"), target("阅读室"), false);
    let door_kinds: Vec<_> = route
        .segments
        .iter()
        .filter(|s| s.kind == EdgeKind::Door)
        .collect();
    assert_eq!(door_kinds.len(), 2);
    assert_eq!((door_kinds[0].from_level, door_kinds[0].to_level), (0, 1));
    assert_eq!(
        (
            door_kinds[1].edge,
            door_kinds[1].distance_m,
            door_kinds[1].duration_s
        ),
        (Some(6), 0.0, 1.0)
    );
    assert_eq!(route.geometry.len(), route.path.len());
    assert_eq!(route.geometry.last().unwrap(), &[0.0003, 0.0]);
    assert_eq!(route.path.last().unwrap().level, 2);
    assert!(route.maneuvers.last().unwrap().room);
    assert!(route
        .maneuvers
        .last()
        .unwrap()
        .instruction
        .contains("阅读室"));

    let mut nav = Navigator::new(route).unwrap();
    assert_eq!(
        nav.update(0.0, 0.0, 0, 1.0, None, 0.0)
            .unwrap()
            .matched_level,
        0
    );
    assert!(
        !nav.update(0.0003, 0.0, -1, 1.0, None, 50_000.0)
            .unwrap()
            .arrived
    );
    // The same-XY room threshold must be announced before arrival.
    let mut door = false;
    for time in [51_000.0, 52_000.0, 53_000.0] {
        let update = nav.update(0.0003, 0.0, 2, 1.0, None, time).unwrap();
        door |= update
            .voice_prompts
            .iter()
            .any(|p| p.text.contains("穿过门"));
        if door {
            assert!(!update.arrived);
            break;
        }
    }
    assert!(door);
    let arrive = nav.update(0.0003, 0.0, 2, 1.0, None, 54_000.0).unwrap();
    assert!(arrive.arrived);
    assert_eq!(arrive.matched_level, 2);
    assert!(arrive.voice_prompts[0].text.contains("阅读室"));
}

#[test]
fn live_matching_treats_transfer_shapes_as_landings_only() {
    let graph = json!({
        "format": "wayfind-graph/2",
        "nodes": [[0, 0, 1, 0], [0.001, 0, 2, 3]],
        "edges": [[0, 1, 112, 5, -1, "stairs"]],
        "shapes": [[[0.0005, 0]]],
        "names": [],
        "flags": {"walk": 1, "bike": 2, "steps": 4, "connector": 8, "public": 16},
        "targets": {"low": [0], "high": [1]}
    });
    let router = Router::new(&graph.to_string()).unwrap();
    let route = route(&router, target("low"), target("high"), false);
    assert_eq!(route.path.len(), 3);
    assert_eq!(route.path[1].height_m, 1.5);
    let mut navigator = Navigator::new(route).unwrap();
    let update = navigator.update(0.0005, 0.0, 1, 0.0, None, 0.0).unwrap();
    assert_eq!(update.distance_travelled_m, 0.0);
    assert!(update.matched_distance_m > 50.0);
}
