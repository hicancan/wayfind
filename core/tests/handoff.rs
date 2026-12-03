use serde_json::{json, Value};
use wayfind_core::{EdgeKind, ManeuverType, Mode, Navigator, Route, Router};

fn graph(exact: bool) -> Value {
    json!({
        "format":"wayfind-graph/2",
        "nodes":[[0,0,0,0],[0.0004,0,0,0],[0.00045,0,0,0],[0.00045,0,1,0,"building"],
                 [0.00055,0,1,0,"building"],[0.00055,0,2,3,"building"],[0.00055,0,3,6,"building"],
                 [0.00065,0,3,6,"building"],[0.00065,0,3,6,"building"]],
        "edges":[[0,1,44,3,0,"path"],[1,2,5,if exact {3}else{1},-1,"path"],
                 [2,3,0,1,-1,"door"],[3,4,11,3,-1,"path"],[4,5,7,5,-1,"stairs"],
                 [5,6,7,5,-1,"stairs"],[6,7,11,1,-1,"path"],[7,8,0,1,-1,"door"]],
        "shapes":[[],[],[],[],[],[],[],[]], "names":["甲道"],
        "flags":{"walk":1,"bike":2,"steps":4,"connector":8,"public":16},
        "targets":{"gate":[0],"building":[2],"room":[8]},
        "labels":{"gate":" 甲门 ","building":"甲楼","room":"乙室","unused":"无效"},
        "room_targets":["room"]
    })
}

fn route(from: &str, to: &str, mode: &str, avoid_steps: bool) -> String {
    json!({
        "origin":{"type":"target","id":from},"destination":{"type":"target","id":to},
        "mode":mode,"avoid_steps":avoid_steps,"alternatives":3
    })
    .to_string()
}

fn one(graph: &Value, request: &str) -> Route {
    let router = Router::new(&graph.to_string()).unwrap();
    let routes =
        serde_json::from_str::<wayfind_core::RouteResponse>(&router.route_json(request).unwrap())
            .unwrap()
            .routes;
    assert_eq!(routes.len(), 1);
    routes.into_iter().next().unwrap()
}

#[test]
fn labels_are_display_only_and_old_graph_falls_back_to_id() {
    let mut graph = graph(true);
    let req = route("gate", "room", "walk", false);
    let labelled = one(&graph, &req);
    assert_eq!(labelled.maneuvers[0].target_id.as_deref(), Some("gate"));
    assert_eq!(labelled.maneuvers[0].target_label.as_deref(), Some("甲门"));
    assert!(labelled.maneuvers[0].instruction.starts_with("从甲门出发"));
    assert_eq!(
        labelled.maneuvers.last().unwrap().target_id.as_deref(),
        Some("room")
    );
    assert!(labelled
        .maneuvers
        .last()
        .unwrap()
        .instruction
        .starts_with("到达房间乙室"));
    graph.as_object_mut().unwrap().remove("labels");
    let old = one(&graph, &req);
    assert_eq!(old.path, labelled.path);
    assert!((old.duration_s - labelled.duration_s).abs() < 1e-9);
    assert!(old.maneuvers[0].instruction.starts_with("从gate出发"));
    assert!(old
        .maneuvers
        .last()
        .unwrap()
        .instruction
        .starts_with("到达房间room"));
    let mut nav = Navigator::new(labelled.clone()).unwrap();
    let mut final_update = None;
    for (i, p) in labelled.path.iter().enumerate() {
        final_update = Some(
            nav.update(
                p.position[0],
                p.position[1],
                p.level,
                1.,
                None,
                i as f64 * 10_000.,
            )
            .unwrap(),
        );
    }
    assert!(final_update.unwrap().arrived);
}

#[test]
fn merges_stairs_as_guidance_but_keeps_every_actual_landing_and_cost() {
    let g = graph(true);
    for (first, last, from, to, phrase) in [
        ("gate", "room", 1, 3, "走楼梯上到3层"),
        ("room", "gate", 3, 1, "走楼梯下到1层"),
    ] {
        let result = one(&g, &route(first, last, "walk", false));
        let stairs: Vec<_> = result
            .maneuvers
            .iter()
            .filter(|m| m.kind == ManeuverType::Stairs)
            .collect();
        assert_eq!(stairs.len(), 1);
        assert_eq!(
            (stairs[0].from_level, stairs[0].to_level),
            (Some(from), Some(to))
        );
        assert_eq!(stairs[0].instruction, phrase);
        assert!(result.path.iter().any(|p| p.level == 2));
        let segments: Vec<_> = result
            .segments
            .iter()
            .filter(|s| s.kind == EdgeKind::Stairs)
            .collect();
        assert_eq!(segments.len(), 2);
        let seconds: f64 = segments.iter().map(|edge| edge.duration_s).sum();
        assert!((seconds - (14. / if from < to { 0.55 } else { 0.75 })).abs() < 1e-9);
    }
}

#[test]
fn bike_to_room_is_one_exact_route_and_walks_the_validated_segments() {
    for exact in [true, false] {
        let graph = graph(exact);
        let labelled = one(&graph, &route("gate", "room", "bike", false));
        let change = labelled.mode_change.as_ref().unwrap();
        let earlier = if exact { 49. } else { 44. };
        assert_eq!(labelled.mode, Mode::Bike);
        assert_eq!(change.from, Mode::Bike);
        assert_eq!(change.to, Mode::Walk);
        assert_eq!(change.offset_m, earlier);
        assert_eq!(change.walk_to_entrance_m, if exact { 0. } else { 5. });
        assert_eq!(labelled.path[change.geometry_index].level, 0);
        assert_eq!(labelled.path.last().unwrap().level, 3);
        assert_eq!(
            labelled.maneuvers.last().unwrap().target_id.as_deref(),
            Some("room")
        );
        let mode = labelled
            .maneuvers
            .iter()
            .find(|m| m.kind == ManeuverType::ModeChange)
            .unwrap();
        assert!(if exact {
            mode.instruction == "在甲楼门口停车，步行进入"
        } else {
            mode.instruction.contains("步行 5 米的骑行道交接点下车")
        });
        assert!(labelled.segments.iter().all(|s| s.mode.is_some()));
        assert!(labelled
            .segments
            .iter()
            .filter(|s| s.mode == Some(Mode::Bike))
            .all(|s| s.from_level == 0 && s.to_level == 0));
        assert_eq!(labelled.mode_at(earlier - 1.), Mode::Bike);
        assert_eq!(labelled.mode_at(earlier), Mode::Walk);
        let walk_seconds = 22. / 1.25 + 14. / 0.55 + 2. + if exact { 0. } else { 5. / 1.25 };
        assert!((labelled.duration_s - earlier / 4.2 - walk_seconds).abs() < 1e-9);
        let mut nav = Navigator::from_json(&serde_json::to_string(&labelled).unwrap()).unwrap();
        let mut modes = vec![];
        for (i, p) in labelled.path.iter().enumerate() {
            let update = nav
                .update(
                    p.position[0],
                    p.position[1],
                    p.level,
                    1.,
                    None,
                    i as f64 * 10_000.,
                )
                .unwrap();
            modes.push(update.active_mode);
        }
        assert_eq!(modes.first(), Some(&Some(Mode::Bike)));
        assert_eq!(modes.last(), Some(&Some(Mode::Walk)));
        let mut invalid = labelled.clone();
        invalid.mode_change.as_mut().unwrap().geometry_index = usize::MAX;
        assert!(Navigator::new(invalid).is_err());
    }
}

#[test]
fn no_inferred_bike_acquisition_unreachable_accessible_or_public_only_transfer() {
    let mut g = graph(false);
    let back = one(&g, &route("room", "gate", "bike", false));
    assert_eq!(back.mode, Mode::Walk);
    assert!(back.mode_change.is_none());
    assert!(Router::new(&g.to_string())
        .unwrap()
        .route_json(&route("gate", "room", "bike", true))
        .is_err());
    g["edges"][0][3] = json!(19); // Only a public through road, no safe transfer approach.
    assert!(Router::new(&g.to_string())
        .unwrap()
        .route_json(&route("gate", "room", "bike", false))
        .is_err());
}

#[test]
fn exact_reachable_door_takes_precedence_over_an_approach() {
    let mut g = graph(false);
    g["nodes"].as_array_mut().unwrap().extend([
        json!([0.0007, 0.0001, 0, 0]),
        json!([0.0007, 0.0001, 1, 0, "building"]),
    ]);
    g["edges"].as_array_mut().unwrap().extend([
        json!([0, 9, 100, 3, 0, "path"]),
        json!([9, 10, 0, 1, -1, "door"]),
        json!([10, 4, 20, 1, -1, "path"]),
    ]);
    g["shapes"]
        .as_array_mut()
        .unwrap()
        .extend([json!([]), json!([]), json!([])]);
    let r = one(&g, &route("gate", "room", "bike", false));
    let boundary = r.mode_change.unwrap();
    assert_eq!(boundary.walk_to_entrance_m, 0.);
    assert_eq!(r.geometry[boundary.geometry_index], [0.0007, 0.0001]);
}

#[test]
fn low_net_short_corridor_folds_but_genuine_right_left_sequence_survives() {
    let positions = |strong| {
        let (x, y) = if strong { (20., 5.) } else { (25., 3.) };
        [(0., 0.), (20., 0.), (x, y), (50., y)]
            .map(|(x, y)| json!([x / 111_195., y / 111_195., 1, 0, "hall"]))
    };
    for strong in [false, true] {
        let data = json!({
            "format":"wayfind-graph/2","nodes":positions(strong),
            "edges":[[0,1,20,1,-1,"path"],[1,2,6,1,-1,"path"],[2,3,25,1,-1,"path"]],
            "shapes":[[],[],[]],"names":[],"flags":{"walk":1,"bike":2,"steps":4,"connector":8},
            "targets":{"a":[0],"b":[3]}
        });
        let r = one(&data, &route("a", "b", "walk", false));
        let turns = r
            .maneuvers
            .iter()
            .map(|m| {
                usize::from(m.kind == ManeuverType::Turn)
                    + m.following_actions
                        .iter()
                        .filter(|m| m.kind == ManeuverType::Turn)
                        .count()
            })
            .sum::<usize>();
        assert_eq!(turns, if strong { 2 } else { 0 });
        assert_eq!(r.geometry.len(), 4);
    }
}
