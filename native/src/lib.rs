use std::sync::Mutex;

uniffi::setup_scaffolding!();

#[derive(Debug, uniffi::Error)]
#[uniffi(flat_error)]
pub enum WayfindError {
    Failed { reason: String },
}

impl std::fmt::Display for WayfindError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Failed { reason } => f.write_str(reason),
        }
    }
}
impl std::error::Error for WayfindError {}
fn error(error: impl ToString) -> WayfindError {
    WayfindError::Failed {
        reason: error.to_string(),
    }
}

#[derive(uniffi::Object)]
pub struct Router {
    inner: wayfind_core::Router,
}

#[uniffi::export]
impl Router {
    #[uniffi::constructor]
    pub fn new(graph_json: String) -> Result<Self, WayfindError> {
        Ok(Self {
            inner: wayfind_core::Router::new(&graph_json).map_err(error)?,
        })
    }

    pub fn route(&self, request_json: String) -> Result<String, WayfindError> {
        self.inner.route_json(&request_json).map_err(error)
    }
}

#[derive(uniffi::Object)]
pub struct Navigator {
    inner: Mutex<wayfind_core::Navigator>,
}

#[uniffi::export]
impl Navigator {
    #[uniffi::constructor]
    pub fn new(route_json: String) -> Result<Self, WayfindError> {
        Ok(Self {
            inner: Mutex::new(wayfind_core::Navigator::from_json(&route_json).map_err(error)?),
        })
    }

    pub fn update(
        &self,
        lon: f64,
        lat: f64,
        level: i32,
        accuracy_m: f64,
        heading_deg: Option<f64>,
        timestamp_ms: f64,
    ) -> Result<String, WayfindError> {
        self.inner
            .lock()
            .map_err(|_| error("navigation session lock poisoned"))?
            .update_json(lon, lat, level, accuracy_m, heading_deg, timestamp_ms)
            .map_err(error)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const GRAPH: &str = r#"{"format":"wayfind-graph/2","nodes":[[0,0,0,0],[0.002,0,0,0]],
        "edges":[[0,1,222,3,-1,"path"]],"shapes":[[]],"names":[],
        "flags":{"walk":1,"bike":2,"steps":4,"connector":8},"targets":{"start":[0],"end":[1]}}"#;
    const REQUEST: &str =
        r#"{"origin":{"type":"target","id":"start"},"destination":{"type":"target","id":"end"}}"#;

    #[test]
    fn json_protocol_and_navigation_round_trip() {
        let router = Router::new(GRAPH.into()).unwrap();
        let response: wayfind_core::RouteResponse =
            serde_json::from_str(&router.route(REQUEST.into()).unwrap()).unwrap();
        assert_eq!(response.routes[0].distance_m, 222.0);
        let navigator =
            Navigator::new(serde_json::to_string(&response.routes[0]).unwrap()).unwrap();
        let update: wayfind_core::NavigationUpdate =
            serde_json::from_str(&navigator.update(0.0, 0.0, 0, 5.0, None, 0.0).unwrap()).unwrap();
        assert!(!update.arrived);
        assert!(!update.voice_prompts.is_empty());
        let update: wayfind_core::NavigationUpdate = serde_json::from_str(
            &navigator
                .update(0.002, 0.0, 0, 5.0, None, 180_000.0)
                .unwrap(),
        )
        .unwrap();
        assert!(update.arrived);
    }

    #[test]
    fn indoor_floor_changes_use_the_same_protocol() {
        let graph = r#"{"format":"wayfind-graph/2","nodes":[[0,0,-1,-3,"hall"],[0.0001,0,-1,-3,"hall"],[0.0001,0,1,0,"hall"],[0.0002,0,1,0,"hall"]],
            "edges":[[0,1,11,1,-1,"path"],[1,2,3,1,-1,"lift"],[2,3,11,1,-1,"path"]],"shapes":[[],[],[]],"names":[],
            "flags":{"walk":1,"bike":2,"steps":4,"connector":8},"targets":{"end":[3]},"room_targets":["end"]}"#;
        let router = Router::new(graph.into()).unwrap();
        let origin = r#"{"origin":{"position":[0,0],"level":-1},"destination":{"type":"target","id":"end"}}"#;
        let value: serde_json::Value =
            serde_json::from_str(&router.route(origin.into()).unwrap()).unwrap();
        let route = &value["routes"][0];
        assert_eq!(route["path"][0]["heightM"], -3.0);
        assert_eq!(route["path"][3]["level"], 1);
        let navigator = Navigator::new(route.to_string()).unwrap();
        let wrong_floor: serde_json::Value =
            serde_json::from_str(&navigator.update(0.0002, 0.0, -1, 1.0, None, 0.0).unwrap())
                .unwrap();
        assert_eq!(wrong_floor["arrived"], false);
        let right_floor: serde_json::Value = serde_json::from_str(
            &navigator
                .update(0.0002, 0.0, 1, 1.0, None, 50_000.0)
                .unwrap(),
        )
        .unwrap();
        assert_eq!(right_floor["arrived"], true);
    }

    #[test]
    fn bike_then_walk_and_labels_round_trip_through_native_json() {
        let graph = r#"{"format":"wayfind-graph/2","nodes":[[0,0,0,0],[0.001,0,0,0],[0.001,0,1,0,"hall"],[0.0011,0,1,0,"hall"]],
            "edges":[[0,1,111,3,-1,"path"],[1,2,0,1,-1,"door"],[2,3,11,1,-1,"path"]],"shapes":[[],[],[]],"names":[],
            "flags":{"walk":1,"bike":2,"steps":4,"connector":8},"targets":{"gate":[0],"hall":[1],"room":[3]},
            "labels":{"gate":"甲门","hall":"甲楼","room":"乙室"},"room_targets":["room"]}"#;
        let request = r#"{"origin":{"type":"target","id":"gate"},"destination":{"type":"target","id":"room"},"mode":"bike"}"#;
        let router = Router::new(graph.into()).unwrap();
        let response: serde_json::Value =
            serde_json::from_str(&router.route(request.into()).unwrap()).unwrap();
        let route = &response["routes"][0];
        assert_eq!(route["mode_change"]["to"], "walk");
        assert_eq!(
            route["maneuvers"].as_array().unwrap().last().unwrap()["target_id"],
            "room"
        );
        let nav = Navigator::new(route.to_string()).unwrap();
        let v: serde_json::Value =
            serde_json::from_str(&nav.update(0.0011, 0., 1, 1., None, 120_000.).unwrap()).unwrap();
        assert_eq!(v["active_mode"], "walk");
        assert_eq!(v["arrived"], true);
        assert!(v["voice_prompts"][0]["text"]
            .as_str()
            .unwrap()
            .contains("乙室"));
    }

    #[test]
    fn errors_cross_the_adapter_and_leave_the_session_usable() {
        assert!(Router::new("{}".into()).is_err());
        assert!(Navigator::new("{}".into()).is_err());
        let router = Router::new(GRAPH.into()).unwrap();
        assert!(router.route("{}".into()).is_err());
        let value: serde_json::Value =
            serde_json::from_str(&router.route(REQUEST.into()).unwrap()).unwrap();
        let navigator = Navigator::new(value["routes"][0].to_string()).unwrap();
        assert!(navigator.update(0.0, 0.0, 0, -1.0, None, 0.0).is_err());
        assert!(navigator.update(0.0, 0.0, 0, 5.0, None, 0.0).is_ok());
    }
}
