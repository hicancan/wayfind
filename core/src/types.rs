use serde::{Deserialize, Serialize};

/// `[longitude, latitude]` in WGS84 degrees.
pub type Position = [f64; 2];

/// One vertex's walking surface, in the common vertical datum chosen by the caller.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct RoutePoint {
    pub position: Position,
    pub level: i32,
    pub height_m: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub building: Option<String>,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum EdgeKind {
    #[default]
    Path,
    Door,
    Stairs,
    Lift,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Mode {
    #[default]
    Walk,
    Bike,
}

#[derive(Clone, Debug, Serialize)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum Endpoint {
    Position { position: Position, level: i32 },
    Target { id: String },
}

impl<'de> Deserialize<'de> for Endpoint {
    fn deserialize<D: serde::Deserializer<'de>>(
        deserializer: D,
    ) -> std::result::Result<Self, D::Error> {
        #[derive(Deserialize)]
        #[serde(tag = "type", rename_all = "snake_case")]
        enum Tagged {
            Position { position: Position, level: i32 },
            Target { id: String },
        }
        #[derive(Deserialize)]
        #[serde(deny_unknown_fields)]
        struct Located {
            position: Position,
            level: i32,
        }
        #[derive(Deserialize)]
        #[serde(untagged)]
        enum Wire {
            Tagged(Tagged),
            Located(Located),
        }
        Ok(match Wire::deserialize(deserializer)? {
            Wire::Tagged(Tagged::Position { position, level })
            | Wire::Located(Located { position, level }) => Endpoint::Position { position, level },
            Wire::Tagged(Tagged::Target { id }) => Endpoint::Target { id },
        })
    }
}

fn snap_default() -> f64 {
    100.0
}
fn alternatives_default() -> u8 {
    1
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct RouteRequest {
    pub origin: Endpoint,
    pub destination: Endpoint,
    #[serde(default)]
    pub mode: Mode,
    #[serde(default)]
    pub avoid_steps: bool,
    #[serde(default = "snap_default")]
    pub max_snap_distance_m: f64,
    /// Total number of routes requested, including the best (1..=3).
    #[serde(default = "alternatives_default")]
    pub alternatives: u8,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Snap {
    pub position: Position,
    pub level: i32,
    pub height_m: f64,
    pub edge: usize,
    /// Along the stored edge orientation a -> b, in declared edge metres.
    pub offset_m: f64,
    pub fraction: f64,
    pub distance_m: f64,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct RouteResponse {
    pub routes: Vec<Route>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Route {
    pub mode: Mode,
    /// Dominant accumulated way, or the landmark best describing an unnamed stretch.
    pub via: String,
    pub geometry: Vec<Position>,
    /// Same vertices as geometry, including coincident positions on distinct levels.
    pub path: Vec<RoutePoint>,
    /// Route distance at each geometry vertex; uses supplied edge lengths.
    pub geometry_offsets_m: Vec<f64>,
    pub distance_m: f64,
    pub duration_s: f64,
    /// A bike request may end cycling once at an exterior approach and continue on foot.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mode_change: Option<ModeChange>,
    pub segments: Vec<RouteSegment>,
    pub maneuvers: Vec<Maneuver>,
}

impl Route {
    pub fn mode_at(&self, offset_m: f64) -> Mode {
        self.mode_change
            .as_ref()
            .filter(|at| offset_m >= at.offset_m - 1e-6)
            .map_or(self.mode, |at| at.to)
    }

    pub(crate) fn mode_at_vertex(&self, vertex: usize) -> Mode {
        self.mode_change
            .as_ref()
            .filter(|at| vertex >= at.geometry_index)
            .map_or(self.mode, |at| at.to)
    }

    pub(crate) fn level_leg_indices(&self) -> impl Iterator<Item = usize> + '_ {
        self.segments
            .iter()
            .filter(|s| s.from_level == s.to_level)
            .flat_map(|s| s.geometry_start..s.geometry_end)
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct ModeChange {
    pub geometry_index: usize,
    pub offset_m: f64,
    pub from: Mode,
    pub to: Mode,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub building: Option<String>,
    /// Declared walking distance from the cycling endpoint to the used entrance.
    pub walk_to_entrance_m: f64,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct RouteSegment {
    pub geometry_start: usize,
    pub geometry_end: usize,
    pub distance_m: f64,
    pub duration_s: f64,
    /// None for the off-network connector to/from a true position.
    pub edge: Option<usize>,
    pub name: Option<String>,
    pub steps: bool,
    pub kind: EdgeKind,
    pub from_level: i32,
    pub to_level: i32,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mode: Option<Mode>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ManeuverType {
    Depart,
    ModeChange,
    Turn,
    Continue,
    Door,
    Stairs,
    Lift,
    ExitStairs,
    ExitLift,
    Arrive,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Modifier {
    Ahead,
    SlightLeft,
    Left,
    SharpLeft,
    SlightRight,
    Right,
    SharpRight,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct ManeuverLandmark {
    pub name: String,
    pub at: Position,
    pub relation: LandmarkRelation,
}

/// For a beside landmark, the cardinal side is the path's side of the landmark.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum LandmarkRelation {
    Ahead,
    Passed,
    North,
    East,
    South,
    West,
}

/// How a person counts arms without using graph indices.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum BranchReference {
    /// Starting at the leftmost arm, facing the direction of arrival.
    Approach,
    /// Clockwise from true north, when arrival has no horizontal bearing.
    North,
}

/// One physically anchored choice. Ordinals are 1-based among usable arms
/// of this kind (and, for a transfer, the announced exit floor), not edge IDs.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct BranchChoice {
    pub reference: BranchReference,
    #[serde(rename = "kind")]
    pub arm_kind: EdgeKind,
    pub ordinal: usize,
    pub count: usize,
    /// This arm is the unique, perceptibly most forward continuation.
    pub forward: bool,
    /// A distinct outgoing choice points toward the approach, not straight ahead.
    #[serde(default, skip_serializing_if = "is_false")]
    pub backward: bool,
    /// An actual recrossing of the incoming physical arm, not a near-180° bend.
    #[serde(default, skip_serializing_if = "is_false")]
    pub turn_back: bool,
    /// Resolve coincident entrance bearings at the visible separation.
    #[serde(default, skip_serializing_if = "is_false")]
    pub shared_mouth: bool,
}

fn is_false(value: &bool) -> bool {
    !*value
}

/// Anchor of a separately replayable action presented within one utterance.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct GuidanceAnchor {
    pub position: Position,
    pub level: i32,
    pub bearing_before: f64,
    pub bearing_after: f64,
}

/// A decision folded into one explicitly ordered, spoken sequence.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct ManeuverAction {
    pub kind: ManeuverType,
    pub modifier: Modifier,
    pub offset_m: f64,
    #[serde(default)]
    pub way_name: Option<String>,
    #[serde(default)]
    pub landmark: Option<ManeuverLandmark>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub choice: Option<BranchChoice>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub anchor: Option<GuidanceAnchor>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Maneuver {
    #[serde(rename = "type")]
    pub kind: ManeuverType,
    pub modifier: Modifier,
    pub position: Position,
    pub bearing_before: f64,
    pub bearing_after: f64,
    pub offset_m: f64,
    pub distance_to_next_m: f64,
    pub way_name: Option<String>,
    #[serde(default)]
    pub target_id: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub target_label: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub walk_to_entrance_m: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub from_level: Option<i32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub to_level: Option<i32>,
    /// The target identifies a room rather than the whole site or building.
    #[serde(default)]
    pub room: bool,
    #[serde(default)]
    pub landmark: Option<ManeuverLandmark>,
    /// True on the last instruction before arrival.
    #[serde(default)]
    pub leads_to_arrival: bool,
    #[serde(default)]
    pub following_actions: Vec<ManeuverAction>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub choice: Option<BranchChoice>,
    /// Newly generated utterances use branch decisions and measured intervals.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub guidance_level: Option<i32>,
    pub instruction: String,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PromptStage {
    Depart,
    Early,
    Approach,
    Now,
    Arrive,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct VoicePrompt {
    pub maneuver_index: usize,
    pub stage: PromptStage,
    pub text: String,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct ManeuverDistance {
    pub maneuver: Maneuver,
    pub distance_m: f64,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct NavigationUpdate {
    pub distance_travelled_m: f64,
    pub distance_remaining_m: f64,
    pub eta_s: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub active_mode: Option<Mode>,
    pub matched_position: Position,
    pub matched_level: i32,
    pub matched_distance_m: f64,
    pub current: ManeuverDistance,
    pub next: Option<ManeuverDistance>,
    pub voice_prompts: Vec<VoicePrompt>,
    pub off_route: bool,
    pub arrived: bool,
}
