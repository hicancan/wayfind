export type Position = [longitude: number, latitude: number];
export type Mode = 'walk' | 'bike';
export type Endpoint = { type?: 'position'; position: Position; level: number } | { type: 'target'; id: string };
export type EdgeKind = 'path' | 'door' | 'stairs' | 'lift';
export interface RoutePoint { position: Position; level: number; heightM: number; building?: string }

export interface GraphData {
  format: 'wayfind-graph/2';
  nodes: [longitude: number, latitude: number, level: number, heightM: number, building?: string][];
  edges: [a: number, b: number, metres: number, flags: number, name: number, kind: EdgeKind][];
  shapes: Position[][];
  names: string[];
  flags: { walk: 1; bike: 2; steps: 4; connector: 8; public?: 16 };
  targets: Record<string, number[]>;
  labels?: Record<string, string>;
  room_targets?: string[];
  landmarks?: Landmark[];
}

export interface Landmark { name: string; at: Position }
export type LandmarkRelation = 'ahead' | 'passed' | 'north' | 'east' | 'south' | 'west';
export interface ManeuverLandmark extends Landmark { relation: LandmarkRelation }
export interface BranchChoice {
  reference: 'approach' | 'north';
  kind: EdgeKind;
  ordinal: number;
  count: number;
  forward: boolean;
  backward?: boolean;
  turn_back?: boolean;
  shared_mouth?: boolean;
}
export interface GuidanceAnchor { position: Position; level: number; bearing_before: number; bearing_after: number }
export interface ManeuverAction {
  kind: ManeuverType;
  modifier: Modifier;
  offset_m: number;
  way_name: string | null;
  landmark: ManeuverLandmark | null;
  choice?: BranchChoice;
  anchor?: GuidanceAnchor;
}

export interface RouteRequest {
  origin: Endpoint;
  destination: Endpoint;
  mode?: Mode;
  avoid_steps?: boolean;
  max_snap_distance_m?: number;
  /** Total requested routes, including the best. Default 1. */
  alternatives?: 1 | 2 | 3;
}

export type ManeuverType = 'depart' | 'mode_change' | 'turn' | 'continue' | 'door' | 'stairs' | 'lift' | 'exit_stairs' | 'exit_lift' | 'arrive';
export type Modifier = 'ahead' | 'slight_left' | 'left' | 'sharp_left' | 'slight_right' | 'right' | 'sharp_right';
export interface Maneuver {
  type: ManeuverType;
  modifier: Modifier;
  position: Position;
  bearing_before: number;
  bearing_after: number;
  offset_m: number;
  distance_to_next_m: number;
  way_name: string | null;
  target_id: string | null;
  target_label?: string;
  walk_to_entrance_m?: number;
  from_level?: number;
  to_level?: number;
  room: boolean;
  landmark: ManeuverLandmark | null;
  leads_to_arrival: boolean;
  following_actions: ManeuverAction[];
  choice?: BranchChoice;
  guidance_level?: number;
  instruction: string;
}

export interface RouteSegment {
  geometry_start: number;
  geometry_end: number;
  distance_m: number;
  duration_s: number;
  edge: number | null;
  name: string | null;
  steps: boolean;
  kind: EdgeKind;
  from_level: number;
  to_level: number;
  mode?: Mode;
}

export interface ModeChange {
  geometry_index: number;
  offset_m: number;
  from: 'bike';
  to: 'walk';
  building?: string;
  walk_to_entrance_m: number;
}

export interface Route {
  mode: Mode;
  via: string;
  geometry: Position[];
  path: RoutePoint[];
  geometry_offsets_m: number[];
  distance_m: number;
  duration_s: number;
  mode_change?: ModeChange;
  segments: RouteSegment[];
  maneuvers: Maneuver[];
}

export interface RouteResponse { routes: Route[] }
export type PromptStage = 'depart' | 'early' | 'approach' | 'now' | 'arrive';
export interface VoicePrompt { maneuver_index: number; stage: PromptStage; text: string }
export interface ManeuverDistance { maneuver: Maneuver; distance_m: number }
export interface NavigationUpdate {
  distance_travelled_m: number;
  distance_remaining_m: number;
  eta_s: number;
  active_mode?: Mode;
  matched_position: Position;
  matched_level: number;
  matched_distance_m: number;
  current: ManeuverDistance;
  next: ManeuverDistance | null;
  voice_prompts: VoicePrompt[];
  off_route: boolean;
  arrived: boolean;
}
