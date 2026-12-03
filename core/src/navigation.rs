use serde::Serialize;

use crate::{
    geo, instructions, BranchChoice, Error, Maneuver, ManeuverDistance, ManeuverType, Mode,
    NavigationUpdate, PromptStage, Result, Route, VoicePrompt,
};

/// One mutable session per trip. Timestamps are monotonic milliseconds since
/// any epoch, represented as safe integers across JavaScript and Kotlin.
#[derive(Serialize)]
pub struct Navigator {
    route: Route,
    progress: f64,
    level: i32,
    last_timestamp: Option<f64>,
    off_since: Option<f64>,
    off_count: u8,
    arrived: bool,
    announced: Vec<u8>,
    last_prompt_progress: Option<f64>,
}

impl Navigator {
    pub fn from_json(route_json: &str) -> Result<Self> {
        Self::new(serde_json::from_str(route_json)?)
    }

    pub fn new(route: Route) -> Result<Self> {
        validate_route(&route)?;
        let level = route.path[0].level;
        Ok(Self {
            announced: vec![0; route.maneuvers.len()],
            route,
            progress: 0.0,
            level,
            last_timestamp: None,
            off_since: None,
            off_count: 0,
            arrived: false,
            last_prompt_progress: None,
        })
    }

    pub fn update(
        &mut self,
        lon: f64,
        lat: f64,
        level: i32,
        accuracy_m: f64,
        heading_deg: Option<f64>,
        timestamp_ms: f64,
    ) -> Result<NavigationUpdate> {
        let position = [lon, lat];
        geo::validate_position(position)?;
        if !accuracy_m.is_finite()
            || accuracy_m < 0.0
            || heading_deg.is_some_and(|h| !h.is_finite())
            || !timestamp_ms.is_finite()
            || !(0.0..=9_007_199_254_740_991.0).contains(&timestamp_ms)
            || timestamp_ms.fract() != 0.0
            || self.last_timestamp.is_some_and(|last| timestamp_ms < last)
        {
            return Err(Error::Invalid(
                "invalid accuracy, heading or monotonic millisecond timestamp".into(),
            ));
        }
        let elapsed = self
            .last_timestamp
            .map_or(0.0, |last| (timestamp_ms - last) / 1000.0);
        let speed = if self.route.mode_at(self.progress) == Mode::Bike {
            4.2
        } else {
            1.25
        };
        let low = (self.progress - 5.0).max(0.0);
        let high = if self.last_timestamp.is_none() {
            self.route.distance_m
        } else {
            (self.progress + 60.0 + elapsed * speed * 2.0 + accuracy_m * 2.0)
                .min(self.route.distance_m)
        };
        let mut best = (
            f64::INFINITY,
            self.progress,
            self.route.geometry[0],
            f64::INFINITY,
        );
        for segment in &self.route.segments {
            if segment.from_level != segment.to_level {
                // Shape vertices describe the transfer, not intermediate
                // floors. Only the two actual landings can match a fix.
                for index in [segment.geometry_start, segment.geometry_end] {
                    let candidate = &self.route.path[index];
                    let offset = self.route.geometry_offsets_m[index];
                    if candidate.level == level && (low..=high).contains(&offset) {
                        let distance = geo::haversine(position, candidate.position);
                        let score = distance + (offset - self.progress).abs() * 0.015;
                        if score < best.0 {
                            best = (score, offset, candidate.position, distance);
                        }
                    }
                }
                continue;
            }
            if segment.from_level != level {
                continue;
            }
            for index in segment.geometry_start..segment.geometry_end {
                let (start, end) = (&self.route.path[index], &self.route.path[index + 1]);
                let (a, b) = (
                    self.route.geometry_offsets_m[index],
                    self.route.geometry_offsets_m[index + 1],
                );
                if b < low || a > high {
                    continue;
                }
                let from = a.max(low);
                let to = b.min(high);
                let at = |offset| {
                    let t = if b > a { (offset - a) / (b - a) } else { 0.0 };
                    geo::interpolate(start.position, end.position, t)
                };
                let pa = at(from);
                let pb = at(to);
                let (point, fraction, distance) = geo::project(position, pa, pb);
                let offset = from + (to - from) * fraction;
                let heading_cost = heading_deg.map_or(0.0, |heading| {
                    if geo::haversine(pa, pb) < 1.0 {
                        0.0
                    } else {
                        geo::angle(heading, geo::bearing(pa, pb)).abs() / 180.0 * 6.0
                    }
                });
                // Prefer the earlier branch at crossings. Keep heading influence
                // small enough that a noisy compass cannot pull a match far away.
                let score = distance + heading_cost + (offset - self.progress).abs() * 0.015;
                if score < best.0 {
                    best = (score, offset, point, distance);
                }
            }
        }
        let threshold = 20.0_f64.max(2.0 * accuracy_m);
        let has_match =
            best.0.is_finite() || (self.route.path.len() == 1 && self.route.path[0].level == level);
        if !best.0.is_finite() {
            let point = geo::point_at(
                &self.route.geometry,
                &self.route.geometry_offsets_m,
                self.progress,
            );
            let distance = geo::haversine(position, point);
            best = (
                0.0,
                self.progress,
                point,
                if has_match {
                    distance
                } else {
                    distance.max(threshold + 1.0)
                },
            );
        }
        let outside = !has_match || best.3 > threshold;
        if outside {
            self.off_count = self.off_count.saturating_add(1);
            self.off_since.get_or_insert(timestamp_ms);
        } else {
            self.off_count = 0;
            self.off_since = None;
            self.progress = self.progress.max(best.1);
            self.level = level;
        }
        let mut off_route = outside
            && (self.off_count >= 3
                || self
                    .off_since
                    .is_some_and(|start| timestamp_ms - start >= 8000.0));
        self.last_timestamp = Some(timestamp_ms);
        let destination = &self.route.path[self.route.path.len() - 1];
        let (end_position, end_level) = (destination.position, destination.level);
        let indoor_arrival = end_level != 0;
        let decision_plan = self.route.maneuvers[0].guidance_level.is_some();
        let remaining = self.route.distance_m - self.progress;
        // Don't declare arrival on the wrong side of a coincident room
        // threshold, before its action is announced. Old serialized routes
        // retain their previous matching behavior.
        let ready = (!indoor_arrival || remaining <= 12.0)
            && (!decision_plan
                || self.route.maneuvers.iter().enumerate().all(|(i, m)| {
                    let decision = m.choice.is_some()
                        || !m.following_actions.is_empty()
                        || !matches!(m.kind, ManeuverType::Depart | ManeuverType::Arrive);
                    let final_threshold =
                        m.kind == ManeuverType::Door && self.route.distance_m - m.offset_m <= 5.0;
                    let passed = m
                        .following_actions
                        .last()
                        .map_or(m.offset_m, |a| a.offset_m)
                        + 0.5
                        < self.progress;
                    (!decision || (!final_threshold && passed) || self.announced[i] & 4 != 0)
                        && (!final_threshold || self.progress + 0.5 >= m.offset_m)
                }));
        if end_level == level
            && ready
            && geo::haversine(position, end_position) <= if indoor_arrival { 4.0 } else { 15.0 }
        {
            self.arrived = true;
            self.progress = self.route.distance_m;
            self.level = level;
        }
        if self.arrived {
            off_route = false;
        }
        let prompts = self.prompts(off_route);
        let current_index = if self.arrived {
            self.route.maneuvers.len() - 1
        } else {
            self.route
                .maneuvers
                .partition_point(|m| m.offset_m <= self.progress + 1e-6)
                .saturating_sub(1)
                .min(self.route.maneuvers.len() - 2)
        };
        let info = |index: usize| ManeuverDistance {
            maneuver: self.route.maneuvers[index].clone(),
            distance_m: (self.route.maneuvers[index].offset_m - self.progress).max(0.0),
        };
        let current = info(current_index);
        let next = if current_index + 1 < self.route.maneuvers.len() {
            Some(info(current_index + 1))
        } else {
            None
        };
        let eta_s = self
            .route
            .segments
            .iter()
            .map(|segment| {
                let start = self.route.geometry_offsets_m[segment.geometry_start];
                let remaining =
                    (start + segment.distance_m - self.progress).clamp(0.0, segment.distance_m);
                if segment.distance_m > 0.0 {
                    segment.duration_s * remaining / segment.distance_m
                } else if start > self.progress
                    || (start == self.progress
                        && segment.from_level != segment.to_level
                        && segment.from_level == self.level)
                {
                    segment.duration_s
                } else {
                    0.0
                }
            })
            .sum();
        Ok(NavigationUpdate {
            distance_travelled_m: self.progress,
            distance_remaining_m: (self.route.distance_m - self.progress).max(0.0),
            eta_s,
            active_mode: self
                .route
                .mode_change
                .as_ref()
                .map(|_| self.route.mode_at(self.progress)),
            matched_position: if self.arrived {
                end_position
            } else if !outside && best.1 + 1e-6 >= self.progress {
                best.2
            } else {
                geo::point_at(
                    &self.route.geometry,
                    &self.route.geometry_offsets_m,
                    self.progress,
                )
            },
            matched_level: self.level,
            matched_distance_m: best.3,
            current,
            next,
            voice_prompts: prompts,
            off_route,
            arrived: self.arrived,
        })
    }

    pub fn update_json(
        &mut self,
        lon: f64,
        lat: f64,
        level: i32,
        accuracy_m: f64,
        heading_deg: Option<f64>,
        timestamp_ms: f64,
    ) -> Result<String> {
        Ok(serde_json::to_string(&self.update(
            lon,
            lat,
            level,
            accuracy_m,
            heading_deg,
            timestamp_ms,
        )?)?)
    }

    fn prompts(&mut self, off_route: bool) -> Vec<VoicePrompt> {
        let mut prompts = Vec::new();
        let last = self.route.maneuvers.len() - 1;
        if self.arrived {
            if self.announced[last] & 4 == 0 {
                prompts.push(VoicePrompt {
                    maneuver_index: last,
                    stage: PromptStage::Arrive,
                    text: instructions::chinese_arrived(&self.route.maneuvers[last]),
                });
                self.announced.fill(7);
            }
            return prompts;
        }
        if off_route {
            return prompts;
        }
        if self.route.maneuvers[0].guidance_level.is_some() {
            return self.decision_prompts();
        }
        if self.announced[0] == 0 {
            if self.progress < 20.0 {
                let mut text = self.route.maneuvers[0].instruction.clone();
                let first = &self.route.maneuvers[1];
                if first.offset_m <= 1e-6
                    && first.from_level == Some(self.level)
                    && matches!(
                        first.kind,
                        crate::ManeuverType::Door
                            | crate::ManeuverType::Stairs
                            | crate::ManeuverType::Lift
                            | crate::ManeuverType::ModeChange
                    )
                {
                    text.push_str("，");
                    text.push_str(&first.instruction);
                    self.announced[1] = 7;
                }
                prompts.push(VoicePrompt {
                    maneuver_index: 0,
                    stage: PromptStage::Depart,
                    text,
                });
                self.announced[0] = 7;
                self.last_prompt_progress = Some(self.progress);
                return prompts;
            }
            self.announced[0] = 7;
        }
        let mode = self.route.mode_at(self.progress);
        let early = if mode == Mode::Bike { 200.0 } else { 100.0 };
        let now = if mode == Mode::Bike { 12.0 } else { 8.0 };
        for index in 1..=last {
            let maneuver = &self.route.maneuvers[index];
            let distance = maneuver.offset_m - self.progress;
            if maneuver.from_level.is_some_and(|floor| floor != self.level) {
                continue;
            }
            if maneuver.from_level.is_none()
                && self
                    .last_prompt_progress
                    .is_some_and(|last| self.progress - last < 10.0)
            {
                continue;
            }
            if distance < -now {
                self.announced[index] = 7;
                continue;
            }
            // Only the next decision should speak, even if several are nearby.
            if self.announced[index] & 4 != 0 {
                continue;
            }
            let (mask, stage) = if distance <= now {
                (7, PromptStage::Now)
            } else if distance <= 30.0 {
                (3, PromptStage::Approach)
            } else if distance <= early {
                (1, PromptStage::Early)
            } else {
                break;
            };
            if self.announced[index] & mask != mask {
                self.announced[index] |= mask;
                prompts.push(VoicePrompt {
                    maneuver_index: index,
                    stage,
                    text: instructions::chinese_advance(maneuver, distance),
                });
                self.last_prompt_progress = Some(self.progress);
            }
            break;
        }
        prompts
    }

    fn decision_prompts(&mut self) -> Vec<VoicePrompt> {
        let mut prompts = Vec::new();
        let last = self.route.maneuvers.len() - 1;
        for index in 0..last {
            if self.announced[index] & 4 != 0 {
                continue;
            }
            let parent = &self.route.maneuvers[index];
            let mode = self.route.mode_at(self.progress);
            let distance = parent.offset_m - self.progress;
            // On a mid-route resume, say only decisions still ahead, not the
            // already passed first arm of a compound instruction.
            let amended;
            let maneuver = if distance < -0.5 {
                if let Some(suffix) = pending_suffix(parent, self.progress, self.level, mode) {
                    amended = suffix;
                    &amended
                } else {
                    self.announced[index] = 7;
                    continue;
                }
            } else {
                parent
            };
            if maneuver.guidance_level != Some(self.level) {
                continue;
            }
            let distance = (maneuver.offset_m - self.progress).max(0.0);
            let speed = if mode == Mode::Bike { 4.2 } else { 1.25 };
            // Give the whole single utterance time to be understood before
            // the primary junction. This is lead time, not a geometry filter.
            let chars = maneuver.instruction.chars().count() as f64;
            let lead = (2.0 + chars / 5.0) * speed;
            if distance > lead {
                break;
            }
            let mut text = if (index == 0 && maneuver.offset_m == 0.0) || distance <= 0.5 {
                maneuver.instruction.clone()
            } else {
                instructions::chinese_advance(maneuver, distance)
            };
            // "Depart" is initialization; if we are already at a door or
            // boarding a transfer, the first utterance states that decision.
            if index == 0
                && distance <= 0.5
                && parent.choice.is_none()
                && parent.following_actions.is_empty()
            {
                let first = &self.route.maneuvers[1];
                if first.offset_m <= 1e-6
                    && first.guidance_level == Some(self.level)
                    && matches!(
                        first.kind,
                        ManeuverType::Door
                            | ManeuverType::Stairs
                            | ManeuverType::Lift
                            | ManeuverType::ModeChange
                    )
                {
                    text.push('，');
                    text.push_str(&first.instruction);
                    self.announced[1] = 7;
                }
            }
            self.announced[index] = 7;
            self.last_prompt_progress = Some(self.progress);
            prompts.push(VoicePrompt {
                maneuver_index: index,
                stage: if index == 0 && maneuver.offset_m == 0.0 {
                    PromptStage::Depart
                } else if distance <= 0.5 {
                    PromptStage::Now
                } else {
                    PromptStage::Approach
                },
                text,
            });
            // No repeated phases or independently fired following actions.
            // Other cards can speak at a later fix.
            break;
        }
        prompts
    }
}

fn pending_suffix(parent: &Maneuver, progress: f64, level: i32, mode: Mode) -> Option<Maneuver> {
    let (index, (action, anchor)) =
        parent
            .following_actions
            .iter()
            .enumerate()
            .find_map(|(index, action)| {
                let anchor = action.anchor.as_ref()?;
                (anchor.level == level && action.offset_m >= progress - 0.5)
                    .then_some((index, (action, anchor)))
            })?;
    let mut m = parent.clone();
    m.kind = action.kind;
    m.modifier = action.modifier;
    m.position = anchor.position;
    m.bearing_before = anchor.bearing_before;
    m.bearing_after = anchor.bearing_after;
    m.offset_m = action.offset_m;
    m.distance_to_next_m -= m.offset_m - parent.offset_m;
    m.way_name = action.way_name.clone();
    m.target_id = None;
    m.target_label = None;
    m.walk_to_entrance_m = None;
    m.from_level = None;
    m.to_level = None;
    m.landmark = action.landmark.clone();
    m.choice = action.choice.clone();
    m.guidance_level = Some(anchor.level);
    m.following_actions = parent.following_actions[index + 1..].to_vec();
    m.instruction = instructions::chinese(&m, mode);
    Some(m)
}

fn validate_route(route: &Route) -> Result<()> {
    let invalid = || Error::Invalid("invalid route geometry, metrics or maneuvers".into());
    let metric = |x: f64| x.is_finite() && x >= 0.0;
    if route.geometry.is_empty()
        || route.geometry.len() != route.geometry_offsets_m.len()
        || route.path.len() != route.geometry.len()
        || !metric(route.distance_m)
        || !metric(route.duration_s)
        || route.maneuvers.len() < 2
    {
        return Err(invalid());
    }
    for (p, sample) in route.geometry.iter().zip(&route.path) {
        geo::validate_position(*p)?;
        if sample.position != *p || !sample.height_m.is_finite() {
            return Err(invalid());
        }
    }
    let offsets = &route.geometry_offsets_m;
    if offsets.iter().any(|x| !metric(*x))
        || offsets[0] != 0.0
        || offsets.windows(2).any(|p| p[1] < p[0])
        || (offsets[offsets.len() - 1] - route.distance_m).abs() > 1e-5
    {
        return Err(invalid());
    }
    if let Some(change) = &route.mode_change {
        if route.mode != Mode::Bike
            || change.from != Mode::Bike
            || change.to != Mode::Walk
            || change.geometry_index >= route.geometry.len() - 1
            || route.path[change.geometry_index].level != 0
            || !metric(change.offset_m)
            || !metric(change.walk_to_entrance_m)
            || (offsets[change.geometry_index] - change.offset_m).abs() > 1e-5
            || change.offset_m + change.walk_to_entrance_m > route.distance_m + 1e-5
        {
            return Err(invalid());
        }
    }
    let mut end = 0;
    let mut duration = 0.0;
    for s in &route.segments {
        if s.geometry_start != end
            || s.geometry_end <= end
            || s.geometry_end >= route.geometry.len()
            || route.path[s.geometry_start].level != s.from_level
            || route.path[s.geometry_end].level != s.to_level
            || !metric(s.distance_m)
            || !metric(s.duration_s)
            || (offsets[s.geometry_end] - offsets[s.geometry_start] - s.distance_m).abs() > 1e-5
        {
            return Err(invalid());
        }
        if let Some(change) = &route.mode_change {
            let expected = route.mode_at_vertex(s.geometry_start);
            if s.mode != Some(expected)
                || (expected == Mode::Bike
                    && (s.from_level != 0
                        || s.to_level != 0
                        || (s.geometry_start < change.geometry_index
                            && s.geometry_end > change.geometry_index)))
            {
                return Err(invalid());
            }
        }
        duration += s.duration_s;
        end = s.geometry_end;
    }
    if end != route.geometry.len() - 1 || (duration - route.duration_s).abs() > 1e-5 {
        return Err(invalid());
    }
    let mut previous = 0.0;
    let mut mode_count = 0;
    let matches_anchor = |offset: f64, position, level| {
        let start = offsets.partition_point(|p| *p < offset - 1e-5);
        offsets
            .iter()
            .enumerate()
            .skip(start)
            .take_while(|(_, p)| **p <= offset + 1e-5)
            .any(|(i, _)| {
                route.path[i].level == level && geo::haversine(route.geometry[i], position) <= 1e-5
            })
    };
    let well_formed_choice = |c: &BranchChoice| {
        c.ordinal >= 1
            && c.ordinal <= c.count
            && (c.count >= 2 || c.turn_back)
            && (!c.forward || (!c.backward && !c.turn_back && c.arm_kind == crate::EdgeKind::Path))
    };
    let decision_plan = route.maneuvers[0].guidance_level.is_some();
    for (i, m) in route.maneuvers.iter().enumerate() {
        geo::validate_position(m.position)?;
        if !metric(m.offset_m)
            || m.offset_m < previous
            || m.offset_m > route.distance_m + 1e-5
            || !metric(m.distance_to_next_m)
            || !m.bearing_before.is_finite()
            || !m.bearing_after.is_finite()
        {
            return Err(invalid());
        }
        if decision_plan {
            let gap = route
                .maneuvers
                .get(i + 1)
                .map_or(0.0, |next| next.offset_m - m.offset_m);
            if (m.distance_to_next_m - gap).abs() > 1e-5
                || m.guidance_level
                    .is_none_or(|level| !matches_anchor(m.offset_m, m.position, level))
                || m.choice.as_ref().is_some_and(|c| !well_formed_choice(c))
            {
                return Err(invalid());
            }
        }
        if m.kind == crate::ManeuverType::ModeChange {
            mode_count += 1;
            let Some(change) = &route.mode_change else {
                return Err(invalid());
            };
            if (change.offset_m - m.offset_m).abs() > 1e-5
                || geo::haversine(m.position, route.path[change.geometry_index].position) > 1e-5
                || m.walk_to_entrance_m != Some(change.walk_to_entrance_m)
                || m.from_level != Some(0)
                || m.to_level != Some(0)
            {
                return Err(invalid());
            }
        }
        if let Some(landmark) = &m.landmark {
            geo::validate_position(landmark.at)?;
            if landmark.name.trim().is_empty() {
                return Err(invalid());
            }
        }
        let mut action_offset = m.offset_m;
        for action in &m.following_actions {
            if decision_plan {
                let Some(anchor) = &action.anchor else {
                    return Err(invalid());
                };
                geo::validate_position(anchor.position)?;
                if !anchor.bearing_before.is_finite()
                    || !anchor.bearing_after.is_finite()
                    || !matches_anchor(action.offset_m, anchor.position, anchor.level)
                    || action
                        .choice
                        .as_ref()
                        .is_none_or(|c| !well_formed_choice(c))
                {
                    return Err(invalid());
                }
            }
            if let Some(landmark) = &action.landmark {
                geo::validate_position(landmark.at)?;
                if landmark.name.trim().is_empty() {
                    return Err(invalid());
                }
            }
            if !metric(action.offset_m)
                || action.offset_m < action_offset
                || action.offset_m > m.offset_m + m.distance_to_next_m + 1e-5
                || matches!(
                    action.kind,
                    crate::ManeuverType::Depart
                        | crate::ManeuverType::Arrive
                        | crate::ManeuverType::ModeChange
                )
            {
                return Err(invalid());
            }
            action_offset = action.offset_m;
        }
        previous = m.offset_m;
    }
    use crate::ManeuverType::{Arrive, Depart};
    if mode_count != usize::from(route.mode_change.is_some())
        || route.maneuvers[0].kind != Depart
        || route.maneuvers[0].offset_m != 0.0
        || route.maneuvers[route.maneuvers.len() - 1].kind != Arrive
        || (previous - route.distance_m).abs() > 1e-5
    {
        return Err(invalid());
    }
    Ok(())
}

#[cfg(test)]
mod tests;
