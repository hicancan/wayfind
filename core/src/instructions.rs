//! Language-specific rendering. Routing and navigation never depend on rendered text.
use crate::{
    BranchChoice, BranchReference, EdgeKind, LandmarkRelation, Maneuver, ManeuverLandmark,
    ManeuverType, Mode, Modifier,
};

pub fn rounded_distance(metres: f64) -> u64 {
    if !metres.is_finite() || metres <= 0.0 {
        return 0;
    }
    let step = if metres < 100.0 { 10.0 } else { 50.0 };
    ((metres / step).round() * step).max(step) as u64
}
fn spoken_distance(metres: f64) -> u64 {
    rounded_distance(metres).max(10)
}
fn direction(bearing: f64) -> &'static str {
    ["北", "东北", "东", "东南", "南", "西南", "西", "西北"]
        [((bearing.rem_euclid(360.0) + 22.5) / 45.0) as usize % 8]
}
fn turn(modifier: Modifier) -> &'static str {
    match modifier {
        Modifier::Ahead => "直行",
        Modifier::SlightLeft => "稍向左转",
        Modifier::Left => "左转",
        Modifier::SharpLeft => "向左急转",
        Modifier::SlightRight => "稍向右转",
        Modifier::Right => "右转",
        Modifier::SharpRight => "向右急转",
    }
}
fn action(kind: ManeuverType, modifier: Modifier) -> &'static str {
    match kind {
        ManeuverType::Turn => turn(modifier),
        ManeuverType::Stairs => "走楼梯",
        ManeuverType::Lift => "乘电梯",
        ManeuverType::Door => "穿过门",
        ManeuverType::ExitLift => "出电梯",
        ManeuverType::ExitStairs => "离开楼梯",
        ManeuverType::Continue => "沿路直行",
        ManeuverType::ModeChange => "停车，步行进入",
        ManeuverType::Depart => "出发",
        ManeuverType::Arrive => "到达",
    }
}
fn turn_action(
    modifier: Modifier,
    way_name: Option<&str>,
    landmark: Option<&ManeuverLandmark>,
) -> String {
    let prefix = landmark.map_or(String::new(), |landmark| {
        let name = &landmark.name;
        match landmark.relation {
            LandmarkRelation::Ahead => format!("在{name}前"),
            LandmarkRelation::Passed => format!("过{name}后"),
            relation => {
                let side = match relation {
                    LandmarkRelation::North => "北",
                    LandmarkRelation::East => "东",
                    LandmarkRelation::South => "南",
                    LandmarkRelation::West => "西",
                    _ => "",
                };
                format!("在{name}{side}侧")
            }
        }
    });
    let road = way_name
        .filter(|s| !s.is_empty())
        .map_or(String::new(), |n| format!("进入{n}"));
    format!("{prefix}{}{road}", turn(modifier))
}
fn label(m: &Maneuver) -> Option<&str> {
    m.target_label
        .as_deref()
        .filter(|s| !s.trim().is_empty())
        .or(m.target_id.as_deref())
}

fn mode_change(m: &Maneuver) -> String {
    let entrance = match label(m) {
        Some(name) if name.ends_with('楼') => format!("{name}门"),
        Some(name) if name.ends_with('馆') || name.ends_with("中心") || name.ends_with("大厦") =>
        {
            format!("{name}入口")
        }
        Some(name) => format!("{name}楼门"),
        None => "楼门".into(),
    };
    let approach = m.walk_to_entrance_m.unwrap_or(0.0);
    if approach <= 1.0 {
        format!(
            "在{entrance}{}停车，步行进入",
            if entrance.ends_with("入口") {
                ""
            } else {
                "口"
            }
        )
    } else {
        format!(
            "在距{entrance}步行 {:.0} 米的骑行道交接点下车，沿路线步行进入",
            approach.ceil()
        )
    }
}

fn arrival(m: &Maneuver, nearby: bool) -> String {
    let destination = label(m).unwrap_or("目的地");
    let side = match m.modifier {
        Modifier::Left => "左侧",
        Modifier::Right => "右侧",
        _ => "前方",
    };
    let start = if nearby { "已到达" } else { "到达" };
    let suffix = if nearby { "附近" } else { "" };
    if m.room {
        format!("{start}房间{destination}，门在您的{side}")
    } else {
        format!("{start}{destination}{suffix}，入口在您的{side}")
    }
}

fn level_name(level: i32) -> String {
    if level < 0 {
        format!("地下{}层", level.unsigned_abs())
    } else if level == 0 {
        "室外".into()
    } else {
        format!("{level}层")
    }
}

fn threshold_action(m: &Maneuver) -> String {
    let verb = action(m.kind, m.modifier);
    match (m.kind, m.from_level, m.to_level) {
        (ManeuverType::Door, Some(0), Some(to)) if to != 0 => "从楼门进入建筑".into(),
        (ManeuverType::Door, Some(from), Some(0)) if from != 0 => "从楼门走到室外".into(),
        (ManeuverType::Stairs | ManeuverType::Lift, Some(from), Some(to)) if from != to => {
            format!(
                "{verb}{}到{}",
                if to > from { "上" } else { "下" },
                level_name(to)
            )
        }
        (ManeuverType::ExitStairs | ManeuverType::ExitLift, _, _) => {
            if m.modifier == Modifier::Ahead {
                format!("{verb}后向{}走", direction(m.bearing_after))
            } else {
                format!("{verb}后{}", turn(m.modifier))
            }
        }
        _ => verb.into(),
    }
}
fn measured_distance(metres: f64) -> String {
    if metres < 10.0 {
        format!("{:.1} 米", metres.max(0.1))
    } else {
        format!("{:.0} 米", metres)
    }
}

fn branch_text(
    choice: &BranchChoice,
    modifier: Modifier,
    name: Option<&str>,
    landmark: Option<&ManeuverLandmark>,
) -> String {
    let arm = match choice.arm_kind {
        EdgeKind::Path => "条支路",
        EdgeKind::Door => "扇门",
        EdgeKind::Stairs => "处楼梯",
        EdgeKind::Lift => "部电梯",
    };
    let reference = match choice.reference {
        BranchReference::Approach => "从左数",
        BranchReference::North => "从正北顺时针数",
    };
    let where_at = landmark.map_or(String::new(), |lm| {
        let side = match lm.relation {
            LandmarkRelation::Ahead => "前",
            LandmarkRelation::Passed => "后",
            LandmarkRelation::North => "北侧",
            LandmarkRelation::South => "南侧",
            LandmarkRelation::East => "东侧",
            LandmarkRelation::West => "西侧",
        };
        format!("在{}{side}，", lm.name)
    });
    let turn = if choice.turn_back {
        "原路掉头，"
    } else if choice.backward {
        "选靠来路方向的支路，"
    } else {
        ""
    };
    let split = if choice.shared_mouth {
        "（按分开后的方位）"
    } else {
        ""
    };
    let _ = modifier;
    let way = name
        .filter(|name| !name.is_empty())
        .map_or(String::new(), |name| format!("，进入{name}"));
    format!(
        "{where_at}{turn}{reference}第{}{arm}{split}{way}",
        choice.ordinal
    )
}

fn decision_sequence(m: &Maneuver, mode: Mode) -> String {
    let walking_level = if m.kind == ManeuverType::Door {
        m.to_level.or(m.guidance_level)
    } else {
        m.guidance_level
    };
    let indoors = walking_level.is_some_and(|level| level != 0);
    let path = if indoors {
        "沿走廊走"
    } else if mode == Mode::Bike {
        "沿路骑行"
    } else {
        "沿路走"
    };
    let first_forward = m.choice.as_ref().is_some_and(|choice| choice.forward);
    let choice = |m: &Maneuver| {
        m.choice.as_ref().map(|choice| {
            branch_text(
                choice,
                m.modifier,
                m.way_name.as_deref(),
                m.landmark.as_ref(),
            )
        })
    };
    let mut text = match m.kind {
        ManeuverType::Depart => {
            let start = label(m).map_or("出发".to_owned(), |name| format!("从{name}出发"));
            if let Some(branch) = choice(m) {
                format!("{start}，{branch}")
            } else if m.from_level.is_some() && m.distance_to_next_m <= 1e-6 {
                start
            } else {
                let named = m.way_name.as_deref().filter(|s| !s.is_empty());
                let road = named.map_or(String::new(), |name| format!("沿{name}"));
                format!("{start}，{road}向{}", direction(m.bearing_after))
            }
        }
        ManeuverType::Turn | ManeuverType::Continue if first_forward => String::new(),
        ManeuverType::Turn | ManeuverType::Continue => choice(m).unwrap_or_else(|| path.into()),
        ManeuverType::ModeChange => mode_change(m),
        ManeuverType::Arrive => return arrival(m, false),
        _ => {
            let threshold = threshold_action(m);
            if let Some(branch) = choice(m) {
                if matches!(m.kind, ManeuverType::ExitLift | ManeuverType::ExitStairs) {
                    format!("{}，{branch}", action(m.kind, Modifier::Ahead))
                } else {
                    format!("{branch}，{threshold}")
                }
            } else {
                threshold
            }
        }
    };
    if m.kind == ManeuverType::ModeChange {
        if let Some(branch) = choice(m) {
            text.push_str(&format!("，{branch}"));
        }
    }
    let mut cursor = m.offset_m;
    let mut i = 0;
    if first_forward {
        let n = m
            .following_actions
            .iter()
            .take_while(|a| a.choice.as_ref().is_some_and(|c| c.forward))
            .count();
        if n == 0 {
            text.push_str("在岔口选最接近正前方的支路");
        } else {
            text.push_str(&format!(
                "从当前岔口起，连续{}个岔口都选最接近正前方的支路",
                n + 1
            ));
            cursor = m.following_actions[n - 1].offset_m;
        }
        i = n;
    }
    while let Some(action) = m.following_actions.get(i) {
        let gap = action.offset_m - cursor;
        if gap > 1e-6 {
            text.push_str(&format!("，{path}{}到下一岔口", measured_distance(gap)));
        } else {
            text.push_str("，在同一处");
        }
        if action.choice.as_ref().is_some_and(|c| c.forward) {
            let n = m.following_actions[i..]
                .iter()
                .take_while(|a| a.choice.as_ref().is_some_and(|c| c.forward))
                .count();
            if n == 1 {
                text.push_str("，选最接近正前方的支路");
            } else {
                text.push_str(&format!("，从该岔口起连续{n}个岔口都选最接近正前方的支路"));
            }
            cursor = m.following_actions[i + n - 1].offset_m;
            i += n;
        } else {
            if let Some(branch) = &action.choice {
                text.push_str("，");
                text.push_str(&branch_text(
                    branch,
                    action.modifier,
                    action.way_name.as_deref(),
                    action.landmark.as_ref(),
                ));
            }
            cursor = action.offset_m;
            i += 1;
        }
    }
    let remaining = m.distance_to_next_m - (cursor - m.offset_m);
    if remaining > 1e-6 && !matches!(m.kind, ManeuverType::Stairs | ManeuverType::Lift) {
        text.push_str(&format!("，{path}{}", measured_distance(remaining)));
        if m.leads_to_arrival {
            text.push_str("到达");
        }
    }
    text
}

pub fn chinese(m: &Maneuver, mode: Mode) -> String {
    chinese_in_context(m, mode, false)
}

pub(crate) fn chinese_in_context(m: &Maneuver, mode: Mode, indoors: bool) -> String {
    if m.guidance_level.is_some() {
        return decision_sequence(m, mode);
    }
    if m.kind == ManeuverType::Arrive {
        return arrival(m, false);
    }
    if m.kind == ManeuverType::ModeChange {
        return mode_change(m);
    }
    let name = m.way_name.as_deref().filter(|s| !s.is_empty());
    let walk = if mode == Mode::Walk { "走" } else { "前行" };
    let mut text = match m.kind {
        ManeuverType::Depart => {
            let from = label(m).map_or("出发".into(), |name| format!("从{name}出发"));
            if m.from_level.is_some() && m.distance_to_next_m <= 1e-6 {
                return from;
            }
            let along = name.map_or(String::new(), |n| format!("沿{n}"));
            format!("{from}，{along}向{}", direction(m.bearing_after))
        }
        ManeuverType::Turn => turn_action(m.modifier, m.way_name.as_deref(), m.landmark.as_ref()),
        ManeuverType::Continue => name.map_or_else(
            || {
                if indoors {
                    "沿走廊直行".into()
                } else {
                    "沿路直行".into()
                }
            },
            |n| format!("沿{n}向{}", direction(m.bearing_after)),
        ),
        ManeuverType::Stairs
        | ManeuverType::Lift
        | ManeuverType::Door
        | ManeuverType::ExitStairs
        | ManeuverType::ExitLift => threshold_action(m),
        ManeuverType::ModeChange => return mode_change(m),
        ManeuverType::Arrive => return arrival(m, false),
    };
    let mut last_offset = m.offset_m;
    for following in &m.following_actions {
        let next_action = if following.kind == ManeuverType::Turn {
            turn_action(
                following.modifier,
                following.way_name.as_deref(),
                following.landmark.as_ref(),
            )
        } else {
            action(following.kind, following.modifier).into()
        };
        let gap = following.offset_m - last_offset;
        if gap <= 1e-6 {
            text.push_str(&format!("，{next_action}"));
        } else if indoors && gap < 4.0 {
            text.push_str(&format!("，随后{next_action}"));
        } else {
            let distance = spoken_distance(gap);
            text.push_str(&format!("，前行 {distance} 米后{next_action}"));
        }
        last_offset = following.offset_m;
    }
    let remaining = m.distance_to_next_m - (last_offset - m.offset_m);
    if matches!(m.kind, ManeuverType::Stairs | ManeuverType::Lift) && m.from_level.is_some() {
        return text;
    }
    if remaining <= 1e-6 {
        if m.leads_to_arrival {
            text.push_str("，即可到达");
        }
        return text;
    }
    let distance = spoken_distance(remaining);
    if m.leads_to_arrival {
        text.push_str(&format!("，前行 {distance} 米到达"));
    } else if m.kind == ManeuverType::Depart && m.following_actions.is_empty() {
        text.push_str(&format!("{walk} {distance} 米"));
    } else {
        let join = if m.kind == ManeuverType::Continue && name.is_some() {
            ""
        } else {
            "，"
        };
        text.push_str(&format!("{join}{walk} {distance} 米"));
    }
    text
}
pub fn chinese_advance(m: &Maneuver, distance_m: f64) -> String {
    if m.guidance_level.is_some() {
        let context = if distance_m <= 1.0 {
            "当前处".into()
        } else {
            format!("{}后", measured_distance(distance_m))
        };
        return format!("{context}，{}", m.instruction);
    }
    let text = if m.kind == ManeuverType::Turn {
        turn_action(m.modifier, m.way_name.as_deref(), m.landmark.as_ref())
    } else if m.kind == ManeuverType::Arrive {
        format!("到达{}", label(m).unwrap_or("目的地"))
    } else if m.kind == ManeuverType::ModeChange {
        mode_change(m)
    } else if m.from_level.is_some() {
        threshold_action(m)
    } else {
        action(m.kind, m.modifier).into()
    };
    let mut prompt = if distance_m <= 8.0 {
        format!("前方{text}")
    } else {
        format!("{} 米后{text}", spoken_distance(distance_m))
    };
    for following in &m.following_actions {
        let next_action = if following.kind == ManeuverType::Turn {
            turn_action(
                following.modifier,
                following.way_name.as_deref(),
                following.landmark.as_ref(),
            )
        } else {
            action(following.kind, following.modifier).into()
        };
        prompt.push_str(&format!("，随后{next_action}"));
    }
    prompt
}
pub fn chinese_arrived(m: &Maneuver) -> String {
    arrival(m, true)
}

#[cfg(test)]
mod tests {
    use super::*;
    fn maneuver(kind: ManeuverType, modifier: Modifier) -> Maneuver {
        Maneuver {
            kind,
            modifier,
            position: [0.0, 0.0],
            bearing_before: 270.0,
            bearing_after: 270.0,
            offset_m: 0.0,
            distance_to_next_m: 120.0,
            way_name: Some("甲路".into()),
            target_id: None,
            target_label: None,
            walk_to_entrance_m: None,
            from_level: None,
            to_level: None,
            room: false,
            landmark: None,
            leads_to_arrival: false,
            following_actions: vec![],
            choice: None,
            guidance_level: None,
            instruction: String::new(),
        }
    }
    #[test]
    fn text_and_rounding() {
        let mut m = maneuver(ManeuverType::Depart, Modifier::Ahead);
        m.target_id = Some("start".into());
        assert_eq!(chinese(&m, Mode::Walk), "从start出发，沿甲路向西走 100 米");
        m.target_id = None;
        assert_eq!(chinese(&m, Mode::Walk), "出发，沿甲路向西走 100 米");
        m.kind = ManeuverType::Turn;
        m.modifier = Modifier::Right;
        m.way_name = None;
        assert_eq!(chinese(&m, Mode::Walk), "右转，走 100 米");
        assert_eq!(chinese_advance(&m, 52.0), "50 米后右转");
        assert_eq!(chinese_advance(&m, 4.0), "前方右转");
        m.leads_to_arrival = true;
        m.distance_to_next_m = 39.0;
        assert_eq!(chinese(&m, Mode::Walk), "右转，前行 40 米到达");
        m.leads_to_arrival = false;
        m.kind = ManeuverType::Continue;
        m.way_name = Some("甲路".into());
        m.distance_to_next_m = 302.0;
        m.bearing_after = 0.0;
        assert_eq!(chinese(&m, Mode::Walk), "沿甲路向北走 300 米");
        m.kind = ManeuverType::Stairs;
        m.distance_to_next_m = 20.0;
        assert_eq!(chinese(&m, Mode::Walk), "走楼梯，走 20 米");
        m.kind = ManeuverType::Arrive;
        m.modifier = Modifier::Left;
        m.target_id = Some("end".into());
        assert_eq!(chinese(&m, Mode::Walk), "到达end，入口在您的左侧");
        assert_eq!(chinese_arrived(&m), "已到达end附近，入口在您的左侧");
        for (input, expected) in [
            (0.0, 0),
            (1.0, 10),
            (24.0, 20),
            (96.0, 100),
            (100.0, 100),
            (124.0, 100),
            (126.0, 150),
            (176.0, 200),
        ] {
            assert_eq!(rounded_distance(input), expected);
        }
        for kind in [
            ManeuverType::Depart,
            ManeuverType::Turn,
            ManeuverType::Continue,
            ManeuverType::Stairs,
        ] {
            m.kind = kind;
            for distance in [0.0, 0.1, 4.0, 10.0] {
                m.distance_to_next_m = distance;
                assert!(!chinese(&m, Mode::Walk).contains(" 0 米"));
            }
        }
    }
}
