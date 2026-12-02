//! 实测起点到常规路线的局部接入，使用原速度窗口和完整制动核对。
use crate::{local_workers::PreparedMap, SurfaceFollowerConfig, SurfaceSnapshot};
use nuwax_nav_control::{
    choose_control_with_candidate_filter, integrate, PlanarPose, TaskBoundary,
};
use nuwax_nav_scan_native::{clearance_speed_cap, Config, MotionState};
use nuwax_nav_types_messages::{MotionLimits, Point2, Twist2};

/// 起点缺少可证明的地面时使用与地图更新共用的可操作错误说明。
pub const UNOBSERVED_EXIT: &str = "出口地面没有测到，请把机器人挪到已建图区域或续建补测";
pub(crate) const OUTSIDE_TASK_BOUNDARY: &str = "机体参考点在任务边界外";

/// 精细导航地图只允许用同一高度的实测地面接入。
fn has_route_support(surface: &SurfaceSnapshot, at: [f64; 3], offset: f64) -> bool {
    let body = surface.body_envelope().unwrap();
    let reference = at[2] - offset;
    surface
        .observed_navigation_ground([at[0], at[1]], reference)
        .is_some_and(|height| {
            (-body.max_step_down_m..=body.max_step_up_m).contains(&(height - reference))
        })
}

/// 只处理携带完整精细来源的实测地图中的缺测起始位置。
pub fn needs_start_support(surface: &SurfaceSnapshot, at: [f64; 3], offset: f64) -> bool {
    surface.navigation_uses_fine_source()
        && surface.ground_evidence()
            == nuwax_nav_mls_planner::surface::GroundEvidence::MeasuredSurface
        && surface.body_envelope().is_some()
        && !has_route_support(surface, at, offset)
}

fn in_initial_footprint(
    surface: &SurfaceSnapshot,
    initial: [f64; 3],
    yaw: f64,
    position: [f64; 3],
) -> bool {
    let [low, high] = crate::native_map::body_rectangle(surface.body_envelope().unwrap());
    let (sin, cos) = yaw.sin_cos();
    let dx = position[0] - initial[0];
    let dy = position[1] - initial[1];
    let local = [cos * dx + sin * dy, -sin * dx + cos * dy];
    (0..2).all(|axis| (low[axis]..=high[axis]).contains(&local[axis]))
}

fn support_in_stance(surface: &SurfaceSnapshot, at: [f64; 3], yaw: f64, offset: f64) -> bool {
    let body = surface.body_envelope().unwrap();
    let reference = at[2] - offset;
    surface
        .ground_below(&body.footprint_xy_m, at, yaw)
        .is_some_and(|height| {
            (-body.max_step_down_m..=body.max_step_up_m).contains(&(height - reference))
        })
}

/// 邻近地面必须是实测；从实际起点到该格的未知位置局限于原机身脚下。
pub fn supports_start_connection(
    surface: &SurfaceSnapshot,
    start: [f64; 3],
    yaw: f64,
    anchor: [f64; 3],
    offset: f64,
) -> bool {
    let body = surface.body_envelope().unwrap();
    let rise = anchor[2] - start[2];
    let step = if rise >= 0. { body.max_step_up_m } else { body.max_step_down_m };
    let travel = (anchor[0] - start[0]).hypot(anchor[1] - start[1]);
    let slope_rise = travel * body.max_cross_slope_deg.to_radians().tan();
    in_initial_footprint(surface, start, yaw, anchor)
        && rise.abs() <= step.max(slope_rise) + 1e-8
        && has_route_support(surface, anchor, offset)
        && support_in_stance(surface, start, yaw, offset)
}

pub(crate) fn departure_command(
    follower: &SurfaceFollowerConfig,
    config: &Config,
    map: &PreparedMap,
    boundary_points: &[[f64; 2]],
    reference: &[[f64; 3]],
    origin_yaw: f64,
    state: &MotionState,
    applied: Twist2,
) -> Option<(Twist2, &'static str)> {
    let body = map.source.body_envelope()?;
    let pose = PlanarPose {
        x: state.position[0],
        y: state.position[1],
        yaw: state.yaw,
    };
    let boundary = TaskBoundary::new(boundary_points, &body.footprint_xy_m);
    if !boundary.contains_reference(pose) {
        return Some((Twist2::ZERO, OUTSIDE_TASK_BOUNDARY));
    }
    let [start, first_anchor, ..] = reference else {
        return None;
    };
    let penetration = boundary.penetration(pose);
    let missing = needs_start_support(&map.source, *start, config.body_to_ground)
        && !has_route_support(&map.source, state.position, config.body_to_ground);
    if !missing && penetration == 0. {
        return None;
    }
    let anchor = if missing {
        first_anchor
    } else {
        let distance = |point: &[f64; 3]| (point[0] - pose.x).hypot(point[1] - pose.y);
        reference[1..]
            .iter()
            .min_by(|a, b| distance(a).total_cmp(&distance(b)))
            .unwrap()
    };
    let reason = if missing {
        UNOBSERVED_EXIT
    } else {
        "机身压住任务边界，等待可安全向内的动作"
    };
    let hold = Some((Twist2::ZERO, reason));
    if missing
        && !supports_start_connection(
            &map.source,
            *start,
            origin_yaw,
            *anchor,
            config.body_to_ground,
        )
    {
        return hold;
    }
    let Some(kinematics) = follower.kinematics() else {
        return hold;
    };
    // 设备有完整标定时沿用声明的制动，否则沿用当前局部导航的同一加减速窗口。
    let full = follower.motion_limits.as_ref();
    let clearance = map
        .snapshot
        .pose_clearance(state.position, state.yaw)
        .body_clearance;
    let speed = clearance_speed_cap(config, clearance);
    let limits = MotionLimits {
        model: kinematics.model,
        max_forward_mps: config.max_velocity.min(speed),
        max_reverse_mps: config.max_reverse_velocity.min(speed),
        max_lateral_mps: config.max_lateral_velocity.min(speed),
        max_angular_rps: config.max_yaw_rate,
        min_executable_linear_mps: config.min_executable_linear_mps,
        min_executable_angular_rps: config.min_executable_angular_rps,
        linear_acceleration_mps2: config.max_acceleration,
        guaranteed_braking_mps2: full
            .map_or(config.max_acceleration, |m| m.guaranteed_braking_mps2),
        angular_acceleration_rps2: config.max_yaw_acceleration,
        guaranteed_angular_braking_rps2: full.map_or(config.max_yaw_acceleration, |m| {
            m.guaranteed_angular_braking_rps2
        }),
        reaction_time_sec: full.map_or(0., |m| m.reaction_time_sec),
        minimum_turning_radius_m: kinematics.minimum_turning_radius_m,
        can_rotate_in_place: kinematics.can_rotate_in_place,
    };
    let (sin, cos) = pose.yaw.sin_cos();
    let dx = anchor[0] - pose.x;
    let dy = anchor[1] - pose.y;
    let yaw = dy.atan2(dx);
    let yaw_error = (yaw - pose.yaw).sin().atan2((yaw - pose.yaw).cos());
    let preferred = Twist2 {
        linear: Point2::new(
            (cos * dx + sin * dy) / config.sample_dt,
            (-sin * dx + cos * dy) / config.sample_dt,
        ),
        angular_z: yaw_error / config.sample_dt,
    };
    let conservative = |measured: f64, command: f64| {
        if measured.abs() > command.abs() {
            measured
        } else {
            command
        }
    };
    let current = Twist2 {
        linear: Point2::new(
            conservative(
                cos * state.velocity[0] + sin * state.velocity[1],
                applied.linear.x,
            ),
            conservative(
                -sin * state.velocity[0] + cos * state.velocity[1],
                applied.linear.y,
            ),
        ),
        angular_z: conservative(state.yaw_rate, applied.angular_z),
    };
    let radius = (config.body_length / 2. + config.body_center_x.abs())
        .hypot(config.body_width / 2. + config.body_center_y.abs());
    let z = state.position[2];
    let require_support = map.source.navigation_uses_fine_source()
        && map.source.ground_evidence()
            == nuwax_nav_mls_planner::surface::GroundEvidence::MeasuredSurface;
    let support = |p: PlanarPose| {
        let at = [p.x, p.y, z];
        !require_support
            || has_route_support(&map.source, at, config.body_to_ground)
            || (missing
                && in_initial_footprint(&map.source, *start, origin_yaw, at)
                && support_in_stance(&map.source, at, p.yaw, config.body_to_ground))
    };
    let choice = choose_control_with_candidate_filter(
        pose,
        current,
        preferred,
        PlanarPose {
            x: anchor[0],
            y: anchor[1],
            yaw,
        },
        &limits,
        config.sample_dt,
        config.resolution / 4.,
        radius,
        config.max_reverse_velocity > 0.,
        |command| {
            penetration == 0.
                || boundary.penetration(integrate(pose, command, config.sample_dt)) < penetration
        },
        |from, to, _| {
            if !boundary.permits_motion(from, to) || !support(from) || !support(to) {
                return false;
            }
            let rotation = (to.yaw - from.yaw).sin().atan2((to.yaw - from.yaw).cos());
            let travel = (to.x - from.x).hypot(to.y - from.y);
            let middle = [
                (from.x + to.x) / 2.,
                (from.y + to.y) / 2.,
                z,
                from.yaw + rotation / 2.,
            ];
            let padding = travel / 2. + (travel / 2. + radius) * rotation.abs() / 2.;
            map.snapshot
                .departure_clear(middle, padding, !boundary_points.is_empty())
        },
    );
    Some((choice.map_or(Twist2::ZERO, |choice| choice.command), reason))
}

#[cfg(test)]
mod tests {
    use super::*;
    use nuwax_nav_mls_planner::surface::{GroundEvidence, SurfaceObservation, SurfaceObservations};
    use std::sync::Arc;

    #[test]
    fn clipped_surface_body_can_move_inward_with_the_original_forbidden_check() {
        let (follower, source) = crate::native_test_helpers::fixture();
        let config = follower.native_config(
            &source,
            nuwax_nav_types_messages::GoalOptions::default(),
            true,
        );
        let fence = [[0.43, 0.4], [3., 0.4], [3., 2.], [0.43, 2.]];
        let state = MotionState {
            position: [0.5, 1.0, 0.5],
            ..Default::default()
        };
        let surface = |forbidden: &[[i32; 2]]| {
            let mut owner = nuwax_nav_scan_native::MapOwner::new(&config).unwrap();
            owner.seed_occupied(&[], state.position);
            owner.update_surface(&[], &[], &fence, forbidden).unwrap();
            PreparedMap {
                epoch: 0,
                source: Arc::clone(&source),
                snapshot: owner.snapshot(),
                config,
                changed: true,
                checked_curve: None,
            }
        };
        let clear = surface(&[]);
        assert_ne!(
            clear
                .snapshot
                .pose_clearance(state.position, state.yaw)
                .occupied,
            0
        );
        let reference = [state.position, [0.85, 1.0, 0.5]];
        let (inside, _) = departure_command(
            &follower,
            &config,
            &clear,
            &fence,
            &reference,
            0.,
            &state,
            Twist2::ZERO,
        )
        .unwrap();
        assert!(inside.linear.x > 0., "原有压边应能向内平移 {inside:?}");
        let forbidden = surface(&[[5, 10]]);
        let blocked = departure_command(
            &follower,
            &config,
            &forbidden,
            &fence,
            &reference,
            0.,
            &state,
            Twist2::ZERO,
        )
        .unwrap();
        assert_eq!(blocked.0, Twist2::ZERO);
    }

    #[test]
    fn starting_connection_uses_observed_support_and_refuses_a_wider_unknown_strip() {
        let (follower, fixture) = crate::native_test_helpers::fixture();
        let mut observed = SurfaceObservations::new(0.1, 32).unwrap();
        observed
            .replace_block(
                [0, 0, 0],
                [(
                    [6, 10, 0],
                    SurfaceObservation {
                        observed_ns: 1,
                        hits: 2,
                    },
                )]
                .into(),
            )
            .unwrap();
        observed.mark_complete_geometry_source();
        let source = fixture
            .with_observations(Some(Arc::new(observed)))
            .with_ground_evidence(GroundEvidence::MeasuredSurface);
        let source = source
            .with_recent_obstacle_points(
                1,
                1,
                0,
                &[0, 1],
                [(0, [0.625, 1.05, 0.05]), (1, [0.775, 1.05, 0.05])],
            )
            .unwrap();
        let position = [0.56, 1.05, 0.45];
        assert!(needs_start_support(&source, position, 0.4));
        assert!(supports_start_connection(
            &source,
            position,
            0.,
            [0.625, 1.05, 0.45],
            0.4
        ));
        assert!(!supports_start_connection(
            &source,
            position,
            0.,
            [0.775, 1.05, 0.45],
            0.4
        ));
        assert!(!supports_start_connection(
            &source,
            position,
            0.,
            [0.56, 1.15, 0.45],
            0.4
        ));

        let config = follower.native_config(
            &source,
            nuwax_nav_types_messages::GoalOptions::default(),
            true,
        );
        let mut owner = nuwax_nav_scan_native::MapOwner::new(&config).unwrap();
        owner.seed_occupied(&[], position);
        owner.update_surface(&[], &[], &[], &[]).unwrap();
        let map = PreparedMap {
            epoch: 0,
            source: Arc::new(source),
            snapshot: owner.snapshot(),
            config,
            changed: true,
            checked_curve: None,
        };
        let state = MotionState {
            position,
            ..Default::default()
        };
        let start = |anchor| {
            departure_command(
                &follower,
                &config,
                &map,
                &[],
                &[position, anchor],
                0.,
                &state,
                Twist2::ZERO,
            )
            .unwrap()
        };
        assert!(start([0.625, 1.05, 0.45]).0.linear.x > 0.);
        assert_eq!(start([0.775, 1.05, 0.45]), (Twist2::ZERO, UNOBSERVED_EXIT));
    }
}
