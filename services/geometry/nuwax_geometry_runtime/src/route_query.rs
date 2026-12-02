//! 在导航所用的一份地图发布上查询全局路线。查询没有运动代次，不发布目标。
use crate::{
    explorer::{apply_forbidden, to_pose, SurfaceInputBuilder},
    mapper::MapPublication,
    proto::{PlanRoutesRequest, PlanRoutesResponse, PlannedRoute, Pose, RouteEndpoints, Vec3},
};
use nuwax_nav_simple_planner::SimplePlanner;
use nuwax_nav_stack::{
    place_surface_start, simple_occupancy_cell, simple_planner_config,
    surface_config::SurfaceNavigationConfig, surface_oriented::{position_within_tolerance, RouteKind},
};
use nuwax_nav_types_messages::{GoalOptions, OccupancyGrid2D, Point2, PoseStamped};
use tonic::Status;

fn endpoint(pose: Option<&Pose>, frame: &str) -> Result<PoseStamped, Status> {
    let pose = pose.ok_or_else(|| Status::invalid_argument("路线缺少端点位姿"))?;
    crate::api::validate_pose(pose)?;
    if pose.frame_id != frame {
        return Err(Status::invalid_argument("路线端点必须使用当前地图坐标系"));
    }
    to_pose(pose).map_err(Status::invalid_argument)
}

pub(crate) fn plan_routes(
    request: PlanRoutesRequest,
    publication: MapPublication,
    surface_mode: bool,
) -> Result<PlanRoutesResponse, Status> {
    let grid = publication.map.ok_or_else(|| Status::failed_precondition("尚无可规划的导航地图"))?;
    if grid.map_name != request.map_name {
        return Err(Status::failed_precondition("规划地图已切换"));
    }
    let meta = grid.meta.as_ref().unwrap();
    let pairs = request.routes.iter().map(|RouteEndpoints { start, goal, position_tolerance_m }| {
        let options = GoalOptions {
            position_tolerance_m: *position_tolerance_m,
            yaw_tolerance_rad: request.yaw_tolerance_rad,
            ..GoalOptions::default()
        };
        options.validate().map_err(Status::invalid_argument)?;
        Ok((endpoint(start.as_ref(), &meta.frame_id)?, endpoint(goal.as_ref(), &meta.frame_id)?, options))
    }).collect::<Result<Vec<_>, Status>>()?;
    let mut result = PlanRoutesResponse {
        map_timestamp_ns: meta.timestamp_ns,
        planner: if surface_mode { "pct_3d" } else { "simple_2d" }.into(),
        routes: Vec::with_capacity(pairs.len()),
    };
    if surface_mode {
        let sealed = publication.fine.ok_or_else(|| Status::failed_precondition("尚无三维导航地形"))?;
        let config = SurfaceNavigationConfig::from_runtime().map_err(|e| Status::failed_precondition(e.to_string()))?;
        let mut builder = SurfaceInputBuilder::new().map_err(Status::failed_precondition)?;
        let physical = builder.build(sealed).map_err(Status::failed_precondition)?;
        let map = apply_forbidden(physical, publication.forbidden.as_deref())
            .map_err(Status::failed_precondition)?;
        for (start, goal, options) in pairs {
            let start = place_surface_start(&map, &start, &config.body_envelope);
            let body = |p: PoseStamped| {
                let v = p.pose.position;
                let q = p.pose.orientation;
                ([v.x, v.y, v.z], [q.x, q.y, q.z, q.w])
            };
            let target = body(goal);
            let movement = config.follower.planned_translation(&map, options);
            let route = config.planner.route_progressive_avoiding(&map, body(start), target, options, &[],
                config.follower.body_to_support_z_m, None, None, movement).map(|route| {
                    let end = route.poses.last().expect("原生路线含末端").0;
                    let reached = position_within_tolerance(end, target.0, options.position_tolerance_m, &map);
                    let reason = if reached { "" } else if route.kind == RouteKind::Approach {
                        "全局规划仅能逼近巡检点"
                    } else {
                        "规划绑定的末端在巡检点位置容差以外"
                    };
                    PlannedRoute {
                        path: route.poses.into_iter().map(|([x, y, z], _)| Vec3 { x, y, z }).collect(),
                        goal_position_reached: reached, reason: reason.into(),
                    }
                });
            result.routes.push(route.unwrap_or_else(failed));
        }
    } else {
        let config = simple_planner_config().map_err(|e| Status::failed_precondition(e.to_string()))?;
        let mut planner = SimplePlanner::new(config).map_err(|e| Status::failed_precondition(e.to_string()))?;
        let occupancy = OccupancyGrid2D::new(Point2::new(meta.origin_x, meta.origin_y),
            f64::from(meta.resolution), meta.width, meta.height,
            grid.effective().iter().copied().map(|value| simple_occupancy_cell(value as i8)).collect());
        planner.update_occupancy(occupancy).map_err(|e| Status::failed_precondition(e.to_string()))?;
        for (start, goal, options) in pairs {
            let z = start.pose.position.z;
            let route = planner.clone().query_route(start.pose, goal.pose, options)
                .map(|path| PlannedRoute {
                    path: path.into_iter().map(|p| Vec3 { x: p.x, y: p.y, z }).collect(),
                    goal_position_reached: true, reason: String::new(),
                })
                .map_err(|e| e.to_string());
            result.routes.push(route.unwrap_or_else(failed));
        }
    }
    Ok(result)
}

fn failed(reason: String) -> PlannedRoute {
    PlannedRoute { reason, ..Default::default() }
}
