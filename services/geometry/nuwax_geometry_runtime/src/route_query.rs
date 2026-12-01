//! 在导航所用的一份地图发布上查询全局路线。查询没有运动代次，不发布目标。
use crate::{
    explorer::{apply_forbidden, to_pose, SurfaceInputBuilder},
    mapper::MapPublication,
    proto::{PlanRoutesRequest, PlanRoutesResponse, PlannedRoute, Pose, RouteEndpoints, Vec3},
};
use nuwax_nav_simple_planner::SimplePlanner;
use nuwax_nav_stack::{
    place_surface_start, simple_occupancy_cell, simple_planner_config,
    surface_config::SurfaceNavigationConfig, surface_oriented::RouteKind,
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
    let options = GoalOptions {
        position_tolerance_m: request.position_tolerance_m,
        yaw_tolerance_rad: request.yaw_tolerance_rad,
        ..GoalOptions::default()
    };
    options.validate().map_err(Status::invalid_argument)?;
    let pairs = request.routes.iter().map(|RouteEndpoints { start, goal }| {
        Ok((endpoint(start.as_ref(), &meta.frame_id)?, endpoint(goal.as_ref(), &meta.frame_id)?))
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
        let map = apply_forbidden(physical, publication.forbidden).map_err(Status::failed_precondition)?;
        for (start, goal) in pairs {
            let start = place_surface_start(&map, &start, &config.body_envelope);
            let body = |p: PoseStamped| {
                let v = p.pose.position;
                let q = p.pose.orientation;
                ([v.x, v.y, v.z], [q.x, q.y, q.z, q.w])
            };
            let route = config.planner.route_progressive(&map, body(start), body(goal), options, &[],
                config.follower.body_to_support_z_m, None).and_then(|route| {
                    if route.kind != RouteKind::Complete {
                        return Err("全局规划仅能逼近，未得到抵达目标的完整路线".into());
                    }
                    Ok(route.poses.into_iter().map(|([x, y, z], _)| Vec3 { x, y, z }).collect())
                });
            result.routes.push(planned(route));
        }
    } else {
        let config = simple_planner_config().map_err(|e| Status::failed_precondition(e.to_string()))?;
        let mut planner = SimplePlanner::new(config).map_err(|e| Status::failed_precondition(e.to_string()))?;
        let occupancy = OccupancyGrid2D::new(Point2::new(meta.origin_x, meta.origin_y),
            f64::from(meta.resolution), meta.width, meta.height,
            grid.data.into_iter().map(|value| simple_occupancy_cell(value as i8)).collect());
        planner.update_occupancy(occupancy).map_err(|e| Status::failed_precondition(e.to_string()))?;
        for (start, goal) in pairs {
            let z = start.pose.position.z;
            let route = planner.clone().query_route(start.pose, goal.pose, options)
                .map(|path| path.into_iter().map(|p| Vec3 { x: p.x, y: p.y, z }).collect())
                .map_err(|e| e.to_string());
            result.routes.push(planned(route));
        }
    }
    Ok(result)
}

fn planned(route: Result<Vec<Vec3>, String>) -> PlannedRoute {
    match route {
        Ok(path) => PlannedRoute { path, reason: String::new() },
        Err(reason) => PlannedRoute { reason, path: Vec::new() },
    }
}
