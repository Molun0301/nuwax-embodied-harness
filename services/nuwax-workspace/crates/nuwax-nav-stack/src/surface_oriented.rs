//! PCT原生全局路线适配；全局参考通过原SCAN窗口进入局部执行。
use nuwax_nav_control::{PlanarPose, TaskBoundary};
use nuwax_nav_runtime::start_connection::{needs_start_support, supports_start_connection, UNOBSERVED_EXIT};
use std::sync::{Arc, Mutex, atomic::{AtomicBool}};
use nuwax_nav_mls_planner::SurfaceSnapshot;
use nuwax_nav_runtime::native_map;
use nuwax_nav_types_messages::{GoalOptions, PoseStamped};

pub type BodyPose = ([f64; 3], [f64; 4]);
pub use nuwax_nav_pct_native::RouteKind;
pub use nuwax_nav_runtime::surface_follower::position_within_tolerance;

/// 全局规划起点按统一外形站立；缺测时保留原始位姿交给端点绑定。
pub fn place_surface_start(surface: &SurfaceSnapshot, pose: &PoseStamped, body: &nuwax_nav_mls_planner::SurfaceBodyEnvelope) -> PoseStamped {
    let mut start = pose.clone();
    if let Some(ground) = surface.ground_below(&body.footprint_xy_m,
        [pose.pose.position.x, pose.pose.position.y, pose.pose.position.z], pose.pose.orientation.yaw()) {
        start.pose.position.z = ground + body.body_to_support_z_m;
    }
    start
}

/// 路线用途随结果传递，探索和返航的完整路线接口不会消费逼近结果。
pub struct SurfaceRoute {
    /// 保留机体高度与姿态的路线。
    pub poses: Vec<BodyPose>,
    /// 完整或逼近用途。
    pub kind: RouteKind,
    /// 实际原生平面格边长，用于进展判定。
    pub resolution: f64,
}


/// 每个导航拥有方保留一份原生地图，位姿和目标变化只重新搜索。
#[derive(Default)]
pub struct PctPlanner {
    cached: Mutex<Option<native_map::CachedPctPlanner>>,
    terrain_source: native_map::PctTerrainSource,
}

/// 一轮多目标代价查询期间独占本规划器的原生地图，查询结束前地图不再更新。
pub struct RouteCostSession<'a> {
    cached: std::sync::MutexGuard<'a, Option<native_map::CachedPctPlanner>>,
}
impl RouteCostSession<'_> {
    /// 本轮共享转移的多目标搜索：同一起点只做一次单源搜索，可一次求得到多个目标的代价。
    pub fn search(&mut self) -> Result<nuwax_nav_pct_native::MultiGoalSearch<'_>, String> {
        self.cached.as_mut().expect("原生地图已在本轮更新").planner().multi_goal_search()
    }
}

impl PctPlanner {
    pub fn new(terrain_source: native_map::PctTerrainSource) -> Self {
        Self {
            cached: Default::default(),
            terrain_source,
        }
    }
    /// 前沿候选、区域代价与完整路线共用本规划器的缓存原生地图；地图变化只替换变化列。
    pub fn route_costs(&self, map: &SurfaceSnapshot, offset: f64, boundary: &[[f64; 2]])
        -> Result<RouteCostSession<'_>, String> {
        let terrain_source = self.terrain_source;
        let mut cached = self.cached.lock().map_err(|error| error.to_string())?;
        cached
            .get_or_insert_with(|| native_map::CachedPctPlanner::new(terrain_source))
            .update(map, offset, boundary)?;
        Ok(RouteCostSession { cached })
    }
    pub fn route(&self, map: &SurfaceSnapshot, start: BodyPose, goal: BodyPose,
        options: GoalOptions, boundary: &[[f64; 2]], offset: f64,
        cancelled: Option<&AtomicBool>) -> Result<Vec<BodyPose>, String> {
        self.route_inner(map,start,goal,options,boundary,offset,cancelled,false,None,None).map(|route|route.poses)
    }
    pub fn route_progressive(&self, map: &SurfaceSnapshot, start: BodyPose, goal: BodyPose,
        options: GoalOptions, boundary: &[[f64; 2]], offset: f64,
        cancelled: Option<&AtomicBool>) -> Result<SurfaceRoute, String> {
        self.route_progressive_avoiding(map,start,goal,options,boundary,offset,cancelled,None,None)
    }
    /// 导航执行反馈为本次搜索提供一个有向转接约束。
    pub fn route_progressive_avoiding(&self, map: &SurfaceSnapshot, start: BodyPose, goal: BodyPose,
        options: GoalOptions, boundary: &[[f64; 2]], offset: f64,
        cancelled: Option<&AtomicBool>, rejected: Option<&[[f64; 3]; 2]>, movement: Option<[bool; 2]>) -> Result<SurfaceRoute, String> {
        self.route_inner(map, start, goal, options, boundary, offset, cancelled, true, rejected, movement)
    }

    fn route_inner(
        &self,
        map: &SurfaceSnapshot,
        start: BodyPose,
        goal: BodyPose,
        options: GoalOptions,
        boundary: &[[f64; 2]],
        offset: f64,
        cancelled: Option<&AtomicBool>,
        progressive: bool,
        rejected: Option<&[[f64; 3]; 2]>,
        movement: Option<[bool; 2]>,
    ) -> Result<SurfaceRoute, String> {
        let terrain_source = self.terrain_source;
        let mut cache = self.cached.lock().map_err(|error| error.to_string())?;
        let cached = cache.get_or_insert_with(|| native_map::CachedPctPlanner::new(terrain_source));
        cached.update(map, offset, boundary)?;
        let resolution = cached.config().resolution;
        let start_pose = PlanarPose { x: start.0[0], y: start.0[1],
            yaw: nuwax_nav_types_messages::Quaternion {
                x: start.1[0], y: start.1[1], z: start.1[2], w: start.1[3],
            }.yaw() };
        let planned_start = if progressive && !boundary.is_empty() {
            let body = map.body_envelope().unwrap();
            let fence = TaskBoundary::new(boundary, &body.footprint_xy_m);
            if !fence.contains_reference(start_pose) {
                return Err("机体参考点在任务边界外".into());
            }
            if fence.penetration(start_pose) > 0. {
                let q = f64::from(map.source_voxel_size_m());
                let span = (2. * body.radius() / q).ceil() as i32;
                let anchor = (-span..=span).flat_map(|x| (-span..=span).map(move |y| [x, y]))
                    .map(|[x, y]| PlanarPose { x: start_pose.x + q * f64::from(x),
                        y: start_pose.y + q * f64::from(y), yaw: start_pose.yaw })
                    .filter(|pose| fence.penetration(*pose) == 0. && fence.permits_motion(start_pose, *pose))
                    .filter_map(|pose| {
                        let ground = map.query_ground([pose.x, pose.y], start.0[2] - offset);
                        matches!(ground.state, nuwax_nav_mls_planner::surface::GroundQueryState::Observed
                            | nuwax_nav_mls_planner::surface::GroundQueryState::LegacyGeometry)
                            .then_some(ground.height).flatten()
                            .map(|height| [pose.x, pose.y, height + offset])
                    })
                    .filter(|point| map.validate_body_motion(start, (*point, start.1), &[]).is_ok())
                    .min_by(|a, b| distance_sq(*a, start.0).total_cmp(&distance_sq(*b, start.0)))
                    .ok_or("任务边界内没有可从现位姿接入的实测地面")?;
                (anchor, start.1)
            } else {
                start
            }
        } else {
            start
        };
        let needs_support = progressive && needs_start_support(map, start.0, offset);
        let can_connect = |anchor| supports_start_connection(map, start.0, start_pose.yaw, anchor, offset);
        let route = if progressive {
            let [x,y,z,w] = goal.1;
            let goal_yaw = nuwax_nav_types_messages::Quaternion { x,y,z,w }.yaw();
            let constraints = nuwax_nav_pct_native::RouteConstraints {
                rejected, accept_start: needs_support.then_some(&can_connect),
                motion: movement.map(|[lateral, reverse]| nuwax_nav_pct_native::PoseSearch {
                    start_yaw: start_pose.yaw,
                    goal_yaw: if options.requires_orientation() { goal_yaw } else { f64::NAN },
                    position_tolerance: options.position_tolerance_m,
                    yaw_tolerance: options.yaw_tolerance_rad,
                    lateral, reverse,
                }),
            };
            cached.planner().plan_progressive_constrained(planned_start, goal, cancelled, constraints)
                .map_err(|error| if needs_support && !error.contains("取消") { UNOBSERVED_EXIT.into() } else { error })?
        } else {
            match cancelled {
                Some(flag) => cached.planner().plan_cancellable(start, goal, flag)?,
                None => cached.planner().plan(start, goal)?,
            }
        };
        tracing::debug!(
            elapsed_ms = route.elapsed_ms,
            expanded = route.expanded,
            points = route.path.len(),
            "PCT原生全局搜索完成"
        );
        let mut path = route.path;
        if route.headings.is_none() && route.kind == RouteKind::Complete {
            if let Some(last) = path.last_mut() {
                *last = goal_bound_endpoint(*last, goal.0, resolution);
            }
        }
        let mut poses: Vec<BodyPose> = path
            .iter()
            .enumerate()
            .map(|(index, &point)| {
                let yaw = route.headings.as_ref().map_or_else(|| {
                    let next = path.get(index + 1).copied().unwrap_or(point);
                    (next[1] - point[1]).atan2(next[0] - point[0])
                }, |headings| headings[index]);
                (point, [0.0, 0.0, (yaw * 0.5).sin(), (yaw * 0.5).cos()])
            })
            .collect();
        let snapped = poses[0].0;
        if needs_support && !supports_start_connection(map, start.0, start_pose.yaw, snapped, offset) {
            return Err(UNOBSERVED_EXIT.into());
        }
        if (planned_start != start || needs_support) && snapped[..2] != start.0[..2] {
            poses.insert(0, start);
        } else {
            poses[0] = start;
        }
        if route.headings.is_none() && route.kind == RouteKind::Complete && options.requires_orientation() {
            if let Some(last) = poses.last_mut() {
                last.1 = goal.1;
            }
        }
        Ok(SurfaceRoute {
            poses,
            kind: route.kind,
            resolution: resolution,
        })
    }
}

/// 业务目标落在PCT端点所在地面格内（含格边与格角）时，末点XY取业务目标，高度保留PCT由实测地面
/// 推出的机体高度；目标在格外时端点不变，不在缺测处补路。端点格号与原生内核相同，用内核同一个
/// 格边长（由f32体素尺寸换算的值）按`floor(坐标/格边长)`计算。原生`snap_endpoint`遇到等距候选时
/// 保留先遍历到的索引较小的格，格角或格边上的目标会绑定到该格，而`floor`把边界坐标归入索引较大的格，
/// 因此按闭区间判断目标是否在端点格内。
fn distance_sq(a: [f64; 3], b: [f64; 3]) -> f64 {
    (0..3).map(|i| (a[i] - b[i]).powi(2)).sum()
}

fn goal_bound_endpoint(endpoint: [f64; 3], goal: [f64; 3], resolution: f64) -> [f64; 3] {
    let inside = (0..2).all(|axis| {
        let cell = (endpoint[axis] / resolution).floor();
        goal[axis] >= cell * resolution && goal[axis] <= (cell + 1.0) * resolution
    });
    if inside { [goal[0], goal[1], endpoint[2]] } else { endpoint }
}

/// 复用现有探索计算任务的取消信号，原生搜索逐次展开读取。
pub fn with_owner_cancellation<T>(flag: Arc<AtomicBool>, operation: impl FnOnce() -> T) -> T {
    nuwax_nav_pct_native::with_planning_cancellation(flag, operation)
}

#[derive(Debug)]
pub struct ReferencePlanningFailure(pub String);
impl ReferencePlanningFailure {
    pub fn is_inconclusive(&self) -> bool { self.0.contains("取消") }
}
impl std::fmt::Display for ReferencePlanningFailure {
    fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result { formatter.write_str(&self.0) }
}
impl std::error::Error for ReferencePlanningFailure {}

pub fn plan_reference_typed(map: &SurfaceSnapshot, planner: &PctPlanner,
    start: BodyPose, goal: BodyPose, options: GoalOptions, offset: f64, boundary: &[[f64; 2]],
    cancelled: Option<&AtomicBool>) -> Result<Vec<BodyPose>, ReferencePlanningFailure> {
    planner.route(map, start, goal, options, boundary, offset, cancelled).map_err(ReferencePlanningFailure)
}

pub fn plan_reference_cancellable(map: &SurfaceSnapshot, planner: &PctPlanner,
    start: BodyPose, goal: BodyPose, options: GoalOptions, offset: f64, boundary: &[[f64; 2]],
    cancelled: Option<&AtomicBool>) -> Result<Vec<BodyPose>, String> {
    plan_reference_typed(map, planner, start, goal, options, offset, boundary, cancelled).map_err(|error| error.to_string())
}

pub fn plan(map: &SurfaceSnapshot, start: BodyPose, goal: BodyPose,
    options: GoalOptions, offset: f64, boundary: &[[f64; 2]]) -> Result<Vec<BodyPose>, String> {
    plan_reference_cancellable(map, &PctPlanner::default(), start, goal, options, offset, boundary, None)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn changed_measured_height_refreshes_cached_native_reference_inside_same_voxel() {
        let config = crate::surface_config::SurfaceNavigationConfig::new("map".into(), nuwax_nav_types_messages::RobotGeometry { self_collision: None, footprint_xy_m: vec![[ -(0.3)/2., -(0.3)/2.], [(0.3)/2., -(0.3)/2.], [(0.3)/2., (0.3)/2.], [-(0.3)/2., (0.3)/2.]], z_min_m: -(0.4), z_max_m: (0.6)-(0.4), source: "测试外形".into() }, 0.1, 0.15, 18.0, 0.2, 0.15).unwrap();
        let points = |height| (-20..60).flat_map(|x| (-20..20).map(move |y|
            ((x as f32+0.5)*0.05,(y as f32+0.5)*0.05,height))).collect::<Vec<_>>();
        let mut builder = nuwax_nav_mls_planner::SurfaceMapBuilder::new(config.geometry);
        let first = builder.build(&points(0.01),0.05).unwrap().snapshot;
        let planner = PctPlanner::default();
        let start = ([0.0,0.0,0.41],[0.0,0.0,0.0,1.0]);
        let goal = ([1.0,0.0,0.41],start.1);
        let route = planner.route(&first,start,goal,GoalOptions::default(),&[],0.4,None).unwrap();
        let changed = builder.build(&points(0.02),0.05).unwrap().snapshot;
        assert!(!first.same_body_query_view(&changed));
        let refreshed = planner.route(&changed,start,goal,GoalOptions::default(),&[],0.4,None).unwrap();
        assert!(route.iter().skip(1).all(|pose|(pose.0[2]-0.41).abs()<1e-6));
        assert!(refreshed.iter().skip(1).all(|pose|(pose.0[2]-0.42).abs()<1e-6));
    }

    #[test]
    fn route_keeps_the_actual_clipped_start_then_uses_an_inside_supported_anchor() {
        let geometry = nuwax_nav_types_messages::RobotGeometry {
            self_collision: None, source: "测试外形".into(), z_min_m: -0.4, z_max_m: 0.2,
            footprint_xy_m: vec![[-0.2, -0.15], [0.2, -0.15], [0.2, 0.15], [-0.2, 0.15]],
        };
        let config = crate::surface_config::SurfaceNavigationConfig::new(
            "map".into(), geometry, 0.05, 0.15, 18., 0.2, 0.15,
        ).unwrap();
        let points = (-20..60).flat_map(|x| (-20..20).map(move |y|
            ((x as f32 + 0.5) * 0.05, (y as f32 + 0.5) * 0.05, 0.01)
        )).collect::<Vec<_>>();
        let map = nuwax_nav_mls_planner::SurfaceMapBuilder::configured(
            config.geometry, Some(config.body_envelope.clone()),
        ).build(&points, 0.05).unwrap().snapshot;
        let polygon = [[0., -0.8], [2.5, -0.8], [2.5, 0.8], [0., 0.8]];
        let start = ([0.11, 0., 0.41], [0., 0., 0., 1.]);
        let goal = ([1.55, 0., 0.41], start.1);
        let planner = PctPlanner::default();
        let route = planner.route_progressive(&map, start, goal, GoalOptions::default(),
            &polygon, 0.4, None).unwrap();
        assert_eq!(route.kind, RouteKind::Complete);
        assert_eq!(route.poses[0], start);
        let body = TaskBoundary::new(&polygon, &config.body_envelope.footprint_xy_m);
        assert!(body.penetration(PlanarPose { x: start.0[0], y: 0., yaw: 0. }) > 0.);
        let anchor = route.poses[1].0;
        assert_eq!(body.penetration(PlanarPose { x: anchor[0], y: anchor[1], yaw: 0. }), 0.);
        let outside = ([-0.05, 0., 0.41], start.1);
        assert!(planner.route_progressive(&map, outside, goal, GoalOptions::default(),
            &polygon, 0.4, None).is_err());
    }

    #[test]
    fn route_end_takes_goal_xy_only_inside_the_bound_ground_cell() {
        // 0.1米格的实测平地覆盖x∈[-1,3)、y∈[-1,1)。
        let config = crate::surface_config::SurfaceNavigationConfig::new("map".into(), nuwax_nav_types_messages::RobotGeometry { self_collision: None, footprint_xy_m: vec![[ -(0.3)/2., -(0.3)/2.], [(0.3)/2., -(0.3)/2.], [(0.3)/2., (0.3)/2.], [-(0.3)/2., (0.3)/2.]], z_min_m: -(0.4), z_max_m: (0.6)-(0.4), source: "测试外形".into() }, 0.1, 0.15, 18.0, 0.2, 0.15).unwrap();
        let points = (-20..60).flat_map(|x| (-20..20).map(move |y|
            ((x as f32+0.5)*0.05,(y as f32+0.5)*0.05,0.01))).collect::<Vec<_>>();
        let map = nuwax_nav_mls_planner::SurfaceMapBuilder::new(config.geometry).build(&points,0.05).unwrap().snapshot;
        let planner = PctPlanner::default();
        let start = ([0.0,0.0,0.41],[0.0,0.0,0.0,1.0]);
        // 格角目标与四格中心等距，内核绑定其中一格的中心；目标仍在该格边界上，末点取目标XY。
        let corner = planner.route(&map,start,([1.2,0.0,0.41],start.1),GoalOptions::default(),&[],0.4,None).unwrap();
        let end = corner.last().unwrap().0;
        assert_eq!([end[0],end[1]],[1.2,0.0]);
        assert!((end[2]-0.41).abs()<1e-6,"末点高度来自实测地面：{end:?}");
        // 目标在实测地面外，内核绑定到最近的边缘格；目标不在该格内，末点保持格中心，不补路。
        let outside = planner.route(&map,start,([3.2,0.0,0.41],start.1),GoalOptions::default(),&[],0.4,None).unwrap();
        let end = outside.last().unwrap().0;
        assert!((end[0]-2.95).abs()<1e-6 && end[1]!=0.0,"末点应为边缘格中心：{end:?}");
        assert!((end[2]-0.41).abs()<1e-6);
    }
}
