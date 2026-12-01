//! 三维导航生产拥有方：共享地图，交付PCT全局参考，并由Scan近场持续执行。

#[path="surface_recent_source.rs"]
mod recent_source;
pub(super) use recent_source::RecentSourceState;

use nuwax_nav_mls_planner::SurfaceSnapshot;
use nuwax_nav_runtime::replan_feedback::{
    ActualExecutionContext, SurfaceReplanFeedback, SurfaceReplanInput, SuccessfulReplanMemo,
};
use crate::surface_map::{SurfaceMapCache as SurfaceGeometryCache, SurfaceGeometryChanges};
use nuwax_nav_types_messages::Path3D;

use super::*;
use crate::surface_config::SurfaceNavigationConfig;

/// 保留地图来源和接收时刻用于诊断，地图接纳按会话号与修订排序。
#[derive(Clone)]
pub(super) struct PreparedSurfaceMap {
    pub(super) authority: GuardedMapAuthority,
    pub(super) source_timestamp_ns: i64,
    pub(super) received_at: Instant,
    pub(super) awaiting_build: bool,
    pub(super) snapshot: Result<Arc<SurfaceSnapshot>, String>,
    pub(super) change_basis: Option<Arc<SurfaceSnapshot>>,
    pub(super) geometry_changes: Arc<SurfaceGeometryChanges>,
}

#[derive(Clone)]
struct SurfaceMapHub {
    body_reference_frame_id: Arc<str>,
    latest: Arc<Mutex<Option<PreparedSurfaceMap>>>,
    events: tokio::sync::broadcast::Sender<PreparedSurfaceMap>,
    planning: tokio::sync::watch::Sender<Option<(String,GoalKey,String,bool,bool)>>,
    // Same in-process scheduler owner; no new wire fields or inferred ground.
    execution_feedback: tokio::sync::watch::Sender<Option<SurfaceReplanFeedback>>,
}

impl SurfaceMapHub {
    fn new(body_reference_frame_id: Arc<str>) -> Self {
        Self {
            body_reference_frame_id,
            latest: Arc::new(Mutex::new(None)),
            events: tokio::sync::broadcast::channel(32).0,
            planning: tokio::sync::watch::channel(None).0,
            execution_feedback: tokio::sync::watch::channel(None).0,
        }
    }

    fn publish(&self, update: PreparedSurfaceMap) {
        let mut latest = self
            .latest
            .lock()
            .unwrap_or_else(|error| error.into_inner());
        *latest = Some(update.clone());
        let _ = self.events.send(update);
    }

    fn stream(&self) -> Pin<Box<dyn Stream<Item = TransportResult<GuardedMapFrame>> + Send>> {
        let latest = self
            .latest
            .lock()
            .unwrap_or_else(|error| error.into_inner());
        let receiver = self.events.subscribe();
        let initial = latest.clone();
        drop(latest);
        Box::pin(futures::stream::unfold(
            (self.latest.clone(), receiver, initial),
            |(latest, mut receiver, initial)| async move {
                if let Some(update) = initial {
                    return Some((Ok(GuardedMapFrame::Surface(update)), (latest, receiver, None)));
                }
                let update = match receiver.recv().await {
                    Ok(update) => update,
                    Err(tokio::sync::broadcast::error::RecvError::Closed) => return None,
                    Err(tokio::sync::broadcast::error::RecvError::Lagged(count)) => {
                        // 与发布顺序共用最新值锁，当前快照与下一条事件之间不会漏掉更新。
                        let current = latest.lock().unwrap_or_else(|error| error.into_inner());
                        receiver = receiver.resubscribe();
                        let mut update = current.clone().expect("广播滞后前必有已发布的表面状态");
                        drop(current);
                        update.change_basis = None;
                        update.geometry_changes = Arc::new(SurfaceGeometryChanges::Unknown);
                        tracing::warn!(missed_events = count, revision = update.authority.revision,
                            "三维地图消费滞后，已重新读取完整表面状态");
                        update
                    }
                };
                Some((Ok(GuardedMapFrame::Surface(update)), (latest, receiver, None)))
            },
        ))
    }
}

/// 每个导航组合捕获一次配置并拥有私有共享通道。
pub(crate) fn start_surface_tasks(
    topics: &crate::topics::NavigationTopics,
    body: Arc<str>,
    lio_motion: Option<crate::map_pose::LioMotionReceiver>,
) -> NavStackResult<Vec<TaskThread>> {
    let config = SurfaceNavigationConfig::from_runtime()?;
    let hub = SurfaceMapHub::new(body);
    let planner = topics.planner(crate::ProductionPipeline::Lio3D);
    let scheduler = topics.scheduler(crate::ProductionPipeline::Lio3D);
    let planner_hub = hub.clone();
    let planner_config = config.clone();
    let mut tasks = vec![spawn_task("surface-planner", Box::new(move |shutdown, ready| {
        Box::pin(run_surface_planner(planner, planner_hub, planner_config, shutdown, ready))
    }))?];
    tasks.push(spawn_task("surface-nav-scheduler", Box::new(move |shutdown, ready| {
        Box::pin(run_surface_scheduler(scheduler, hub, config, lio_motion, shutdown, ready))
    }))?);
    Ok(tasks)
}

async fn run_surface_scheduler(
    node: TaskChannels,
    hub: SurfaceMapHub,
    config: SurfaceNavigationConfig,
    lio_motion: Option<crate::map_pose::LioMotionReceiver>,
    shutdown: oneshot::Receiver<()>,
    ready: ReadySender,
) -> NavStackResult<()> {
    let transport = lcm_transport()?;
    let socket = nuwax_nav_runtime::motion_guard_socket_path();
    let scheduler_config = nuwax_nav_runtime::SchedulerConfig::default();
    run_surface_scheduler_with_transport(node, hub, transport, shutdown, ready, config.follower.max_observation_age_sec.map(Duration::from_secs_f64), lio_motion, async move {
        nuwax_nav_runtime::spawn_production_surface_scheduler(
            socket,
            scheduler_config,
            config.follower,
        )
        .await
    })
    .await
}

/// 先建立输入，再创建受管调度任务；联验仅替换显式运动端，复用同一生产接线。
async fn run_surface_scheduler_with_transport<F>(
    node: TaskChannels,
    hub: SurfaceMapHub,
    transport: LcmTransport,
    shutdown: oneshot::Receiver<()>,
    ready: ReadySender,
    recent_source_max_age: Option<Duration>,
    lio_motion: Option<crate::map_pose::LioMotionReceiver>,
    create_scheduler: F,
) -> NavStackResult<()>
where
    F: Future<
            Output = Result<
                (
                    nuwax_nav_runtime::NavSchedulerHandle,
                    tokio::task::JoinHandle<Result<(), nuwax_nav_runtime::RuntimeError>>,
                ),
                nuwax_nav_runtime::RuntimeError,
            >,
        > + Send,
{
    let source_max_age = configured_pose_source_max_age()?;
    let recent = typed_stream(&transport, nuwax_codec::lcm::recent_cloud::DEFAULT_TOPIC,
        nuwax_codec::lcm::recent_cloud::TYPE_NAME).await?;
    let maps=Box::pin(futures::stream::select(hub.stream(),recent.map(|frame|
        frame.map(GuardedMapFrame::RecentCloud))));
    let goals = typed_stream(&transport, &node.inputs[0], "nuwax_msgs.NavigationGoal").await?;
    let poses = typed_stream(&transport, &node.inputs[1], "geometry_msgs.PoseStamped").await?;
    let paths = typed_stream(&transport, &node.inputs[2], "nuwax_msgs.PathEnvelope").await?;
    let cancels = typed_stream(&transport, &node.inputs[4], "nuwax_msgs.CancelNavigation").await?;
    let (scheduler, task) = create_scheduler
        .await
        .map_err(|error| module_error("surface scheduler connect", error))?;
    let status = scheduler.subscribe_status();
    let mut feedback_status = status.clone();
    // A restarted owner cannot inherit the old owner's sticky refusal.
    hub.execution_feedback.send_replace(None);
    let feedback_loop = async {
        loop {
            let update = feedback_status.borrow_and_update().surface_replan_feedback.clone();
            let changed={let current=hub.execution_feedback.borrow(); *current!=update};
            if changed {hub.execution_feedback.send_replace(update);}
            feedback_status.changed().await.map_err(|error|module_error("execution feedback",error))?;
        }
        #[allow(unreachable_code)] Ok::<(),NavStackError>(())
    };
    let mut planning=hub.planning.subscribe();
    let diagnostic_loop=async {
        loop {
            planning.changed().await.map_err(|error|module_error("planning diagnostics",error))?;
            let update=planning.borrow_and_update().clone();
            if let Some((id,hash,message,failed,no_feasible_path))=update {
                if failed { scheduler.report_planning_failure(id,hash,message).await }
                else { scheduler.report_planning_diagnostic(id,hash,message,no_feasible_path).await }
                    .map_err(|error|module_error("planning diagnostics",error))?;
            }
        }
        #[allow(unreachable_code)] Ok::<(),NavStackError>(())
    };
    signal_ready(ready)?;
    let execution_loop = run_guarded_nav_loop(&node, &transport, &scheduler, shutdown, goals, poses, paths, maps, cancels, status, Some(source_max_age), false, &hub.body_reference_frame_id, recent_source_max_age, lio_motion);
    let loop_future=async {tokio::select! {
        result=execution_loop=>result,
        result=diagnostic_loop=>result,
        result=feedback_loop=>result,
    }};
    let task_future = async move {
        task.await
            .map_err(|error| module_error("surface scheduler join", error))?
            .map_err(|error| module_error("surface scheduler task", error))
    };
    let outcome = coordinate_guarded_scheduler(loop_future, task_future, || async {
        scheduler
            .shutdown()
            .await
            .map_err(|error| module_error("surface scheduler shutdown", error))
    })
    .await;
    hub.execution_feedback.send_replace(None);
    outcome
}

#[derive(Default)]
struct SurfaceMapOrder {
    current: Option<(String, i64)>,
    mask: Option<schema::OccupancyGrid>,
}

#[derive(Debug, PartialEq, Eq)]
enum MapIngress {
    Clear,
    Replace,
    Update,
    Ignore,
}

impl SurfaceMapOrder {
    fn observe(&mut self, message: &schema::NavigationMap3D) -> MapIngress {
        if message.cleared {
            self.current = None;
            self.mask = None;
            return MapIngress::Clear;
        }
        let ingress = match &self.current {
            Some((session, _)) if *session != message.session_id => MapIngress::Replace,
            Some((_, revision)) if message.revision <= *revision => return MapIngress::Ignore,
            _ => MapIngress::Update,
        };
        if ingress == MapIngress::Replace { self.mask = None; }
        self.current = Some((message.session_id.clone(), message.revision));
        ingress
    }
    /// 仅沿用本进程、本会话最近收到的掩码；尚未收到时等待后续完整携带包。
    fn retain_mask(&mut self, message: &mut schema::NavigationMap3D) -> bool {
        if let Some(mask) = &message.virtual_obstacles { self.mask = Some(mask.clone()); }
        else { message.virtual_obstacles = self.mask.clone(); }
        message.virtual_obstacles.is_some()
    }

}

fn map_authority(map: &schema::NavigationMap3D) -> GuardedMapAuthority {
    GuardedMapAuthority {
        session_id: map.session_id.clone(),
        revision: map.revision,
        frame_id: map.frame_id.clone(),
    }
}


fn prepare_surface_map(
    message: impl Into<Arc<schema::NavigationMap3D>>,
    received_at: Instant,
    config: &SurfaceNavigationConfig,
    cache: &mut SurfaceGeometryCache,
) -> PreparedSurfaceMap {
    let message = message.into();
    let authority = map_authority(&message);
    let source_timestamp_ns = message.source_timestamp_ns;
    let snapshot = if message.cleared {
        cache.reset();
        Err("surface map cleared by mapping owner".into())
    } else if message.frame_id != config.geometry.world_frame {
        Err("surface map frame differs from configured map frame".into())
    } else {
        cache.build_with_changes(&message)
    };
    let (snapshot, awaiting_build, change_basis, geometry_changes) = match snapshot {
        Ok(update) => (
            Ok(update.snapshot),
            false,
            update.change_basis,
            update.changes,
        ),
        Err(error) => {
            let awaiting = !message.cleared;
            (
                Err(error.to_string()),
                awaiting,
                None,
                Arc::new(SurfaceGeometryChanges::Unknown),
            )
        }
    };
    PreparedSurfaceMap {
        authority,
        source_timestamp_ns,
        received_at,
        awaiting_build,
        snapshot,
        change_basis,
        geometry_changes,
    }
}

#[derive(Clone)]
struct SurfacePlan { path: Path3D, kind: nuwax_nav_runtime::RouteKind, resolution: f64 }
impl SurfacePlan {
    #[cfg(test)] fn complete(path: Path3D) -> Self { Self {path,kind:nuwax_nav_runtime::RouteKind::Complete,resolution:0.1} }
}

#[cfg(test)]
fn body_path(surface: &SurfaceSnapshot, start: &PoseStamped, goal: &schema::NavigationGoal,
    config: &SurfaceNavigationConfig) -> NavStackResult<Path3D> {
    let p = start.pose.position;
    let q = start.pose.orientation;
    let boundary: Vec<_> = goal.boundary_points.iter().map(|point| [point[0], point[1]]).collect();
    let route = config.planner.route(surface, ([p.x, p.y, p.z], [q.x, q.y, q.z, q.w]),
        (goal.goal.pose.position, goal.goal.pose.orientation_xyzw), goal.options(), &boundary,
        config.follower.body_to_support_z_m, config.planning_cancelled.as_deref())
        .map_err(NavStackError::Planning)?;
    Ok(Path3D { poses: route.into_iter().map(|(point, orientation)| PoseStamped {
        frame_id: start.frame_id.clone(), stamp: start.stamp,
        pose: Pose3 { position: Point3::new(point[0], point[1], point[2]),
            orientation: Quaternion {x:orientation[0],y:orientation[1],z:orientation[2],w:orientation[3]} },
    }).collect() })
}

fn body_path_progressive(surface: &SurfaceSnapshot, start: &PoseStamped, goal: &schema::NavigationGoal,
    config: &SurfaceNavigationConfig, rejected_transition: Option<&[[f64; 3]; 2]>) -> NavStackResult<SurfacePlan> {
    let p = start.pose.position;
    let q = start.pose.orientation;
    let boundary: Vec<_> = goal.boundary_points.iter().map(|point| [point[0], point[1]]).collect();
    let movement = config.follower.planned_translation(surface, goal.options());
    let route = config.planner.route_progressive_avoiding(surface, ([p.x, p.y, p.z], [q.x, q.y, q.z, q.w]),
        (goal.goal.pose.position, goal.goal.pose.orientation_xyzw), goal.options(), &boundary,
        config.follower.body_to_support_z_m, config.planning_cancelled.as_deref(), rejected_transition, movement)
        .map_err(NavStackError::Planning)?;
    Ok(SurfacePlan { kind: route.kind, resolution: route.resolution, path: Path3D { poses: route.poses.into_iter().map(|(point, orientation)| PoseStamped {
        frame_id: start.frame_id.clone(), stamp: start.stamp,
        pose: Pose3 { position: Point3::new(point[0], point[1], point[2]),
            orientation: Quaternion {x:orientation[0],y:orientation[1],z:orientation[2],w:orientation[3]} },
    }).collect() } })
}

/// 全局规划起点按统一外形站立；缺测时保留原始位姿交给端点绑定。
fn place_surface_start(surface: &SurfaceSnapshot, pose: &PoseStamped, body: &nuwax_nav_mls_planner::SurfaceBodyEnvelope) -> PoseStamped {
    let mut start = pose.clone();
    if let Some(ground) = surface.ground_below(&body.footprint_xy_m,
        [pose.pose.position.x, pose.pose.position.y, pose.pose.position.z], pose.pose.orientation.yaw()) {
        start.pose.position.z = ground + body.body_to_support_z_m;
    }
    start
}

fn surface_replan_input(surface: &Arc<SurfaceSnapshot>, start: &PoseStamped,
    goal: &schema::NavigationGoal, config: &SurfaceNavigationConfig,
    feedback: Option<&SurfaceReplanFeedback>) -> NavStackResult<SurfaceReplanInput> {
    let matching = feedback.filter(|feedback| (feedback.path_identity.session_id == goal.session_id && feedback.path_identity.goal_key == goal.goal_key()));
    Ok(SurfaceReplanInput {
        source: Arc::clone(surface), start: start.clone(),
        goal: nuwax_nav_runtime::ExecutionGoal::Body(pose_from_schema(&goal.goal)?),
        options: goal.options(),
        boundary: Arc::new(goal.boundary_points.iter().map(|point| [point[0],point[1]]).collect()),
        actual: matching.and_then(|feedback| feedback.current_context.clone()),
        offset: config.follower.body_to_support_z_m,
        rejected_transition: matching.and_then(|feedback| {
            let rejected = feedback.rejected_context.as_ref()?;
            let current = feedback.current_context.as_ref()?;
            (feedback.zero_sent_rejection && rejected.source.same_body_query_view(&current.source)
                && nuwax_nav_runtime::native_map::same_source_geometry(surface, &current.source))
                    .then_some(feedback.rejected_transition).flatten()
        }),
    })
}

// Keep the actual refusing observation attached to its original path key.
// The shared memo, not either adapter, compares it with the current input.
fn surface_replan_rejection<'a>(
    feedback: Option<&'a SurfaceReplanFeedback>, goal: &schema::NavigationGoal,
) -> Option<(&'a nuwax_nav_runtime::PathExecutionIdentity, &'a ActualExecutionContext)> {
    feedback.filter(|feedback| feedback.zero_sent_rejection
        && (feedback.path_identity.session_id == goal.session_id && feedback.path_identity.goal_key == goal.goal_key()))
        .and_then(|feedback| feedback.rejected_context.as_deref()
            .map(|rejected| (feedback.path_identity.as_ref(), rejected)))
}

/// 原局部拒绝与后续全局进度分开记录；另一目标不能继承该原因。
fn surface_planning_diagnostic(feedback: Option<&SurfaceReplanFeedback>,
    goal: &schema::NavigationGoal, progress: &str) -> String {
    match feedback.filter(|feedback| feedback.zero_sent_rejection
        && feedback.path_identity.session_id == goal.session_id
        && feedback.path_identity.goal_key == goal.goal_key()) {
        Some(feedback) => format!("局部执行拒绝，零速请求已接受：{}；{progress}；连续等待仍受原期限约束",
            feedback.rejection_reason.as_deref().unwrap_or("局部规划要求更新路径")),
        None => progress.into(),
    }
}

fn published_surface_identity(goal: &schema::NavigationGoal, generation: i64, revision: i64)
    -> nuwax_nav_runtime::PathExecutionIdentity {
    let mut identity=guarded_goal_execution_identity(goal);
    identity.planner_runtime_generation=generation;
    identity.path_revision=revision as u64;
    identity
}

async fn publish_surface_path(
    transport: &LcmTransport,
    channel: &str,
    goal: &schema::NavigationGoal,
    generation: i64,
    revision: i64,
    path: &Path3D,
    kind: nuwax_nav_runtime::RouteKind,
) -> NavStackResult<()> {
    let stamp = current_unix_timestamp_ns()?;
    let header = schema_header(
        Timestamp::from_unix(stamp / 1_000_000_000, (stamp % 1_000_000_000) as u32),
        goal.goal.header.frame_id.as_str(),
    )?;
    let poses = path
        .poses
        .iter()
        .map(|pose| {
            let mut pose = schema_pose(pose)?;
            pose.header = header.clone();
            Ok(pose)
        })
        .collect::<NavStackResult<Vec<_>>>()?;
    let mut envelope = build_versioned_path_from_schema(
        goal,
        generation,
        revision,
        stamp,
        schema::Path { header, poses },
    )?;
    envelope.route_kind = if kind == nuwax_nav_runtime::RouteKind::Approach {1} else {0};
    let body = schema::encode_path_envelope_body(&envelope)
        .map_err(|error| module_error("surface path encoding", error))?;
    publish_body(transport, channel, "nuwax_msgs.PathEnvelope", body).await
}

async fn run_surface_planner(
    node: TaskChannels,
    hub: SurfaceMapHub,
    config: SurfaceNavigationConfig,
    shutdown: oneshot::Receiver<()>,
    ready: ReadySender,
) -> NavStackResult<()> {
    let transport = lcm_transport()?;
    run_surface_planner_with_transport(node, hub, config, transport, shutdown, ready).await
}

fn state_matches_goal(state: &schema::NavigationStatus, goal: &schema::NavigationGoal) -> bool {
    state.session_id == goal.session_id
}

struct ApproachProgress { endpoint: Point3, best_distance: f64, stagnant: u32 }

fn approach_failure(point: Point3,target:Point3,attempts:u32)->String {
    format!("PCT无法继续逼近：最近可达点=({:.3}, {:.3}, {:.3})，距目标三维距离={:.3}米，无进展重规划{}次；缺少连续已观测且满足机体约束的地面",point.x,point.y,point.z,point.distance(target),attempts)
}

fn approach_map_relevant(changes:&SurfaceGeometryChanges,start:Point3,end:Point3,goal:[f64;3])->bool {
    let hits=|column:[i32;2],size:f32| {
        let xy=column.map(|c|(f64::from(c)+0.5)*f64::from(size));
        (0..2).all(|axis| {
            let a=[start.x,start.y][axis];let b=[end.x,end.y][axis];
            xy[axis]>=a.min(b).min(goal[axis])-1.0 && xy[axis]<=a.max(b).max(goal[axis])+1.0
        })
    };
    match changes {
        SurfaceGeometryChanges::Empty=>false,
        SurfaceGeometryChanges::Unknown=>true,
        SurfaceGeometryChanges::Columns {fine_size,fine,planner_size,coarse} =>
            fine.iter().any(|&c|hits(c,*fine_size)) || coarse.iter().any(|&c|hits(c,*planner_size)),
    }
}

struct SurfaceJobTicket {
    epoch: u64,
    session_id: String,
    cancelled: Arc<std::sync::atomic::AtomicBool>,
    source: Arc<SurfaceSnapshot>,
    /// 同域几何更新能否退休这次搜索；上一次搜索已被新几何退休时，本次必须算完。
    retire_on_geometry: bool,
}

/// 联验可注入真实但隔离的LCM连接，生产包装仍执行同一循环。
type SurfacePathComputer = Arc<dyn Fn(&SurfaceSnapshot, &PoseStamped, &schema::NavigationGoal,
    &SurfaceNavigationConfig, Option<&[[f64; 3]; 2]>) -> NavStackResult<SurfacePlan> + Send + Sync>;
type SurfaceMapComputer = Arc<dyn Fn(Arc<schema::NavigationMap3D>, Instant,
    &SurfaceNavigationConfig, &mut SurfaceGeometryCache) -> PreparedSurfaceMap + Send + Sync>;

async fn run_surface_planner_with_transport(
    node: TaskChannels,
    hub: SurfaceMapHub,
    config: SurfaceNavigationConfig,
    transport: LcmTransport,
    shutdown: oneshot::Receiver<()>,
    ready: ReadySender,
) -> NavStackResult<()> {
    run_surface_planner_with_computer(node,hub,config,transport,shutdown,ready,Arc::new(body_path_progressive),Arc::new(prepare_surface_map)).await
}

async fn run_surface_planner_with_computer(
    node: TaskChannels,
    hub: SurfaceMapHub,
    config: SurfaceNavigationConfig,
    transport: LcmTransport,
    mut shutdown: oneshot::Receiver<()>,
    ready: ReadySender,
    computer: SurfacePathComputer,
    map_computer: SurfaceMapComputer,
) -> NavStackResult<()> {
    let mut maps = typed_stream(&transport, &node.inputs[0], "nuwax_msgs.NavigationMap3D").await?;
    let mut poses = typed_stream(&transport, &node.inputs[1], "geometry_msgs.PoseStamped").await?;
    let mut goals = typed_stream(&transport, &node.inputs[2], "nuwax_msgs.NavigationGoal").await?;
    let mut cancels =
        typed_stream(&transport, &node.inputs[3], "nuwax_msgs.CancelNavigation").await?;
    let mut states =
        typed_stream(&transport, &node.inputs[4], "nuwax_msgs.NavigationStatus").await?;
    let mut feedback_events = hub.execution_feedback.subscribe();
    let mut execution_feedback = feedback_events.borrow_and_update().clone();
    let mut successful = SuccessfulReplanMemo::default();
    let mut failed_input: Option<SurfaceReplanInput> = None;
    let mut order = SurfaceMapOrder::default();
    let mut cache = Arc::new(std::sync::Mutex::new(SurfaceGeometryCache::configured(&config)));
    let mut computations = tokio::task::JoinSet::new();
    let mut path_computations = tokio::task::JoinSet::new();
    let mut path_cancellation: Option<SurfaceJobTicket> = None;
    // 建图期间几何持续更新；搜索比更新间隔慢时，逐次退休会让同一目标永远等不到结果。
    let mut geometry_retired = false;
    let mut approach: Option<ApproachProgress> = None;
    let mut approach_failure_pending=false;
    let mut pending_map: Option<(Arc<schema::NavigationMap3D>, Instant, u64)> = None;
    let mut map_retry_after = Instant::now();
    let mut map_epoch = 0_u64;
    let mut latest_map: Option<PreparedSurfaceMap> = None;
    let mut pose: Option<PoseStamped> = None;
    let mut goal: Option<schema::NavigationGoal> = None;
    let generation = saturating_i64(runtime_generation());
    let mut path_revision = 0_i64;
    let mut last_path: Option<Path3D> = None;
    let mut retry_after = nuwax_nav_types_messages::clock::Instant::now();
    let mut needs_plan = false;
    let mut execution_admitted = false;
    let mut diagnostics = InputDiagnosticLimiter::default();
    let mut ticker = tokio::time::interval(Duration::from_millis(10));
    ticker.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Skip);
    signal_ready(ready)?;
    let terminal: NavStackResult<()> = async {
    loop {
        for ticket in path_cancellation.iter() {
            if ticket.epoch != map_epoch || !execution_admitted
                || goal.as_ref().is_none_or(|active|active.session_id != ticket.session_id) {
                ticket.cancelled.store(true, std::sync::atomic::Ordering::Relaxed);
            }
        }
        if computations.is_empty() && Instant::now() >= map_retry_after {
            if let Some((message, received_at, epoch)) = pending_map.take() {
                let cache = Arc::clone(&cache);
                let config = config.clone();
                let map_computer = Arc::clone(&map_computer);
                computations.spawn(async move {
                    let retry_message = Arc::clone(&message);
                    let computed = tokio::task::spawn_blocking(move || {
                        let mut cache = cache.lock().map_err(|_| "表面计算缓存锁失效".to_string())?;
                        Ok::<_, String>(map_computer(message, received_at, &config, &mut cache))
                    }).await.map_err(|e| e.to_string()).and_then(|v| v);
                    (epoch, retry_message, received_at, computed)
                });
            }
        }
        tokio::select! {
            _ = &mut shutdown => break,
            frame = cancels.next() => {
                let frame = required_frame(frame, "surface planner cancellation")?;
                let cancel = match schema::decode_cancel_navigation_body(&frame.payload) {
                    Ok(cancel) => cancel,
                    Err(error) => { diagnostics.reject("surface cancel", &error.to_string()); continue; }
                };
                if goal.as_ref().is_some_and(|active| validate_cancel_goal_correlation(&cancel, active).is_ok()) {
                    successful.clear();
                    approach = None;
                    failed_input = None;
                    last_path = None; needs_plan = false; execution_admitted = false;
                }
            }
            frame = states.next() => {
                let frame = required_frame(frame, "surface execution state")?;
                let state = match schema::decode_navigation_status_body(&frame.payload) {
                    Ok(state) => state,
                    Err(error) => { diagnostics.reject("surface state", &error.to_string()); continue; }
                };
                if !goal.as_ref().is_some_and(|active| state_matches_goal(&state, active)) { continue; }
                if matches!(state.state, 0 | 3 | 4) {
                    successful.clear();
                    last_path = None; needs_plan = false; execution_admitted = false;
                } else if matches!(state.state, 1 | 2) && state.sink_ready != 0 {
                    execution_admitted = true;
                    // 等待输入或租约也会发布规划态；已有路线时由实际跟踪拒绝反馈请求重规划。
                    if state.state == 1 && last_path.is_none() { needs_plan = true; }
                }
            }
            changed = feedback_events.changed() => {
                changed.map_err(|error| module_error("surface actual feedback",error))?;
                let update=feedback_events.borrow_and_update().clone();
                execution_feedback=update;
                if let (Some(active),Some(feedback))=(&goal,&execution_feedback) {
                    if feedback.zero_sent_rejection
                        && (feedback.path_identity.session_id == active.session_id && feedback.path_identity.goal_key == active.goal_key())
                        && feedback.path_identity.planner_runtime_generation==generation
                        && feedback.path_identity.path_revision==path_revision as u64 {
                        needs_plan=true;
                        hub.planning.send_replace(Some((active.session_id.clone(),active.goal_key(),
                            surface_planning_diagnostic(Some(feedback),active,"按一秒间隔等待全局重规划"),false,false)));
                    }
                }
            }
            computed = computations.join_next(), if !computations.is_empty() => {
                let (epoch, message, received_at, update) = computed.expect("已有表面任务").map_err(|e| NavStackError::Internal(e.to_string()))?;
                let update = update.map_err(NavStackError::Internal)?;
                if epoch != map_epoch || latest_map.as_ref().is_some_and(|old| old.authority.same_domain(&update.authority)
                    && (old.authority.revision > update.authority.revision
                        || (old.authority == update.authority && old.snapshot.is_ok()))) { continue; }
                if update.awaiting_build && update.snapshot.is_err() {
                    map_retry_after = if pending_map.is_some() { Instant::now() }
                        else { pending_map = Some((Arc::clone(&message), received_at, epoch)); Instant::now() + Duration::from_secs(1) };
                    diagnostics.reject("surface map refresh", update.snapshot.as_ref().err().expect("候选构建失败"));
                    if latest_map.as_ref().is_some_and(|old| old.authority.same_domain(&update.authority) && old.snapshot.is_ok()) {
                        continue;
                    }
                } else {
                    map_retry_after = Instant::now();
                }
                if let (Some(ticket), Ok(current)) = (&path_cancellation, &update.snapshot) {
                    if ticket.retire_on_geometry
                        && !nuwax_nav_runtime::native_map::same_source_geometry(&ticket.source, current) {
                        ticket.cancelled.store(true, std::sync::atomic::Ordering::Relaxed);
                        needs_plan = true;
                        geometry_retired = true;
                    }
                }
                if let (Some(progress),Some(active),Some(current))=(&approach,&goal,&pose) {
                    if approach_map_relevant(&update.geometry_changes,current.pose.position,progress.endpoint,active.goal.pose.position) {
                        needs_plan=true;successful.clear();
                    }
                }
                hub.publish(update.clone());
                latest_map = Some(update);
                needs_plan = goal.is_some() && (needs_plan || last_path.is_none());
            }
            computed = path_computations.join_next(), if !path_computations.is_empty() => {
                let ticket = path_cancellation.take();
                let (epoch, planned_goal, input, result): (u64, schema::NavigationGoal, SurfaceReplanInput, NavStackResult<SurfacePlan>) =
                    computed.expect("已有PCT任务").map_err(|error| module_error("PCT规划任务", error))?;
                if ticket.as_ref().is_some_and(|ticket| ticket.cancelled.load(std::sync::atomic::Ordering::Relaxed))
                    || epoch != map_epoch || !execution_admitted
                    || goal.as_ref().is_none_or(|active| active.session_id != planned_goal.session_id || active.motion_generation != planned_goal.motion_generation) {
                    continue;
                }
                geometry_retired = false;
                match result {
                    Ok(mut plan) => {
                        if plan.kind == nuwax_nav_runtime::RouteKind::Approach {
                            let last = plan.path.poses.last().expect("原生非空路线");
                            let end = last.pose.position;
                            let options = planned_goal.options();
                            if nuwax_nav_runtime::surface_follower::position_within_tolerance(
                                [end.x, end.y, end.z], planned_goal.goal.pose.position,
                                options.position_tolerance_m, &input.source)
                                && nuwax_nav_runtime::surface_follower::orientation_within_tolerance(
                                    last, &pose_from_schema(&planned_goal.goal)?, options) {
                                plan.kind = nuwax_nav_runtime::RouteKind::Complete;
                            }
                        }
                        let is_approach=plan.kind==nuwax_nav_runtime::RouteKind::Approach;
                        if is_approach {
                            let end=plan.path.poses.last().expect("原生非空路线").pose.position;
                            let target=Point3::new(planned_goal.goal.pose.position[0],planned_goal.goal.pose.position[1],planned_goal.goal.pose.position[2]);
                            // 两格避免量化抖动；0.25米使一次逼近超过普通格心偏移。
                            let threshold=0.25_f64.max(2.0*plan.resolution);
                            let state=approach.get_or_insert(ApproachProgress {endpoint:end,best_distance:f64::INFINITY,stagnant:0});
                            let improvement=state.best_distance-end.distance(target);
                            if state.best_distance.is_finite() && improvement<threshold {
                                // 0.35米内提前寻找新路；仍在执行原逼近段时不累计失败。
                                let at_end=pose.as_ref().is_some_and(|current|
                                    current.pose.position.distance(state.endpoint)<=nuwax_nav_runtime::APPROACH_NEAR_END_M);
                                let terminal = execution_feedback.as_ref().is_some_and(|feedback|
                                    feedback.path_identity.session_id == planned_goal.session_id
                                        && feedback.path_identity.goal_key == planned_goal.goal_key()
                                        && feedback.terminal_phase != nuwax_nav_runtime::TerminalPhase::Travel);
                                if at_end && !terminal {
                                    state.stagnant+=1;
                                    if state.stagnant>=3 {
                                        let reason=approach_failure(end,target,state.stagnant);
                                        hub.planning.send_replace(Some((planned_goal.session_id.clone(),planned_goal.goal_key(),reason,true,false)));
                                        needs_plan=false;approach_failure_pending=true;
                                        continue;
                                    }
                                    successful.clear();needs_plan=true;
                                } else {needs_plan=false;}
                                retry_after = nuwax_nav_types_messages::clock::Instant::now()+Duration::from_secs(1);
                                continue;
                            }
                            state.endpoint=end;state.best_distance=end.distance(target);state.stagnant=0;
                            retry_after = nuwax_nav_types_messages::clock::Instant::now()+Duration::from_secs(1);
                        } else { approach=None; }
                        path_revision += 1;
                        publish_surface_path(&transport, &node.outputs[0], &planned_goal, generation, path_revision, &plan.path, plan.kind).await?;
                        successful.published(published_surface_identity(&planned_goal,generation,path_revision), input);
                        failed_input = None;
                        last_path = Some(plan.path); needs_plan = false;
                        // 全局有路不代表局部可执行。真实位姿和感知每拍变化时，
                        // 精确输入复用不能抑制重复局部拒绝，统一留出一秒重试间隔。
                        // 期限只在本次结果交付后建立，后续输入不能不断顺延它。
                        retry_after = nuwax_nav_types_messages::clock::Instant::now()+Duration::from_secs(1);
                    }
                    Err(error) => {
                        diagnostics.reject("PCT原生全局规划", &error.to_string());
                        retry_after = nuwax_nav_types_messages::clock::Instant::now() + Duration::from_secs(1);
                        failed_input = Some(input);
                        hub.planning.send_replace(Some((planned_goal.session_id.clone(), planned_goal.goal_key(),
                            format!("PCT原生全局规划：{error}"),false,matches!(error, NavStackError::Planning(_)))));
                    }
                }
            }
            frame = maps.next() => {
                let frame = required_frame(frame, "surface planner map")?;
                let received_at = Instant::now();
                let mut message = match schema::decode_navigation_map_3d_body_with_root(&frame.payload) {
                    Ok((message, _)) => message,
                    Err(error) => { diagnostics.reject("surface map", &error.to_string()); continue; }
                };
                let ingress = order.observe(&message);
                if ingress == MapIngress::Ignore {
                    continue;
                }
                let authority = map_authority(&message);
                if matches!(ingress, MapIngress::Replace | MapIngress::Clear) {
                    // 在途构建仍持有旧缓存，发布通过既有构建票据隔离。
                    cache = Arc::new(std::sync::Mutex::new(SurfaceGeometryCache::configured(&config)));
                    successful.clear();
                    map_retry_after = Instant::now();
                    map_epoch = map_epoch.checked_add(1).ok_or_else(|| NavStackError::Internal("表面构建票据耗尽".into()))?;
                    pose = None; last_path = None; execution_admitted = false;
                    let invalid = PreparedSurfaceMap { authority: authority.clone(), source_timestamp_ns: message.source_timestamp_ns,
                        received_at, awaiting_build: !message.cleared, snapshot: Err(if message.cleared {
                            "surface map cleared by mapping owner".into()
                        } else { "规范地图清空或切换，等待该域完整精细源".into() }),
                        change_basis: None, geometry_changes: Arc::new(SurfaceGeometryChanges::Unknown) };
                    hub.publish(invalid.clone()); latest_map = Some(invalid);
                    pending_map = None;
                    if message.cleared {
                        continue;
                    }
                }
                if !order.retain_mask(&mut message) {
                    let waiting = PreparedSurfaceMap { authority, source_timestamp_ns: message.source_timestamp_ns,
                        received_at, awaiting_build: true, snapshot: Err("等待本会话禁行掩码".into()),
                        change_basis: None, geometry_changes: Arc::new(SurfaceGeometryChanges::Unknown) };
                    hub.publish(waiting.clone()); latest_map = Some(waiting); pending_map = None;
                    continue;
                }
                map_retry_after = Instant::now();
                pending_map = Some((Arc::new(message), received_at, map_epoch));
            }
            frame = goals.next() => {
                let frame = required_frame(frame, "surface planner goal")?;
                let incoming = match decode_navigation_goal_input(&frame.payload) {
                    Ok(goal) => goal,
                    Err(error) => { diagnostics.reject("surface goal", &error.to_string()); continue; }
                };
                if goal.as_ref().is_some_and(|active|active == &incoming) { continue; }
                if let Err(error) = navigation_boundary_from_goal(&incoming) { diagnostics.reject("surface goal boundary",&error.to_string());continue; }
                if let Some(ticket) = &path_cancellation {
                    ticket.cancelled.store(true, std::sync::atomic::Ordering::Relaxed);
                }
                successful.clear();
                approach = None;
                approach_failure_pending=false;
                failed_input = None;
                goal = Some(incoming);
                path_revision = 0; last_path = None; needs_plan = true; execution_admitted = false;
                retry_after = nuwax_nav_types_messages::clock::Instant::now(); geometry_retired = false;
            }
            frame = poses.next() => {
                let Some(input)=drain_guarded_pose_input(frame,&mut poses,&mut diagnostics)? else {continue;};
                pose=Some(input.pose);
            }
            _ = ticker.tick() => {
                if let (Some(progress),Some(current))=(&approach,&pose) {
                    if current.pose.position.distance(progress.endpoint)<=0.35 {
                        needs_plan=true;successful.clear();
                    }
                }
                if approach_failure_pending || !path_computations.is_empty() || (!needs_plan && last_path.is_some())
                    || nuwax_nav_types_messages::clock::Instant::now() < retry_after { continue; }
                let (Some(map), Some(pose), Some(active_goal)) = (latest_map.as_ref(), pose.as_ref(), goal.as_ref()) else { continue; };
                if !execution_admitted || !map.authority.permits_goal(active_goal) { continue; }
                let Ok(surface) = map.snapshot.as_ref() else { continue; };
                let pose = place_surface_start(surface, pose, &config.body_envelope);
                let input = surface_replan_input(surface, &pose, active_goal, &config, execution_feedback.as_ref())?;
                // 复用相同输入的搜索失败；新几何、位姿、目标或实际感知都会重新计算。
                if failed_input.as_ref().is_some_and(|old|
                    nuwax_nav_runtime::native_map::same_source_geometry(&old.source, &input.source)
                    && nuwax_nav_runtime::replan_feedback::same_pose(&old.start, &input.start)
                    && old.goal.same_geometry(&input.goal) && old.options == input.options
                    && old.boundary == input.boundary && old.actual == input.actual
                    && old.rejected_transition == input.rejected_transition) {
                    continue;
                }
                if successful.should_reuse(surface_replan_rejection(execution_feedback.as_ref(), active_goal), &input) {
                    if execution_feedback.as_ref().is_some_and(|feedback| feedback.locally_blocked) {
                        hub.planning.send_replace(Some((active_goal.session_id.clone(), active_goal.goal_key(),
                            surface_planning_diagnostic(execution_feedback.as_ref(), active_goal,
                                "相同出发条件下，原全局路线已被局部执行拒绝"), false, true)));
                    }
                    continue;
                }
                let surface = input.actual.as_ref().map_or_else(|| Arc::clone(surface), |actual|
                    Arc::new(surface.with_recent_obstacles_from(&actual.source)));
                let pose = pose.clone();
                let planned_goal = active_goal.clone();
                let mut config = config.clone();
                let epoch = map_epoch;
                let cancelled = Arc::new(std::sync::atomic::AtomicBool::new(false));
                config.planning_cancelled = Some(Arc::clone(&cancelled));
                path_cancellation = Some(SurfaceJobTicket {
                    epoch, session_id: planned_goal.session_id.clone(), cancelled, source: Arc::clone(&surface),
                    retire_on_geometry: !geometry_retired,
                });
                let computer = Arc::clone(&computer);
                hub.planning.send_replace(Some((planned_goal.session_id.clone(), planned_goal.goal_key(), surface_planning_diagnostic(execution_feedback.as_ref(),&planned_goal,"正在计算PCT全局路线"),false,false)));
                path_computations.spawn_blocking(move || {
                    let started = Instant::now();
                    let result = computer(&surface, &pose, &planned_goal, &config, input.rejected_transition.as_ref());
                    tracing::info!(goal_id=%planned_goal.session_id, elapsed_ms=started.elapsed().as_secs_f64()*1000.0,
                        points=result.as_ref().ok().map(|plan|plan.path.poses.len()), error=?result.as_ref().err(), "PCT原生全局路线计算完成");
                    (epoch, planned_goal, input, result)
                });
            }
        }
    }
    Ok(())
    }.await;
    for ticket in path_cancellation {
        ticket.cancelled.store(true, std::sync::atomic::Ordering::Relaxed);
    }
    pending_map.take();
    // 关闭/错误不遗留阻塞构建，晚到结果不再交付执行。
    while let Some(joined) = computations.join_next().await {
        if let Err(error) = joined {
            if terminal.is_ok() { return Err(NavStackError::Internal(error.to_string())); }
        }
    }
    while let Some(joined) = path_computations.join_next().await {
        if let Err(error) = joined {
            if terminal.is_ok() { return Err(module_error("surface planning shutdown",error)); }
        }
    }
    terminal
}

#[cfg(test)]
mod tests {
    mod test_source { include!("surface_test_source.rs"); }
    use test_source::{FixtureSurfaceCache as SurfaceGeometryCache, FineFixtureSource};

    fn prepare_surface_map(message: impl Into<Arc<schema::NavigationMap3D>>, received_at: Instant,
        config: &SurfaceNavigationConfig, cache: &mut SurfaceGeometryCache) -> PreparedSurfaceMap {
        let message=message.into();
        let fine=cache.source.message(&message);
        super::prepare_surface_map(fine,received_at,config,&mut cache.inner)
    }

    mod replan_feedback_tests { include!("surface_replan_feedback_tests.rs"); }
    mod mask_reuse_tests { include!("surface_mask_reuse_tests.rs"); }
    mod mask_work_tests { include!("surface_mask_work_tests.rs"); }
    mod source_delta_tests { include!("surface_source_delta_tests.rs"); }
    mod map_retry_tests {
        include!("surface_map_retry_tests.rs");
    }

    use super::super::guarded_tests::RecordingMotion;
    use super::*;
    use nuwax_nav_runtime::{NavSchedulerHandle, SchedulerPhase, TerminalOutcome};

    fn native_ground_route(map:&SurfaceSnapshot,from:[f64;3],to:[f64;3])->bool {
        let body=|p:[f64;3]|([p[0],p[1],p[2]+0.4],[0.,0.,0.,1.]);
        crate::surface_oriented::plan(map,body(from),body(to),Default::default(),0.4,
            &[[0.,0.],[4.,0.],[4.,3.],[0.,3.]]).is_ok()
    }

    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    #[ignore = "需要本轮冻结的实机规范地图、机体位姿及实机配置"]
    async fn recorded_live_surface_navigation_diagnostic() {
        nuwax_core::logging::init_component_logging("navigation-diagnostic", "nuwax_nav_mls_planner=debug");
        let directory = std::path::PathBuf::from(std::env::var("NUWAX_NAV_DIAGNOSTIC_INPUT").unwrap());
        let bytes = std::fs::read(directory.join("navigation-map.lcm")).unwrap();
        let mut message = schema::decode_navigation_map_3d_body(&bytes[8..]).unwrap();
        message.fine.as_mut().unwrap().repository_path = directory.join("blocks").to_string_lossy().into_owned();
        let pose_file = std::env::var("NUWAX_NAV_DIAGNOSTIC_POSE_FILE").map(std::path::PathBuf::from).unwrap_or_else(|_|directory.join("pose.json"));
        let value: serde_json::Value = serde_json::from_slice(&std::fs::read(pose_file).unwrap()).unwrap();
        let position: [f64; 3] = serde_json::from_value(value["position"].clone()).unwrap();
        let quaternion: [f64; 4] = serde_json::from_value(value["quaternion"].clone()).unwrap();
        let mut config = SurfaceNavigationConfig::from_runtime().unwrap();
        if let Ok(clearance) = std::env::var("NUWAX_NAV_DIAGNOSTIC_CLEARANCE") {
            config.geometry.wall_clearance_m = clearance.parse().unwrap();
        }
        let mut cache = SurfaceGeometryCache::configured(&config);
        let start = Instant::now();
        let captured_message = message.clone();
        let map = tokio::task::spawn_blocking(move || cache.build(&captured_message)).await.unwrap().unwrap();
        eprintln!("实机表面构建耗时 {:?}，机体 {:?}，模型 {:?}", start.elapsed(), position, map.body_envelope());
        eprintln!("原图机体检查 {:?}", map.validate_body_pose(position, quaternion));
        let view = map.with_current_body_support(position, quaternion);
        eprintln!("当前足迹派生结果 {:?}", view.as_ref().map(|_| ()));
        let view = view.unwrap();
        view.validate_body_pose(position, quaternion).unwrap();
        if std::env::var_os("NUWAX_NAV_DIAGNOSTIC_ROTATION").is_some() {
            let model=view.body_envelope().unwrap();
            let support=view.locate_support_from_body(position,quaternion,model.body_to_support_z_m);
            eprintln!("实际支撑 {support:?}");
            if let Ok(support)=support {
                for index in -12..=12 {
                    let yaw=f64::from(index)*std::f64::consts::PI/12.0;
                    let target=view.body_pose_on_surface([position[0],position[1]],yaw,support.support_xyz);
                    let swept=target.as_ref().map(|target|view.validate_body_motion((position,quaternion),*target,&[]));
                    eprintln!("原地转向 yaw={yaw:.3} 投影={target:?} 扫掠={swept:?}");
                }
            }
                return;
        }
        if std::env::var_os("NUWAX_NAV_DIAGNOSTIC_EDGES").is_some() {
            let mut printed=std::collections::BTreeSet::new();
            for x in -1..=1 { for y in -1..=1 { for z in -11..=-4 {
                if let Ok(location)=view.locate_support([(f64::from(x)+0.5)*0.1,(f64::from(y)+0.5)*0.1,f64::from(z)*0.05]) {
                    if printed.insert(location.cell) { eprintln!("近场支撑 {:?} 邻接 {:?}",location,view.neighbors(location.cell)); }
                }
            }}}
        }
        let pose = PoseStamped {
            frame_id: nuwax_nav_types_messages::NavFrameId::Map, stamp: nuwax_nav_types_messages::Timestamp { nanos: value["timestamp_ns"].as_i64().unwrap(), clock: nuwax_nav_types_messages::ClockKind::Unix },
            pose: Pose3 { position: Point3::new(position[0], position[1], position[2]),
                orientation: Quaternion { x: quaternion[0], y: quaternion[1], z: quaternion[2], w: quaternion[3] } },
        };
        if let Ok(path_file) = std::env::var("NUWAX_NAV_DIAGNOSTIC_PUBLISHED_PATH") {
            use nuwax_nav_runtime::{NavPlanner, ExecutionMap, ExecutionPath, RouteFollower, SurfaceFollower};
            let points: Vec<[f64; 3]> = serde_json::from_slice(&std::fs::read(path_file).unwrap()).unwrap();
            let mut path = nuwax_nav_types_messages::Path3D { poses: points.into_iter().map(|p| {
                let mut point = pose.clone();
                point.pose.position = Point3::new(p[0], p[1], p[2]);
                point
            }).collect() };
            let rotation = std::env::var_os("NUWAX_NAV_DIAGNOSTIC_ROTATION_CONTROL").is_some();
            if rotation {
                let mut target = pose.clone();
                let (s, c) = (-0.07_f64 / 2.0).sin_cos();
                let q = pose.pose.orientation;
                target.pose.orientation = Quaternion { x:c*q.x-s*q.y, y:s*q.x+c*q.y, z:c*q.z+s*q.w, w:c*q.w-s*q.z };
                path.poses = vec![pose.clone(), target];
            }
            let goal = path.poses.last().unwrap().clone();
            let mut follower: Box<dyn NavPlanner> = if rotation {
                Box::new(SurfaceFollower::new(config.follower.clone()).unwrap())
            } else {
                Box::new(RouteFollower::new(config.follower.clone()).unwrap())
            };
            follower.update_execution_map(ExecutionMap::Surface(Arc::clone(&map))).unwrap();
            follower.update_odometry(pose.clone());
            follower.configure_goal(&goal, nuwax_nav_types_messages::GoalOptions {
                allow_reverse: false, position_tolerance_m: 0.2,
                yaw_tolerance_rad: if rotation {0.01} else {std::f64::consts::PI},
            }).unwrap();
            follower.replace_execution_path(ExecutionPath::Surface(path), None, goal.clone()).unwrap();
            if std::env::var_os("NUWAX_NAV_DIAGNOSTIC_PUBLISHED_CLOSED_LOOP").is_some() {
                let mut actual = pose.clone();
                let mut replans = 0;
                let mut commands = 0;
                let mut travelled = 0.0;
                let mut frames = Vec::new();
                let mut outcome = "控制步数耗尽".to_owned();
                for tick in 0..1600 {
                    actual.stamp.nanos += 50_000_000;
                    follower.update_odometry(actual.clone());
                    let began = Instant::now();
                    let step = follower.step();
                    let elapsed_ms = began.elapsed().as_secs_f64() * 1000.0;
                    frames.push(serde_json::json!({"tick":tick,"elapsed_ms":elapsed_ms,
                        "position":[actual.pose.position.x,actual.pose.position.y,actual.pose.position.z],
                        "yaw":actual.pose.orientation.yaw(),"step":format!("{step:?}")}));
                    match step {
                        nuwax_nav_runtime::PlannerStep::Succeeded => {outcome="到达".into(); break;}

                        nuwax_nav_runtime::PlannerStep::Command(command) => {
                            follower.observe_applied_command(command);
                            commands += usize::from(command.linear.x != 0.0);
                            let p=actual.pose.position;let q=actual.pose.orientation;let yaw=q.yaw();
                            // 场景为现场平地，独立刚体积分保持实测高度及倾斜；不以待测地形生成运动真值。
                            let angle=command.angular_z*0.05;
                            let (a,b)=if command.angular_z.abs()<1e-9 {(0.05,0.0)} else {
                                (angle.sin()/command.angular_z,(1.0-angle.cos())/command.angular_z)
                            };
                            let dx=a*command.linear.x-b*command.linear.y;
                            let dy=b*command.linear.x+a*command.linear.y;
                            actual.pose.position.x+=yaw.cos()*dx-yaw.sin()*dy;
                            actual.pose.position.y+=yaw.sin()*dx+yaw.cos()*dy;
                            travelled+=(actual.pose.position.x-p.x).hypot(actual.pose.position.y-p.y);
                            let (s,c)=(angle*0.5).sin_cos();
                            actual.pose.orientation=Quaternion{x:c*q.x-s*q.y,y:s*q.x+c*q.y,z:c*q.z+s*q.w,w:c*q.w-s*q.z};
                        }
                        nuwax_nav_runtime::PlannerStep::ReplanRequired(reason) => {
                            replans+=1;
                            eprintln!("原路径闭环重规划{replans}: {reason}");
                            if replans>8 {outcome=format!("重规划未恢复: {reason}");break;}
                            follower.observe_applied_command(nuwax_nav_types_messages::Twist2::ZERO);
                            follower.stop();
                            // 同一目标保留PCT收到的局部阻塞代价，不重新配置目标清空反馈。
                            let p=goal.pose.position;
                            let mut envelope=goal_for(&message,1,[p.x,p.y,p.z]);
                            envelope.allow_reverse=Some(false);
                            envelope.yaw_tolerance_rad=Some(std::f64::consts::PI);
                            envelope.position_tolerance_m=Some(0.2);
                            let q=goal.pose.orientation;
                            envelope.goal.pose.orientation_xyzw=[q.x,q.y,q.z,q.w];
                            match body_path(&map,&actual,&envelope,&config) {
                                Ok(path)=>follower.replace_execution_path(ExecutionPath::Surface(path),None,goal.clone()).unwrap(),
                                Err(reason)=>{outcome=format!("全局重规划失败: {reason}");break;}
                            }
                        }
                        other=>{outcome=format!("{other:?}");break;}
                    }
                }
                let summary=serde_json::json!({"outcome":outcome,"replans":replans,"translation_commands":commands,
                    "travelled_m":travelled,"distance_to_path_endpoint_m":actual.pose.position.distance(goal.pose.position),
                    "frames":frames});
                eprintln!("原路径闭环 outcome={outcome}, replans={replans}, commands={commands}, travelled={travelled}");
                let output=std::env::var("NUWAX_NAV_DIAGNOSTIC_OUTPUT").unwrap();
                std::fs::write(std::path::Path::new(&output).join("原路径闭环.json"),serde_json::to_vec_pretty(&summary).unwrap()).unwrap();
                        return;
            }
            let mut results = Vec::new();
            for tick in 0..12 {
                let started = Instant::now();
                // 固定现场站姿和零速回执，量化原地重复计算及其速度候选。
                follower.update_odometry(pose.clone());
                follower.observe_applied_command(nuwax_nav_types_messages::Twist2::ZERO);
                let step = follower.step();
                let elapsed_ms = started.elapsed().as_secs_f64() * 1000.0;
                eprintln!("冻结已发布路径 tick={tick} elapsed_ms={elapsed_ms:.3} step={step:?}");
                results.push(serde_json::json!({"tick":tick, "elapsed_ms":elapsed_ms, "step":format!("{step:?}")}));
            }
            if let Ok(output) = std::env::var("NUWAX_NAV_DIAGNOSTIC_OUTPUT") {
                std::fs::write(std::path::Path::new(&output).join("原路径控制统计.json"), serde_json::to_vec_pretty(&results).unwrap()).unwrap();
            }
                return;
        }
        let mut current = goal_for(&message, 1, position);
        current.goal.pose.orientation_xyzw = quaternion;
        let current_path = body_path(&map, &pose, &current, &config).expect("实录当前占据目标必须可以规划");
        assert!(!current_path.poses.is_empty(),"原生规划应返回当前目标参考");
        let mut successful = 0;
        let mut measurements=Vec::new();
        let radii = std::env::var("NUWAX_NAV_DIAGNOSTIC_RADII").ok()
            .map(|v|v.split(',').map(|s|s.parse::<f64>().unwrap()).collect::<Vec<_>>())
            .unwrap_or_else(||vec![0.2,0.5,0.8]);
        let directions = if std::env::var_os("NUWAX_NAV_DIAGNOSTIC_FORWARD").is_some() {1} else {
            std::env::var("NUWAX_NAV_DIAGNOSTIC_DIRECTIONS").ok().map(|value|value.parse::<i32>().unwrap()).unwrap_or(8)
        };
        assert!((1..=360).contains(&directions));
        for (index, (radius, direction)) in radii.into_iter()
            .flat_map(|radius| (0..directions).map(move |direction| (radius, direction))).enumerate() {
            let angle = f64::from(direction) * std::f64::consts::TAU/f64::from(directions);
            let mut goal = goal_for(&message, (index+2) as i64,
                [position[0]+radius*angle.cos(), position[1]+radius*angle.sin(), position[2]]);
            goal.goal.pose.orientation_xyzw = quaternion;
            if let Ok(target) = std::env::var("NUWAX_NAV_DIAGNOSTIC_TARGET") {
                goal.goal.pose.position=serde_json::from_str(&target).unwrap();
            }
            if std::env::var_os("NUWAX_NAV_DIAGNOSTIC_POSITION_ONLY").is_some() {
                goal.yaw_tolerance_rad=Some(std::f64::consts::PI);
            }
            if std::env::var_os("NUWAX_NAV_DIAGNOSTIC_REVERSE").is_some() {
                goal.allow_reverse=Some(true);
            }
            if let Ok(tolerance)=std::env::var("NUWAX_NAV_DIAGNOSTIC_POSITION_TOLERANCE") {
                goal.position_tolerance_m=Some(tolerance.parse().unwrap());
            }
            let timer=std::env::var("NUWAX_NAV_DIAGNOSTIC_CASE_TIMEOUT_SEC").ok().map(|value| {
                let seconds=value.parse::<f64>().unwrap();
                let flag=Arc::new(std::sync::atomic::AtomicBool::new(false));
                config.planning_cancelled=Some(flag.clone());
                tokio::spawn(async move {
                    tokio::time::sleep(Duration::from_secs_f64(seconds)).await;
                    flag.store(true,std::sync::atomic::Ordering::Relaxed);
                })
            });
            let before = Instant::now();
            let result = body_path(&map, &pose, &goal, &config);
            let search_ms=before.elapsed().as_secs_f64()*1000.0;
            if let Some(timer)=timer {timer.abort();let _=timer.await;}
            let validation_started=Instant::now();
            let validated=result.as_ref().is_ok_and(|path|!path.poses.is_empty());
            let validation_ms=validation_started.elapsed().as_secs_f64()*1000.0;
            successful += usize::from(validated);
            measurements.push(serde_json::json!({"radius":radius,"direction":direction,
                "goal":goal.goal.pose.position,"search_ms":search_ms,"validation_ms":validation_ms,
                "total_ms":search_ms+validation_ms,"success":validated,
                "points":result.as_ref().map(|path|path.poses.len()).unwrap_or(0),
                "error":result.as_ref().err().map(|error|error.to_string())}));
            eprintln!("半径{radius}米方向{direction}规划 {:?}，耗时 {:?}",
                result.as_ref().map(|path|path.poses.len()), before.elapsed());
            if let Ok(output) = std::env::var("NUWAX_NAV_DIAGNOSTIC_OUTPUT") {
                if let Ok(path) = &result {
                    let points: Vec<_> = path.poses.iter().map(|p| {
                        let b = p.pose.position;
                        serde_json::json!([b.x,b.y,b.z,p.pose.orientation.yaw()])
                    }).collect();
                    std::fs::write(std::path::Path::new(&output).join(format!("路径-{radius}-{direction}.json")),
                        serde_json::to_vec(&points).unwrap()).unwrap();
                }
            }
        }
        config.planning_cancelled=None;
        if let Ok(output)=std::env::var("NUWAX_NAV_DIAGNOSTIC_OUTPUT") {
            std::fs::write(std::path::Path::new(&output).join("规划统计.json"),serde_json::to_vec_pretty(&measurements).unwrap()).unwrap();
        }
        eprintln!("实录候选中，可规划{successful}个");
        if std::env::var_os("NUWAX_NAV_DIAGNOSTIC_CONTROL").is_some() {
            use nuwax_nav_runtime::{NavPlanner,ExecutionMap,ExecutionPath,PlannerStep,RouteFollower};
            let mut follower=RouteFollower::new(config.follower.clone()).unwrap();
            follower.update_execution_map(ExecutionMap::Surface(Arc::clone(&map))).unwrap();
            let mut actual=pose.clone();
            let distances = std::env::var("NUWAX_NAV_DIAGNOSTIC_CONTROL_DISTANCES").ok()
                .map(|v|v.split(',').map(|s|s.parse::<f64>().unwrap()).collect::<Vec<_>>())
                .unwrap_or_else(||vec![0.2,0.4]);
            for (index, distance) in distances.into_iter().enumerate() {
                let mut goal=goal_for(&message,100+index as i64,[position[0]+distance,position[1],position[2]]);
                goal.goal.pose.orientation_xyzw=quaternion;
                goal.position_tolerance_m=Some(0.04);
                goal.yaw_tolerance_rad=Some(0.15);
                if let Ok(value)=std::env::var("NUWAX_NAV_DIAGNOSTIC_TARGET") {
                    goal.goal.pose.position=serde_json::from_str(&value).unwrap();
                }
                if std::env::var_os("NUWAX_NAV_DIAGNOSTIC_POSITION_ONLY").is_some() {
                    goal.yaw_tolerance_rad=Some(std::f64::consts::PI);
                }
                if std::env::var_os("NUWAX_NAV_DIAGNOSTIC_REVERSE").is_some() {
                    goal.allow_reverse=Some(true);
                }
                if let Ok(value)=std::env::var("NUWAX_NAV_DIAGNOSTIC_POSITION_TOLERANCE") {
                    goal.position_tolerance_m=Some(value.parse().unwrap());
                }
                let target=pose_from_schema(&goal.goal).unwrap();
                follower.stop();
                follower.configure_goal(&target,goal.options()).unwrap();
                follower.update_odometry(actual.clone());
                let path=body_path(&map,&actual,&goal,&config).expect("实录闭环目标可规划");
                follower.replace_execution_path(ExecutionPath::Surface(path),None,target.clone()).unwrap();
                let mut completed=false;
                let mut nonzero=0;
                let mut replans=0;
                for tick in 0..800 {
                    actual.stamp.nanos+=50_000_000;
                    follower.update_odometry(actual.clone());
                    match follower.step() {
                        PlannerStep::Succeeded => { completed=true;break; }
                        PlannerStep::Command(twist) => {
                            follower.observe_applied_command(twist);
                            let mut actual_twist=twist;
                            // 独立响应模型模拟小角速度不足以带动步态；不是设备标定值。
                            if let Ok(value)=std::env::var("NUWAX_NAV_DIAGNOSTIC_ANGULAR_DEADBAND") {
                                if actual_twist.angular_z.abs()<value.parse::<f64>().unwrap() {
                                    actual_twist.angular_z=0.0;
                                }
                            }
                            if tick%100==0 {eprintln!("实录控制 tick={tick} command={twist:?} pose={actual:?}");}
                            nonzero+=usize::from(twist.linear.x.hypot(twist.linear.y)>1e-6 || twist.angular_z.abs()>1e-6);
                            let before=actual.pose.position;
                            let q=actual.pose.orientation;
                            let yaw=q.yaw();
                            let next=nuwax_nav_control::integrate(nuwax_nav_control::PlanarPose{x:before.x,y:before.y,yaw},actual_twist,0.05);
                            // 此份现场已确认是平地；独立运动学保持实测高度和
                            // 横滚/俯仰，不拿待测几何投影反过来生成位姿真值。
                            let half=(next.yaw-yaw)*0.5;
                            let (s,c)=half.sin_cos();
                            actual.pose.position=Point3::new(next.x,next.y,before.z);
                            actual.pose.orientation=Quaternion{x:c*q.x-s*q.y,y:s*q.x+c*q.y,
                                z:c*q.z+s*q.w,w:c*q.w-s*q.z};
                        }
                        PlannerStep::ReplanRequired(reason)=>{
                            replans+=1;assert!(replans<=8,"实录局部重规划不能无限循环: {reason}");
                            // 独立运动学中归零立即生效；不把该模型当作实机制动证明。
                            follower.stop();follower.configure_goal(&target,goal.options()).unwrap();
                            follower.update_odometry(actual.clone());
                            let started=Instant::now();
                            let replacement=body_path(&map,&actual,&goal,&config).expect("实录实际位姿可重规划");
                            eprintln!("实录局部接续第{replans}次，耗时 {:?}，原因{reason}",started.elapsed());
                            follower.replace_execution_path(ExecutionPath::Surface(replacement),None,target.clone()).unwrap();
                        }
                        other=>panic!("实录闭环中断 tick={tick}, pose={actual:?}, result={other:?}"),
                    }
                }
                let error=(actual.pose.position.x-target.pose.position.x).hypot(actual.pose.position.y-target.pose.position.y);
                eprintln!("实录运动学闭环：目标{distance}米，非零指令{nonzero}，局部接续{replans}，最终位置{:?}，水平误差{error}",actual.pose.position);
                assert!(completed && nonzero>0 && error<goal.options().position_tolerance_m,"实录闭环不能停留在路径受理或零速循环");
                follower.stop();
            }
        }
    }

    #[test]
    fn old_source_revision_is_usable_and_goal_frame_must_match() {
        let first = map_message(1, "map");
        let goal = goal_for(&first, 1, [1.5, 1.5, 2.5]);
        let mut next = first.clone(); next.revision += 1;
        assert!(map_authority(&next).permits_goal(&goal));
        let mut foreign=goal.clone();foreign.goal.header.frame_id="robot/map".into();
        assert!(!map_authority(&next).permits_goal(&foreign));
    }

    fn config() -> SurfaceNavigationConfig {
        SurfaceNavigationConfig::new("map".into(), nuwax_nav_types_messages::RobotGeometry { self_collision: None, footprint_xy_m: vec![[ -(0.3)/2., -(0.3)/2.], [(0.3)/2., -(0.3)/2.], [(0.3)/2., (0.3)/2.], [-(0.3)/2., (0.3)/2.]], z_min_m: -(0.4), z_max_m: (0.6)-(0.4), source: "测试外形".into() }, 0.1, 0.2, 35.0, 0.2, 0.15).unwrap()
    }

    #[test]
    fn global_start_uses_one_standing_height_and_preserves_unobserved_pose() {
        let config = config();
        let mut geometry = config.geometry.clone();
        geometry.wall_buffer_m = 0.0;
        geometry.wall_buffer_weight = 0.0;
        let map = SurfaceSnapshot::from_points(&[(0.55,0.55,0.05)], geometry, 0.1).unwrap();
        let mut observations=nuwax_nav_mls_planner::SurfaceObservations::new(0.1,32).unwrap();
        observations.replace_block([0,0,0], [([5,5,0],nuwax_nav_mls_planner::SurfaceObservation {observed_ns:1,hits:1})].into()).unwrap();
        observations.mark_complete_geometry_source();
        let map=map.with_observations(Some(Arc::new(observations)));
        let standing = PoseStamped { frame_id: nuwax_nav_types_messages::NavFrameId::Map, stamp: Default::default(), pose: Pose3 { position: Point3::new(0.55, 0.55, 0.5), orientation: Quaternion::IDENTITY } };
        let mut lying = standing.clone(); lying.pose.position.z = 0.2;
        let placed = place_surface_start(&map, &standing, &config.body_envelope);
        assert_eq!(place_surface_start(&map, &lying, &config.body_envelope), placed);
        assert!((placed.pose.position.z - 0.5).abs() < 1e-6);
        let mut missing = lying; missing.pose.position.x = 10.0;
        assert_eq!(place_surface_start(&map, &missing, &config.body_envelope), missing);
    }

    fn map_message(revision: i64, session: &str) -> schema::NavigationMap3D {
        let stamp = current_unix_timestamp_ns().unwrap();
        let mut data = Vec::new();
        for x in 0..40 {
            for y in 0..30 {
                for value in [(x as f32 + 0.5) * 0.1, (y as f32 + 0.5) * 0.1, 2.05_f32] {
                    data.extend_from_slice(&value.to_le_bytes());
                }
            }
        }
        let mut message = schema::NavigationMap3D {
            session_id: session.into(),
            frame_id: "map".into(),

            revision: revision,
            source_timestamp_ns: stamp,
            source_voxel_size: 0.1,
            cleared: false,

            virtual_obstacles: None,
            fine: None,
            cloud: schema::PointCloud2 {
                header: schema::Header {
                    seq: revision as i32,
                    stamp_sec: (stamp / 1_000_000_000) as i32,
                    stamp_nsec: (stamp % 1_000_000_000) as i32,
                    frame_id: "map".into(),
                },
                height: 1,
                width: 1200,
                fields: ["x", "y", "z"]
                    .iter()
                    .enumerate()
                    .map(|(i, name)| schema::PointField {
                        name: (*name).into(),
                        offset: (i * 4) as i32,
                        datatype: 7,
                        count: 1,
                    })
                    .collect(),
                is_bigendian: false,
                point_step: 12,
                row_step: 14400,
                data,
                is_dense: true,
            },
        };
        message.virtual_obstacles = Some(virtual_mask(&message, false));
        message
    }

    fn goal_for(
        map: &schema::NavigationMap3D,
        generation: i64,
        position: [f64; 3],
    ) -> schema::NavigationGoal {
        goal_for_with_options(map, generation, position, nuwax_nav_types_messages::GoalOptions::default())
    }

    fn goal_for_with_options(
        map: &schema::NavigationMap3D,
        generation: i64,
        position: [f64; 3],
        options: nuwax_nav_types_messages::GoalOptions,
    ) -> schema::NavigationGoal {
        let stamp = current_unix_timestamp_ns().unwrap();
        let mut goal = schema::NavigationGoal {
allow_reverse: Some((options).allow_reverse),
position_tolerance_m: Some((options).position_tolerance_m),
yaw_tolerance_rad: Some((options).yaw_tolerance_rad),
session_id: format!("surface-goal-{generation}"),
motion_generation: 1,
goal: schema::PoseStamped {
                header: schema::Header {
                    stamp_sec: (stamp / 1_000_000_000) as i32,
                    stamp_nsec: (stamp % 1_000_000_000) as i32,
                    frame_id: "map".into(),
                    ..schema::Header::default()
                },
                pose: schema::Pose {
                    position,
                    orientation_xyzw: [0.0, 0.0, 0.0, 1.0],
                },
            },
..schema::NavigationGoal::default()
};
        schema::validate_navigation_goal(&goal).unwrap();
        goal
    }

    fn cancel_for(goal: &schema::NavigationGoal) -> schema::CancelNavigation {
        schema::CancelNavigation {
            session_id: goal.session_id.clone(),
            reason: 1,
        }
    }

    fn virtual_mask(map: &schema::NavigationMap3D, blocked: bool) -> schema::OccupancyGrid {
        let mut data = vec![0; 1200];
        if blocked {
            for y in 0..30 {
                data[y * 40 + 10] = 100;
            }
        }
        schema::OccupancyGrid {
            header: schema::Header {
                seq: map.revision as i32,
                stamp_sec: (map.source_timestamp_ns / 1_000_000_000) as i32,
                stamp_nsec: (map.source_timestamp_ns % 1_000_000_000) as i32,
                frame_id: "map".into(),
            },
            info: schema::MapMetaData {
                // Match Geometry's production mask clock, not a constant-zero
                // fixture that hides receipt-only update regressions.
                map_load_time_sec: (map.source_timestamp_ns / 1_000_000_000) as i32,
                map_load_time_nsec: (map.source_timestamp_ns % 1_000_000_000) as i32,
                resolution: 0.1,
                width: 40,
                height: 30,
                origin: schema::Pose {
                    position: [0.0; 3],
                    orientation_xyzw: [0.0, 0.0, 0.0, 1.0],
                },
                ..schema::MapMetaData::default()
            },
            data,
        }
    }

    #[test]
    fn production_fine_columns_survive_geometry_changes_and_failed_transfer() {
        use nuwax_map_chunks::*;
        use std::collections::{BTreeMap, BTreeSet};
        let configured=config();
        let mut cache=SurfaceGeometryCache::new(configured.geometry.clone());
        let mut observed_config = configured.clone();
        observed_config.follower.max_observation_age_sec = Some(1.0);
        let mut observed_cache = SurfaceGeometryCache::configured(&observed_config);
        let mut cells:BTreeSet<[i32;3]>=(0..80).flat_map(|x|(0..60).map(move|y|[x,y,40])).collect();
        let repository = Repository::temporary().unwrap();
        let mut writer = Writer::new(repository.clone(), 0.05, 4 * 1024 * 1024).unwrap();
        let mut previous_cells = BTreeSet::new();
        let mut publications = BTreeMap::<i64, schema::NavigationMap3D>::new();
        let mut message=|cells:&BTreeSet<[i32;3]>,revision| {
            if let Some(message) = publications.get(&revision) { return message.clone(); }
            let mut message=map_message(revision,"fine");message.source_voxel_size=0.05;
            message.cloud.width=0;message.cloud.row_step=0;message.cloud.data.clear();
            writer.remove(previous_cells.difference(cells).copied()).unwrap();
            writer.observe(cells.iter().copied(), message.source_timestamp_ns as u64).unwrap();
            let root = writer.snapshot(schema::navigation_map_3d_domain(&message),
                revision as u64, message.source_timestamp_ns as u64).unwrap();
                message.fine=Some(Transfer { root: root.encode().unwrap(), repository_path: repository.path().to_string_lossy().into_owned() });
            previous_cells = cells.clone();
            publications.insert(revision, message.clone());
            message
        };
        let first=cache.build(&message(&cells,1)).unwrap();
        let observed_first = observed_cache.build(&message(&cells,1)).unwrap();
        let old_evidence = observed_first.observations().unwrap().get([40,30,40]).unwrap();
        assert_eq!(cache.last_build_stats().unwrap().input_points,cells.len());
        let same=cache.build(&message(&cells,2)).unwrap();
        // 无完整外形时也须保留真实精细几何与新观察时刻，不能复用带旧证据的快照。
        assert!(first.same_geometry(&same));
        assert!(!Arc::ptr_eq(&first,&same));
        assert_eq!(same.navigation_source_columns(None).0,f64::from(0.05_f32));
        let second_message = message(&cells, 2);
        assert_eq!(same.observations().unwrap().get([40,30,40]).unwrap().observed_ns,
            second_message.source_timestamp_ns as u64);
        let observed_second = observed_cache.build(&second_message).unwrap();
        assert!(observed_first.same_geometry(&observed_second));
        assert!(!Arc::ptr_eq(&observed_first, &observed_second));
        assert_eq!(observed_second.observations().unwrap().get([40,30,40]).unwrap().observed_ns, second_message.source_timestamp_ns as u64);
        assert_eq!(observed_first.observations().unwrap().get([40,30,40]), Some(old_evidence));
        // Occupancy-only progress retains the physical graph and original fine
        // observation allocation/time. A newer mask never refreshes evidence age.
        let retained_physical = crate::surface_map::tests::physical_snapshot(&observed_cache).unwrap();
        let retained_observations = Arc::clone(observed_second.observations().unwrap());
        let mut mask_only = second_message.clone();
        advance_mask(&mut mask_only, false);
        let masked = observed_cache.build(&mask_only).unwrap();
        assert!(Arc::ptr_eq(&retained_physical, &crate::surface_map::tests::physical_snapshot(&observed_cache).unwrap()));
        assert!(Arc::ptr_eq(&retained_observations, masked.observations().unwrap()));
        assert_eq!(masked.observations().unwrap().get([40,30,40]).unwrap().observed_ns,
            second_message.source_timestamp_ns as u64);
        assert_eq!(mask_only.source_timestamp_ns, second_message.source_timestamp_ns);
        assert_eq!(observed_cache.last_build_stats().unwrap().input_points, 0);
        assert_eq!(observed_cache.last_build_stats().unwrap().kind,
            nuwax_nav_mls_planner::SurfaceBuildKind::Reused);
        cells.retain(|c|!(40..42).contains(&c[0]) || !(28..34).contains(&c[1]));
        let mut bad=message(&cells,3);
        bad.fine.as_mut().unwrap().root[0]^=1;
        assert!(cache.build(&bad).is_err());
        assert!(observed_cache.build(&bad).is_err());
        let next=cache.build(&message(&cells,4)).unwrap();
        let observed_next = observed_cache.build(&message(&cells,4)).unwrap();
        assert!(observed_next.observations().unwrap().get([40,30,40]).is_none());
        assert_eq!(observed_first.observations().unwrap().get([40,30,40]), Some(old_evidence));
        let points:Vec<_>=cells.iter().map(|c|((c[0] as f32+0.5)*0.05,(c[1] as f32+0.5)*0.05,(c[2] as f32+0.5)*0.05)).collect();
        let full=nuwax_nav_mls_planner::SurfaceSnapshot::from_points(&points,configured.geometry,0.05).unwrap();
        assert_eq!(next.navigation_height_columns().collect::<BTreeMap<_,_>>(),
            full.navigation_height_columns().collect::<BTreeMap<_,_>>());
        {
            let next=test_source::full_surface_fixture(&next);
            assert_eq!(next.cell_keys().collect::<BTreeSet<_>>(),full.cell_keys().collect());
        }
        for goal in [[0.8,0.8,2.05],[3.2,2.2,2.05],[2.025,1.525,2.05]] {
            assert_eq!(native_ground_route(&next,[0.55,1.55,2.05],goal),native_ground_route(&full,[0.55,1.55,2.05],goal));
        }
        assert!(cache.last_build_stats().unwrap().input_points<cells.len());
        assert!(!Arc::ptr_eq(&first,&next));
        // Geometry revision numbers are scoped by domain and source resolution.
        let mut switched = message(&cells, 5);
        switched.session_id = "fine-next".into();

        let mut root = Manifest::decode(&switched.fine.as_ref().unwrap().root).unwrap();
        root.domain = schema::navigation_map_3d_domain(&switched);
        switched.fine.as_mut().unwrap().root = root.encode().unwrap();
        let new_domain = cache.build(&switched).unwrap();
        assert_eq!(cache.last_build_stats().unwrap().kind, nuwax_nav_mls_planner::SurfaceBuildKind::Full);
        assert!(!Arc::ptr_eq(&next, &new_domain));
        let mut resized = switched.clone();
        resized.revision += 1;

        resized.cloud.header.seq += 1;
        resized.source_voxel_size = 0.025;
        root.revision += 1;
        root.voxel_size_m = resized.source_voxel_size;
        resized.fine.as_mut().unwrap().root = root.encode().unwrap();
        let new_resolution = cache.build(&resized).unwrap();
        assert_eq!(cache.last_build_stats().unwrap().kind, nuwax_nav_mls_planner::SurfaceBuildKind::Full);
        assert_eq!(new_resolution.source_voxel_size_m(), 0.025);
        assert!(!Arc::ptr_eq(&new_domain, &new_resolution));

    }

    #[test]
    fn production_surface_cache_applies_column_changes_and_clear_discards_baseline() {
        use nuwax_nav_mls_planner::SurfaceBuildKind;
        let configured = config();
        let mut cache = SurfaceGeometryCache::new(configured.geometry.clone());
        let first = prepare_surface_map(map_message(1, "map"), Instant::now(), &configured, &mut cache)
            .snapshot.unwrap();
        assert_eq!(cache.last_build_stats().unwrap().kind, SurfaceBuildKind::Full);
        let next = prepare_surface_map(map_message(2, "map"), Instant::now(), &configured, &mut cache)
            .snapshot.unwrap();
        assert!(nuwax_nav_runtime::native_map::same_source_geometry(&first, &next));
        assert_eq!(first.collision_revision(), Some(1));
        assert_eq!(next.collision_revision(), Some(2));
        assert_eq!(cache.last_build_stats().unwrap().kind, SurfaceBuildKind::Reused);
        let mut changed = map_message(3, "map");
        for value in [3.55_f32, 0.55, 2.35] { changed.cloud.data.extend_from_slice(&value.to_le_bytes()); }
        changed.cloud.width += 1;
        changed.cloud.row_step += 12;
        let next = prepare_surface_map(changed, Instant::now(), &configured, &mut cache).snapshot.unwrap();
        assert_eq!(cache.last_build_stats().unwrap().kind, SurfaceBuildKind::Incremental);
        assert_eq!(cache.last_build_stats().unwrap().changed_columns, 1);
        let before = first.with_body_envelope(configured.body_envelope.clone()).unwrap();
        let after = next.with_body_envelope(configured.body_envelope.clone()).unwrap();
        before.validate_body_pose([3.55, 0.55, 2.5], [0., 0., 0., 1.]).unwrap();
        assert!(after.validate_body_pose([3.55, 0.55, 2.5], [0., 0., 0., 1.]).is_err());
        let mut clear = map_message(4, "map");
        clear.cleared = true;
        clear.cloud = schema::PointCloud2::default();
        assert!(prepare_surface_map(clear, Instant::now(), &configured, &mut cache).snapshot.is_err());
        assert!(cache.last_build_stats().is_none());
        let resumed = prepare_surface_map(map_message(5, "map"), Instant::now(), &configured, &mut cache)
            .snapshot.unwrap();
        assert!(!Arc::ptr_eq(&first, &resumed));
        assert_eq!(cache.last_build_stats().unwrap().kind, SurfaceBuildKind::Full);
    }



    #[test]
    fn virtual_mask_is_applied_to_the_surface_and_cache_ignores_only_its_clock() {
        let mut cache = SurfaceGeometryCache::new(config().geometry);
        let configured = config();
        let plain = prepare_surface_map(
            map_message(1, "map"),
            Instant::now(),
            &configured,
            &mut cache,
        );
        let physical = crate::surface_map::tests::physical_snapshot(&cache).unwrap();
        let mut message = map_message(2, "map");
        message.virtual_obstacles = Some(virtual_mask(&message, true));
        let mut message = cache.source.message(&message);
        let constrained =
            prepare_surface_map(message.clone(), Instant::now(), &configured, &mut cache);
        assert!(native_ground_route(plain.snapshot.as_ref().unwrap(),[0.55,1.55,2.1],[3.05,1.55,2.1]));
        assert!(!native_ground_route(constrained.snapshot.as_ref().unwrap(),[0.55,1.55,2.1],[3.05,1.55,2.1]));
        assert!(Arc::ptr_eq(&physical, &crate::surface_map::tests::physical_snapshot(&cache).unwrap()));
        message.revision += 1;
        message.cloud.header.seq += 1;
        // Scan-only publication retains the existing receipt and evidence clock.
        let repeated = prepare_surface_map(message, Instant::now(), &configured, &mut cache);
        assert!(Arc::ptr_eq(
            constrained.snapshot.as_ref().unwrap(),
            repeated.snapshot.as_ref().unwrap()
        ));
    }

    #[test]
    fn committed_occupancy_revision_reuses_only_exact_virtual_mask_geometry() {
        let mut cache = SurfaceGeometryCache::new(config().geometry);
        let mut first = map_message(1, "mask-revision");
        first.virtual_obstacles = Some(virtual_mask(&first, true));
        let old = cache.build(&first).unwrap();
        let physical = crate::surface_map::tests::physical_snapshot(&cache).unwrap();
        let mut second = map_message(2, "mask-revision");
        second.revision = 2;
        second.virtual_obstacles = Some(virtual_mask(&second, true));
        let second = cache.source.message(&second);
        let repeated_mask = cache.build(&second).unwrap();
        assert!(Arc::ptr_eq(&physical, &crate::surface_map::tests::physical_snapshot(&cache).unwrap()));
        assert!(nuwax_nav_runtime::native_map::same_source_geometry(&old, &repeated_mask));
        assert_eq!(old.collision_revision(), Some(1));
        assert_eq!(repeated_mask.collision_revision(), Some(2));
        assert!(Arc::ptr_eq(&repeated_mask, &cache.build(&second).unwrap()));
        let mut third = map_message(3, "mask-revision");
        third.revision = 3;
        third.virtual_obstacles = Some(virtual_mask(&third, false));
        let cleared_mask = cache.build(&third).unwrap();
        assert!(!native_ground_route(&repeated_mask,[0.55,1.55,2.1],[3.05,1.55,2.1]));
        assert!(native_ground_route(&cleared_mask,[0.55,1.55,2.1],[3.05,1.55,2.1]));
    }



    #[test]
    fn generated_body_path_does_not_turn_quantization_duplicates_into_vertical_motion() {
        use nuwax_nav_runtime::NavPlanner;
        let message = map_message(1, "map");
        let goal = goal_for(&message, 1, [3.2, 1.55, 2.5]);
        let mut cache = SurfaceGeometryCache::new(config().geometry);
        let configured = config();
        let prepared = prepare_surface_map(message, Instant::now(), &configured, &mut cache);
        let surface = prepared.snapshot.unwrap();
        let mut start = pose_from_schema(&goal.goal).unwrap();
        start.pose.position.x = 0.55;
        let path = body_path(&surface, &start, &goal, &configured).unwrap();
        // 生产后台在控制交付前准备平面查询；测试也必须交付同一完整输入。
        let prepared = nuwax_nav_runtime::surface_changes::SurfaceMapUpdate::prepare(
            surface,
        ).unwrap();
        let mut follower = crate::static_map_follower(configured.follower).unwrap();
        follower
            .update_execution_map(nuwax_nav_runtime::ExecutionMap::SurfaceUpdate(prepared))
            .unwrap();
        follower.update_odometry(start.clone());
        follower
            .replace_execution_path(
                nuwax_nav_runtime::ExecutionPath::Surface(path.clone()),
                None,
                pose_from_schema(&goal.goal).unwrap(),
            )
            .unwrap();
        for pair in path.poses.windows(2) {
            let a = pair[0].pose.position;
            let b = pair[1].pose.position;
            assert!(a.x != b.x || a.y != b.y || a.z == b.z,
                "量化重复点不能构成纯竖向运动段");
        }
        let mut moving = false;
        for _ in 0..20 {
            std::thread::sleep(Duration::from_millis(2));
            start.stamp.nanos += 50_000_000;
            follower.update_odometry(start.clone());
            let step = follower.step();
            let nuwax_nav_runtime::PlannerStep::Command(twist) = step else {
                panic!("真实生成路径必须能启动运动: step={step:?} path={path:?}");
            };
            if twist != Twist2::ZERO { moving = true; break; }
        }
        assert!(moving, "作者A初始化后真实生成路径必须启动运动");
    }


    #[test]
    fn sparse_masks_keep_the_same_effective_sequence_and_clear_on_domain_change() {
        let mut order=SurfaceMapOrder::default();
        let mut full=map_message(1,"掩码等价");
        for k in 0..30 {
            full.revision=k+1;
            let mask=virtual_mask(&full,k>=7 && k<17);
            full.virtual_obstacles=Some(mask.clone());
            let mut sparse=full.clone();
            if ![0,7,10,17,20].contains(&k) { sparse.virtual_obstacles=None; }
            order.observe(&sparse);
            assert!(order.retain_mask(&mut sparse));
            let effective=sparse.virtual_obstacles.unwrap();
            assert_eq!((effective.info,effective.data),(mask.info,mask.data),"第{k}包有效掩码相同");
        }
        let mut other=map_message(1,"另一个会话");other.virtual_obstacles=None;
        assert_eq!(order.observe(&other),MapIngress::Replace);
        assert!(!order.retain_mask(&mut other));
        other.virtual_obstacles=Some(virtual_mask(&other,false));assert!(order.retain_mask(&mut other));
        other.cleared=true;assert_eq!(order.observe(&other),MapIngress::Clear);
        other.cleared=false;other.virtual_obstacles=None;order.observe(&other);
        assert!(!order.retain_mask(&mut other));
    }

    #[test]
    fn lost_mask_update_recovers_on_the_one_second_refresh_without_revision_continuity() {
        let mut order=SurfaceMapOrder::default();
        let mut first=map_message(1,"丢包恢复");order.observe(&first);assert!(order.retain_mask(&mut first));
        let changed=virtual_mask(&first,true);
        // 修订2携带变化掩码但丢失；后续省略包仍沿用旧掩码，修订不要求连续。
        for tick in 1..=10 {
            let mut packet=map_message(tick+2,"丢包恢复");
            packet.virtual_obstacles=if tick==10 {Some(changed.clone())} else {None};
            order.observe(&packet);assert!(order.retain_mask(&mut packet));
            let mask=packet.virtual_obstacles.unwrap();
            assert_eq!(mask.data.iter().any(|v|*v==100),tick==10,"第{}毫秒恢复状态",tick*100);
        }
    }

    #[tokio::test]
    async fn startup_without_mask_waits_until_a_packet_carries_one() {
        let mut harness=Harness::start().await;
        harness.feed.lock().unwrap().map.virtual_obstacles=None;
        tokio::time::sleep(Duration::from_millis(250)).await;
        let waiting=harness.hub.latest.lock().unwrap().clone().unwrap();
        assert!(waiting.awaiting_build);
        assert!(waiting.snapshot.err().unwrap().contains("等待本会话禁行掩码"));
        {
            let mut feed=harness.feed.lock().unwrap();
            feed.map.virtual_obstacles=Some(virtual_mask(&feed.map,false));
        }
        harness.wait_ready().await;
        assert!(harness.hub.latest.lock().unwrap().as_ref().unwrap().snapshot.is_ok());
        harness.shutdown().await;
    }

    fn advance_scan(message: &mut schema::NavigationMap3D) {
        message.revision += 1;
        message.cloud.header.seq = message.revision as i32;
    }

    fn advance_mask(message: &mut schema::NavigationMap3D, blocked: bool) {
        message.revision += 1;
        message.virtual_obstacles = Some(virtual_mask(message, blocked));
    }

    #[test]
    fn a_new_session_replaces_the_old_map_even_with_a_lower_revision() {
        let mut order = SurfaceMapOrder::default();
        assert_eq!(order.observe(&map_message(12, "旧会话")), MapIngress::Update);
        assert_eq!(order.observe(&map_message(1, "新会话")), MapIngress::Replace);
        assert_eq!(order.observe(&map_message(2, "新会话")), MapIngress::Update);
    }

    #[test]
    fn old_and_repeated_revisions_leave_the_current_map_in_place() {
        let mut order = SurfaceMapOrder::default();
        assert_eq!(order.observe(&map_message(3, "当前会话")), MapIngress::Update);
        assert_eq!(order.observe(&map_message(2, "当前会话")), MapIngress::Ignore);
        assert_eq!(order.observe(&map_message(3, "当前会话")), MapIngress::Ignore);
        assert_eq!(order.observe(&map_message(4, "当前会话")), MapIngress::Update);
    }

    #[test]
    fn clear_removes_the_current_map() {
        let mut order = SurfaceMapOrder::default();
        assert_eq!(order.observe(&map_message(3, "当前会话")), MapIngress::Update);
        let mut clear = map_message(4, "当前会话");
        clear.cleared = true;
        assert_eq!(order.observe(&clear), MapIngress::Clear);
        assert!(order.current.is_none());
        assert_eq!(order.observe(&map_message(1, "下一会话")), MapIngress::Update);
    }

    #[tokio::test]
    async fn map_hub_never_coalesces_a_clear_between_live_updates() {
        let hub = SurfaceMapHub::new(Arc::from("base_link"));
        let mut stream = hub.stream();
        let mut cache = SurfaceGeometryCache::new(config().geometry);
        let mut clear =
            prepare_surface_map(map_message(1, "map"), Instant::now(), &config(), &mut cache);
        clear.snapshot = Err("explicit clear".into());
        hub.publish(clear);
        hub.publish(prepare_surface_map(
            map_message(2, "map"),
            Instant::now(),
            &config(),
            &mut cache,
        ));
        let first = stream.next().await.unwrap().unwrap();
        let second = stream.next().await.unwrap().unwrap();
        assert!(matches!(first,GuardedMapFrame::Surface(update) if update.snapshot.is_err()));
        assert!(matches!(second,GuardedMapFrame::Surface(update) if update.snapshot.is_ok()));
        let other_hub = SurfaceMapHub::new(Arc::from("base_link"));
        let mut other = other_hub.stream();
        assert!(
            tokio::time::timeout(Duration::from_millis(20), other.next())
                .await
                .is_err(),
            "不同导航组合的地图通道不能互相污染"
        );
    }

    #[tokio::test]
    async fn map_hub_rejoins_current_complete_state_after_lag() {
        for cleared in [false, true] {
            let hub = SurfaceMapHub::new(Arc::from("base_link"));
            let mut slow = hub.stream();
            let mut cache = SurfaceGeometryCache::new(config().geometry);
            let template =
                prepare_surface_map(map_message(1, "map"), Instant::now(), &config(), &mut cache);
            let stamp = template.received_at;
            for revision in 1..=40 {
                let mut update = template.clone();
                update.authority.revision = revision;
                update.source_timestamp_ns = revision;
                update.change_basis = template.snapshot.as_ref().ok().cloned();
                update.geometry_changes = Arc::new(SurfaceGeometryChanges::Empty);
                if cleared && revision == 40 {
                    update.snapshot = Err("已清图".into());
                }
                hub.publish(update);
            }
            let GuardedMapFrame::Surface(resumed) = slow.next().await.unwrap().unwrap() else {
                panic!("重同步必须返回当前表面状态");
            };
            assert_eq!(resumed.authority.revision, 40);
            assert_eq!(resumed.source_timestamp_ns, 40);
            assert_eq!(resumed.received_at, stamp);
            assert!(resumed.change_basis.is_none());
            assert!(matches!(resumed.geometry_changes.as_ref(), SurfaceGeometryChanges::Unknown));
            assert_eq!(resumed.snapshot.is_err(), cleared);
            let mut next = template;
            next.authority.revision = 41;
            hub.publish(next);
            assert!(matches!(slow.next().await.unwrap().unwrap(),
                GuardedMapFrame::Surface(update) if update.authority.revision == 41));
        }
    }

    struct FeedState {
        source: FineFixtureSource,
        map: schema::NavigationMap3D,
        map_enabled: bool,
        frozen_pose_stamp: Option<i64>,
        integrate: bool,
        position: [f64; 3],
        yaw: f64,
        pitch: f64,
        last_published: Option<schema::NavigationMap3D>,
        map_update: Option<Box<dyn FnMut(&mut schema::NavigationMap3D) + Send>>,
    }

    struct Harness {
        transport: LcmTransport,
        planner_node: TaskChannels,
        hub: SurfaceMapHub,
        planner: Option<TaskThread>,
        executor: Option<TaskThread>,
        scheduler: NavSchedulerHandle,
        calls: Arc<Mutex<Vec<String>>>,
        paths: LcmFrameStream,
        feed: Arc<Mutex<FeedState>>,
        feeder: tokio::task::JoinHandle<()>,
    }

    impl Harness {
        async fn start() -> Self {
            Self::start_with_computer(Arc::new(|m,p,g,c,_rejected|body_path(m,p,g,c).map(SurfacePlan::complete))).await
        }

        async fn start_with_computer(computer: SurfacePathComputer) -> Self {
            Self::start_with_rate(computer,Duration::from_millis(25)).await
        }

        async fn start_with_rate(computer:SurfacePathComputer,feed_period:Duration)->Self {
            Self::start_with_config_rate(computer, feed_period, config()).await
        }

        async fn start_with_config_rate(computer:SurfacePathComputer,feed_period:Duration,
            configured: SurfaceNavigationConfig)->Self {
            // 使用现有真实通信夹具验证拥有方接线。
            Self::start_with_test_transport(computer, feed_period, configured, true).await
        }

        async fn start_with_test_transport(computer:SurfacePathComputer,feed_period:Duration,
            configured:SurfaceNavigationConfig,memq:bool)->Self {
            Self::start_with_components(computer, feed_period, configured, memq,
                None, nuwax_nav_runtime::SchedulerConfig::default()).await
        }

        async fn start_with_components(computer:SurfacePathComputer,feed_period:Duration,
            configured:SurfaceNavigationConfig,memq:bool,
            map_computer:Option<SurfaceMapComputer>,scheduler_config:nuwax_nav_runtime::SchedulerConfig)->Self {
            let (url,prefix) = if memq {
                ("memq://".to_string(), "/sf-soft-refresh".to_string())
            } else {
                let socket = std::net::UdpSocket::bind("127.0.0.1:0").unwrap();
                let port = socket.local_addr().unwrap().port();
                drop(socket);
                (format!("udpm://239.255.76.67:{port}?ttl=0"),format!("/sf{port}"))
            };
            let transport = LcmTransport::new_real(&url).unwrap();
            let topics = crate::topics::NavigationTopics {
                map: format!("{prefix}/0"), map_pose: format!("{prefix}/1"), goal: format!("{prefix}/2"),
                cancel: format!("{prefix}/3"), path: format!("{prefix}/4"), command: format!("{prefix}/5"),
                state: format!("{prefix}/6"), reached: format!("{prefix}/7"), stop: format!("{prefix}/8"),
                ..crate::topics::NavigationTopics::for_pipeline(crate::ProductionPipeline::Lio3D)
            };
            let planner_node = topics.planner(crate::ProductionPipeline::Lio3D);
            let scheduler_node = topics.scheduler(crate::ProductionPipeline::Lio3D);
            let paths = typed_stream(
                &transport,
                &planner_node.outputs[0],
                "nuwax_msgs.PathEnvelope",
            )
            .await
            .unwrap();
            let hub = SurfaceMapHub::new(Arc::from("base_link"));
            let map_computer = map_computer.unwrap_or_else(|| Arc::new(super::prepare_surface_map));
            let planner_transport = if memq {transport.clone()} else {LcmTransport::new_real(&url).unwrap()};
            let planner_hub = hub.clone();
            let planner_spec = planner_node.clone();
            let mut planner_config = configured.clone();
            // 测试原来分别构造两份配置；传入标定也不能暗中合并两端PCT拥有方。
            planner_config.planner = Arc::new(crate::surface_oriented::PctPlanner::default());
            let planner = spawn_task(
                "surface-real-lcm-test-planner",
                Box::new(move |shutdown, ready| {
                    Box::pin(run_surface_planner_with_computer(
                        planner_spec,
                        planner_hub,
                        planner_config,
                        planner_transport,
                        shutdown,
                        ready,
                        computer,
                        map_computer,
                    ))
                }),
            ).unwrap();
            let calls = Arc::new(Mutex::new(Vec::new()));
            let motion_calls = Arc::clone(&calls);
            let initial_position = [0.55, 1.55, 2.5];
            let fixture_geometry = configured.geometry.clone();
            let scheduler_transport = if memq {transport.clone()} else {LcmTransport::new_real(&url).unwrap()};
            let scheduler_hub = hub.clone();
            let scheduler_spec = scheduler_node.clone();
            let (sender, receiver) = std_mpsc::sync_channel(1);
            let executor = spawn_task(
                "surface-real-lcm-test-executor",
                Box::new(move |shutdown, ready| {
                    Box::pin(run_surface_scheduler_with_transport(scheduler_spec, scheduler_hub, scheduler_transport, shutdown, ready, configured.follower.max_observation_age_sec.map(Duration::from_secs_f64), None, async move {
                            // 此夹具发布完整静态地图，注册原帧接线由专门的流测试验证。
                            let mut local = crate::static_map_follower(configured.follower)?;
                            let pair=nuwax_nav_runtime::spawn_scheduler(nuwax_nav_runtime::NavScheduler::new(
                                RecordingMotion::new(motion_calls),local,scheduler_config)?);
                            sender.send(pair.0.clone()).unwrap();
                            Ok(pair)
                        }))
                }),
            ).unwrap();
            let scheduler = receiver.recv_timeout(Duration::from_secs(1)).unwrap();
            let feed = Arc::new(Mutex::new(FeedState {
                source: FineFixtureSource::new(fixture_geometry),
                map: map_message(1, "first-map"),
                map_enabled: true,
                frozen_pose_stamp: None,
                integrate: false,
                position: initial_position,
                yaw: 0.0,
                pitch: 0.0,
                last_published: None,
                map_update: None,
            }));
            let state = Arc::clone(&feed);
            let feed_transport = transport.clone();
            let feed_node = planner_node.clone();
            let control = scheduler.clone();
            let feeder = tokio::spawn(async move {
                let mut ticker = tokio::time::interval(feed_period);
                let mut count = 0;
                loop {
                    ticker.tick().await;
                    count += 1;
                    let now = current_unix_timestamp_ns().unwrap();
                    let (pose, map) = {
                        let mut state = state.lock().unwrap();
                        if state.integrate {
                            if let Some(twist) = control.status().last_applied_twist {
                                let yaw = state.yaw;
                                state.position[0] += twist.linear.x * yaw.cos() * 0.025;
                                state.position[1] += twist.linear.x * yaw.sin() * 0.025;
                                state.yaw += twist.angular_z * 0.025;
                            }
                        }
                        let yaw = Quaternion::from_yaw(state.yaw);
                        let (sp, cp) = (state.pitch * 0.5).sin_cos();
                        let q = Quaternion {x:-yaw.z*sp,y:yaw.w*sp,z:yaw.z*cp,w:yaw.w*cp};
                        let pose_stamp = state.frozen_pose_stamp.unwrap_or(now);
                        let pose = schema::PoseStamped {
                            header: schema::Header {
                                seq: count,
                                stamp_sec: (pose_stamp / 1_000_000_000) as i32,
                                stamp_nsec: (pose_stamp % 1_000_000_000) as i32,
                                frame_id: "map".into(),
                            },
                            pose: schema::Pose {
                                position: state.position,
                                orientation_xyzw: [q.x, q.y, q.z, q.w],
                            },
                        };
                        let map = if state.map_enabled && count % 4 == 1 {
                            state.map.revision += 1;




                            state.map.source_timestamp_ns = now;
                            state.map.cloud.header.seq = state.map.revision as i32;
                            state.map.cloud.header.stamp_sec = (now / 1_000_000_000) as i32;
                            state.map.cloud.header.stamp_nsec = (now % 1_000_000_000) as i32;
                            let map_revision = state.map.revision as i32;
                            if let Some(mask) = state.map.virtual_obstacles.as_mut() {
                                mask.header.seq = map_revision;
                                mask.header.stamp_sec = (now / 1_000_000_000) as i32;
                                mask.header.stamp_nsec = (now % 1_000_000_000) as i32;
                            }
                            if let Some(mut update) = state.map_update.take() {
                                update(&mut state.map);
                                state.map_update = Some(update);
                            }
                            let map = state.map.clone();
                            state.last_published = Some(map.clone());
                            Some(state.source.message(&map))
                        } else {
                            None
                        };
                        (pose, map)
                    };
                    publish_body(
                        &feed_transport,
                        &feed_node.inputs[1],
                        "geometry_msgs.PoseStamped",
                        schema::encode_pose_stamped_body(&pose).unwrap(),
                    )
                    .await
                    .unwrap();
                    if let Some(map) = map {
                        publish_body(
                            &feed_transport,
                            &feed_node.inputs[0],
                            "nuwax_msgs.NavigationMap3D",
                            schema::encode_navigation_map_3d_body(&map).unwrap(),
                        )
                        .await
                        .unwrap();
                    }
                }
            });
            Self {
                transport,
                planner_node,
                hub,
                planner: Some(planner),
                executor: Some(executor),
                scheduler,
                calls,
                paths,
                feed,
                feeder,
            }
        }

        async fn wait_ready(&self) {
            tokio::time::timeout(Duration::from_secs(3), async {
                while !self.scheduler.status().planner_inputs_fresh {
                    tokio::time::sleep(Duration::from_millis(10)).await;
                }
            })
            .await
            .expect("真实地图/机体输入未进入调度器");
        }

        async fn wait_controlling(&self) {
            tokio::time::timeout(Duration::from_secs(3), async {
                loop {
                    let state = self.scheduler.status();
                    if state.phase == SchedulerPhase::Controlling
                        && state.applied_commands > 0
                        && state
                            .last_applied_twist
                            .is_some_and(|twist| twist != Twist2::ZERO)
                    {
                        break;
                    }
                    tokio::time::sleep(Duration::from_millis(10)).await;
                }
            })
            .await
            .unwrap_or_else(|_| panic!("完整三维路径未实际执行: {:?}", self.scheduler.status()));
        }

        async fn wait_local_stop_or_reverse(&self) {
            tokio::time::timeout(Duration::from_secs(3), async {
                loop {
                    let status=self.scheduler.status();
                    let safe=status.last_applied_twist.is_some_and(|twist| {
                        (twist==Twist2::ZERO && status.message.contains("重规划"))
                            || (twist.linear.x<0. && twist.linear.x>=-0.04
                                && twist.linear.y==0. && twist.angular_z==0.)
                    });
                    if status.phase==SchedulerPhase::Controlling && safe {break;}
                    tokio::time::sleep(Duration::from_millis(10)).await;
                }
            }).await.unwrap_or_else(|_|panic!("物理占据后应停车重规划或执行已证明的低速倒退：{:?}",self.scheduler.status()));
        }

        async fn wait_local_zero(&self){
            tokio::time::timeout(Duration::from_secs(3),async{
                loop{let status=self.scheduler.status();
                    if status.phase==SchedulerPhase::Controlling && status.last_applied_twist==Some(Twist2::ZERO)
                        && status.message.contains("重规划"){break;}
                    tokio::time::sleep(Duration::from_millis(10)).await;
                }
            }).await.unwrap_or_else(|_|panic!("当拍检查受阻后应零速并请求局部规划：{:?}",self.scheduler.status()));
        }

        async fn wait_phase(&self, expected: SchedulerPhase) {
            tokio::time::timeout(Duration::from_secs(3), async {
                while self.scheduler.status().phase != expected {
                    tokio::time::sleep(Duration::from_millis(10)).await;
                }
            })
            .await
            .unwrap_or_else(|_| panic!("等待{expected:?}失败: {:?}", self.scheduler.status()));
        }

        async fn goal(&self, goal: &schema::NavigationGoal) {
            publish_body(
                &self.transport,
                &self.planner_node.inputs[2],
                "nuwax_msgs.NavigationGoal",
                schema::encode_navigation_goal_body(goal).unwrap(),
            )
            .await
            .unwrap();
        }
        async fn map(&self, map: &schema::NavigationMap3D) {
            let map = self.feed.lock().unwrap().source.message(map);
            publish_body(
                &self.transport,
                &self.planner_node.inputs[0],
                "nuwax_msgs.NavigationMap3D",
                schema::encode_navigation_map_3d_body(&map).unwrap(),
            )
            .await
            .unwrap();
        }
        async fn cancel(&self, goal: &schema::NavigationGoal) {
            publish_body(
                &self.transport,
                &self.planner_node.inputs[3],
                "nuwax_msgs.CancelNavigation",
                schema::encode_cancel_navigation_body(&cancel_for(goal)).unwrap(),
            )
            .await
            .unwrap();
        }
        async fn path_for(&mut self, goal: &schema::NavigationGoal) -> schema::PathEnvelope {
            tokio::time::timeout(Duration::from_secs(4), async {
                loop {
                    let frame = self.paths.next().await.unwrap().unwrap();
                    let path = schema::decode_path_envelope_body(&frame.payload).unwrap();
                    if path.session_id == goal.session_id && path.motion_generation == goal.motion_generation {
                        return path;
                    }
                }
            })
            .await
            .unwrap_or_else(|_| {
                panic!(
                    "真实planner没有发布路径 goal_key={:?} status={:?}",
                    goal.goal_key(),
                    self.scheduler.status()
                )
            })
        }
        async fn terminal(&self, expected: TerminalOutcome) {
            let started=Instant::now();
            let mut fencing=None;
            tokio::time::timeout(Duration::from_secs(8), async {
                while self.scheduler.status().last_terminal != Some(expected) {
                    if fencing.is_none() && self.scheduler.status().phase==SchedulerPhase::Cancelling {
                        fencing=Some(started.elapsed());
                    }
                    tokio::time::sleep(Duration::from_millis(10)).await;
                }
            })
            .await
            .unwrap_or_else(|_| panic!("等待终态{expected:?}失败 fencing={fencing:?}: {:?}", self.scheduler.status()));
            if expected==TerminalOutcome::Succeeded {eprintln!("真实通信到达与停车时序 elapsed={:?} fencing={fencing:?}",started.elapsed());}
        }
        async fn freeze_map(&self) -> schema::NavigationMap3D {
            self.feed.lock().unwrap().map_enabled = false;
            let last = self.feed.lock().unwrap().last_published.clone().unwrap();
            tokio::time::timeout(Duration::from_secs(1), async {
                while self
                    .hub
                    .latest
                    .lock()
                    .unwrap()
                    .as_ref()
                    .map(|update| update.authority.revision)
                    != Some(last.revision)
                {
                    tokio::time::sleep(Duration::from_millis(5)).await;
                }
            })
            .await
            .unwrap();
            last
        }
        async fn shutdown(&mut self) {
            self.feeder.abort();
            let _ = (&mut self.feeder).await;
            if let Some(mut executor) = self.executor.take() {
                executor.shutdown().unwrap();
                assert!(!executor.is_running().unwrap());
            }
            if let Some(mut planner) = self.planner.take() {
                planner.shutdown().unwrap();
                assert!(!planner.is_running().unwrap());
            }
        }
    }
    impl Drop for Harness {
        fn drop(&mut self) {
            self.feeder.abort();
            if let Some(mut owner) = self.executor.take() {
                let _ = owner.shutdown();
            }
            if let Some(mut owner) = self.planner.take() {
                let _ = owner.shutdown();
            }
        }
    }

    #[tokio::test]
    async fn continuous_inputs_do_not_starve_path_generation() {
        let mut harness=Harness::start_with_rate(Arc::new(|m,p,g,c,_rejected|body_path(m,p,g,c).map(SurfacePlan::complete)),Duration::from_micros(100)).await;
        harness.wait_ready().await;
        let goal=goal_for(&harness.feed.lock().unwrap().map,1,[1.55,1.55,2.5]);
        let started=Instant::now();harness.goal(&goal).await;
        tokio::time::timeout(Duration::from_millis(500),harness.path_for(&goal)).await
            .expect("连续输入不能阻止路径生成");
        eprintln!("持续输入到路径交付 {:?}",started.elapsed());
        harness.cancel(&goal).await;harness.terminal(TerminalOutcome::Cancelled).await;
        harness.shutdown().await;
    }

    #[tokio::test]
    async fn surface_execution_pauses_when_pose_freezes_and_resumes_after_fresh_pose() {
        let mut harness = Harness::start().await;
        harness.wait_ready().await;
        let goal = goal_for(&harness.feed.lock().unwrap().map, 1, [3.2, 1.55, 2.5]);
        harness.goal(&goal).await;
        harness.wait_controlling().await;
        let frozen = harness.scheduler.status().pose_source_timestamp_ns;
        harness.feed.lock().unwrap().frozen_pose_stamp = Some(frozen);
        let started = Instant::now();
        tokio::time::timeout(Duration::from_secs(2), async {
            loop {
                let status = harness.scheduler.status();
                if !status.planner_inputs_fresh && status.last_applied_twist == Some(Twist2::ZERO) { break; }
                tokio::time::sleep(Duration::from_millis(10)).await;
            }
        }).await.expect("冻结位姿必须在原期限内停车等待");
        let stopped = harness.scheduler.status();
        assert!(started.elapsed() < Duration::from_secs(2));
        assert_eq!(stopped.pose_source_timestamp_ns, frozen);
        assert!(!stopped.planner_inputs_fresh);
        assert_eq!(stopped.last_applied_twist, Some(Twist2::ZERO));

        tokio::time::sleep(Duration::from_millis(150)).await;
        assert_eq!(harness.scheduler.status().last_applied_twist, Some(Twist2::ZERO),
            "持续新地图不能替代被冻结的位姿");
        harness.feed.lock().unwrap().frozen_pose_stamp = None;
        harness.wait_controlling().await;
        assert_eq!(harness.scheduler.status().session_id.as_deref(), Some(goal.session_id.as_str()));
        harness.cancel(&goal).await;
        harness.terminal(TerminalOutcome::Cancelled).await;
        harness.shutdown().await;
    }

    #[tokio::test]
    async fn fresh_geometry_retires_old_search_and_delivers_current_path() {
        use std::sync::atomic::{AtomicBool,AtomicUsize,Ordering as Order};
        let entered=Arc::new(AtomicBool::new(false));let retired=Arc::new(AtomicBool::new(false));
        let calls=Arc::new(AtomicUsize::new(0));
        let (a,b,c)=(Arc::clone(&entered),Arc::clone(&retired),Arc::clone(&calls));
        let computer:SurfacePathComputer=Arc::new(move |map,pose,goal,config, _rejected| {
            if c.fetch_add(1,Order::SeqCst)==0 {
                a.store(true,Order::SeqCst);
                while !config.planning_cancelled.as_ref().unwrap().load(Order::Relaxed) {
                    std::thread::sleep(Duration::from_millis(1));
                }
                b.store(true,Order::SeqCst);
                return Err(module_error("test old search","已被新图路线退休"));
            }
            body_path(map,pose,goal,config).map(SurfacePlan::complete)
        });
        let mut harness=Harness::start_with_computer(computer).await;
        harness.wait_ready().await;
        let goal=goal_for(&harness.feed.lock().unwrap().map,1,[3.2,1.55,2.5]);
        harness.goal(&goal).await;
        tokio::time::timeout(Duration::from_secs(2),async {
            while !entered.load(Order::SeqCst) {tokio::time::sleep(Duration::from_millis(5)).await;}
        }).await.unwrap();
        let started=Instant::now();
        {
            let mut feed=harness.feed.lock().unwrap();
            for value in [3.55_f32,0.55,2.35] {feed.map.cloud.data.extend_from_slice(&value.to_le_bytes());}
            feed.map.cloud.width+=1;feed.map.cloud.row_step+=12;
        }
        let path=tokio::time::timeout(Duration::from_secs(2),harness.path_for(&goal)).await
            .expect("新图可执行路线不得等待旧搜索");
        eprintln!("新图跨过慢搜索交付路径：{:?}",started.elapsed());
        assert!(!path.path.poses.is_empty());
        tokio::time::timeout(Duration::from_secs(1),async {
            while !retired.load(Order::SeqCst) {tokio::time::sleep(Duration::from_millis(5)).await;}
        }).await.expect("旧搜索必须收到明确取消");
        harness.wait_controlling().await;
        assert_eq!(harness.scheduler.status().path_revision,path.path_revision as u64);
        harness.cancel(&goal).await;harness.terminal(TerminalOutcome::Cancelled).await;
        harness.shutdown().await;
    }

    #[tokio::test]
    async fn continuous_geometry_updates_cannot_starve_a_slow_search() {
        use std::sync::atomic::{AtomicBool,AtomicUsize,Ordering as Order};
        // 每次搜索都比几何更新间隔慢；被新几何退休一次后，下一次搜索必须算完并交付。
        let retired=Arc::new(AtomicUsize::new(0));let counted=Arc::clone(&retired);
        let computer:SurfacePathComputer=Arc::new(move |map,pose,goal,config, _rejected| {
            let deadline=Instant::now()+Duration::from_millis(250);
            while Instant::now()<deadline {
                if config.planning_cancelled.as_ref().is_some_and(|flag|flag.load(Order::Relaxed)) {
                    counted.fetch_add(1,Order::SeqCst);
                    return Err(module_error("test slow search","已被新几何退休"));
                }
                std::thread::sleep(Duration::from_millis(2));
            }
            body_path(map,pose,goal,config).map(SurfacePlan::complete)
        });
        let mut harness=Harness::start_with_computer(computer).await;
        harness.wait_ready().await;
        let running=Arc::new(AtomicBool::new(true));
        let (feed,keep)=(Arc::clone(&harness.feed),Arc::clone(&running));
        // 远离路线的新增点只改变几何，不改变可达性。
        let mutator=tokio::spawn(async move {
            let mut index=0_u32;
            while keep.load(Order::SeqCst) {
                {
                    let mut feed=feed.lock().unwrap();
                    for value in [-3.0_f32-0.05*(index%40) as f32,-3.0,0.05] {feed.map.cloud.data.extend_from_slice(&value.to_le_bytes());}
                    feed.map.cloud.width+=1;feed.map.cloud.row_step+=12;
                }
                index+=1;
                tokio::time::sleep(Duration::from_millis(40)).await;
            }
        });
        let goal=goal_for(&harness.feed.lock().unwrap().map,1,[3.2,1.55,2.5]);
        harness.goal(&goal).await;
        let path=tokio::time::timeout(Duration::from_secs(3),harness.path_for(&goal)).await
            .expect("持续建图时搜索被反复退休，路线永远不交付");
        assert!(!path.path.poses.is_empty());
        assert!(retired.load(Order::SeqCst)<=1,"连续退休了{}次",retired.load(Order::SeqCst));
        running.store(false,Order::SeqCst);
        mutator.await.unwrap();
        harness.cancel(&goal).await;harness.terminal(TerminalOutcome::Cancelled).await;
        harness.shutdown().await;
    }

    fn remove_gap(map:&mut schema::NavigationMap3D) {
        map.cloud.data=map.cloud.data.chunks_exact(12).filter(|bytes| {
            let x=f32::from_le_bytes(bytes[0..4].try_into().unwrap());
            x<1.8 || x>=2.6
        }).flat_map(|bytes|bytes.iter().copied()).collect();
        map.cloud.width=(map.cloud.data.len()/12) as i32;
        map.cloud.row_step=map.cloud.data.len() as i32;
    }

    async fn progressive_harness() -> Harness {
        let harness=Harness::start_with_computer(Arc::new(body_path_progressive)).await;
        { let mut feed=harness.feed.lock().unwrap();remove_gap(&mut feed.map); }
        harness.wait_ready().await;
        harness
    }

    #[tokio::test]
    async fn progressive_gap_preserves_goal_then_new_ground_switches_to_complete_and_arrives() {
        let mut harness=progressive_harness().await;
        let mut options=nuwax_nav_types_messages::GoalOptions::default();options.position_tolerance_m=0.12;
        let goal=goal_for_with_options(&harness.feed.lock().unwrap().map,1,[3.2,1.55,2.45],options);
        harness.goal(&goal).await;
        let partial=harness.path_for(&goal).await;
        assert_eq!(partial.route_kind,1,"缺口不能得到完整路线");
        assert!(partial.path.poses.iter().all(|pose|pose.pose.position[0]<1.8),"未知地面不能进入路径");
        harness.wait_controlling().await;
        assert_eq!(harness.scheduler.status().last_terminal,None);
        assert!(harness.scheduler.status().message.contains("逐步逼近"));
        let end=partial.path.poses.last().unwrap().pose.position;
        {
            let mut feed=harness.feed.lock().unwrap();
            feed.position=end;
            // 模拟已走到逼近端；此刻仍保留原目标。随后同域地图真实补齐缺口。
        }
        tokio::time::sleep(Duration::from_millis(200)).await;
        assert_eq!(harness.scheduler.status().last_terminal,None,"走完逼近段不能报告成功");
        { let mut feed=harness.feed.lock().unwrap();let restored=map_message(1,"first-map");
            feed.map.cloud.data=restored.cloud.data;feed.map.cloud.width=restored.cloud.width;
            feed.map.cloud.row_step=restored.cloud.row_step;
        }
        let complete=harness.path_for(&goal).await;
        assert_eq!(complete.route_kind,0);
        assert_eq!(complete.goal_key(),partial.goal_key());
        assert!(complete.path_revision>partial.path_revision);
        assert!((complete.path.poses.last().unwrap().pose.position[0]-3.2).abs()<1e-6);
        {let mut feed=harness.feed.lock().unwrap();feed.position=[3.2,1.55,2.45];}
        harness.terminal(TerminalOutcome::Succeeded).await;
        assert_eq!(harness.scheduler.status().last_applied_twist,Some(Twist2::ZERO));
        harness.shutdown().await;
    }

    #[tokio::test]
    async fn progressive_permanent_gap_fails_with_nearest_point_and_distance() {
        let mut harness=progressive_harness().await;
        let goal=goal_for(&harness.feed.lock().unwrap().map,1,[3.2,1.55,2.45]);
        harness.goal(&goal).await;
        let partial=harness.path_for(&goal).await;
        assert_eq!(partial.route_kind,1);
        harness.wait_controlling().await;
        harness.feed.lock().unwrap().position=partial.path.poses.last().unwrap().pose.position;
        harness.terminal(TerminalOutcome::PlannerFailed).await;
        let state=harness.scheduler.status();
        assert!(state.message.contains("最近可达点="),"{state:?}");
        assert!(state.message.contains("距目标三维距离="));
        assert!(state.message.contains("无进展重规划3次"));

        assert_eq!(state.last_applied_twist,Some(Twist2::ZERO));
        harness.shutdown().await;
    }

    #[tokio::test]
    async fn approach_endpoint_inside_goal_tolerance_executes_as_complete_and_arrives() {
        let computer: SurfacePathComputer = Arc::new(|map, pose, goal, config, _rejected| {
            let mut endpoint = goal.clone();
            endpoint.goal.pose.position[0] -= 0.10;
            endpoint.goal.pose.position[2] += 0.05;
            Ok(SurfacePlan { path: body_path(map, pose, &endpoint, config)?,
                kind: nuwax_nav_runtime::RouteKind::Approach, resolution: 0.1 })
        });
        let mut harness = Harness::start_with_computer(computer).await;
        harness.wait_ready().await;
        let goal = goal_for(&harness.feed.lock().unwrap().map, 1, [1.15, 1.55, 2.5]);
        harness.goal(&goal).await;
        let route = harness.path_for(&goal).await;
        assert_eq!(route.route_kind, 0, "端点满足平面及高度容差时按完整路线交付");
        harness.wait_controlling().await;
        assert_eq!(harness.scheduler.status().last_terminal, None, "路线接纳不能替代实测到达");
        harness.feed.lock().unwrap().position = route.path.poses.last().unwrap().pose.position;
        // 接纳路线不能代替到达。实际位姿到了端点，且已满足原目标容差后直接完成。
        harness.terminal(TerminalOutcome::Succeeded).await;
        let status = harness.scheduler.status();
        assert_eq!(status.last_applied_twist, Some(Twist2::ZERO));
        harness.shutdown().await;
    }

    #[tokio::test]
    async fn n6_first_short_approach_is_published_and_executes_before_stagnation() {
        let computer: SurfacePathComputer = Arc::new(|map, pose, goal, config, _rejected| {
            let mut endpoint = goal.clone();
            endpoint.goal.pose.position[0] = 0.75;
            Ok(SurfacePlan {
                path: body_path(map, pose, &endpoint, config)?,
                kind: nuwax_nav_runtime::RouteKind::Approach,
                resolution: 0.1,
            })
        });
        let mut harness = Harness::start_with_computer(computer).await;
        harness.wait_ready().await;
        let goal = goal_for(&harness.feed.lock().unwrap().map, 1, [3.2, 1.55, 2.45]);
        harness.goal(&goal).await;
        let route = harness.path_for(&goal).await;
        assert_eq!(route.route_kind, 1);
        let start = route.path.poses.first().unwrap().pose.position;
        let endpoint = route.path.poses.last().unwrap().pose.position;
        let target = Point3::new(3.2, 1.55, 2.45);
        let improvement = Point3::new(start[0], start[1], start[2]).distance(target)
            - Point3::new(endpoint[0], endpoint[1], endpoint[2]).distance(target);
        assert!(improvement > 0. && improvement < 0.25, "首段改善={improvement}");
        harness.wait_controlling().await;
        // 位姿尚未到旧端点，不得把提前搜索的无改善计成已执行停滞。
        tokio::time::sleep(Duration::from_millis(1200)).await;
        assert_eq!(harness.scheduler.status().last_terminal, None);
        harness.cancel(&goal).await;
        harness.terminal(TerminalOutcome::Cancelled).await;
        harness.shutdown().await;
    }

    #[tokio::test]
    async fn progressive_no_initial_advance_fails_and_cancellation_still_fences() {
        let mut harness=progressive_harness().await;
        harness.feed.lock().unwrap().position=[1.75,1.55,2.45];
        tokio::time::sleep(Duration::from_millis(100)).await;
        let goal=goal_for(&harness.feed.lock().unwrap().map,1,[3.2,1.55,2.45]);
        harness.goal(&goal).await;
        assert_eq!(harness.path_for(&goal).await.route_kind,1,"首次逼近必须先交付");
        harness.terminal(TerminalOutcome::PlannerFailed).await;
        assert!(harness.scheduler.status().message.contains("最近可达点="));
        assert!(harness.scheduler.status().message.contains("无进展重规划3次"));
        let changed_after=current_unix_timestamp_ns().unwrap();
        harness.feed.lock().unwrap().position=[0.55,1.55,2.5];
        tokio::time::timeout(Duration::from_secs(1),async {
            while harness.scheduler.status().pose_source_timestamp_ns<=changed_after {
                tokio::time::sleep(Duration::from_millis(5)).await;
            }
        }).await.expect("新目标前等待当前位置进入原输入通道");
        let next=goal_for(&harness.feed.lock().unwrap().map,2,[3.2,1.55,2.45]);
        harness.goal(&next).await;
        assert_eq!(harness.path_for(&next).await.route_kind,1);
        harness.cancel(&next).await;harness.terminal(TerminalOutcome::Cancelled).await;

        harness.shutdown().await;
    }

    #[tokio::test]
    async fn failed_global_search_is_rate_limited_and_never_labels_a_prefix_complete() {
        use std::sync::atomic::{AtomicUsize, Ordering};
        let calls = Arc::new(AtomicUsize::new(0));
        let counter = Arc::clone(&calls);
        let computer: SurfacePathComputer = Arc::new(move |_, _, _, _, _rejected| {
            counter.fetch_add(1, Ordering::SeqCst);
            Err(module_error("test global search", "目标没有完整路线"))
        });
        let mut harness = Harness::start_with_computer(computer).await;
        harness.wait_ready().await;
        let goal = goal_for(&harness.feed.lock().unwrap().map, 1, [8.0, 1.55, 2.5]);
        harness.goal(&goal).await;
        assert!(tokio::time::timeout(Duration::from_millis(1300), harness.paths.next()).await.is_err(),
            "无可达逼近结果的失败搜索不能发布半截路线，更不能标为完整路线");
        assert_eq!(calls.load(Ordering::SeqCst), 1, "同图无路不能持续占用处理器重试");
        harness.feed.lock().unwrap().position[0] += 0.1;
        tokio::time::timeout(Duration::from_secs(2), async {
            while calls.load(Ordering::SeqCst) < 2 { tokio::time::sleep(Duration::from_millis(20)).await; }
        }).await.expect("实际位姿改变后仍保留重试能力");
        harness.cancel(&goal).await;
        harness.terminal(TerminalOutcome::Cancelled).await;
        harness.shutdown().await;
    }

    #[tokio::test]
    async fn blocked_planning_keeps_inputs_fresh_and_cancellation_retires_late_result() {
        use std::sync::atomic::{AtomicBool,Ordering as AtomicOrdering};
        let entered=Arc::new(AtomicBool::new(false));
        let release=Arc::new(AtomicBool::new(false));
        let observed_cancel=Arc::new(AtomicBool::new(false));
        let cancelled=Arc::clone(&observed_cancel);
        let started=Arc::clone(&entered);let resume=Arc::clone(&release);
        let computer:SurfacePathComputer=Arc::new(move |map,pose,goal,config, _rejected| {
            if !started.swap(true,AtomicOrdering::SeqCst) {
                let deadline=std::time::Instant::now()+Duration::from_secs(2);
                while !resume.load(AtomicOrdering::SeqCst) && std::time::Instant::now()<deadline {
                    if config.planning_cancelled.as_ref().is_some_and(|flag|flag.load(AtomicOrdering::Relaxed)) {
                        cancelled.store(true,AtomicOrdering::SeqCst);
                        break;
                    }
                    std::thread::sleep(Duration::from_millis(5));
                }
            }
            body_path(map,pose,goal,config).map(SurfacePlan::complete)
        });
        let mut harness=Harness::start_with_computer(computer).await;
        harness.wait_ready().await;
        let first=goal_for(&harness.feed.lock().unwrap().map,1,[1.55,1.55,2.5]);
        harness.goal(&first).await;
        tokio::time::timeout(Duration::from_secs(2),async {
            while !entered.load(AtomicOrdering::SeqCst) { tokio::time::sleep(Duration::from_millis(5)).await; }
        }).await.expect("路径计算未启动");
        tokio::time::sleep(Duration::from_millis(650)).await;
        assert!(harness.scheduler.status().planner_inputs_fresh,"长计算不能令持续输入的地图超时");
        // 同图不再重复启动快速搜索；全局仍在计算时取消，不能先等待它结束。
        assert!(harness.paths.next().now_or_never().is_none());
        harness.cancel(&first).await;
        tokio::time::timeout(Duration::from_millis(300),harness.terminal(TerminalOutcome::Cancelled))
            .await.expect("取消被长计算阻塞");
        tokio::time::timeout(Duration::from_millis(300),async {
            while !observed_cancel.load(AtomicOrdering::SeqCst) {tokio::time::sleep(Duration::from_millis(5)).await;}
        }).await.expect("后台计算未接收取消信号");
        release.store(true,AtomicOrdering::SeqCst);
        assert!(tokio::time::timeout(Duration::from_millis(150),harness.paths.next()).await.is_err(),
            "被取消目标的迟到路径不能发布");
        let second=goal_for(&harness.feed.lock().unwrap().map,2,[1.55,1.55,2.5]);
        harness.goal(&second).await;
        harness.path_for(&second).await;
        harness.wait_controlling().await;
        harness.cancel(&second).await;
        harness.terminal(TerminalOutcome::Cancelled).await;
        harness.shutdown().await;
    }

    #[tokio::test]
    async fn real_lcm_surface_chain_preserves_height_replans_and_retires_completed_goals() {
        let mut harness = Harness::start().await;
        let mut states = typed_stream(
            &harness.transport,
            &harness.planner_node.inputs[4],
            "nuwax_msgs.NavigationStatus",
        )
        .await
        .unwrap();
        harness.wait_ready().await;
        let first = goal_for(&harness.feed.lock().unwrap().map, 1, [1.55, 1.55, 2.5]);
        harness.goal(&first).await;
        let path = harness.path_for(&first).await;
        assert!(path
            .path
            .poses
            .iter()
            .all(|pose| (pose.pose.position[2] - 2.5).abs() < 0.11));
        let end=&path.path.poses.last().unwrap().pose;
        assert_eq!(&end.position[..2],&first.goal.pose.position[..2]);
        assert!((end.position[2]-first.goal.pose.position[2]).abs()<first.options().position_tolerance_m);
        assert_eq!(end.orientation_xyzw,first.goal.pose.orientation_xyzw);
        harness.goal(&first).await;
        harness.wait_controlling().await;
        // 重复目标和新鲜度更新均不产生新路线，避免反复安装网格接续段。
        assert!(tokio::time::timeout(Duration::from_millis(250), harness.paths.next()).await.is_err());
        assert_eq!(harness.scheduler.status().path_revision, u64::try_from(path.path_revision).unwrap());
        // 新路线安装后迟到的旧版等待帧不得重新发布相同路线。
        replan_feedback_tests::inject_refusal(&harness,&first,&path).await;
        let replacement=harness.path_for(&first).await;
        assert!(replacement.path_revision>path.path_revision);
        harness.wait_controlling().await;
        replan_feedback_tests::inject_refusal(&harness,&first,&path).await;
        assert!(tokio::time::timeout(Duration::from_millis(250),harness.paths.next()).await.is_err(),
            "旧版等待不得打断最新路径");
        harness.feed.lock().unwrap().integrate = true;
        harness.terminal(TerminalOutcome::Succeeded).await;
        // 到达后调度器释放租约，再发布带身份的终态。
        let published_terminal = tokio::time::timeout(Duration::from_secs(1), async {
            loop {
                let frame = states.next().await.unwrap().unwrap();
                let state = schema::decode_navigation_status_body(&frame.payload).unwrap();
                if state_matches_goal(&state, &first) && state.state == 3 {
                    break state;
                }
            }
        })
        .await
        .expect("真实执行拥有方必须发布原目标的成功及租约释放回执");
        let terminal_observed_ns =
            published_terminal.stamp_sec * 1_000_000_000 + i64::from(published_terminal.stamp_nsec);

        while harness.paths.next().now_or_never().is_some() {}
        harness.goal(&first).await;
        if let Ok(Some(frame)) =
            tokio::time::timeout(Duration::from_millis(250), harness.paths.next()).await
        {
            let path = schema::decode_path_envelope_body(&frame.unwrap().payload).unwrap();
            panic!(
                "终态后收到路径：sealed={} terminal_observed={} delta_ns={} revision={}",
                (i64::from(path.path.header.stamp_sec) * 1_000_000_000 + i64::from(path.path.header.stamp_nsec)),
                terminal_observed_ns,
                (i64::from(path.path.header.stamp_sec) * 1_000_000_000 + i64::from(path.path.header.stamp_nsec)) - terminal_observed_ns,
                path.path_revision
            );
        }
        let next = goal_for(&harness.feed.lock().unwrap().map, 2, [3.2, 1.55, 2.5]);
        harness.feed.lock().unwrap().integrate = false;
        harness.goal(&next).await;
        harness.path_for(&next).await;
        harness.cancel(&next).await;
        harness.terminal(TerminalOutcome::Cancelled).await;
        assert!(harness
            .calls
            .lock()
            .unwrap()
            .iter()
            .any(|call| call.starts_with("release:")));
        harness.shutdown().await;
    }

    #[tokio::test]
    async fn pending_surface_goal_remains_cancellable_after_map_build_failure() {
        for awaiting_build in [true, false] {
        let mut harness = Harness::start().await;
        harness.wait_ready().await;
        let mut future_map = harness.freeze_map().await;
        future_map.revision += 100;
        // 新目标信封不携带地图提交身份；由真实输入来源的构建状态建立等待。
        harness.hub.publish(PreparedSurfaceMap {
            authority: map_authority(&future_map),
            source_timestamp_ns: future_map.source_timestamp_ns,
            received_at: Instant::now(),
            awaiting_build: true,
            snapshot: Err("等待精细地图构建".into()),
            change_basis: None, geometry_changes: Arc::new(SurfaceGeometryChanges::Unknown),
        });
        tokio::time::timeout(Duration::from_secs(2), async {
            let mut status=harness.scheduler.subscribe_status();
            while status.borrow().planner_inputs_fresh { status.changed().await.unwrap(); }
        }).await.expect("地图来源暂缺必须进入等待输入");
        let goal = goal_for(&future_map, 1, [1.55, 1.55, 2.5]);
        harness.goal(&goal).await;
        tokio::time::sleep(Duration::from_millis(80)).await;
        assert!(harness.calls.lock().unwrap().is_empty());
        // 精细地图补取失败不能删除已经受理、尚未取得运动租约的目标身份。
        harness.hub.publish(PreparedSurfaceMap {
            authority: map_authority(&future_map),
            source_timestamp_ns: future_map.source_timestamp_ns,
            received_at: Instant::now(),
            awaiting_build,
            snapshot: Err("模拟精细地图补取失败".into()),
            change_basis: None, geometry_changes: Arc::new(SurfaceGeometryChanges::Unknown),
        });
        tokio::time::sleep(Duration::from_millis(80)).await;
        {
            let mut feed = harness.feed.lock().unwrap();
            feed.map = future_map;
            feed.map_enabled = true;
        }
        harness.wait_ready().await;
        // 构建失败不再废弃尚未取得租约的最新目标；真实输入恢复后继续执行。
        harness.wait_controlling().await;
        let mut states=typed_stream(&harness.transport,&harness.planner_node.inputs[4],"nuwax_msgs.NavigationStatus").await.unwrap();
        harness.cancel(&goal).await;
        tokio::time::timeout(Duration::from_secs(8), async {
            loop {
                let frame=states.next().await.unwrap().unwrap();
                let state=schema::decode_navigation_status_body(&frame.payload).unwrap();
                if state.session_id==goal.session_id && state.goal_status==schema::NAVIGATION_GOAL_STATUS_CANCELLED {
                    assert_eq!(state.state,0);
                    break;
                }
            }
        }).await.expect("原状态通道必须回报已取消的目标");
        harness.terminal(TerminalOutcome::Cancelled).await;
        assert!(harness.calls.lock().unwrap().iter().any(|call|call.starts_with("release:")));
        harness.feed.lock().unwrap().map_enabled = true;
        harness.wait_ready().await;
        let next = goal_for(&harness.feed.lock().unwrap().map, 2, [1.55, 1.55, 2.5]);
        harness.goal(&next).await;
        harness.path_for(&next).await;
        harness.cancel(&next).await;
        harness.terminal(TerminalOutcome::Cancelled).await;
        harness.shutdown().await;
        }
    }

    #[tokio::test]
    async fn cleared_recent_cloud_requests_replan_before_waiting_for_fresh_cloud() {
        let mut harness = Harness::start().await;
        harness.wait_ready().await;
        let goal = goal_for(&harness.feed.lock().unwrap().map, 1, [3.2, 1.55, 2.5]);
        harness.goal(&goal).await;
        harness.path_for(&goal).await;
        harness.wait_controlling().await;
        let source = harness.hub.latest.lock().unwrap().as_ref().unwrap().snapshot.as_ref().unwrap().clone();
        let mut recent = RecentSourceState::new(None);
        recent.attach_terrain(source);
        let packet = nuwax_codec::lcm::recent_cloud::RecentCloud3D {
            session_id: "first-map".into(), sequence: 99, cloud: None,
            registration: None, ground_point_indices: Vec::new(),
        };
        recent.consume(&nuwax_codec::lcm::recent_cloud::encode_body(&packet).unwrap(), None, &harness.scheduler).await.unwrap();
        tokio::time::timeout(Duration::from_millis(250), async {
            loop {
                let state = harness.scheduler.status();
                if state.surface_replan_feedback.as_ref().is_some_and(|f|
                    f.zero_sent_rejection && f.rejection_reason.as_deref() == Some("地图已校正，重新规划路线")) {
                    assert_eq!(state.phase, SchedulerPhase::AwaitingPath);
                    assert_eq!(state.last_applied_twist, Some(Twist2::ZERO));
                    break;
                }
                tokio::time::sleep(Duration::from_millis(1)).await;
            }
        }).await.expect("清空近期包后的下一拍必须先请求全局重规划");
        harness.cancel(&goal).await;
        harness.terminal(TerminalOutcome::Cancelled).await;
        harness.shutdown().await;
    }

    #[tokio::test]
    async fn distant_route_changes_replan_locally_without_replacing_global_route() {
        let starts = Arc::new(Mutex::new(Vec::new()));
        let captured = Arc::clone(&starts);
        let computer: SurfacePathComputer = Arc::new(move |map, pose, goal, config, _rejected| {
            captured.lock().unwrap().push(pose.pose.position.x);
            body_path(map, pose, goal, config).map(SurfacePlan::complete)
        });
        let mut harness = Harness::start_with_computer(computer).await;
        harness.wait_ready().await;
        let goal = goal_for(&harness.feed.lock().unwrap().map, 1, [3.2, 1.55, 2.5]);
        harness.goal(&goal).await;
        harness.path_for(&goal).await;
        harness.wait_controlling().await;
        {
            let mut feed = harness.feed.lock().unwrap();
            // 完整路线远端被真实障碍占据，当前局部前方仍可持续前进。
            for value in [1.85_f32, 1.55, 2.5] { feed.map.cloud.data.extend_from_slice(&value.to_le_bytes()); }
            feed.map.cloud.width += 1;
            feed.map.cloud.row_step += 12;
        }
        assert!(tokio::time::timeout(Duration::from_millis(450), harness.paths.next()).await.is_err());
        assert_eq!(starts.lock().unwrap().len(), 1, "新图不能触发全程重复检查和搜索");
        harness.feed.lock().unwrap().position[0] = 1.85;
        harness.wait_local_stop_or_reverse().await;
        assert_eq!(starts.lock().unwrap().len(),1,"局部受阻由局部规划线程处理，保留全局路线身份");
        assert_eq!(harness.scheduler.status().path_revision,1);
        assert!(harness.scheduler.status().pose_source_timestamp_ns>0);
        harness.cancel(&goal).await;
        harness.terminal(TerminalOutcome::Cancelled).await;
        harness.shutdown().await;
    }

    #[tokio::test]
    async fn stopped_scan_with_no_reverse_can_book_a_route_around_a_new_door_obstacle() {
        // 封门后的横向出口在局部窗口之外，但完整地图上仍能绕过去。
        let mut configured = config();
        configured.follower.scan.planning_horizon = 0.65;
        let mut harness = Harness::start_with_config_rate(
            Arc::new(body_path_progressive), Duration::from_millis(25), configured,
        ).await;
        harness.wait_ready().await;
        let mut options = nuwax_nav_types_messages::GoalOptions::default();
        options.allow_reverse = false;
        let goal = goal_for_with_options(&harness.feed.lock().unwrap().map, 1, [3.2, 1.55, 2.5], options);
        harness.goal(&goal).await;
        let original = harness.path_for(&goal).await;
        harness.wait_controlling().await;
        harness.feed.lock().unwrap().integrate = true;
        tokio::time::timeout(Duration::from_secs(10), async {
            loop {
                if harness.feed.lock().unwrap().position[0] >= 1.0 { break; }
                tokio::time::sleep(Duration::from_millis(25)).await;
            }
        }).await.expect("关门前必须已有真实控制采样和模拟平移");
        {
            let mut feed = harness.feed.lock().unwrap();
            for y in 9..22 {
                for z in 22..31 {
                    for value in [1.65_f32, (y as f32 + 0.5) * 0.1, z as f32 * 0.1] {
                        feed.map.cloud.data.extend_from_slice(&value.to_le_bytes());
                    }
                    feed.map.cloud.width += 1;
                    feed.map.cloud.row_step += 12;
                }
            }
        }
        let new = tokio::time::timeout(Duration::from_secs(22), async {
            loop {
                let frame = harness.paths.next().await.unwrap().unwrap();
                let path = schema::decode_path_envelope_body(&frame.payload).unwrap();
                if path.session_id == goal.session_id && path.path_revision > original.path_revision {
                    return path;
                }
            }
        }).await.unwrap_or_else(|error| panic!("局部实测受阻之后应交付新的全局修订：{error}, {:?}, {:?}",
            harness.feed.lock().unwrap().position, harness.scheduler.status()));
        assert_eq!(new.goal_key(), original.goal_key());
        assert!(new.path_revision > original.path_revision);
        assert_eq!(new.route_kind, 0);
        assert!(new.path.poses.iter().any(|p| {
            let [x, y, _] = p.pose.position;
            (1.45..=1.85).contains(&x) && !(0.9..=2.2).contains(&y)
        }));
        harness.cancel(&goal).await;
        harness.terminal(TerminalOutcome::Cancelled).await;
        harness.shutdown().await;
    }

    #[tokio::test]
    async fn new_geometry_off_the_route_preserves_active_surface_path() {
        let mut harness = Harness::start().await;
        harness.wait_ready().await;
        let goal = goal_for(&harness.feed.lock().unwrap().map, 1, [1.55, 1.55, 2.5]);
        harness.goal(&goal).await;
        let path = harness.path_for(&goal).await;
        harness.wait_controlling().await;
        let before = harness.hub.latest.lock().unwrap().as_ref().unwrap().snapshot.as_ref().unwrap()
            .with_body_envelope(config().body_envelope).unwrap();
        before.validate_body_pose([3.55, 0.55, 2.5], [0., 0., 0., 1.]).unwrap();
        {
            let mut feed = harness.feed.lock().unwrap();
            // 路线外新增真实占据，使几何缓存变化，但不阻断原路径。
            for value in [3.55_f32, 0.55, 2.35] {
                feed.map.cloud.data.extend_from_slice(&value.to_le_bytes());
            }
            feed.map.cloud.width += 1;
            feed.map.cloud.row_step += 12;
        }
        assert!(tokio::time::timeout(Duration::from_millis(500), harness.paths.next()).await.is_err());
        let state = harness.scheduler.status();
        assert!(state.planner_inputs_fresh);
        assert_eq!(state.path_revision, u64::try_from(path.path_revision).unwrap());
        let after = harness.hub.latest.lock().unwrap().as_ref().unwrap().snapshot.as_ref().unwrap()
            .with_body_envelope(config().body_envelope).unwrap();
        assert!(after.validate_body_pose([3.55, 0.55, 2.5], [0., 0., 0., 1.]).is_err(),
            "路线外新增占据必须确实进入执行地图");
        harness.cancel(&goal).await;
        harness.terminal(TerminalOutcome::Cancelled).await;
        harness.shutdown().await;
    }

    #[tokio::test]
    async fn real_lcm_ignores_old_revisions_then_clear_retires_the_goal() {
        let mut harness = Harness::start().await;
        harness.wait_ready().await;
        let goal = goal_for(&harness.feed.lock().unwrap().map, 1, [3.2, 1.55, 2.5]);
        harness.goal(&goal).await;
        harness.path_for(&goal).await;
        harness.wait_controlling().await;
        let latest = harness.freeze_map().await;
        harness.map(&latest).await;
        let mut old = latest.clone();
        old.revision -= 1;
        old.cloud.header.seq -= 1;
        harness.map(&old).await;
        tokio::time::sleep(Duration::from_millis(30)).await;
        assert!(
            harness.scheduler.status().last_terminal.is_none(),
            "同会话的旧修订不能污染当前地图"
        );
        let mut mutation = latest.clone();
        mutation.cloud.data[0] ^= 1;
        harness.map(&mutation).await;
        tokio::time::sleep(Duration::from_millis(30)).await;
        assert_eq!(harness.scheduler.status().phase, SchedulerPhase::Controlling);
        assert!(harness.scheduler.status().last_terminal.is_none());

        let mut clear = latest;
        clear.revision += 1;
        clear.cleared = true;
        clear.cloud.width = 0;
        clear.cloud.row_step = 0;
        clear.cloud.data.clear();
        clear.fine = None;
        clear.virtual_obstacles = None;
        harness.map(&clear).await;
        harness.terminal(TerminalOutcome::SafetyFailed).await;
        assert!(harness.scheduler.status().message.contains("cleared"));
        assert_eq!(
            harness.scheduler.status().last_applied_twist,
            Some(Twist2::ZERO)
        );
        harness.feed.lock().unwrap().map_enabled = true;
        harness.wait_ready().await;
        while harness.paths.next().now_or_never().is_some() {}
        harness.goal(&goal).await;
        assert!(
            tokio::time::timeout(Duration::from_millis(250), harness.paths.next())
                .await
                .is_err()
        );
        assert_eq!(
            harness
                .calls
                .lock()
                .unwrap()
                .iter()
                .filter(|call| call.starts_with("acquire:"))
                .count(),
            1
        );
        let next = goal_for(&harness.feed.lock().unwrap().map, 2, [3.0, 1.55, 2.5]);
        harness.goal(&next).await;
        harness.path_for(&next).await;
        harness.cancel(&next).await;
        harness.terminal(TerminalOutcome::Cancelled).await;
        harness.shutdown().await;
    }

    #[tokio::test]
    async fn real_lcm_map_goal_clear_and_owner_shutdown_remain_isolated() {
        use nuwax_nav_runtime::{SchedulerPhase, TerminalOutcome};
        let mut first = Harness::start().await;
        first.wait_ready().await;
        let mut second = Harness::start().await;
        second.wait_ready().await;
        let other_goal = goal_for(&second.feed.lock().unwrap().map, 1, [3.2, 1.55, 2.5]);
        second.goal(&other_goal).await;
        second.path_for(&other_goal).await;
        second.wait_controlling().await;

        // 目标协议不再携带地图提交身份；两套拥有方分别执行各自目标，随后验证清图与关闭隔离。
        let map=first.feed.lock().unwrap().map.clone();
        let pending=goal_for(&map,1,[3.1,1.55,2.5]);
        first.goal(&pending).await;
        first.path_for(&pending).await;
        first.wait_controlling().await;

        // 同域真实占据冲突允许经证明低速倒退；清障后连续重规划。
        // 缺测本身不是障碍，不能只删除地面采样就要求执行端宣告阻塞。
        let original = first.feed.lock().unwrap().map.cloud.clone();
        {
            let mut feed = first.feed.lock().unwrap();
            for coordinate in [0.55_f32, 1.55, 2.5] {
                feed.map.cloud.data.extend_from_slice(&coordinate.to_le_bytes());
            }
            feed.map.cloud.width = (feed.map.cloud.data.len() / 12) as i32;
            feed.map.cloud.row_step = feed.map.cloud.data.len() as i32;
        }
        first.wait_local_stop_or_reverse().await;
        let action=first.scheduler.status().last_applied_twist.unwrap();
        assert!(action.linear.x>=-0.04 && action.linear.x<=0.
            && action.linear.y==0. && action.angular_z==0.);
        assert!(first.scheduler.status().last_terminal.is_none());
        {
            let mut feed = first.feed.lock().unwrap();
            feed.map.cloud = original;
        }
        first.wait_controlling().await;

        // 虚拟禁区与物理点云分开，额外限制同样必须实际停车并在解除后重规划。
        {
            let mut feed = first.feed.lock().unwrap();
            feed.map.revision += 1;

            let mut mask=virtual_mask(&feed.map,false);
            mask.data[15*40+5]=100;
            feed.map.virtual_obstacles=Some(mask);
        }
        first.wait_local_zero().await;
        assert_eq!(
            first.scheduler.status().last_applied_twist,
            Some(Twist2::ZERO)
        );
        {
            let mut feed = first.feed.lock().unwrap();
            feed.map.revision += 1;

            feed.map.virtual_obstacles = Some(virtual_mask(&feed.map, false));
        }
        first.wait_controlling().await;

        let mut clear = first.freeze_map().await;
        clear.revision += 1;



        clear.cleared = true;
        clear.virtual_obstacles = None;
        let stamp = current_unix_timestamp_ns().unwrap();
        clear.source_timestamp_ns = stamp;

        clear.cloud = schema::PointCloud2 {
            header: schema::Header {
                seq: clear.revision as i32,
                stamp_sec: (stamp / 1_000_000_000) as i32,
                stamp_nsec: (stamp % 1_000_000_000) as i32,
                frame_id: "map".into(),
            },
            height: 1,
            ..schema::PointCloud2::default()
        };
        first.map(&clear).await;
        first.terminal(TerminalOutcome::SafetyFailed).await;
        assert!(first.scheduler.status().message.contains("cleared"));
        {
            let mut feed = first.feed.lock().unwrap();
            feed.map.revision = clear.revision;

            feed.map.session_id.clone_from(&clear.session_id);

            feed.map_enabled = true;
        }
        first.wait_ready().await;
        while first.paths.next().now_or_never().is_some() {}
        first.goal(&pending).await;
        assert!(
            tokio::time::timeout(Duration::from_millis(200), first.paths.next())
                .await
                .is_err(),
            "clear后的旧goal不得复活"
        );
        first.shutdown().await;
        assert!(second.executor.as_mut().unwrap().is_running().unwrap());
        assert!(second.planner.as_mut().unwrap().is_running().unwrap());
        second.wait_controlling().await;
        assert_eq!(
            second
                .calls
                .lock()
                .unwrap()
                .iter()
                .filter(|call| call.starts_with("release:"))
                .count(),
            0,
            "一个拥有方的回收不能停止另一个拥有方"
        );
        second.cancel(&other_goal).await;
        second.terminal(TerminalOutcome::Cancelled).await;
        second.shutdown().await;
    }
}
