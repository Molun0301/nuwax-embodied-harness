//! 唯一会话状态拥有方。控制命令顺序执行，传感器帧直接进入当前地图对象。
use crate::{
    corrector,
    explorer::{Explorer, ExplorerTick},
    lio::Lio,
    map_store::MapStore,
    mapper::{pose_from_isometry, pose_isometry, GridSnapshot, Mapper, MapperConfig, MappingFrame},
    nav_bridge::NavBridge,
    proto::*,
};
use nuwax_nav_types_messages::clock;
use std::{
    collections::{HashSet, VecDeque},
    path::PathBuf,
    sync::Arc,
    time::Duration,
};
use tokio::sync::{mpsc, oneshot, watch};
use tonic::Status;

#[path = "explorer_worker.rs"]
mod explorer_worker;
use explorer_worker::ExplorerWorker;

#[path = "localizer.rs"]
mod localizer;

fn trim_recent(recent: &mut VecDeque<(clock::Instant, MappingFrame)>) {
    while recent.len() > 8
        || recent.front().is_some_and(|(time, _)| time.elapsed() > Duration::from_secs(2))
    {
        recent.pop_front();
    }
}

#[derive(Clone)]
pub(crate) struct Route {
    pub(crate) id: u64,
    pub(crate) mapper: Arc<Mapper>,
    map_pose: bool,
    accept_frames: bool,
}

/// 此处只有当前对象与输出投影；会话阶段只在 Session 中改变。
#[derive(Clone)]
pub struct FrameRouter {
    route: watch::Receiver<Option<Route>>,
    pose: watch::Sender<Option<Pose>>,
    pose_update: watch::Sender<Option<PoseUpdate>>,
    odom: watch::Sender<Option<Pose>>,
    faults: mpsc::UnboundedSender<(u64, SessionIssue)>,
    // 近期主雷达输入归持续输入拥有方，不随地图会话替换。
    recent: Arc<parking_lot::Mutex<VecDeque<(clock::Instant, MappingFrame)>>>,
}
impl FrameRouter {
    pub(crate) fn mapper(&self) -> Option<Arc<Mapper>> {
        self.route
            .borrow()
            .as_ref()
            .map(|route| route.mapper.clone())
    }
    pub fn session_id(&self) -> u64 {
        self.route.borrow().as_ref().map_or(0, |route| route.id)
    }
    pub fn publish_pose(&self, session_id: u64, pose: Pose) {
        let route = self.route.borrow().clone();
        if session_id != route.as_ref().map_or(0, |route| route.id) {
            return;
        }
        self.odom.send_replace(Some(pose.clone()));
        let (pose, update) = Self::project_pose(route.as_ref(), pose);
        self.pose_update.send_replace(Some(update));
        self.pose.send_replace(Some(pose));
    }
    fn project_pose(route: Option<&Route>, odom: Pose) -> (Pose, PoseUpdate) {
        let session_id = route.map_or(0, |route| route.id);
        let (pose, correction_seq) = match route {
            Some(route) if route.map_pose => route.mapper.versioned_pose(&odom),
            Some(route) => (odom, route.mapper.correction_seq()),
            None => (odom, 0),
        };
        let update = PoseUpdate {
            position: pose.position,
            orientation: pose.orientation,
            frame_id: pose.frame_id.clone(),
            timestamp_ns: pose.timestamp_ns,
            session_id,
            correction_seq,
        };
        (pose, update)
    }
    fn refresh_transform(&self) {
        let odom = self.odom.borrow().clone();
        let route = self.route.borrow().clone();
        if let Some(odom) = odom {
            let (projected, update) = Self::project_pose(route.as_ref(), odom);
            if self.pose_update.send_if_modified(|current| {
                if current
                    .as_ref()
                    .is_some_and(|pose| pose.timestamp_ns > projected.timestamp_ns)
                {
                    return false;
                }
                let changed = current.as_ref() != Some(&update);
                if changed {
                    *current = Some(update);
                }
                changed
            }) {
                self.pose.send_replace(Some(projected));
            }
        }
    }
    pub fn publish_frame(&self, frame: MappingFrame) {
        if !frame.mapping_only {
            let mut recent = self.recent.lock();
            recent.push_back((clock::Instant::now(), frame.clone()));
            trim_recent(&mut recent);
        }
        let route = self.route.borrow().clone();
        if let Some(route) =
            route.filter(|route| route.id == frame.session_id && route.accept_frames)
        {
            route.mapper.feed(frame);
        }
    }
    pub(crate) fn recent_frames(&self) -> Vec<MappingFrame> {
        let mut recent = self.recent.lock();
        trim_recent(&mut recent);
        recent.iter().map(|(_, frame)| frame.clone()).collect()
    }
    pub(crate) fn clear_recent_frames(&self) {
        self.recent.lock().clear();
    }
    pub fn publish_planar(&self, session_id: u64, grid: OccupancyGrid) {
        if let Some(route) = self
            .route
            .borrow()
            .as_ref()
            .filter(|route| route.id == session_id && route.accept_frames)
        {
            route.mapper.feed_grid(session_id, grid);
        }
    }
    pub async fn publish_map_from_odom(&self, session_id: u64, pose: Pose) {
        self.publish_transform(session_id, Some(pose_isometry(&pose)), None)
            .await;
    }
    async fn publish_transform(
        &self,
        session_id: u64,
        correction: Option<nalgebra::Isometry3<f64>>,
        loaded_writing: Option<bool>,
    ) {
        let route = self.route.borrow().clone();
        if let Some(route) = route.filter(|route| route.id == session_id) {
            if let Err(reason) = route.mapper.update_transform(correction, loaded_writing).await {
                let _ = self.faults.send((session_id, SessionIssue::Fault(reason)));
            } else if correction.is_some() {
                self.refresh_transform();
            }
        }
    }
    pub fn fault(&self, reason: String) {
        let _ = self.faults.send((self.session_id(), SessionIssue::Fault(reason)));
    }
    pub(crate) fn output_error(&self, session_id: u64, reason: String) {
        tracing::warn!(%reason, "二维导航观测失败");
        let _ = self.faults.send((session_id, SessionIssue::Output(reason)));
    }
}

pub(crate) enum SessionIssue {
    Correction(crate::mapper::CorrectionEvent),
    Fault(String),
    Output(String),
}

#[derive(Clone)]
pub struct SessionHandle {
    commands: mpsc::UnboundedSender<Command>,
    state: watch::Receiver<GeometryState>,
    route: watch::Receiver<Option<Route>>,
    pose: watch::Receiver<Option<Pose>>,
    pose_update: watch::Receiver<Option<PoseUpdate>>,
    maps: watch::Receiver<Option<Arc<GridSnapshot>>>,
    map_replays: watch::Receiver<()>,
    lio: watch::Receiver<Option<Arc<Lio>>>,
    faults: mpsc::UnboundedSender<(u64, SessionIssue)>,
    recent: Arc<parking_lot::Mutex<VecDeque<(clock::Instant, MappingFrame)>>>,
}
const PLANAR_RESUME_UNAVAILABLE: &str = "无完整二维 SLAM 图，不能用于二维续建";
const PLANAR_VIEW_ONLY: &str = "缺少二维定位图，只能查看";
/// 文本固定，适配度等数字只在 `localization_quality` 里，避免状态流每轮因原因文本变化而推送。
const LOCALIZATION_DEGRADED: &str = "定位质量下降，建议重新定位";
type Reply<T> = oneshot::Sender<Result<T, Status>>;
enum Command {
    Start(StartMappingRequest, Reply<GeometryState>),
    Stop(Reply<GeometryState>),
    Save(SaveMapRequest, Reply<SaveMapResponse>),
    Load(LoadMapRequest, Reply<GeometryState>),
    Relocalize(RelocalizeRequest, Reply<RelocalizationResult>),
    Goal(NavigationGoal, Reply<SetGoalResponse>),
    Cancel(CancelGoalRequest, Reply<()>),
    Explore(ExplorationRequest, Reply<StartExplorationResponse>),
    StopExplore(StopExplorationRequest, Reply<()>),
    Progress(ExplorationProgressRequest, Reply<ExplorationProgress>),
    Shutdown(oneshot::Sender<()>),
}
impl SessionHandle {
    pub async fn start() -> Result<Self, String> {
        let config = MapperConfig::from_runtime()?;
        Self::start_with(config, MapStore::new(catalog_root())).await
    }
    async fn start_with(config: MapperConfig, store: MapStore) -> Result<Self, String> {
        let (commands, command_rx) = mpsc::unbounded_channel();
        let (route_tx, route) = watch::channel(None);
        let (pose_tx, pose) = watch::channel(None);
        let (pose_update_tx, pose_update) = watch::channel(None);
        let (odom, _) = watch::channel(None);
        let (faults, fault_rx) = mpsc::unbounded_channel();
        let router = FrameRouter {
            route: route.clone(),
            pose: pose_tx,
            pose_update: pose_update_tx,
            odom,
            faults: faults.clone(),
            recent: Default::default(),
        };
        let recent = router.recent.clone();
        let (maps_tx, maps) = watch::channel(None);
        tokio::spawn(forward_maps(
            route.clone(),
            maps_tx,
            faults.clone(),
            router.clone(),
        ));
        let (nav_tx, nav_rx) = mpsc::unbounded_channel();
        let (map_replay_tx, map_replays) = watch::channel(());
        let nav = NavBridge::start(nav_tx, map_replay_tx).await?;
        let mut initial = GeometryState {
            phase: SessionPhase::Idle as i32,
            info: Some(RuntimeInfo {
                pipeline: "lio_3d".into(),
                map_frame_id: config.map_frame_id.clone(),
                odom_frame_id: config.odom_frame_id.clone(),
                base_frame_id: config.base_frame_id.clone(),
                ..Default::default()
            }),
            ..Default::default()
        };
        let lio = match Lio::start(router.clone()).await {
            Ok(lio) => {
                initial.info = Some(lio.info());
                Some(Arc::new(lio))
            }
            Err(reason) => {
                initial.phase = SessionPhase::Fault as i32;
                initial.reason = reason;
                None
            }
        };
        let (lio_tx, lio_rx) = watch::channel(lio);
        let (state_tx, state) = watch::channel(initial.clone());
        let actor = Session {
            state: initial,
            publisher: state_tx,
            route: route_tx,
            router,
            config,
            store: Arc::new(store),
            save_sources: HashSet::new(),
            next_session: now_ns(),
            lio: lio_tx,
            nav,
            explorer: None,
            relocalization_target: None,
            saved_last_pose: None,
            localizer: None,
            last_correction: None,
            navigation_goal: None,
        };
        tokio::spawn(actor.run(command_rx, fault_rx, nav_rx));
        Ok(Self {
            commands,
            state,
            route,
            pose,
            pose_update,
            maps,
            map_replays,
            lio: lio_rx,
            faults,
            recent,
        })
    }
    async fn request<T>(&self, build: impl FnOnce(Reply<T>) -> Command) -> Result<T, Status> {
        let (tx, rx) = oneshot::channel();
        self.commands
            .send(build(tx))
            .map_err(|_| Status::unavailable("会话拥有方已停止"))?;
        rx.await
            .map_err(|_| Status::unavailable("会话拥有方已停止"))?
    }
    pub async fn start_mapping(
        &self,
        request: StartMappingRequest,
    ) -> Result<GeometryState, Status> {
        self.request(|tx| Command::Start(request, tx)).await
    }
    pub async fn stop_session(&self) -> Result<GeometryState, Status> {
        self.request(Command::Stop).await
    }
    pub async fn save_map(&self, request: SaveMapRequest) -> Result<SaveMapResponse, Status> {
        self.request(|tx| Command::Save(request, tx)).await
    }
    pub async fn load_map(&self, request: LoadMapRequest) -> Result<GeometryState, Status> {
        self.request(|tx| Command::Load(request, tx)).await
    }
    pub async fn relocalize(
        &self,
        request: RelocalizeRequest,
    ) -> Result<RelocalizationResult, Status> {
        self.request(|tx| Command::Relocalize(request, tx)).await
    }
    /// 三维重定位前等近期主雷达帧不少于 5 帧：每 100 毫秒看一次，最多等 `limit`；
    /// 到时仍不足也返回，由会话照常给出原因。只读输入缓冲，不经会话命令循环。
    pub async fn wait_recent_frames(&self, limit: Duration) {
        let deadline = clock::Instant::now() + limit;
        loop {
            let count = {
                let mut recent = self.recent.lock();
                trim_recent(&mut recent);
                recent.len()
            };
            if count >= 5 || clock::Instant::now() >= deadline {
                return;
            }
            clock::sleep_async(Duration::from_millis(100)).await;
        }
    }
    pub async fn set_goal(&self, request: NavigationGoal) -> Result<SetGoalResponse, Status> {
        self.request(|tx| Command::Goal(request, tx)).await
    }
    pub async fn cancel_goal(&self, request: CancelGoalRequest) -> Result<(), Status> {
        self.request(|tx| Command::Cancel(request, tx)).await
    }
    pub async fn start_exploration(
        &self,
        request: ExplorationRequest,
    ) -> Result<StartExplorationResponse, Status> {
        self.request(|tx| Command::Explore(request, tx)).await
    }
    pub async fn stop_exploration(&self, request: StopExplorationRequest) -> Result<(), Status> {
        self.request(|tx| Command::StopExplore(request, tx)).await
    }
    pub async fn exploration_progress(
        &self,
        request: ExplorationProgressRequest,
    ) -> Result<ExplorationProgress, Status> {
        self.request(|tx| Command::Progress(request, tx)).await
    }
    pub(crate) fn route_rx(&self) -> watch::Receiver<Option<Route>> {
        self.route.clone()
    }
    pub(crate) fn report_output_error(&self, id: u64, reason: String) {
        tracing::warn!(%reason, "Geometry 旁路输出失败");
        let _ = self.faults.send((id, SessionIssue::Output(reason)));
    }
    pub fn state(&self) -> GeometryState {
        let mut state = self.state.borrow().clone();
        state.pose = self.pose.borrow().clone();
        state.odometry_quality = self.lio.borrow().as_ref().and_then(|lio| lio.odometry_quality());
        state
    }
    pub fn state_rx(&self) -> watch::Receiver<GeometryState> {
        self.state.clone()
    }
    pub fn pose_rx(&self) -> watch::Receiver<Option<Pose>> {
        self.pose.clone()
    }
    pub(crate) fn pose_update_rx(&self) -> watch::Receiver<Option<PoseUpdate>> {
        self.pose_update.clone()
    }
    pub(crate) fn map_correction(&self, request: MapCorrectionRequest) -> Result<MapCorrection, Status> {
        self.route.borrow().as_ref()
            .filter(|route| route.id == request.session_id)
            .and_then(|route| route.mapper.map_correction(request.seq))
            .ok_or_else(|| Status::not_found("当前会话没有该回环校正事件"))
    }
    pub(crate) fn map_rx(&self) -> watch::Receiver<Option<Arc<GridSnapshot>>> {
        self.maps.clone()
    }
    pub(crate) fn map_replay_rx(&self) -> watch::Receiver<()> {
        self.map_replays.clone()
    }
    pub(crate) fn lio(&self) -> Result<Arc<Lio>, Status> {
        self.lio
            .borrow()
            .clone()
            .ok_or_else(|| Status::unavailable("输入子系统未运行"))
    }
    pub(crate) fn mapper(&self) -> Result<Arc<Mapper>, Status> {
        self.route
            .borrow()
            .as_ref()
            .map(|route| route.mapper.clone())
            .ok_or_else(|| Status::failed_precondition("当前没有地图"))
    }
    pub fn occupancy(&self, include_forbidden: bool) -> Result<OccupancyGrid, Status> {
        self.mapper()?
            .occupancy(include_forbidden)
            .ok_or_else(|| Status::failed_precondition("当前没有占据栅格"))
    }
    pub async fn dense_chunk(
        &self,
        request: DenseCloudChunkRequest,
    ) -> Result<DenseCloudChunk, Status> {
        self.mapper()?
            .dense_chunk(request)
            .await
            .map_err(Status::failed_precondition)
    }
    pub async fn dense_region(
        &self,
        request: DenseCloudRegionRequest,
    ) -> Result<DenseCloudChunk, Status> {
        self.mapper()?
            .dense_region(request)
            .await
            .map_err(Status::failed_precondition)
    }
    pub fn frame_tree(&self) -> FrameTree {
        let info = self.state.borrow().info.clone().unwrap();
        let pose = self.pose.borrow().clone();
        let map_from_odom = self
            .route
            .borrow()
            .as_ref()
            .filter(|route| route.map_pose)
            .map(|route| route.mapper.map_from_odom());
        let mut transforms = Vec::new();
        if let Some(map_from_odom) = map_from_odom {
            transforms.push(transform(
                map_from_odom,
                &info.map_frame_id,
                &info.odom_frame_id,
                pose.as_ref().map_or(0, |pose| pose.timestamp_ns),
            ));
        }
        if let Some(pose) = pose.as_ref() {
            // 地图位姿先还原为里程计位姿，保持坐标树边的真实含义。
            let odom_from_base = map_from_odom.map_or_else(
                || pose_isometry(pose),
                |map_from_odom| map_from_odom.inverse() * pose_isometry(pose),
            );
            transforms.push(transform(
                odom_from_base,
                &info.odom_frame_id,
                &info.base_frame_id,
                pose.timestamp_ns,
            ));
        }
        if let Ok(lio) = self.lio() {
            transforms.extend(lio.static_transforms());
        }
        FrameTree { transforms }
    }
    pub(crate) async fn closed(&self) {
        self.commands.closed().await;
    }
    pub async fn shutdown(&self) {
        let (tx, rx) = oneshot::channel();
        if self.commands.send(Command::Shutdown(tx)).is_ok() {
            let _ = rx.await;
        }
    }
}

struct Session {
    state: GeometryState,
    publisher: watch::Sender<GeometryState>,
    route: watch::Sender<Option<Route>>,
    router: FrameRouter,
    config: MapperConfig,
    store: Arc<MapStore>,
    save_sources: HashSet<String>,
    next_session: u64,
    lio: watch::Sender<Option<Arc<Lio>>>,
    nav: NavBridge,
    explorer: Option<ExplorerWorker>,
    relocalization_target: Option<Arc<nuwax_mapping::relocalization::TargetCache>>,
    saved_last_pose: Option<nalgebra::Isometry3<f64>>,
    localizer: Option<localizer::Localizer>,
    last_correction: Option<crate::mapper::CorrectionEvent>,
    navigation_goal: Option<(NavigationGoal, Vec<[f64; 2]>)>,
}
impl Session {
    async fn run(
        mut self,
        mut commands: mpsc::UnboundedReceiver<Command>,
        mut faults: mpsc::UnboundedReceiver<(u64, SessionIssue)>,
        mut navigation: mpsc::UnboundedReceiver<NavigationStatus>,
    ) {
        let mut tick = tokio::time::interval(Duration::from_millis(200));
        tick.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Skip);
        loop {
            tokio::select! {
                command = commands.recv() => match command {
                    Some(Command::Start(request, reply)) => { let result = self.start_mapping(request).await; self.publish(); let _ = reply.send(result.map(|_| self.snapshot())); },
                    Some(Command::Stop(reply)) => { let result = self.end_current().await; self.publish(); let _ = reply.send(result.map(|_| self.snapshot())); },
                    Some(Command::Save(request, reply)) => { let result = self.save(request).await; self.publish(); let _ = reply.send(result); },
                    Some(Command::Load(request, reply)) => { let result = self.load(request).await; self.publish(); let _ = reply.send(result.map(|_| self.snapshot())); },
                    Some(Command::Relocalize(request, reply)) => { let result = self.relocalize(request).await; self.publish(); let _ = reply.send(result); },
                    Some(Command::Goal(request, reply)) => self.queued_goal(request, reply).await,
                    Some(Command::Cancel(request, reply)) => { let result = self.cancel(&request.goal_id, GoalStatus::Cancelled).await; self.publish(); let _ = reply.send(result); },
                    Some(Command::Explore(request, reply)) => { let result = self.explore(request).await; self.publish(); let _ = reply.send(result); },
                    Some(Command::StopExplore(request, reply)) => {
                        let result = if request.exploration_id.is_empty() || self.state.exploration.as_ref().is_some_and(|e| e.exploration_id == request.exploration_id) { self.stop_explorer().await } else { Ok(()) };
                        self.publish(); let _ = reply.send(result);
                    },
                    Some(Command::Progress(request, reply)) => self.progress(request, reply),
                    Some(Command::Shutdown(reply)) => { commands.close(); let _ = self.end_current().await; let lio = self.lio.borrow().clone(); if let Some(lio) = lio { lio.shutdown().await; } self.nav.shutdown().await; let _ = reply.send(()); return; },
                    None => break,
                },
                Some((id, issue)) = faults.recv() => {
                    if id != self.router.session_id() { continue; }
                    match issue {
                        SessionIssue::Correction(event) => self.apply_correction(event).await,
                        SessionIssue::Fault(reason) => self.fail(reason).await,
                        SessionIssue::Output(reason)
                            if self.phase() != SessionPhase::Fault
                                && !self.route.borrow().as_ref().is_some_and(|route| route.mapper.planar_view_only()) =>
                        {
                            self.state.reason = reason;
                        }
                        SessionIssue::Output(_) => {}
                    }
                    self.publish();
                },
                Some(status) = navigation.recv() => { self.navigation(status).await; self.publish(); },
                update = async {
                    match &mut self.explorer {
                        Some(explorer) => explorer.next().await,
                        None => std::future::pending().await,
                    }
                }, if self.state.phase == SessionPhase::Exploring as i32 => {
                    if let Some(update) = update {
                        match update {
                            Ok(update) => self.exploration_update(update).await,
                            Err(reason) => self.fail_exploration(reason).await,
                        }
                        self.publish();
                    }
                },
                update = async {
                    match &mut self.localizer {
                        Some(localizer) => localizer.next().await,
                        None => std::future::pending().await,
                    }
                } => {
                    if let Some(update) = update {
                        self.localization_update(update);
                        self.publish();
                    }
                },
                _ = tick.tick() => { self.refresh_navigation_input(); self.publish(); },
            }
        }
        let _ = self.end_current().await;
        let lio = self.lio.borrow().clone();
        if let Some(lio) = lio {
            lio.shutdown().await;
        }
        self.nav.shutdown().await;
    }
    fn phase(&self) -> SessionPhase {
        SessionPhase::try_from(self.state.phase).unwrap()
    }
    fn snapshot(&self) -> GeometryState {
        let mut state = self.state.clone();
        let route = self.route.borrow();
        state.session_id = route.as_ref().map_or(0, |route| route.id);
        state.correction_seq = route.as_ref().map_or(0, |route| route.mapper.correction_seq());
        state.pose = self.router.pose.borrow().clone();
        state.odometry_quality = self.lio.borrow().as_ref().and_then(|lio| lio.odometry_quality());
        state
    }
    fn publish(&self) {
        let state = self.snapshot();
        self.publisher.send_if_modified(|current| {
            // 位姿与里程计质量随读取刷新；只有业务状态改变才唤醒状态订阅。
            let pose = current.pose.take();
            let quality = current.odometry_quality.take();
            let mut next = state.clone();
            next.pose = None;
            next.odometry_quality = None;
            let changed = *current != next;
            current.pose = pose;
            current.odometry_quality = quality;
            if changed {
                *current = state;
            }
            changed
        });
    }
    fn mapper(&self) -> Result<Arc<Mapper>, Status> {
        self.route
            .borrow()
            .as_ref()
            .map(|route| route.mapper.clone())
            .ok_or_else(|| Status::failed_precondition("当前没有地图"))
    }
    fn lio(&self) -> Result<Arc<Lio>, Status> {
        self.lio
            .borrow()
            .clone()
            .ok_or_else(|| Status::unavailable("输入子系统未运行"))
    }
    fn install(&mut self, mapper: Arc<Mapper>, phase: SessionPhase) {
        self.last_correction = None;
        self.state.phase = phase as i32;
        self.state.view_only = mapper.planar_view_only();
        self.route.send_replace(Some(Route {
            id: mapper.session_id(),
            accept_frames: !self.state.view_only,
            mapper,
            map_pose: matches!(
                phase,
                SessionPhase::Mapping | SessionPhase::Exploring | SessionPhase::Localized
            ),
        }));
        let latest_odom = self.router.odom.borrow().clone();
        if let Some(pose) = latest_odom {
            self.router.publish_pose(self.router.session_id(), pose);
        }
    }
    fn start_localizer(&mut self, mapper: Arc<Mapper>) {
        if self.state.info.as_ref().unwrap().pipeline == "lio_3d" {
            let target = self.relocalization_target.as_ref().unwrap().clone();
            self.localizer = Some(localizer::Localizer::start(self.router.clone(), mapper, target));
        }
    }
    async fn stop_localizer(&mut self) {
        if let Some(localizer) = self.localizer.take() {
            localizer.stop().await;
        }
    }
    fn localization_update(&mut self, update: localizer::TrackingUpdate) {
        if update.bad_rounds >= 10 {
            self.state.reason = LOCALIZATION_DEGRADED.into();
        } else if update.bad_rounds == 0 && self.state.reason == LOCALIZATION_DEGRADED {
            self.state.reason.clear();
        }
        self.state.localization_quality = Some(LocalizationQuality {
            wall_fitness: update.score.wall_fitness,
            penetration: update.score.penetration,
            timestamp_ns: update.timestamp_ns,
            bad_rounds: update.bad_rounds,
        });
    }
    async fn recover(&mut self) -> Result<(), Status> {
        let existing = self.lio.borrow().clone();
        let result = match existing {
            Some(lio) => lio.recover().await.map(|_| lio),
            None => Lio::start(self.router.clone()).await.map(Arc::new),
        };
        match result {
            Ok(lio) => {
                self.state.info = Some(lio.info());
                self.lio.send_replace(Some(lio));
                Ok(())
            }
            Err(reason) => {
                self.fail(reason.clone()).await;
                Err(Status::unavailable(reason))
            }
        }
    }
    async fn end_current(&mut self) -> Result<(), Status> {
        self.stop_localizer().await;
        self.state.localization_quality = None;
        self.stop_explorer().await?;
        self.cancel("", GoalStatus::Cancelled).await?;
        let old = self.route.send_replace(None);
        self.nav.set_input_ready(Err("地图会话尚未提供导航输入，来源年龄未知".into()));
        let map_result = if let Some(route) = old {
            route.mapper.shutdown().await.map_err(Status::unavailable)
        } else {
            Ok(())
        };
        let lio = self.lio.borrow().clone();
        let input_result = if let Some(lio) = lio {
            lio.stop_session().await.map_err(Status::unavailable)
        } else {
            Ok(())
        };
        self.relocalization_target = None;
        self.saved_last_pose = None;
        self.save_sources.clear();
        self.explorer = None;
        self.state.phase = SessionPhase::Idle as i32;
        self.state.map_name.clear();
        self.state.view_only = false;
        self.state.reason.clear();
        self.state.exploration = None;
        self.state.relocalization = None;
        let latest_odom = self.router.odom.borrow().clone();
        if let Some(pose) = latest_odom {
            self.router.publish_pose(0, pose);
        }
        map_result.and(input_result)
    }
    async fn start_mapping(&mut self, request: StartMappingRequest) -> Result<(), Status> {
        if matches!(
            self.phase(),
            SessionPhase::Mapping | SessionPhase::Exploring
        ) && self.state.map_name == request.map_name
        {
            return Ok(());
        }
        let continued = if request.continue_saved {
            let exists = self.store.exists(&request.map_name);
            if exists && self.state.info.as_ref().unwrap().pipeline == "slam_2d" {
                if let Some(reason) = self
                    .store
                    .planar_resume_unavailable_reason(&request.map_name)?
                {
                    return Err(Status::failed_precondition(reason));
                }
            }
            if self.config.correction_backend == "library_pgo"
                || self.config.correction_backend == "native_pgo"
            {
                return Err(Status::failed_precondition("PGO 配置不支持续建"));
            }
            if !exists {
                return Err(Status::not_found("地图不存在"));
            }
            if self.phase() != SessionPhase::Localized || self.state.map_name != request.map_name {
                return Err(Status::failed_precondition("续建要求已定位且加载同名地图"));
            }
            let mut snapshot = self
                .mapper()?
                .snapshot()
                .await
                .map_err(Status::unavailable)?;
            snapshot.planar_checkpoint = self
                .lio()?
                .planar_checkpoint()
                .await
                .map_err(Status::unavailable)?;
            Some(snapshot)
        } else {
            None
        };
        if !request.continue_saved && self.store.exists(&request.map_name) {
            return Err(Status::already_exists("地图已存在"));
        }
        self.recover().await?;
        self.end_current().await?;
        self.next_session += 1;
        let mut config = self.config.clone();
        config.map_name = request.map_name.clone();
        let checkpoint = continued
            .as_ref()
            .and_then(|snapshot| snapshot.planar_checkpoint.clone());
        let mapper = match continued {
            Some(snapshot) => Mapper::load(self.next_session, config, snapshot, false),
            None => Mapper::start(self.next_session, config),
        };
        let mapper = self.subsystem(mapper).await?;
        self.state.map_name = request.map_name.clone();
        if request.continue_saved {
            self.save_sources.insert(request.map_name.clone());
        }
        self.install(mapper.clone(), SessionPhase::Mapping);
        let seed = self.router.pose.borrow().clone();
        self.subsystem(
            self.lio()?
                .start_session(
                    self.next_session,
                    &request.map_name,
                    checkpoint,
                    false,
                    seed,
                )
                .await,
        )
        .await?;
        if let Err(reason) = mapper
            .set_forbidden_zones(
                self.store
                    .root()
                    .join(&request.map_name)
                    .join("forbidden_zones.json"),
            )
            .await
        {
            tracing::warn!(%reason, "禁行区等待刷新");
        }
        Ok(())
    }
    async fn load(&mut self, request: LoadMapRequest) -> Result<(), Status> {
        let store = self.store.clone();
        let name = request.map_name.clone();
        let snapshot = tokio::task::spawn_blocking(move || store.load(&name))
            .await
            .map_err(|e| Status::internal(e.to_string()))??;
        let checkpoint = snapshot.planar_checkpoint.clone();
        let seed = snapshot.last_pose.clone();
        let id = self.next_session + 1;
        let mut config = self.config.clone();
        config.map_name = request.map_name.clone();
        // 已保存地图只在本次加载会话使用重定位，不创建回环校正器。
        config.correction_backend = "relocalization".into();
        let mapper = Mapper::prepare_load(id, config, snapshot, true)?;
        let view_only = mapper.planar_view_only();
        if !view_only {
            self.recover().await?;
        }
        self.end_current().await?;
        self.saved_last_pose = seed.as_ref().map(pose_isometry);
        self.next_session = id;
        self.state.map_name = request.map_name.clone();
        self.save_sources.insert(request.map_name.clone());
        self.install(mapper.clone(), SessionPhase::Loaded);
        self.subsystem(mapper.activate_shared_cloud().await).await?;
        if view_only {
            self.state.reason = PLANAR_VIEW_ONLY.into();
        } else {
            self.subsystem(
                self.lio()?
                    .start_session(self.next_session, &request.map_name, checkpoint, true, seed)
                    .await,
            )
            .await?;
        }
        if let Err(reason) = mapper
            .set_forbidden_zones(
                self.store
                    .root()
                    .join(&request.map_name)
                    .join("forbidden_zones.json"),
            )
            .await
        {
            tracing::warn!(%reason, "禁行区等待刷新");
        }
        Ok(())
    }
    async fn save(&mut self, request: SaveMapRequest) -> Result<SaveMapResponse, Status> {
        if !matches!(
            self.phase(),
            SessionPhase::Mapping | SessionPhase::Exploring | SessionPhase::Fault
        ) && !(self.phase() == SessionPhase::Localized
            && self.state.info.as_ref().unwrap().pipeline == "lio_3d")
        {
            return Err(Status::failed_precondition("当前没有正在建的地图"));
        }
        let name = if request.map_name.is_empty() {
            self.state.map_name.clone()
        } else {
            request.map_name
        };
        let mapper = self.mapper()?;
        let mut snapshot = self.subsystem(mapper.snapshot().await).await?;
        if self.phase() == SessionPhase::Fault
            && self.state.info.as_ref().unwrap().pipeline == "slam_2d"
        {
            snapshot.planar_checkpoint = None;
            snapshot.planar_resume_unavailable_reason = Some(PLANAR_RESUME_UNAVAILABLE.into());
        } else {
            let lio = self.lio.borrow().clone();
            if let Some(lio) = lio {
                snapshot.planar_checkpoint = self.subsystem(lio.planar_checkpoint().await).await?;
            }
        }
        let store = self.store.clone();
        let source = if self.save_sources.contains(&name) {
            Some(name.clone())
        } else if name != self.state.map_name {
            Some(self.state.map_name.clone())
        } else {
            None
        };
        let saved_name = name.clone();
        let replaced = tokio::task::spawn_blocking(move || {
            store.save(&saved_name, source.as_deref(), snapshot)
        })
        .await
        .map_err(|e| Status::internal(e.to_string()))??;
        if let Err(reason) = mapper
            .set_forbidden_zones(self.store.root().join(&name).join("forbidden_zones.json"))
            .await
        {
            self.navigation_input_error(reason);
        }
        mapper.set_map_name(name.clone());
        if let Some(explorer) = &mut self.explorer {
            explorer.set_map_name(name.clone());
        }
        self.state.map_name = name.clone();
        self.save_sources.insert(name.clone());
        Ok(SaveMapResponse {
            map_name: name,
            replaced,
        })
    }
    async fn relocalize(
        &mut self,
        request: RelocalizeRequest,
    ) -> Result<RelocalizationResult, Status> {
        if !matches!(self.phase(), SessionPhase::Loaded | SessionPhase::Localized) {
            return Err(Status::failed_precondition("重定位要求已加载地图"));
        }
        let mapper = self.mapper()?;
        if mapper.planar_view_only() {
            return Err(Status::failed_precondition(PLANAR_VIEW_ONLY));
        }
        let planar = self.state.info.as_ref().unwrap().pipeline == "slam_2d";
        let result = if planar {
            self.stop_localizer().await;
            self.state.localization_quality = None;
            let seed = request.seed.map(|seed| {
                pose_from_isometry(
                    nalgebra::Isometry3::new(
                        nalgebra::Vector3::new(seed.x, seed.y, 0.0),
                        nalgebra::Vector3::new(0.0, 0.0, seed.yaw),
                    ),
                    &self.config.map_frame_id,
                    0,
                )
            });
            let mut result = self
                .subsystem(self.lio()?.relocalize_planar(seed).await)
                .await?;
            if result.succeeded {
                mapper
                    .set_map_from_odom(pose_isometry(result.pose.as_ref().unwrap()))
                    .await
                    .map_err(Status::unavailable)?;
                result.pose = self
                    .router
                    .odom
                    .borrow()
                    .as_ref()
                    .map(|pose| mapper.transform_pose(pose));
            }
            result.finished_at_ns = now_ns();
            result
        } else {
            let (result, candidate) = corrector::Corrector::relocalize(
                &mapper, self.router.recent_frames(), &mut self.relocalization_target,
                self.saved_last_pose, request.seed,
            ).await?;
            let Some(transform) = candidate else {
                if self.phase() == SessionPhase::Loaded {
                    self.state.reason = result.message.clone();
                }
                self.state.relocalization = Some(result.clone());
                return Ok(result);
            };
            self.stop_localizer().await;
            self.state.localization_quality = None;
            self.subsystem(mapper.set_map_from_odom(transform).await).await?;
            result
        };
        self.state.reason = if result.succeeded {
            String::new()
        } else {
            result.message.clone()
        };
        self.state.relocalization = Some(result.clone());
        self.install(
            mapper.clone(),
            if result.succeeded {
                SessionPhase::Localized
            } else {
                SessionPhase::Loaded
            },
        );
        if result.succeeded {
            self.start_localizer(mapper);
        }
        Ok(result)
    }
    async fn queued_goal(&mut self, goal: NavigationGoal, reply: Reply<SetGoalResponse>) {
        if reply.is_closed() {
            return;
        }
        let previous = self.state.navigation.as_ref()
            .filter(|current| !current.exploration_child && !terminal(current.status))
            .map(|current| current.goal_id.clone());
        let result = self.goal(goal).await;
        let accepted = result.is_ok();
        let stop_previous = match reply.send(result) {
            Ok(()) if accepted => !self.refresh_navigation_input(),
            Err(Ok(accepted)) => {
                if let Err(error) = self.cancel(&accepted.goal_id, GoalStatus::Cancelled).await {
                    tracing::warn!(%error, "取消未应答的导航目标失败");
                }
                true
            }
            _ => false,
        };
        // 新目标仍由导航桥等待输入，按旧目标号结束尚可能在执行的路线。
        if stop_previous {
            if let Some(previous) = previous {
                if let Err(error) = self.nav.cancel(&previous).await {
                    tracing::warn!(%error, "取消等待接管的旧导航目标失败");
                }
            }
        }
        self.publish();
    }
    async fn goal(&mut self, goal: NavigationGoal) -> Result<SetGoalResponse, Status> {
        if !matches!(
            self.phase(),
            SessionPhase::Mapping | SessionPhase::Exploring | SessionPhase::Localized
        ) {
            return Err(Status::failed_precondition("未定位"));
        }
        self.stop_explorer().await?;
        self.replace_navigation();
        let mapper = self.mapper()?;
        self.nav.set_input_ready(Err("当前导航输入尚未就绪，来源年龄未知".into()));
        let id = if goal.goal_id.is_empty() {
            uuid::Uuid::new_v4().to_string()
        } else {
            goal.goal_id.clone()
        };
        self.state.navigation = Some(NavigationStatus {
            goal_id: id.clone(),
            status: GoalStatus::WaitingInput as i32,
            target: goal.pose.clone(),
            ..Default::default()
        });
        // 当前地图的禁区缓存由地图任务按秒刷新，目标采用它发布的读取结果。
        let refreshed = mapper
            .set_forbidden_zones(
                self.store
                    .root()
                    .join(&self.state.map_name)
                    .join("forbidden_zones.json"),
            )
            .await;
        if let Err(reason) = &refreshed {
            self.state.navigation.as_mut().unwrap().message = reason.clone();
        }
        self.navigation_goal = Some((goal.clone(), Vec::new()));
        if let Err(error) = self.nav.submit(id.clone(), goal, false).await {
            self.navigation_failed(error.message().into());
        }
        Ok(SetGoalResponse { goal_id: id })
    }
    async fn apply_correction(&mut self, event: crate::mapper::CorrectionEvent) {
        self.last_correction = Some(event.clone());
        if let Some(explorer) = self.explorer.as_mut() { explorer.map_replayed(); }
        let Some(status) = self.state.navigation.as_mut().filter(|status| !terminal(status.status)) else { return };
        let target = status.target.as_ref().unwrap();
        let position = crate::mapper::pose_isometry(target).translation.vector;
        let nearest = event.keyframes.iter().min_by(|a, b| {
            let distance = |keyframe: &crate::mapper::CorrectedKeyframe| {
                ((keyframe.old * keyframe.local_pose).translation.vector - position).norm_squared()
            };
            distance(a).total_cmp(&distance(b))
        }).unwrap();
        let pose = crate::mapper::pose_from_isometry(
            nearest.new * nearest.old.inverse() * crate::mapper::pose_isometry(target),
            &target.frame_id, target.timestamp_ns);
        status.target = Some(pose.clone());
        let (goal, boundary) = self.navigation_goal.as_mut().unwrap();
        goal.pose = Some(pose);
        if let Err(error) = self.nav.submit_with_boundary(status.goal_id.clone(), goal.clone(),
            status.exploration_child, boundary.clone()).await {
            self.navigation_failed(error.message().into());
        }
    }
    fn replace_navigation(&mut self) {
        if let Some(old) = self.state.navigation.as_mut() {
            if !terminal(old.status) {
                old.status = GoalStatus::Replaced as i32;
                old.message = "被新目标替换".into();
                old.planned_path.clear();
                old.local_path.clear();
            }
            self.state.previous_navigation = self.state.navigation.clone();
        }
    }
    async fn cancel(&mut self, id: &str, status: GoalStatus) -> Result<(), Status> {
        if let Some(current) =
            self.state.navigation.as_mut().filter(|current| {
                (id.is_empty() || current.goal_id == id) && !terminal(current.status)
            })
        {
            if let Err(error) = self.nav.cancel(&current.goal_id).await {
                current.status = GoalStatus::Failed as i32;
                current.message = error.message().into();
                current.planned_path.clear();
                current.local_path.clear();
                return Err(error);
            }
            current.status = status as i32;
            current.message = "导航已取消".into();
            current.planned_path.clear();
            current.local_path.clear();
        }
        Ok(())
    }
    async fn explore(
        &mut self,
        request: ExplorationRequest,
    ) -> Result<StartExplorationResponse, Status> {
        if !matches!(
            self.phase(),
            SessionPhase::Mapping | SessionPhase::Exploring
        ) {
            return Err(Status::failed_precondition("探索要求正在建图"));
        }
        self.stop_explorer().await?;
        self.cancel("", GoalStatus::Cancelled).await?;
        let mut explorer = Explorer::new(
            self.state.map_name.clone(),
            self.config.map_frame_id.clone(),
            self.state.info.as_ref().unwrap().pipeline == "lio_3d",
        )?;
        let id = uuid::Uuid::new_v4().to_string();
        self.state.exploration = Some(explorer.start(id.clone(), request)?);
        self.explorer = Some(ExplorerWorker::start(
            explorer,
            self.mapper()?,
            self.router.pose.subscribe(),
        ));
        self.state.phase = SessionPhase::Exploring as i32;
        Ok(StartExplorationResponse { exploration_id: id })
    }
    async fn stop_explorer(&mut self) -> Result<(), Status> {
        if self.phase() == SessionPhase::Exploring {
            if let Some(explorer) = &mut self.explorer {
                explorer.stop();
            }
            if let Some(status) = &mut self.state.exploration {
                status.phase = ExplorationPhase::Stopped as i32;
                status.message = "探索已停止".into();
            }
            if self
                .state
                .navigation
                .as_ref()
                .is_some_and(|goal| goal.exploration_child)
            {
                let result = self.cancel("", GoalStatus::Cancelled).await;
                self.state.phase = SessionPhase::Mapping as i32;
                return result;
            }
            self.state.phase = SessionPhase::Mapping as i32;
        }
        Ok(())
    }
    fn progress(&self, request: ExplorationProgressRequest, reply: Reply<ExplorationProgress>) {
        if !matches!(
            self.phase(),
            SessionPhase::Mapping | SessionPhase::Exploring
        ) || self.explorer.is_none()
            || (!request.exploration_id.is_empty()
                && self
                    .state
                    .exploration
                    .as_ref()
                    .is_none_or(|e| e.exploration_id != request.exploration_id))
        {
            let _ = reply.send(Err(Status::failed_precondition("本会话没有该探索进度")));
            return;
        }
        self.explorer.as_ref().unwrap().progress(reply);
    }
    async fn navigation(&mut self, mut status: NavigationStatus) {
        let Some(current) = self
            .state
            .navigation
            .as_ref()
            .filter(|current| current.goal_id == status.goal_id && !terminal(current.status))
        else {
            return;
        };
        status.target = current.target.clone();
        status.exploration_child = current.exploration_child;
        if self.phase() == SessionPhase::Exploring {
            if let Some(explorer) = &self.explorer {
                explorer.feedback(status.clone());
            }
        }
        self.state.navigation = Some(status);
    }
    fn navigation_input_error(&mut self, reason: String) {
        if let Some(goal) = self
            .state
            .navigation
            .as_mut()
            .filter(|goal| !terminal(goal.status))
        {
            goal.message = reason;
        }
    }
    fn refresh_navigation_input(&mut self) -> bool {
        if self.phase() == SessionPhase::Fault {
            return false;
        }
        let Some(route) = self.route.borrow().clone() else {
            return false;
        };
        let refreshed = route.mapper.forbidden_status();
        let readiness = self.navigation_input_status(&route.mapper, route.accept_frames, refreshed.clone());
        let ready = readiness.is_ok();
        self.nav.set_input_ready(readiness);
        if let Err(reason) = refreshed {
            self.navigation_input_error(reason);
        }
        ready
    }
    fn navigation_input_status(&self, mapper: &Mapper, accept_frames: bool, forbidden: Result<(), String>) -> Result<(), String> {
        let mut missing = Vec::new();
        if !accept_frames { missing.push("当前地图尚未接受输入".to_string()); }
        if let Err(reason) = forbidden { missing.push(format!("禁区输入不可用：{reason}")); }
        if !mapper.has_occupancy() { missing.push("占据栅格尚未生成，来源年龄未知".into()); }
        if self.router.pose.borrow().is_none() { missing.push("地图位姿尚未收到，来源年龄未知".into()); }
        if missing.is_empty() { Ok(()) } else { Err(missing.join("；")) }
    }
    async fn exploration_update(&mut self, update: ExplorerTick) {
        if let Some(id) = update.cancel_goal {
            let _ = self.cancel(&id, GoalStatus::Cancelled).await;
        }
        if let Some((id, goal)) = update.goal {
            self.replace_navigation();
            self.state.navigation = Some(NavigationStatus {
                goal_id: id.clone(),
                status: GoalStatus::WaitingInput as i32,
                target: goal.pose.clone(),
                exploration_child: true,
                ..Default::default()
            });
            self.navigation_goal = Some((goal.clone(), update.boundary.clone()));
            if let Err(error) = self
                .nav
                .submit_with_boundary(id, goal, true, update.boundary)
                .await
            {
                self.navigation_failed(error.message().into());
                self.state.navigation.as_mut().unwrap().input_unavailable = true;
                if let (Some(explorer), Some(status)) = (&self.explorer, &self.state.navigation) {
                    explorer.feedback(status.clone());
                }
                return;
            }
        }
        let finished = update.status.phase != ExplorationPhase::Running as i32;
        self.state.exploration = Some(update.status);
        if finished {
            self.state.phase = SessionPhase::Mapping as i32;
            if self
                .state
                .navigation
                .as_ref()
                .is_some_and(|goal| goal.exploration_child)
            {
                let _ = self.cancel("", GoalStatus::Cancelled).await;
            }
        }
    }
    fn navigation_failed(&mut self, reason: String) {
        if let Some(goal) = &mut self.state.navigation {
            goal.status = GoalStatus::Failed as i32;
            goal.message = reason;
            goal.planned_path.clear();
            goal.local_path.clear();
        }
    }
    async fn fail_exploration(&mut self, reason: String) {
        if let Some(explorer) = &self.explorer {
            explorer.fail(reason.clone());
        }
        if let Some(status) = &mut self.state.exploration {
            status.phase = ExplorationPhase::Failed as i32;
            status.message = reason;
            status.stop_reason = "ConsecutiveFailuresExceeded".into();
            status.exploration_complete = false;
        }
        self.state.phase = SessionPhase::Mapping as i32;
        if self
            .state
            .navigation
            .as_ref()
            .is_some_and(|goal| goal.exploration_child)
        {
            let _ = self.cancel("", GoalStatus::Cancelled).await;
        }
    }
    async fn subsystem<T>(&mut self, result: Result<T, String>) -> Result<T, Status> {
        match result {
            Ok(value) => Ok(value),
            Err(reason) => {
                self.fail(reason.clone()).await;
                Err(Status::unavailable(reason))
            }
        }
    }
    async fn fail(&mut self, reason: String) {
        self.stop_localizer().await;
        tracing::error!(%reason, "Geometry 会话进入故障");
        let _ = self.stop_explorer().await;
        let _ = self.cancel("", GoalStatus::Cancelled).await;
        self.route.send_if_modified(|route| {
            if let Some(route) = route.as_mut().filter(|route| route.accept_frames) {
                route.accept_frames = false;
                return true;
            }
            false
        });
        self.nav.set_input_ready(Err("导航输入已停止，来源年龄未知".into()));
        self.state.phase = SessionPhase::Fault as i32;
        self.state.reason = reason;
    }
}
pub(crate) fn terminal(status: i32) -> bool {
    matches!(
        GoalStatus::try_from(status),
        Ok(GoalStatus::Succeeded
            | GoalStatus::Failed
            | GoalStatus::Cancelled
            | GoalStatus::Replaced
            | GoalStatus::Stopped)
    )
}
fn catalog_root() -> PathBuf {
    nuwax_config::resolve_path(
        &nuwax_config::geometry()
            .expect("geometry 配置")
            .map_catalog_root,
    )
}
fn now_ns() -> u64 {
    std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .unwrap()
        .as_nanos() as u64
}
fn transform(
    value: nalgebra::Isometry3<f64>,
    parent: &str,
    child: &str,
    timestamp_ns: u64,
) -> Transform {
    let pose = pose_from_isometry(value, parent, timestamp_ns);
    Transform {
        parent_frame: parent.into(),
        child_frame: child.into(),
        translation: pose.position,
        rotation: pose.orientation,
        timestamp_ns,
    }
}
async fn forward_maps(
    mut routes: watch::Receiver<Option<Route>>,
    maps: watch::Sender<Option<Arc<GridSnapshot>>>,
    faults: mpsc::UnboundedSender<(u64, SessionIssue)>,
    router: FrameRouter,
) {
    loop {
        let route = routes.borrow_and_update().clone();
        maps.send_replace(None);
        if let Some(route) = route {
            let mut updates = route.mapper.map_rx();
            let mut errors = route.mapper.error_rx();
            let mut correction_stopped = route.mapper.correction_stopped_rx();
            let mut poses = route.mapper.pose_rx();
            maps.send_replace(updates.borrow_and_update().clone());
            if let Some(reason) = correction_stopped.borrow_and_update().clone() {
                let _ = faults.send((route.id, SessionIssue::Output(reason)));
            }
            loop {
                tokio::select! {
                    changed = routes.changed() => { if changed.is_err() { return; } break; },
                    changed = updates.changed() => {
                        if changed.is_err() { break; }
                        if routes.borrow().as_ref().is_some_and(|current| current.id == route.id) { maps.send_replace(updates.borrow_and_update().clone()); }
                    },
                    changed = poses.changed() => {
                        if changed.is_err() { break; }
                        if routes.borrow().as_ref().is_some_and(|current| current.id == route.id) { router.refresh_transform(); }
                    },
                    changed = errors.changed() => {
                        if changed.is_err() { break; }
                        if let Some(reason) = errors.borrow_and_update().clone() { let _ = faults.send((route.id, SessionIssue::Fault(reason))); }
                    },
                    event = route.mapper.next_correction_event() => {
                        if let Some(event) = event {
                            let _ = faults.send((route.id, SessionIssue::Correction(event)));
                        }
                    },
                    changed = correction_stopped.changed() => {
                        if changed.is_err() { break; }
                        if let Some(reason) = correction_stopped.borrow_and_update().clone() { let _ = faults.send((route.id, SessionIssue::Output(reason))); }
                    },
                }
            }
        } else if routes.changed().await.is_err() {
            return;
        }
    }
}

#[cfg(test)]
pub(crate) fn test_router(
    mapper: Arc<Mapper>,
) -> (
    FrameRouter,
    watch::Receiver<Option<Pose>>,
    mpsc::UnboundedReceiver<(u64, SessionIssue)>,
) {
    let (_, route) = watch::channel(Some(Route {
        id: mapper.session_id(),
        mapper,
        map_pose: true,
        accept_frames: true,
    }));
    let (pose, pose_rx) = watch::channel(None);
    let (odom, _) = watch::channel(None);
    let (faults, fault_rx) = mpsc::unbounded_channel();
    (
        FrameRouter {
            route,
            pose,
            pose_update: watch::channel(None).0,
            odom,
            faults,
            recent: Default::default(),
        },
        pose_rx,
        fault_rx,
    )
}

#[cfg(test)]
#[path = "session_tests.rs"]
mod tests;

#[cfg(test)]
pub(crate) fn test_block_session(mapper: Arc<Mapper>) -> SessionHandle {
    let (commands, _) = mpsc::unbounded_channel();
    let (_, state) = watch::channel(GeometryState::default());
    let (_, route) = watch::channel(Some(Route {id:mapper.session_id(), mapper,
        map_pose:true, accept_frames:true}));
    let (_, pose) = watch::channel(None);
    let (_, pose_update) = watch::channel(None);
    let (_, maps) = watch::channel(None);
    let (_, map_replays) = watch::channel(());
    let (_, lio) = watch::channel(None);
    let (faults, _) = mpsc::unbounded_channel();
    SessionHandle { commands, state, route, pose, pose_update, maps, map_replays, lio, faults, recent: Default::default() }
}

#[cfg(test)]
pub(crate) fn test_output_session(mapper: Arc<Mapper>) -> (SessionHandle,
    watch::Sender<Option<Pose>>, watch::Sender<Option<Arc<GridSnapshot>>>, watch::Sender<()>) {
    let mut session = test_block_session(mapper);
    let (_, state) = watch::channel(GeometryState { info: Some(RuntimeInfo {
        map_frame_id: "map".into(), odom_frame_id: "odom".into(),
        base_frame_id: "base_link".into(), ..Default::default()
    }), ..Default::default() });
    let (poses, pose) = watch::channel(None);
    let (maps, map) = watch::channel(None);
    let (map_replays, replay) = watch::channel(());
    session.state = state; session.pose = pose; session.maps = map; session.map_replays = replay;
    (session, poses, maps, map_replays)
}
