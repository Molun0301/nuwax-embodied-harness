//! 校正计算：直接调用既有回环优化或全局配准内核，不拥有会话状态。
use crate::{
    mapper::{pose_from_isometry, pose_isometry, Mapper, MappingFrame},
    proto,
};
use nalgebra::{Isometry3, Point3, Quaternion, Translation3, UnitQuaternion};
use nuwax_mapping::loop_closure::options::{PgoOptions};
use nuwax_mapping::loop_closure::{
    CorrectionKeyframe, CorrectionTimeline, LoopClosureCoordinator, LoopClosurePipelineConfig,
    ProcessFrameResult,
};
use nuwax_mapping::relocalization::{
    score_relocalization, relocation_pipeline_cached, relocation_near_seed, local_registration,
    RelocalizationConfig, SourceCloud, TargetCache,
};
use std::sync::Arc;

/// 校正线程只持有静态机体点及请求必需的栅格元数据，不复制整张栅格。
pub(crate) struct CorrectionInput {
    pub frame: MappingFrame,
    pub points: Vec<Point3<f64>>,
    pub source_point_count: usize,
    pub grid: Option<GridMetadata>,
    pub anchor: Isometry3<f64>,
}
impl CorrectionInput {
    pub(crate) fn new(frame: &MappingFrame, indices: &[u32],
        grid: Option<(&nuwax_mapping::OccupancyGrid, u64)>, anchor: Isometry3<f64>) -> Self {
        Self {
            frame: MappingFrame { session_id: frame.session_id, odom_pose: frame.odom_pose.clone(),
                points_body: Vec::new(), ray_origin_body: frame.ray_origin_body,
                mapping_only: frame.mapping_only, sensor_id: frame.sensor_id.clone(), registered_cloud: None },
            points: indices.iter().map(|i| Point3::from(frame.points_body[*i as usize])).collect(),
            source_point_count: frame.points_body.len(),
            grid: grid.map(|(grid, stamp)| GridMetadata::new(grid, stamp)), anchor,
        }
    }
}
pub(crate) struct GridMetadata {
    pub source_timestamp_ns: u64,
    pub width: u32,
    pub height: u32,
    pub resolution: f64,
    pub origin: [f64; 3],
    pub frame_id: String,
}
impl GridMetadata {
    pub(crate) fn new(grid: &nuwax_mapping::OccupancyGrid, stamp: u64) -> Self {
        Self { source_timestamp_ns: stamp, width: grid.width, height: grid.height,
            resolution: grid.resolution, origin: grid.origin, frame_id: grid.frame_id.clone() }
    }
}
pub struct Corrector {
    mode: Mode,
    first_stamp: Option<u64>,
    sequence: u64,
}
enum Mode {
    #[cfg(test)]
    Scripted {
        updates: std::collections::VecDeque<Result<Option<PgoUpdate>, String>>,
        confirmed: std::sync::Arc<std::sync::Mutex<Option<std::time::Instant>>>,
    },
    Relocalization,
    Library(LoopClosureCoordinator),
    Native(Native),
}
struct Native {
    runtime: Option<tokio::runtime::Runtime>,
    owner: Option<nuwax_nav_pgo_bridge::OnlinePgoOwner>,
    ingress: Option<nuwax_nav_pgo_bridge::OnlinePgoIngress>,
    local_poses: std::collections::BTreeMap<u64, Isometry3<f64>>,
    keyframe_config: nuwax_nav_pgo_bridge::PgoBridgeConfig,
    lcm_url:String, mapping_backend:String,lio_backend:String,base_frame:String,
}
#[derive(Clone)]
pub(crate) struct PgoUpdate {
    pub latest: Isometry3<f64>,
    timeline: CorrectionTimeline,
    first_stamp: u64,
}
impl PgoUpdate {
    pub(crate) fn local_poses(&self) -> impl Iterator<Item = (u64, Isometry3<f64>)> + '_ {
        self.timeline.keyframes().iter().map(|keyframe| (
            self.first_stamp + (keyframe.timestamp * 1e9).round() as u64,
            keyframe.local_pose,
        ))
    }
    pub fn correction_at(&self, stamp: u64) -> Isometry3<f64> {
        self.timeline
            .correction_at(stamp.saturating_sub(self.first_stamp) as f64 / 1e9)
            .expect("优化轨迹已由数值内核校验")
    }
}
impl Corrector {
    pub fn new(backend: &str) -> Result<Self, String> {
        if matches!(backend, "none" | "relocalization") {
            return Ok(Self {
                mode: Mode::Relocalization,
                first_stamp: None,
                sequence: 0,
            });
        }
        Self::from_config(
            backend,
            nuwax_config::geometry()?,
            nuwax_config::robot()?,
            nuwax_config::transport()?,
        )
    }
    pub fn from_config(
        backend: &str,
        g: &nuwax_config::sections::Geometry,
        r: &nuwax_config::sections::Robot,
        transport: &nuwax_config::sections::Transport,
    ) -> Result<Self, String> {
        let mode = match backend {
            "none" | "relocalization" => Mode::Relocalization,
            "library_pgo" => {
                let base = if g.lio_backend == "pointlio" {
                    LoopClosurePipelineConfig::for_point_lio()
                } else {
                    LoopClosurePipelineConfig::default()
                };
                let raw = &g.pgo_options;
                let config = PgoOptions::from_json(&raw)?.apply_to(base)?;
                Mode::Library(LoopClosureCoordinator::new(config).map_err(|e| e.to_string())?)
            }
            "native_pgo" => Mode::Native(Native {
                runtime: None,
                owner: None,
                ingress: None,
                local_poses: Default::default(),
                keyframe_config: Default::default(),
                lcm_url: transport.lcm_url.clone(),
                mapping_backend: g.mapping_backend.clone(),
                lio_backend: g.lio_backend.clone(),
                base_frame: r.base_frame.clone(),
            }),
            value => return Err(format!("未知校正后端：{value}")),
        };
        Ok(Self {
            mode,
            first_stamp: None,
            sequence: 0,
        })
    }
    pub(crate) fn process_frame(
        &mut self,
        input: &CorrectionInput,
    ) -> Result<Option<PgoUpdate>, String> {
        let frame = &input.frame;
        let anchor = input.anchor;
        if matches!(self.mode, Mode::Relocalization) {
            return Ok(None);
        }
        if let Mode::Native(owner) = &self.mode {
            if !owner.is_keyframe(pose_isometry(&frame.odom_pose)) {
                return Ok(None);
            }
        }
        let first = *self.first_stamp.get_or_insert(frame.odom_pose.timestamp_ns);
        self.sequence += 1;
        let time = frame.odom_pose.timestamp_ns.saturating_sub(first) as f64 / 1e9;
        let odom = pose_isometry(&frame.odom_pose);
        let points = &input.points;
        match &mut self.mode {
            Mode::Library(owner) => {
                let result = owner
                    .process_frame(time, odom, points)
                    .map_err(|e| e.to_string())?;
                if !matches!(result, ProcessFrameResult::LoopClosed { .. }) {
                    return Ok(None);
                }
                let timeline = owner.corrections().clone();
                let correction = timeline.correction_at(time).map_err(|e| e.to_string())?;
                let frames = timeline
                    .keyframes()
                    .iter()
                    .map(|k| CorrectionKeyframe {
                        timestamp: k.timestamp,
                        local_pose: k.local_pose,
                        optimized_pose: anchor * k.optimized_pose,
                    })
                    .collect();
                let timeline = CorrectionTimeline::new(frames).map_err(|e| e.to_string())?;
                Ok(Some(PgoUpdate {
                    latest: anchor * correction,
                    timeline,
                    first_stamp: first,
                }))
            }
            Mode::Native(owner) => {
                let Some(grid) = input.grid.as_ref() else { return Ok(None) };
                owner.process(frame, points, grid, input.source_point_count, self.sequence, anchor, first)
            }
            Mode::Relocalization => Ok(None),
            #[cfg(test)]
            Mode::Scripted { updates, confirmed } => {
                let result = updates.pop_front().unwrap_or(Ok(None));
                if matches!(result, Ok(Some(_))) {
                    *confirmed.lock().unwrap() = Some(std::time::Instant::now());
                }
                result
            }
        }
    }

    pub async fn relocalize(
        mapper: &Mapper,
        frames: Vec<MappingFrame>,
        cache: &mut Option<Arc<TargetCache>>,
        last_pose: Option<Isometry3<f64>>,
        seed: Option<proto::PlanarSeed>,
    ) -> Result<proto::RelocalizationResult, tonic::Status> {
        let mut attempts = Vec::new();
        let result: Result<proto::RelocalizationResult, tonic::Status> = async {
            let backend = mapper.correction_backend();
            if matches!(backend, "library_pgo" | "native_pgo") {
                return Err(tonic::Status::failed_precondition(
                    "当前配置使用回环校正，不能执行重定位",
                ));
            }
            let target = mapper
                .surface_map()
                .await
                .map_err(tonic::Status::unavailable)?;
            let initial = mapper.map_from_odom();
            let cached = cache.clone();
            let result = tokio::task::spawn_blocking(move || {
                let mut recorded = Vec::new();
                let result = (|| {
                    let Some(target) = target else {
                        return Ok((failed("已加载地图没有可匹配的点云", 0), None, cached));
                    };
                    if frames.is_empty() {
                        return Ok((failed("最近两秒没有可用雷达帧", 0), None, cached));
                    }
                    let target_cache = match cached {
                        Some(cache) => cache,
                        None => {
                            let mut receiver = nuwax_map_chunks::Receiver::new(target.repository.clone());
                            let mut target_points = Vec::new();
                            let mut ground_points = Vec::new();
                            let size = f64::from(target.manifest().voxel_size_m);
                            for reference in &target.manifest().blocks {
                                let (block, ground) = receiver.ground_parts(reference)?;
                                if (target_points.len() + block.len()) * std::mem::size_of::<Point3<f64>>()
                                    > 120 * 1024 * 1024
                                {
                                    return Err("重定位目标点云超过原120MiB预算".into());
                                }
                                target_points.extend(
                                    block
                                        .keys()
                                        .map(|key| nuwax_map_chunks::global_key(reference.key, *key))
                                        .collect::<Result<Vec<_>, _>>()?
                                        .into_iter()
                                        .map(|key| {
                                            Point3::new(
                                                (f64::from(key[0]) + 0.5) * size,
                                                (f64::from(key[1]) + 0.5) * size,
                                                (f64::from(key[2]) + 0.5) * size,
                                            )
                                        }),
                                );
                                ground_points.extend(ground.iter().filter_map(|(_, record)| {
                                    let nuwax_map_chunks::GroundRecordRef::HeightfieldV1(fragment) = record else {
                                        return None;
                                    };
                                    let [x, y, _] = fragment.anchor;
                                    Some(Point3::new(
                                        (f64::from(x) + 0.5) * size,
                                        (f64::from(y) + 0.5) * size,
                                        fragment.height_m,
                                    ))
                                }));
                            }
                            Arc::new(TargetCache::with_ground(
                                &target_points,
                                ground_points,
                                RelocalizationConfig::default(),
                            ))
                        }
                    };
                    let source = SourceCloud::from_rays(frames.iter().flat_map(|frame| {
                        let odom = pose_isometry(&frame.odom_pose);
                        let origin = odom * Point3::from(frame.ray_origin_body);
                        frame
                            .points_body
                            .iter()
                            .map(move |p| (odom * Point3::from(*p), origin))
                    }));
                    let odom = pose_isometry(&frames.last().unwrap().odom_pose);
                    let initials = relocalization_initials(initial, last_pose, seed, odom);
                    let (transform, fitness, outcome) =
                        compute_relocalization(&source, &target_cache, &initials, odom, &mut recorded);
                    let succeeded = outcome == Outcome::Accepted;
                    let last = frames.last().unwrap();
                    let result = proto::RelocalizationResult {
                        succeeded,
                        message: match outcome {
                            Outcome::Accepted => "重定位成功",
                            Outcome::OneDirection => "重定位无法确定位置：周围只有一个方向的墙面，沿墙方向的位置不确定。请移动到能看到拐角或其它方向结构的位置后重试，或给出大致位置",
                            Outcome::Ambiguous => "重定位有歧义：两个位置同样吻合，请转动或移动一小段后重试",
                            Outcome::Unmatched => "重定位未匹配到已加载地图",
                        }
                        .into(),
                        pose: succeeded.then(|| {
                            pose_from_isometry(
                                transform * pose_isometry(&last.odom_pose),
                                &target.manifest().domain.session,
                                last.odom_pose.timestamp_ns,
                            )
                        }),
                        fitness,
                        frames_used: frames.len() as u32,
                        finished_at_ns: now_ns(),
                    };
                    Ok::<_, String>((result, succeeded.then_some(transform), Some(target_cache)))
                })();
                (result, recorded)
            })
            .await
            .map_err(|e| tonic::Status::internal(e.to_string()))?;
            let (computed, recorded) = result;
            attempts = recorded;
            let result = computed.map_err(tonic::Status::unavailable)?;
            let (mut result, transform, cached) = result;
            *cache = cached;
            if let Some(transform) = transform {
                mapper
                    .set_map_from_odom(transform)
                    .await
                    .map_err(tonic::Status::unavailable)?;
                if let Some(pose) = result.pose.as_mut() {
                    pose.frame_id = mapper.map_frame_id().into();
                }
            }
            Ok(result)
        }
        .await;
        let final_result = match &result {
            Ok(result) => result.message.clone(),
            Err(error) => error.to_string(),
        };
        tracing::info!(attempts = ?attempts, final_result = %final_result, "三维重定位尝试汇总");
        result
    }
}
/// 调用方初值独占近域搜索；没有调用方初值时依次使用当前变换和保存位姿。
/// 第二项为真表示自动得到，结果要求水平约束度。
fn relocalization_initials(
    current: Isometry3<f64>,
    last_pose: Option<Isometry3<f64>>,
    seed: Option<proto::PlanarSeed>,
    odom: Isometry3<f64>,
) -> Vec<(Isometry3<f64>, bool)> {
    if let Some(seed) = seed {
        let (roll, pitch, _) = odom.rotation.euler_angles();
        let body_pose = Isometry3::from_parts(
            Translation3::new(seed.x, seed.y, last_pose.map_or(0.0, |p| p.translation.z)),
            UnitQuaternion::from_euler_angles(roll, pitch, seed.yaw),
        );
        // 调用方给的初值：位置由调用方决定，配准只负责对齐，不要求水平约束度。
        return vec![(body_pose * odom.inverse(), false)];
    }
    let mut initials = vec![(current, true)];
    if let Some(saved) = last_pose {
        initials.push((saved * odom.inverse(), true));
    }
    initials
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Outcome {
    Accepted,
    /// 没有结果被接受，且有自动结果只差水平约束度。
    OneDirection,
    Ambiguous,
    Unmatched,
}

fn compute_relocalization(
    source: &SourceCloud,
    target: &TargetCache,
    initials: &[(Isometry3<f64>, bool)],
    odom: Isometry3<f64>,
    attempts: &mut Vec<String>,
) -> (Isometry3<f64>, f64, Outcome) {
    let mut one_direction = false;
    let global = if let Some((seed, false)) = initials.first() {
        relocation_near_seed(source, target, odom, *seed)
    } else {
        let mut best: Option<(f64, Isometry3<f64>)> = None;
        for (index, (initial, _)) in initials.iter().enumerate() {
            let origin = if index == 0 { "当前 map→odom" } else { "保存的最后位姿" };
            let local = match local_registration(source, target, *initial, odom) {
                Ok(local) => local,
                Err(error) => {
                    attempts.push(format!("来源={origin}，墙面适配度=未计算，射线穿透比例=未计算，水平约束度=未计算，拒绝：局部配准出错：{error}"));
                    continue;
                }
            };
            let transform = local.transformation;
            let score = score_relocalization(source, transform, target);
            if best.is_none_or(|(fitness, _)| score.wall_fitness > fitness) {
                best = Some((score.wall_fitness, transform));
            }
            if !score.accepts(&transform) {
                attempts.push(score.diagnostic(
                    origin,
                    &transform,
                    &format!("拒绝：{}", score.rejection_reason(&transform)),
                ));
                continue;
            }
            if !score.constrained() {
                one_direction = true;
                attempts.push(score.diagnostic(origin, &transform, "拒绝：水平约束度未达到0.05"));
                continue;
            }
            attempts.push(score.diagnostic(origin, &transform, "接受"));
            return (transform, score.wall_fitness, Outcome::Accepted);
        }
        relocation_pipeline_cached(source, target, odom, best.map(|(_, transform)| transform))
    };
    attempts.extend(global.attempts);
    let outcome = if global.registration.converged {
        Outcome::Accepted
    } else if one_direction || global.one_direction {
        Outcome::OneDirection
    } else if global.ambiguous {
        Outcome::Ambiguous
    } else {
        Outcome::Unmatched
    };
    (global.registration.transformation, global.fitness, outcome)
}

#[cfg(test)]
#[path = "corrector_tests.rs"]
mod tests;
fn failed(message: &str, frames_used: u32) -> proto::RelocalizationResult {
    proto::RelocalizationResult {
        succeeded: false,
        message: message.into(),
        pose: None,
        fitness: 0.,
        frames_used,
        finished_at_ns: now_ns(),
    }
}
fn now_ns() -> u64 {
    std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .unwrap_or_default()
        .as_nanos() as u64
}
impl Native {
    fn is_keyframe(&self, pose: Isometry3<f64>) -> bool {
        self.local_poses.last_key_value().is_none_or(|(_, previous)| {
            let delta = previous.inverse() * pose;
            delta.translation.vector.norm() >= self.keyframe_config.key_pose_delta_trans
                || delta.rotation.angle().to_degrees() >= self.keyframe_config.key_pose_delta_deg
        })
    }
    fn process(
        &mut self,
        frame: &MappingFrame,
        points: &[Point3<f64>],
        grid: &GridMetadata,
        source_point_count: usize,
        sequence: u64,
        anchor: Isometry3<f64>,
        first: u64,
    ) -> Result<Option<PgoUpdate>, String> {
        if self.runtime.is_none() {
            self.runtime = Some(
                tokio::runtime::Builder::new_multi_thread()
                    .worker_threads(1)
                    .enable_all()
                    .build()
                    .map_err(|e| e.to_string())?,
            );
            let config = nuwax_nav_pgo_bridge::OnlinePgoConfig::new(
                self.lcm_url.clone(),
                frame.session_id as i64,
                1,
            );
            let (owner, ingress) = self
                .runtime
                .as_ref()
                .unwrap()
                .block_on(nuwax_nav_pgo_bridge::OnlinePgoOwner::start(config))
                .map_err(|e| e.to_string())?;
            self.owner = Some(owner);
            self.ingress = Some(ingress);
        }
        self.local_poses.insert(
            frame.odom_pose.timestamp_ns,
            pose_isometry(&frame.odom_pose),
        );
        let request = self.request(frame, points, grid, source_point_count, sequence);
        let response = self.submit(request)?;
        match response.disposition() {
            nuwax_nav_pgo_bridge::ValidatedOnlinePgoDisposition::Correction => {
                let result = response.result();
                let keyframes = result
                    .trajectory
                    .iter()
                    .map(|frame| {
                        let local = *self
                            .local_poses
                            .get(&(frame.source_timestamp_ns as u64))
                            .ok_or("PGO轨迹缺少对应原始位姿")?;
                        let q = frame.rotation_xyzw;
                        let optimized = Isometry3::from_parts(
                            Translation3::from(frame.translation_m),
                            UnitQuaternion::new_normalize(Quaternion::new(q[3], q[0], q[1], q[2])),
                        );
                        Ok(CorrectionKeyframe {
                            timestamp: (frame.source_timestamp_ns as u64).saturating_sub(first)
                                as f64
                                / 1e9,
                            local_pose: local,
                            optimized_pose: anchor * optimized,
                        })
                    })
                    .collect::<Result<Vec<_>, String>>()?;
                let timeline = CorrectionTimeline::new(keyframes).map_err(|e| e.to_string())?;
                let latest = timeline
                    .correction_at(frame.odom_pose.timestamp_ns.saturating_sub(first) as f64 / 1e9)
                    .map_err(|e| e.to_string())?;
                Ok(Some(PgoUpdate {
                    latest,
                    timeline,
                    first_stamp: first,
                }))
            }
            nuwax_nav_pgo_bridge::ValidatedOnlinePgoDisposition::NoCandidate => Ok(None),
            _ => Err(format!(
                "原生PGO拒绝本帧：{}",
                response.result().rejection_reason
            )),
        }
    }

    fn submit(
        &mut self,
        request: nuwax_nav_pgo_bridge::NativePgoRequest,
    ) -> Result<nuwax_nav_pgo_bridge::ValidatedOnlinePgoResult, String> {
        let runtime = self.runtime.as_ref().unwrap();
        let response = runtime.block_on(self.ingress.as_mut().unwrap().submit(request));
        if let Err(error @ nuwax_nav_pgo_bridge::OnlinePgoError::RequestTimedOut { .. }) = &response {
            let owner = self.owner.take().unwrap();
            let diagnostics = owner.request_diagnostics();
            // 等待原有关闭流程完成，保留之前被丢弃的停止原因和有界输出尾部。
            let shutdown = runtime.block_on(owner.shutdown());
            tracing::error!(
                request_sequence = diagnostics.request_sequence,
                submitted_count = diagnostics.submitted.count,
                submitted_last_timestamp_ns = ?diagnostics.submitted.last_timestamp_ns,
                publish_returned_count = diagnostics.publish_returned.count,
                publish_returned_last_timestamp_ns = ?diagnostics.publish_returned.last_timestamp_ns,
                native_received_count = diagnostics.native_received.count,
                native_received_last_timestamp_ns = ?diagnostics.native_received.last_timestamp_ns,
                result_received_count = diagnostics.result_received.count,
                result_received_last_timestamp_ns = ?diagnostics.result_received.last_timestamp_ns,
                stop_reason = ?shutdown.as_ref().map(|s| &s.cause),
                process_stop = ?shutdown.as_ref().map(|s| &s.process),
                stdout_tail = ?shutdown.as_ref().map(|s| String::from_utf8_lossy(&s.logs.stdout.bytes)),
                stderr_tail = ?shutdown.as_ref().map(|s| String::from_utf8_lossy(&s.logs.stderr.bytes)),
                error = %error,
                "原生PGO请求超时取证"
            );
        }
        response.map_err(|error| error.to_string())
    }

    fn request(
        &self,
        frame: &MappingFrame,
        points: &[Point3<f64>],
        grid: &GridMetadata,
        source_point_count: usize,
        sequence: u64,
    ) -> nuwax_codec::lcm::native_pgo::NativePgoRequest {
        use nuwax_codec::lcm::native_pgo as wire;

        let pose = pose_isometry(&frame.odom_pose);
        let p = pose.translation.vector;
        let q = pose.rotation.quaternion();
        let nonce = u128::from(frame.session_id).to_be_bytes();
        let identity = wire::NativePgoRequestIdentity {
            backend: wire::NATIVE_PGO_BACKEND,
            runtime_generation: frame.session_id as i64,
            backend_generation: 1,
            request_sequence: 0,
            mapping_session_id: frame.session_id.to_string(),
            mapping_session_generation: 1,
            mapping_backend_kind: self.mapping_backend.clone(),
            mapping_backend_generation: 1,
            map_frame_generation: 1,
            mapping_commit_id: wire::NativePgoMappingCommitId {
                boot_nonce: nonce,
                sequence: sequence as i64,
            },
            occupancy_revision: sequence as i64,
            cloud_revision: sequence as i64,
            registered_cloud: wire::NativePgoRegisteredCloudProof {
                backend: match self.lio_backend.as_str() {
                    "pointlio" => 3,
                    "fastlio2" => 2,
                    _ => 1,
                },
                runtime_generation: frame.session_id as i64,
                source_sequence: sequence as i64,
                source_timestamp_ns: frame.odom_pose.timestamp_ns as i64,
                source_point_count: source_point_count as i64,
                point_count: points.len() as i64,
            },
            correlated_odom: wire::NativePgoCorrelatedOdomProof {
                source_sequence: sequence as i64,
                source_timestamp_ns: frame.odom_pose.timestamp_ns as i64,
                translation_m: [p.x, p.y, p.z],
                rotation_xyzw: [q.i, q.j, q.k, q.w],
            },
            committed_map: wire::NativePgoCommittedMapProof {
                // 来源属于已提交地图，不能经浮点秒恢复，也不能替换为当前帧时间。
                source_timestamp_ns: grid.source_timestamp_ns as i64,
                width: grid.width as i64,
                height: grid.height as i64,
                resolution_m: grid.resolution,
                origin_x_m: grid.origin[0],
                origin_y_m: grid.origin[1],
            },
            source_timestamp_ns: frame.odom_pose.timestamp_ns as i64,
            map_frame_id: grid.frame_id.clone(),
            odom_frame_id: frame.odom_pose.frame_id.clone(),
            body_frame_id: self.base_frame.clone(),
            points_frame_id: self.base_frame.clone(),
            correction_lease: wire::NativePgoCorrectionLeaseId {
                boot_nonce: nonce,
                generation: 1,
            },
        };
        wire::NativePgoRequest {
            schema_version: wire::NATIVE_PGO_SCHEMA_VERSION_V3,
            identity,
            registered_body_coordinate_count: (points.len() * 3) as i32,
            registered_body_points_xyz: points.iter().flat_map(|p| [p.x, p.y, p.z]).collect(),
        }
    }
}
impl Drop for Native {
    fn drop(&mut self) {
        if let (Some(runtime), Some(owner)) = (&self.runtime, self.owner.take()) {
            let _ = runtime.block_on(owner.shutdown());
        }
    }
}
