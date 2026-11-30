use super::*;
use nuwax_mapping::relocalization::{is_upright, GRAVITY_TILT_MAX_DEG};

impl Corrector {
    pub(crate) fn scripted_for_test(
        updates: Vec<Result<Option<PgoUpdate>, String>>,
    ) -> (Self, std::sync::Arc<std::sync::Mutex<Option<std::time::Instant>>>) {
        let confirmed = std::sync::Arc::new(std::sync::Mutex::new(None));
        (Self {
            mode: Mode::Scripted { updates: updates.into(), confirmed: confirmed.clone() },
            first_stamp: None, sequence: 0,
        }, confirmed)
    }
}

#[test]
fn native_pgo_sends_only_motion_keyframes() {
    let mut corrector = Corrector::from_config(
        "native_pgo", &nuwax_config::test_support::section("geometry"),
        &nuwax_config::test_support::section("robot"),
        &nuwax_config::test_support::section("transport"),
    ).unwrap();
    let first = 1_000_000_000;
    let mut grid = nuwax_mapping::OccupancyGrid::new(8, 8, 0.05);
    grid.frame_id = "map".into();
    for (index, x, roll, expected) in [
        (0, 0., 0., 1), (1, 0.2, 0., 1), (2, 0.5, 0., 2),
        (3, 0.7, 0., 2), (4, 0.7, 10.1_f64.to_radians(), 3),
    ] {
        let mut frame = crate::mapper::tests::room_frame(936, first + index * 1_000_000_000);
        frame.odom_pose = pose_from_isometry(Isometry3::new(
            nalgebra::Vector3::new(x, 0., 0.), nalgebra::Vector3::new(roll, 0., 0.),
        ), "odom", frame.odom_pose.timestamp_ns);
        let indices: Vec<_> = (0..frame.points_body.len() as u32).collect();
        corrector.process_frame(&CorrectionInput::new(&frame, &indices, Some((&grid, frame.odom_pose.timestamp_ns)), Isometry3::identity())).unwrap();
        let Mode::Native(native) = &corrector.mode else { unreachable!() };
        assert_eq!(native.local_poses.len(), expected);
        assert_eq!(corrector.sequence as usize, expected);
        assert_eq!(native.owner.as_ref().unwrap().request_diagnostics().submitted.count, 1);
    }

}

#[test]
fn native_pgo_timeout_logs_request_stages_and_child_output_tail() {
    use std::{io::Write, os::unix::fs::PermissionsExt, sync::{Arc, Mutex}};
    use nuwax_nav_pgo_bridge as bridge;

    #[derive(Clone)]
    struct LogBuffer(Arc<Mutex<Vec<u8>>>);
    impl Write for LogBuffer {
        fn write(&mut self, bytes: &[u8]) -> std::io::Result<usize> {
            self.0.lock().unwrap().extend_from_slice(bytes);
            Ok(bytes.len())
        }
        fn flush(&mut self) -> std::io::Result<()> { Ok(()) }
    }

    let fixture = std::path::PathBuf::from(env!("OUT_DIR"))
        .join(format!("pgo-timeout-{}", std::process::id()));
    std::fs::create_dir_all(&fixture).unwrap();
    let executable = fixture.join("pgo");
    let pid_file = fixture.join("pid");
    // 真实原生端先完成就绪，再暂停收发；不替换生产传输，不修改五秒期限。
    std::fs::write(&executable, format!(
        "#!/bin/sh\nprintf 'N6-20 stdout tail\\n'\nprintf 'N6-20 stderr tail\\n' >&2\nprintf '%s' \"$$\" > '{}'\nexec '{}' \"$@\"\n",
        pid_file.display(), bridge::discovery_native_executable().display()
    )).unwrap();
    std::fs::set_permissions(&executable, std::fs::Permissions::from_mode(0o755)).unwrap();
    std::fs::copy(bridge::discovery_group_guardian_executable(), fixture.join("nuwax-group-guardian")).unwrap();
    let socket = std::net::UdpSocket::bind("127.0.0.1:0").unwrap();
    let port = socket.local_addr().unwrap().port();
    drop(socket);
    let mut config = bridge::OnlinePgoConfig::new(format!("udpm://239.255.76.64:{port}?ttl=0"), 204, 1);
    config.executable = executable;
    assert_eq!(config.result_timeout, std::time::Duration::from_secs(5));
    let runtime = tokio::runtime::Builder::new_multi_thread().worker_threads(1).enable_all().build().unwrap();
    let (owner, ingress) = runtime.block_on(bridge::OnlinePgoOwner::start(config)).unwrap();
    let child: i32 = std::fs::read_to_string(&pid_file).unwrap().parse().unwrap();
    assert_eq!(unsafe { libc::kill(child, libc::SIGSTOP) }, 0);
    let mut corrector = Corrector::from_config(
        "native_pgo", &nuwax_config::test_support::section("geometry"),
        &nuwax_config::test_support::section("robot"), &nuwax_config::test_support::section("transport"),
    ).unwrap();
    let Mode::Native(native) = &mut corrector.mode else { unreachable!() };
    native.runtime = Some(runtime);
    native.owner = Some(owner);
    native.ingress = Some(ingress);
    let stamp = 1_794_200_973_126_363_516;
    let frame = crate::mapper::tests::room_frame(204, stamp);
    let points: Vec<_> = frame.points_body.iter().map(|p| Point3::from(*p)).collect();
    let mut grid = nuwax_mapping::OccupancyGrid::new(8, 8, 0.05);
    grid.frame_id = "map".into();
    let request = native.request(&frame, &points, &GridMetadata::new(&grid, stamp), frame.points_body.len(), 1);
    let buffer = Arc::new(Mutex::new(Vec::new()));
    let writer = LogBuffer(Arc::clone(&buffer));
    let subscriber = tracing_subscriber::fmt().json().with_ansi(false)
        .with_writer(move || writer.clone()).finish();
    let error = tracing::subscriber::with_default(subscriber, || native.submit(request)).unwrap_err();
    assert!(error.contains("request 1 timed out"));
    assert!(native.owner.is_none(), "故障关闭证据已经被消费，不能留待Drop丢弃");
    let text = String::from_utf8(buffer.lock().unwrap().clone()).unwrap();
    let logs: Vec<serde_json::Value> = text.lines().filter_map(|line| serde_json::from_str(line).ok())
        .filter(|row: &serde_json::Value| row["fields"]["message"] == "原生PGO请求超时取证").collect();
    assert_eq!(logs.len(), 1, "故障路径应一次记录完整证据：{text}");
    let fields = &logs[0]["fields"];
    assert_eq!(fields["request_sequence"], 1);
    for (stage, count) in [("submitted", 1), ("publish_returned", 1), ("native_received", 0), ("result_received", 0)] {
        assert_eq!(fields[format!("{stage}_count")], count);
        let last = &fields[format!("{stage}_last_timestamp_ns")];
        assert!(!last.is_null(), "每个阶段必须有最后观察时刻字段");
        if count == 0 { assert_eq!(last, "None"); } else { assert!(last.as_str().unwrap().starts_with("Some(")); }
    }
    assert!(fields["stop_reason"].as_str().unwrap().contains("RequestTimedOut"));
    assert!(fields["process_stop"].as_str().unwrap().contains("SupervisedShutdown"));
    assert!(fields["stdout_tail"].as_str().unwrap().contains("N6-20 stdout tail"));
    assert!(fields["stderr_tail"].as_str().unwrap().contains("N6-20 stderr tail"));
    std::fs::remove_dir_all(fixture).unwrap();
}

impl PgoUpdate {
    pub(crate) fn corrected_trajectory_for_test(
        first_stamp: u64,
        poses: Vec<(f64, Isometry3<f64>, Isometry3<f64>)>,
    ) -> Self {
        let keyframes = poses.into_iter().map(|(timestamp, local_pose, correction)| CorrectionKeyframe {
            timestamp, local_pose, optimized_pose: correction * local_pose,
        }).collect();
        let timeline = CorrectionTimeline::new(keyframes).unwrap();
        let latest = timeline.correction_at(timeline.keyframes().last().unwrap().timestamp).unwrap();
        Self { latest, timeline, first_stamp }
    }
    pub(crate) fn timeline_for_test(first_stamp: u64, poses: Vec<(f64, Isometry3<f64>)>) -> Self {
        let keyframes = poses.into_iter().map(|(timestamp, optimized_pose)| CorrectionKeyframe {
            timestamp, local_pose: Isometry3::identity(), optimized_pose,
        }).collect();
        let timeline = CorrectionTimeline::new(keyframes).unwrap();
        let latest = timeline.correction_at(timeline.keyframes().last().unwrap().timestamp).unwrap();
        Self { latest, timeline, first_stamp }
    }
    pub(crate) fn constant_for_test(first_stamp: u64, correction: Isometry3<f64>) -> Self {
        Self {
            latest: correction,
            timeline: CorrectionTimeline::new(vec![CorrectionKeyframe {
                timestamp: 0.,
                local_pose: Isometry3::identity(),
                optimized_pose: correction,
            }])
            .unwrap(),
            first_stamp,
        }
    }
}

#[test]
fn native_pgo_request_preserves_committed_nanoseconds_and_skips_uncommitted_frames() {
    use crate::{
        mapper::MapperConfig,
        mapping_backend::{self, MappingBackendInput, MappingBackendSpec},
        persistent_occupancy::PersistentOccupancyGrid,
    };
    use nuwax_codec::lcm::native_pgo as wire;

    let stamp = 1_794_200_973_126_363_516;
    let frame = crate::mapper::tests::room_frame(204, stamp);
    let points: Vec<_> = frame.points_body.iter().map(|p| Point3::from(*p)).collect();
    let input = MappingBackendInput {
        source_timestamp_ns: stamp,
        received_at_ns: stamp,
        registered_frame_id: "map".into(),
        sensor_origin_map: frame.ray_origin_body,
        dynamic_frame: None,
        registered_points_map: points.clone(),
    };
    let compute = MapperConfig::default().compute;
    for backend in [
        MappingBackendSpec::Voxel,
        MappingBackendSpec::raytracing_defaults(),
    ] {
        let mut kernel = backend.into_kernel(compute.window_capacity);
        let candidate = mapping_backend::compute_candidate_in_place(&mut kernel, &input, compute)
            .unwrap()
            .unwrap();
        let grid =
            PersistentOccupancyGrid::from_observation(&candidate.latest_frame_occupancy)
                .unwrap();
        let committed_stamp = candidate.source_timestamp_ns;
        assert_eq!(committed_stamp, stamp);
        assert_eq!((grid.grid.ts * 1e9) as u64, stamp - 124);

        for (lio_backend, backend_id) in [("fastlio2", 2), ("pointlio", 3)] {
            let mut geometry: nuwax_config::sections::Geometry =
                nuwax_config::test_support::section("geometry");
            geometry.mapping_backend = backend.stable_name().into();
            geometry.lio_backend = lio_backend.into();
            let corrector = Corrector::from_config(
                "native_pgo",
                &geometry,
                &nuwax_config::test_support::section("robot"),
                &nuwax_config::test_support::section("transport"),
            )
            .unwrap();
            let Mode::Native(owner) = &corrector.mode else {
                unreachable!()
            };
            let mut request = owner.request(&frame, &points, &GridMetadata::new(&grid.grid, committed_stamp), frame.points_body.len(), 1);
            // 在线拥有方在封装请求前分配请求序号；这里只验证构造与编码，不启动通信。
            request.identity.request_sequence = 1;
            let encoded = wire::encode_native_pgo_request_wire(&request).unwrap();
            let decoded = wire::decode_native_pgo_request_wire(&encoded).unwrap();
            assert_eq!(decoded, request);
            assert_eq!(
                decoded.identity.committed_map.source_timestamp_ns,
                stamp as i64
            );
            assert_eq!(
                decoded.identity.registered_cloud.source_timestamp_ns,
                stamp as i64
            );
            assert_eq!(
                decoded.identity.correlated_odom.source_timestamp_ns,
                stamp as i64
            );
            assert_eq!(decoded.identity.source_timestamp_ns, stamp as i64);
            assert_eq!(decoded.identity.registered_cloud.backend, backend_id);

            crate::mapper::tests::frames_without_candidate_keep_session_healthy(backend, corrector, &frame);
        }
    }
}

fn compute_for_test(
    source: &[Point3<f64>],
    target: &[Point3<f64>],
    initial: Isometry3<f64>,
) -> (Isometry3<f64>, f64, bool) {
    let source = SourceCloud::from_rays(source.iter().map(|p| (*p, Point3::origin())));
    let min = target.iter().map(|point| point.z).fold(f64::INFINITY, f64::min);
    let ground = target.iter().filter(|point| point.z <= min + 0.02).copied().collect();
    let target = TargetCache::with_ground(target, ground, RelocalizationConfig::default());
    let (pose, fitness, outcome) =
        compute_relocalization(&source, &target, &[(initial, true)], Isometry3::identity(), &mut Vec::new());
    (pose, fitness, outcome == Outcome::Accepted)
}

#[test]
fn relocalization_initials_keep_order_saved_height_and_odometry_tilt() {
    let current = Isometry3::translation(100.0, 0.0, 0.0);
    let saved = Isometry3::translation(8.0, -4.0, 1.3);
    let odom = Isometry3::from_parts(
        Translation3::new(2.0, 3.0, 0.4),
        UnitQuaternion::from_euler_angles(0.04, -0.06, 0.8),
    );
    let initials = relocalization_initials(
        current,
        Some(saved),
        Some(proto::PlanarSeed {
            x: 5.0,
            y: 6.0,
            yaw: 1.1,
        }),
        odom,
    );
    assert_eq!(initials.len(), 1);
    assert_eq!(initials.iter().map(|(_, automatic)| *automatic).collect::<Vec<_>>(), [false],
        "只有调用方给的初值不要求水平约束度");
    let body = initials[0].0 * odom;
    assert_transform(
        body,
        Isometry3::from_parts(
            Translation3::new(5.0, 6.0, 1.3),
            UnitQuaternion::from_euler_angles(0.04, -0.06, 1.1),
        ),
    );
    assert_eq!(
        relocalization_initials(current, None, None, odom),
        vec![(current, true)]
    );
    let automatic = relocalization_initials(current, Some(saved), None, odom);
    assert_eq!(automatic.len(), 2);
    assert!(automatic.iter().all(|(_, automatic)| *automatic));
    assert_transform(automatic[0].0, current);
    assert_transform(automatic[1].0 * odom, saved);
    let without_saved = relocalization_initials(
        current,
        None,
        Some(proto::PlanarSeed {
            x: 5.0,
            y: 6.0,
            yaw: 1.1,
        }),
        odom,
    );
    assert_eq!(without_saved.len(), 1);
    assert!(((without_saved[0].0 * odom).translation.z).abs() < 1e-9);
}

fn local_consensus_source() -> Vec<Point3<f64>> {
    let mut points = Vec::new();
    for a in 0..47 {
        for b in 0..32 {
            let (x, y) = (-3.0 + a as f64 * 0.13, -2.0 + b as f64 * 0.13);
            points.extend([Point3::new(x, y, -1.0), Point3::new(x, y, 1.73)]);
        }
    }
    for z in 0..22 {
        let z = -1.0 + z as f64 * 0.13;
        for a in 0..47 {
            let x = -3.0 + a as f64 * 0.13;
            points.extend([Point3::new(x, -2.0, z), Point3::new(x, 2.03, z)]);
        }
        for b in 0..32 {
            let y = -2.0 + b as f64 * 0.13;
            points.extend([Point3::new(-3.0, y, z), Point3::new(2.98, y, z)]);
        }
    }
    points
}
fn asymmetric_consensus_source() -> Vec<Point3<f64>> {
    let mut points = local_consensus_source();
    for z in 0..21 {
        let z = -0.95 + z as f64 * 0.13;
        for step in 0..21 {
            let step = step as f64 * 0.13;
            points.push(Point3::new(-1.8, -1.7 + step, z));
            points.push(Point3::new(-1.8 + step, -1.7, z));
        }
    }
    points
}

fn assert_transform(actual: Isometry3<f64>, expected: Isometry3<f64>) {
    let error = actual.inverse() * expected;
    assert!(
        error.translation.vector.norm() < 0.05,
        "平移误差：{error:?}"
    );
    assert!(
        error.rotation.angle().to_degrees() < 1.0,
        "朝向误差：{error:?}"
    );
}

#[test]
fn relocalization_local_consensus_accepts_supported_seed() {
    let source = asymmetric_consensus_source();
    let truth = Isometry3::from_parts(
        Translation3::new(31.0, 18.0, 0.2),
        UnitQuaternion::from_euler_angles(0.0, 0.0, 0.7),
    );
    let target: Vec<_> = source.iter().map(|p| truth * p).collect();
    let initial = Isometry3::from_parts(
        Translation3::new(0.3, -0.4, 0.0),
        UnitQuaternion::from_euler_angles(0.0, 0.0, 10_f64.to_radians()),
    );
    let initial = Isometry3::from_parts(
        truth.translation * initial.translation,
        truth.rotation * initial.rotation,
    );
    let (actual, fitness, succeeded) = compute_for_test(&source, &target, initial);
    assert!(succeeded);
    assert!(fitness >= 0.45 && fitness <= 1.0);
    assert_transform(actual, truth);
}

#[test]
fn relocalization_local_consensus_uses_second_initial_after_first_fails() {
    let points = asymmetric_consensus_source();
    let truth = Isometry3::translation(80.0, 60.0, 0.2);
    let target_points: Vec<_> = points.iter().map(|p| truth * p).collect();
    let ground = points.iter().filter(|p| p.z == -1.0).map(|p| truth * p).collect();
    let target = TargetCache::with_ground(&target_points, ground, RelocalizationConfig::default());
    let source = SourceCloud::from_rays(points.iter().map(|p| (*p, Point3::origin())));
    let odom = Isometry3::identity();
    let first = local_registration(&source, &target, odom, odom).unwrap();
    assert!(!first.mse.is_finite());
    let initials = relocalization_initials(
        odom,
        Some(truth),
        None,
        odom,
    );
    let mut attempts = Vec::new();
    let (actual, _, outcome) =
        compute_relocalization(&source, &target, &initials, odom, &mut attempts);
    assert_eq!(outcome, Outcome::Accepted);
    assert_transform(actual, truth);
    assert!(attempts[0].contains("来源=当前 map→odom") && attempts[0].contains("作为整图搜索下限"));
    assert!(attempts[1].contains("来源=保存的最后位姿") && attempts[1].contains("作为整图搜索下限"));
    assert!(attempts[2..].iter().any(|line| line.contains("全局") && line.ends_with("，接受")), "{attempts:?}");
}

#[test]
fn relocalization_local_error_continues_to_second_initial_and_then_global() {
    let points = asymmetric_consensus_source();
    let mut target_points = points.clone();
    // 远处目标在双精度中有限，超过原生点云单精度范围，用于触发现有内核错误通道。
    target_points.extend(points.iter().map(|p| Point3::new(1e40, p.y, p.z)));
    let ground = points.iter().filter(|p| p.z == -1.0).copied().collect();
    let target = TargetCache::with_ground(&target_points, ground, RelocalizationConfig::default());
    let source = SourceCloud::from_rays(points.iter().map(|p| (*p, Point3::origin())));
    let bad = Isometry3::translation(1e40, 0.0, 0.0);
    let odom = Isometry3::identity();
    assert!(local_registration(&source, &target, bad, odom).is_err());
    let (pose, fitness, outcome) =
        compute_relocalization(&source, &target, &[(bad, true), (odom, true)], odom, &mut Vec::new());
    assert_eq!(outcome, Outcome::Accepted);
    assert!(fitness >= 0.45);
    assert_transform(pose, odom);
    let global = relocation_pipeline_cached(&source, &target, odom, &[]);
    assert!(global.fitness >= 0.45);
    let actual = compute_relocalization(&source, &target, &[(bad, true), (bad, true)], odom, &mut Vec::new());
    assert_eq!(actual.0, global.registration.transformation);
    assert_eq!(actual.1, global.fitness);
    assert_eq!(actual.2 == Outcome::Accepted, global.registration.converged);
}

#[test]
fn relocalization_local_consensus_preserves_nonzero_anchor_and_reuses_registration() {
    let points = asymmetric_consensus_source();
    let truth = Isometry3::from_parts(
        Translation3::new(2.0, -3.0, 0.4),
        UnitQuaternion::from_euler_angles(0.0, 0.0, 0.7),
    );
    let target_points: Vec<_> = points.iter().map(|p| truth * p).collect();
    let ground = points.iter().filter(|p| p.z == -1.0).map(|p| truth * p).collect();
    let target = TargetCache::with_ground(&target_points, ground, RelocalizationConfig::default());
    let source = SourceCloud::from_rays(points.iter().map(|p| (*p, Point3::origin())));
    let mut registration =
        Isometry3::from_parts(Translation3::new(2.03, -3.02, 0.41), truth.rotation);
    for _ in 0..2 {
        let (actual, _, outcome) =
            compute_relocalization(&source, &target, &[(registration, true)], Isometry3::identity(), &mut Vec::new());
        assert_eq!(outcome, Outcome::Accepted);
        assert_transform(actual, truth);
        registration = actual;
    }
}

#[test]
fn relocalization_local_consensus_rejects_tilted_estimate() {
    let source = local_consensus_source();
    let tilted = Isometry3::from_parts(
        Translation3::identity(),
        UnitQuaternion::from_euler_angles(20_f64.to_radians(), 0.0, 0.0),
    );
    let target: Vec<_> = source.iter().map(|p| tilted * p).collect();
    let (actual, _, succeeded) = compute_for_test(&source, &target, tilted);
    assert!(!succeeded || is_upright(&actual, GRAVITY_TILT_MAX_DEG));
}

#[tokio::test]
async fn relocalization_global_ambiguity_keeps_mapper_transform_and_exact_message() {
    use crate::mapper::MapperConfig;
    use tracing::instrument::WithSubscriber;
    let source = asymmetric_consensus_source();
    let a = Isometry3::translation(6.0, 0.0, 0.0);
    let b = Isometry3::translation(18.0, 0.0, 0.0);
    let mut frame = crate::mapper::tests::room_frame(991, 1_000_000_000);
    frame.ray_origin_body = [6.0, 0.0, 0.0];
    frame.points_body = source
        .iter()
        .flat_map(|p| [a * p, b * p])
        .map(|p| [p.x, p.y, p.z])
        .collect();
    let mut config = MapperConfig::default();
    config.confirmation.standing_ground_z_m = -1.0;
    // 房间甲的保存初值能通过旧局部判定，整图还要比较同样吻合的房间乙。
    let cloud = SourceCloud::from_rays(source.iter().map(|p| (*p, Point3::origin())));
    let occupied: Vec<_> = source.iter().flat_map(|p| [a * p, b * p]).collect();
    let local_target = TargetCache::new(&occupied, RelocalizationConfig::default());
    let local = local_registration(&cloud, &local_target, a, Isometry3::identity()).unwrap();
    let score = score_relocalization(&cloud, local.transformation, &local_target);
    assert!(score.accepts(&local.transformation) && score.constrained(), "{score:?}");
    let mapper = Mapper::start(991, config.clone()).unwrap();
    mapper.feed(frame);
    let snapshot = mapper.snapshot().await.unwrap();
    mapper.shutdown().await.unwrap();
    let loaded = Mapper::load(992, config, snapshot, true).unwrap();
    let before = Isometry3::translation(100.0, 100.0, 0.0);
    loaded.set_map_from_odom(before).await.unwrap();
    let mut current = crate::mapper::tests::room_frame(992, 2_000_000_000);
    current.points_body = source.iter().map(|p| [p.x, p.y, p.z]).collect();
    current.ray_origin_body = [0.0; 3];
    let (buffer, subscriber) = relocalization_log_capture();
    let result = Corrector::relocalize(&loaded, vec![current], &mut None, Some(a), None)
        .with_subscriber(subscriber).await.unwrap();
    assert!(!result.succeeded);
    assert_eq!(
        result.message,
        "重定位有歧义：两个位置同样吻合，请转动或移动一小段后重试"
    );
    assert!(result.pose.is_none());
    assert_eq!(loaded.map_from_odom(), before);
    let attempts = assert_relocalization_log(&buffer, &result.message);
    assert!(attempts.contains("来源=当前 map→odom"));
    assert!(attempts.contains("来源=保存的最后位姿") && attempts.contains("作为整图搜索下限"));
    assert!(attempts.contains("来源=全局第") && attempts.contains("精配准"));
    assert!(attempts.contains("拒绝：两个不同位置同样吻合，存在歧义"));
    loaded.shutdown().await.unwrap();
}

/// 一面沿 y 的长直墙（x=2.05）和地面，外加 y=-6.05 处 0.5 米长的一小段垂直墙。
/// 坐标取 0.1 米体素的中心，降采样后仍是规则网格，法线不受网格混叠影响。
fn one_wall_scene() -> Vec<Point3<f64>> {
    let mut points = Vec::new();
    for b in 0..=240 {
        let y = -11.95 + b as f64 * 0.1;
        points.extend((0..=25).map(|c| Point3::new(2.05, y, 0.05 + c as f64 * 0.1)));
        points.extend((0..=30).map(|a| Point3::new(-0.95 + a as f64 * 0.1, y, 0.0)));
    }
    for a in 0..5 {
        points.extend((0..=25).map(|c| Point3::new(1.55 + a as f64 * 0.1, -6.05, 0.05 + c as f64 * 0.1)));
    }
    points
}

#[tokio::test]
async fn one_direction_walls_reject_automatic_results_but_accept_a_caller_seed() {
    use crate::mapper::MapperConfig;
    let scene = one_wall_scene();
    let origin = [0.5, 0.0, 0.5];
    let mut frame = crate::mapper::tests::room_frame(993, 1_000_000_000);
    frame.points_body = scene.iter().map(|p| [p.x, p.y, p.z]).collect();
    frame.ray_origin_body = origin;
    let mut config = MapperConfig::default();
    config.confirmation.standing_ground_z_m = 0.0;
    let mapper = Mapper::start(993, config.clone()).unwrap();
    mapper.feed(frame);
    let snapshot = mapper.snapshot().await.unwrap();
    mapper.shutdown().await.unwrap();
    let loaded = Mapper::load(994, config, snapshot, true).unwrap();
    // 真实 map→odom 为单位变换；当前 map→odom 与保存的最后位姿都沿墙偏 4 米。
    let saved = Isometry3::translation(0.0, 4.0, 0.0);
    loaded.set_map_from_odom(saved).await.unwrap();
    let mut current = crate::mapper::tests::room_frame(994, 2_000_000_000);
    current.ray_origin_body = origin;
    // 视野 8 米内、墙角这一侧（墙角挡住其后的墙面）。
    current.points_body = scene
        .iter()
        .filter(|p| (p.x - origin[0]).hypot(p.y) <= 8.0 && p.y > -6.1)
        .map(|p| [p.x, p.y, p.z])
        .collect();
    let corner = current.points_body.iter().filter(|p| p[0] < 2.0 && p[2] > 0.0).count();
    let walls = current.points_body.iter().filter(|p| p[0] > 2.0).count();
    assert!(corner * 20 < walls, "墙角占墙面点不到 5%：{corner}/{walls}");
    // 对照：从偏 4 米的初值配准，结果满足原有四个条件，只差水平约束度。
    let source = SourceCloud::from_rays(
        current.points_body.iter().map(|p| (Point3::from(*p), Point3::from(origin))),
    );
    let ground = scene.iter().filter(|p| p.z == 0.0).copied().collect();
    let target = TargetCache::with_ground(&scene, ground, RelocalizationConfig::default());
    let wrong = local_registration(&source, &target, saved, Isometry3::identity())
        .unwrap()
        .transformation;
    let score = score_relocalization(&source, wrong, &target);
    assert!(score.accepts(&wrong) && !score.constrained(), "{score:?}");
    assert!((wrong.translation.y - 4.0).abs() < 0.2, "{wrong:?}");
    // 全局阶段单独看：最好的候选满足原有条件，只差水平约束度，不接受。
    let global = relocation_pipeline_cached(&source, &target, Isometry3::identity(), &[]);
    assert!(!global.registration.converged && global.one_direction, "{global:?}");
    let result = Corrector::relocalize(&loaded, vec![current.clone()], &mut None, Some(saved), None)
        .await
        .unwrap();
    assert!(!result.succeeded);
    assert_eq!(
        result.message,
        "重定位无法确定位置：周围只有一个方向的墙面，沿墙方向的位置不确定。请移动到能看到拐角或其它方向结构的位置后重试，或给出大致位置"
    );
    assert!(result.pose.is_none());
    assert_eq!(loaded.map_from_odom(), saved);
    // 调用方给出正确初值：不要求水平约束度，配准对齐后成功。
    let seeded = Corrector::relocalize(
        &loaded,
        vec![current],
        &mut None,
        Some(saved),
        Some(proto::PlanarSeed { x: 0.0, y: 0.0, yaw: 0.0 }),
    )
    .await
    .unwrap();
    assert!(seeded.succeeded, "{}", seeded.message);
    let error = loaded.map_from_odom().translation.vector.norm();
    assert!(error < 0.05, "初值成功后的误差 {error}");
    loaded.shutdown().await.unwrap();
}

#[test]
fn horizontal_constraint_needs_walls_in_two_directions() {
    // 地面与 x=±2.95 两面墙；有没有 y=±1.95 两面墙两种情形。
    let room = |with_cross_walls: bool| {
        let mut points = Vec::new();
        for a in 0..60 {
            for b in 0..40 {
                points.push(Point3::new(-2.95 + a as f64 * 0.1, -1.95 + b as f64 * 0.1, 0.0));
            }
        }
        for c in 0..20 {
            let z = 0.05 + c as f64 * 0.1;
            for b in 0..40 {
                let y = -1.95 + b as f64 * 0.1;
                points.extend([Point3::new(-2.95, y, z), Point3::new(2.95, y, z)]);
            }
            if with_cross_walls {
                for a in 0..60 {
                    let x = -2.95 + a as f64 * 0.1;
                    points.extend([Point3::new(x, -1.95, z), Point3::new(x, 1.95, z)]);
                }
            }
        }
        points
    };
    for (with_cross_walls, constrained) in [(true, true), (false, false)] {
        let points = room(with_cross_walls);
        let target = TargetCache::new(&points, RelocalizationConfig::default());
        let source = SourceCloud::from_rays(points.iter().map(|p| (*p, Point3::new(0.0, 0.0, 1.0))));
        let score = score_relocalization(&source, Isometry3::identity(), &target);
        assert!(score.accepts(&Isometry3::identity()), "{score:?}");
        assert_eq!(score.constrained(), constrained, "{score:?}");
    }
}

#[tokio::test]
async fn caller_seed_replaces_an_accepted_wrong_map_transform() {
    use crate::mapper::MapperConfig;
    use tracing::instrument::WithSubscriber;
    let points = local_consensus_source();
    let truth = Isometry3::translation(6.0, 0.0, 0.0);
    let wrong = Isometry3::translation(18.0, 0.0, 0.0);
    let mut frame = crate::mapper::tests::room_frame(995, 1_000_000_000);
    frame.ray_origin_body = [6.0, 0.0, 0.0];
    // 两个相同房间都能通过原有接受条件，复现错误结果抢先被采用。
    frame.points_body = points.iter().flat_map(|p| [truth * p, wrong * p])
        .map(|p| [p.x, p.y, p.z]).collect();
    let mut config = MapperConfig::default();
    config.confirmation.standing_ground_z_m = -1.0;
    let mapper = Mapper::start(995, config.clone()).unwrap();
    mapper.feed(frame);
    let snapshot = mapper.snapshot().await.unwrap();
    mapper.shutdown().await.unwrap();
    let loaded = Mapper::load(996, config, snapshot, true).unwrap();
    loaded.set_map_from_odom(Isometry3::translation(100.0, 100.0, 0.0)).await.unwrap();
    let mut current = crate::mapper::tests::room_frame(996, 2_000_000_000);
    current.points_body = points.iter().map(|p| [p.x, p.y, p.z]).collect();
    current.ray_origin_body = [0.0; 3];
    let mut cache = None;
    let first = Corrector::relocalize(&loaded, vec![current.clone()], &mut cache, None,
        Some(proto::PlanarSeed { x: 18.0, y: 0.0, yaw: 0.0 })).await.unwrap();
    assert!(first.succeeded, "{}", first.message);
    assert_transform(loaded.map_from_odom(), wrong);
    let (buffer, subscriber) = relocalization_log_capture();
    let second = Corrector::relocalize(&loaded, vec![current.clone()], &mut cache, Some(wrong),
        Some(proto::PlanarSeed { x: 6.3, y: -0.2, yaw: 10.0_f64.to_radians() }))
        .with_subscriber(subscriber).await.unwrap();
    assert!(second.succeeded, "{}", second.message);
    let attempts = assert_relocalization_log(&buffer, &second.message);
    assert!(attempts.contains("来源=调用方初值") && attempts.contains("接受"));
    assert!(!attempts.contains("map→odom") && !attempts.contains("保存的最后位姿") && !attempts.contains("全局"));
    let actual = loaded.map_from_odom();
    assert_transform(actual, truth);
    // 自动初值已经正确，错误调用方初值仍必须失败，并保留已采用的变换。
    let (buffer, subscriber) = relocalization_log_capture();
    let failed = Corrector::relocalize(&loaded, vec![current], &mut cache, Some(truth),
        Some(proto::PlanarSeed { x: 150.0, y: 160.0, yaw: 0.0 }))
        .with_subscriber(subscriber).await.unwrap();
    assert!(!failed.succeeded && failed.pose.is_none());
    assert_eq!(failed.message, "重定位未匹配到已加载地图");
    assert_eq!(loaded.map_from_odom(), actual);
    let attempts = assert_relocalization_log(&buffer, &failed.message);
    assert!(attempts.contains("来源=调用方初值") && attempts.contains("初值附近没有生成可评分候选"));
    assert!(!attempts.contains("map→odom") && !attempts.contains("保存的最后位姿") && !attempts.contains("全局"));
    // 没有帧时同样只有一条汇总日志，没有伪造任何初值评分。
    let (buffer, subscriber) = relocalization_log_capture();
    let empty = Corrector::relocalize(&loaded, Vec::new(), &mut cache, None, None)
        .with_subscriber(subscriber).await.unwrap();
    assert_eq!(empty.message, "最近两秒没有可用雷达帧");
    assert_eq!(assert_relocalization_log(&buffer, &empty.message), "[]");
    loaded.shutdown().await.unwrap();
}

#[derive(Clone)]
struct RelocalizationLogBuffer(Arc<std::sync::Mutex<Vec<u8>>>);
impl std::io::Write for RelocalizationLogBuffer {
    fn write(&mut self, bytes: &[u8]) -> std::io::Result<usize> {
        self.0.lock().unwrap().extend_from_slice(bytes);
        Ok(bytes.len())
    }
    fn flush(&mut self) -> std::io::Result<()> { Ok(()) }
}
fn relocalization_log_capture() -> (Arc<std::sync::Mutex<Vec<u8>>>, impl tracing::Subscriber + Send + Sync) {
    let buffer = Arc::new(std::sync::Mutex::new(Vec::new()));
    let writer = RelocalizationLogBuffer(Arc::clone(&buffer));
    let subscriber = tracing_subscriber::fmt().json().with_ansi(false)
        .with_writer(move || writer.clone()).finish();
    (buffer, subscriber)
}
fn assert_relocalization_log(buffer: &Arc<std::sync::Mutex<Vec<u8>>>, message: &str) -> String {
    let text = String::from_utf8(buffer.lock().unwrap().clone()).unwrap();
    let logs: Vec<serde_json::Value> = text.lines().map(|line| serde_json::from_str(line).unwrap())
        .filter(|row: &serde_json::Value| row["fields"]["message"] == "三维重定位尝试汇总").collect();
    assert_eq!(logs.len(), 1, "一次重定位只能有一条汇总日志：{text}");
    assert_eq!(logs[0]["level"], "INFO");
    assert_eq!(logs[0]["fields"]["final_result"], message);
    let attempts = logs[0]["fields"]["attempts"].as_str().unwrap();
    if attempts != "[]" {
        for field in ["墙面适配度=", "射线穿透比例=", "水平约束度="] {
            assert!(attempts.contains(field), "缺少{field}：{text}");
        }
    }
    eprintln!("重定位日志样例：{}", logs[0]);
    attempts.into()
}

#[test]
fn caller_seed_mismatch_does_not_use_automatic_initials_or_global() {
    let points = local_consensus_source();
    let ground = points.iter().filter(|p| p.z == -1.0).copied().collect();
    let target = TargetCache::with_ground(&points, ground, RelocalizationConfig::default());
    let source = SourceCloud::from_rays(points.iter().map(|p| (*p, Point3::origin())));
    let odom = Isometry3::identity();
    let initials = relocalization_initials(odom, Some(odom),
        Some(proto::PlanarSeed { x: 150.0, y: 160.0, yaw: 0.0 }), odom);
    let mut attempts = Vec::new();
    let (_, _, outcome) = compute_relocalization(&source, &target, &initials, odom, &mut attempts);
    assert_eq!(outcome, Outcome::Unmatched);
    assert_eq!(attempts.len(), 1, "{attempts:?}");
    assert!(attempts[0].contains("来源=调用方初值") && attempts[0].contains("拒绝"));
    assert!(!attempts[0].contains("全局"));
}

#[test]
fn caller_seed_without_saved_ground_has_no_candidate() {
    let points = local_consensus_source();
    let target = TargetCache::new(&points, RelocalizationConfig::default());
    let source = SourceCloud::from_rays(points.iter().map(|p| (*p, Point3::origin())));
    let odom = Isometry3::identity();
    let mut attempts = Vec::new();
    // 即使初值正确，未随地图保存地面高度时也无法生成搜索候选。
    let (_, _, outcome) = compute_relocalization(&source, &target, &[(odom, false)], odom, &mut attempts);
    assert_eq!(outcome, Outcome::Unmatched);
    assert_eq!(attempts.len(), 1, "{attempts:?}");
    assert!(attempts[0].contains("来源=调用方初值")
        && attempts[0].contains("初值附近没有生成可评分候选"));
    assert!(!attempts[0].contains("全局"));
}

#[test]
fn library_retains_only_actually_accepted_keyframe_poses() {
    let mut corrector = Corrector {
        mode: Mode::Library(
            LoopClosureCoordinator::new(LoopClosurePipelineConfig::default()).unwrap(),
        ),
        first_stamp: None,
        sequence: 0,
    };
    for (stamp, x, expected) in [(1, 0., 1), (100_000_001, 0.01, 1), (1_000_000_001, 2., 2)] {
        let mut frame = crate::mapper::tests::room_frame(201, stamp);
        frame.odom_pose.position.as_mut().unwrap().x = x;
        let indices: Vec<_> = (0..frame.points_body.len() as u32).collect();
        assert!(corrector
            .process_frame(&CorrectionInput::new(&frame, &indices, None, Isometry3::identity()))
            .unwrap()
            .is_none());
        let Mode::Library(owner) = &corrector.mode else {
            unreachable!()
        };
        assert_eq!(owner.corrections().keyframes().len(), expected);
    }
}

#[tokio::test]
async fn accepted_pgo_loop_rebuilds_real_map_and_corrects_pose() {
    use crate::mapper::{MapperConfig, MappingFrame};
    let world: Vec<_> = (-20..=20)
        .flat_map(|a| {
            (-10..=20).flat_map(move |b| {
                let u = a as f64 * 0.1;
                let v = b as f64 * 0.1;
                [
                    Point3::new(4., u, v),
                    Point3::new(u + 1., 3., v),
                    Point3::new(u + 1., v, -1.),
                ]
            })
        })
        .collect();
    let config = MapperConfig {
        correction_backend: "library_pgo".into(),
        compute: crate::mapping_backend::MappingBackendComputeConfig {
            window_capacity: 32_768,
            ..MapperConfig::default().compute
        },
        ..Default::default()
    };
    let corrected = Mapper::start(202, config.clone()).unwrap();
    let raw = Mapper::start(
        203,
        MapperConfig {
            correction_backend: "none".into(),
            ..config
        },
    )
    .unwrap();
    let mut last = None;
    let mut before_loop = None;
    let mut after_loop = None;
    let mut previous_transform = Isometry3::identity();
    let mut reference = Corrector {
        mode: Mode::Library(
            LoopClosureCoordinator::new(LoopClosurePipelineConfig::default()).unwrap(),
        ),
        first_stamp: None,
        sequence: 0,
    };
    let mut reference_transform = Isometry3::identity();
    for step in 0..=24 {
        let x = if step <= 10 {
            step as f64 * 0.5
        } else {
            (20 - step.min(20)) as f64 * 0.5
        };
        let truth = Isometry3::translation(x, 0., 0.);
        let odom = Isometry3::translation(x + 0.2 * step as f64 / 24., 0., 0.);
        let stamp = 1_000_000_000 + step as u64 * 10_000_000_000;
        let frame = MappingFrame {
            session_id: 202,
            odom_pose: pose_from_isometry(odom, "odom", stamp),
            points_body: world
                .iter()
                .map(|p| (truth.inverse() * p).coords.into())
                .collect(),
            ray_origin_body: [0., 0., 0.],
            mapping_only: false,
            sensor_id: "lidar".into(),
            registered_cloud: None,
        };
        let indices: Vec<_> = (0..frame.points_body.len() as u32).collect();
        if let Some(update) = reference
            .process_frame(&CorrectionInput::new(&frame, &indices, None, Isometry3::identity()))
            .unwrap()
        {
            reference_transform = update.latest;
        }
        let mut raw_frame = frame.clone();
        raw_frame.session_id = 203;
        raw.feed(raw_frame);
        let raw_snapshot = raw.snapshot().await.unwrap();
        corrected.feed(frame.clone());
        let mut snapshot = corrected.snapshot().await.unwrap();
        if reference_transform != previous_transform {
            tokio::time::timeout(std::time::Duration::from_secs(5), async {
                while (corrected.map_from_odom().translation.vector - reference_transform.translation.vector).norm() > 0.05 {
                    tokio::task::yield_now().await;
                    snapshot = corrected.snapshot().await.unwrap();
                }
            }).await.unwrap();
        } else {
            tokio::time::sleep(std::time::Duration::from_millis(20)).await;
        }
        let transform = corrected.map_from_odom();
        if (previous_transform.inverse() * transform)
            .translation
            .vector
            .norm()
            > 1e-4
        {
            before_loop = Some(raw_snapshot);
            after_loop = Some(snapshot.clone());
        }
        previous_transform = transform;
        last = Some(frame.odom_pose);
    }
    let before = before_loop.expect("真实回程扫描必须触发回环接纳");
    let after = after_loop.unwrap();
    assert_ne!(
        before.cloud.display, after.cloud.display,
        "回环接纳后须从真实扫描重建点云"
    );
    assert_ne!(
        before.occupancy, after.occupancy,
        "回环接纳后须更新占据栅格"
    );
    assert_eq!(after.scans.len(), 1, "重建继续保留真实扫描日志");
    let last = last.unwrap();
    let reference_pose = reference_transform * pose_isometry(&last);
    let pose = corrected.transform_pose(&last);
    let position = pose.position.unwrap();
    let expected = pose_isometry(&pose);
    let final_snapshot = corrected.snapshot().await.unwrap();
    let final_pose = pose_isometry(final_snapshot.last_pose.as_ref().unwrap());
    let pose_error = final_pose.inverse() * expected;
    let drift_error =
        (position.x * position.x + position.y * position.y + position.z * position.z).sqrt();
    corrected.shutdown().await.unwrap();
    raw.shutdown().await.unwrap();
    assert!(
        drift_error < 0.1
            && pose_error.translation.vector.norm() < 1e-6
            && pose_error.rotation.angle() < 1e-6,
        "0.2米累计漂移必须至少减半，且发布位姿必须采用最新校正：位置={position:?}，位姿发布误差={pose_error:?}，同一数值配置未剔除地面的对照位置={:?}",
        reference_pose.translation.vector
    );
}
