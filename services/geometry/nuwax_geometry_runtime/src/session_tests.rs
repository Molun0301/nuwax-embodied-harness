use super::*;

#[tokio::test]
async fn map_correction_versions_pose_state_and_history_until_session_ends() {
    use crate::api::GeometryApi;
    use crate::proto::geometry_runtime_server::GeometryRuntime;
    use futures::StreamExt;
    use nalgebra::Isometry3;

    let id = 959;
    let stamp = 1_000_000_000;
    let mapper = Mapper::start(id, MapperConfig::default()).unwrap();
    let session = actor(mapper.clone(), PathBuf::new()).await;
    let mut handle = test_block_session(mapper.clone());
    let (commands, receive_commands) = mpsc::unbounded_channel();
    let (fault_tx, faults) = mpsc::unbounded_channel();
    let (maps, _) = watch::channel(None);
    let (_, navigation) = mpsc::unbounded_channel();
    let router = session.router.clone();
    handle.commands = commands;
    handle.route = session.route.subscribe();
    handle.state = session.publisher.subscribe();
    handle.pose_update = router.pose_update.subscribe();
    let forwarding = tokio::spawn(forward_maps(handle.route_rx(), maps, fault_tx, router.clone()));
    let running = tokio::spawn(session.run(receive_commands, faults, navigation));
    let api = GeometryApi::new(handle.clone());
    let mut states = api.subscribe_state(tonic::Request::new(Empty {})).await.unwrap().into_inner();
    let mut poses = api.subscribe_pose(tonic::Request::new(Empty {})).await.unwrap().into_inner();
    let frame = crate::mapper::tests::room_frame(id, stamp);
    router.publish_pose(id, frame.odom_pose.clone());
    mapper.feed(frame);
    mapper.snapshot().await.unwrap();
    assert_eq!(poses.next().await.unwrap().unwrap().correction_seq, 0);
    let first = Isometry3::translation(0.2, 0., 0.);
    let second = Isometry3::new(nalgebra::Vector3::new(0.4, 0.2, 0.),
        nalgebra::Vector3::new(0., 0., 0.2));
    for (seq, transform) in [(1, first), (2, second)] {
        mapper.apply_test_correction(corrector::PgoUpdate::constant_for_test(stamp, transform)).await;
        tokio::time::timeout(Duration::from_secs(2), async {
            loop {
                let pose = poses.next().await.unwrap().unwrap();
                if pose.correction_seq == seq {
                    assert_eq!((pose.session_id, pose.timestamp_ns), (id, stamp));
                    break;
                }
            }
            loop {
                let state = states.next().await.unwrap().unwrap();
                if state.correction_seq == seq {
                    assert_eq!(state.session_id, id);
                    break;
                }
            }
        }).await.unwrap();
    }
    for (seq, delta) in [(1, first), (2, second * first.inverse())] {
        let result = api.get_map_correction(tonic::Request::new(MapCorrectionRequest { session_id: id, seq }))
            .await.unwrap().into_inner();
        let keyframe = &result.keyframes[0];
        assert_eq!(keyframe.timestamp_ns, stamp);
        let pose = Pose { position: keyframe.translation, orientation: keyframe.rotation,
            frame_id: "map".into(), timestamp_ns: stamp };
        assert!((pose_isometry(&pose).translation.vector - delta.translation.vector).norm() < 1e-12);
        assert!(pose_isometry(&pose).rotation.angle_to(&delta.rotation) < 1e-12);
    }
    let error = api.get_map_correction(tonic::Request::new(MapCorrectionRequest { session_id: id, seq: 3 }))
        .await.unwrap_err();
    assert_eq!(error.code(), tonic::Code::NotFound);
    let stopped = handle.stop_session().await.unwrap();
    assert_eq!((stopped.session_id, stopped.correction_seq), (0, 0));
    assert!(mapper.map_correction(1).is_none());
    let error = api.get_map_correction(tonic::Request::new(MapCorrectionRequest { session_id: id, seq: 1 }))
        .await.unwrap_err();
    assert_eq!(error.code(), tonic::Code::NotFound);
    handle.shutdown().await;
    running.await.unwrap();
    forwarding.abort();
}

#[tokio::test]
async fn correction_event_moves_target_with_nearest_old_body_pose_and_resubmits_same_id_once() {
    use crate::mapper::{CorrectedKeyframe, CorrectionEvent, pose_isometry};
    use nalgebra::Isometry3;
    let mapper = Mapper::start(958, MapperConfig::default()).unwrap();
    let mut session = actor(mapper.clone(), PathBuf::new()).await;
    session.nav.shutdown().await;
    let capture = Arc::new(crate::nav_bridge::tests::Capture::new());
    let (statuses, _) = mpsc::unbounded_channel();
    session.nav = NavBridge::with_transport(nuwax_transport::LcmTransport::new(capture.clone()), statuses).await.unwrap();
    session.nav.set_input_ready(Ok(()));
    capture.inject_status("", 17, nuwax_codec::lcm::schema::NAVIGATION_GOAL_STATUS_PLANNING);
    let target = pose_from_isometry(Isometry3::translation(10.5, 1., 0.), "map", 100);
    let goal = NavigationGoal { pose: Some(target.clone()), motion_generation: 7,
        allow_reverse: Some(true), position_tolerance_m: Some(0.2), yaw_tolerance_rad: Some(0.3), ..Default::default() };
    session.state.navigation = Some(NavigationStatus { goal_id: "原目标号".into(),
        target: Some(target), status: GoalStatus::Executing as i32, ..Default::default() });
    session.navigation_goal = Some((goal.clone(), vec![[0., 0.], [20., 0.], [20., 20.]]));
    let event = CorrectionEvent { keyframes: vec![
        CorrectedKeyframe { stamp: 1, local_pose: Isometry3::translation(10., 1., 0.),
            old: Isometry3::translation(100., 0., 0.), new: Isometry3::translation(105., 0., 0.) },
        CorrectedKeyframe { stamp: 2, local_pose: Isometry3::translation(0., 1., 0.),
            old: Isometry3::translation(10., 0., 0.), new: Isometry3::translation(11., 2., 0.) },
    ] };
    session.apply_correction(event).await;
    tokio::time::timeout(Duration::from_secs(2), async {
        while capture.goals().is_empty() { tokio::task::yield_now().await; }
    }).await.unwrap();
    let state = session.state.navigation.as_ref().unwrap();
    assert_eq!(state.goal_id, "原目标号");
    assert_eq!(pose_isometry(state.target.as_ref().unwrap()), Isometry3::translation(11.5, 3., 0.));
    assert_eq!(session.last_correction.as_ref().unwrap().keyframes.len(), 2);
    assert_eq!(capture.goals().len(), 1);
    let decoded = nuwax_codec::lcm::schema::decode_navigation_goal_body(&capture.goals()[0].payload).unwrap();
    assert_eq!(decoded.session_id, "原目标号");
    assert_eq!(decoded.motion_generation, 7);
    assert_eq!(decoded.goal.pose.position[0], 11.5);
    assert_eq!(decoded.goal.pose.position[1], 3.);
    assert_eq!(session.navigation_goal.as_ref().unwrap().0.allow_reverse, goal.allow_reverse);
    session.nav.shutdown().await;
    mapper.shutdown().await.unwrap();
}

#[tokio::test]
async fn correction_stop_reason_is_forwarded_without_changing_mapping_phase() {
    let mapper = Mapper::start(939, MapperConfig {
        correction_backend: "native_pgo".into(), ..Default::default()
    }).unwrap();
    let mut session = actor(mapper.clone(), PathBuf::new()).await;
    let (fault_tx, faults) = mpsc::unbounded_channel();
    session.router.faults = fault_tx.clone();
    let (maps, _) = watch::channel(None);
    let forwarding = tokio::spawn(forward_maps(session.route.subscribe(), maps, fault_tx, session.router.clone()));
    let mut state = session.publisher.subscribe();
    let (commands, rx) = mpsc::unbounded_channel();
    let (_, navigation) = mpsc::unbounded_channel();
    let running = tokio::spawn(session.run(rx, faults, navigation));
    let mut frame = crate::mapper::tests::room_frame(939, 1_000_000_000);
    frame.points_body.truncate(3);
    mapper.feed(frame);
    tokio::time::timeout(Duration::from_secs(3), async {
        while !state.borrow_and_update().reason.starts_with("回环校正已停止：") {
            state.changed().await.unwrap();
        }
    }).await.unwrap();
    assert_eq!(state.borrow().phase, SessionPhase::Mapping as i32);
    mapper.feed(crate::mapper::tests::room_frame(939, 2_000_000_000));
    assert!(mapper.snapshot().await.unwrap().occupancy.is_some());
    assert!(mapper.error_rx().borrow().is_none());
    let (reply, result) = oneshot::channel();
    commands.send(Command::Shutdown(reply)).ok().unwrap();
    result.await.unwrap();
    running.await.unwrap();
    forwarding.abort();
}

#[tokio::test]
async fn frame_tree_edges_share_timestamp_during_concurrent_pose_updates() {
    let mapper = Mapper::start(714, MapperConfig::default()).unwrap();
    let (session, poses, ..) = test_output_session(mapper.clone());
    poses.send_replace(Some(pose_from_isometry(
        nalgebra::Isometry3::identity(), "map", 1,
    )));
    let barrier = Arc::new(std::sync::Barrier::new(2));
    let publisher_barrier = barrier.clone();
    let publisher = std::thread::spawn(move || {
        publisher_barrier.wait();
        for stamp in 2..=100_000 {
            poses.send_replace(Some(pose_from_isometry(
                nalgebra::Isometry3::translation(stamp as f64, 0., 0.), "map", stamp,
            )));
        }
    });
    barrier.wait();
    let mut mismatches = 0;
    let mut last_stamp = 0;
    for _ in 0..100_000 {
        let tree = session.frame_tree();
        assert_eq!(tree.transforms.len(), 2);
        mismatches += usize::from(tree.transforms[0].timestamp_ns != tree.transforms[1].timestamp_ns);
        last_stamp = tree.transforms[1].timestamp_ns;
    }
    publisher.join().unwrap();
    mapper.shutdown().await.unwrap();
    assert!(last_stamp > 1, "读取期间确有另一线程发布的新位姿");
    assert_eq!(mismatches, 0, "同条坐标树的两条动态边必须来自同一帧");
}

#[tokio::test]
async fn saved_pgo_map_load_uses_relocalization_and_new_mapping_keeps_pgo() {
    let root = std::env::temp_dir().join(format!("nuwax-loaded-pgo-{}", uuid::Uuid::new_v4()));
    let mapper = Mapper::start(713, MapperConfig::default()).unwrap();
    let mut session = actor(mapper, root.clone()).await;
    // 使用生产 LIO 启动链；本测试的匹配帧直接进入生产帧路由。
    for backend in ["native_pgo", "library_pgo"] {
        session.config.correction_backend = backend.into();
        session.start_mapping(StartMappingRequest {
            map_name: backend.into(), ..Default::default()
        }).await.unwrap();
        let mapping = session.mapper().unwrap();
        assert_eq!(mapping.correction_backend(), backend);
        let stamp = now_ns();
        let frame = crate::mapper::tests::room_frame(mapping.session_id(), stamp);
        session.router.publish_frame(frame.clone());
        let saved = mapping.snapshot().await.unwrap();
        assert_eq!(saved.occupancy.as_ref().unwrap().meta.as_ref().unwrap().timestamp_ns, stamp);
        let error = mapping.error_rx().borrow().clone();
        assert!(error.is_none(), "{backend} 新图校正失败：{error:?}");
        session.save(SaveMapRequest::default()).await.unwrap();
        session.end_current().await.unwrap();
        session.load(LoadMapRequest { map_name: backend.into() }).await.unwrap();
        assert_eq!(session.phase(), SessionPhase::Loaded);
        assert_eq!(session.saved_last_pose, saved.last_pose.as_ref().map(pose_isometry));
        assert!(session.relocalization_target.is_none());
        assert_eq!(session.config.correction_backend, backend);
        let loaded = session.mapper().unwrap();
        assert_eq!(loaded.correction_backend(), "relocalization");
        assert_eq!(loaded.snapshot().await.unwrap().occupancy.unwrap().data, saved.occupancy.unwrap().data);
        let mut current_frame = frame;
        current_frame.session_id = loaded.session_id();
        current_frame.odom_pose.timestamp_ns = now_ns();
        session.router.publish_frame(current_frame);
        loaded.snapshot().await.unwrap();
        // 加载会话接收当前帧后进入已定位态；无需修改全局配置。
        let result = session.relocalize(RelocalizeRequest::default()).await.unwrap();
        assert!(result.succeeded, "{backend}: {}", result.message);
        assert_eq!(session.phase(), SessionPhase::Localized);
        session.end_current().await.unwrap();
        assert!(session.relocalization_target.is_none());
        assert!(session.saved_last_pose.is_none());
    }
    // 加载会话结束后再建新图，仍按原配置创建校正器。
    session.start_mapping(StartMappingRequest {
        map_name: "再次新建".into(), ..Default::default()
    }).await.unwrap();
    assert_eq!(session.mapper().unwrap().correction_backend(), "library_pgo");
    session.end_current().await.unwrap();
    session.lio().unwrap().shutdown().await;
    session.nav.shutdown().await;
    std::fs::remove_dir_all(root).unwrap();
}

#[tokio::test]
async fn recent_input_survives_end_and_load_for_immediate_relocalization() {
    let mapper = Mapper::start(711, MapperConfig::default()).unwrap();
    let mut session = actor(mapper.clone(), PathBuf::new()).await;
    let points_body = (-10..=10).flat_map(|a| (-10..=10).flat_map(move |b| {
        let u = a as f64 * 0.1;
        let v = b as f64 * 0.1;
        [[3., u, v], [u, 2., v], [u, v, -0.5]]
    })).collect();
    let frame = MappingFrame {
        session_id: 711,
        odom_pose: pose_from_isometry(nalgebra::Isometry3::translation(4., 0., 0.), "odom", 1_000_000_000),
        points_body,
        ray_origin_body: [0.; 3],
        mapping_only: false,
        sensor_id: "lidar".into(),
        registered_cloud: None,
    };
    session.router.publish_frame(frame.clone());
    let snapshot = mapper.snapshot().await.unwrap();
    session.end_current().await.unwrap();
    let mut idle_frame = frame.clone();
    idle_frame.session_id = 0;
    idle_frame.odom_pose.timestamp_ns += 1;
    session.router.publish_frame(idle_frame);
    let loaded = Mapper::load(712, MapperConfig::default(), snapshot, true).unwrap();
    session.install(loaded, SessionPhase::Loaded);
    let frames = session.router.recent_frames();
    assert_eq!(frames.len(), 2);
    assert_eq!(frames[0].odom_pose, frame.odom_pose, "输入缓冲保留原始里程计坐标");
    let result = session.relocalize(RelocalizeRequest::default()).await.unwrap();
    assert!(result.succeeded, "{}", result.message);
    assert_eq!(result.frames_used, 2);
    assert_eq!(session.phase(), SessionPhase::Localized);

    let mapper = session.mapper().unwrap();
    let transform = mapper.map_from_odom();
    let session_id = session.router.session_id();
    let quality = LocalizationQuality { wall_fitness: 0.9, timestamp_ns: now_ns(), ..Default::default() };
    session.state.localization_quality = Some(quality.clone());
    session.router.clear_recent_frames();
    let failed = session.relocalize(RelocalizeRequest::default()).await.unwrap();
    assert!(!failed.succeeded);
    assert_eq!(session.state.relocalization, Some(failed));
    assert_eq!(session.phase(), SessionPhase::Localized);
    assert_eq!(session.router.session_id(), session_id);
    assert_eq!(mapper.map_from_odom(), transform);
    assert_eq!(session.state.localization_quality, Some(quality));
    assert!(session.localizer.is_some());

    session.end_current().await.unwrap();
    session.nav.shutdown().await;
}

pub(super) async fn actor(mapper: Arc<Mapper>, root: PathBuf) -> Session {
    let (router, _, _) = test_router(mapper.clone());
    let (route, _) = watch::channel(router.route.borrow().clone());
    let router = FrameRouter {
        route: route.subscribe(),
        ..router
    };
    let state = GeometryState {
        phase: SessionPhase::Mapping as i32,
        map_name: "未保存图".into(),
        info: Some(RuntimeInfo {
            pipeline: "lio_3d".into(),
            ..Default::default()
        }),
        ..Default::default()
    };
    let (publisher, _) = watch::channel(state.clone());
    let (lio, _) = watch::channel(None);
    let (nav_status, _) = mpsc::unbounded_channel();
    Session {
        state,
        publisher,
        route,
        router,
        config: MapperConfig::default(),
        store: Arc::new(MapStore::new(root)),
        save_sources: HashSet::new(),
        next_session: mapper.session_id(),
        lio,
        nav: NavBridge::with_transport(
            nuwax_transport::LcmTransport::new_real("memq://").unwrap(),
            nav_status,
        )
        .await
        .unwrap(),
        explorer: None,
        relocalization_target: None,
        saved_last_pose: None,
        localizer: None,
        last_correction: None,
        navigation_goal: None,
    }
}
#[tokio::test]
async fn component_fault_preserves_real_map_and_allows_save() {
    let mapper = Mapper::start(
        701,
        MapperConfig {
            map_name: "未保存图".into(),
            ..Default::default()
        },
    )
    .unwrap();
    mapper.feed_grid(
        701,
        OccupancyGrid {
            map_name: "未保存图".into(),
            meta: Some(OccupancyGridMeta {
                width: 2,
                height: 2,
                resolution: 0.1,
                frame_id: "map".into(),
                timestamp_ns: 1,
                ..Default::default()
            }),
            data: vec![0, 100, 255, 0],
        },
    );
    let before = mapper.snapshot().await.unwrap().occupancy.unwrap();
    let root = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("target/B2会话测试")
        .join(uuid::Uuid::new_v4().to_string());
    let mut session = actor(mapper.clone(), root.clone()).await;
    session.fail("原生LIO子进程退出".into()).await;
    assert_eq!(session.phase(), SessionPhase::Fault);
    assert_eq!(session.state.map_name, "未保存图");
    assert_eq!(
        session
            .mapper()
            .unwrap()
            .snapshot()
            .await
            .unwrap()
            .occupancy,
        Some(before.clone())
    );
    session.router.publish_planar(
        701,
        OccupancyGrid {
            data: vec![100; 4],
            ..before.clone()
        },
    );
    assert_eq!(
        mapper.snapshot().await.unwrap().occupancy,
        Some(before.clone()),
        "故障后停止接收新帧"
    );
    session.save(SaveMapRequest::default()).await.unwrap();
    assert_eq!(
        session.store.load("未保存图").unwrap().occupancy,
        Some(before)
    );
    assert_eq!(session.phase(), SessionPhase::Fault);
    session.end_current().await.unwrap();
    session.nav.shutdown().await;
    std::fs::remove_dir_all(root).unwrap();
}
#[tokio::test]
async fn navigation_terminal_and_cancel_do_not_duplicate_previous_navigation() {
    let mapper = Mapper::start(702, MapperConfig::default()).unwrap();
    let mut session = actor(mapper, PathBuf::new()).await;
    session.state.navigation = Some(NavigationStatus {
        goal_id: "当前".into(),
        status: GoalStatus::Executing as i32,
        ..Default::default()
    });
    session
        .navigation(NavigationStatus {
            goal_id: "当前".into(),
            status: GoalStatus::Succeeded as i32,
            ..Default::default()
        })
        .await;
    assert!(session.state.previous_navigation.is_none());
    session.replace_navigation();
    assert_eq!(
        session.state.previous_navigation.as_ref().unwrap().goal_id,
        "当前"
    );
    session.state.navigation = Some(NavigationStatus {
        goal_id: "第二".into(),
        status: GoalStatus::WaitingInput as i32,
        planned_path: vec![Vec3 { x: 1.0, y: 2.0, z: 3.0 }],
        local_path: vec![Vec3 { x: 4.0, y: 5.0, z: 6.0 }],
        ..Default::default()
    });
    session.cancel("", GoalStatus::Cancelled).await.unwrap();
    let current = session.state.navigation.as_ref().unwrap();
    assert!(current.planned_path.is_empty());
    assert!(current.local_path.is_empty());
    assert_eq!(
        session.state.previous_navigation.as_ref().unwrap().goal_id,
        "当前"
    );
    session.end_current().await.unwrap();
    session.nav.shutdown().await;
}

#[tokio::test]
async fn correction_of_delayed_scan_preserves_newer_odometry_pose_and_timestamp() {
    let mapper = Mapper::start(703, MapperConfig::default()).unwrap();
    let (router, mut pose, _) = test_router(mapper.clone());
    let (routes_tx, routes) = watch::channel(router.route.borrow().clone());
    let router = FrameRouter {
        route: routes.clone(),
        ..router
    };
    let (maps, _) = watch::channel(None);
    let (faults, _) = mpsc::unbounded_channel();
    let forwarding = tokio::spawn(forward_maps(routes, maps, faults, router.clone()));
    router.publish_pose(
        703,
        pose_from_isometry(
            nalgebra::Isometry3::translation(5., 0., 0.),
            "odom",
            3_000_000_000,
        ),
    );
    let _ = pose.borrow_and_update();
    mapper.feed(crate::mapper::tests::room_frame(703, 2_000_000_000));
    mapper.snapshot().await.unwrap();
    router
        .publish_map_from_odom(
            703,
            pose_from_isometry(
                nalgebra::Isometry3::translation(10., 0., 0.),
                "map",
                2_000_000_000,
            ),
        )
        .await;
    tokio::time::timeout(Duration::from_secs(3), async {
        loop {
            let current = pose.borrow_and_update().clone().unwrap();
            assert_eq!(current.timestamp_ns, 3_000_000_000);
            if (current.position.unwrap().x - 15.).abs() < 1e-9 {
                break;
            }
            pose.changed().await.unwrap();
        }
    })
    .await
    .unwrap();
    drop(routes_tx);
    forwarding.abort();
    mapper.shutdown().await.unwrap();
}

#[tokio::test]
async fn stop_exploration_and_session_commands_do_not_wait_for_exploration_compute() {
    let mapper = Mapper::start(704, MapperConfig::default()).unwrap();
    let stamp = now_ns();
    mapper.feed_grid(
        704,
        OccupancyGrid {
            map_name: "未保存图".into(),
            meta: Some(OccupancyGridMeta {
                width: 2,
                height: 2,
                resolution: 0.1,
                frame_id: "map".into(),
                timestamp_ns: stamp,
                ..Default::default()
            }),
            data: vec![0; 4],
        },
    );
    mapper.snapshot().await.unwrap();
    let mut session = actor(mapper.clone(), PathBuf::new()).await;
    session.router.publish_pose(
        704,
        pose_from_isometry(nalgebra::Isometry3::identity(), "map", stamp),
    );
    let (entered, waiting) = oneshot::channel();
    let (release, block) = std::sync::mpsc::channel();
    let explorer = crate::explorer::tests::blocking_fixture(entered, block);
    session.explorer = Some(ExplorerWorker::start(
        explorer,
        mapper.clone(),
        session.router.pose.subscribe(),
    ));
    session.state.phase = SessionPhase::Exploring as i32;
    session.state.exploration = Some(ExplorationStatus {
        exploration_id: "阻塞计算".into(),
        phase: ExplorationPhase::Running as i32,
        ..Default::default()
    });
    session.state.navigation = Some(NavigationStatus {
        goal_id: "子目标".into(),
        status: GoalStatus::WaitingInput as i32,
        exploration_child: true,
        ..Default::default()
    });
    tokio::time::timeout(Duration::from_secs(2), waiting)
        .await
        .unwrap()
        .unwrap();
    // 计算源仍被通道阻塞时，真实会话命令循环必须完成取消、停止和新目标命令。
    let (commands, rx) = mpsc::unbounded_channel();
    let (_, faults) = mpsc::unbounded_channel();
    let (_, navigation) = mpsc::unbounded_channel();
    let state = session.publisher.subscribe();
    let running = tokio::spawn(session.run(rx, faults, navigation));
    let (reply, result) = oneshot::channel();
    commands
        .send(Command::StopExplore(
            StopExplorationRequest::default(),
            reply,
        ))
        .ok()
        .unwrap();
    tokio::time::timeout(Duration::from_secs(1), result)
        .await
        .unwrap()
        .unwrap()
        .unwrap();
    assert_eq!(state.borrow().phase, SessionPhase::Mapping as i32);
    assert_eq!(
        state.borrow().navigation.as_ref().unwrap().status,
        GoalStatus::Cancelled as i32
    );
    let (reply, result) = oneshot::channel();
    commands
        .send(Command::Goal(
            NavigationGoal {
                pose: Some(pose_from_isometry(
                    nalgebra::Isometry3::translation(1., 0., 0.),
                    "map",
                    0,
                )),
                motion_generation: 7,
                ..Default::default()
            },
            reply,
        ))
        .ok()
        .unwrap();
    tokio::time::timeout(Duration::from_secs(1), result)
        .await
        .unwrap()
        .unwrap()
        .unwrap();
    release.send(()).unwrap();
    let (reply, result) = oneshot::channel();
    commands.send(Command::Shutdown(reply)).ok().unwrap();
    result.await.unwrap();
    running.await.unwrap();
}

#[tokio::test]
async fn failed_navigation_submission_only_fails_goal_and_keeps_unsaved_map() {
    let mapper = Mapper::start(
        705,
        MapperConfig {
            map_name: "未保存图".into(),
            ..Default::default()
        },
    )
    .unwrap();
    mapper.feed_grid(
        705,
        OccupancyGrid {
            map_name: "未保存图".into(),
            meta: Some(OccupancyGridMeta {
                width: 2,
                height: 2,
                resolution: 0.1,
                frame_id: "map".into(),
                timestamp_ns: now_ns(),
                ..Default::default()
            }),
            data: vec![0, 100, 255, 0],
        },
    );
    let baseline = mapper.snapshot().await.unwrap().occupancy;
    let root = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("target/B2会话测试")
        .join(uuid::Uuid::new_v4().to_string());
    std::fs::create_dir_all(root.join("未保存图")).unwrap();
    let mut session = actor(mapper.clone(), root.clone()).await;
    session.nav.stop_for_test().await;
    session.state.navigation = Some(NavigationStatus {
        goal_id: "旧目标".into(),
        status: GoalStatus::Executing as i32,
        ..Default::default()
    });
    assert_eq!(
        session.end_current().await.unwrap_err().code(),
        tonic::Code::Unavailable
    );
    assert_eq!(session.phase(), SessionPhase::Mapping);
    assert_eq!(mapper.snapshot().await.unwrap().occupancy, baseline);
    session.state.navigation.as_mut().unwrap().status = GoalStatus::Executing as i32;
    session.replace_navigation();
    assert_eq!(
        session.state.navigation.as_ref().unwrap().status,
        GoalStatus::Replaced as i32
    );
    assert!(!session
        .state
        .navigation
        .as_ref()
        .unwrap()
        .message
        .is_empty());

    let result = session
        .goal(NavigationGoal {
            pose: Some(pose_from_isometry(
                nalgebra::Isometry3::translation(1., 0., 0.),
                "map",
                0,
            )),
            motion_generation: 7,
            ..Default::default()
        })
        .await
        .unwrap();
    assert_eq!(session.phase(), SessionPhase::Mapping);
    let goal = session.state.navigation.as_ref().unwrap();
    assert_eq!(goal.goal_id, result.goal_id);
    assert_eq!(goal.status, GoalStatus::Failed as i32);
    assert!(!goal.message.is_empty());
    assert_eq!(mapper.snapshot().await.unwrap().occupancy, baseline);
    session.save(SaveMapRequest::default()).await.unwrap();
    session.end_current().await.unwrap();
    std::fs::remove_dir_all(root).unwrap();
}

#[tokio::test]
async fn incompatible_saved_backend_keeps_current_unsaved_session() {
    let root = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("target/B2会话测试")
        .join(uuid::Uuid::new_v4().to_string());
    let source = Mapper::start(
        706,
        MapperConfig {
            map_name: "不同容量".into(),
            compute: crate::mapping_backend::MappingBackendComputeConfig {
                window_capacity: 32768,
                ..MapperConfig::default().compute
            },
            ..Default::default()
        },
    )
    .unwrap();
    source.feed(crate::mapper::tests::room_frame(706, 1_000_000_000));
    MapStore::new(root.clone())
        .save("不同容量", None, source.snapshot().await.unwrap())
        .unwrap();
    source.shutdown().await.unwrap();
    let mapper = Mapper::start(707, MapperConfig::default()).unwrap();
    mapper.feed_grid(
        707,
        OccupancyGrid {
            map_name: "未保存图".into(),
            meta: Some(OccupancyGridMeta {
                width: 2,
                height: 2,
                resolution: 0.1,
                frame_id: "map".into(),
                timestamp_ns: 2,
                ..Default::default()
            }),
            data: vec![0, 100, 255, 0],
        },
    );
    let baseline = mapper.snapshot().await.unwrap().occupancy;
    let mut session = actor(mapper.clone(), root.clone()).await;
    let before = session.state.clone();
    let result = session
        .load(LoadMapRequest {
            map_name: "不同容量".into(),
        })
        .await
        .unwrap_err();
    assert_eq!(result.code(), tonic::Code::FailedPrecondition);
    assert!(result.message().contains("capacity mismatch"));
    assert_eq!(session.state, before);
    assert_eq!(mapper.snapshot().await.unwrap().occupancy, baseline);
    session.save(SaveMapRequest::default()).await.unwrap();
    session.end_current().await.unwrap();
    session.nav.shutdown().await;
    std::fs::remove_dir_all(root).unwrap();
}

#[tokio::test]
async fn one_mapping_error_does_not_repeat_route_changes_after_fault() {
    let mapper = Mapper::start(708, MapperConfig::default()).unwrap();
    mapper.feed_grid(
        708,
        OccupancyGrid {
            map_name: "未保存图".into(),
            meta: Some(OccupancyGridMeta {
                width: 1,
                height: 1,
                resolution: 0.1,
                frame_id: "map".into(),
                timestamp_ns: 1,
                ..Default::default()
            }),
            data: vec![100],
        },
    );
    mapper.snapshot().await.unwrap();
    let mut session = actor(mapper.clone(), PathBuf::new()).await;
    let (fault_tx, faults) = mpsc::unbounded_channel();
    session.router.faults = fault_tx.clone();
    let (map_tx, _) = watch::channel(None);
    let mut routes = session.route.subscribe();
    let forwarding = tokio::spawn(forward_maps(
        routes.clone(),
        map_tx,
        fault_tx,
        session.router.clone(),
    ));
    let mut state = session.publisher.subscribe();
    let (commands, rx) = mpsc::unbounded_channel();
    let (_, navigation) = mpsc::unbounded_channel();
    let running = tokio::spawn(session.run(rx, faults, navigation));
    mapper.feed_grid(708, OccupancyGrid::default());
    tokio::time::timeout(Duration::from_secs(2), async {
        while state.borrow_and_update().phase != SessionPhase::Fault as i32 {
            state.changed().await.unwrap();
        }
    })
    .await
    .unwrap();
    routes.borrow_and_update();
    assert!(
        tokio::time::timeout(Duration::from_millis(100), routes.changed())
            .await
            .is_err(),
        "同一建图故障不应反复发布路由变化"
    );
    assert_eq!(
        mapper.snapshot().await.unwrap().occupancy.unwrap().data,
        vec![100]
    );
    let (reply, result) = oneshot::channel();
    commands.send(Command::Shutdown(reply)).ok().unwrap();
    result.await.unwrap();
    running.await.unwrap();
    forwarding.abort();
}

#[tokio::test]
async fn faulted_planar_session_saves_owned_grid_and_cloud_and_rejects_resume_after_restart() {
    let root = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("target/B2会话测试")
        .join(uuid::Uuid::new_v4().to_string());
    let source = Mapper::start(709, MapperConfig::default()).unwrap();
    source.feed(crate::mapper::tests::room_frame(709, 1_000_000_000));
    let snapshot = source.snapshot().await.unwrap();
    assert!(!snapshot.cloud.display.is_empty());
    let config = MapperConfig {
        map_name: "未保存图".into(),
        backend: crate::mapping_backend::MappingBackendSpec::SlamToolbox,
        ..Default::default()
    };
    let mapper = Mapper::load(710, config.clone(), snapshot, false).unwrap();
    let held_grid = OccupancyGrid {
        map_name: "未保存图".into(),
        meta: Some(OccupancyGridMeta {
            width: 3,
            height: 2,
            resolution: 0.1,
            frame_id: "map".into(),
            timestamp_ns: 2_000_000_000,
            ..Default::default()
        }),
        data: vec![0, 100, 255, 0, 0, 100],
    };
    mapper.feed_grid(710, held_grid.clone());
    let held = mapper.snapshot().await.unwrap();
    let mut session = actor(mapper.clone(), root.clone()).await;
    session.config = config.clone();
    session.state.info.as_mut().unwrap().pipeline = "slam_2d".into();
    session.fail("二维工作进程退出".into()).await;
    session.save(SaveMapRequest::default()).await.unwrap();
    assert_eq!(session.phase(), SessionPhase::Fault);
    assert_eq!(session.state.reason, "二维工作进程退出");
    let saved = session.store.load("未保存图").unwrap();
    assert_eq!(saved.occupancy, Some(held_grid));
    assert_eq!(saved.cloud.display, held.cloud.display);
    assert_eq!(saved.cloud.revision, held.cloud.revision);
    assert!(saved.planar_checkpoint.is_none());
    assert_eq!(
        saved.planar_resume_unavailable_reason.as_deref(),
        Some(PLANAR_RESUME_UNAVAILABLE)
    );
    let descriptor: serde_json::Value =
        serde_json::from_slice(&std::fs::read(root.join("未保存图/geometry/map.json")).unwrap())
            .unwrap();
    assert_eq!(
        descriptor["planar_resume_unavailable_reason"],
        PLANAR_RESUME_UNAVAILABLE
    );
    assert_eq!(descriptor["planar"], false);
    assert!(!root.join("未保存图/geometry/planar.bin").exists());
    assert!(!root.join("未保存图/meta.json").exists());
    session.end_current().await.unwrap();
    session.nav.shutdown().await;

    // 新的会话拥有方直接从地图目录读取原因，不要求先加载或定位到这个残缺地图。
    let reloaded = Mapper::load(711, config.clone(), saved, true).unwrap();
    let mut restarted = actor(reloaded.clone(), root.clone()).await;
    restarted.config = config;
    restarted.state.info.as_mut().unwrap().pipeline = "slam_2d".into();
    for phase in [
        SessionPhase::Idle,
        SessionPhase::Loaded,
        SessionPhase::Localized,
        SessionPhase::Fault,
    ] {
        if phase == SessionPhase::Idle {
            restarted.route.send_replace(None);
            restarted.state.phase = phase as i32;
            restarted.state.map_name.clear();
        } else {
            restarted.install(reloaded.clone(), SessionPhase::Loaded);
            restarted.state.map_name = "未保存图".into();
            if phase == SessionPhase::Fault {
                restarted.fail("二维工作进程退出".into()).await;
            } else {
                restarted.state.phase = phase as i32;
            }
        }
        let before = restarted.state.clone();
        let error = restarted
            .start_mapping(StartMappingRequest {
                map_name: "未保存图".into(),
                continue_saved: true,
            })
            .await
            .unwrap_err();
        assert_eq!(error.code(), tonic::Code::FailedPrecondition);
        assert_eq!(error.message(), PLANAR_RESUME_UNAVAILABLE);
        assert_eq!(restarted.state, before);
    }
    assert_eq!(
        reloaded.snapshot().await.unwrap().cloud.display,
        held.cloud.display
    );
    restarted.end_current().await.unwrap();
    restarted.nav.shutdown().await;
    source.shutdown().await.unwrap();
    std::fs::remove_dir_all(root).unwrap();
}

async fn load_fault_saved_planar_map() -> (Session, PathBuf, OccupancyGrid) {
    let root = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("target/B2会话测试")
        .join(uuid::Uuid::new_v4().to_string());
    let config = MapperConfig {
        map_name: "故障保存图".into(),
        backend: crate::mapping_backend::MappingBackendSpec::SlamToolbox,
        ..Default::default()
    };
    let mapper = Mapper::start(713, config.clone()).unwrap();
    mapper.feed_grid(
        713,
        OccupancyGrid {
            map_name: config.map_name.clone(),
            meta: Some(OccupancyGridMeta {
                width: 2,
                height: 2,
                resolution: 0.1,
                frame_id: "map".into(),
                timestamp_ns: 1,
                ..Default::default()
            }),
            data: vec![0, 100, 255, 0],
        },
    );
    let grid = mapper.snapshot().await.unwrap().occupancy.unwrap();
    let mut session = actor(mapper, root.clone()).await;
    session.state.info.as_mut().unwrap().pipeline = "slam_2d".into();
    session.state.map_name = config.map_name.clone();
    session.config = config;
    session.fail("二维工作进程退出".into()).await;
    session.save(SaveMapRequest::default()).await.unwrap();
    session
        .load(LoadMapRequest {
            map_name: grid.map_name.clone(),
        })
        .await
        .unwrap();
    (session, root, grid)
}

#[tokio::test]
async fn fault_saved_planar_map_loads_its_grid_without_publishing_map_transform() {
    let (mut session, root, grid) = load_fault_saved_planar_map().await;
    assert_eq!(session.phase(), SessionPhase::Loaded);
    assert_eq!(session.state.reason, "缺少二维定位图，只能查看");
    assert!(session.snapshot().view_only);
    assert_eq!(session.mapper().unwrap().occupancy(false), Some(grid.clone()));
    assert_eq!(session.mapper().unwrap().occupancy(true), Some(grid));
    session.router.publish_pose(
        session.router.session_id(),
        pose_from_isometry(nalgebra::Isometry3::identity(), "odom", 2),
    );
    assert_eq!(session.snapshot().pose.unwrap().frame_id, "odom");
    session.end_current().await.unwrap();
    session.nav.shutdown().await;
    std::fs::remove_dir_all(root).unwrap();
}

#[tokio::test]
async fn fault_saved_planar_map_rejects_relocalization_with_reason() {
    let (mut session, root, _) = load_fault_saved_planar_map().await;
    let error = session
        .relocalize(RelocalizeRequest::default())
        .await
        .unwrap_err();
    assert_eq!(error.code(), tonic::Code::FailedPrecondition);
    assert_eq!(error.message(), "缺少二维定位图，只能查看");
    assert_eq!(session.phase(), SessionPhase::Loaded);
    session.end_current().await.unwrap();
    session.nav.shutdown().await;
    std::fs::remove_dir_all(root).unwrap();
}

#[tokio::test]
async fn fault_saved_planar_map_rejects_navigation_while_unlocalized() {
    let (mut session, root, _) = load_fault_saved_planar_map().await;
    let error = session
        .goal(NavigationGoal {
            pose: Some(pose_from_isometry(nalgebra::Isometry3::identity(), "map", 1)),
            motion_generation: 7,
            ..Default::default()
        })
        .await
        .unwrap_err();
    assert_eq!(error.code(), tonic::Code::FailedPrecondition);
    assert_eq!(error.message(), "未定位");
    assert!(session.state.navigation.is_none());
    session.end_current().await.unwrap();
    session.nav.shutdown().await;
    std::fs::remove_dir_all(root).unwrap();
}

#[tokio::test]
async fn replacement_sends_new_goal_without_cancel_and_accepts_its_execution() {
    use crate::nav_bridge::tests::Capture;
    use nuwax_codec::lcm::schema;
    let root = std::env::temp_dir().join(format!("e7b-replace-{}", uuid::Uuid::new_v4()));
    let mapper = Mapper::start(921, MapperConfig::default()).unwrap();
    let mut session = actor(mapper, root.clone()).await;
    session.nav.shutdown().await;
    let capture = Arc::new(Capture::new());
    let (tx, mut updates) = mpsc::unbounded_channel();
    session.nav = NavBridge::with_transport(nuwax_transport::LcmTransport::new(capture.clone()), tx).await.unwrap();
    capture.published.lock().unwrap().clear();
    session.state.navigation = Some(NavigationStatus {
        goal_id: "旧目标".into(),
        status: GoalStatus::Executing as i32,
        planned_path: vec![Vec3 { x: 1.0, y: 2.0, z: 3.0 }],
        local_path: vec![Vec3 { x: 4.0, y: 5.0, z: 6.0 }],
        ..Default::default()
    });
    let new = session.goal(NavigationGoal {
        pose: Some(pose_from_isometry(nalgebra::Isometry3::translation(1., 0., 0.), "map", now_ns())),
        motion_generation: 18, ..Default::default()
    }).await.unwrap().goal_id;
    let previous = session.state.previous_navigation.as_ref().unwrap();
    assert_eq!(previous.goal_id, "旧目标");
    assert_eq!(previous.status, GoalStatus::Replaced as i32);
    assert_eq!(previous.message, "被新目标替换");
    assert!(previous.planned_path.is_empty());
    assert!(previous.local_path.is_empty());
    session.nav.set_input_ready(Ok(()));
    capture.inject_status("", 17, schema::NAVIGATION_GOAL_STATUS_PLANNING);
    tokio::time::timeout(Duration::from_secs(1), async {
        loop {
            let status = updates.recv().await.unwrap();
            let planning = status.goal_id == new && status.status == GoalStatus::Planning as i32;
            session.navigation(status).await;
            if planning { break; }
        }
    }).await.unwrap();
    assert_eq!(capture.goals().len(), 1);
    capture.inject_status(&new, 17, schema::NAVIGATION_GOAL_STATUS_EXECUTING);
    let executing = tokio::time::timeout(Duration::from_secs(1), updates.recv()).await.unwrap().unwrap();
    session.navigation(executing).await;
    assert_eq!(session.state.navigation.as_ref().unwrap().status, GoalStatus::Executing as i32);
    assert!(capture.published.lock().unwrap().iter().all(|f| f.topic.channel() != "/nav/cancel"));
    session.cancel(&new, GoalStatus::Cancelled).await.unwrap();
    assert_eq!(capture.published.lock().unwrap().iter().filter(|f| f.topic.channel() == "/nav/cancel").count(), 1);
    session.end_current().await.unwrap();
    session.nav.shutdown().await;
    if root.exists() { std::fs::remove_dir_all(root).unwrap(); }
}

#[tokio::test]
async fn vanished_exploration_frontier_replaces_navigation_goal_without_cancel() {
    use crate::explorer::tests::{distant_hole, floor, vanishing_fixture, vanishing_pose};
    use crate::nav_bridge::tests::Capture;
    use nuwax_codec::lcm::schema;
    let root = std::env::temp_dir().join(format!("e2-vanish-{}", uuid::Uuid::new_v4()));
    let mapper = Mapper::start(9271, MapperConfig::default()).unwrap();
    let mut session = actor(mapper, root.clone()).await;
    session.nav.shutdown().await;
    let capture = Arc::new(Capture::new());
    let (tx, _updates) = mpsc::unbounded_channel();
    session.nav = NavBridge::with_transport(nuwax_transport::LcmTransport::new(capture.clone()), tx).await.unwrap();
    // 连接时清空导航栈旧目标的取消不属于本测试。
    capture.published.lock().unwrap().clear();
    session.nav.set_input_ready(Ok(()));
    capture.inject_status("", 17, schema::NAVIGATION_GOAL_STATUS_PLANNING);
    let cancels = || capture.published.lock().unwrap().iter()
        .filter(|frame| frame.topic.channel() == "/nav/cancel").count();
    let sent = |count: usize| {
        let capture = capture.clone();
        tokio::time::timeout(Duration::from_secs(2), async move {
            while capture.goals().len() < count { tokio::time::sleep(Duration::from_millis(10)).await; }
        })
    };
    let (mut explorer, partial) = vanishing_fixture();
    let first = explorer.tick(Some(vanishing_pose()), None, Ok(partial), Ok(())).unwrap();
    let (first_id, _) = first.goal.clone().unwrap();
    session.exploration_update(first).await;
    sent(1).await.unwrap();
    // 前沿消失：新子目标直接替换当前导航目标，会话不发取消。
    let replaced = explorer.tick(Some(vanishing_pose()), None, Ok(distant_hole()), Ok(())).unwrap();
    let (second_id, _) = replaced.goal.clone().unwrap();
    session.exploration_update(replaced).await;
    sent(2).await.unwrap();
    assert_eq!(cancels(), 0);
    let current = session.state.navigation.as_ref().unwrap();
    assert_eq!(current.goal_id, second_id);
    assert!(current.exploration_child);
    let previous = session.state.previous_navigation.as_ref().unwrap();
    assert_eq!((previous.goal_id.as_str(), previous.status), (first_id.as_str(), GoalStatus::Replaced as i32));
    // 没有其它前沿：取消当前子目标。
    let exhausted = explorer.tick(Some(vanishing_pose()), None, Ok(floor(|_, _| false)), Ok(())).unwrap();
    assert_eq!(exhausted.cancel_goal.as_deref(), Some(second_id.as_str()));
    session.exploration_update(exhausted).await;
    assert_eq!(cancels(), 1);
    assert_eq!(session.state.navigation.as_ref().unwrap().status, GoalStatus::Cancelled as i32);
    assert_eq!(capture.goals().len(), 2);
    session.end_current().await.unwrap();
    session.nav.shutdown().await;
    if root.exists() { std::fs::remove_dir_all(root).unwrap(); }
}

#[tokio::test]
async fn relocalize_entry_waits_for_five_recent_frames_or_the_limit() {
    let mapper = Mapper::start(717, MapperConfig::default()).unwrap();
    let handle = test_block_session(mapper.clone());
    // 一直没有帧：到等待上限返回。
    let started = tokio::time::Instant::now();
    handle.wait_recent_frames(Duration::from_millis(300)).await;
    let waited = started.elapsed();
    assert!(waited >= Duration::from_millis(300) && waited < Duration::from_millis(600), "{waited:?}");
    // 帧在 0.3 秒后陆续到达：凑满 5 帧就返回，不等到上限。
    let recent = handle.recent.clone();
    let feeder = tokio::spawn(async move {
        tokio::time::sleep(Duration::from_millis(300)).await;
        for stamp in 1..=5 {
            recent.lock().push_back((clock::Instant::now(), crate::mapper::tests::room_frame(717, stamp)));
            tokio::time::sleep(Duration::from_millis(50)).await;
        }
    });
    let started = tokio::time::Instant::now();
    handle.wait_recent_frames(Duration::from_secs(10)).await;
    let waited = started.elapsed();
    assert!(waited >= Duration::from_millis(500) && waited < Duration::from_secs(2), "{waited:?}");
    assert_eq!(handle.recent.lock().len(), 5);
    feeder.await.unwrap();
    mapper.shutdown().await.unwrap();
}

#[tokio::test]
async fn planar_localized_session_still_rejects_save() {
    let (mut session, root, _) = load_fault_saved_planar_map().await;
    session.state.phase = SessionPhase::Localized as i32;
    let error = session.save(SaveMapRequest::default()).await.unwrap_err();
    assert_eq!(error.code(), tonic::Code::FailedPrecondition);
    session.end_current().await.unwrap();
    session.nav.shutdown().await;
    std::fs::remove_dir_all(root).unwrap();
}


#[tokio::test]
async fn dropped_goal_reply_does_not_replace_an_existing_target() {
    let mapper = Mapper::start(924, MapperConfig::default()).unwrap();
    let mut session = actor(mapper, PathBuf::new()).await;
    session.state.navigation = Some(NavigationStatus {
        goal_id: "现有目标".into(),
        status: GoalStatus::Executing as i32,
        ..Default::default()
    });
    let (reply, receiver) = oneshot::channel();
    drop(receiver);
    session.queued_goal(NavigationGoal {
        goal_id: "迟到目标".into(),
        pose: Some(pose_from_isometry(nalgebra::Isometry3::identity(), "map", 0)),
        motion_generation: 7,
        ..Default::default()
    }, reply).await;
    assert_eq!(session.state.navigation.as_ref().unwrap().goal_id, "现有目标");
    assert!(session.state.previous_navigation.is_none());
    session.end_current().await.unwrap();
    session.nav.shutdown().await;
}

#[tokio::test]
async fn waiting_replacement_cancels_the_dispatched_old_target() {
    use crate::nav_bridge::tests::Capture;
    use nuwax_codec::lcm::schema;
    let mapper = Mapper::start(925, MapperConfig::default()).unwrap();
    let mut session = actor(mapper, PathBuf::new()).await;
    session.nav.shutdown().await;
    let capture = Arc::new(Capture::new());
    let (tx, mut updates) = mpsc::unbounded_channel();
    session.nav = NavBridge::with_transport(
        nuwax_transport::LcmTransport::new(capture.clone()), tx,
    ).await.unwrap();
    capture.published.lock().unwrap().clear();
    let target = NavigationGoal {
        pose: Some(pose_from_isometry(nalgebra::Isometry3::identity(), "map", now_ns())),
        motion_generation: 7,
        ..Default::default()
    };
    session.nav.set_input_ready(Ok(()));
    capture.inject_status("", 17, schema::NAVIGATION_GOAL_STATUS_PLANNING);
    session.nav.submit("仍在执行".into(), target.clone(), false).await.unwrap();
    tokio::time::timeout(Duration::from_secs(2), async {
        while updates.recv().await.unwrap().status != GoalStatus::Planning as i32 {}
    }).await.unwrap();
    session.state.navigation = Some(NavigationStatus {
        goal_id: "仍在执行".into(),
        status: GoalStatus::Executing as i32,
        ..Default::default()
    });

    let (reply, response) = oneshot::channel();
    session.queued_goal(NavigationGoal { motion_generation: 8, ..target }, reply).await;
    let replacement = response.await.unwrap().unwrap();
    session.cancel("仍在执行", GoalStatus::Cancelled).await.unwrap();
    assert_eq!(session.state.navigation.as_ref().unwrap().goal_id, replacement.goal_id);
    assert_eq!(session.state.navigation.as_ref().unwrap().status, GoalStatus::WaitingInput as i32);
    assert_eq!(capture.goals().len(), 1);
    let cancelled = capture.published.lock().unwrap().iter()
        .filter(|frame| frame.topic.channel() == "/nav/cancel")
        .map(|frame| schema::decode_cancel_navigation_body(&frame.payload).unwrap().session_id)
        .collect::<Vec<_>>();
    session.end_current().await.unwrap();
    session.nav.shutdown().await;
    assert_eq!(cancelled, vec!["仍在执行"], "缺输入时旧目标仍未收到停车通知");
}
