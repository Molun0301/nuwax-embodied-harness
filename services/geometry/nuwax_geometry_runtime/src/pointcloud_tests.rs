use super::*;

fn immediate_map(session_id: u64) -> CloudMap {
    CloudMap::new(
        session_id, None, None, &MappingConfirmationConfig::single_frame_for_test(),
    ).unwrap()
}

#[test]
fn building_ground_band_writes_only_nearby_ground_on_first_frame() {
    let mut map = CloudMap::new(
        975, None, None, &MappingConfirmationConfig::go2_defaults_for_test(),
    ).unwrap();
    let size = f64::from(VOXEL_SIZE);
    let mut points: Vec<_> = (-4..=4).flat_map(|x| {
        (-4..=4).map(move |y| Point3::new(
            (f64::from(x) + 0.5) * size, (f64::from(y) + 0.5) * size, 0.02,
        ))
    }).collect();
    let floor_count = points.len();
    let upper: Vec<_> = points.iter().map(|p| p + nalgebra::Vector3::new(2., 0., 0.15)).collect();
    points.extend(upper);
    let all: Vec<_> = (0..points.len() as u32).collect();
    let updates = &mut map.structure_updates;
    let body_z = 0.02 - updates.standing_ground_z_m;
    let (ground, admitted, _) = map.fine.accumulate_building(
        975, "地面回波", 1, &points, [0., 0., 0.5], 1,
        crate::dynamic_backend::MappedFrame::unfiltered(),
        &map.dense,
        |ground, _| updates.select_building(&points, &all, ground, body_z, 1),
    ).unwrap();
    assert_eq!(ground, all);
    assert_eq!(admitted, all[..floor_count]);

    let sealed = map.fine.seal(domain(975), 1, 1).unwrap();
    let mut reader = nuwax_map_chunks::RegionReader::new(sealed.repository.clone(), 1024 * 1024);
    let occupied = reader.region(
        sealed.manifest(), [-4, -4, 0], [44, 4, 4], points.len()
    ).unwrap();
    assert_eq!(occupied.len(), floor_count);
    assert!(occupied.iter().all(|(key, _)| key[2] == 0));
}

#[test]
fn building_ground_band_does_not_confirm_other_returns_in_same_cell() {
    let mut updates = StructureUpdates::new(&MappingConfirmationConfig::go2_defaults_for_test());
    let points = [
        Point3::new(0.025, 0.025, 0.02),
        Point3::new(0.025, 0.025, 0.12),
        Point3::new(0.025, 0.025, -0.05),
        Point3::new(0.025, 0.025, 0.06),
    ];
    let body_z = 0.02 - updates.standing_ground_z_m;
    for i in 0..5 {
        assert_eq!(
            updates.select_building(&points, &[0], &[0], body_z, 1 + i * 250_000_000),
            vec![0],
        );
    }
    for i in 0..4 {
        assert_eq!(
            updates.select_building(&points, &[0, 1, 2, 3], &[0, 1, 2], body_z, 2_000_000_000 + i * 250_000_000),
            vec![0],
        );
    }
    assert_eq!(
        updates.select_building(&points, &[0, 1, 2, 3], &[0, 1, 2], body_z, 3_000_000_000),
        vec![0, 1, 2, 3],
    );
}

#[test]
fn dense_raw_retraction_keeps_using_free_evidence_for_unconfirmed_points() {
    let mut map = immediate_map(976);
    map.dense.append(&[Point3::new(0.15, 0.15, 0.15)]).unwrap();
    let before = map.dense.snapshot(1, 1, "稠密撤销").unwrap();
    assert_eq!(before.point_count, 1);
    let cleared = crate::dynamic_backend::test_free_cells(
        1., [([0, 0, 0], 0)], Isometry3::identity(),
    );
    map.dense.remove_cleared(&cleared).unwrap();
    assert!(map.dense.snapshot(2, 2, "稠密撤销").is_none());
}

#[tokio::test]
async fn loaded_map_retracts_observed_empty_voxel_after_localization_allows_writes() {
    use crate::mapper::{Mapper, MapperConfig};
    let mut original = immediate_map(977);
    let original_stamp = 1_000_000_000;
    let ghost = Point3::new(2.025, 0.025, 0.625);
    let wall = Point3::new(7.975, 0.025, 0.625);
    let origin = crate::dynamic_scene::tests::ORIGIN;
    original.fine.accumulate(977, "雷达", 1, &[ghost, wall], origin, original_stamp,
        Some(MappedFrame::unfiltered())).unwrap();
    original.accumulate_display(&[ghost, wall], original_stamp).unwrap();
    original.commit(original_stamp).unwrap();

    let config = MapperConfig {
        confirmation: MappingConfirmationConfig::go2_defaults_for_test(),
        ..MapperConfig::default()
    };
    let source = Mapper::start(977, MapperConfig::default()).unwrap();
    source.feed(crate::mapper::tests::room_frame(977, original_stamp));
    let mut baseline = source.snapshot().await.unwrap();
    source.shutdown().await.unwrap();
    baseline.cloud = original.snapshot();
    let loaded = Mapper::load(978, config, baseline, true).unwrap();
    let mut map_updates = loaded.map_rx();
    map_updates.borrow_and_update();

    let (points, _) = crate::dynamic_scene::tests::corridor(None, 0.);
    let mut frame = crate::mapper::tests::room_frame(978, 2_000_000_000);
    frame.points_body = points.iter().map(|p| p.coords.into()).collect();
    loaded.feed(frame.clone());
    assert_eq!(loaded.snapshot().await.unwrap().cloud.display, original.snapshot().display);
    assert!(!map_updates.has_changed().unwrap());

    loaded.update_transform(Some(Isometry3::identity()), Some(true)).await.unwrap();
    frame.odom_pose.timestamp_ns += 1_000_000_000;
    let stamp = frame.odom_pose.timestamp_ns;
    loaded.feed(frame);
    let updated = loaded.snapshot().await.unwrap();

    assert!(map_updates.has_changed().unwrap());
    assert_eq!(map_updates.borrow().as_ref().unwrap().meta.as_ref().unwrap().timestamp_ns, original_stamp);
    assert_eq!(updated.cloud.display.len(), 12);
    let surface = updated.cloud.fine.unwrap();
    assert_eq!(surface.manifest().source_timestamp_ns, stamp);
    let mut reader = nuwax_map_chunks::RegionReader::new(surface.repository.clone(), 1024 * 1024);
    for (point, present) in [(ghost, false), (wall, true)] {
        let key = voxel_key(point.coords.into(), VOXEL_SIZE).unwrap();
        let key3 = [key.0, key.1, key.2];
        let occupied = reader.region(surface.manifest(), key3, key3, 1).unwrap();
        assert_eq!(occupied.len(), usize::from(present));
    }
    loaded.shutdown().await.unwrap();
}

#[test]
fn recording_budget_stops_open_scan_and_progress_writes_while_accumulation_continues() {
    for stage in ["open", "scan", "progress"] {
        let root = std::env::temp_dir().join(format!("g1-budget-{}", uuid::Uuid::new_v4()));
        let mut map = immediate_map(940);
        map.raw_directory = Some(root.clone());
        let mut frame = crate::mapper::tests::room_frame(940, 1_000_000_000);
        if stage != "open" {
            map.record(1, &frame, Isometry3::identity()).unwrap();
        }
        let source = root.join("source-0");
        std::fs::create_dir_all(&source).unwrap();
        let used: u64 = std::fs::read_dir(&source).unwrap().map(|entry| entry.unwrap().metadata().unwrap().len()).sum();
        let filler = File::create(source.join("budget-used")).unwrap();
        filler.set_len(nuwax_cloud_cleanup::scan_log::storage_budget_bytes().unwrap() - used).unwrap();
        let log_before = map.logs.values().next().map(|log| std::fs::metadata(&log.path).unwrap().len());
        frame.odom_pose.timestamp_ns += if stage == "progress" { 1 } else { 1_000_000_000 };
        let points: Vec<_> = frame.points_body.iter().map(|p| Point3::from(*p)).collect();
        map.accumulate(2, &frame, &points, frame.ray_origin_body, Isometry3::identity(), Isometry3::identity())
            .expect("预算耗尽不能使 accumulate 失败");
        assert!(!map.recording, "{stage}");
        assert!(map.take_recording_limit());
        assert!(!map.take_recording_limit(), "预算停止只通知一次");
        if let Some(before) = log_before {
            assert_eq!(map.logs.values().next().unwrap().path.metadata().unwrap().len(), before);
        }
        std::fs::remove_file(source.join("budget-used")).unwrap();
        frame.odom_pose.timestamp_ns += 2_000_000_000;
        let before = map.scan_prefix().unwrap();
        map.accumulate(3, &frame, &points, frame.ray_origin_body, Isometry3::identity(), Isometry3::identity()).unwrap();
        assert_eq!(map.poses.len(), 2);
        assert_eq!(map.scan_prefix().unwrap(), before, "释放空间后本会话也不恢复记录");
    }
}

#[test]
fn recording_keeps_other_io_errors_on_the_existing_failure_path() {
    let path = std::env::temp_dir().join(format!("g1-record-io-{}", uuid::Uuid::new_v4()));
    std::fs::write(&path, b"not a directory").unwrap();
    let mut map = immediate_map(941);
    map.raw_directory = Some(path.clone());
    let frame = crate::mapper::tests::room_frame(941, 1_000_000_000);
    assert!(map.record(1, &frame, Isometry3::identity()).is_err());
    assert!(map.recording);
    assert!(!map.take_recording_limit());
    drop(map);
    std::fs::remove_file(path).unwrap();
}

#[test]
fn streamed_replay_matches_the_old_sensor_concatenation_and_stable_sort() {
    use nuwax_cloud_cleanup::scan_log::ScanReader;
    let mut map = immediate_map(944);
    for (index, (sensor, seconds)) in [
        ("主", 3), ("副", 2), ("主", 6), ("副", 3), ("辅", 1),
        ("主", 9), ("副", 9), ("辅", 9),
    ].into_iter().enumerate() {
        let mut frame = crate::mapper::tests::room_frame(944, seconds * 1_000_000_000);
        frame.sensor_id = sensor.into();
        frame.ray_origin_body = [index as f64 * 0.01, 0.02, 0.3];
        frame.odom_pose.position.as_mut().unwrap().x = index as f64;
        map.record(index as u64 + 1, &frame, Isometry3::translation(0.1, 0., 0.)).unwrap();
    }
    let mut expected = Vec::new();
    // 旧实现先按传感器日志收集全部帧，再按时间稳定排序。
    for log in map.logs.values() {
        log.sync().unwrap();
        let mut reader = ScanReader::open(&log.path).unwrap();
        while let Some(scan) = reader.next_scan().unwrap() { expected.push(scan); }
    }
    expected.sort_by_key(|scan| scan.metadata.source_timestamp_ns);
    let mut stream = ReplayFrames::new(map.session_id, &map.replay_prefix().unwrap(), &ReplayPosition::default()).unwrap();
    for scan in expected {
        let frame = stream.next().unwrap().unwrap();
        assert_eq!(frame.sensor_id, scan.metadata.sensor);
        assert_eq!(frame.odom_pose, pose_from_isometry(matrix_isometry(&scan.metadata.odom_from_body),
            "odom", scan.metadata.source_timestamp_ns));
        assert_eq!(frame.points_body, scan.points.iter().map(|p| p.map(f64::from)).collect::<Vec<_>>());
        assert_eq!(frame.ray_origin_body, scan.metadata.sensor_origin_body.unwrap().map(f64::from));
        assert!(!frame.mapping_only);
    }
    assert!(stream.next().is_none());
}

#[test]
fn display_removals_match_full_scan_for_every_frame() {
    let mut total_removed = 0;
    for size in [VOXEL_SIZE, VOXEL_SIZE * 2., VOXEL_SIZE * 4.] {
        let mut map = immediate_map(931);
        map.disable_recording();
        map.voxel_size = size;
        let transform = Isometry3::new(
            nalgebra::Vector3::new(0.37, -0.19, 0.08),
            nalgebra::Vector3::new(0.02, -0.03, 0.27),
        );
        for index in 0..8 {
            let (body, _) = crate::dynamic_scene::tests::corridor(
                (index < 2).then_some(0.), index as f64 * 0.3,
            );
            let frame = MappingFrame {
                session_id: 931,
                odom_pose: pose_from_isometry(Isometry3::identity(), "odom", index + 1),
                points_body: body.iter().map(|p| [p.x, p.y, p.z]).collect(),
                ray_origin_body: crate::dynamic_scene::tests::ORIGIN,
                mapping_only: false, sensor_id: "主雷达".into(), registered_cloud: None,
            };
            let points: Vec<_> = body.iter().map(|p| transform * p).collect();
            let origin = transform * Point3::from(frame.ray_origin_body);
            let before = map.voxels.clone();
            let observation = map.accumulate(index + 1, &frame, &points,
                [origin.x, origin.y, origin.z], transform, Isometry3::identity()).unwrap();
            let hits: VoxelIndex = points.iter()
                .filter_map(|p| voxel_key([p.x, p.y, p.z], size)).collect();
            // 保留旧实现的逐键判定作为独立对照，比较生产 accumulate 实际删除结果。
            let expected: VoxelIndex = before.iter().copied().filter(|key| {
                !hits.contains(key) && observation.dynamic.clears(voxel_center_f64(*key, size))
            }).collect();
            let actual: VoxelIndex = before.difference(&map.voxels).copied().collect();
            assert_eq!(actual, expected, "体素边长={size}，帧={index}");
            total_removed += actual.len();
        }
    }
    assert!(total_removed > 0, "必须实际覆盖历史展示体素清除");
}
#[test]
fn dense_region_finishes_old_snapshot_after_retraction() {
    let mut map = immediate_map(41);
    let points = [
        Point3::new(-1.0, 0.0, 0.0),
        Point3::new(0.0, 0.0, 0.0),
        Point3::new(0.25, 0.0, 0.0),
        Point3::new(0.5, 0.0, 0.0),
        Point3::new(0.75, 0.0, 0.0),
    ];
    map.dense.append(&points).unwrap();
    map.dense_snapshot = map.dense.snapshot(100, 1, "41");
    let request = proto::DenseCloudRegionRequest {
        bounds_min: Some(proto::Vec3::default()),
        bounds_max: Some(proto::Vec3 { x: 1.0, y: 1.0, z: 1.0 }),
        max_points: 4,
        ..Default::default()
    };
    let (before_count, before) = map.dense.read_region(
        map.dense_snapshot.as_ref().unwrap(), [[0.0; 3], [1.0; 3]], 0, 4,
    ).unwrap();
    let first = map.dense_region(
        proto::DenseCloudRegionRequest { max_points: 2, ..request.clone() }, "map", 3,
    ).unwrap();
    assert_eq!(before_count, 4);
    assert_eq!(first.xyz_f32_le.len(), 2 * 12);

    // 撤销原本位于第二页的点，并领取最新纪元，确认旧页仍可续读。
    let removed = voxel_key(points[3].coords.into(), VOXEL_SIZE).unwrap();
    assert_eq!(map.dense.remove_voxels(&[removed], VOXEL_SIZE).unwrap(), 1);
    map.dense_snapshot = map.dense.snapshot(200, 2, "41");
    let latest = map.dense_region(request.clone(), "map", 3).unwrap();
    assert_ne!(latest.epoch, first.epoch);
    assert_eq!(latest.total_points, 3);

    let second = map.dense_region(
        proto::DenseCloudRegionRequest {
            expected_epoch: first.epoch.clone(),
            offset_points: (first.xyz_f32_le.len() / 12) as u64,
            max_points: 2,
            ..request
        },
        "map",
        3,
    ).unwrap();
    assert_eq!(second.epoch, first.epoch);
    assert_eq!(second.total_points, before_count);
    assert_eq!([first.xyz_f32_le, second.xyz_f32_le].concat(), before);
}

#[test]
fn dense_delta_returns_only_the_unread_surviving_tail() {
    let mut map = immediate_map(41);
    let old: Vec<_> = (0..8)
        .map(|i| Point3::new(i as f64 * 0.1, 0., 0.5))
        .collect();
    map.dense.append(&old).unwrap();
    map.dense_snapshot = map.dense.snapshot(100, 1, "41");
    let first = map
        .dense_chunk(
            proto::DenseCloudChunkRequest {
                expected_epoch: String::new(),
                offset_points: 0,
                max_points: 100,
                allow_delta: false,
            },
            "map",
        )
        .unwrap();
    assert_eq!(first.total_points, 8);
    let keys = [
        voxel_key([old[1].x, old[1].y, old[1].z], VOXEL_SIZE).unwrap(),
        voxel_key([old[5].x, old[5].y, old[5].z], VOXEL_SIZE).unwrap(),
    ];
    map.dense.remove_voxels(&keys, VOXEL_SIZE).unwrap();
    let added = Point3::new(3., 4., 0.5);
    map.dense.append(&[added]).unwrap();
    map.dense_snapshot = map.dense.snapshot(200, 2, "41");
    let delta = map
        .dense_chunk(
            proto::DenseCloudChunkRequest {
                expected_epoch: first.epoch.clone(),
                offset_points: 8,
                max_points: 100,
                allow_delta: true,
            },
            "map",
        )
        .unwrap();
    assert_eq!(delta.base_epoch, first.epoch);
    assert_eq!(delta.base_offset_points, 8);
    assert_eq!(delta.offset_points, 6);
    assert_eq!(delta.total_points, 7);
    assert_eq!(delta.removed_ranges, vec![1, 1, 5, 1]);
    assert_eq!(
        delta.xyz_f32_le,
        [added.x, added.y, added.z]
            .into_iter()
            .flat_map(|v| (v as f32).to_le_bytes())
            .collect::<Vec<_>>()
    );
}
#[test]
fn cloud_shm_cleanup_only_unlinks_its_owned_inode() {
    let path =
        std::env::temp_dir().join(format!("geometry-cloud-cleanup-{}", uuid::Uuid::new_v4()));
    let writer = CloudMapShmWriter::new(&path).unwrap();
    assert!(path.exists());
    drop(writer);
    assert!(!path.exists());
    let writer = CloudMapShmWriter::new(&path).unwrap();
    let replacement = path.with_extension("replacement");
    std::fs::write(&replacement, b"replacement").unwrap();
    std::fs::rename(&replacement, &path).unwrap();
    drop(writer);
    assert_eq!(std::fs::read(&path).unwrap(), b"replacement");
    std::fs::remove_file(path).unwrap();
}

#[test]
fn synchronous_recording_selects_against_last_saved_frame_per_sensor_and_survives_pgo() {
    use nuwax_cloud_cleanup::scan_log::{SavePolicy, ScanReader};
    let root = std::env::temp_dir().join(format!("e7b-selected-scans-{}", uuid::Uuid::new_v4()));
    let policy = SavePolicy { translation_m: 0.1, rotation_deg: 3., interval_s: 1. };
    let mut map = immediate_map(920);
    map.raw_directory = Some(root.clone());
    map.save_policy = policy;
    let frame = |sensor: &str, stamp, x, yaw| MappingFrame {
        session_id: 920,
        odom_pose: pose_from_isometry(Isometry3::new(nalgebra::Vector3::new(x, 0., 0.), nalgebra::Vector3::new(0., 0., yaw)), "odom", stamp),
        points_body: vec![[1., 0., 0.]], ray_origin_body: [0.; 3],
        mapping_only: false, sensor_id: sensor.into(), registered_cloud: None,
    };
    for (sequence, sensor, stamp, x, yaw) in [
        (1, "主雷达", 1_000_000_000, 0., 0.),
        (2, "主雷达", 1_100_000_000, 0.06, 0.),
        (3, "主雷达", 1_200_000_000, 0.1, 0.),
        (4, "主雷达", 1_300_000_000, 0.1, 0.06),
        (5, "副雷达", 1_400_000_000, 0.1, 0.06),
        (6, "主雷达", 1_600_000_000, 0.12, 0.06),
        (7, "主雷达", 2_300_000_000, 0.12, 0.06),
        (8, "主雷达", 2_400_000_000, 0.13, 0.06),
    ] {
        map.record(sequence, &frame(sensor, stamp, x, yaw), Isometry3::identity()).unwrap();
    }
    let mut replacement = immediate_map(920);
    replacement.stamp = 2_400_000_000;
    replacement.save_policy = policy;
    replacement.adopt_publication(&mut map).unwrap();
    replacement.record(9, &frame("主雷达", 2_500_000_000, 0.15, 0.06), Isometry3::identity()).unwrap();
    for (sensor, expected, observed) in [("主雷达", vec![1, 3, 4, 7], 2_500_000_000), ("副雷达", vec![5], 1_400_000_000)] {
        let log = &replacement.logs[sensor];
        log.sync().unwrap();
        let mut reader = ScanReader::open(&log.path).unwrap();
        let mut sequences = Vec::new();
        while let Some(scan) = reader.next_scan().unwrap() { sequences.push(scan.metadata.source_sequence); }
        assert_eq!(sequences, expected, "{sensor}");
        assert_eq!(reader.observed_until_ns, observed, "跳过扫描仍记录源时间进度");
    }
    drop(replacement);
    drop(map);
}

#[test]
fn recorded_scan_keeps_the_first_body_point_in_each_five_centimeter_voxel() {
    let mut map = immediate_map(959);
    let mut frame = crate::mapper::tests::room_frame(959, 1_000_000_000);
    frame.points_body = vec![
        [0.011, 0.022, 0.033], [0.014, 0.024, 0.034],
        [-0.011, -0.022, -0.033], [-0.014, -0.024, -0.034],
        [1.011, 2.022, 3.033], [1.014, 2.024, 3.034],
    ];
    let original = frame.points_body.clone();
    map.record(1, &frame, Isometry3::translation(2., 3., 4.)).unwrap();
    let prefix = map.scan_prefix().unwrap();
    let mut reader = nuwax_cloud_cleanup::scan_log::ScanReader::open(&prefix[0].0).unwrap();
    let scan = reader.next_scan().unwrap().unwrap();
    assert_eq!(frame.points_body, original, "记录降采样不改在线帧");
    assert_eq!(scan.metadata.point_count, 3);
    assert_eq!(scan.points, [original[0], original[2], original[4]].map(|point| point.map(|v| v as f32)));
    let voxel = |point: [f64; 3]| point.map(|v| (v / 0.05).floor() as i64);
    let before: ahash::AHashSet<_> = original.into_iter().map(voxel).collect();
    let after: ahash::AHashSet<_> = scan.points.iter().map(|point| voxel(point.map(f64::from))).collect();
    assert_eq!(before, after);
}
