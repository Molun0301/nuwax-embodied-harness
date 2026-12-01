//! 从已有动态证据向下关联实测非地面回波。
use crate::dense_cloud::DenseCloud;
use crate::dynamic_backend::MappedFrame;
use ahash::{AHashMap, AHashSet};
use nalgebra::Point3;
use nuwax_map_chunks::{ColumnGroundRecords, Key, Writer};
use std::collections::BTreeMap;

#[derive(Clone, Copy)]
pub(super) struct Cluster {
    pub link_m: f64,
    pub ground_margin_m: f64,
}

fn column(key: Key) -> [i32; 2] {
    [key[0], key[1]]
}

fn supports(records: &ColumnGroundRecords, height: f64, margin: f64) -> bool {
    records
        .heightfields
        .iter()
        .any(|surface| height > surface.column.height() + margin)
}

fn protects(records: &ColumnGroundRecords, key: Key, height: f64, margin: f64) -> bool {
    records.heightfields.iter().any(|surface| {
        surface.column.members().any(|(z, _)| z == key[2])
            || (surface.column.height() - height).abs() <= margin
    })
}

fn ground<'a>(
    writer: &mut Writer,
    columns: &'a mut AHashMap<[i32; 2], ColumnGroundRecords>,
    xy: [i32; 2],
) -> Result<&'a ColumnGroundRecords, String> {
    use std::collections::hash_map::Entry;
    Ok(match columns.entry(xy) {
        Entry::Occupied(e) => e.into_mut(),
        Entry::Vacant(e) => e.insert(writer.ground_column(xy)?),
    })
}

impl Cluster {
    pub(super) fn current(
        self,
        points: &[Point3<f64>],
        keys: &[Key],
        ground_indices: &[u32],
        old: &BTreeMap<[i32; 2], ColumnGroundRecords>,
        size: f32,
        frame: &mut MappedFrame,
    ) {
        let mut queue: Vec<_> = points
            .iter()
            .enumerate()
            .filter(|(i, p)| {
                frame.is_dynamic(p.coords.into())
                    && ground_indices.binary_search(&(*i as u32)).is_err()
            })
            .map(|(i, _)| i)
            .collect();
        if queue.is_empty() {
            return;
        }
        let mut measured = AHashMap::<[i32; 2], Vec<f64>>::new();
        let mut classified_ground = vec![false; points.len()];
        for &index in ground_indices {
            let i = index as usize;
            classified_ground[i] = true;
            measured
                .entry(column(keys[i]))
                .or_default()
                .push(points[i].z);
        }
        let cell = |p: &Point3<f64>| [p.x, p.y, p.z].map(|v| (v / self.link_m).floor() as i32);
        let mut cells = AHashMap::<Key, Vec<usize>>::new();
        for (i, p) in points.iter().enumerate() {
            if !classified_ground[i] && !frame.is_dynamic(p.coords.into()) {
                cells.entry(cell(p)).or_default().push(i);
            }
        }
        let mut added = vec![false; points.len()];
        let radius = self.link_m / f64::from(size);
        let offset = radius.ceil() as i32;
        let mut head = 0;
        let margin = self.ground_margin_m;
        while let Some(&i) = queue.get(head) {
            head += 1;
            let seed = &points[i];
            let [x, y, z] = cell(seed);
            for dx in -1..=1 {
                for dy in -1..=1 {
                    for dz in -1..=0 {
                        for &j in cells.get(&[x + dx, y + dy, z + dz]).into_iter().flatten() {
                            let p = &points[j];
                            if added[j]
                                || p.z >= seed.z
                                || (p - seed).norm_squared() > self.link_m.powi(2)
                            {
                                continue;
                            }
                            let key = keys[j];
                            let xy = column(key);
                            if old.get(&xy).is_some_and(|r| protects(r, key, p.z, margin))
                                || measured
                                    .get(&xy)
                                    .is_some_and(|hs| hs.iter().any(|h| (h - p.z).abs() <= margin))
                            {
                                continue;
                            }
                            let supported = (-offset..=offset).any(|a| {
                                (-offset..=offset).any(|b| {
                                    let next = [xy[0] + a, xy[1] + b];
                                    f64::from(a * a + b * b) <= radius * radius
                                        && (old
                                            .get(&next)
                                            .is_some_and(|r| supports(r, p.z, margin))
                                            || measured.get(&next).is_some_and(|hs| {
                                                hs.iter().any(|h| p.z > h + margin)
                                            }))
                                })
                            });
                            if supported {
                                added[j] = true;
                                queue.push(j);
                            }
                        }
                    }
                }
            }
        }
        frame.associate_points(
            points
                .iter()
                .zip(added)
                .filter_map(|(p, add)| add.then_some(p.coords.into())),
        );
    }

    pub(super) fn historical(
        self,
        writer: &mut Writer,
        dense: &DenseCloud,
        cleared: impl IntoIterator<Item = Key>,
    ) -> Result<AHashSet<Key>, String> {
        let size = f64::from(writer.voxel_size_m());
        let radius = self.link_m / size;
        let extent = radius.floor() as i32;
        let center = |key: Key| (f64::from(key[2]) + 0.5) * size;
        let mut columns = AHashMap::<[i32; 2], ColumnGroundRecords>::new();
        let mut queue = Vec::new();
        let margin = self.ground_margin_m;
        for key in cleared {
            if !protects(
                ground(writer, &mut columns, column(key))?,
                key,
                center(key),
                margin,
            ) {
                queue.push(key);
            }
        }
        let mut visited: AHashSet<_> = queue.iter().copied().collect();
        let mut added = AHashSet::new();
        let mut read = 0;
        while let Some(&[x, y, z]) = queue.get(read) {
            read += 1;
            for dx in -extent..=extent {
                for dy in -extent..=extent {
                    for dz in -extent..0 {
                        if f64::from(dx * dx + dy * dy + dz * dz) > radius * radius {
                            continue;
                        }
                        let key = [x + dx, y + dy, z + dz];
                        if !visited.insert(key)
                            || !(dense.contains_voxel(key) || writer.contains_voxel(key)?)
                        {
                            continue;
                        }
                        let p = center(key);
                        let xy = column(key);
                        let local = ground(writer, &mut columns, xy)?;
                        if protects(local, key, p, margin) {
                            continue;
                        }
                        let mut supported = supports(local, p, margin);
                        'near: for a in -extent..=extent {
                            for b in -extent..=extent {
                                if supported {
                                    break 'near;
                                }
                                if f64::from(a * a + b * b) <= radius * radius {
                                    supported = supports(
                                        ground(writer, &mut columns, [xy[0] + a, xy[1] + b])?,
                                        p,
                                        margin,
                                    );
                                }
                            }
                        }
                        if supported {
                            added.insert(key);
                            queue.push(key);
                        }
                    }
                }
            }
        }
        Ok(added)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::pointcloud::VOXEL_SIZE;
    use nuwax_map_chunks::{
        heightfield_observations::HeightfieldColumn, HeightfieldSurface, Repository,
    };

    fn floor(xy: [i32; 2]) -> ColumnGroundRecords {
        let counts = BTreeMap::from([(0, [0, 0, 0, 1, 0, 0, 0, 0])]);
        ColumnGroundRecords {
            classified_empty: false,
            heightfields: vec![HeightfieldSurface {
                column: HeightfieldColumn::from_counts(xy, VOXEL_SIZE, counts)
                    .unwrap()
                    .unwrap(),
                samples: Vec::new(),
            }],
        }
    }

    #[test]
    fn dynamic_cluster_keeps_measured_floor_and_separate_low_obstacle() {
        let cluster = Cluster {
            link_m: 0.10,
            ground_margin_m: 0.04,
        };
        let points = [
            Point3::new(0.025, 0.025, 0.20),
            Point3::new(0.025, 0.025, 0.13),
            Point3::new(0.025, 0.025, 0.08),
            Point3::new(0.025, 0.025, 0.047),
            Point3::new(0.025, 0.025, 0.02),
            Point3::new(0.175, 0.025, 0.08),
        ];
        let keys = points.map(|p| {
            let (x, y, z) = crate::pointcloud::voxel_key(p.coords.into(), VOXEL_SIZE).unwrap();
            [x, y, z]
        });
        let mut frame = crate::dynamic_backend::test_free_cells(0.12, [], nalgebra::Isometry3::identity());
        frame.bind_points(&points, &[1, 2, 3, 4, 5]);
        cluster.current(
            &points,
            &keys,
            &[4],
            &BTreeMap::from([([0, 0], floor([0, 0]))]),
            VOXEL_SIZE,
            &mut frame,
        );
        let dynamic = points.map(|p| frame.is_dynamic(p.coords.into()));
        assert_eq!(dynamic, [true, true, true, false, false, false]);
    }

    #[test]
    fn historical_dynamic_cluster_retracts_connected_dense_only_foot_but_not_ground() {
        let cluster = Cluster {
            link_m: 0.10,
            ground_margin_m: 0.04,
        };
        let mut writer =
            Writer::new(Repository::temporary().unwrap(), VOXEL_SIZE, 4 * 1024 * 1024).unwrap();
        writer
            .observe([[0, 0, 0], [0, 0, 2], [0, 0, 3], [4, 0, 1]], 1)
            .unwrap();
        writer
            .replace_ground_column([0, 0], &floor([0, 0]))
            .unwrap();
        let mut dense = DenseCloud::new().unwrap();
        dense.append(&[Point3::new(0.025, 0.025, 0.075)]).unwrap();
        let removed = cluster
            .historical(&mut writer, &dense, [[0, 0, 3]])
            .unwrap();
        assert_eq!(removed, [[0, 0, 1], [0, 0, 2]].into_iter().collect());
        let mut frame = crate::dynamic_backend::test_free_cells(0.12, [], nalgebra::Isometry3::identity());
        frame.associate_voxels(removed);
        assert!(frame.clears([0.025, 0.025, 0.075]));
        assert!(!frame.clears([0.025, 0.025, 0.025]));
        assert!(!frame.clears([0.225, 0.025, 0.075]));
        dense.remove_cleared(&frame).unwrap();
        assert!(!dense.contains_voxel([0, 0, 1]));
    }
}
