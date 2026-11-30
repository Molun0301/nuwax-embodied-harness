//! 重力对齐的三维占据计数搜索。
use std::cmp::Reverse;
use std::collections::{BTreeMap, BinaryHeap};
use std::f64::consts::{FRAC_PI_2, PI, TAU};
use std::sync::atomic::{AtomicUsize, Ordering};

use nalgebra::{Isometry3, Point3, Translation3, UnitQuaternion, Vector3};
use rayon::prelude::*;

use super::voxel_downsample;

const GROUND_CELL_M: f64 = 0.2;
const LEVELS: usize = 5;
const WALL_SAMPLE_LIMIT: usize = 1_000;
const YAW_GROUPS: usize = 8;
const EXCLUSION_YAW: f64 = 20.0_f64.to_radians();
const SEED_YAW: f64 = 30.0_f64.to_radians();
type Key = [i32; 3];

pub(super) struct GlobalTarget {
    voxel_size: f64,
    occupied: VoxelVolume,
    dilated: Vec<DilatedVolume>,
    translations: Vec<Vec<TranslationNode>>,
}

#[derive(Clone, Copy)]
pub(super) struct SeedRegion {
    pub position: Vector3<f64>,
    pub yaw: f64,
}

struct TranslationNode {
    key: Key,
    min: Vector3<f64>,
    max: Vector3<f64>,
    children: Vec<usize>,
    max_leaf: usize,
}

#[derive(Clone, Copy, Eq, Ord, PartialEq, PartialOrd)]
struct Candidate {
    score: usize,
    index: usize,
    yaw: usize,
}

#[derive(Clone, Copy)]
struct PointBounds {
    min_xy: [i32; 2],
    max_xy: [i32; 2],
    z: f64,
}

type AngleBounds = Vec<PointBounds>;

struct YawSearch {
    heap: BinaryHeap<(Candidate, Reverse<usize>, usize, usize)>,
    angles: Vec<Vec<Option<AngleBounds>>>,
}

impl GlobalTarget {
    pub(super) fn new(points: &[Point3<f64>], ground: &[Point3<f64>], voxel_size: f64) -> Self {
        let mut keys: Vec<_> = points
            .iter()
            .map(|p| [p.x, p.y, p.z].map(|v| (v / voxel_size).floor() as i32))
            .collect();
        let mut dilated = Vec::with_capacity(LEVELS - 1);
        keys.sort_unstable();
        keys.dedup();
        let occupied = VoxelVolume::new(&keys);
        for level in 1..LEVELS {
            dilated.push(DilatedVolume::new(&keys, if level == 1 { 3 } else { 5 }));
            for key in &mut keys {
                *key = key.map(|v| v.div_euclid(2));
            }
            keys.sort_unstable();
            keys.dedup();
        }

        let mut cells = BTreeMap::<_, Vec<f64>>::new();
        for p in ground {
            cells
                .entry([
                    (p.x / GROUND_CELL_M).floor() as i32,
                    (p.y / GROUND_CELL_M).floor() as i32,
                ])
                .or_default()
                .push(p.z);
        }
        let mut leaves = Vec::new();
        let samples_per_cell = (GROUND_CELL_M / voxel_size).round() as i32;
        for ([x, y], mut heights) in cells {
            heights.sort_unstable_by(f64::total_cmp);
            heights.dedup();
            for surface in heights.chunk_by(|a, b| b - a <= 0.10) {
                let z = surface[surface.len() / 2];
                for dx in 0..samples_per_cell {
                    for dy in 0..samples_per_cell {
                        let x = x * samples_per_cell + dx;
                        let y = y * samples_per_cell + dy;
                        let position = Vector3::new(
                            (f64::from(x) + 0.5) * voxel_size,
                            (f64::from(y) + 0.5) * voxel_size,
                            z,
                        );
                        leaves.push(TranslationNode {
                            key: [x, y, (z / voxel_size).floor() as i32],
                            min: position,
                            max: position,
                            children: Vec::new(),
                            max_leaf: leaves.len(),
                        });
                    }
                }
            }
        }
        let mut translations = vec![leaves];
        for level in 1..LEVELS {
            let prev = &translations[level - 1];
            let mut groups = BTreeMap::<_, Vec<usize>>::new();
            for (index, child) in prev.iter().enumerate() {
                groups
                    .entry(child.key.map(|v| v.div_euclid(2)))
                    .or_default()
                    .push(index);
            }
            translations.push(
                groups
                    .into_iter()
                    .map(|(key, children)| {
                        let first = &prev[children[0]];
                        let (mut min, mut max) = (first.min, first.max);
                        for &index in &children[1..] {
                            min = min.zip_map(&prev[index].min, f64::min);
                            max = max.zip_map(&prev[index].max, f64::max);
                        }
                        let max_leaf = children
                            .iter()
                            .map(|&index| prev[index].max_leaf)
                            .max()
                            .unwrap();
                        TranslationNode {
                            key,
                            min,
                            max,
                            children,
                            max_leaf,
                        }
                    })
                    .collect(),
            );
        }
        Self {
            voxel_size,
            occupied,
            dilated,
            translations,
        }
    }

    pub(super) fn best_positions(
        &self,
        walls: &[Point3<f64>],
        reference: Point3<f64>,
        region: Option<SeedRegion>,
        prior: Option<Isometry3<f64>>,
    ) -> Vec<Isometry3<f64>> {
        if walls.is_empty() || self.translations[0].is_empty() {
            return Vec::new();
        }
        let walls = voxel_downsample(walls, self.voxel_size);
        let count = walls.len().min(WALL_SAMPLE_LIMIT);
        let offsets: Vec<_> = (0..count)
            .map(|i| walls[i * walls.len() / count] - reference)
            .collect();
        let radius = offsets.iter().map(|v| v.xy().norm()).fold(0.0, f64::max);
        let yaw_samples = ((TAU * radius / self.voxel_size).ceil() as usize).next_power_of_two();
        let search = Search {
            target: self,
            offsets: &offsets,
            yaw_samples,
            region,
        };
        let top = LEVELS - 1;
        let coarse_yaws = search.yaw_count(top);
        let group_size = coarse_yaws.div_ceil(YAW_GROUPS);

        // 初值必须投影到搜索格后用同一占据计数，所得分数才是可达到的下界。
        let prior = prior.map(|pose| search.project_prior(pose, reference));
        let initial_score = AtomicUsize::new(prior.map_or(0, |candidate| candidate.score));
        let mut groups: Vec<_> = (0..coarse_yaws.div_ceil(group_size))
            .into_par_iter()
            .map(|group| {
                let from = group * group_size;
                let to = (from + group_size).min(coarse_yaws);
                let mut state = search.start(from..to);
                let best = search.next(&mut state, &initial_score, None);
                (state, best)
            })
            .collect();
        let Some(best) = groups
            .iter()
            .filter_map(|(_, winner)| *winner)
            .chain(prior)
            .max()
        else {
            return Vec::new();
        };
        let position = self.translations[0][best.index].min;
        let exclusion = (position, angle_center(best.yaw, yaw_samples));
        let runner = groups
            .iter()
            .filter_map(|(_, winner)| *winner)
            .chain(prior)
            .filter(|candidate| {
                !inside_exclusion(
                    &self.translations[0][candidate.index],
                    angle_center(candidate.yaw, yaw_samples),
                    0.0,
                    exclusion,
                )
            })
            .max();
        let runner_score = AtomicUsize::new(runner.map_or(0, |candidate| candidate.score));
        // 首轮留下的队列仍包含从未展开的低分分支，可继续在排除区外求第二名。
        let remaining = groups
            .par_iter_mut()
            .filter_map(|(state, _)| search.next(state, &runner_score, Some(exclusion)))
            .max();
        std::iter::once(best)
            .chain(remaining.into_iter().chain(runner).max())
            .map(|candidate| {
                let rotation = UnitQuaternion::from_axis_angle(
                    &Vector3::z_axis(),
                    angle_center(candidate.yaw, yaw_samples),
                );
                let position = self.translations[0][candidate.index].min;
                Isometry3::from_parts(
                    Translation3::from(position - rotation * reference.coords),
                    rotation,
                )
            })
            .collect()
    }
}

struct Search<'a> {
    target: &'a GlobalTarget,
    offsets: &'a [Vector3<f64>],
    yaw_samples: usize,
    region: Option<SeedRegion>,
}

impl Search<'_> {
    fn yaw_count(&self, level: usize) -> usize {
        (self.yaw_samples >> level).max(1)
    }

    fn margin(&self, level: usize) -> f64 {
        PI * (1.0 / self.yaw_count(level) as f64 - 1.0 / self.yaw_samples as f64)
    }

    fn start(&self, yaws: std::ops::Range<usize>) -> YawSearch {
        let mut state = YawSearch {
            heap: BinaryHeap::new(),
            angles: (0..LEVELS)
                .map(|level| {
                    let mut values = Vec::new();
                    values.resize_with(self.yaw_count(level), || None);
                    values
                })
                .collect(),
        };
        let top = LEVELS - 1;
        for yaw in yaws {
            for index in 0..self.target.translations[top].len() {
                self.push(&mut state, top, index, yaw);
            }
        }
        state
    }

    fn push(&self, state: &mut YawSearch, level: usize, index: usize, yaw: usize) {
        let node = &self.target.translations[level][index];
        let yaw_center = angle_center(yaw, self.yaw_count(level));
        let margin = self.margin(level);
        if self.region.is_some_and(|seed| {
            node.min.x > seed.position.x + 1.0
                || node.max.x < seed.position.x - 1.0
                || node.min.y > seed.position.y + 1.0
                || node.max.y < seed.position.y - 1.0
                || yaw_distance(yaw_center, seed.yaw) > SEED_YAW + margin
        }) {
            return;
        }
        let angles =
            state.angles[level][yaw].get_or_insert_with(|| self.angle_bounds(yaw_center, margin));
        let score = self.bound(level, node, angles);
        let fine_per_step = self.yaw_samples / self.yaw_count(level);
        let upper = Candidate {
            score,
            index: node.max_leaf,
            yaw: (yaw + 1) * fine_per_step - 1,
        };
        state.heap.push((upper, Reverse(level), index, yaw));
    }

    fn next(
        &self,
        state: &mut YawSearch,
        lower: &AtomicUsize,
        exclusion: Option<(Vector3<f64>, f64)>,
    ) -> Option<Candidate> {
        while let Some(&(upper, Reverse(level), index, yaw)) = state.heap.peek() {
            if upper.score < lower.load(Ordering::Relaxed) {
                return None;
            }
            state.heap.pop();
            let node = &self.target.translations[level][index];
            let yaw_count = self.yaw_count(level);
            if exclusion.is_some_and(|value| {
                inside_exclusion(
                    node,
                    angle_center(yaw, yaw_count),
                    self.margin(level),
                    value,
                )
            }) {
                continue;
            }
            if level == 0 {
                lower.fetch_max(upper.score, Ordering::Relaxed);
                return Some(upper);
            }
            let ratio = self.yaw_count(level - 1) / yaw_count;
            for &child in &node.children {
                for child_yaw in yaw * ratio..(yaw + 1) * ratio {
                    self.push(state, level - 1, child, child_yaw);
                }
            }
        }
        None
    }

    fn project_prior(&self, pose: Isometry3<f64>, reference: Point3<f64>) -> Candidate {
        let point = pose * reference;
        let (index, node) = self.target.translations[0]
            .iter()
            .enumerate()
            .min_by(|(_, a), (_, b)| {
                (a.min - point.coords)
                    .norm_squared()
                    .total_cmp(&(b.min - point.coords).norm_squared())
            })
            .unwrap();
        let heading = pose.rotation.euler_angles().2.rem_euclid(TAU);
        let yaw = ((heading / TAU * self.yaw_samples as f64) as usize).min(self.yaw_samples - 1);
        let score = self.bound(
            0,
            node,
            &self.angle_bounds(angle_center(yaw, self.yaw_samples), 0.0),
        );
        Candidate { score, index, yaw }
    }

    fn angle_bounds(&self, center: f64, margin: f64) -> AngleBounds {
        let (left_sin, left_cos) = (center - margin).sin_cos();
        let (right_sin, right_cos) = (center + margin).sin_cos();
        let size = self.target.voxel_size;
        self.offsets
            .iter()
            .map(|p| {
                let left = [
                    left_cos * p.x - left_sin * p.y,
                    left_sin * p.x + left_cos * p.y,
                ];
                let right = [
                    right_cos * p.x - right_sin * p.y,
                    right_sin * p.x + right_cos * p.y,
                ];
                let mut low = std::array::from_fn::<_, 2, _>(|i| left[i].min(right[i]));
                let mut high = std::array::from_fn::<_, 2, _>(|i| left[i].max(right[i]));
                if margin != 0.0 {
                    let radius = p.xy().norm();
                    if margin >= FRAC_PI_2 {
                        low = [-radius; 2];
                        high = [radius; 2];
                    } else {
                        // 另一轴两端跨零时，本轴区间还包含圆弧的极值。
                        for axis in 0..2 {
                            let other = 1 - axis;
                            if left[other] * right[other] <= 0.0 {
                                if left[axis] + right[axis] > 0.0 {
                                    high[axis] = radius;
                                } else {
                                    low[axis] = -radius;
                                }
                            }
                        }
                    }
                }
                PointBounds {
                    min_xy: low.map(|value| (value / size + 0.5).floor() as i32),
                    max_xy: high.map(|value| (value / size + 0.5).floor() as i32),
                    z: p.z / size,
                }
            })
            .collect()
    }

    fn bound(&self, level: usize, node: &TranslationNode, angles: &[PointBounds]) -> usize {
        let size = self.target.voxel_size;
        let occupied = &self.target.occupied;
        let min_z = node.min.z / size;
        if level == 0 {
            let [x, y, _] = node.key;
            return angles
                .iter()
                .filter(|p| {
                    occupied.contains([
                        x + p.min_xy[0],
                        y + p.min_xy[1],
                        (min_z + p.z).floor() as i32,
                    ])
                })
                .count();
        }
        let min_xy = [
            (node.min.x / size - 0.5).round() as i32,
            (node.min.y / size - 0.5).round() as i32,
        ];
        let max_xy = [
            (node.max.x / size - 0.5).round() as i32,
            (node.max.y / size - 0.5).round() as i32,
        ];
        let max_z = node.max.z / size;
        // 此层平移最多跨 2^level - 1 个细格，偏航弧在每个水平轴也不超过该跨度。
        // 在下一细层取覆盖盒，既覆盖所有实际姿态，又将滑动范围限制在 5×5×3 格。
        let shift = level - 1;
        let dilated = &self.target.dilated[shift];
        angles
            .iter()
            .filter(|p| {
                let min = [
                    min_xy[0] + p.min_xy[0],
                    min_xy[1] + p.min_xy[1],
                    (min_z + p.z).floor() as i32,
                ];
                let max = [
                    max_xy[0] + p.max_xy[0],
                    max_xy[1] + p.max_xy[1],
                    (max_z + p.z).floor() as i32,
                ];
                dilated.intersects(min.map(|v| v >> shift), max.map(|v| v >> shift))
            })
            .count()
    }
}

fn inside_exclusion(
    node: &TranslationNode,
    yaw: f64,
    yaw_margin: f64,
    (position, heading): (Vector3<f64>, f64),
) -> bool {
    let farthest = (position - node.min)
        .abs()
        .zip_map(&(position - node.max).abs(), f64::max);
    farthest.norm_squared() <= 1.0 && yaw_distance(yaw, heading) + yaw_margin <= EXCLUSION_YAW
}

fn yaw_distance(a: f64, b: f64) -> f64 {
    ((a - b + PI).rem_euclid(TAU) - PI).abs()
}

fn angle_center(yaw: usize, count: usize) -> f64 {
    (yaw as f64 + 0.5) * TAU / count as f64
}

// 小块内直接索引稠密位数组。空块不分配，地图边界跨度不影响缓存容量。
const TILE: i32 = 8;
struct VoxelVolume(Vec<VoxelTile>);

struct VoxelTile {
    key: Key,
    min_yz: [i32; 2],
    max_yz: [i32; 2],
    rows: Vec<u64>,
}

impl VoxelVolume {
    fn new(keys: &[Key]) -> Self {
        let mut cells: Vec<_> = keys
            .iter()
            .map(|&[x, y, z]| {
                (
                    [x.div_euclid(64), y.div_euclid(TILE), z.div_euclid(TILE)],
                    y,
                    z,
                    1 << x.rem_euclid(64),
                )
            })
            .collect();
        cells.sort_unstable_by_key(|cell| cell.0);
        Self(
            cells
                .chunk_by(|a, b| a.0 == b.0)
                .map(|cells| {
                    let (key, y, z, _) = cells[0];
                    let (mut min_yz, mut max_yz) = ([y, z], [y, z]);
                    for &(_, y, z, _) in &cells[1..] {
                        min_yz = [min_yz[0].min(y), min_yz[1].min(z)];
                        max_yz = [max_yz[0].max(y), max_yz[1].max(z)];
                    }
                    let width = (max_yz[1] - min_yz[1] + 1) as usize;
                    let mut rows = vec![0; width * (max_yz[0] - min_yz[0] + 1) as usize];
                    for &(_, y, z, bit) in cells {
                        rows[(y - min_yz[0]) as usize * width + (z - min_yz[1]) as usize] |= bit;
                    }
                    VoxelTile {
                        key,
                        min_yz,
                        max_yz,
                        rows,
                    }
                })
                .collect(),
        )
    }

    fn tile(&self, key: Key) -> Option<&VoxelTile> {
        self.0
            .binary_search_by_key(&key, |tile| tile.key)
            .ok()
            .map(|index| &self.0[index])
    }

    fn contains(&self, [x, y, z]: Key) -> bool {
        self.tile([x.div_euclid(64), y.div_euclid(TILE), z.div_euclid(TILE)])
            .is_some_and(|tile| {
                let [min_y, min_z] = tile.min_yz;
                let [max_y, max_z] = tile.max_yz;
                if y < min_y || y > max_y || z < min_z || z > max_z {
                    return false;
                }
                let width = (max_z - min_z + 1) as usize;
                let row = (y - min_y) as usize * width + (z - min_z) as usize;
                tile.rows[row] & (1 << x.rem_euclid(64)) != 0
            })
    }
}

/// 每个格缓存以它为下界的所有分支盒子的占据最大值。
/// 同一盒子的平移区间和偏航扩张在构建时一起计入。
struct DilatedVolume {
    side: usize,
    tiles: Vec<DilatedTile>,
}

struct DilatedTile {
    key: Key,
    min: [u32; 3],
    shape: [usize; 2],
    values: Vec<u128>,
}

impl DilatedVolume {
    const TILE_BITS: u32 = 5;
    const Z_SPAN: usize = 3;

    fn new(keys: &[Key], side: usize) -> Self {
        let mut volume = Self {
            side,
            tiles: Vec::new(),
        };
        let mut boxes = Vec::with_capacity(side * side * Self::Z_SPAN);
        for dx in 0..side {
            for dy in 0..side {
                for dz in 0..Self::Z_SPAN {
                    let mut occupied_boxes = 0_u128;
                    for x in dx..side {
                        for y in dy..side {
                            for z in dz..Self::Z_SPAN {
                                occupied_boxes |= 1 << volume.box_index([x, y, z]);
                            }
                        }
                    }
                    boxes.push(occupied_boxes);
                }
            }
        }
        let extent = [side as i32 - 1, side as i32 - 1, Self::Z_SPAN as i32 - 1];
        let mut partitions: BTreeMap<Key, Vec<Key>> = BTreeMap::new();
        // 每个占据格最多跨八个块，仅登记一次，再写该块覆盖的滑动窗口。
        for &point in keys {
            let begin = std::array::from_fn::<_, 3, _>(|axis| {
                (point[axis] - extent[axis]) >> Self::TILE_BITS
            });
            let end = point.map(|v| v >> Self::TILE_BITS);
            for x in begin[0]..=end[0] {
                for y in begin[1]..=end[1] {
                    for z in begin[2]..=end[2] {
                        partitions.entry([x, y, z]).or_default().push(point);
                    }
                }
            }
        }
        volume.tiles = partitions
            .into_iter()
            .map(|(key, points)| {
                let origin = key.map(|v| v << Self::TILE_BITS);
                let tile_end = origin.map(|v| v | ((1 << Self::TILE_BITS) - 1));
                let mut min = tile_end;
                let mut max = origin;
                for point in &points {
                    for axis in 0..3 {
                        min[axis] = min[axis].min((point[axis] - extent[axis]).max(origin[axis]));
                        max[axis] = max[axis].max(point[axis].min(tile_end[axis]));
                    }
                }
                let shape =
                    std::array::from_fn::<_, 3, _>(|axis| (max[axis] - min[axis] + 1) as usize);
                let mut values = vec![0; shape[0] * shape[1] * shape[2]];
                for point in points {
                    let begin = std::array::from_fn::<_, 3, _>(|axis| {
                        (point[axis] - extent[axis]).max(min[axis])
                    });
                    let end = std::array::from_fn::<_, 3, _>(|axis| point[axis].min(max[axis]));
                    for x in begin[0]..=end[0] {
                        for y in begin[1]..=end[1] {
                            let row = ((x - min[0]) as usize * shape[1] + (y - min[1]) as usize)
                                * shape[2];
                            for z in begin[2]..=end[2] {
                                let offset = [
                                    (point[0] - x) as usize,
                                    (point[1] - y) as usize,
                                    (point[2] - z) as usize,
                                ];
                                values[row + (z - min[2]) as usize] |=
                                    boxes[volume.box_index(offset)];
                            }
                        }
                    }
                }
                DilatedTile {
                    key,
                    min: Self::address(min).1,
                    shape: [shape[1], shape[2]],
                    values,
                }
            })
            .collect();
        volume
    }

    fn address(point: Key) -> (Key, [u32; 3]) {
        let tile = point.map(|v| v >> Self::TILE_BITS);
        let local = point.map(|v| v as u32 & ((1 << Self::TILE_BITS) - 1));
        (tile, local)
    }

    fn box_index(&self, [x, y, z]: [usize; 3]) -> usize {
        (x * self.side + y) * Self::Z_SPAN + z
    }

    fn intersects(&self, min: Key, max: Key) -> bool {
        let (tile, local) = Self::address(min);
        let Ok(index) = self.tiles.binary_search_by_key(&tile, |tile| tile.key) else {
            return false;
        };
        let tile = &self.tiles[index];
        let [x, y, z] =
            std::array::from_fn(|axis| local[axis].wrapping_sub(tile.min[axis]) as usize);
        if x >= 1 << Self::TILE_BITS || y >= tile.shape[0] || z >= tile.shape[1] {
            return false;
        }
        let bit = self.box_index(std::array::from_fn(|axis| (max[axis] - min[axis]) as usize));
        tile.values
            .get((x * tile.shape[0] + y) * tile.shape[1] + z)
            .is_some_and(|value| value & (1 << bit) != 0)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn precomputed_maxima_cover_sliding_boxes_across_voxel_tiles() {
        let occupied = [[-33, -1, 0], [-31, 0, 1], [0, -32, -32], [32, 31, 32]];
        let volume = DilatedVolume::new(&occupied, 5);
        for point in occupied {
            for dx in 0..5 {
                for dy in 0..5 {
                    for dz in 0..3 {
                        let min = [point[0] - dx, point[1] - dy, point[2] - dz];
                        let max = [min[0] + 3, min[1] + 2, min[2] + 1];
                        let expected = occupied.iter().any(|voxel| {
                            (0..3).all(|axis| (min[axis]..=max[axis]).contains(&voxel[axis]))
                        });
                        assert_eq!(volume.intersects(min, max), expected, "{min:?}..={max:?}");
                    }
                }
            }
        }
    }

    #[test]
    fn finds_the_upper_floor_and_ignores_the_same_walls_without_ground() {
        let reference = Point3::new(2.0, 1.2, -0.4);
        let ground = Point3::new(4.1, -3.1, 2.3);
        let rotation = UnitQuaternion::from_axis_angle(&Vector3::z_axis(), 1.26);
        let truth = Isometry3::from_parts(
            Translation3::from(ground.coords - rotation * reference.coords),
            rotation,
        );
        let mut walls = Vec::new();
        for i in 0..31 {
            let step = i as f64 * 0.11;
            walls.push(reference + Vector3::new(2.14, step - 0.51, 0.6 + (i % 9) as f64 * 0.2));
            walls.push(reference + Vector3::new(step - 1.5, -1.73, 0.6 + (i % 7) as f64 * 0.2));
        }
        let mut target: Vec<_> = walls.iter().map(|p| truth * p).collect();
        target.extend(
            walls
                .iter()
                .map(|p| truth * p + Vector3::new(3.0, 6.0, -2.0)),
        );
        target.extend(
            walls
                .iter()
                .take(15)
                .map(|p| truth * p - Vector3::new(0.0, 0.0, 2.0)),
        );
        let layers = [ground, ground - Vector3::new(0.0, 0.0, 2.0)];
        for size in [0.1, 0.2] {
            let search = GlobalTarget::new(&target, &layers, size);
            let results = search.best_positions(&walls, reference, None, None);
            let best = results[0];
            let single_thread = rayon::ThreadPoolBuilder::new()
                .num_threads(1)
                .build()
                .unwrap();
            assert_eq!(
                results,
                single_thread.install(|| search.best_positions(
                    &walls,
                    reference,
                    None,
                    Some(truth)
                ))
            );
            assert!((best * reference - ground).norm() < 0.12, "{best:?}");
            assert!(
                (best.rotation.inverse() * rotation).angle() < 0.06,
                "{best:?}"
            );
            assert_eq!(
                (
                    best.rotation.euler_angles().0,
                    best.rotation.euler_angles().1
                ),
                (0.0, 0.0)
            );
            assert!(
                (best * reference - results[1] * reference).norm() > 1.0
                    || (best.rotation.inverse() * results[1].rotation).angle() > EXCLUSION_YAW
            );
            assert!(GlobalTarget::new(&target, &[], size)
                .best_positions(&walls, reference, None, None)
                .is_empty());
        }
    }
}
