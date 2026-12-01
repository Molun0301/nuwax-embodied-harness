//! 已接纳扫描的原坐标归档；按精细撤销原键更新历史可见位，并保留不可变读者快照。
#[path = "dense_cloud/block_directory.rs"]
mod block_directory;
#[path = "dense_cloud/page_table.rs"]
mod page_table;

#[cfg(test)]
#[path = "dense_cloud/revoke_tests.rs"]
mod revoke_tests;
use block_directory::BlockDirectory;
use page_table::PageTable;

use ahash::{AHashMap as HashMap, AHashSet as HashSet};
use nalgebra::Point3;
use serde::{Deserialize, Serialize};
use std::{
    fs::{File, OpenOptions},
    io::{Read, Seek, SeekFrom, Write},
    os::unix::fs::{FileExt, OpenOptionsExt},
    sync::Arc,
    collections::VecDeque,
    time::{Duration, Instant},
};

pub(crate) const MAX_ARCHIVE_BYTES: u64 = 8 * 1024 * 1024 * 1024;
pub(crate) const CHUNK_POINTS: u32 = 65_536;
const MAGIC: &[u8; 8] = b"NUWAXDC1";
const MAX_HEADER_BYTES: usize = 65_536;
const PAGE_POINTS: usize = 4096;
const READER_LIMIT: usize = 8;
const READER_AGE: Duration = Duration::from_secs(30);
const INDEX_BLOCK_M: f64 = 1.6;
const MAX_INDEX_ENTRIES: usize = 1_000_000;
/// 撤销体素的半边（0.025 米）。Mid-360 在 10 米处的测距噪声约 2 厘米，更细的格子多存的是噪声。
const SUBCELL_SIZE_M: f64 = crate::pointcloud::VOXEL_SIZE as f64 / 2.0;
/// 每页可见点体素键的布隆过滤器：32768 位、7 个哈希位置（一页约 3500 个不同体素时单键
/// 假阳性约 1%）。只为前 16384 页建，约 6700 万点，每页 4 KiB，共 64 MiB；之后的候选页直接读原键。
const FILTER_WORDS: usize = 512;
const FILTER_HASHES: u32 = 7;
const MAX_FILTER_PAGES: usize = 16_384;
type Key = (i32, i32, i32);

/// 布隆过滤器的各个位置；同一键总得到相同位置。
fn filter_bits(key: Key) -> impl Iterator<Item = usize> {
    let mut h = u64::from(key.0 as u32) | u64::from(key.1 as u32) << 32;
    h ^= u64::from(key.2 as u32).wrapping_mul(0x9E37_79B9_7F4A_7C15);
    h = (h ^ (h >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    h = (h ^ (h >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    h ^= h >> 31;
    let (a, b) = (h as u32, (h >> 32) as u32 | 1);
    (0..FILTER_HASHES)
        .map(move |i| a.wrapping_add(i.wrapping_mul(b)) as usize % (FILTER_WORDS * 64))
}
fn filter_may_contain(filter: &[u64; FILTER_WORDS], key: Key) -> bool {
    filter_bits(key).all(|bit| filter[bit / 64] & (1 << (bit % 64)) != 0)
}

#[derive(Clone)]
struct Page {
    length: usize,
    visible: [u64; PAGE_POINTS / 64],
    count: u64,
    low: [f32; 3],
    high: [f32; 3],
}

impl Default for Page {
    fn default() -> Self {
        Self {
            length: 0,
            visible: [0; PAGE_POINTS / 64],
            count: 0,
            low: [f32::INFINITY; 3],
            high: [f32::NEG_INFINITY; 3],
        }
    }
}

fn index_block(point: [f64; 3]) -> Key {
    let p = point.map(|v| (v / INDEX_BLOCK_M).floor() as i32);
    (p[0], p[1], p[2])
}

fn decode_point(bytes: &[u8]) -> [f32; 3] {
    std::array::from_fn(|i| f32::from_le_bytes(bytes[i * 4..i * 4 + 4].try_into().unwrap()))
}

#[cfg(test)]
#[derive(Default)]
struct RevokeStats {
    coordinate_pages: usize,
    key_pages: usize,
    candidate_pages: usize,
    candidate_points: usize,
}

pub(crate) struct DenseCloud {
    file: Arc<File>,
    keys_file: File,
    voxel_size: f32,
    epoch: String,
    point_count: u64,
    stored_count: u64,
    pages: Arc<PageTable>,
    block_directory: BlockDirectory,
    #[cfg(test)]
    last_revoke: RevokeStats,
    live_keys: Option<HashSet<Key>>,
    subcells: HashMap<Key, u8>,
    // 前 MAX_FILTER_PAGES 页中可见点的体素键（追加时登记，删除改动后重建）；
    // 只供删除时跳过必不含可见删除键的页。
    filters: Vec<Box<[u64; FILTER_WORDS]>>,
    readers: DenseCloudReaders,
    regions: VecDeque<(Instant, Arc<DenseRegion>)>,
    bounds_min: [f32; 3],
    bounds_max: [f32; 3],
}

/// 读者只拥有已提交的不可变快照，独立于正在计算的归档写入器。
#[derive(Clone, Default)]
pub(crate) struct DenseCloudReaders(
    Arc<parking_lot::Mutex<std::collections::VecDeque<(std::time::Instant, DenseSnapshot)>>>,
);

#[derive(Clone)]
pub(crate) struct DenseSnapshot {
    file: Arc<File>,
    pages: Arc<PageTable>,
    pub epoch: String,
    pub point_count: u64,
    pub bounds_min: [f32; 3],
    pub bounds_max: [f32; 3],
    pub source_timestamp_ns: u64,
    pub revision: u64,
    pub session_id: String,
}

#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct Metadata {
    pub version: u32,
    pub session_id: String,
    pub session_generation: u64,
    pub cloud_revision: u64,
    pub source_timestamp_ns: u64,
    pub frame_id: String,
    pub point_count: u64,
    pub bounds_min: [f32; 3],
    pub bounds_max: [f32; 3],
}

fn temporary_file() -> Result<File, String> {
    let path = std::env::temp_dir().join(format!("nuwax-dense-cloud-{}", uuid::Uuid::new_v4()));
    let file = OpenOptions::new()
        .read(true)
        .write(true)
        .create_new(true)
        .mode(0o600)
        .open(&path)
        .map_err(|e| e.to_string())?;
    std::fs::remove_file(path).map_err(|e| e.to_string())?;
    Ok(file)
}

impl DenseCloud {
    pub fn new() -> Result<Self, String> {
        Self::with_voxel_size(crate::pointcloud::VOXEL_SIZE)
    }

    pub fn with_voxel_size(voxel_size: f32) -> Result<Self, String> {
        if !voxel_size.is_finite() || voxel_size <= 0.0 {
            return Err("完整点云索引精度非法".into());
        }
        Ok(Self {
            file: Arc::new(temporary_file()?),
            keys_file: temporary_file()?,
            voxel_size,
            epoch: uuid::Uuid::new_v4().simple().to_string(),
            point_count: 0,
            stored_count: 0,
            pages: Arc::new(PageTable::default()),
            block_directory: BlockDirectory::new(true, voxel_size),
            #[cfg(test)]
            last_revoke: RevokeStats::default(),
            live_keys: Some(HashSet::new()),
            subcells: HashMap::new(),
            filters: Vec::new(),
            readers: Default::default(),
            regions: Default::default(),
            bounds_min: [f32::INFINITY; 3],
            bounds_max: [f32::NEG_INFINITY; 3],
        })
    }

    pub fn append(&mut self, points: &[Point3<f64>]) -> Result<(), String> {
        self.append_points(points, true)
    }

    fn append_points(&mut self, points: &[Point3<f64>], deduplicate: bool) -> Result<(), String> {
        let subcell_size = f64::from(self.voxel_size)
            * (SUBCELL_SIZE_M / f64::from(crate::pointcloud::VOXEL_SIZE));
        let mut pending = HashMap::<Key, u8>::new();
        let mut bytes = Vec::with_capacity(points.len() * 12);
        let mut keys = Vec::with_capacity(points.len() * 12);
        let mut blocks = Vec::new();
        let (mut low, mut high) = (self.bounds_min, self.bounds_max);
        for point in points {
            let coordinates = [point.x, point.y, point.z];
            // 在降为单精度之前保存与精细地图完全相同的体素键，避免边界舍入导致漏删/误删。
            let key = crate::pointcloud::voxel_key(coordinates, self.voxel_size)
                .ok_or("完整点云索引坐标越界")?;
            let stored = coordinates.map(|coordinate| coordinate as f32);
            if stored.iter().any(|value| !value.is_finite()) {
                return Err("完整点云包含无效坐标".into());
            }
            let [x_half, y_half, z_half] =
                coordinates.map(|coordinate| (coordinate / subcell_size).floor() as i64 & 1);
            let bit = 1_u8 << (x_half | (y_half << 1) | (z_half << 2));
            if deduplicate && self.subcells.get(&key).is_some_and(|mask| mask & bit != 0) {
                continue;
            }
            let mask = pending.entry(key).or_default();
            if deduplicate && *mask & bit != 0 {
                continue;
            }
            *mask |= bit;
            blocks.push(index_block(coordinates));
            for value in [key.0, key.1, key.2] {
                keys.extend_from_slice(&value.to_le_bytes());
            }
            for (axis, value) in stored.into_iter().enumerate() {
                low[axis] = low[axis].min(value);
                high[axis] = high[axis].max(value);
                bytes.extend_from_slice(&value.to_le_bytes());
            }
        }
        let accepted = blocks.len();
        if accepted == 0 {
            return Ok(());
        }
        let count = self
            .stored_count
            .checked_add(accepted as u64)
            .ok_or("完整点云计数溢出")?;
        if count > (MAX_ARCHIVE_BYTES - MAX_HEADER_BYTES as u64 - 12) / 12 {
            return Err(
                "完整点云存储达到8GiB容量，无法继续保留全部扫描；请保存后开始新地图".into(),
            );
        }
        // 使用显式偏移；读者持有旧前缀，追加不能改变其内容或共享文件游标。
        self.file
            .write_all_at(&bytes, self.stored_count * 12)
            .map_err(|e| e.to_string())?;
        self.keys_file
            .write_all_at(&keys, self.stored_count * 12)
            .map_err(|e| e.to_string())?;
        for (key, mask) in pending {
            *self.subcells.entry(key).or_default() |= mask;
        }
        self.block_directory.begin_append();
        let pages = Arc::make_mut(&mut self.pages);
        // 每页只复制固定页表路径；旧快照仍持有追加前的可见性。
        let mut index = 0;
        while index < accepted {
            let position = self.stored_count as usize + index;
            let page_index = position / PAGE_POINTS;
            if page_index == pages.len() {
                pages.push(Arc::new(Page::default()));
                if page_index < MAX_FILTER_PAGES {
                    self.filters.push(Box::new([0; FILTER_WORDS]));
                }
            }
            let mut page = (**pages.get(page_index).unwrap()).clone();
            let end = accepted.min(index + PAGE_POINTS - position % PAGE_POINTS);
            for index in index..end {
                let local = (self.stored_count as usize + index) % PAGE_POINTS;
                let bytes = &bytes[index * 12..index * 12 + 12];
                page.visible[local / 64] |= 1 << (local % 64);
                page.length = local + 1;
                page.count += 1;
                let point = decode_point(bytes);
                for axis in 0..3 {
                    page.low[axis] = page.low[axis].min(point[axis]);
                    page.high[axis] = page.high[axis].max(point[axis]);
                }
                self.block_directory.insert(blocks[index], page_index);
                // 复用降精度前已验证并写入的键，不重复计算或从单精度坐标推导。
                let offset = index * 12;
                let key: [i32; 3] = std::array::from_fn(|axis| {
                    let offset = offset + axis * 4;
                    i32::from_le_bytes(keys[offset..offset + 4].try_into().unwrap())
                });
                let key = (key[0], key[1], key[2]);
                if let Some(filter) = self.filters.get_mut(page_index) {
                    for bit in filter_bits(key) {
                        filter[bit / 64] |= 1 << (bit % 64);
                    }
                }
                if let Some(live) = &mut self.live_keys {
                    live.insert(key);
                    if live.len() > MAX_INDEX_ENTRIES {
                        self.live_keys = None;
                    }
                }
            }
            pages.set(page_index, Arc::new(page));
            index = end;
        }
        self.point_count += accepted as u64;
        self.stored_count = count;
        self.bounds_min = low;
        self.bounds_max = high;
        Ok(())
    }

    pub(crate) fn contains_voxel(&self, [x, y, z]: [i32; 3]) -> bool {
        self.subcells.contains_key(&(x, y, z))
    }

    /// 复用主精细图使用的空域证据，覆盖稠密层单独保留的未确认回波。
    pub(crate) fn remove_cleared(
        &mut self,
        evidence: &crate::dynamic_backend::MappedFrame,
    ) -> Result<(), String> {
        let size = f64::from(self.voxel_size);
        let mut removed: Vec<_> = evidence
            .candidate_grid_keys(size, |key| self.subcells.contains_key(&key))
            .expect("去动态后端提供规则格候选")
            .into_iter()
            .filter(|&key| evidence.clears(crate::pointcloud::voxel_center_f64(key, self.voxel_size)))
            .collect();
        removed.sort_unstable();
        self.remove_voxels(&removed, self.voxel_size)?;
        Ok(())
    }

    /// 仅检查删除区域关联的文件页。旧快照仍持有原可见性，读取/保存不会跨修订串帧。
    pub fn remove_voxels(&mut self, keys: &[Key], voxel_size: f32) -> Result<usize, String> {
        #[cfg(test)]
        {
            self.last_revoke = RevokeStats::default();
        }
        if keys.is_empty() {
            return Ok(0);
        }
        if !voxel_size.is_finite() || voxel_size <= 0.0 {
            return Err("完整点云删除精度非法".into());
        }
        if voxel_size != self.voxel_size {
            return Err("完整点云与精细地图索引精度不一致".into());
        }
        // 精细导航保留当前动态障碍，密集源可能从未加入它；无需为这些键重读历史。
        let removed: HashSet<_> = keys
            .iter()
            .copied()
            .filter(|key| {
                self.live_keys
                    .as_ref()
                    .is_none_or(|live| live.contains(key))
            })
            .collect();
        if removed.is_empty() {
            return Ok(0);
        }
        let mut candidates = HashSet::new();
        for &(x, y, z) in &removed {
            if self.block_directory.missing()
                || (!self.block_directory.compacting() && voxel_size as f64 > INDEX_BLOCK_M)
            {
                if self.block_directory.compacting() {
                    return Err("DUFO完整点云空间目录丢失".into());
                }
                // 旧后端保留原回退；DUFO预算饱和只压缩目录，不进入全页枚举。
                candidates.extend(0..self.pages.len());
                break;
            }
            let low = self.block_directory.key(index_block(
                [x, y, z].map(|v| v as f64 * f64::from(voxel_size)),
            ));
            let high = self.block_directory.key(index_block(
                [x, y, z].map(|v| (v as f64 + 1.0) * f64::from(voxel_size)),
            ));
            for bx in low[0]..=high[0] {
                for by in low[1]..=high[1] {
                    for bz in low[2]..=high[2] {
                        if let Some(pages) = self.block_directory.get([bx, by, bz]) {
                            candidates.extend(pages.iter().copied());
                        }
                    }
                }
            }
        }
        let mut changes = Vec::new();
        let mut count = 0;
        for index in candidates {
            let old = &self.pages[index];
            if old.count == 0 {
                continue;
            }
            #[cfg(test)]
            {
                self.last_revoke.candidate_pages += 1;
            }
            // 过滤器全部否定的页必不含任何删除键（无假阴性），原本也不会改动，不必读键扫描。
            if self
                .filters
                .get(index)
                .is_some_and(|filter| !removed.iter().any(|&key| filter_may_contain(filter, key)))
            {
                continue;
            }
            let mut keys = vec![0; old.length * 12];
            self.keys_file
                .read_exact_at(&mut keys, (index * PAGE_POINTS * 12) as u64)
                .map_err(|e| e.to_string())?;
            #[cfg(test)]
            {
                self.last_revoke.key_pages += 1;
                self.last_revoke.candidate_points += old.count as usize;
            }
            let mut page = (**old).clone();
            let key_at = |local: usize| -> Key {
                let key: [i32; 3] = std::array::from_fn(|axis| {
                    let offset = local * 12 + axis * 4;
                    i32::from_le_bytes(keys[offset..offset + 4].try_into().unwrap())
                });
                (key[0], key[1], key[2])
            };
            for local in 0..old.length {
                if page.visible[local / 64] & (1 << (local % 64)) == 0 {
                    continue;
                }
                if removed.contains(&key_at(local)) {
                    page.visible[local / 64] &= !(1 << (local % 64));
                    page.count -= 1;
                }
            }
            if page.count == old.count {
                continue;
            }
            // 改动页的过滤器按仍可见的点重建，已删除的键不再让后续删除读这一页。
            let filter = (index < self.filters.len()).then(|| {
                let mut filter = Box::new([0_u64; FILTER_WORDS]);
                for local in 0..old.length {
                    if page.visible[local / 64] & (1 << (local % 64)) != 0 {
                        for bit in filter_bits(key_at(local)) {
                            filter[bit / 64] |= 1 << (bit % 64);
                        }
                    }
                }
                filter
            });
            // 仅实际修改的页需要读取坐标并重算边界。
            page.low = [f32::INFINITY; 3];
            page.high = [f32::NEG_INFINITY; 3];
            if page.count > 0 {
                let mut bytes = vec![0; old.length * 12];
                self.file
                    .read_exact_at(&mut bytes, (index * PAGE_POINTS * 12) as u64)
                    .map_err(|e| e.to_string())?;
                #[cfg(test)]
                {
                    self.last_revoke.coordinate_pages += 1;
                }
                for (local, bytes) in bytes.chunks_exact(12).enumerate() {
                    if page.visible[local / 64] & (1 << (local % 64)) == 0 {
                        continue;
                    }
                    let point = decode_point(bytes);
                    for axis in 0..3 {
                        page.low[axis] = page.low[axis].min(point[axis]);
                        page.high[axis] = page.high[axis].max(point[axis]);
                    }
                }
            }
            count += (old.count - page.count) as usize;
            changes.push((index, Arc::new(page), filter));
        }
        if let Some(live) = &mut self.live_keys {
            for key in &removed {
                live.remove(key);
            }
        }
        for key in &removed {
            self.subcells.remove(key);
        }
        if count > 0 {
            let pages = Arc::make_mut(&mut self.pages);
            for (index, page, filter) in changes {
                pages.set(index, page);
                if let Some(filter) = filter {
                    self.filters[index] = filter;
                }
            }
            self.point_count -= count as u64;
            (self.bounds_min, self.bounds_max) = pages.bounds();
            // 删除打破了追加前缀，客户端必须按新内容代际重取，不能只比较点数。
            self.epoch = uuid::Uuid::new_v4().simple().to_string();
        }
        Ok(count)
    }

    #[cfg(test)]
    pub(crate) fn storage_memory_bytes(&self) -> [usize; 6] {
        let live = self.live_keys.as_ref().map_or(0, |keys| {
            block_directory::allocation(keys.capacity(), std::mem::size_of::<Key>())
        });
        [
            self.pages.memory_bytes(),
            self.pages.len() * (std::mem::size_of::<Page>() + 2 * std::mem::size_of::<usize>()),
            self.filters.len() * FILTER_WORDS * 8
                + self.filters.capacity() * std::mem::size_of::<Box<[u64; FILTER_WORDS]>>(),
            self.block_directory.memory_bytes(),
            live,
            block_directory::allocation(self.subcells.capacity(), std::mem::size_of::<(Key, u8)>()),
        ]
    }
    #[cfg(test)]
    pub(crate) fn revoke_index_memory_bytes(&self) -> usize {
        self.storage_memory_bytes().into_iter().sum()
    }
    #[cfg(test)]
    pub(crate) fn last_revoke_read_pages(&self) -> usize {
        self.last_revoke.coordinate_pages
    }
    #[cfg(test)]
    pub(crate) fn last_revoke_candidate_points(&self) -> usize {
        self.last_revoke.candidate_points
    }
    #[cfg(test)]
    pub(crate) fn last_revoke_key_read_pages(&self) -> usize {
        self.last_revoke.key_pages
    }
    #[cfg(test)]
    pub(crate) fn last_revoke_candidate_pages(&self) -> usize {
        self.last_revoke.candidate_pages
    }
    #[cfg(test)]
    pub(crate) fn last_revoke_index_read_pages(&self) -> usize {
        self.last_revoke.key_pages
    }
    #[cfg(test)]
    pub(crate) fn revoke_index_disk_bytes(&self) -> u64 {
        0
    }
    #[cfg(test)]
    pub(crate) fn storage_disk_bytes(&self) -> [u64; 6] {
        use std::os::unix::fs::MetadataExt;
        let xyz = self.file.metadata().expect("完整源原坐标句柄有效");
        let keys = self.keys_file.metadata().expect("完整源原键句柄有效");
        [
            xyz.len(),
            keys.len(),
            0,
            xyz.blocks() * 512,
            keys.blocks() * 512,
            0,
        ]
    }
    #[cfg(test)]
    pub(crate) fn directory_stats(&self) -> [usize; 5] {
        [
            self.block_directory.level() as usize,
            self.block_directory.entries(),
            self.block_directory.last_compactions,
            self.block_directory.last_compaction_entries,
            self.block_directory.last_compaction_peak_bytes,
        ]
    }
    #[cfg(test)]
    pub(crate) fn export_key_audit(&self, path: &std::path::Path) -> Result<(), String> {
        let mut output = std::io::BufWriter::new(File::create(path).map_err(|e| e.to_string())?);
        for (index, page) in self.pages.iter().enumerate() {
            let mut xyz = vec![0; page.length * 12];
            let mut keys = vec![0; page.length * 12];
            self.file
                .read_exact_at(&mut xyz, (index * PAGE_POINTS * 12) as u64)
                .map_err(|e| e.to_string())?;
            self.keys_file
                .read_exact_at(&mut keys, (index * PAGE_POINTS * 12) as u64)
                .map_err(|e| e.to_string())?;
            for local in 0..page.length {
                output
                    .write_all(&xyz[local * 12..local * 12 + 12])
                    .map_err(|e| e.to_string())?;
                output
                    .write_all(&keys[local * 12..local * 12 + 12])
                    .map_err(|e| e.to_string())?;
                output
                    .write_all(&[u8::from(
                        page.visible[local / 64] & (1 << (local % 64)) != 0,
                    )])
                    .map_err(|e| e.to_string())?;
            }
        }
        output.flush().map_err(|e| e.to_string())
    }
    pub fn snapshot(
        &self,
        source_timestamp_ns: u64,
        revision: u64,
        session_id: &str,
    ) -> Option<DenseSnapshot> {
        (self.point_count > 0).then(|| DenseSnapshot {
            file: Arc::clone(&self.file),
            pages: Arc::clone(&self.pages),
            epoch: self.epoch.clone(),
            point_count: self.point_count,
            bounds_min: self.bounds_min,
            bounds_max: self.bounds_max,
            source_timestamp_ns,
            revision,
            session_id: session_id.to_owned(),
        })
    }

    pub fn pin_read(
        &mut self,
        latest: DenseSnapshot,
        epoch: &str,
        offset: u64,
    ) -> Result<DenseSnapshot, String> {
        self.readers.pin_read(latest, epoch, offset)
    }

    /// 固定区域、点页与校正版本。相同归档纪元仍可追加，因此区域读者另外携带封存修订。
    pub(crate) fn pin_region(
        &mut self, latest: DenseSnapshot, expected: &str, bounds: [[f64; 3]; 2], correction_seq: u64,
    ) -> Result<Arc<DenseRegion>, String> {
        self.regions.retain(|(at, _)| at.elapsed() < READER_AGE);
        let epoch = if expected.is_empty() {
            format!("{}/{}/{}", latest.epoch, latest.revision, correction_seq)
        } else {
            expected.to_owned()
        };
        let region = if let Some(index) = self.regions.iter().position(|(_, region)| {
            region.epoch == epoch && region.bounds == bounds
        }) {
            self.regions.remove(index).unwrap().1
        } else if expected.is_empty() {
            Arc::new(self.capture_region(latest, epoch, bounds, correction_seq))
        } else {
            return Err("DENSE_CLOUD_SOURCE_CHANGED".into());
        };
        self.regions.push_back((Instant::now(), Arc::clone(&region)));
        if self.regions.len() > READER_LIMIT {
            self.regions.pop_front();
        }
        Ok(region)
    }

    fn capture_region(&self, snapshot: DenseSnapshot, epoch: String, bounds: [[f64; 3]; 2], correction_seq: u64) -> DenseRegion {
        let [min, max] = bounds;
        let intersecting = (0..3).all(|axis| {
            min[axis] <= max[axis] && min[axis] <= f64::from(snapshot.bounds_max[axis])
                && f64::from(snapshot.bounds_min[axis]) <= max[axis]
        });
        let mut candidates = Vec::new();
        if intersecting {
            // 目录按原坐标索引。外扩一个单精度间隔，涵盖写入归档时舍入跨块的边界点。
            let low = index_block(min.map(|v| f64::from((v as f32).next_down())));
            let high = index_block(max.map(|v| f64::from((v as f32).next_up())));
            candidates = match self.block_directory.pages_in_region(low, high) {
                Some(pages) => pages.into_iter().collect(),
                None => (0..snapshot.pages.len()).collect(),
            };
            candidates.sort_unstable();
        }
        DenseRegion {
            snapshot, epoch, bounds, correction_seq, intersecting, candidates, pages: parking_lot::Mutex::new(None),
        }
    }

    #[cfg(test)]
    pub fn read_region(
        &self, snapshot: &DenseSnapshot, bounds: [[f64; 3]; 2], offset: u64, count: u32,
    ) -> Result<(u64, Vec<u8>), String> {
        self.capture_region(snapshot.clone(), snapshot.epoch.clone(), bounds, 0).read(offset, count)
    }

    pub fn pin_update(
        &mut self,
        latest: DenseSnapshot,
        epoch: &str,
        offset: u64,
    ) -> Result<(DenseSnapshot, Option<DenseSnapshot>), String> {
        self.readers.pin_update(latest, epoch, offset)
    }

    #[cfg(test)]
    pub fn read_epoch_available(&self, epoch: &str) -> bool {
        self.readers.read_epoch_available(&self.epoch, epoch)
    }

    pub fn from_archive(file: File, expected: &Metadata) -> Result<Self, String> {
        Self::from_archive_with_voxel_size(file, expected, crate::pointcloud::VOXEL_SIZE)
    }

    pub fn from_archive_with_voxel_size(
        mut file: File,
        expected: &Metadata,
        voxel_size: f32,
    ) -> Result<Self, String> {
        let (metadata, offset) = read_metadata(&mut file)?;
        if metadata.session_id != expected.session_id
            || metadata.session_generation != expected.session_generation
            || metadata.cloud_revision != expected.cloud_revision
            || metadata.source_timestamp_ns != expected.source_timestamp_ns
            || metadata.frame_id != expected.frame_id
        {
            return Err("完整点云资产与原地图提交不一致".into());
        }
        let mut cloud = Self::with_voxel_size(voxel_size)?;
        file.seek(SeekFrom::Start(offset))
            .map_err(|e| e.to_string())?;
        let mut remaining = metadata.point_count;
        while remaining > 0 {
            let count = remaining.min(CHUNK_POINTS as u64) as usize;
            let mut data = vec![0; count * 12];
            file.read_exact(&mut data).map_err(|e| e.to_string())?;
            let points = data
                .chunks_exact(12)
                .map(|p| {
                    Point3::new(
                        f32::from_le_bytes(p[0..4].try_into().unwrap()) as f64,
                        f32::from_le_bytes(p[4..8].try_into().unwrap()) as f64,
                        f32::from_le_bytes(p[8..12].try_into().unwrap()) as f64,
                    )
                })
                .collect::<Vec<_>>();
            cloud.append_points(&points, false)?;
            remaining -= count as u64;
        }
        if cloud.bounds_min != metadata.bounds_min || cloud.bounds_max != metadata.bounds_max {
            return Err("完整点云资产边界与数据不符".into());
        }
        Ok(cloud)
    }
}

/// 单次盒查询持有的不可变页，匹配阶段只在阻塞查询线程内运行。
pub(crate) struct DenseRegion {
    pub(crate) snapshot: DenseSnapshot,
    pub(crate) epoch: String,
    pub(crate) correction_seq: u64,
    bounds: [[f64; 3]; 2],
    intersecting: bool,
    candidates: Vec<usize>,
    pages: parking_lot::Mutex<Option<Arc<[RegionPage]>>>,
}

struct RegionPage {
    index: usize,
    end: u64,
    matches: Option<Box<[u64; PAGE_POINTS / 64]>>,
}

impl DenseRegion {
    fn build_index(&self) -> Result<Vec<RegionPage>, String> {
        let mut indexed = Vec::new();
        let mut total = 0;
        let [min, max] = self.bounds;
        let mut bytes = vec![0; PAGE_POINTS * 12];
        for &index in &self.candidates {
            let Some(page) = self.snapshot.pages.get(index) else { continue };
            if page.count == 0 || (0..3).any(|axis| {
                f64::from(page.high[axis]) < min[axis] || f64::from(page.low[axis]) > max[axis]
            }) {
                continue;
            }
            let inside = (0..3).all(|axis| {
                min[axis] <= f64::from(page.low[axis]) && f64::from(page.high[axis]) <= max[axis]
            });
            if inside {
                total += page.count;
                indexed.push(RegionPage { index, end: total, matches: None });
                continue;
            }
            let bytes = &mut bytes[..page.length * 12];
            self.snapshot.file.read_exact_at(bytes, (index * PAGE_POINTS * 12) as u64)
                .map_err(|error| error.to_string())?;
            let mut matches = [0; PAGE_POINTS / 64];
            let mut count = 0;
            for (word_index, visible) in page.visible.iter().copied().enumerate() {
                let mut remaining = visible;
                while remaining != 0 {
                    let bit = remaining.trailing_zeros() as usize;
                    remaining &= remaining - 1;
                    let start = (word_index * 64 + bit) * 12;
                    let point = decode_point(&bytes[start..start+12]).map(f64::from);
                    if (0..3).all(|axis| min[axis] <= point[axis] && point[axis] <= max[axis]) {
                        count += 1;
                        matches[word_index] |= 1 << bit;
                    }
                }
            }
            if count != 0 {
                total += count;
                indexed.push(RegionPage { index, end: total,
                    matches: (count != page.count).then(|| Box::new(matches)) });
            }
        }
        Ok(indexed)
    }

    /// 按原始归档顺序交付盒内坐标。之后的页直接定位，只读取相交的归档页。
    pub(crate) fn read(&self, offset: u64, count: u32) -> Result<(u64, Vec<u8>), String> {
        if count == 0 {
            return Err("完整点云分块位置或大小非法".into());
        }
        if !self.intersecting {
            return Ok((0, Vec::new()));
        }
        let pages = {
            let mut cache = self.pages.lock();
            if let Some(pages) = cache.as_ref() {
                Arc::clone(pages)
            } else {
                let index: Arc<[RegionPage]> = self.build_index()?.into();
                *cache = Some(Arc::clone(&index));
                index
            }
        };
        let total = pages.last().map_or(0, |page| page.end);
        if offset > total {
            return Err("完整点云分块位置或大小非法".into());
        }
        let stop = total.min(offset + u64::from(count.min(CHUNK_POINTS)));
        let first = pages.partition_point(|page| page.end <= offset);
        let mut position = if first == 0 { 0 } else { pages[first - 1].end };
        let mut output = Vec::with_capacity(((stop - offset) * 12) as usize);
        let mut bytes = vec![0; PAGE_POINTS * 12];
        for selected in &pages[first..] {
            if position >= stop {
                break;
            }
            let page = self.snapshot.pages.get(selected.index).unwrap();
            let bytes = &mut bytes[..page.length * 12];
            self.snapshot.file.read_exact_at(bytes, (selected.index * PAGE_POINTS * 12) as u64)
                .map_err(|error| error.to_string())?;
            let matches = selected.matches.as_deref().unwrap_or(&page.visible);
            for (word_index, word) in matches.iter().copied().enumerate() {
                let mut remaining = word;
                while remaining != 0 {
                    let bit = remaining.trailing_zeros() as usize;
                    remaining &= remaining - 1;
                    if (offset..stop).contains(&position) {
                        let start = (word_index * 64 + bit) * 12;
                        output.extend_from_slice(&bytes[start..start+12]);
                    }
                    position += 1;
                }
            }
        }
        Ok((total, output))
    }
}

impl DenseSnapshot {
    /// 只返回已安装旧前缀中消失的区间，保留全部幸存点的顺序和坐标。
    pub fn removed_prefix_ranges(&self, old: &Self, offset: u64) -> Result<Vec<u64>, String> {
        if !Arc::ptr_eq(&self.file, &old.file)
            || self.session_id != old.session_id
            || offset > old.point_count
        {
            return Err("DENSE_CLOUD_SOURCE_CHANGED".into());
        }
        let mut ranges: Vec<u64> = Vec::new();
        let mut logical = 0_u64;
        for (index, page) in old.pages.iter().enumerate() {
            if logical >= offset {
                break;
            }
            let current = self.pages.get(index).ok_or("DENSE_CLOUD_SOURCE_CHANGED")?;
            if Arc::ptr_eq(page, current) {
                logical += page.count.min(offset - logical);
                continue;
            }
            for (word_index, &bits) in page.visible.iter().enumerate() {
                let mut bits = bits;
                while bits != 0 && logical < offset {
                    let bit = bits.trailing_zeros();
                    if current.visible[word_index] & (1_u64 << bit) == 0 {
                        let n = ranges.len();
                        if n >= 2 && ranges[n - 2] + ranges[n - 1] == logical {
                            ranges[n - 1] += 1;
                        } else {
                            // 差异过大时显式重新领取，避免无界响应。
                            if n >= 8192 {
                                return Err("DENSE_CLOUD_SOURCE_CHANGED".into());
                            }
                            ranges.extend_from_slice(&[logical, 1]);
                        }
                    }
                    logical += 1;
                    bits &= bits - 1;
                }
            }
        }
        if logical != offset {
            return Err("DENSE_CLOUD_SOURCE_CHANGED".into());
        }
        Ok(ranges)
    }

    pub fn read(&self, offset: u64, count: u32) -> Result<Vec<u8>, String> {
        if count == 0 || offset > self.point_count {
            return Err("完整点云分块位置或大小非法".into());
        }
        let count = (self.point_count - offset).min(u64::from(count.min(CHUNK_POINTS))) as usize;
        let mut output = Vec::with_capacity(count * 12);
        if count == 0 {
            return Ok(output);
        }
        let (start, mut skip) = self
            .pages
            .locate(offset)
            .ok_or("完整点云可见性索引与点数不符")?;
        for index in start..self.pages.len() {
            let page = &self.pages[index];
            if page.count == 0 {
                continue;
            }
            let mut bytes = vec![0; page.length * 12];
            self.file
                .read_exact_at(&mut bytes, (index * PAGE_POINTS * 12) as u64)
                .map_err(|e| e.to_string())?;
            for (local, point) in bytes.chunks_exact(12).enumerate() {
                if page.visible[local / 64] & (1 << (local % 64)) == 0 {
                    continue;
                }
                if skip > 0 {
                    skip -= 1;
                    continue;
                }
                output.extend_from_slice(point);
                if output.len() == count * 12 {
                    return Ok(output);
                }
            }
        }
        Err("完整点云可见性索引与点数不符".into())
    }

    pub fn metadata(&self, frame_id: &str) -> Metadata {
        Metadata {
            version: 1,
            session_id: self.session_id.clone(),
            session_generation: 1,
            cloud_revision: self.revision,
            source_timestamp_ns: self.source_timestamp_ns,
            frame_id: frame_id.to_owned(),
            point_count: self.point_count,
            bounds_min: self.bounds_min,
            bounds_max: self.bounds_max,
        }
    }

    pub fn archive(&self, frame_id: &str) -> Result<(File, u64), String> {
        let header = serde_json::to_vec(&self.metadata(frame_id)).map_err(|e| e.to_string())?;
        if header.len() > MAX_HEADER_BYTES {
            return Err("完整点云资产元数据过大".into());
        }
        let mut file = temporary_file()?;
        file.write_all(MAGIC)
            .and_then(|_| file.write_all(&(header.len() as u32).to_le_bytes()))
            .and_then(|_| file.write_all(&header))
            .map_err(|e| e.to_string())?;
        let mut offset = 0;
        while offset < self.point_count {
            let data = self.read(offset, CHUNK_POINTS)?;
            offset += data.len() as u64 / 12;
            file.write_all(&data).map_err(|e| e.to_string())?;
        }
        let size = file.stream_position().map_err(|e| e.to_string())?;
        let expected = (12 + header.len() as u64)
            .checked_add(
                self.point_count
                    .checked_mul(12)
                    .ok_or("完整点云归档大小溢出")?,
            )
            .ok_or("完整点云归档大小溢出")?;
        if size != expected
            || size > MAX_ARCHIVE_BYTES
            || file.metadata().map_err(|e| e.to_string())?.len() != size
        {
            return Err("完整点云归档大小不符或超过预算".into());
        }
        file.seek(SeekFrom::Start(0)).map_err(|e| e.to_string())?;
        Ok((file, size))
    }
}

/// Explicit legacy-only adapter; new archive creation returns owned bytes and size.

pub(crate) fn read_metadata(file: &mut File) -> Result<(Metadata, u64), String> {
    file.seek(SeekFrom::Start(0)).map_err(|e| e.to_string())?;
    let size = file.metadata().map_err(|e| e.to_string())?.len();
    if !(24..=MAX_ARCHIVE_BYTES).contains(&size) {
        return Err("完整点云资产大小非法".into());
    }
    let mut prefix = [0; 12];
    file.read_exact(&mut prefix).map_err(|e| e.to_string())?;
    if &prefix[..8] != MAGIC {
        return Err("完整点云资产格式未知".into());
    }
    let length = u32::from_le_bytes(prefix[8..12].try_into().unwrap()) as usize;
    if length == 0 || length > MAX_HEADER_BYTES {
        return Err("完整点云资产头长度非法".into());
    }
    let mut header = vec![0; length];
    file.read_exact(&mut header).map_err(|e| e.to_string())?;
    let metadata: Metadata = serde_json::from_slice(&header).map_err(|e| e.to_string())?;
    let offset = 12 + length as u64;
    if offset > size {
        return Err("完整点云资产头截断".into());
    }
    if metadata.version != 1
        || metadata.point_count == 0
        || metadata.point_count > (size - offset) / 12
        || size - offset != metadata.point_count * 12
        || metadata.session_generation == 0
        || metadata.cloud_revision == 0
        || metadata.source_timestamp_ns == 0
        || metadata.session_id.trim().is_empty()
        || metadata.session_id.len() > 1024
        || metadata.frame_id.trim().is_empty()
        || metadata.frame_id.len() > 1024
        || (0..3).any(|i| {
            !metadata.bounds_min[i].is_finite()
                || !metadata.bounds_max[i].is_finite()
                || metadata.bounds_min[i] > metadata.bounds_max[i]
        })
    {
        return Err("完整点云资产身份、点数或边界非法".into());
    }
    Ok((metadata, offset))
}

pub(crate) fn validate_archive(file: &mut File) -> Result<(), String> {
    let (metadata, offset) = read_metadata(file)?;
    let mut remaining = metadata.point_count;
    let (mut low, mut high) = ([f32::INFINITY; 3], [f32::NEG_INFINITY; 3]);
    file.seek(SeekFrom::Start(offset))
        .map_err(|e| e.to_string())?;
    while remaining > 0 {
        let count = remaining.min(CHUNK_POINTS as u64) as usize;
        let mut bytes = vec![0; count * 12];
        file.read_exact(&mut bytes).map_err(|e| e.to_string())?;
        for (index, bytes) in bytes.chunks_exact(4).enumerate() {
            let value = f32::from_le_bytes(bytes.try_into().unwrap());
            if !value.is_finite() {
                return Err("完整点云资产包含无效坐标".into());
            }
            low[index % 3] = low[index % 3].min(value);
            high[index % 3] = high[index % 3].max(value);
        }
        remaining -= count as u64;
    }
    if low != metadata.bounds_min || high != metadata.bounds_max {
        return Err("完整点云资产边界与数据不符".into());
    }
    Ok(())
}

impl DenseCloudReaders {
    /// 删除期间允许读者完成已经领取的不可变版本；读到尾部后再切换最新版本。
    pub fn pin_read(
        &self,
        latest: DenseSnapshot,
        expected_epoch: &str,
        offset: u64,
    ) -> Result<DenseSnapshot, String> {
        let mut readers = self.0.lock();
        readers.retain(|(at, _)| at.elapsed() < READER_AGE);
        let snapshot = if expected_epoch.is_empty() || expected_epoch == latest.epoch {
            latest
        } else {
            readers
                .iter()
                .find(|(_, snapshot)| {
                    snapshot.epoch == expected_epoch && offset < snapshot.point_count
                })
                .map(|(_, snapshot)| snapshot.clone())
                .ok_or("DENSE_CLOUD_SOURCE_CHANGED")?
        };
        readers.retain(|(_, old)| old.epoch != snapshot.epoch);
        readers.push_back((std::time::Instant::now(), snapshot.clone()));
        while readers.len() > READER_LIMIT {
            readers.pop_front();
        }
        Ok(snapshot)
    }

    /// 捕获删除前缀的基准和最新快照；差异计算在拥有方锁外执行。
    pub fn pin_update(
        &self,
        latest: DenseSnapshot,
        epoch: &str,
        offset: u64,
    ) -> Result<(DenseSnapshot, Option<DenseSnapshot>), String> {
        let mut readers = self.0.lock();
        readers.retain(|(at, _)| at.elapsed() < READER_AGE);
        let base = if !epoch.is_empty() && epoch != latest.epoch {
            Some(
                readers
                    .iter()
                    .find(|(_, old)| old.epoch == epoch && offset <= old.point_count)
                    .map(|(_, old)| old.clone())
                    .ok_or("DENSE_CLOUD_SOURCE_CHANGED")?,
            )
        } else {
            None
        };
        readers.retain(|(_, old)| old.epoch != latest.epoch);
        readers.push_back((std::time::Instant::now(), latest.clone()));
        while readers.len() > READER_LIMIT {
            readers.pop_front();
        }
        Ok((latest, base))
    }

    #[cfg(test)]
    pub fn read_epoch_available(&self, latest_epoch: &str, epoch: &str) -> bool {
        latest_epoch == epoch
            || self.0.lock().iter().any(|(at, snapshot)| {
                at.elapsed() < READER_AGE && snapshot.epoch == epoch
            })
    }
}

#[cfg(test)]
#[path = "dense_cloud_tests.rs"]
mod tests;
