//! 重力对齐的全局重定位与局部配准。

use super::{
    global_search::{GlobalTarget, SeedRegion},
    nearest::NearestPointIndex,
};
use nalgebra::{
    Isometry3, Matrix3, Point3, SMatrix, SVector, Translation3, UnitQuaternion, Vector3,
};

use super::features::{estimate_normals, voxel_downsample};
use rayon::prelude::*;

/// ICP 配置
#[derive(Debug, Clone, Copy)]
pub struct IcpConfig {
    /// 最大迭代次数
    pub max_iterations: usize,
    /// 收敛阈值（mean squared error）
    pub mse_tolerance: f64,
    /// 最大对应距离（m）—— 超过此值的对应视为 outlier 丢弃
    pub max_correspondence_distance: f64,
}

impl Default for IcpConfig {
    fn default() -> Self {
        Self {
            max_iterations: 50,
            mse_tolerance: 1e-6,
            max_correspondence_distance: 1.0,
        }
    }
}

/// ICP 结果
#[derive(Debug, Clone, Copy)]
pub struct IcpResult {
    /// 最终变换（source → target）
    pub transformation: Isometry3<f64>,
    /// 最终 MSE
    pub mse: f64,
    /// 实际迭代次数
    pub iterations: usize,
    /// 是否收敛
    pub converged: bool,
}

/// ICP 求解器
pub struct IcpSolver {
    config: IcpConfig,
}

impl IcpSolver {
    /// 构造
    #[must_use]
    pub fn new(config: IcpConfig) -> Self {
        Self { config }
    }

    /// 运行 ICP
    ///
    /// `source` 与 `target` 是两组 3D 点；返回 source → target 的刚体变换。
    #[must_use]
    pub fn align(&self, source: &[Point3<f64>], target: &[Point3<f64>]) -> IcpResult {
        if source.is_empty()
            || target.is_empty()
            || source
                .iter()
                .chain(target)
                .any(|p| p.coords.iter().any(|v| !v.is_finite()))
        {
            return IcpResult {
                transformation: Isometry3::identity(),
                mse: f64::INFINITY,
                iterations: 0,
                converged: false,
            };
        }

        self.align_indexed(source, target, &NearestPointIndex::new(target))
    }

    /// 使用调用方已构建的目标索引运行配准。
    pub fn align_indexed(
        &self,
        source: &[Point3<f64>],
        target: &[Point3<f64>],
        tree: &NearestPointIndex,
    ) -> IcpResult {
        let mut current = Isometry3::identity();
        let mut prev_mse = f64::INFINITY;

        for iter in 0..self.config.max_iterations {
            // 阶段 1：变换 source → current
            let transformed: Vec<Point3<f64>> = source.iter().map(|p| current * p).collect();

            // 阶段 2：最近邻 + 过滤 outlier
            let max_corr_sq = self.config.max_correspondence_distance.powi(2);
            let mut correspondences: Vec<(Point3<f64>, Point3<f64>)> = Vec::new();
            for sp in &transformed {
                if let Some((index, distance_squared)) = tree.nearest(sp) {
                    if distance_squared <= max_corr_sq {
                        correspondences.push((*sp, target[index]));
                    }
                }
            }

            if correspondences.len() < 3 {
                return IcpResult {
                    transformation: current,
                    mse: prev_mse,
                    iterations: iter,
                    converged: false,
                };
            }

            // 阶段 3：SVD best-fit
            let delta = Self::compute_best_fit(&correspondences);
            // ICP 标准更新：sp = current * source，delta * sp ≈ target，
            // 所以新的 total = delta * current（组合变换），即 current := delta * current
            current = delta * current;

            // 阶段 4：计算 MSE
            let mut sum_sq = 0.0;
            for (sp, tp) in &correspondences {
                let mapped = delta * sp;
                let diff = tp - mapped;
                sum_sq += diff.norm_squared();
            }
            let mse = sum_sq / correspondences.len() as f64;

            if (prev_mse - mse).abs() < self.config.mse_tolerance {
                return IcpResult {
                    transformation: current,
                    mse,
                    iterations: iter + 1,
                    converged: true,
                };
            }
            prev_mse = mse;
        }

        IcpResult {
            transformation: current,
            mse: prev_mse,
            iterations: self.config.max_iterations,
            converged: false,
        }
    }

    /// SVD best-fit 变换：返回把 src 对应点集映射到 dst 对应点集的刚体变换
    fn compute_best_fit(correspondences: &[(Point3<f64>, Point3<f64>)]) -> Isometry3<f64> {
        let n = correspondences.len() as f64;

        // 计算质心
        let mut src_mean = Vector3::zeros();
        let mut dst_mean = Vector3::zeros();
        for (s, d) in correspondences {
            src_mean += s.coords;
            dst_mean += d.coords;
        }
        src_mean /= n;
        dst_mean /= n;

        // 中心化 + 协方差矩阵
        let mut h = Matrix3::zeros();
        for (s, d) in correspondences {
            let s_c = s.coords - src_mean;
            let d_c = d.coords - dst_mean;
            h += s_c * d_c.transpose();
        }

        // SVD
        let svd = nalgebra::linalg::SVD::new(h, true, true);
        let u = svd.u.unwrap_or(Matrix3::identity());
        let v_t = svd.v_t.unwrap_or(Matrix3::identity());

        // 计算 det(V * U^T) 防止反射
        let det = (v_t.transpose() * u.transpose()).determinant();
        let mut d = Matrix3::identity();
        if det < 0.0 {
            d[(2, 2)] = -1.0;
        }
        let r = v_t.transpose() * d * u.transpose();

        let rotation = UnitQuaternion::from_matrix(&r);
        let translation = dst_mean - rotation * src_mean;

        Isometry3::from_parts(Translation3::from(translation), rotation)
    }
}

impl Default for IcpSolver {
    fn default() -> Self {
        Self::new(IcpConfig::default())
    }
}

// Gravity and wall-selection helpers retained from the original pipeline.

/// gravity 倾斜阈值（度）
///
/// 对齐 dimos `GRAVITY_TILT_MAX_DEG = 10.0`：
/// 候选变换的 z 轴与世界 z-up 夹角超过此值视为异常候选（典型：z-degenerate
/// floor/floor-only 对齐），应被丢弃。
pub const GRAVITY_TILT_MAX_DEG: f64 = 10.0;

/// 墙子集法线 z 分量阈值
///
/// 对齐 dimos `wall_subset` 的 `mask = |nrm[:, 2]| < 0.7`：
/// 法线接近水平的点（即墙面）被保留，法线接近垂直的点（地板/天花板）被过滤。
pub const WALL_NORMAL_Z_MAX: f64 = 0.7;

// Go2 办公室录制针对零错误接受选出的冲突比例。
const CONFLICT_RATIO_MAX: f64 = 15.0 / 323.0;
const GLOBAL_CONFLICT_MAX: f64 = 0.002;
const SEED_CONFLICT_MAX: f64 = 0.0025;
const NEAR_WALL_RANGE_M: f64 = 2.0;
const GLOBAL_VOXEL_M: f64 = 0.2;

/// 计算变换相对 world z-up 的倾斜角（度）。
///
/// 返回 `Isometry3::rotation` 的局部 z 轴与 `[0, 0, 1]` 之间的夹角。
/// identity 旋转 → 0°；90° roll/pitch → 90°。
pub fn gravity_tilt_deg(transform: &Isometry3<f64>) -> f64 {
    let z_local = transform.rotation * Vector3::z();
    let cos = z_local.z.clamp(-1.0, 1.0);
    cos.acos().to_degrees()
}

/// 检查变换是否"重力合宜"（z 轴不超过阈值倾斜）。
pub fn is_upright(transform: &Isometry3<f64>, max_tilt_deg: f64) -> bool {
    gravity_tilt_deg(transform) <= max_tilt_deg
}

/// 在一组候选变换中过滤掉重力不合宜的；全不合宜时回退到原集合
/// （与 dimos `pool = upright if upright else candidates` 行为一致）。
pub fn filter_upright(candidates: &[Isometry3<f64>], max_tilt_deg: f64) -> Vec<Isometry3<f64>> {
    let upright: Vec<Isometry3<f64>> = candidates
        .iter()
        .copied()
        .filter(|t| is_upright(t, max_tilt_deg))
        .collect();
    if upright.is_empty() {
        candidates.to_vec()
    } else {
        upright
    }
}

/// 墙子集：根据法线 z 分量过滤（|nrm.z| < 阈值 → 保留）。
///
/// 返回值是与输入等长的 `Vec<bool>`，true 表示该点被保留为墙体候选。
/// 调用方据此过滤 `PointCloud`：
///
/// ```ignore
/// let keep = wall_subset_mask(&normals, WALL_NORMAL_Z_MAX);
/// let walls: Vec<Point3<f64>> = points.iter().zip(keep.iter())
/// .filter_map(|(p, &k)| k.then_some(*p)).collect();
/// ```
pub fn wall_subset_mask(normals: &[Vector3<f64>], threshold: f64) -> Vec<bool> {
    normals.iter().map(|n| n.z.abs() < threshold).collect()
}

/// 先后用两种对应距离做局部配准。
#[must_use]
pub fn multiscale_icp(
    source: &[Point3<f64>],
    target: &[Point3<f64>],
    coarse_distance: f64,
    fine_distance: f64,
) -> IcpResult {
    // 阶段 1：粗尺度（max_corr = coarse_distance）
    let coarse_cfg = IcpConfig {
        max_correspondence_distance: coarse_distance,
        ..IcpConfig::default()
    };
    let target_index = NearestPointIndex::new(target);
    let coarse = IcpSolver::new(coarse_cfg).align_indexed(source, target, &target_index);

    // 阶段 2：用粗变换初始化 + 细尺度（max_corr = fine_distance）
    let fine_cfg = IcpConfig {
        max_correspondence_distance: fine_distance,
        ..IcpConfig::default()
    };
    let transformed: Vec<Point3<f64>> = source.iter().map(|p| coarse.transformation * p).collect();
    let fine = IcpSolver::new(fine_cfg).align_indexed(&transformed, target, &target_index);

    // 合并：total = fine * coarse
    IcpResult {
        transformation: fine.transformation * coarse.transformation,
        mse: fine.mse,
        iterations: coarse.iterations + fine.iterations,
        converged: fine.converged,
    }
}

/// 同一次地图加载期间复用的目标数据。
pub struct TargetCache {
    /// 0.1米目标点。
    pub points: Vec<Point3<f64>>,
    /// 精细层最近邻索引。
    pub index: NearestPointIndex,
    /// 穿透检查用的地图坐标0.1米占据体素：只收正上方和正下方一格也被占据的体素
    /// （墙、柱、立面内部），地面、天花板、桌面这类水平面不收。
    pub occupied: std::collections::HashSet<[i64; 3]>,
    ground: Vec<Point3<f64>>,
    global: std::sync::OnceLock<GlobalTarget>,
}
impl TargetCache {
    /// 每次加载的第一次重定位构建一次。
    pub fn new(target: &[Point3<f64>], config: RelocalizationConfig) -> Self {
        Self::with_ground(target, Vec::new(), config)
    }

    /// 地面点来自地图随精细层保存的多层地面记录。
    pub fn with_ground(
        target: &[Point3<f64>],
        ground: Vec<Point3<f64>>,
        config: RelocalizationConfig,
    ) -> Self {
        let points = voxel_downsample(target, config.fine_voxel_size);
        let index = NearestPointIndex::new(&points);
        let all: std::collections::HashSet<_> = points.iter().map(voxel_key).collect();
        let occupied = all
            .iter()
            .filter(|[x, y, z]| all.contains(&[*x, *y, z - 1]) && all.contains(&[*x, *y, z + 1]))
            .copied()
            .collect();
        Self {
            points,
            index,
            occupied,
            ground,
            global: std::sync::OnceLock::new(),
        }
    }

    fn global(&self) -> &GlobalTarget {
        self.global
            .get_or_init(|| GlobalTarget::new(&self.points, &self.ground, GLOBAL_VOXEL_M))
    }
}

fn voxel_key(point: &Point3<f64>) -> [i64; 3] {
    [point.x, point.y, point.z].map(|v| (v / 0.1).floor() as i64)
}

/// 在里程计坐标中降采样的源点及其所属帧原点。
pub struct SourceCloud {
    /// 源点。
    pub points: Vec<Point3<f64>>,
    /// 与源点一一对应的射线原点。
    pub origins: Vec<Point3<f64>>,
    /// 源点在里程计坐标中的法线。
    pub normals: Vec<Vector3<f64>>,
    walls: Vec<bool>,
}
impl SourceCloud {
    /// 每个0.1米体素保留首个实测点，原点来自该点所属帧。
    pub fn from_rays(rays: impl IntoIterator<Item = (Point3<f64>, Point3<f64>)>) -> Self {
        let mut voxels = std::collections::BTreeMap::new();
        for (point, origin) in rays {
            voxels.entry(voxel_key(&point)).or_insert((point, origin));
        }
        let (points, origins): (Vec<_>, Vec<_>) = voxels.into_values().unzip();
        let normals = estimate_normals(&points, 0.2, 100);
        let walls = wall_subset_mask(&normals, WALL_NORMAL_Z_MAX);
        Self {
            points,
            origins,
            normals,
            walls,
        }
    }
}

/// 局部和全局共用的墙面与自由空间评分。
#[derive(Clone, Copy, Debug)]
pub struct RelocalizationScore {
    /// 墙面源点中0.15米内有目标点的比例。
    pub wall_fitness: f64,
    /// 射线中段穿过地图竖向结构体素且终点无对应的比例。搜索后的候选以近距失配加权。
    pub penetration: f64,
    /// 墙面内点均方根误差。
    pub rmse: f64,
    /// 水平约束度：墙面内点法线在地图坐标的水平分量累加 `Σ n nᵀ`（2×2），较小特征值除以内点数。
    /// 只有一个方向的墙面时接近 0，沿墙方向的位置没有约束。
    pub horizontal_constraint: f64,
}
impl RelocalizationScore {
    /// 按任务规定的四个条件判断结果。
    pub fn accepts(&self, transform: &Isometry3<f64>) -> bool {
        self.accepts_with_conflict_limit(transform, CONFLICT_RATIO_MAX)
    }

    fn accepts_with_conflict_limit(&self, transform: &Isometry3<f64>, limit: f64) -> bool {
        self.wall_fitness >= 0.45
            && self.penetration <= limit
            && is_upright(transform, GRAVITY_TILT_MAX_DEG)
            && self.rmse.is_finite()
    }
    /// 自动得到的结果（非调用方初值）还要求水平约束度不低于 0.05。
    pub fn constrained(&self) -> bool {
        self.horizontal_constraint >= 0.05
    }

    /// 只用于日志，逐项说明原接受条件未通过的原因。
    pub fn rejection_reason(&self, transform: &Isometry3<f64>) -> String {
        self.rejection_reason_with_conflict_limit(transform, CONFLICT_RATIO_MAX)
    }

    fn rejection_reason_with_conflict_limit(
        &self,
        transform: &Isometry3<f64>,
        limit: f64,
    ) -> String {
        let mut reasons = Vec::new();
        if !(self.wall_fitness >= 0.45) {
            reasons.push("墙面适配度未达到0.45".to_owned());
        }
        if !(self.penetration <= limit) {
            reasons.push(format!("射线穿透比例未满足不高于{limit}"));
        }
        if !is_upright(transform, GRAVITY_TILT_MAX_DEG) {
            reasons.push("竖直偏角未满足不大于10度".to_owned());
        }
        if !self.rmse.is_finite() {
            reasons.push("均方根误差非有限值".to_owned());
        }
        reasons.join("、")
    }

    /// 评分与处理结果汇入同一次重定位的日志，不参与接受判断。
    pub fn diagnostic(&self, source: &str, transform: &Isometry3<f64>, decision: &str) -> String {
        format!(
            "来源={source}，墙面适配度={:.6}，射线穿透比例={:.6}，水平约束度={:.6}，竖直偏角={:.6}度，均方根误差={:.6}，{decision}",
            self.wall_fitness, self.penetration, self.horizontal_constraint,
            gravity_tilt_deg(transform), self.rmse,
        )
    }
}

/// 对带所属帧射线原点的降采样源点评分。
pub fn score_relocalization(
    source: &SourceCloud,
    transform: Isometry3<f64>,
    target: &TargetCache,
) -> RelocalizationScore {
    score_alignment(source, transform, target, None)
}

fn score_alignment(
    source: &SourceCloud,
    transform: Isometry3<f64>,
    target: &TargetCache,
    near_wall_prior: Option<f64>,
) -> RelocalizationScore {
    let mut near_walls = 0_usize;
    let mut near_misses = 0_usize;
    let mut walls = 0_usize;
    let mut inliers = 0_usize;
    let mut squared_error = 0.0;
    let mut rays = 0_usize;
    let mut penetrated = 0_usize;
    let (mut xx, mut xy, mut yy) = (0.0, 0.0, 0.0);
    for (((point, origin), wall), normal) in source
        .points
        .iter()
        .zip(&source.origins)
        .zip(&source.walls)
        .zip(&source.normals)
    {
        if !wall {
            continue;
        }
        walls += 1;
        let point = transform * point;
        let normal = transform.rotation * normal;
        let matched = target
            .index
            .nearest(&point)
            .filter(|(_, distance)| *distance <= 0.15_f64.powi(2));
        if let Some((_, distance)) = matched {
            inliers += 1;
            squared_error += distance;
            xx += normal.x * normal.x;
            xy += normal.x * normal.y;
            yy += normal.y * normal.y;
        }
        let origin = transform * origin;
        let direction = point - origin;
        let length = direction.norm();
        if near_wall_prior.is_some() && length < NEAR_WALL_RANGE_M {
            near_walls += 1;
            near_misses += usize::from(matched.is_none());
        }
        let direction = direction / length;
        let endpoint_exclusion = 0.3_f64.max(2.0 * 0.1 / direction.dot(&normal).abs());
        let sample_end = length - endpoint_exclusion;
        // 扣除两端后没有取样点的射线不计入分子和分母。
        if sample_end <= 0.5 {
            continue;
        }
        rays += 1;
        if matched.is_some() {
            continue;
        }
        let mut distance = 0.5;
        while distance < sample_end {
            if target
                .occupied
                .contains(&voxel_key(&(origin + direction * distance)))
            {
                penetrated += 1;
                break;
            }
            distance += 0.1;
        }
    }
    // 2×2 对称矩阵的较小特征值。
    let smaller = (xx + yy) / 2.0 - (((xx - yy) / 2.0).powi(2) + xy * xy).sqrt();
    let penetration = penetrated as f64 / rays.max(1) as f64;
    let penetration = if let Some(prior) = near_wall_prior {
        // 补计一次失配，避免少量近点偶然对上时把全窗冲突清零。
        let near_miss = (near_misses + 1) as f64 / (near_walls as f64 + prior);
        penetration * near_miss
    } else {
        penetration
    };
    RelocalizationScore {
        wall_fitness: inliers as f64 / walls.max(1) as f64,
        penetration,
        rmse: if inliers == 0 {
            f64::INFINITY
        } else {
            (squared_error / inliers as f64).sqrt()
        },
        horizontal_constraint: smaller / inliers.max(1) as f64,
    }
}

/// 只在初值下机器人周围水平30米内做点到平面配准。
pub fn local_registration(
    source: &SourceCloud,
    target: &TargetCache,
    initial: Isometry3<f64>,
    odom: Isometry3<f64>,
) -> Result<IcpResult, String> {
    let position = (initial * odom).translation.vector;
    let local_target: Vec<[f64; 3]> = target
        .points
        .iter()
        .filter(|p| (p.x - position.x).powi(2) + (p.y - position.y).powi(2) <= 30.0_f64.powi(2))
        .map(|p| [p.x, p.y, p.z])
        .collect();
    let seeded: Vec<[f64; 3]> = source
        .points
        .iter()
        .map(|p| {
            let p = initial * p;
            [p.x, p.y, p.z]
        })
        .collect();
    let result = nuwax_gtsam::point_to_plane(&seeded, &local_target, 0.8, 50)?;
    let q = result.transformation.rotation_xyzw;
    let delta = Isometry3::from_parts(
        Translation3::from(result.transformation.translation),
        UnitQuaternion::new_normalize(nalgebra::Quaternion::new(q[3], q[0], q[1], q[2])),
    );
    Ok(IcpResult {
        transformation: delta * initial,
        mse: result.mse,
        iterations: result.iterations as usize,
        converged: result.converged != 0,
    })
}

/// 局部配准和匹配使用的目标精细点间距。
#[derive(Debug, Clone, Copy)]
pub struct RelocalizationConfig {
    /// 目标点云的降采样分辨率。
    pub fine_voxel_size: f64,
}

impl Default for RelocalizationConfig {
    fn default() -> Self {
        Self {
            fine_voxel_size: 0.1,
        }
    }
}

/// 全局匹配结果及候选诊断。
#[derive(Debug, Clone)]
pub struct RelocalizationResult {
    /// 接受的变换；拒绝时返回未收敛的单位变换。
    pub registration: IcpResult,
    /// 最终墙面适配度。
    pub fitness: f64,
    /// 两个不同位置同样符合地图。
    pub ambiguous: bool,
    /// 最好的结果只差水平约束度而未接受。
    pub one_direction: bool,
    /// 本次全局阶段的逐候选评分与处理原因。
    pub attempts: Vec<String>,
}

/// 搜索重力对齐的平面位姿，由源与目标的地面高度确定平移高度。
pub fn relocation_pipeline_cached(
    source: &SourceCloud,
    target: &TargetCache,
    odom: Isometry3<f64>,
    priors: &[Isometry3<f64>],
    confirmed_local: Option<Isometry3<f64>>,
) -> RelocalizationResult {
    search_relocalization(source, target, odom, None, priors, confirmed_local)
}

/// 用同一占据搜索核心在调用方给出的位姿邻域内寻找候选。
pub fn relocation_near_seed(
    source: &SourceCloud,
    target: &TargetCache,
    odom: Isometry3<f64>,
    seed: Isometry3<f64>,
) -> RelocalizationResult {
    let region = SeedRegion {
        position: (seed * odom).translation.vector,
        yaw: seed.rotation.euler_angles().2,
    };
    search_relocalization(source, target, odom, Some(region), &[], None)
}

fn search_relocalization(
    source: &SourceCloud,
    target: &TargetCache,
    odom: Isometry3<f64>,
    region: Option<SeedRegion>,
    priors: &[Isometry3<f64>],
    confirmed_local: Option<Isometry3<f64>>,
) -> RelocalizationResult {
    let body = odom.translation.vector;
    let mut ground: Vec<_> = source
        .points
        .iter()
        .zip(&source.normals)
        .filter(|(point, normal)| {
            normal.z.abs() >= WALL_NORMAL_Z_MAX
                && point.z <= body.z
                && (point.x - body.x).powi(2) + (point.y - body.y).powi(2) <= 1.5_f64.powi(2)
        })
        .map(|(point, _)| point.z)
        .collect();
    ground.sort_unstable_by(f64::total_cmp);
    let walls: Vec<_> = source
        .points
        .iter()
        .zip(&source.walls)
        .filter_map(|(p, &wall)| wall.then_some(*p))
        .collect();
    let candidates = ground.get(ground.len() / 2).map_or_else(Vec::new, |&z| {
        target
            .global()
            .best_positions(&walls, Point3::new(body.x, body.y, z), region, priors)
    });
    finish_global_candidates(
        source,
        target,
        odom,
        &candidates,
        region.is_none(),
        confirmed_local,
    )
}

fn different_positions(a: &Isometry3<f64>, b: &Isometry3<f64>) -> bool {
    (a.translation.vector - b.translation.vector).norm() > 1.0
        || (a.rotation.inverse() * b.rotation).angle().to_degrees() > 20.0
}

fn sort_candidates(candidates: &mut [(Isometry3<f64>, RelocalizationScore, usize)]) {
    candidates.sort_by(|a, b| {
        b.1.wall_fitness
            .total_cmp(&a.1.wall_fitness)
            .then(a.1.penetration.total_cmp(&b.1.penetration))
    });
}

fn refine_seed_alignment(
    source: &SourceCloud,
    target: &TargetCache,
    initial: Isometry3<f64>,
    odom: Isometry3<f64>,
) -> (Isometry3<f64>, usize) {
    let mut transform = initial;
    for iteration in 0..40 {
        let pivot = (transform * odom).translation.vector;
        let mut system = SMatrix::<f64, 6, 6>::zeros();
        let mut rhs = SVector::<f64, 6>::zeros();
        for (point, normal) in source.points.iter().zip(&source.normals) {
            let point = transform * point;
            let Some((index, distance_squared)) = target.index.nearest(&point) else {
                continue;
            };
            if distance_squared > 0.4_f64.powi(2) {
                continue;
            }
            // 远离对应平面的点对解的影响更小，避免变动家具把近处墙面对齐拉偏。
            let weight = (1.0 + distance_squared / 0.1_f64.powi(2)).recip();
            let normal = transform.rotation * normal;
            let axis = (point.coords - pivot).cross(&normal);
            let row = SVector::<f64, 6>::new(normal.x, normal.y, normal.z, axis.x, axis.y, axis.z)
                * weight;
            system += row * row.transpose();
            rhs += row * (normal.dot(&(target.points[index] - point)) * weight);
        }
        let svd = system.svd(true, true);
        let tolerance = f64::EPSILON * 6.0 * svd.singular_values.max();
        let step = svd.solve(&rhs, tolerance).expect("求解加权平面残差");
        let translation = Vector3::new(step[0], step[1], step[2]);
        let axis = Vector3::new(step[3], step[4], step[5]);
        if translation.norm_squared().max(axis.norm_squared()) < 1e-10 {
            return (transform, iteration);
        }
        let rotation = UnitQuaternion::from_scaled_axis(axis);
        let delta = Isometry3::from_parts(
            Translation3::from(pivot + translation - rotation * pivot),
            rotation,
        );
        transform = delta * transform;
    }
    (transform, 40)
}

fn finish_global_candidates(
    source: &SourceCloud,
    target: &TargetCache,
    odom: Isometry3<f64>,
    candidates: &[Isometry3<f64>],
    automatic: bool,
    confirmed_local: Option<Isometry3<f64>>,
) -> RelocalizationResult {
    let origin = if automatic {
        "全局"
    } else {
        "调用方初值"
    };
    let (conflict_limit, near_wall_prior) = if automatic {
        // 无近墙时，联合冲突与整图门槛的比值等于原始冲突与原门槛的比值。
        (
            GLOBAL_CONFLICT_MAX,
            CONFLICT_RATIO_MAX / GLOBAL_CONFLICT_MAX,
        )
    } else {
        (SEED_CONFLICT_MAX, 1.0)
    };
    let registrations: Vec<_> = candidates
        .par_iter()
        .map(|&initial| {
            let registration = local_registration(source, target, initial, odom)?;
            let (transform, iterations) = if automatic {
                (registration.transformation, 0)
            } else {
                refine_seed_alignment(source, target, registration.transformation, odom)
            };
            let score = score_alignment(source, transform, target, Some(near_wall_prior));
            Ok::<_, String>((transform, score, registration.iterations + iterations))
        })
        .collect();
    let mut result = RelocalizationResult {
        registration: IcpResult {
            transformation: Isometry3::identity(),
            mse: f64::INFINITY,
            iterations: 0,
            converged: false,
        },
        fitness: 0.0,
        ambiguous: false,
        one_direction: false,
        attempts: Vec::new(),
    };
    let mut refined = Vec::new();
    for (index, registration) in registrations.into_iter().enumerate() {
        let number = index + 1;
        match registration {
            Ok((transform, score, iterations)) => {
                result.registration.iterations += iterations;
                refined.push((transform, score, number));
            }
            Err(error) => result.attempts.push(format!(
                "来源={origin}第{number}候选（精配准），拒绝：局部配准出错：{error}"
            )),
        }
    }
    sort_candidates(&mut refined);
    let Some(&(transformation, score, _)) = refined.first() else {
        result.attempts.push(if automatic {
            "全局阶段：没有生成可评分候选".into()
        } else {
            "来源=调用方初值，墙面适配度=未计算，射线穿透比例=未计算，水平约束度=未计算，拒绝：初值附近没有生成可评分候选".into()
        });
        return result;
    };
    result.fitness = score.wall_fitness;
    let agrees_with_local = confirmed_local
        .is_some_and(|pose| !different_positions(&(transformation * odom), &(pose * odom)));
    if score.accepts_with_conflict_limit(&transformation, conflict_limit) {
        if automatic && !score.constrained() {
            result.one_direction = true;
        } else if !agrees_with_local
            && refined.get(1).is_some_and(|(second, runner_up, _)| {
                different_positions(&(transformation * odom), &(*second * odom))
                    && runner_up.accepts_with_conflict_limit(second, conflict_limit)
                    && runner_up.wall_fitness >= score.wall_fitness * 0.9
            })
        {
            result.ambiguous = true;
        } else {
            result.registration.transformation = transformation;
            result.registration.converged = true;
            result.registration.mse = score.rmse * score.rmse;
        }
    }
    for (rank, (transform, score, number)) in refined.iter().enumerate() {
        let decision = if rank == 0 && result.registration.converged {
            if agrees_with_local {
                "接受：与最优自动局部结果位置一致".into()
            } else {
                "接受".to_owned()
            }
        } else if !score.accepts_with_conflict_limit(transform, conflict_limit) {
            let reason = score.rejection_reason_with_conflict_limit(transform, conflict_limit);
            format!("拒绝：{reason}")
        } else if rank == 0 && result.one_direction {
            "拒绝：水平约束度未达到0.05".into()
        } else if result.ambiguous {
            "拒绝：两个不同位置同样吻合，存在歧义".into()
        } else {
            "拒绝：评分排序不是首位，仅用于原歧义判断".into()
        };
        result.attempts.push(score.diagnostic(
            &format!("{origin}第{number}候选（精配准）"),
            transform,
            &decision,
        ));
    }
    result
}

#[cfg(test)]
mod tests {
    use super::*;
    use approx::assert_relative_eq;
    use nalgebra::{point, vector};

    #[test]
    fn icp_identity_alignment() {
        // source 与 target 完全相同
        let pts = vec![
            point![0.0, 0.0, 0.0],
            point![1.0, 0.0, 0.0],
            point![0.0, 1.0, 0.0],
        ];
        let solver = IcpSolver::default();
        let res = solver.align(&pts, &pts);
        assert!(res.converged);
        assert!(res.mse < 1e-6);
    }

    #[test]
    fn icp_translation_recovery() {
        let target = vec![
            point![0.0, 0.0, 0.0],
            point![1.0, 0.0, 0.0],
            point![0.0, 1.0, 0.0],
        ];
        // source 平移了 (2, 3, 0)——最大对应距离需 ≥ 3.6 才能保留所有对应点
        let source: Vec<Point3<f64>> = target.iter().map(|p| p + vector![2.0, 3.0, 0.0]).collect();
        let cfg = IcpConfig {
            max_correspondence_distance: 10.0, // 放大以通过初值过滤
            ..IcpConfig::default()
        };
        let solver = IcpSolver::new(cfg);
        let res = solver.align(&source, &target);
        // 估计变换应能把 source 映射回 target：translation ≈ (-2, -3, 0)
        let t = res.transformation.translation;
        assert_relative_eq!(t.x, -2.0, epsilon = 0.1);
        assert_relative_eq!(t.y, -3.0, epsilon = 0.1);
        assert!(res.mse < 0.1);
    }

    #[test]
    fn icp_empty_inputs() {
        let solver = IcpSolver::default();
        let res = solver.align(&[], &[]);
        assert!(!res.converged);
        assert_eq!(res.iterations, 0);
    }

    // ----- H-9 修复新增用例 -----

    /// H-9：identity 旋转的 gravity 倾斜角应为 0°
    #[test]
    fn h9_gravity_tilt_identity_is_zero() {
        let t = Isometry3::identity();
        let tilt = gravity_tilt_deg(&t);
        assert!(tilt.abs() < 1e-9, "identity tilt must be 0, got {tilt}");
    }

    /// H-9:绕 y 轴 90° 的旋转 → tilt = 90°（被丢弃）
    #[test]
    fn h9_gravity_tilt_quarter_turn_y_is_ninety() {
        let q = UnitQuaternion::from_euler_angles(0.0, core::f64::consts::FRAC_PI_2, 0.0);
        let t = Isometry3::from_parts(Translation3::identity(), q);
        let tilt = gravity_tilt_deg(&t);
        assert!(
            (tilt - 90.0).abs() < 1e-6,
            "y-90° rotation tilt must be 90°, got {tilt}"
        );
    }

    /// H-9：filter_upright 应该丢弃倾斜候选；全不合宜时回退
    #[test]
    fn h9_filter_upright_drops_tilted() {
        // 候选：1 identity + 1 倾斜 30°
        let id = Isometry3::identity();
        let tilted = Isometry3::from_parts(
            Translation3::identity(),
            UnitQuaternion::from_euler_angles(0.0, core::f64::consts::FRAC_PI_6, 0.0),
        );
        let candidates = vec![tilted, id];
        let kept = filter_upright(&candidates, GRAVITY_TILT_MAX_DEG);
        assert_eq!(kept.len(), 1, "tilted 30° 候选应被丢弃");

        // 全不合宜：两个都是 30° 倾斜 → 回退
        let all_tilted = vec![tilted, tilted];
        let kept_all = filter_upright(&all_tilted, GRAVITY_TILT_MAX_DEG);
        assert_eq!(kept_all.len(), 2, "all tilted 必须回退到原集合");
    }

    /// H-9：wall_subset_mask |nrm.z| < 0.7 保留水平法线（墙面）
    #[test]
    fn h9_wall_subset_keeps_horizontal_normals() {
        use nalgebra::vector;
        let normals = vec![
            vector![1.0, 0.0, 0.0],  // 墙面 → |n.z|=0 < 0.7 → keep
            vector![0.0, 1.0, 0.0],  // 墙面 → keep
            vector![0.0, 0.0, 1.0],  // 天花板 → |n.z|=1 → drop
            vector![0.0, 0.0, -1.0], // 地板 → |n.z|=1 → drop
            vector![0.6, 0.6, 0.6],  // |z|=0.6 < 0.7 → keep（边角墙面）
            vector![0.5, 0.5, 0.8],  // |z|=0.8 > 0.7 → drop（接近地板）
        ];
        let mask = wall_subset_mask(&normals, WALL_NORMAL_Z_MAX);
        assert_eq!(mask, vec![true, true, false, false, true, false]);
    }

    /// H-9:多尺度 ICP 入口存在性冒烟测试（确认 `IcpSolver::align` 可对多缩放点云调用）
    /// 实装下 multi-scale 是由 caller 在多个 IcpConfig（不同 max_correspondence_distance）
    /// 间串接 align() 实现；本测试仅校验 API + 不同尺度参数都能成功调用。
    #[test]
    fn h9_multiscale_icp_entry_exists() {
        let pts: Vec<Point3<f64>> = (0..10)
            .map(|i| Point3::new(i as f64 * 0.05, 0.0, 0.0))
            .collect();
        // 粗尺度
        let coarse = IcpConfig {
            max_correspondence_distance: 0.3,
            ..IcpConfig::default()
        };
        // 细尺度
        let fine = IcpConfig {
            max_correspondence_distance: 0.05,
            ..IcpConfig::default()
        };
        let _coarse_res = IcpSolver::new(coarse).align(&pts, &pts);
        let _fine_res = IcpSolver::new(fine).align(&pts, &pts);
        // 两个尺度都能跑通：标记 multi-scale ICP 入口可用
    }
    #[test]
    fn adjacent_identical_rooms_are_globally_ambiguous() {
        let points = synthetic_room();
        let source = SourceCloud::from_rays(points.iter().map(|p| (*p, Point3::origin())));
        let a = Isometry3::translation(30.0, 20.0, 0.0);
        let b = Isometry3::translation(42.0, 20.0, 0.0);
        let target: Vec<_> = points.iter().flat_map(|p| [a * p, b * p]).collect();
        let config = RelocalizationConfig::default();
        let ground: Vec<_> = target
            .iter()
            .filter(|point| point.z == -1.0)
            .copied()
            .collect();
        let target = TargetCache::with_ground(&target, ground, config);
        let odom = Isometry3::identity();
        let result = relocation_pipeline_cached(&source, &target, odom, &[], None);
        assert!(
            !result.registration.converged && result.ambiguous,
            "相同房间须报告歧义：{result:?}"
        );
        let result = finish_global_candidates(&source, &target, odom, &[a, b], true, None);
        assert!(result.ambiguous, "两个平移不同的房间须进入歧义出口");
        assert_eq!(result.attempts.len(), 2, "两个精配准都应有记录");
        assert!(result.attempts.iter().all(|entry| {
            entry.contains("精配准") && entry.contains("拒绝：两个不同位置同样吻合，存在歧义")
        }));
        // 两处都符合评分时，只有确认的局部位置与整图第一名重合才能消除歧义。
        let confirmed = [a, b].map(|hint| {
            finish_global_candidates(&source, &target, odom, &[a, b], true, Some(hint))
        });
        assert_eq!(
            confirmed
                .iter()
                .filter(|r| r.registration.converged)
                .count(),
            1
        );
        for (hint, result) in [a, b].into_iter().zip(confirmed) {
            if result.registration.converged {
                assert!(!different_positions(
                    &result.registration.transformation,
                    &hint
                ));
                assert!(result
                    .attempts
                    .iter()
                    .any(|entry| entry.contains("与最优自动局部结果位置一致")));
            } else {
                assert!(result.ambiguous);
            }
        }
        let single = finish_global_candidates(&source, &target, odom, &[a], true, None);
        assert!(single.registration.converged);
        assert_eq!(single.attempts.len(), 1);
        assert!(
            single.attempts[0].contains("全局第1候选（精配准）")
                && single.attempts[0].ends_with("，接受")
        );
        assert!(!different_positions(
            &a,
            &(a * Isometry3::translation(1.0, 0.0, 0.0))
        ));
        assert!(different_positions(
            &a,
            &(a * Isometry3::translation(1.01, 0.0, 0.0))
        ));
        assert!(different_positions(
            &a,
            &(a * Isometry3::from_parts(
                Translation3::identity(),
                UnitQuaternion::from_euler_angles(0.0, 0.0, 21_f64.to_radians())
            ))
        ));
    }

    #[test]
    fn same_floor_and_ceiling_cannot_accept_a_room_with_different_walls() {
        let points = synthetic_room();
        let source = SourceCloud::from_rays(points.iter().map(|p| (*p, Point3::origin())));
        let truth = Isometry3::translation(30.0, 20.0, 0.0);
        let mut target: Vec<_> = points.iter().map(|p| truth * p).collect();
        // 甲房间保留相同地面和天花板，墙面布局扩大，乙房间为实际观测。
        target.extend(
            points
                .iter()
                .filter(|p| p.z == -1.0 || p.z == 1.73)
                .copied(),
        );
        target.extend(
            points
                .iter()
                .filter(|p| p.z != -1.0 && p.z != 1.73)
                .map(|p| Point3::new(p.x * 2.0, p.y * 2.0, p.z)),
        );
        let target = TargetCache::new(&target, RelocalizationConfig::default());
        let wrong = score_relocalization(&source, Isometry3::identity(), &target);
        let correct = score_relocalization(&source, truth, &target);
        assert!(
            wrong.wall_fitness < 0.45,
            "错误房间不能靠水平面通过：{wrong:?}"
        );
        assert!(!wrong.accepts(&Isometry3::identity()));
        assert!(correct.accepts(&truth), "乙房间真值应通过：{correct:?}");
    }

    #[test]
    fn penetration_uses_each_frames_origin_and_excludes_both_ray_ends() {
        let points: Vec<_> = (-12..=12)
            .flat_map(|y| {
                (-12..=12)
                    .map(move |z| Point3::new(3.05, (y as f64 + 0.5) * 0.1, (z as f64 + 0.5) * 0.1))
            })
            .collect();
        let target: Vec<_> = points.iter().map(|p| Point3::new(1.55, p.y, p.z)).collect();
        let target = TargetCache::new(&target, RelocalizationConfig::default());
        let through = SourceCloud::from_rays(points.iter().map(|p| (*p, Point3::origin())));
        let score = score_relocalization(&through, Isometry3::identity(), &target);
        assert_eq!(score.wall_fitness, 0.0);
        assert!(
            score.penetration > 0.9,
            "穿过内墙且终点对不上是冲突：{score:?}"
        );
        let clear = SourceCloud::from_rays(points.iter().map(|p| (*p, Point3::new(2.0, p.y, p.z))));
        let score = score_relocalization(&clear, Isometry3::identity(), &target);
        assert_eq!(score.penetration, 0.0, "帧原点改变后不经过内墙：{score:?}");
        // 占据点只在0.5米起点排除段或0.3米终点排除段内。
        let endpoints: Vec<_> = points
            .iter()
            .flat_map(|p| [Point3::new(0.25, p.y, p.z), Point3::new(2.85, p.y, p.z)])
            .collect();
        let endpoints = TargetCache::new(&endpoints, RelocalizationConfig::default());
        let score = score_relocalization(&through, Isometry3::identity(), &endpoints);
        assert_eq!(score.wall_fitness, 0.0);
        assert_eq!(score.penetration, 0.0, "两端排除段不能计为穿透：{score:?}");
    }

    #[test]
    fn global_alignment_without_nearby_walls_keeps_the_full_scan_evidence() {
        let origin = point![0.05, 0.05, 0.05];
        let mut points = Vec::new();
        let mut normals = Vec::new();
        for i in 0..20 {
            let offset = f64::from(i) * 0.25;
            points.push(point![3.05, 0.05 + offset, 0.05]);
            normals.push(Vector3::x());
            points.push(point![-0.05 - offset, 3.05, 0.05]);
            normals.push(Vector3::y());
        }
        // 两面远墙，首束穿过柱体，另外 39 束均有对应端点。
        let mut map = points[1..].to_vec();
        map.extend([-0.05, 0.05, 0.15].map(|z| point![1.05, 0.05, z]));
        let target = TargetCache::new(&map, RelocalizationConfig::default());
        let source = SourceCloud {
            origins: vec![origin; points.len()],
            walls: vec![true; points.len()],
            points,
            normals,
        };
        let pose = Isometry3::identity();
        let raw = score_relocalization(&source, pose, &target);
        assert_relative_eq!(raw.penetration, 1.0 / 40.0);
        let result = finish_global_candidates(&source, &target, pose, &[pose], true, None);
        assert!(result.registration.converged, "{:?}", result.attempts);
    }

    #[test]
    fn rays_without_samples_do_not_dilute_penetration_at_rotated_pose() {
        let source = SourceCloud {
            points: vec![
                point![0.8, 0.0, 0.0],
                point![2.0, 2.0, 0.0],
                point![2.0, 4.0, 0.0],
            ],
            origins: vec![
                point![0.0, 0.0, 0.0],
                point![0.0, 2.0, 0.0],
                point![0.0, 4.0, 0.0],
            ],
            normals: vec![
                vector![1.0, 0.0, 0.0],
                vector![0.0, 1.0, 0.0],
                vector![1.0, 0.0, 0.0],
            ],
            walls: vec![true; 3],
        };
        // 第一条恰好没有剩余长度，第二条与端点平面平行；只有第三条参评且穿透。
        // 同时旋转点、原点和法线，验证评分使用相同坐标系中的射线方向与法线。
        for yaw in [0.0, core::f64::consts::FRAC_PI_2] {
            let transform = Isometry3::from_parts(
                Translation3::identity(),
                UnitQuaternion::from_euler_angles(0.0, 0.0, yaw),
            );
            let points: Vec<_> = source.points[..2]
                .iter()
                .map(|point| transform * point)
                .collect();
            let mut target = TargetCache::new(&points, RelocalizationConfig::default());
            target.occupied =
                std::collections::HashSet::from([voxel_key(&(transform * point![0.5, 4.0, 0.0]))]);
            let score = score_relocalization(&source, transform, &target);
            assert_eq!(
                score.penetration, 1.0,
                "没有取样点的射线不能稀释分母：{score:?}"
            );
        }
    }

    #[test]
    fn rays_from_floor_height_do_not_penetrate_floor_or_ceiling() {
        let center = |i: i32| (i as f64 + 0.5) * 0.1;
        // 单层地面、单层天花板与一面墙，各点位于0.1米体素中心。
        let mut target = Vec::new();
        for i in 0..30 {
            for j in -15..15 {
                target.push(Point3::new(center(i), center(j), center(0)));
                target.push(Point3::new(center(i), center(j), center(15)));
            }
        }
        let wall: Vec<_> = (-15..15)
            .flat_map(|j| (0..15).map(move |k| Point3::new(center(30), center(j), center(k))))
            .collect();
        target.extend(&wall);
        let target = TargetCache::new(&target, RelocalizationConfig::default());
        // 射线原点在地面高度，射向墙面从最低一层到最高一层的各点。
        let origin = Point3::new(0.0, 0.0, center(0));
        let source = SourceCloud::from_rays(wall.iter().map(|p| (*p, origin)));
        let score = score_relocalization(&source, Isometry3::identity(), &target);
        assert_eq!(
            score.penetration, 0.0,
            "贴地射线不能把地面算作穿透：{score:?}"
        );
        assert!(
            score.accepts(&Isometry3::identity()),
            "正确位姿应通过：{score:?}"
        );
        assert!(!target
            .occupied
            .contains(&voxel_key(&Point3::new(center(10), 0.05, center(0)))));
        assert!(!target
            .occupied
            .contains(&voxel_key(&Point3::new(center(10), 0.05, center(15)))));
        assert!(target
            .occupied
            .contains(&voxel_key(&Point3::new(center(30), 0.05, center(7)))));
    }

    #[test]
    fn source_downsampling_preserves_the_selected_frames_ray_origin() {
        let a = Point3::new(0.01, 0.02, 0.03);
        let b = Point3::new(0.08, 0.07, 0.06);
        let c = Point3::new(0.15, 0.02, 0.03);
        let source = SourceCloud::from_rays([
            (a, Point3::new(1.0, 2.0, 3.0)),
            (b, Point3::new(4.0, 5.0, 6.0)),
            (c, Point3::new(7.0, 8.0, 9.0)),
        ]);
        assert_eq!(source.points, vec![a, c]);
        assert_eq!(
            source.origins,
            vec![Point3::new(1.0, 2.0, 3.0), Point3::new(7.0, 8.0, 9.0)]
        );
    }

    pub(crate) fn synthetic_room() -> Vec<Point3<f64>> {
        let mut points = Vec::new();
        for x in 0..47 {
            for y in 0..32 {
                let (x, y) = (-3.0 + x as f64 * 0.13, -2.0 + y as f64 * 0.13);
                points.extend([Point3::new(x, y, -1.0), Point3::new(x, y, 1.73)]);
            }
        }
        for z in 0..22 {
            let z = -1.0 + z as f64 * 0.13;
            for x in 0..47 {
                let x = -3.0 + x as f64 * 0.13;
                points.extend([Point3::new(x, -2.0, z), Point3::new(x, 2.03, z)]);
            }
            for y in 0..32 {
                let y = -2.0 + y as f64 * 0.13;
                points.extend([Point3::new(-3.0, y, z), Point3::new(2.98, y, z)]);
            }
        }
        points
    }

    #[test]
    fn local_registration_builds_the_global_cache_only_when_first_needed() {
        let points = synthetic_room();
        let config = RelocalizationConfig::default();
        let ground = points
            .iter()
            .filter(|point| point.z == -1.0)
            .copied()
            .collect();
        let source = SourceCloud::from_rays(points.iter().map(|p| (*p, Point3::origin())));
        use super::super::nearest::builds;
        builds::watch(vec![(
            "精细点云".into(),
            voxel_downsample(&points, config.fine_voxel_size),
        )]);
        let target = TargetCache::with_ground(&points, ground, config);
        let odom = Isometry3::identity();
        for _ in 0..2 {
            let local = local_registration(&source, &target, odom, odom).unwrap();
            assert!(score_relocalization(&source, local.transformation, &target)
                .accepts(&local.transformation));
            assert!(target.global.get().is_none());
        }
        let _ = relocation_pipeline_cached(&source, &target, odom, &[], None);
        let first = target.global.get().unwrap();
        let _ = relocation_pipeline_cached(&source, &target, odom, &[], None);
        assert!(std::ptr::eq(first, target.global.get().unwrap()));
        assert_eq!(builds::counts(), vec![("精细点云".into(), 1)]);
        builds::watch(Vec::new());
    }

    #[test]
    fn crossing_a_vertical_layer_is_only_a_conflict_without_a_map_endpoint() {
        let source = SourceCloud {
            points: vec![point![3.05, 0.05, 0.55], point![3.05, 0.45, 0.55]],
            origins: vec![point![0.05, 0.05, 0.55], point![0.05, 0.45, 0.55]],
            normals: vec![vector![1.0, 0.0, 0.0]; 2],
            walls: vec![true; 2],
        };
        let mut points: Vec<_> = [0.05, 0.45]
            .into_iter()
            .flat_map(|y| {
                [0.45, 0.55, 0.65]
                    .into_iter()
                    .map(move |z| point![1.05, y, z])
            })
            .collect();
        points.push(source.points[0]);
        let score = score_relocalization(
            &source,
            Isometry3::identity(),
            &TargetCache::new(&points, Default::default()),
        );
        assert_eq!(score.wall_fitness, 0.5);
        assert_eq!(score.penetration, 0.5, "只有终点对不上的穿墙射线计入冲突");
    }
}
