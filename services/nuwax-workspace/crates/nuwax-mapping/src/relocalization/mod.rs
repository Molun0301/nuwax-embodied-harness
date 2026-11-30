//! 三维点云重定位与局部配准。

mod features;
mod global_search;
pub(crate) mod nearest;
pub mod relocalize;

pub use features::{estimate_normals, voxel_downsample};
pub use nearest::NearestPointIndex;
pub use relocalize::{
    filter_upright, gravity_tilt_deg, is_upright, local_registration, multiscale_icp,
    relocation_near_seed, relocation_pipeline_cached, score_relocalization, wall_subset_mask,
    IcpConfig, IcpResult, IcpSolver, RelocalizationConfig, RelocalizationResult,
    RelocalizationScore, SourceCloud, TargetCache, GRAVITY_TILT_MAX_DEG, WALL_NORMAL_Z_MAX,
};
