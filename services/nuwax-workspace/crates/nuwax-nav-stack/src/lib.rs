// Copyright 2026 Nuwax.
// SPDX-License-Identifier: GPL-2.0-or-later

//! 固定三维与二维导航组合；规划、控制算法由各自的上游库提供。
#![deny(unsafe_code)]
#![warn(missing_docs)]

pub mod bin_support;
pub mod error;
pub mod production_pipeline;
mod topics;
mod task;
#[cfg(feature = "lcm-runtime")]
mod lcm_dataflow;
#[cfg(feature = "lcm-runtime")]
mod map_pose;
#[cfg(all(feature = "mls", feature = "simple-2d"))]
mod runtime_owners;
#[cfg(feature = "mls")]
pub mod surface_config;
#[cfg(feature = "mls")]
pub mod surface_map;
#[cfg(feature = "mls")]
pub mod surface_oriented;
#[cfg(feature = "mls")]
mod surface_chunks;

pub use error::{NavStackError, NavStackResult};
pub use production_pipeline::ProductionPipeline;

#[cfg(feature = "mls")]
pub use surface_oriented::place_surface_start;

/// 二维导航与只读路线查询使用相同的栅格占据阈值。
#[cfg(feature = "simple-2d")]
pub fn simple_occupancy_cell(value: i8) -> nuwax_nav_types_messages::OccupancyCell {
    use nuwax_nav_types_messages::OccupancyCell;
    match value {
        50.. => OccupancyCell::Occupied,
        ..0 => OccupancyCell::Unknown,
        _ => OccupancyCell::Free,
    }
}

/// 捕获生产二维全局规划的机体轮廓与运动约束。
#[cfg(feature = "simple-2d")]
pub fn simple_planner_config() -> NavStackResult<nuwax_nav_simple_planner::SimplePlannerConfig> {
    let robot_geometry = Some(
        nuwax_config::derived()
            .map_err(NavStackError::InvalidConfig)?
            .robot_geometry_json
            .clone(),
    )
    .filter(|value| !value.trim().is_empty())
    .map(|value| nuwax_nav_types_messages::RobotGeometry::from_runtime_json(&value))
    .transpose()
    .map_err(NavStackError::InvalidConfig)?;
    let motion_limits = nuwax_nav_types_messages::NavigationCapabilities::from_runtime()
        .map_err(NavStackError::InvalidConfig)?
        .map(|profile| {
            let mut limits = profile.motion;
            let navigation = nuwax_nav_runtime::surface_follower::forward_navigation_kinematics(
                limits.kinematics(),
            );
            limits.model = navigation.model;
            limits.max_reverse_mps = navigation.max_reverse_mps;
            limits.max_lateral_mps = navigation.max_lateral_mps;
            limits
        });
    Ok(nuwax_nav_simple_planner::SimplePlannerConfig {
        robot_geometry, motion_limits, ..Default::default()
    })
}

/// 程序版本。
pub const VERSION: &str = env!("CARGO_PKG_VERSION");
/// 程序名称。
pub const CRATE_NAME: &str = env!("CARGO_PKG_NAME");

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn version_metadata_is_set() {
        assert!(VERSION.starts_with(|c: char| c.is_ascii_digit()));
        assert!(CRATE_NAME.starts_with("nuwax-"));
    }
}

#[cfg(test)]
pub(crate) fn static_map_follower(config:nuwax_nav_runtime::SurfaceFollowerConfig)->Result<nuwax_nav_runtime::SurfaceFollower,nuwax_nav_runtime::RuntimeError>{
    nuwax_nav_runtime::SurfaceFollower::with_map_initializer(config,Some(|map,obstacles,ground,boundary,forbidden,body|{
        map.seed_occupied(&obstacles.iter().chain(ground).copied().collect::<Vec<_>>(),body);
        map.update_surface(&[],&[],boundary,forbidden)
    }))
}

#[cfg(test)]
mod scan_numerical_fixture;
