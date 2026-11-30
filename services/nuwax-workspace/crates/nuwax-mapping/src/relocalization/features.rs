//! 可复用的点云降采样与局部法线估计。

use std::collections::BTreeMap;

use nalgebra::{linalg::SymmetricEigen, Matrix3, Point3, Vector3};

use super::nearest::NearestPointIndex;

/// Deterministically voxel-downsample a cloud by averaging points in each cell.
#[must_use]
pub fn voxel_downsample(points: &[Point3<f64>], voxel_size: f64) -> Vec<Point3<f64>> {
    if !voxel_size.is_finite() || voxel_size <= 0.0 {
        return Vec::new();
    }

    let finite_points: Vec<&Point3<f64>> = points
        .iter()
        .filter(|point| point.coords.iter().all(|value| value.is_finite()))
        .collect();
    if finite_points.is_empty() {
        return Vec::new();
    }
    // Open3D anchors voxel_down_sample at half a voxel below the cloud's
    // minimum bound, rather than at the world origin.
    let minimum_bound = finite_points.iter().fold(
        Vector3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY),
        |minimum, point| minimum.zip_map(&point.coords, f64::min),
    ) - Vector3::repeat(voxel_size * 0.5);

    let mut voxels: BTreeMap<(i64, i64, i64), (Vector3<f64>, usize)> = BTreeMap::new();
    for point in finite_points {
        let key = (
            ((point.x - minimum_bound.x) / voxel_size).floor() as i64,
            ((point.y - minimum_bound.y) / voxel_size).floor() as i64,
            ((point.z - minimum_bound.z) / voxel_size).floor() as i64,
        );
        let entry = voxels.entry(key).or_insert((Vector3::zeros(), 0));
        entry.0 += point.coords;
        entry.1 += 1;
    }

    voxels
        .into_values()
        .map(|(sum, count)| Point3::from(sum / count as f64))
        .collect()
}

/// Estimate one PCA normal per point using a bounded nearest-neighbour search.
#[must_use]
pub fn estimate_normals(
    points: &[Point3<f64>],
    radius: f64,
    max_neighbors: usize,
) -> Vec<Vector3<f64>> {
    if points.len() < 3
        || points
            .iter()
            .any(|point| !point.coords.iter().all(|value| value.is_finite()))
        || !radius.is_finite()
        || radius <= 0.0
        || max_neighbors < 3
    {
        return Vec::new();
    }

    estimate_normals_indexed(points, &point_tree(points), radius, max_neighbors)
}

fn estimate_normals_indexed(
    points: &[Point3<f64>],
    tree: &NearestPointIndex,
    radius: f64,
    max_neighbors: usize,
) -> Vec<Vector3<f64>> {
    let radius_sq = radius * radius;
    let query_count = max_neighbors.min(points.len()).max(3);

    points
        .iter()
        .enumerate()
        .map(|(point_index, point)| {
            let nearest = tree.nearest_n(point, query_count);
            let mut neighbours: Vec<usize> = nearest
                .iter()
                .filter(|neighbour| {
                    neighbour.0 != point_index
                        && points[neighbour.0] != *point
                        && neighbour.1 <= radius_sq
                })
                .map(|neighbour| neighbour.0)
                .collect();
            if neighbours.len() < 2 {
                neighbours = nearest
                    .iter()
                    .filter(|neighbour| neighbour.0 != point_index && points[neighbour.0] != *point)
                    .take(2)
                    .map(|neighbour| neighbour.0)
                    .collect();
            }

            let mut local_points = Vec::with_capacity(neighbours.len() + 1);
            local_points.push(*point);
            local_points.extend(neighbours.into_iter().map(|index| points[index]));
            pca_normal(&local_points)
        })
        .collect()
}

fn point_tree(points: &[Point3<f64>]) -> NearestPointIndex {
    NearestPointIndex::new(points)
}

fn pca_normal(points: &[Point3<f64>]) -> Vector3<f64> {
    if points.len() < 3 {
        return Vector3::z();
    }
    let mean = points
        .iter()
        .fold(Vector3::zeros(), |sum, point| sum + point.coords)
        / points.len() as f64;
    let covariance = points.iter().fold(Matrix3::zeros(), |sum, point| {
        let centered = point.coords - mean;
        sum + centered * centered.transpose()
    }) / points.len() as f64;
    let eigen = SymmetricEigen::new(covariance);
    let smallest = (0..3)
        .min_by(|left, right| eigen.eigenvalues[*left].total_cmp(&eigen.eigenvalues[*right]))
        .unwrap_or(0);
    let mut normal = eigen.eigenvectors.column(smallest).into_owned();
    if normal.norm_squared() <= 1e-18 || !normal.iter().all(|value| value.is_finite()) {
        return Vector3::z();
    }
    normal.normalize_mut();

    let orientation = points[0].coords - mean;
    let orientation_dot = normal.dot(&orientation);
    if orientation_dot < -1e-9 || (orientation_dot.abs() <= 1e-9 && canonical_sign(&normal) < 0.0) {
        normal = -normal;
    }
    normal
}

fn canonical_sign(vector: &Vector3<f64>) -> f64 {
    for component in vector.iter() {
        if component.abs() > 1e-9 {
            return component.signum();
        }
    }
    1.0
}
