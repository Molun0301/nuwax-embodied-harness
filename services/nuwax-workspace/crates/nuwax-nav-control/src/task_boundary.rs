//! 二维、三维共用任务边界和当前机体覆盖的比较。
use super::{angle, PlanarPose};
use nuwax_nav_types_messages::Point2;
use std::f64::consts::TAU;

const GEOMETRY_EPSILON: f64 = 1e-9;

/// 用覆盖机体矩形的前后两个圆核对任务边界。
pub struct TaskBoundary<'a> {
    vertices: &'a [[f64; 2]],
    center: Point2,
    offset: f64,
    radius: f64,
}

impl<'a> TaskBoundary<'a> {
    /// 从机器人的统一足迹构造边界覆盖。
    pub fn new(vertices: &'a [[f64; 2]], footprint: &[[f64; 2]]) -> Self {
        let [low, high] = footprint.iter().fold(
            [[f64::INFINITY; 2], [f64::NEG_INFINITY; 2]],
            |mut bounds, p| {
                for axis in 0..2 {
                    bounds[0][axis] = bounds[0][axis].min(p[axis]);
                    bounds[1][axis] = bounds[1][axis].max(p[axis]);
                }
                bounds
            },
        );
        let offset = (high[0] - low[0]) / 4.;
        Self {
            vertices,
            offset,
            center: Point2::new((low[0] + high[0]) / 2., (low[1] + high[1]) / 2.),
            radius: ((high[1] - low[1]) / 2.).hypot(offset),
        }
    }

    fn edges(&self) -> impl Iterator<Item = (Point2, Point2)> + '_ {
        self.vertices
            .iter()
            .zip(self.vertices.iter().cycle().skip(1))
            .map(|(a, b)| (Point2::new(a[0], a[1]), Point2::new(b[0], b[1])))
    }

    fn contains(&self, p: Point2) -> bool {
        let mut inside = self.vertices.is_empty();
        for (a, b) in self.edges() {
            if distance_to_edge(p, a, b) <= GEOMETRY_EPSILON {
                return true;
            }
            if (a.y > p.y) != (b.y > p.y) && p.x < a.x + (p.y - a.y) * (b.x - a.x) / (b.y - a.y) {
                inside = !inside;
            }
        }
        inside
    }

    /// 机体参考点在围栏内或压线。
    pub fn contains_reference(&self, pose: PlanarPose) -> bool {
        self.contains(Point2::new(pose.x, pose.y))
    }

    fn centers(&self, pose: PlanarPose) -> [Point2; 2] {
        let (sin, cos) = pose.yaw.sin_cos();
        [-self.offset, self.offset].map(|offset| {
            let x = self.center.x + offset;
            Point2::new(
                pose.x + cos * x - sin * self.center.y,
                pose.y + sin * x + cos * self.center.y,
            )
        })
    }

    fn penetrations(&self, p: Point2) -> Vec<f64> {
        let distances: Vec<_> = self
            .edges()
            .map(|(a, b)| distance_to_edge(p, a, b))
            .collect();
        let outside = !self.contains(p);
        let nearest = distances.iter().copied().fold(f64::INFINITY, f64::min);
        distances
            .into_iter()
            .map(|d| {
                if outside && d <= nearest + GEOMETRY_EPSILON {
                    self.radius + d
                } else {
                    (self.radius - d).max(0.)
                }
            })
            .collect()
    }

    /// 机体覆盖的各段越界量总和，全部在内为零。
    pub fn penetration(&self, pose: PlanarPose) -> f64 {
        if self.vertices.is_empty() {
            return 0.;
        }
        self.centers(pose)
            .into_iter()
            .flat_map(|p| self.penetrations(p))
            .sum()
    }

    /// 沿运动圆弧检查参考点、原接触和其它边段。制动阶段走同一入口。
    pub fn permits_motion(&self, from: PlanarPose, to: PlanarPose) -> bool {
        if self.vertices.is_empty() {
            return true;
        }
        let yaw = angle(to.yaw - from.yaw);
        let first = Point2::new(from.x, from.y);
        let last = Point2::new(to.x, to.y);
        let rotation_center = (yaw.abs() > GEOMETRY_EPSILON).then(|| {
            let chord = first.lerp(last, 0.5);
            let scale = 0.5 / (yaw / 2.).tan();
            Point2::new(
                chord.x - (last.y - first.y) * scale,
                chord.y + (last.x - first.x) * scale,
            )
        });
        let reference = Segment {
            first,
            last,
            rotation_center,
            yaw,
        };
        if !reference
            .extrema(self)
            .into_iter()
            .all(|p| self.contains(p))
        {
            return false;
        }
        self.centers(from)
            .into_iter()
            .zip(self.centers(to))
            .all(|(first, last)| {
                let baseline = self.penetrations(first);
                let motion = Segment {
                    first,
                    last,
                    rotation_center,
                    yaw,
                };
                motion.extrema(self).into_iter().all(|p| {
                    self.penetrations(p)
                        .into_iter()
                        .zip(&baseline)
                        .all(|(depth, before)| depth <= before + GEOMETRY_EPSILON)
                })
            })
    }
}

fn dot(left: Point2, right: Point2) -> f64 {
    left.x * right.x + left.y * right.y
}

fn difference(left: Point2, right: Point2) -> Point2 {
    Point2::new(left.x - right.x, left.y - right.y)
}

fn distance_to_edge(p: Point2, a: Point2, b: Point2) -> f64 {
    let edge = difference(b, a);
    let length_squared = dot(edge, edge);
    if length_squared == 0. {
        p.distance(a)
    } else {
        p.distance(a.lerp(
            b,
            (dot(difference(p, a), edge) / length_squared).clamp(0., 1.),
        ))
    }
}

struct Segment {
    first: Point2,
    last: Point2,
    rotation_center: Option<Point2>,
    yaw: f64,
}

impl Segment {
    fn extrema(&self, boundary: &TaskBoundary<'_>) -> Vec<Point2> {
        let mut parameters = vec![0., 1.];
        let append = |time: f64, times: &mut Vec<f64>| {
            if time > 0. && time < 1. {
                times.push(time);
            }
        };
        for (a, b) in boundary.edges() {
            let edge = difference(b, a);
            let edge_length = dot(edge, edge).sqrt();
            if edge_length == 0. {
                continue;
            }
            let tangent = Point2::new(edge.x / edge_length, edge.y / edge_length);
            let normal = Point2::new(-tangent.y, tangent.x);
            if let Some(center) = self.rotation_center {
                let spoke = difference(self.first, center);
                let initial = spoke.y.atan2(spoke.x);
                let radius = dot(spoke, spoke).sqrt();
                let mut direction = |angle: f64| {
                    let along = if self.yaw > 0. {
                        (angle - initial).rem_euclid(TAU)
                    } else {
                        (initial - angle).rem_euclid(TAU)
                    };
                    append(along / self.yaw.abs(), &mut parameters);
                };
                let normal_angle = normal.y.atan2(normal.x);
                for endpoint in [a, b] {
                    let vector = difference(endpoint, center);
                    let polar = vector.y.atan2(vector.x);
                    direction(polar);
                    direction(polar + TAU / 2.);
                    // 穿过围栏边或进入端点距离区域时，分开核对两边的区间。
                    for axis in [normal, tangent] {
                        let projection = dot(vector, axis);
                        if projection.abs() < radius {
                            let polar = axis.y.atan2(axis.x);
                            let root = (projection / radius).acos();
                            direction(polar + root);
                            direction(polar - root);
                        }
                    }
                }
                direction(normal_angle);
                direction(normal_angle + TAU / 2.);
            } else {
                let travel = difference(self.last, self.first);
                let travel_squared = dot(travel, travel);
                if travel_squared == 0. {
                    continue;
                }
                for endpoint in [a, b] {
                    let vector = difference(endpoint, self.first);
                    append(dot(vector, travel) / travel_squared, &mut parameters);
                    for axis in [normal, tangent] {
                        let speed = dot(travel, axis);
                        if speed != 0. {
                            append(dot(vector, axis) / speed, &mut parameters);
                        }
                    }
                }
            }
        }
        parameters.sort_by(f64::total_cmp);
        let between: Vec<_> = parameters
            .windows(2)
            .map(|range| (range[0] + range[1]) / 2.)
            .collect();
        parameters.extend(between);
        parameters
            .into_iter()
            .map(|t| {
                if let Some(center) = self.rotation_center {
                    let spoke = difference(self.first, center);
                    let (sin, cos) = (self.yaw * t).sin_cos();
                    Point2::new(
                        center.x + cos * spoke.x - sin * spoke.y,
                        center.y + sin * spoke.x + cos * spoke.y,
                    )
                } else {
                    self.first.lerp(self.last, t)
                }
            })
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    const FOOTPRINT: [[f64; 2]; 4] = [
        [-0.29, -0.165],
        [0.29, -0.165],
        [0.29, 0.165],
        [-0.29, 0.165],
    ];

    #[test]
    fn boundary_can_be_left_inward_but_not_deepened_or_entered_elsewhere() {
        let vertices = [[0., 0.], [3., 0.], [3., 1.], [0., 1.]];
        let boundary = TaskBoundary::new(&vertices, &FOOTPRINT);
        let pose = |x, y| PlanarPose { x, y, yaw: 0. };
        let start = pose(0.32, 0.5);
        assert!(boundary.penetration(start) > 0.);
        assert!(boundary.permits_motion(start, pose(0.34, 0.5)));
        assert!(!boundary.permits_motion(start, pose(0.30, 0.5)));
        assert!(!boundary.permits_motion(start, pose(0.34, 0.15)));
        assert!(!boundary.permits_motion(pose(-0.01, 0.5), pose(0.34, 0.5)));
        assert!(!boundary.permits_motion(pose(0.37, 0.5), start));
    }

    #[test]
    fn a_concave_boundary_rejects_an_arc_that_reenters_between_endpoints() {
        let vertices = [
            [0., 0.],
            [3., 0.],
            [3., 3.],
            [2., 3.],
            [2., 1.3],
            [1., 1.3],
            [1., 3.],
            [0., 3.],
        ];
        let boundary = TaskBoundary::new(&vertices, &FOOTPRINT);
        let left = PlanarPose {
            x: 0.5,
            y: 1.2,
            yaw: 1.0,
        };
        let right = PlanarPose {
            x: 2.5,
            y: 1.2,
            yaw: -1.0,
        };
        assert!(boundary.contains_reference(left));
        assert!(boundary.contains_reference(right));
        assert!(!boundary.permits_motion(left, right));
    }
}
