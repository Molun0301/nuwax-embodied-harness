//! 在一拍可达窗口中比较恒速圆弧，同一快照完成整批机身查询。
use nuwax_core::logging::CollisionEvidence;
use nuwax_nav_mls_planner::{surface::GroundQueryState, SurfaceSnapshot};
use nuwax_nav_scan_native::{clearance_speed_cap, BodySample, CollisionSnapshot, Config};
use nuwax_nav_types_messages::{Point2, Twist2};

pub(crate) const PREDICTION_SECONDS: f64 = 1.5;
const SAMPLE_SECONDS: f64 = 0.1;
const PREDICTION_STEPS: usize = 15;
const LOOKAHEAD_MIN_M: f64 = 0.6;
const LINEAR_INTERVALS: usize = 4;
const ANGULAR_INTERVALS: usize = 8;
// 得分统一为等效米数，偏航按机身半长折算，净空差额按一米等于一米计。
const CLEARANCE_WEIGHT: f64 = 1.0;
// 同等走向的小速度差用少量代价区分。
const UNUSED_SPEED_WEIGHT_M: f64 = 0.02;

#[derive(Default)]
pub(crate) struct Route {
    points: Vec<[f64; 3]>,
    arc: Vec<f64>,
    pub(crate) headings: Vec<f64>,
    turns: Vec<f64>,
    /// 同一条有向参考上，实际机身已经走到的最早可匹配段。
    pub(super) first_segment: usize,
}

impl Route {
    pub(crate) fn new(points: Vec<[f64; 3]>) -> Self {
        let mut arc = vec![0.; points.len()];
        for (index, pair) in points.windows(2).enumerate() {
            arc[index + 1] = arc[index] + (pair[1][0] - pair[0][0]).hypot(pair[1][1] - pair[0][1]);
        }
        Self { points, arc, ..Self::default() }
    }

    /// 切线路线沿原前视方向跟踪。侧移、倒退和原地旋转携带独立的机身朝向。
    pub(crate) fn with_headings(points: Vec<[f64; 3]>, headings: Vec<f64>) -> Self {
        let mut route = Self::new(points);
        let guided = route.points.windows(2).zip(headings.windows(2)).enumerate().any(|(index, (pair, angles))| {
            let dx = pair[1][0] - pair[0][0];
            let dy = pair[1][1] - pair[0][1];
            let rotation = angle_delta(angles[1], angles[0]).abs();
            if dx == 0. && dy == 0. {
                // 仅最后一个原地转向由原目标末端控制处理。
                index + 2 < headings.len() && rotation > 1e-6
            } else {
                rotation < 1e-6 && angle_delta(angles[1], dy.atan2(dx)).abs() > 1e-6
            }
        });
        if guided {
            route.turns.push(0.);
            let mut total = 0.;
            for angles in headings.windows(2) {
                total += angle_delta(angles[1], angles[0]).abs();
                route.turns.push(total);
            }
            route.headings = headings;
        }
        route
    }

    /// 位姿投影保留原地旋转的进度；偏航误差用机身最远点的弧长衡量。
    fn pose_projection(&self, position: [f64; 3], yaw: f64, radius: f64) -> (usize, f64) {
        let mut minimum = f64::INFINITY;
        let mut closest = (self.first_segment, 0.);
        for (i, pair) in self.points.windows(2).enumerate().skip(self.first_segment) {
            let from = pair[0];
            let delta = [0, 1, 2].map(|axis| pair[1][axis] - from[axis]);
            let turn = angle_delta(self.headings[i + 1], self.headings[i]);
            let norm = squared_distance(pair[0], pair[1]) + (radius * turn).powi(2);
            if norm == 0. { continue; }
            let offset_yaw = turn * 0.5 + angle_delta(yaw, self.headings[i] + turn * 0.5);
            let dot = (0..3).map(|k| (position[k] - from[k]) * delta[k]).sum::<f64>()
                + radius * radius * offset_yaw * turn;
            let fraction = (dot / norm).clamp(0., 1.);
            let projected = [0, 1, 2].map(|k| from[k] + fraction * delta[k]);
            let error = squared_distance(position, projected) + (radius * (offset_yaw - fraction * turn)).powi(2);
            if error < minimum {
                minimum = error;
                closest = (i, fraction);
            }
        }
        closest
    }

    /// 平移和旋转共用连续的前视时间；折线中换格、斜向接正向时不会生成额外停车点。
    fn pose_target(&self, position: [f64; 3], yaw: f64, config: &Config, speed: f64) -> Option<([f64; 3], f64)> {
        if self.headings.is_empty() { return None; }
        let (i, fraction) = self.pose_projection(position, yaw, body_radius(config));
        let turn_scale = speed / config.max_yaw_rate;
        let distance = |n: usize| self.arc[n] + turn_scale * self.turns[n];
        let target = distance(i) + fraction * (distance(i + 1) - distance(i)) + speed * PREDICTION_SECONDS;
        for j in i..self.points.len()-1 {
            let next = distance(j + 1);
            if target >= next { continue; }
            let t = (target - distance(j)) / (next - distance(j));
            let p = [0, 1, 2].map(|k| self.points[j][k] + t * (self.points[j+1][k] - self.points[j][k]));
            return Some((p, self.headings[j] + t * angle_delta(self.headings[j+1], self.headings[j])));
        }
        Some((*self.points.last().unwrap(), *self.headings.last().unwrap()))
    }

    pub(crate) fn remaining_motion(&mut self, position: [f64; 3], yaw: f64, config: &Config) -> f64 {
        if self.headings.is_empty() { return self.length() - self.nearest(position).0; }
        let radius = body_radius(config);
        let (i, fraction) = self.pose_projection(position, yaw, radius);
        // 前视目标和预测候选只读这项进度；只有新实测位姿能推进它。
        self.first_segment = i;
        let distance = |n: usize| self.arc[n] + radius * self.turns[n];
        distance(self.points.len()-1) - distance(i) - fraction * (distance(i+1)-distance(i))
    }

    pub(crate) fn is_empty(&self) -> bool {
        self.points.is_empty()
    }

    pub(crate) fn length(&self) -> f64 {
        *self.arc.last().unwrap()
    }

    pub(crate) fn nearest(&self, position: [f64; 3]) -> (f64, [f64; 3]) {
        let mut best = (self.arc[self.first_segment], self.points[self.first_segment]);
        let mut distance = squared_distance(best.1, position);
        for (index, pair) in self.points.windows(2).enumerate().skip(self.first_segment) {
            let delta = std::array::from_fn::<_, 3, _>(|i| pair[1][i] - pair[0][i]);
            let norm = delta.iter().map(|v| v * v).sum::<f64>();
            if norm == 0. {
                continue;
            }
            let along = (0..3)
                .map(|i| (position[i] - pair[0][i]) * delta[i])
                .sum::<f64>();
            let fraction = (along / norm).clamp(0., 1.);
            let projected = std::array::from_fn(|i| pair[0][i] + fraction * delta[i]);
            let candidate = squared_distance(projected, position);
            if candidate < distance {
                distance = candidate;
                best = (
                    self.arc[index] + fraction * (self.arc[index + 1] - self.arc[index]),
                    projected,
                );
            }
        }
        best
    }

    /// 用实际出发朝向和剩余路线检查有向转接，只有命中实体的段才参与换路。
    pub(crate) fn blocked_transition(
        &self, snapshot: &CollisionSnapshot, config: &Config, position: [f64; 3], yaw: f64,
    ) -> Option<[[f64; 3]; 2]> {
        if self.points.len() < 2 || snapshot.pose_clearance(position, yaw).occupied != 0 {
            // 当前实体重叠由原脱困裁决。这里只拒绝前方路线的转接。
            return None;
        }
        let (arc, _) = self.nearest(position);
        let end = arc + LOOKAHEAD_MIN_M.max(PREDICTION_SECONDS * config.max_velocity);
        let radius = body_radius(config);
        let point_index = if self.headings.is_empty() {
            self.arc.partition_point(|&value| value <= arc).saturating_sub(1)
        } else {
            self.pose_projection(position, yaw, radius).0
        };
        let mut from = position;
        let mut heading = yaw;
        for (index, edge) in self.points.windows(2).enumerate().skip(point_index) {
            if self.arc[index] > end {
                break;
            }
            let to = edge[1];
            let target_yaw = self.headings.get(index + 1).copied()
                .unwrap_or_else(|| (to[1] - from[1]).atan2(to[0] - from[0]));
            let rotation = angle_delta(target_yaw, heading);
            let distance = squared_distance(from, to).sqrt() + radius * rotation.abs();
            let count = (2. * distance / config.resolution).ceil().max(1.) as usize;
            let poses: Vec<_> = (1..=count).map(|step| {
                let t = step as f64 / count as f64;
                [from[0] + t * (to[0] - from[0]), from[1] + t * (to[1] - from[1]),
                    from[2] + t * (to[2] - from[2]), heading + t * rotation]
            }).collect();
            let mut cells = CollisionEvidence::new(position, config.body_to_ground);
            snapshot.check_poses(config, &poses, &mut vec![BodySample::default(); poses.len()], Some(&mut cells), None);
            if cells.has_physical_contact() {
                return Some([edge[0], to]);
            }
            from = to;
            heading = target_yaw;
        }
        None
    }

    fn point_at(&self, distance: f64) -> [f64; 3] {
        let index = self.arc.partition_point(|&v| v <= distance);
        if index == self.arc.len() {
            return *self.points.last().unwrap();
        }
        let before = index - 1;
        let fraction = (distance - self.arc[before]) / (self.arc[index] - self.arc[before]);
        std::array::from_fn(|i| {
            self.points[before][i] + fraction * (self.points[index][i] - self.points[before][i])
        })
    }
}

fn body_radius(config: &Config) -> f64 {
    (config.body_length * 0.5 + config.body_center_x.abs())
        .hypot(config.body_width * 0.5 + config.body_center_y.abs())
}

fn squared_distance(a: [f64; 3], b: [f64; 3]) -> f64 {
    (0..3).map(|i| (a[i] - b[i]).powi(2)).sum()
}

fn angle_delta(to: f64, from: f64) -> f64 {
    let difference = to - from;
    difference.sin().atan2(difference.cos())
}

/// 对称区间包含两端、上一拍能维持的值，以及可达的精确零速。
fn samples(min: f64, max: f64, previous: f64, intervals: usize) -> Vec<f64> {
    let mut out = (0..=intervals)
        .map(|index| min + (max - min) * index as f64 / intervals as f64)
        .collect::<Vec<_>>();
    out.push(previous.clamp(min, max));
    if min <= 0. && max >= 0. {
        out.push(0.);
    }
    out.sort_by(f64::total_cmp);
    out.dedup();
    out
}

fn arc_pose(position: [f64; 3], yaw: f64, linear: Point2, w: f64, time: f64) -> [f64; 4] {
    let half = w * time / 2.;
    let scale = if half == 0. { 1. } else { half.sin() / half };
    let forward = linear.x * time * scale;
    let lateral = linear.y * time * scale;
    let (s, c) = (yaw + half).sin_cos();
    [
        position[0] + forward * c - lateral * s,
        position[1] + forward * s + lateral * c,
        position[2],
        yaw + 2. * half,
    ]
}

pub(crate) struct Selection {
    pub(crate) command: Twist2,
    pub(crate) poses: Vec<[f64; 3]>,
    pub(crate) only_stop: bool,
}

#[derive(Clone, Copy)]
pub(crate) struct PoseGoal<'a> {
    pub(crate) position: [f64; 3],
    pub(crate) yaw: f64,
    pub(crate) position_tolerance_m: f64,
    pub(crate) position_reached: bool,
    pub(crate) approach_surface: Option<&'a SurfaceSnapshot>,
}

fn blocked(sample: &BodySample) -> bool {
    sample.occupied < 0 || sample.worsened != 0
}

struct Candidate {
    remaining_overlap: f64,
    executable_progress: f64,
    route_advance: f64,
    score: f64,
    same_turn: bool,
    index: usize,
    linear: Point2,
    w: f64,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum SelectionMode {
    Follow,
    Departure,
    FreeDeparture,
    Retreat,
}

#[derive(Default)]
pub(crate) struct Sampler {
    poses: Vec<[f64; 4]>,
    samples: Vec<BodySample>,
    refined_poses: Vec<[f64; 4]>,
    refined_samples: Vec<BodySample>,
    terminal: bool,
    pub(crate) supported_terminal: bool,
    pub(crate) yaw_error: Option<f64>,
}

impl Sampler {
    pub(crate) fn select_retreat(
        &mut self,
        snapshot: &CollisionSnapshot,
        config: &Config,
        reference: &Route,
        position: [f64; 3],
        yaw: f64,
        previous: Twist2,
        goal: PoseGoal<'_>,
    ) -> Option<Selection> {
        self.select_mode(snapshot, config, reference, position, yaw, previous, Some(goal), SelectionMode::Retreat)
    }

    pub(crate) fn select_departure(
        &mut self,
        snapshot: &CollisionSnapshot,
        config: &Config,
        reference: &Route,
        position: [f64; 3],
        yaw: f64,
        previous: Twist2,
        pose_goal: Option<PoseGoal<'_>>,
        along_route: bool,
    ) -> Option<Selection> {
        let mode = if along_route { SelectionMode::Departure } else { SelectionMode::FreeDeparture };
        self.select_mode(snapshot, config, reference, position, yaw, previous, pose_goal, mode)
    }

    pub(crate) fn select(
        &mut self,
        snapshot: &CollisionSnapshot,
        config: &Config,
        reference: &Route,
        position: [f64; 3],
        yaw: f64,
        previous: Twist2,
        pose_goal: Option<PoseGoal<'_>>,
    ) -> Option<Selection> {
        self.select_mode(snapshot, config, reference, position, yaw, previous, pose_goal, SelectionMode::Follow)
    }

    fn select_mode(
        &mut self,
        snapshot: &CollisionSnapshot,
        config: &Config,
        reference: &Route,
        position: [f64; 3],
        yaw: f64,
        previous: Twist2,
        pose_goal: Option<PoseGoal<'_>>,
        mode: SelectionMode,
    ) -> Option<Selection> {
        let (arc, nearest) = reference.nearest(position);
        let lookahead = LOOKAHEAD_MIN_M.max(PREDICTION_SECONDS * config.max_velocity);
        self.supported_terminal = false;
        let terminal_surface = pose_goal
            .as_ref()
            .filter(|_| config.max_lateral_velocity > 0.)
            .and_then(|goal| goal.approach_surface);
        self.terminal = pose_goal.as_ref().is_some_and(|goal| {
            let exit = goal.position_tolerance_m + config.body_length / 2.;
            let exit = if terminal_surface.is_some() {
                exit.max(lookahead)
            } else {
                exit
            };
            let near = squared_distance(position, goal.position) <= exit * exit;
            // 全向机体接近停点时可以并行修正位置和朝向。
            let omnidirectional_approach = config.max_lateral_velocity > 0.
                && reference.length() - arc <= exit;
            goal.position_reached
                || near && (self.terminal || omnidirectional_approach)
        });
        let turn_to = pose_goal.filter(|_| self.terminal).map(|goal| goal.yaw);
        let start = [position[0], position[1], position[2], yaw];
        let mut here = [BodySample::default()];
        snapshot.sample_poses(config, &[start], &mut here, None, None);
        let here = here[0];
        let overlap_start = (here.occupied == 1).then_some(&start);
        let speed_cap = clearance_speed_cap(config, here.clearance);
        // 净空限速缩小当拍可及范围，沿参考线先追踪弯角前的近点。
        let target_arc = if self.terminal {
            reference.length()
        } else {
            arc + lookahead * speed_cap / config.max_velocity
        };
        let guide = if !self.terminal && matches!(mode, SelectionMode::Follow | SelectionMode::Departure) {
            reference.pose_target(position, yaw, config, speed_cap)
        } else {
            None
        };
        let target = guide.map_or_else(|| reference.point_at(target_arc), |(point, _)| point);
        let delta = [target[0] - position[0], target[1] - position[1]];
        let heading = turn_to.or(guide.map(|(_, yaw)| yaw)).unwrap_or_else(|| delta[1].atan2(delta[0]));
        self.yaw_error = Some(angle_delta(heading, yaw));
        let linear_step = config.max_acceleration * config.sample_dt;
        let angular_step = config.max_yaw_acceleration * config.sample_dt;
        let min_linear = (previous.linear.x - linear_step).max(-config.max_reverse_velocity);
        let max_linear = (previous.linear.x + linear_step).min(config.max_velocity);
        // 净空下调时先在可达窗边缘减速。
        let min_linear = min_linear.max((-speed_cap).min(max_linear));
        let max_linear = max_linear.min(speed_cap.max(min_linear));
        let min_yaw = (previous.angular_z - angular_step).max(-config.max_yaw_rate);
        let max_yaw = (previous.angular_z + angular_step).min(config.max_yaw_rate);
        // 朝向修正也保留可达的平移动作，碰撞扫掠决定是否能边退边转。
        let mut forward = samples(min_linear, max_linear, previous.linear.x, LINEAR_INTERVALS);
        let (sin, cos) = yaw.sin_cos();
        if guide.is_some() {
            let vx = (delta[0] * cos + delta[1] * sin) / PREDICTION_SECONDS;
            forward.push(vx.clamp(min_linear, max_linear));
        }
        let desired_lateral = (-delta[0] * sin + delta[1] * cos) / PREDICTION_SECONDS;
        let lateral_velocity = if guide.is_some() || self.terminal || here.clearance < config.obstacle_clearance_m {
            config.max_lateral_velocity
        } else {
            0.
        };
        let mut translations = Vec::with_capacity(forward.len() * 2);
        for vx in forward {
            let x_acceleration = vx - previous.linear.x;
            let y_step = (linear_step.powi(2) - x_acceleration.powi(2)).max(0.).sqrt();
            let lateral_cap =
                lateral_velocity.min((speed_cap.powi(2) - vx.powi(2)).max(0.).sqrt());
            let reachable_min = previous.linear.y - y_step;
            let reachable_max = previous.linear.y + y_step;
            let minimum = reachable_min.max(-lateral_cap).min(reachable_max);
            let maximum = reachable_max.min(lateral_cap).max(minimum);
            let zero = 0_f64.clamp(minimum, maximum);
            translations.push(Point2::new(vx, zero));
            let toward_goal = desired_lateral.clamp(minimum, maximum);
            if toward_goal != zero {
                translations.push(Point2::new(vx, toward_goal));
            }
            if here.occupied == 1 {
                for vy in [minimum, maximum] {
                    if vy != zero && vy != toward_goal {
                        translations.push(Point2::new(vx, vy));
                    }
                }
            }
        }
        let mut angular = samples(min_yaw, max_yaw, previous.angular_z, ANGULAR_INTERVALS);
        if guide.is_some() {
            angular.push((angle_delta(heading, yaw) / PREDICTION_SECONDS).clamp(min_yaw, max_yaw));
        }
        // 重规划后的出发候选必须沿路线产生可分辨的平移。
        let distance_to_route = |point: [f64; 3], projection: [f64; 3]| {
            (point[0] - projection[0]).hypot(point[1] - projection[1])
        };
        let departure_progress = if matches!(mode, SelectionMode::Departure | SelectionMode::FreeDeparture) {
            let to_route = distance_to_route(position, nearest);
            let largest_step = translations.iter().map(|v| v.x.hypot(v.y)).fold(0., f64::max);
            let measurable = (largest_step * PREDICTION_SECONDS).min(config.resolution);
            // 接续路线的第一拍只有很短的速度窗，不能要求它独立走完一格。
            // 自由脱困仍保留原可分辨平移要求。
            let measurable = if mode == SelectionMode::Departure { 0. } else { measurable };
            Some((to_route, measurable))
        } else {
            None
        };
        self.poses.clear();
        for &linear in &translations {
            for &w in &angular {
                for step in 1..=PREDICTION_STEPS {
                    let mut pose = arc_pose(position, yaw, linear, w, step as f64 * SAMPLE_SECONDS);
                    if linear.x != 0. || linear.y != 0. {
                        // 三维机体高度随同一条参考路线，保留当拍实测的高度偏移。
                        let (_, projected) = reference.nearest([pose[0], pose[1], pose[2]]);
                        pose[2] += projected[2] - nearest[2];
                    }
                    self.poses.push(pose);
                }
            }
        }
        self.samples.resize(self.poses.len(), BodySample::default());
        snapshot.sample_poses(config, &self.poses, &mut self.samples, None, overlap_start);

        let mut ranked = Vec::new();
        for ((index, samples), (linear, w)) in
            self.samples.chunks_exact(PREDICTION_STEPS).enumerate().zip(
                translations
                    .iter()
                    .flat_map(|&linear| angular.iter().map(move |&w| (linear, w))),
            )
        {
            if samples.iter().any(blocked) {
                continue;
            }
            let endpoint = self.poses[(index + 1) * PREDICTION_STEPS - 1];
            let mut route_advance = 0.;
            if let Some((to_route, measurable)) = departure_progress {
                let end = [endpoint[0], endpoint[1], endpoint[2]];
                let advance = if mode == SelectionMode::Departure {
                    let (end_arc, end_projection) = reference.nearest(end);
                    end_arc - arc + to_route - distance_to_route(end, end_projection)
                } else {
                    // 退出只要求当前位置能安全移动，全局规划负责从这里另选路线。
                    distance_to_route(end, position)
                };
                let turns_into_route = mode == SelectionMode::Departure
                    && linear == Point2::new(0., 0.) && w != 0.
                    && angle_delta(heading, endpoint[3]).abs() < angle_delta(heading, yaw).abs();
                if (advance <= 0. || advance < measurable) && !turns_into_route {
                    continue;
                }
                if mode == SelectionMode::Departure {
                    route_advance = advance.max(0.);
                }
            }
            let clearance = samples
                .iter()
                .map(|sample| sample.clearance)
                .fold(f64::INFINITY, f64::min);
            let speed_fraction =
                linear.x.hypot(linear.y) / config.max_velocity.max(config.max_reverse_velocity);
            let position_error = (endpoint[0] - target[0]).hypot(endpoint[1] - target[1]);
            let yaw_error = angle_delta(heading, endpoint[3]).abs();
            let executable_progress = if mode == SelectionMode::Retreat {
                // 死区内的一拍仍可用于加速，优先选朝参考位姿接近可执行速度的候选。
                let ratio = |gain: f64, minimum: f64| {
                    if minimum > 0. {
                        (gain / (PREDICTION_SECONDS * minimum)).clamp(0., 1.)
                    } else {
                        0.
                    }
                };
                ratio(delta[0].hypot(delta[1]) - position_error, config.min_executable_linear_mps)
                    .max(ratio(angle_delta(heading, yaw).abs() - yaw_error, config.min_executable_angular_rps))
            } else {
                0.
            };
            let score = position_error
                + config.body_length / 2. * yaw_error
                + CLEARANCE_WEIGHT * (config.obstacle_clearance_m - clearance).max(0.)
                + if self.terminal {
                    0.
                } else {
                    UNUSED_SPEED_WEIGHT_M * (1. - speed_fraction)
                };
            ranked.push(Candidate {
                remaining_overlap: samples.last().unwrap().depth,
                executable_progress,
                route_advance,
                score,
                same_turn: w * previous.angular_z > 0.,
                index,
                linear,
                w,
            });
        }
        ranked.sort_by(|a, b| {
            a.remaining_overlap
                .total_cmp(&b.remaining_overlap)
                .then_with(|| b.executable_progress.total_cmp(&a.executable_progress))
                .then_with(|| b.route_advance.total_cmp(&a.route_advance))
                .then_with(|| a.score.total_cmp(&b.score))
                .then_with(|| b.same_turn.cmp(&a.same_turn))
        });
        self.refined_poses.clear();
        self.refined_samples.clear();
        let radius = body_radius(config);
        let mut stop = None;
        for Candidate { index, linear, w, .. } in ranked {
            let coarse = &self.poses[index * PREDICTION_STEPS..(index + 1) * PREDICTION_STEPS];
            self.refined_poses.clear();
            let mut start_z = position[2];
            for (step, point) in coarse.iter().enumerate() {
                let dz = point[2] - start_z;
                // 平移、转角扫过的最远机身点及沿路线的高度变化共同限定步距。
                let travel = SAMPLE_SECONDS * (linear.x.hypot(linear.y) + radius * w.abs()) + dz.abs();
                let subdivisions = (2. * travel / config.resolution).ceil().max(1.) as usize;
                for part in 1..=subdivisions {
                    let fraction = part as f64 / subdivisions as f64;
                    let mut sample = arc_pose(
                        position,
                        yaw,
                        linear,
                        w,
                        (step as f64 + fraction) * SAMPLE_SECONDS,
                    );
                    sample[2] = start_z + fraction * dz;
                    self.refined_poses.push(sample);
                }
                start_z = point[2];
            }
            self.refined_samples
                .resize(self.refined_poses.len(), BodySample::default());
            snapshot.check_poses(
                config, &self.refined_poses, &mut self.refined_samples, None, overlap_start,
            );
            if self.refined_samples.iter().any(blocked) {
                continue;
            }
            if mode == SelectionMode::Retreat && self.refined_poses.iter().any(|&[x, y, z, _]| {
                let position = [x, y, z];
                squared_distance(reference.nearest(position).1, position) > config.resolution.powi(2)
            }) {
                continue;
            }
            if let Some(surface) = terminal_surface.filter(|_| self.terminal) {
                if !has_observed_support(surface, config, &self.refined_poses) {
                    continue;
                }
                self.supported_terminal = true;
            }
            let selection = Selection {
                command: Twist2 {
                    linear,
                    angular_z: w,
                },
                poses: coarse.iter().map(|p| [p[0], p[1], p[2]]).collect(),
                only_stop: false,
            };
            if selection.command == Twist2::ZERO {
                if mode == SelectionMode::Follow {
                    stop = Some(selection);
                }
                continue;
            }
            return Some(stop.unwrap_or(selection));
        }
        if let Some(mut selection) = stop {
            // 零速可能只是最优分，也可能是唯一能通过扫掠的候选。
            selection.only_stop = true;
            return Some(selection);
        }
        // 缺少安全圆弧时仍发原零速。已观测末段在停车后用新的速度窗继续采样。
        if let Some(surface) = terminal_surface.filter(|_| mode == SelectionMode::Follow && self.terminal && previous != Twist2::ZERO) {
            let [x, y, z] = position;
            if has_observed_support(surface, config, &[[x, y, z, yaw]]) {
                self.supported_terminal = true;
                return Some(Selection { command: Twist2::ZERO, poses: vec![position], only_stop: false });
            }
        }
        None
    }

    pub(crate) fn blocking_cells(
        &mut self,
        snapshot: &CollisionSnapshot,
        config: &Config,
        position: [f64; 3],
        yaw: f64,
    ) -> CollisionEvidence {
        let mut evidence = CollisionEvidence::new(position, config.body_to_ground);
        snapshot.sample_poses(
            config,
            &[[position[0], position[1], position[2], yaw]],
            &mut [BodySample::default()],
            Some(&mut evidence),
            None,
        );
        snapshot.sample_poses(config, &self.poses, &mut self.samples, Some(&mut evidence), None);
        snapshot.check_poses(
            config,
            &self.refined_poses,
            &mut self.refined_samples,
            Some(&mut evidence),
            None,
        );
        evidence
    }
}

fn has_observed_support(surface: &SurfaceSnapshot, config: &Config, poses: &[[f64; 4]]) -> bool {
    poses.iter().all(|&[x, y, body_z, _]| {
        let support_z = body_z - config.body_to_ground;
        let ground = surface.query_ground([x, y], support_z);
        ground.state == GroundQueryState::Observed
            && ground.height.is_some_and(|height| {
                (-config.max_step_down..=config.max_step_up).contains(&(height - support_z))
            })
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use nuwax_nav_scan_native::MapOwner;
    use std::sync::Arc;

    const START: [f64; 3] = [0., 0., 0.4];

    fn fixture(obstacles: &[[f64; 3]]) -> (Config, CollisionSnapshot) {
        let mut config = crate::SurfaceFollowerConfig::new(0.4, 0.15).scan;
        config.resolution = 0.05;
        config.max_velocity = 1.;
        config.max_yaw_rate = 0.8;
        config.max_acceleration = 1.;
        config.max_yaw_acceleration = 11.;
        let mut map = MapOwner::new(&config).unwrap();
        map.seed_occupied(obstacles, START);
        map.update_surface(&[], &[], &[], &[]).unwrap();
        (config, map.snapshot())
    }

    fn observed_floor() -> Arc<SurfaceSnapshot> {
        let ground = (-20..20).flat_map(|x| (-20..20).map(move |y|
            [(f64::from(x) + 0.5) * 0.05, (f64::from(y) + 0.5) * 0.05, 0.])).collect::<Vec<_>>();
        crate::local_workers::observed_ground_test_source(&ground, &[])
    }

    #[test]
    fn returning_past_the_ingress_keeps_following_the_outgoing_leg() {
        let (config, _) = fixture(&[]);
        let height = START[2];
        let pivot = [0.40, 0., height];
        let back = std::f64::consts::PI;
        let mut route = Route::with_headings(
            vec![[0., 0., height], pivot, pivot, [0., 0., height], [-0.5, 0., height]],
            vec![0., 0., back, back, back],
        );
        route.remaining_motion(pivot, 0., &config);
        route.remaining_motion(pivot, back, &config);
        route.remaining_motion([0.15, 0., height], back, &config);
        // 走回同一位置时实际机身受扰偏转，不能重新认作驶入目标。
        let at_ingress = [0.01, 0., height];
        let yaw = 1.45;
        let remaining = route.remaining_motion(at_ingress, yaw, &config);
        let (target, heading) = route.pose_target(at_ingress, yaw, &config, 0.2).unwrap();
        assert!(remaining < 0.55);
        assert!(target[0] < 0.);
        assert!((heading.abs() - back).abs() < 1e-8);
    }

    #[test]
    fn follows_a_sideways_staircase_without_stopping_at_each_grid_corner() {
        let (mut config, snapshot) = fixture(&[]);
        config.max_velocity = 0.3;
        config.max_lateral_velocity = 0.3;
        config.max_yaw_rate = 0.3;
        config.max_acceleration = 0.5;
        let mut points = vec![START];
        for i in 1..=36 {
            points.push([0.05 * f64::from(i / 2), 0.05 * f64::from(i), START[2]]);
        }
        let route = Route::with_headings(points.clone(), vec![0.; points.len()]);
        let mut sampler = Sampler::default();
        let mut applied = Twist2::ZERO;
        let mut position = START;
        let mut yaw = 0.;
        for _ in 0..60 {
            let next = sampler.select(&snapshot,&config,&route,position,yaw,applied,None).unwrap().command;
            let pose = arc_pose(position, yaw,
                Point2::new((applied.linear.x+next.linear.x)/2.,(applied.linear.y+next.linear.y)/2.),
                (applied.angular_z+next.angular_z)/2.,config.sample_dt);
            position = [pose[0],pose[1],pose[2]];
            yaw = pose[3];
            applied = next;
        }
        assert!(position[1] > 0.55, "三秒应连续穿过相邻细格：{position:?}");
        assert!(yaw.abs() < 0.1, "保留侧移姿态：{yaw}");
    }

    #[test]
    fn measured_turn_advances_the_pose_route_while_the_center_is_stationary() {
        let (config, _) = fixture(&[]);
        let yaw = std::f64::consts::FRAC_PI_2;
        let mut route = Route::with_headings(vec![START, START, [0.,1.,START[2]]], vec![0.,yaw,yaw]);
        let before = route.remaining_motion(START, 0., &config);
        let turned = route.remaining_motion(START, yaw, &config);
        assert!((before - turned - body_radius(&config) * yaw).abs() < 1e-8);
        assert!((turned - 1.).abs()<1e-8);
    }

    #[test]
    fn straight_route_uses_reachable_forward_command_only() {
        let (config, map) = fixture(&[]);
        let route = Route::new(vec![START, [3., 0., START[2]]]);
        let chosen = Sampler::default()
            .select(&map, &config, &route, START, 0., Twist2::ZERO, None)
            .unwrap();
        assert_eq!(
            chosen.command.linear.x,
            config.max_acceleration * config.sample_dt
        );
        assert_eq!(chosen.command.linear.y, 0.);
        assert_eq!(chosen.command.angular_z, 0.);
    }

    #[test]
    fn omnidirectional_travel_can_move_sideways_beside_an_obstacle() {
        let (mut config, _) = fixture(&[]);
        config.body_length = 0.2945;
        config.body_width = 0.5567;
        config.body_center_x = 0.1182;
        config.max_velocity = 0.30;
        config.max_lateral_velocity = 0.20;
        config.max_yaw_rate = 0.30;
        config.max_yaw_acceleration = 2.0;
        config.max_acceleration = 0.5;
        let mut map = MapOwner::new(&config).unwrap();
        map.seed_occupied(&[
            [0.344, -0.224, 0.425], [0.369, -0.181, 0.425],
            [0.394, -0.138, 0.425], [0.419, -0.095, 0.425],
        ], START);
        map.update_surface(&[], &[], &[], &[]).unwrap();
        let route = Route::new(vec![START, [-0.09, 0.02, START[2]], [0.1, 0.5, START[2]]]);
        let chosen = Sampler::default()
            .select(&map.snapshot(), &config, &route, START, 0., Twist2::ZERO, None)
            .unwrap();
        assert!(chosen.command.linear.y > 0., "{:?}", chosen.command);
    }

    #[test]
    fn omnidirectional_travel_turns_to_the_route_in_open_space() {
        let (mut config, map) = fixture(&[]);
        config.max_lateral_velocity = 0.20;
        let route = Route::new(vec![START, [0., 2., START[2]]]);
        let chosen = Sampler::default()
            .select(&map, &config, &route, START, 0., Twist2::ZERO, None)
            .unwrap();
        assert_eq!(chosen.command.linear.y, 0.);
        assert!(chosen.command.angular_z > 0.);
    }

    #[test]
    fn fixed_lookahead_keeps_accelerating_past_the_old_speed_plateau() {
        let (config, map) = fixture(&[]);
        let route = Route::new(vec![START, [7., 0., START[2]]]);
        let mut sampler = Sampler::default();
        let mut twist = Twist2::ZERO;
        let mut position = START;
        for _ in 0..20 {
            twist = sampler
                .select(&map, &config, &route, position, 0., twist, None)
                .unwrap()
                .command;
            position[0] += twist.linear.x * config.sample_dt;
        }
        assert_eq!(twist.linear.x, config.max_velocity);
        assert_eq!(twist.angular_z, 0.);
    }

    #[test]
    fn dense_review_rejects_a_cell_between_clear_coarse_poses() {
        let (mut config, _) = fixture(&[]);
        config.resolution = 0.02;
        config.body_length = 0.02;
        config.body_width = 0.02;
        let mut owner = MapOwner::new(&config).unwrap();
        owner.seed_occupied(&[[0.05, 0.01, 0.425]], START);
        owner.update_surface(&[], &[], &[], &[]).unwrap();
        let map = owner.snapshot();
        assert_eq!(map.pose_clearance(START, 0.).occupied, 0);
        assert_eq!(map.pose_clearance([0.1, 0., START[2]], 0.).occupied, 0);
        assert_eq!(map.pose_clearance([0.05, 0., START[2]], 0.).occupied, 1);
        let route = Route::new(vec![START, [3., 0., START[2]]]);
        let previous = Twist2 {
            linear: Point2::new(1., 0.),
            ..Twist2::ZERO
        };
        assert!(Sampler::default()
            .select(&map, &config, &route, START, 0., previous, None)
            .is_none());
    }

    #[test]
    fn occupied_straight_arc_is_replaced_by_a_clear_arc() {
        let (config, map) = fixture(&[[0.775, 0.125, 0.425]]);
        let route = Route::new(vec![START, [3., 0., START[2]]]);
        assert_eq!(map.pose_clearance([0.6, 0., START[2]], 0.).occupied, 1);
        let previous = Twist2 {
            linear: Point2::new(0.4, 0.),
            ..Twist2::ZERO
        };
        let chosen = Sampler::default()
            .select(&map, &config, &route, START, 0., previous, None)
            .unwrap();
        assert!(chosen.command.linear.x > 0.);
        assert!(chosen.command.angular_z < 0., "{:?}", chosen.command);
        let last = *chosen.poses.last().unwrap();
        assert_eq!(
            map.pose_clearance(last, chosen.command.angular_z * PREDICTION_SECONDS)
                .occupied,
            0
        );
    }

    #[test]
    fn terminal_turn_does_not_move_along_the_route_when_rotation_is_clear() {
        let (config, map) = fixture(&[]);
        let route = Route::new(vec![START]);
        let oriented = Sampler::default()
            .select(
                &map, &config, &route, START, 0., Twist2::ZERO,
                Some(PoseGoal {
                    position: START, yaw: 1., position_tolerance_m: 0.06,
                    position_reached: true,
                    approach_surface: None,
                }),
            )
            .unwrap();
        assert_eq!(oriented.command.linear, Point2::new(0., 0.));
        assert!(oriented.command.angular_z > 0.);
    }

    #[test]
    fn terminal_heading_and_translation_survive_drift_past_arrival_tolerance() {
        let (mut config, map) = fixture(&[]);
        config.body_length = 0.30;
        config.max_reverse_velocity = 0.20;
        let route = Route::new(vec![[2., 0., START[2]], START]);
        let mut sampler = Sampler::default();
        let goal = |position_reached| Some(PoseGoal {
            position: START, yaw: 0., position_tolerance_m: 0.06,
            position_reached,
            approach_surface: None,
        });
        let approach = sampler
            .select(
                &map, &config, &route, [0.18, 0., START[2]], 0.55, Twist2::ZERO, goal(false),
            )
            .unwrap();
        assert!(approach.command.angular_z > 0., "{:?}", approach.command);
        for (x, position_reached) in [(0.04, true), (0.07, false), (0.18, false)] {
            let position = [x, 0., START[2]];
            let chosen = sampler
                .select(
                    &map, &config, &route, position, 0.55, Twist2::ZERO,
                    goal(position_reached),
                )
                .unwrap();
            assert!(chosen.command.angular_z < 0., "{:?}", chosen.command);
            assert!(chosen.poses.last().unwrap()[0].abs() < x);
        }
        let rejoin = sampler
            .select(
                &map, &config, &route, [0.34, 0., START[2]], 0.55, Twist2::ZERO,
                goal(false),
            )
            .unwrap();
        assert!(rejoin.command.angular_z > 0., "{:?}", rejoin.command);
    }

    #[test]
    fn sideward_pose_error_uses_lateral_motion_when_the_device_can_strafe() {
        let (mut config, map) = fixture(&[]);
        let target = [0., 0.09, START[2]];
        let route = Route::new(vec![START, target]);
        let goal = || Some(PoseGoal {
            position: target, yaw: 0., position_tolerance_m: 0.06,
            position_reached: false,
            approach_surface: None,
        });
        let without_lateral = Sampler::default()
            .select(&map, &config, &route, START, 0., Twist2::ZERO, goal())
            .unwrap();
        assert_eq!(without_lateral.command.linear.y, 0.);
        assert!(without_lateral.command.angular_z > 0.);
        config.max_lateral_velocity = 0.2;
        let lateral = Sampler::default()
            .select(&map, &config, &route, START, 0., Twist2::ZERO, goal())
            .unwrap();
        assert_eq!(lateral.command.angular_z, 0.);
        assert!(lateral.command.linear.y > 0.);
        assert!(lateral.command.linear.x.hypot(lateral.command.linear.y)
            <= config.max_acceleration * config.sample_dt);
    }

    #[test]
    fn near_omnidirectional_goal_corrects_position_and_heading_together() {
        let (mut config, map) = fixture(&[]);
        config.body_length = 0.30;
        config.max_velocity = 0.30;
        config.max_lateral_velocity = 0.20;
        config.max_reverse_velocity = 0.20;
        config.max_yaw_acceleration = 2.0;
        config.sample_dt = 0.15;
        // 将现场的位移和偏航误差旋转到目标朝向为零，保留安全停点的偏移。
        let goal = [0.075, 0.054, START[2]];
        let route = Route::new(vec![START, [0.045, 0.054, START[2]]]);
        let chosen = Sampler::default()
            .select(
                &map, &config, &route, START, 0.077, Twist2::ZERO,
                Some(PoseGoal {
                    position: goal, yaw: 0., position_tolerance_m: 0.06,
                    position_reached: false,
                    approach_surface: None,
                }),
            )
            .unwrap();
        assert!(chosen.command.linear.y > 0., "{:?}", chosen.command);
        assert!(chosen.command.angular_z < 0., "{:?}", chosen.command);
    }

    #[test]
    fn early_terminal_uses_observed_ground_before_taking_over_an_approach() {
        let surface = observed_floor();
        let missing = crate::local_workers::observed_ground_test_source(&[[2., 2., 0.]], &[]);
        let (mut config, map) = fixture(&[]);
        config.body_length = 0.30;
        config.max_velocity = 0.30;
        config.max_lateral_velocity = 0.20;
        let target = [0.06, 0.45, START[2]];
        let route = Route::new(vec![START, target]);
        let goal = |surface| Some(PoseGoal {
            position: target,
            yaw: 0.,
            position_tolerance_m: 0.06,
            position_reached: false,
            approach_surface: Some(surface),
        });
        let mut sampler = Sampler::default();
        let selected = sampler
            .select(&map, &config, &route, START, 0., Twist2::ZERO, goal(&surface))
            .unwrap();
        assert!(selected.command.linear.y > 0.);
        assert_eq!(selected.command.angular_z, 0.);
        assert!(sampler.supported_terminal);
        assert!(sampler
            .select(&map, &config, &route, START, 0., Twist2::ZERO, goal(&missing))
            .is_none());
        assert!(!sampler.supported_terminal);
    }

    #[test]
    fn braking_keeps_an_observed_terminal_route_for_sideways_escape() {
        let surface = observed_floor();
        let (mut config, _) = fixture(&[]);
        config.body_length = 0.2945;
        config.body_width = 0.5567;
        config.max_velocity = 0.30;
        config.max_lateral_velocity = 0.20;
        config.max_yaw_rate = 0.;
        config.max_yaw_acceleration = 0.;
        config.max_acceleration = 0.5;
        let wall = (-12..12).map(|x| [(f64::from(x) + 0.5) * 0.05, -0.275, 0.425])
            .collect::<Vec<_>>();
        let mut owner = MapOwner::new(&config).unwrap();
        owner.seed_occupied(&wall, START);
        owner.update_surface(&[], &[], &[], &[]).unwrap();
        let map = owner.snapshot();
        assert_eq!(map.pose_clearance(START, 0.).occupied, 1);
        let target = [0.1, -0.30, START[2]];
        let route = Route::new(vec![START, target]);
        let goal = || Some(PoseGoal {
            position: target,
            yaw: 0.,
            position_tolerance_m: 0.06,
            position_reached: false,
            approach_surface: Some(&surface),
        });
        let inward = Twist2 { linear: Point2::new(0., -0.09), ..Twist2::ZERO };
        let mut sampler = Sampler::default();
        let braking = sampler
            .select(&map, &config, &route, START, 0., inward, goal())
            .expect("停车时保留具备实测支撑的末段");
        assert_eq!(braking.command, Twist2::ZERO);
        assert!(sampler.supported_terminal);
        let departing = sampler
            .select(&map, &config, &route, START, 0., braking.command, goal())
            .unwrap();
        assert!(departing.command.linear.y > 0.);
    }

    #[test]
    fn goal_behind_turns_toward_route_when_reverse_is_disabled() {
        let (config, map) = fixture(&[]);
        let route = Route::new(vec![START, [-2., 0.3, START[2]]]);
        let chosen = Sampler::default()
            .select(&map, &config, &route, START, 0., Twist2::ZERO, None)
            .unwrap();
        assert_eq!(chosen.command.linear, Point2::new(0., 0.));
        assert!(chosen.command.angular_z > 0.);
    }

    #[test]
    fn touching_body_can_advance_without_deepening_the_overlap() {
        let (config, map) = fixture(&[[-0.225, 0.025, 0.425]]);
        let route = Route::new(vec![START, [2., 0., START[2]]]);
        let mut here = [BodySample::default()];
        map.sample_poses(&config, &[[0., 0., START[2], 0.]], &mut here, None, None);
        assert_eq!(here[0].occupied, 1);
        assert!(here[0].depth > 0.);
        let mut sampler = Sampler::default();
        let result = sampler
            .select(&map, &config, &route, START, 0., Twist2::ZERO, None)
            .unwrap();
        assert!(result.command.linear.x > 0.);
        let mut checked = vec![BodySample::default(); PREDICTION_STEPS];
        let poses: Vec<_> = result
            .poses
            .iter()
            .enumerate()
            .map(|(i, p)| {
                [
                    p[0],
                    p[1],
                    p[2],
                    result.command.angular_z * (i + 1) as f64 * SAMPLE_SECONDS,
                ]
            })
            .collect();
        map.sample_poses(&config, &poses, &mut checked, None, None);
        assert!(checked.iter().all(|sample| sample.depth <= here[0].depth));
    }

    fn go2_surface(
        start: [f64; 3],
        obstacles: &[[f64; 3]],
        ground: &[[f64; 3]],
    ) -> (Config, CollisionSnapshot) {
        let (mut config, _) = fixture(&[]);
        // Go2 模型的碰撞外包与日志中的站立高度。
        config.body_length = 0.6789949835601197;
        config.body_width = 0.328;
        config.body_center_x = 0.00050250821994;
        config.body_to_ground = 0.3622421636189938;
        config.body_z_max = 0.057;
        config.max_step_up = 0.15;
        config.max_reverse_velocity = 0.3;
        let mut owner = MapOwner::new(&config).unwrap();
        owner.seed_occupied(&[], start);
        owner.update_surface(obstacles, ground, &[], &[]).unwrap();
        (config, owner.snapshot())
    }

    #[test]
    fn go2_nov25_underbody_contacts_allow_retreat_along_descending_reference() {
        let start = [-0.21989090831894054, -0.47048306495654785, -0.031081356171455413];
        let yaw = 2. * 0.2817029821463093_f64.atan2(0.9595016570334186);
        // 03:02:21 的六个近地实体带。障碍点输入为日志高度带的中心。
        let obstacles = [
            [-0.225, -0.425, -0.225],
            [-0.125, -0.375, -0.225],
            [-0.075, -0.375, -0.225],
            [-0.125, -0.325, -0.225],
            [-0.075, -0.325, -0.225],
            [-0.025, -0.375, -0.225],
        ];
        let (config, map) = go2_surface(start, &obstacles, &[]);
        let current = arc_pose(start, yaw, Point2::new(0., 0.), 0., 0.);
        let into_contact = arc_pose(start, yaw, Point2::new(0.10, 0.), 0., 0.4);
        let mut retreat = arc_pose(start, yaw, Point2::new(-0.10, 0.), 0., 0.4);
        retreat[2] -= 0.01;
        let mut samples = [BodySample::default(); 3];
        map.sample_poses(
            &config, &[current, into_contact, retreat], &mut samples, None, Some(&current),
        );
        assert_eq!(samples[0].occupied, 1);
        assert!(blocked(&samples[1]));
        assert!(samples[2].depth > samples[0].depth);
        assert!(!blocked(&samples[2]));
    }

    #[test]
    fn go2_nov25_rear_surface_does_not_block_forward_departure() {
        let start = [1.9394981856366669, 1.5415525622569988, 0.00010888801586371281];
        let yaw = 2. * 0.18872139134758806_f64.atan2(0.9820306698101798);
        let (config, map) = go2_surface(start, &[], &[[1.575, 1.625, -0.209375]]);
        // 日志汇总预测扫掠上的接触。补测转入该后缘格时再离开的情形。
        assert_eq!(map.pose_clearance(start, yaw).occupied, 0);
        for yaw in [yaw, yaw - 0.10] {
            let target = arc_pose(start, yaw, Point2::new(1., 0.), 0., 1.);
            let route = Route::new(vec![start, [target[0], target[1], start[2] - 0.05]]);
            let selected = Sampler::default()
                .select(&map, &config, &route, start, yaw, Twist2::ZERO, None)
                .unwrap();
            assert!(selected.command.linear.x > 0., "{:?}", selected.command);
        }
        assert_eq!(map.pose_clearance(start, yaw - 0.10).occupied, 1);
    }
}
