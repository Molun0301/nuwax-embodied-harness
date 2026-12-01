#pragma once
#include <algorithm>
#include <cmath>

// 支撑面以上可跨高度与机身下缘共同确定碰撞下沿。正好等于上阶能力的采样可跨。
namespace surface_collision {
inline double lowerOffset(double step_up, double body_to_ground, double body_min) {
  return std::max(step_up - body_to_ground, body_min);
}
inline bool overlaps(double low, double high, double body_bottom, double body_top) {
  return high > body_bottom + 1e-8 && low < body_top - 1e-8;
}

// 机身矩形与栅格方形的四条分离轴；两者仅边缘相切时没有面积重叠。
struct Rectangle {
  double x, y, c, s, hx, hy, ex, ey;
  Rectangle(double px, double py, double yaw, double cx, double cy, double half_x, double half_y)
      : c(std::cos(yaw)), s(std::sin(yaw)), hx(half_x), hy(half_y) {
    x = px + c * cx - s * cy;
    y = py + s * cx + c * cy;
    ex = std::abs(c) * hx + std::abs(s) * hy;
    ey = std::abs(s) * hx + std::abs(c) * hy;
  }
  double depth(int ix, int iy, double q) const {
    const double dx = (ix + .5) * q - x, dy = (iy + .5) * q - y;
    const double spread = q * .5 * (std::abs(c) + std::abs(s));
    return std::min({ex + q * .5 - std::abs(dx), ey + q * .5 - std::abs(dy),
                     hx + spread - std::abs(c*dx+s*dy), hy + spread - std::abs(-s*dx+c*dy)});
  }

  // 固定偏航平移时，四轴上重叠都超过给定深度的时段是四个开区间的交集。
  bool deeper_during_translation(int ix, int iy, double q, double vx, double vy,
                                 double limit, double& begin, double& end) const {
    const auto clip = [&](double offset, double velocity, double half_extent) {
      const double reach = half_extent - limit;
      if (reach <= 0.) return false;
      if (velocity == 0.) return std::abs(offset) < reach;
      const double enter = (offset-reach)/velocity, leave = (offset+reach)/velocity;
      begin = std::max(begin, std::min(enter, leave));
      end = std::min(end, std::max(enter, leave));
      return begin < end;
    };
    const double dx=(ix+.5)*q-x, dy=(iy+.5)*q-y;
    const double spread=q*.5*(std::abs(c)+std::abs(s));
    return clip(dx,vx,ex+q*.5) && clip(dy,vy,ey+q*.5)
        && clip(c*dx+s*dy,c*vx+s*vy,hx+spread)
        && clip(-s*dx+c*dy,-s*vx+c*vy,hy+spread);
  }

  bool covers(int ix, int iy, double q, double overlap=1e-9) const {
    const double dx = (ix + .5) * q - x, dy = (iy + .5) * q - y;
    const double spread = q * .5 * (std::abs(c) + std::abs(s));
    return std::abs(dx) <= ex + q * .5 - overlap && std::abs(dy) <= ey + q * .5 - overlap
        && std::abs(c*dx+s*dy) <= hx + spread - overlap && std::abs(-s*dx+c*dy) <= hy + spread - overlap;
  }
};
}
