#pragma once

#include <algorithm>
#include <cmath>
#include <vector>
#include "geometry_msgs/msg/point.hpp"
#include "nav2_costmap_2d/costmap_2d.hpp"
#include "nav2_costmap_2d/cost_values.hpp"

namespace rmp::controller
{
// Check the entire circumscribed disk, including its interior. The circular
// envelope remains valid while the chassis / gimbal rotates independently.
inline bool diskIsFree(nav2_costmap_2d::Costmap2D & map, double x, double y, double radius)
{
  unsigned int min_x, min_y, max_x, max_y;
  if (!std::isfinite(x) || !std::isfinite(y) ||
    !map.worldToMap(x - radius, y - radius, min_x, min_y) ||
    !map.worldToMap(x + radius, y + radius, max_x, max_y)) {return false;}
  const double margin = map.getResolution() * std::sqrt(0.5);
  for (unsigned int mx = min_x; mx <= max_x; ++mx) {
    for (unsigned int my = min_y; my <= max_y; ++my) {
      double wx, wy;
      map.mapToWorld(mx, my, wx, wy);
      if (std::hypot(wx - x, wy - y) <= radius + margin &&
        map.getCost(mx, my) >= nav2_costmap_2d::LETHAL_OBSTACLE) {return false;}
    }
  }
  return true;
}

// Check the oriented chassis outline rather than a circumscribed circle in narrow passages.
inline bool footprintIsFree(nav2_costmap_2d::Costmap2D & map, double x, double y,
  double yaw, const std::vector<geometry_msgs::msg::Point> & footprint)
{
  if (footprint.size() < 3) {return false;}
  std::vector<geometry_msgs::msg::Point> polygon;
  double xmin = x, xmax = x, ymin = y, ymax = y;
  for (const auto & p : footprint) {
    geometry_msgs::msg::Point w;
    w.x = x + std::cos(yaw)*p.x - std::sin(yaw)*p.y;
    w.y = y + std::sin(yaw)*p.x + std::cos(yaw)*p.y;
    xmin = std::min(xmin, w.x); xmax = std::max(xmax, w.x);
    ymin = std::min(ymin, w.y); ymax = std::max(ymax, w.y);
    polygon.push_back(w);
  }
  unsigned int x0, y0, x1, y1;
  const double margin = map.getResolution()*std::sqrt(.5);
  if (!map.worldToMap(xmin-margin, ymin-margin, x0, y0) ||
    !map.worldToMap(xmax+margin, ymax+margin, x1, y1)) {return false;}
  for (unsigned int mx = x0; mx <= x1; ++mx) {
    for (unsigned int my = y0; my <= y1; ++my) {
      if (map.getCost(mx, my) < nav2_costmap_2d::LETHAL_OBSTACLE) {continue;}
      double wx, wy; map.mapToWorld(mx, my, wx, wy);
      bool inside = false;
      for (size_t i = 0, j = polygon.size()-1; i < polygon.size(); j = i++) {
        const auto & a = polygon[j]; const auto & b = polygon[i];
        const double dx = b.x-a.x, dy = b.y-a.y, length2 = dx*dx+dy*dy;
        const double t = length2 > 1e-12 ? std::clamp(((wx-a.x)*dx+(wy-a.y)*dy)/length2, 0.0, 1.0) : 0.0;
        if (std::hypot(wx-a.x-t*dx, wy-a.y-t*dy) <= margin) {return false;}
        if ((a.y > wy) != (b.y > wy) && wx < a.x+(wy-a.y)*dx/dy) {inside = !inside;}
      }
      if (inside) {return false;}
    }
  }
  return true;
}

inline bool commandIsFree(nav2_costmap_2d::Costmap2D & map,
  double x, double y, double yaw, double vx, double vy,
  double measured_vx, double measured_vy, double radius,
  const std::vector<geometry_msgs::msg::Point> * footprint = nullptr,
  double angular_velocity = 0.0, double measured_angular = 0.0)
{
  if (!std::isfinite(vx) || !std::isfinite(vy) ||
    !std::isfinite(measured_vx) || !std::isfinite(measured_vy) ||
    !std::isfinite(angular_velocity) || !std::isfinite(measured_angular)) {return false;}
  const double speed = std::max(std::hypot(vx, vy), std::hypot(measured_vx, measured_vy));
  // Include actuator delay and a complete braking distance at 1 m/s^2.
  const double horizon = std::max(0.8, 0.15 + speed);
  const double dt = std::min(0.05, map.getResolution() / (2.0 * std::max(speed, 0.01)));
  auto free = [&](double px, double py, double angle) {
    return footprint ? footprintIsFree(map, px, py, angle, *footprint) : diskIsFree(map, px, py, radius);
  };
  double ux = measured_vx, uy = measured_vy;
  double command_x = x, command_y = y;
  double delayed_yaw = yaw, command_yaw = yaw;
  for (double t = 0.0; t <= horizon; t += dt) {
    // Check both the delayed measured motion and immediate command tracking;
    // actuator acceleration can be faster than the braking model below.
    if (!free(x, y, delayed_yaw) || !free(command_x, command_y, command_yaw)) {return false;}
    if (t >= 0.15) {
      const double delta = std::hypot(vx - ux, vy - uy);
      const double ratio = delta > 1e-9 ? std::min(1.0, dt / delta) : 1.0;
      ux += ratio * (vx - ux);
      uy += ratio * (vy - uy);
    }
    x += (ux * std::cos(delayed_yaw) - uy * std::sin(delayed_yaw)) * dt;
    y += (ux * std::sin(delayed_yaw) + uy * std::cos(delayed_yaw)) * dt;
    command_x += (vx * std::cos(command_yaw) - vy * std::sin(command_yaw)) * dt;
    command_y += (vx * std::sin(command_yaw) + vy * std::cos(command_yaw)) * dt;
    delayed_yaw += (t < .15 ? measured_angular : angular_velocity)*dt;
    command_yaw += angular_velocity*dt;
  }
  return true;
}
}  // namespace rmp::controller
