#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>
#include "geometry_msgs/msg/pose_stamped.hpp"

namespace rmp::controller
{
using Plan = std::vector<geometry_msgs::msg::PoseStamped>;

// Project onto a segment instead of jumping between the endpoints of a sparse
// Theta* path. Stop the search at the local arc length to avoid skipping loops.
inline Plan projectPlan(const Plan & plan, double x, double y, size_t & index)
{
  if (plan.empty()) {return {};}
  index = std::min(index, plan.size() - 1);
  size_t closest = index;
  double best = std::numeric_limits<double>::max();
  double arc = 0.0;
  auto projected = plan[index];
  for (size_t i = index; i + 1 < plan.size(); ++i) {
    const auto & a = plan[i].pose.position;
    const auto & b = plan[i + 1].pose.position;
    const double dx = b.x - a.x, dy = b.y - a.y;
    const double length2 = dx * dx + dy * dy;
    const double t = length2 > 1e-12 ?
      std::clamp(((x - a.x) * dx + (y - a.y) * dy) / length2, 0.0, 1.0) : 0.0;
    const double px = a.x + t * dx, py = a.y + t * dy;
    const double distance = std::hypot(x - px, y - py);
    if (distance < best) {
      best = distance;
      closest = i;
      projected = plan[i];
      projected.pose.position.x = px;
      projected.pose.position.y = py;
    }
    arc += std::sqrt(length2);
    if (arc > 3.0) {break;}
  }
  index = closest;
  Plan result{projected};
  arc = 0.0;
  for (size_t i = closest + 1; i < plan.size(); ++i) {
    arc += std::hypot(plan[i].pose.position.x - result.back().pose.position.x,
      plan[i].pose.position.y - result.back().pose.position.y);
    result.push_back(plan[i]);
    if (arc >= 3.0) {break;}
  }
  return result;
}

inline geometry_msgs::msg::PoseStamped samplePlan(const Plan & plan, double distance)
{
  for (size_t i = 1; i < plan.size(); ++i) {
    const auto & a = plan[i - 1].pose.position;
    const auto & b = plan[i].pose.position;
    const double length = std::hypot(b.x - a.x, b.y - a.y);
    if (length > 1e-9 && distance < length) {
      auto point = plan[i];
      const double t = std::max(0.0, distance) / length;
      point.pose.position.x = a.x + t * (b.x - a.x);
      point.pose.position.y = a.y + t * (b.y - a.y);
      return point;
    }
    distance -= length;
  }
  return plan.back();
}
}  // namespace rmp::controller
