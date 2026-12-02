#include "pb_nav2_plugins/layers/tunnel_layer.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include "tf2_ros/buffer.h"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "pluginlib/class_list_macros.hpp"
namespace pb_nav2_costmap_2d
{
void TunnelLayer::onInitialize()
{
  declareParameter("enabled", rclcpp::ParameterValue(false));
  declareParameter("bounds", rclcpp::ParameterValue(std::vector<double>{}));
  declareParameter("annotation_file", rclcpp::ParameterValue(std::string{}));
  auto node = node_.lock();
  enabled_ = node->get_parameter(name_ + ".enabled").as_bool();
  bounds_ = node->get_parameter(name_ + ".bounds").as_double_array();
  traversability_.load(node->get_parameter(name_ + ".annotation_file").as_string());
  if (traversability_.empty() && (bounds_.size() != 4 || !std::all_of(bounds_.begin(), bounds_.end(),
    [](double v) {return std::isfinite(v);}) || bounds_[0] >= bounds_[1] ||
    bounds_[2] >= bounds_[3])) {
    throw std::invalid_argument("Tunnel requires finite, ordered map bounds");
  }
  current_ = true;
}
void TunnelLayer::updateBounds(
  double, double, double, double * min_x, double * min_y, double * max_x, double * max_y)
{
  if (!enabled_) {return;}
  auto * map = layered_costmap_->getCostmap();
  *min_x = std::min(*min_x, map->getOriginX());
  *min_y = std::min(*min_y, map->getOriginY());
  *max_x = std::max(*max_x, map->getOriginX() + map->getSizeInMetersX());
  *max_y = std::max(*max_y, map->getOriginY() + map->getSizeInMetersY());
}
void TunnelLayer::updateCosts(
  nav2_costmap_2d::Costmap2D & map, int x0, int y0, int x1, int y1)
{
  if (!enabled_) {return;}
  double tx = 0, ty = 0, yaw = 0;
  if (layered_costmap_->getGlobalFrameID() != "map") {
    try {
      auto t = tf_->lookupTransform("map", layered_costmap_->getGlobalFrameID(), tf2::TimePointZero);
      tx = t.transform.translation.x; ty = t.transform.translation.y;
      yaw = tf2::getYaw(t.transform.rotation);
    } catch (const tf2::TransformException &) {current_ = false; return;}
  }
  const double c = std::cos(yaw), s = std::sin(yaw);
  for (int y = y0; y < y1; ++y) {
    for (int x = x0; x < x1; ++x) {
      double wx, wy; map.mapToWorld(x, y, wx, wy);
      const double mx = tx + c*wx - s*wy, my = ty + s*wx + c*wy;
      if (const auto * cell = traversability_.at(mx, my)) {
        map.setCost(x, y, static_cast<unsigned char>(cell->cost));
      } else if (traversability_.empty() && mx >= bounds_[0] && mx <= bounds_[1] &&
        my >= bounds_[2] && my <= bounds_[3]) {
        map.setCost(x, y, nav2_costmap_2d::FREE_SPACE);
      }
    }
  }
  current_ = true;
}
}
PLUGINLIB_EXPORT_CLASS(pb_nav2_costmap_2d::TunnelLayer, nav2_costmap_2d::Layer)
