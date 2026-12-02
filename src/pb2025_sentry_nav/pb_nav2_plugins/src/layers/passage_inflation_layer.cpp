#include "pb_nav2_plugins/layers/passage_inflation_layer.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <tuple>
#include "tf2_ros/buffer.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace pb_nav2_costmap_2d
{
void PassageInflationLayer::onInitialize()
{
  nav2_costmap_2d::InflationLayer::onInitialize();
  declareParameter("annotation_file", rclcpp::ParameterValue(std::string{}));
  declareParameter("passage_base_cost", rclcpp::ParameterValue(5));
  declareParameter("passage_inflation_radius", rclcpp::ParameterValue(.35));
  declareParameter("passage_cost_scaling_factor", rclcpp::ParameterValue(12.0));
  declareParameter("approach_bounds", rclcpp::ParameterValue(std::vector<double>{}));
  auto node = node_.lock();
  annotations_.load(node->get_parameter(name_ + ".annotation_file").as_string());
  passage_cost_ = node->get_parameter(name_ + ".passage_base_cost").as_int();
  passage_radius_ = node->get_parameter(name_ + ".passage_inflation_radius").as_double();
  passage_scaling_ = node->get_parameter(name_ + ".passage_cost_scaling_factor").as_double();
  approach_bounds_ = node->get_parameter(name_ + ".approach_bounds").as_double_array();
  if (approach_bounds_.size() % 4 != 0 ||
    !std::all_of(approach_bounds_.begin(), approach_bounds_.end(), [](double v) {return std::isfinite(v);}))
  {throw std::invalid_argument("Invalid passage approach bounds");}
  for (size_t i = 0; i < approach_bounds_.size(); i += 4) {
    if (approach_bounds_[i] >= approach_bounds_[i+1] || approach_bounds_[i+2] >= approach_bounds_[i+3])
    {throw std::invalid_argument("Unordered passage approach bounds");}
  }
  if (!std::isfinite(passage_radius_) || !std::isfinite(passage_scaling_) ||
    passage_radius_ <= 0 || passage_scaling_ <= 0 || passage_cost_ < 0 || passage_cost_ > 252)
  {throw std::invalid_argument("Invalid passage inflation parameters");}
}

void PassageInflationLayer::updateCosts(
  nav2_costmap_2d::Costmap2D & map, int x0, int y0, int x1, int y1)
{
  std::lock_guard<mutex_t> lock(*getMutex());
  if (!enabled_) {return;}
  geometry_msgs::msg::TransformStamped transform;
  bool ready = !annotations_.empty() || !approach_bounds_.empty();
  const bool needs_tf = layered_costmap_->getGlobalFrameID() != "map";
  if (ready && needs_tf) {
    try {transform = tf_->lookupTransform("map", layered_costmap_->getGlobalFrameID(), tf2::TimePointZero);}
    catch (const tf2::TransformException &) {ready = false;}
  }
  std::vector<std::tuple<int, int, unsigned char>> before;
  if (ready) {
    for (int y = std::max(0, y0); y < std::min(y1, static_cast<int>(map.getSizeInCellsY())); ++y) {
      for (int x = std::max(0, x0); x < std::min(x1, static_cast<int>(map.getSizeInCellsX())); ++x) {
        geometry_msgs::msg::PointStamped point, mapped;
        map.mapToWorld(x, y, point.point.x, point.point.y);
        if (needs_tf) {tf2::doTransform(point, mapped, transform);} else {mapped = point;}
        const auto * cell = annotations_.at(mapped.point.x, mapped.point.y);
        bool passage = cell && cell->cost == passage_cost_;
        for (size_t i = 0; i < approach_bounds_.size() && !passage; i += 4) {
          passage = mapped.point.x >= approach_bounds_[i] && mapped.point.x <= approach_bounds_[i+1] &&
            mapped.point.y >= approach_bounds_[i+2] && mapped.point.y <= approach_bounds_[i+3];
        }
        if (passage) {before.emplace_back(x, y, map.getCost(x, y));}
      }
    }
  }
  nav2_costmap_2d::InflationLayer::updateCosts(map, x0, y0, x1, y1);
  for (const auto & [x, y, original] : before) {
    const auto inflated = map.getCost(x, y);
    // Never relax the robot's inscribed collision margin or erase observations.
    if (inflated >= nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE ||
      inflated <= original || inflated == 0 || cost_scaling_factor_ <= 0) {continue;}
    const double distance = inscribed_radius_ - std::log(inflated / 252.0) / cost_scaling_factor_;
    const auto reduced = distance > passage_radius_ ? 0 :
      static_cast<unsigned char>(252 * std::exp(-passage_scaling_ * (distance - inscribed_radius_)));
    map.setCost(x, y, std::max(original, static_cast<unsigned char>(reduced)));
  }
}
}
PLUGINLIB_EXPORT_CLASS(pb_nav2_costmap_2d::PassageInflationLayer, nav2_costmap_2d::Layer)
