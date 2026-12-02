#pragma once
#include "nav2_costmap_2d/inflation_layer.hpp"
#include "pb_nav2_plugins/layers/traversability_grid.hpp"

namespace pb_nav2_costmap_2d
{
// Keep ordinary inflation everywhere else, and retain lethal/inscribed costs.
class PassageInflationLayer : public nav2_costmap_2d::InflationLayer
{
public:
  void onInitialize() override;
  void updateCosts(nav2_costmap_2d::Costmap2D &, int, int, int, int) override;
private:
  TraversabilityGrid annotations_;
  double passage_radius_{.35}, passage_scaling_{12.0};
  int passage_cost_{5};
  std::vector<double> approach_bounds_;
};
}
