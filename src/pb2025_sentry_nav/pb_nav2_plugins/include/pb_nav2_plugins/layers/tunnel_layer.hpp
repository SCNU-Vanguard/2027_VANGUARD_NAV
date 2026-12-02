#pragma once
#include <vector>
#include "nav2_costmap_2d/layer.hpp"
#include "pb_nav2_plugins/layers/traversability_grid.hpp"
namespace pb_nav2_costmap_2d
{
// Overrides static projection only in explicitly annotated simulation terrain.
// Live observations and inflation are applied AFTER this layer.
class TunnelLayer : public nav2_costmap_2d::Layer
{
public:
  void onInitialize() override;
  void updateBounds(double, double, double, double *, double *, double *, double *) override;
  void updateCosts(nav2_costmap_2d::Costmap2D &, int, int, int, int) override;
  void reset() override {current_ = true;}
  bool isClearable() override {return false;}
private:
  std::vector<double> bounds_;
  TraversabilityGrid traversability_;
};
}
