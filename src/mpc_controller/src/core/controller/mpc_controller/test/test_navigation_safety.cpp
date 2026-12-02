#include <gtest/gtest.h>
#include "mpc_controller/path_sampling.hpp"
#include "mpc_controller/collision_guard.hpp"

using namespace rmp::controller;

geometry_msgs::msg::PoseStamped point(double x, double y)
{
  geometry_msgs::msg::PoseStamped p;
  p.pose.position.x = x;
  p.pose.position.y = y;
  return p;
}

TEST(PathSampling, SparseSegmentsAreInterpolatedWithoutSkippingCorner)
{
  Plan plan{point(0, 0), point(5, 0), point(5, 5)};
  size_t index = 0;
  auto projected = projectPlan(plan, 4.8, 0.05, index);
  EXPECT_NEAR(projected.front().pose.position.x, 4.8, 1e-9);
  EXPECT_NEAR(projected.front().pose.position.y, 0.0, 1e-9);
  auto target = samplePlan(projected, 0.1);
  EXPECT_NEAR(target.pose.position.x, 4.9, 1e-9);
  EXPECT_NEAR(target.pose.position.y, 0.0, 1e-9);
  target = samplePlan(projected, 0.3);
  EXPECT_NEAR(target.pose.position.x, 5.0, 1e-9);
  EXPECT_NEAR(target.pose.position.y, 0.1, 1e-9);
}

TEST(PathSampling, EndAndDuplicatePointsStayFinite)
{
  Plan plan{point(0, 0), point(0, 0), point(1, 0)};
  size_t index = 0;
  const auto projected = projectPlan(plan, 0.5, 0, index);
  EXPECT_NEAR(samplePlan(projected, 50).pose.position.x, 1.0, 1e-9);
  EXPECT_TRUE(projectPlan({}, 0, 0, index).empty());
  EXPECT_DOUBLE_EQ(projectPlan({point(2, 3)}, 0, 0, index)[0].pose.position.y, 3);
}

TEST(CollisionGuard, ChecksInteriorUnknownAndMapBounds)
{
  nav2_costmap_2d::Costmap2D map(200, 200, 0.025, 0, 0, 0);
  map.setCost(80, 80, nav2_costmap_2d::LETHAL_OBSTACLE);
  EXPECT_FALSE(diskIsFree(map, 2.0, 2.0, 0.36));
  map.setCost(80, 80, nav2_costmap_2d::NO_INFORMATION);
  EXPECT_FALSE(diskIsFree(map, 2.0, 2.0, 0.36));
  EXPECT_FALSE(diskIsFree(map, 0.1, 0.1, 0.36));
  EXPECT_TRUE(diskIsFree(map, 3.0, 3.0, 0.36));
}

TEST(CollisionGuard, RejectsWallAndAllowsTravelAlongIt)
{
  nav2_costmap_2d::Costmap2D map(200, 200, 0.025, 0, 0, 0);
  for (unsigned int y = 0; y < 200; ++y) {
    map.setCost(104, y, nav2_costmap_2d::LETHAL_OBSTACLE);
  }
  EXPECT_FALSE(commandIsFree(map, 2, 2, 0, 0.6, 0, 0.6, 0, 0.36));
  EXPECT_FALSE(commandIsFree(map, 2, 2, 0, 0.6, 0, 0, 0, 0.36));
  EXPECT_TRUE(commandIsFree(map, 2, 2, 0, 0, 0.3, 0, 0, 0.36));
  // A rotated base must check the actual world direction of the command.
  EXPECT_FALSE(commandIsFree(map, 2, 2, M_PI / 2, 0, -0.6, 0, -0.6, 0.36));
  EXPECT_TRUE(commandIsFree(map, 2, 2, M_PI / 2, 0.3, 0, 0, 0, 0.36));
  // A zero target does not magically cancel a measured velocity / braking path.
  EXPECT_FALSE(commandIsFree(map, 2.15, 2, 0, 0, 0, 0.6, 0, 0.36));
  EXPECT_FALSE(commandIsFree(map, 2, 2, 0, NAN, 0, 0, 0, 0.36));
}

TEST(CollisionGuard, OrientedFootprintPassesNarrowGapAndRejectsRotation)
{
  nav2_costmap_2d::Costmap2D map(200, 200, .025, 0, 0, 0);
  for (unsigned int x = 0; x < 200; ++x) {
    map.setCost(x, 65, nav2_costmap_2d::LETHAL_OBSTACLE);
    map.setCost(x, 94, nav2_costmap_2d::LETHAL_OBSTACLE);
  }
  std::vector<geometry_msgs::msg::Point> footprint;
  for (auto xy : {std::pair<double, double>{.30, .235}, {.30, -.235}, {-.30, -.235}, {-.30, .235}}) {
    geometry_msgs::msg::Point p; p.x = xy.first; p.y = xy.second; footprint.push_back(p);
  }
  EXPECT_TRUE(footprintIsFree(map, 2, 2, 0, footprint));
  EXPECT_FALSE(footprintIsFree(map, 2, 2, M_PI/4, footprint));
  map.setCost(80, 80, nav2_costmap_2d::NO_INFORMATION);
  EXPECT_FALSE(footprintIsFree(map, 2, 2, 0, footprint));
}

TEST(CollisionGuard, ChecksRotatingChassisAgainstNarrowWalls)
{
  nav2_costmap_2d::Costmap2D map(200, 200, .025, 0, 0, 0);
  for (unsigned int x = 0; x < 200; ++x) {
    map.setCost(x, 65, nav2_costmap_2d::LETHAL_OBSTACLE);
    map.setCost(x, 94, nav2_costmap_2d::LETHAL_OBSTACLE);
  }
  std::vector<geometry_msgs::msg::Point> footprint;
  for (auto xy : {std::pair<double, double>{.30, .235}, {.30, -.235}, {-.30, -.235}, {-.30, .235}}) {
    geometry_msgs::msg::Point p; p.x = xy.first; p.y = xy.second; footprint.push_back(p);
  }
  EXPECT_TRUE(commandIsFree(map, 2, 2, 0, .15, 0, 0, 0, .36, &footprint, 0));
  EXPECT_FALSE(commandIsFree(map, 2, 2, 0, 0, 0, 0, 0, .36, &footprint, 1.0));
}
