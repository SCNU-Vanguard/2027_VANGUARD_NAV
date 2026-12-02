#include <cstdio>
#include <fstream>
#include <string>
#include <gtest/gtest.h>
#include "pb_nav2_plugins/layers/traversability_grid.hpp"

TEST(TraversabilityGrid, FiltersOnlyAnnotatedSurfaces)
{
  const std::string path = "/tmp/pb_nav2_surface_filter_test.grid";
  {
    std::ofstream out(path);
    out << ".05 560 300\n262 270 20 -.158 .092 .259\n"
        << "128 20 120 .06 1 0\n"
        << "129 20 254 .06 1 0\n";
  }
  pb_nav2_costmap_2d::TraversabilityGrid grid;
  grid.load(path);
  EXPECT_EQ(grid.at(13.125, 13.525)->cost, 20);
  EXPECT_EQ(grid.at(6.425, 1.025)->cost, 120);
  EXPECT_TRUE(grid.knownSurface(13.125, 13.525, -.158));
  EXPECT_TRUE(grid.knownSurface(13.125, 13.525, .092));
  EXPECT_TRUE(grid.knownSurface(13.125, 13.525, .259));
  EXPECT_FALSE(grid.knownSurface(13.125, 13.525, -.038));
  EXPECT_FALSE(grid.knownSurface(6.425, 1.025, .18));
  EXPECT_TRUE(grid.knownSurface(6.425, 1.025, .06));
  EXPECT_EQ(grid.at(6.475, 1.025)->cost, 254);
  EXPECT_FALSE(grid.knownSurface(6.475, 1.025, .06));
  EXPECT_EQ(grid.at(13.125, 13.025), nullptr);
  EXPECT_FALSE(grid.knownSurface(13.125, 13.025, .092));
  EXPECT_EQ(grid.at(-.01, 1), nullptr);
  EXPECT_EQ(grid.at(28, 15), nullptr);
  std::remove(path.c_str());
}

TEST(TraversabilityGrid, RejectsMalformedOrMissingAnnotations)
{
  pb_nav2_costmap_2d::TraversabilityGrid grid;
  EXPECT_THROW(grid.load("/tmp/no_such_traversability_annotation.grid"), std::invalid_argument);
  const std::string path = "/tmp/pb_nav2_invalid_surface_test.grid";
  {
    std::ofstream out(path);
    out << ".05 560 300\n560 270 20 -.158 .092 .259\n";
  }
  EXPECT_THROW(grid.load(path), std::invalid_argument);
  std::remove(path.c_str());
}
