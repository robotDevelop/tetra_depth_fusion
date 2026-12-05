#include <gtest/gtest.h>
#include "tetra_navigation2/ground_plane.hpp"

using tetra_navigation2::fitGroundPlane;

TEST(GroundPlane, TiltedFloorWithSmallUndulationsAndObstacleOutliers)
{
  std::vector<Eigen::Vector3d> points;
  for (int ix = 0; ix < 50; ++ix) {
    for (int iy = 0; iy < 30; ++iy) {
      const double x = 0.4 + ix * 0.025, y = -0.4 + iy * 0.025;
      const double z = -0.015 * x + 0.003 * y + 0.0015;
      points.emplace_back(x, y, z + 0.002 * std::sin(7 * x) * std::cos(8 * y));
      if (ix % 4 == 0) {points.emplace_back(x, y, z + 0.05);}
    }
  }
  const auto plane = fitGroundPlane(points);
  ASSERT_TRUE(plane.valid);
  for (double x : {0.5, 1.0, 1.5}) {
    const double floor_z = -0.015 * x + 0.0015;
    EXPECT_NEAR(plane.height({x, 0, floor_z}), 0.0, 0.003);
    // A physical 3 cm object is below absolute z=3 cm on this floor.
    EXPECT_GT(plane.height({x, 0, floor_z + 0.030}), 0.025);
    EXPECT_LT(plane.height({x, 0, floor_z + 0.010}), 0.025);
  }
}

TEST(GroundPlane, RejectsMissingFloorAndTinyPatches)
{
  EXPECT_FALSE(fitGroundPlane({}).valid);
  std::vector<Eigen::Vector3d> patch;
  for (int i = 0; i < 400; ++i) {
    patch.emplace_back(.5 + (i % 20) * .001, (i / 20) * .001, 0.0);
  }
  EXPECT_FALSE(fitGroundPlane(patch).valid);
}

TEST(GroundPlane, RejectsWallsAndElevatedTabletops)
{
  std::vector<Eigen::Vector3d> wall, tabletop;
  for (int i = 0; i < 40; ++i) {
    for (int j = 0; j < 30; ++j) {
      wall.emplace_back(1.0, j * .02, i * .02);
      tabletop.emplace_back(.4 + i * .02, j * .02, .4);
    }
  }
  EXPECT_FALSE(fitGroundPlane(wall).valid);
  EXPECT_FALSE(fitGroundPlane(tabletop).valid);
}
