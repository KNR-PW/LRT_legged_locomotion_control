#include <gtest/gtest.h>

#include <bitset>
#include <cmath>
#include <stdexcept>
#include <vector>

#include <Eigen/Geometry>

#include <legged_locomotion_controller/PlannedFoothold.hpp>

using namespace legged_locomotion_controller;
using ocs2::scalar_t;
using vector3 = Eigen::Matrix<scalar_t, 3, 1>;

namespace
{
  /**
   * Square region with the half width around the foothold in the terrain plane rotated by the rotation from the
   * world to the terrain frame, with edges as in the foot placement constraint of the MPC
   * (A_terrain * diag(1, 1, 0) * R * (p - p_0) + b_terrain >= 0)
   */
  PlannedFoothold squareFoothold(const vector3& position, const Eigen::Matrix<scalar_t, 3, 3>& rotationToTerrain,
    scalar_t halfWidth, scalar_t touchdownTime = 0.0)
  {
    PlannedFoothold foothold;
    foothold.valid = true;
    foothold.touchdownTime = touchdownTime;
    foothold.position = position;
    const std::vector<Eigen::Matrix<scalar_t, 2, 1>> insideNormals = {{1.0, 0.0}, {0.0, 1.0}, {-1.0, 0.0},
      {0.0, -1.0}};
    foothold.edgeNormals.resize(4, 3);
    foothold.edgeOffsets.resize(4);
    for(size_t i = 0; i < 4; ++i)
    {
      foothold.edgeNormals.row(i) = insideNormals[i].transpose() * rotationToTerrain.topRows<2>();
      foothold.edgeOffsets(i) = halfWidth - foothold.edgeNormals.row(i).dot(position);
    }
    return foothold;
  }

  PlannedFoothold foothold(scalar_t touchdownTime, scalar_t x)
  {
    return squareFoothold(vector3(x, 0.0, 0.0), Eigen::Matrix<scalar_t, 3, 3>::Identity(), 0.1, touchdownTime);
  }

  std::bitset<8> flags(bool first, bool second = false)
  {
    std::bitset<8> result;
    result[0] = first;
    result[1] = second;
    return result;
  }
} // namespace

// Distance to the edges along the terrain plane, positive inside, independent of the distance to the plane
TEST(PlannedFootholdTest, edgeDistance)
{
  const Eigen::Matrix<scalar_t, 3, 3> rotationToTerrain =
    Eigen::AngleAxis<scalar_t>(0.3, vector3::UnitY()).toRotationMatrix().transpose();
  const vector3 position(0.4, -0.2, 0.1);
  const auto region = squareFoothold(position, rotationToTerrain, 0.1);
  ASSERT_TRUE(region.hasRegion());

  // Point in terrain coordinates (along the plane x, y, normal z) to the world frame
  const auto toWorld = [&](scalar_t x, scalar_t y, scalar_t z)
  {
    return vector3(position + rotationToTerrain.transpose() * vector3(x, y, z));
  };
  EXPECT_NEAR(region.getEdgeDistance(position), 0.1, 1e-12);
  EXPECT_NEAR(region.getEdgeDistance(toWorld(0.06, 0.0, 0.0)), 0.04, 1e-12);
  EXPECT_NEAR(region.getEdgeDistance(toWorld(0.06, 0.0, 0.2)), 0.04, 1e-12);
  EXPECT_NEAR(region.getEdgeDistance(toWorld(0.0, -0.13, 0.0)), -0.03, 1e-12);
  EXPECT_NEAR(region.getEdgeDistance(toWorld(-0.12, 0.15, 0.0)), -0.05, 1e-12);

  PlannedFoothold withoutRegion;
  withoutRegion.valid = true;
  EXPECT_FALSE(withoutRegion.hasRegion());
  EXPECT_TRUE(std::isnan(withoutRegion.getEdgeDistance(position)));
}

// Next touchdown in swing, touchdown of the stance in contact, none after the last touchdown of the policy
TEST(PlannedFootholdSelectorTest, swingAndStance)
{
  PlannedFootholdSelector selector(2);
  for(const auto& planned: selector.getFootholds()) EXPECT_FALSE(planned.valid);

  selector.setTouchdowns({{foothold(1.0, 0.1), foothold(2.0, 0.2)}, {}});

  // Stance since reset (no touchdown before it in the policy)
  EXPECT_FALSE(selector.update(0.5, flags(true, true))[0].valid);

  const auto& footholds = selector.update(0.6, flags(false, true));
  ASSERT_TRUE(footholds[0].valid);
  EXPECT_DOUBLE_EQ(footholds[0].touchdownTime, 1.0);
  EXPECT_DOUBLE_EQ(footholds[0].position.x(), 0.1);
  EXPECT_FALSE(footholds[1].valid);

  // At the touchdown time: swing goes to it, stance starts with it
  EXPECT_DOUBLE_EQ(selector.update(1.0, flags(false, true))[0].touchdownTime, 1.0);
  EXPECT_DOUBLE_EQ(selector.update(1.0, flags(true, true))[0].touchdownTime, 1.0);
  EXPECT_DOUBLE_EQ(selector.update(1.4, flags(true, true))[0].touchdownTime, 1.0);

  EXPECT_DOUBLE_EQ(selector.update(1.5, flags(false, true))[0].touchdownTime, 2.0);
  EXPECT_DOUBLE_EQ(selector.update(2.1, flags(true, true))[0].touchdownTime, 2.0);

  // Swing without a touchdown in the policy
  EXPECT_FALSE(selector.update(2.5, flags(false, false))[0].valid);
  EXPECT_FALSE(selector.getFootholds()[1].valid);
}

// Stance that started before the policy keeps the foothold of its swing, reset clears all footholds
TEST(PlannedFootholdSelectorTest, stanceFromOlderPolicy)
{
  PlannedFootholdSelector selector(1);
  selector.setTouchdowns({{foothold(1.0, 0.1)}});
  EXPECT_DOUBLE_EQ(selector.update(0.99, flags(false))[0].position.x(), 0.1);

  // New policy starts after the touchdown at 1.0
  selector.setTouchdowns({{foothold(1.8, 0.3)}});
  const auto& footholds = selector.update(1.01, flags(true));
  ASSERT_TRUE(footholds[0].valid);
  EXPECT_DOUBLE_EQ(footholds[0].touchdownTime, 1.0);
  EXPECT_DOUBLE_EQ(footholds[0].position.x(), 0.1);
  EXPECT_TRUE(footholds[0].hasRegion());

  EXPECT_DOUBLE_EQ(selector.update(1.5, flags(false))[0].position.x(), 0.3);

  selector.reset();
  EXPECT_FALSE(selector.getFootholds()[0].valid);
  EXPECT_FALSE(selector.update(1.6, flags(true))[0].valid);
  EXPECT_FALSE(selector.update(1.7, flags(false))[0].valid);
}

TEST(PlannedFootholdSelectorTest, invalidTouchdowns)
{
  EXPECT_THROW(PlannedFootholdSelector(9), std::invalid_argument);

  PlannedFootholdSelector selector(2);
  EXPECT_THROW(selector.setTouchdowns({{foothold(1.0, 0.0)}}), std::invalid_argument);
  EXPECT_THROW(selector.setTouchdowns({{foothold(2.0, 0.0), foothold(1.0, 0.0)}, {}}), std::invalid_argument);
  EXPECT_THROW(selector.setTouchdowns({{PlannedFoothold()}, {}}), std::invalid_argument);
  EXPECT_NO_THROW(selector.setTouchdowns({{foothold(1.0, 0.0), foothold(2.0, 0.0)}, {}}));
}
