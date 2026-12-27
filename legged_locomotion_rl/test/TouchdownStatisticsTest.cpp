#include <gtest/gtest.h>

#include <bitset>
#include <stdexcept>
#include <vector>

#include <legged_locomotion_rl/core/TouchdownStatistics.hpp>

using namespace legged_locomotion_rl;
using legged_locomotion_controller::PlannedFoothold;
using vector3_t = TouchdownStatistics::vector3_t;

namespace
{
  constexpr double lateDuration = 0.1;
  constexpr double edgeMargin = 0.01;

  // Foothold at x with the region |x| <= 0.1, |y| <= 0.1 on the plane z = 0
  PlannedFoothold squareFoothold(double x)
  {
    PlannedFoothold foothold;
    foothold.valid = true;
    foothold.position = vector3_t(x, 0.0, 0.035);
    foothold.edgeNormals.resize(4, 3);
    foothold.edgeNormals << 1.0, 0.0, 0.0,
                            -1.0, 0.0, 0.0,
                            0.0, 1.0, 0.0,
                            0.0, -1.0, 0.0;
    foothold.edgeOffsets = Eigen::VectorXd::Constant(4, 0.1);
    return foothold;
  }

  vector3_t point(double x)
  {
    return vector3_t(x, 0.0, 0.035);
  }

  std::bitset<8> flags(bool first, bool second)
  {
    std::bitset<8> result;
    result[0] = first;
    result[1] = second;
    return result;
  }
} // namespace

// First category that fits: region, foothold at the edge, MPC end effector outside, end effector outside, inside
TEST(TouchdownStatisticsTest, classify)
{
  const TouchdownStatistics statistics(1, lateDuration, edgeMargin);

  EXPECT_EQ(statistics.classify(PlannedFoothold(), point(0.0), point(0.0)), TouchdownStatistics::REGION_NOT_KNOWN);
  PlannedFoothold withoutRegion;
  withoutRegion.valid = true;
  EXPECT_EQ(statistics.classify(withoutRegion, point(0.0), point(0.0)), TouchdownStatistics::REGION_NOT_KNOWN);

  EXPECT_EQ(statistics.classify(squareFoothold(0.095), point(0.0), point(0.0)),
    TouchdownStatistics::FOOTHOLD_AT_EDGE);
  EXPECT_EQ(statistics.classify(squareFoothold(0.095), point(0.12), point(0.12)),
    TouchdownStatistics::FOOTHOLD_AT_EDGE);
  EXPECT_EQ(statistics.classify(squareFoothold(0.0), point(0.12), point(0.0)), TouchdownStatistics::PLANNED_OUTSIDE);
  EXPECT_EQ(statistics.classify(squareFoothold(0.0), point(0.05), point(-0.11)), TouchdownStatistics::OUTSIDE);
  EXPECT_EQ(statistics.classify(squareFoothold(0.0), point(0.05), point(0.09)), TouchdownStatistics::INSIDE);

  EXPECT_EQ(TouchdownStatistics::getCategoryNames().size(), static_cast<size_t>(TouchdownStatistics::CATEGORY_NUMBER));
}

// Touchdowns start when the planned contact switches on, they are late without contact for the late duration or
// until the planned stance ends, touchdowns in progress at clear() are not counted
TEST(TouchdownStatisticsTest, lateTouchdowns)
{
  TouchdownStatistics statistics(2, lateDuration, edgeMargin);
  const std::vector<PlannedFoothold> footholds = {squareFoothold(0.0), squareFoothold(0.0)};
  const std::vector<vector3_t> planned = {point(0.0), point(0.0)};
  const std::vector<vector3_t> inside = {point(0.0), point(0.0)};
  const std::vector<vector3_t> outside = {point(0.2), point(0.2)};
  const auto& counters = statistics.getCounters();
  const auto count = [&](TouchdownStatistics::Category category) {return counters[category].touchdowns;};
  const auto late = [&](TouchdownStatistics::Category category) {return counters[category].late;};

  // Planned contact in the first update is not a touchdown
  statistics.update(0.0, flags(true, false), flags(true, false), footholds, planned, inside);
  statistics.update(0.01, flags(false, false), flags(false, false), footholds, planned, inside);

  // End effector 0 inside its region touches down 0.05 s late, end effector 1 outside never in 0.1 s
  statistics.update(0.10, flags(true, true), flags(false, false), footholds, planned, {point(0.0), point(0.2)});
  statistics.update(0.15, flags(true, true), flags(true, false), footholds, planned, inside);
  EXPECT_EQ(count(TouchdownStatistics::INSIDE), 1u);
  EXPECT_EQ(late(TouchdownStatistics::INSIDE), 0u);
  EXPECT_EQ(count(TouchdownStatistics::OUTSIDE), 0u);
  statistics.update(0.199, flags(true, true), flags(true, false), footholds, planned, inside);
  EXPECT_EQ(count(TouchdownStatistics::OUTSIDE), 0u);
  statistics.update(0.20, flags(true, true), flags(true, false), footholds, planned, inside);
  EXPECT_EQ(count(TouchdownStatistics::OUTSIDE), 1u);
  EXPECT_EQ(late(TouchdownStatistics::OUTSIDE), 1u);

  // Contact at the planned touchdown, then a stance that ends without contact (late)
  statistics.update(0.25, flags(false, false), flags(false, false), footholds, planned, inside);
  statistics.update(0.30, flags(true, true), flags(true, false), footholds, planned, inside);
  EXPECT_EQ(count(TouchdownStatistics::INSIDE), 2u);
  statistics.update(0.33, flags(true, false), flags(true, false), footholds, planned, inside);
  EXPECT_EQ(count(TouchdownStatistics::INSIDE), 3u);
  EXPECT_EQ(late(TouchdownStatistics::INSIDE), 1u);

  // Touchdown in progress at the end of an episode is not counted (also when its contact comes after clear()),
  // nor the planned contact of the next first update
  statistics.update(0.40, flags(false, true), flags(false, false), footholds, planned, outside);
  statistics.clear();
  statistics.update(0.0, flags(true, true), flags(false, true), footholds, planned, inside);
  statistics.update(0.2, flags(true, true), flags(false, false), footholds, planned, inside);

  size_t touchdowns = 0;
  for(const auto& counter: counters) touchdowns += counter.touchdowns;
  EXPECT_EQ(touchdowns, 4u);

  TouchdownStatistics::Counters sum{};
  TouchdownStatistics::add(sum, counters);
  TouchdownStatistics::add(sum, counters);
  EXPECT_EQ(sum[TouchdownStatistics::INSIDE].touchdowns, 6u);
  EXPECT_EQ(sum[TouchdownStatistics::INSIDE].late, 2u);
}

TEST(TouchdownStatisticsTest, invalidArguments)
{
  EXPECT_THROW(TouchdownStatistics(0, lateDuration, edgeMargin), std::invalid_argument);
  EXPECT_THROW(TouchdownStatistics(9, lateDuration, edgeMargin), std::invalid_argument);
  EXPECT_THROW(TouchdownStatistics(1, 0.0, edgeMargin), std::invalid_argument);
  EXPECT_THROW(TouchdownStatistics(1, lateDuration, -0.01), std::invalid_argument);

  TouchdownStatistics statistics(2, lateDuration, edgeMargin);
  EXPECT_THROW(statistics.update(0.0, flags(true, true), flags(true, true), {squareFoothold(0.0)},
    {point(0.0), point(0.0)}, {point(0.0), point(0.0)}), std::invalid_argument);
}
