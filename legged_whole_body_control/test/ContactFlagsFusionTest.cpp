#include <gtest/gtest.h>

#include <limits>
#include <vector>

#include <legged_whole_body_control/ContactFlagsFusion.hpp>

using namespace ocs2;
using namespace legged_whole_body_control;

namespace
{
  constexpr scalar_t infinity = std::numeric_limits<scalar_t>::infinity();

  contact_flags_t flags(bool first, bool second)
  {
    contact_flags_t result;
    result[0] = first;
    result[1] = second;
    return result;
  }
} // namespace

TEST(ComputeTimesToTouchdownTest, schedule)
{
  // Both in contact until 0.5, end effector 0 in swing between 0.5 and 1.0, then both in contact
  const std::vector<scalar_t> eventTimes = {0.5, 1.0};
  const std::vector<size_t> modeSequence = {0b11, 0b10, 0b11};
  std::vector<scalar_t> timesToTouchdown;

  computeTimesToTouchdown(eventTimes, modeSequence, 0.7, 2, timesToTouchdown);
  ASSERT_EQ(timesToTouchdown.size(), 2u);
  EXPECT_NEAR(timesToTouchdown[0], 0.3, 1e-12);
  EXPECT_EQ(timesToTouchdown[1], infinity);

  // In contact (also at the event time, mode at event time is the previous one)
  computeTimesToTouchdown(eventTimes, modeSequence, 0.2, 2, timesToTouchdown);
  EXPECT_EQ(timesToTouchdown[0], infinity);
  computeTimesToTouchdown(eventTimes, modeSequence, 0.5, 2, timesToTouchdown);
  EXPECT_EQ(timesToTouchdown[0], infinity);

  // Swing without touchdown in the schedule
  computeTimesToTouchdown({0.5}, {0b11, 0b10}, 0.7, 2, timesToTouchdown);
  EXPECT_EQ(timesToTouchdown[0], infinity);
}

TEST(ComputeTimesToLiftOffTest, schedule)
{
  // Both in contact until 0.5, end effector 0 in swing between 0.5 and 1.0, then both in contact
  const std::vector<scalar_t> eventTimes = {0.5, 1.0};
  const std::vector<size_t> modeSequence = {0b11, 0b10, 0b11};
  std::vector<scalar_t> timesToLiftOff;

  computeTimesToLiftOff(eventTimes, modeSequence, 0.2, 2, timesToLiftOff);
  ASSERT_EQ(timesToLiftOff.size(), 2u);
  EXPECT_NEAR(timesToLiftOff[0], 0.3, 1e-12);
  EXPECT_EQ(timesToLiftOff[1], infinity);

  // In swing, no lift off
  computeTimesToLiftOff(eventTimes, modeSequence, 0.7, 2, timesToLiftOff);
  EXPECT_EQ(timesToLiftOff[0], infinity);

  // At the event time the previous mode (contact) is active: lift off now
  computeTimesToLiftOff(eventTimes, modeSequence, 0.5, 2, timesToLiftOff);
  EXPECT_NEAR(timesToLiftOff[0], 0.0, 1e-12);
}

TEST(ContactFlagsFusionTest, plannedStanceFollowsSensor)
{
  ContactFlagsFusion fusion(2);
  fusion.reset(0.0, flags(true, true));
  const std::vector<scalar_t> noTouchdown = {infinity, infinity};

  EXPECT_EQ(fusion.update(0.01, flags(true, true), flags(true, true), noTouchdown), flags(true, true));
  // Late touchdown or slip: no contact, end effector searches for the ground
  EXPECT_EQ(fusion.update(0.02, flags(true, true), flags(true, false), noTouchdown), flags(true, false));
}

TEST(ContactFlagsFusionTest, earlyTouchdownIsLatchedUntilPlannedStance)
{
  ContactFlagsFusion fusion(2);
  fusion.reset(0.0, flags(true, true));

  // End effector 0 lifts off at 0.1, planned touchdown at 0.5
  EXPECT_EQ(fusion.update(0.1, flags(false, true), flags(false, true), {0.4, infinity}), flags(false, true));

  // Contact after mid-swing (0.3 s since lift off > 0.1 s to touchdown): early touchdown
  EXPECT_EQ(fusion.update(0.4, flags(false, true), flags(true, true), {0.1, infinity}), flags(true, true));

  // Sensor flickers after touchdown: contact is kept
  EXPECT_EQ(fusion.update(0.45, flags(false, true), flags(false, true), {0.05, infinity}), flags(true, true));

  // Planned stance: sensor again
  EXPECT_EQ(fusion.update(0.5, flags(true, true), flags(true, true), {infinity, infinity}), flags(true, true));
  EXPECT_EQ(fusion.update(0.51, flags(true, true), flags(false, true), {infinity, infinity}), flags(false, true));
}

TEST(ContactFlagsFusionTest, contactBeforeMidSwingIsLiftOff)
{
  ContactFlagsFusion fusion(2);
  fusion.reset(0.0, flags(true, true));

  // Lift off at 0.1, touchdown at 0.5, sensor still in contact at 0.15: end effector is lifting off
  EXPECT_EQ(fusion.update(0.1, flags(false, true), flags(true, true), {0.4, infinity}), flags(false, true));
  EXPECT_EQ(fusion.update(0.15, flags(false, true), flags(true, true), {0.35, infinity}), flags(false, true));
}

TEST(ContactFlagsFusionTest, delayedLiftOffWhenSupportIsMissing)
{
  ContactFlagsFusion fusion(2);
  fusion.reset(0.0, flags(true, true));

  // End effector 0 should lift off, but planned stance end effector 1 has no contact (late touchdown):
  // end effector 0 stays a support
  EXPECT_EQ(fusion.update(0.1, flags(false, true), flags(true, false), {0.4, infinity}), flags(true, false));
  EXPECT_EQ(fusion.update(0.3, flags(false, true), flags(true, false), {0.2, infinity}), flags(true, false));

  // Support is back: lift off starts now (0.3), so contact at 0.35 is not an early touchdown
  // (0.05 s since lift off < 0.15 s to touchdown)
  EXPECT_EQ(fusion.update(0.35, flags(false, true), flags(true, true), {0.15, infinity}), flags(false, true));
}

TEST(ContactFlagsFusionTest, searchForGroundAtLateTouchdown)
{
  ContactFlagsFusion fusion(2);
  fusion.reset(0.0, flags(true, true));

  // End effector 0 in swing from 0.1: no search in swing
  fusion.update(0.1, flags(false, true), flags(false, true), {0.4, infinity});
  EXPECT_EQ(fusion.getSearchFlags(), flags(false, false));

  // Planned touchdown at 0.5 without contact: search starts, it lasts until the measured contact
  EXPECT_EQ(fusion.update(0.5, flags(true, true), flags(false, true), {infinity, infinity}), flags(false, true));
  EXPECT_EQ(fusion.getSearchFlags(), flags(true, false));
  EXPECT_NEAR(fusion.getSearchDurations()[0], 0.0, 1e-12);
  fusion.update(0.53, flags(true, true), flags(false, true), {infinity, infinity});
  EXPECT_EQ(fusion.getSearchFlags(), flags(true, false));
  EXPECT_NEAR(fusion.getSearchDurations()[0], 0.03, 1e-12);
  EXPECT_EQ(fusion.getSearchDurations()[1], 0.0);

  EXPECT_EQ(fusion.update(0.56, flags(true, true), flags(true, true), {infinity, infinity}), flags(true, true));
  EXPECT_EQ(fusion.getSearchFlags(), flags(false, false));
  EXPECT_EQ(fusion.getSearchDurations()[0], 0.0);
}

TEST(ContactFlagsFusionTest, searchForGroundAfterLostContact)
{
  ContactFlagsFusion fusion(2);
  fusion.reset(0.0, flags(true, true));

  // Contact of end effector 1 lost in the planned stance at 0.2: search starts then, not at the touchdown
  fusion.update(0.1, flags(true, true), flags(true, true), {infinity, infinity});
  fusion.update(0.2, flags(true, true), flags(true, false), {infinity, infinity});
  fusion.update(0.25, flags(true, true), flags(true, false), {infinity, infinity});
  EXPECT_EQ(fusion.getSearchFlags(), flags(false, true));
  EXPECT_NEAR(fusion.getSearchDurations()[1], 0.05, 1e-12);

  // Planned lift off ends the search
  fusion.update(0.3, flags(true, false), flags(true, false), {infinity, 0.3});
  EXPECT_EQ(fusion.getSearchFlags(), flags(false, false));
  EXPECT_EQ(fusion.getSearchDurations()[1], 0.0);

  // Contact lost again in the next stance: a new search from that time
  fusion.update(0.6, flags(true, true), flags(true, true), {infinity, infinity});
  fusion.update(0.7, flags(true, true), flags(true, false), {infinity, infinity});
  EXPECT_NEAR(fusion.getSearchDurations()[1], 0.0, 1e-12);
  fusion.update(0.72, flags(true, true), flags(true, false), {infinity, infinity});
  EXPECT_NEAR(fusion.getSearchDurations()[1], 0.02, 1e-12);
}

TEST(ContactFlagsFusionTest, resetEndsSearch)
{
  ContactFlagsFusion fusion(2);
  fusion.reset(0.0, flags(true, true));
  fusion.update(0.1, flags(true, true), flags(false, true), {infinity, infinity});
  ASSERT_EQ(fusion.getSearchFlags(), flags(true, false));

  fusion.reset(0.2, flags(true, true));
  EXPECT_EQ(fusion.getSearchFlags(), flags(false, false));
  EXPECT_EQ(fusion.getSearchDurations()[0], 0.0);

  // After the reset the search starts again from the next update without contact
  fusion.update(0.3, flags(true, true), flags(false, true), {infinity, infinity});
  EXPECT_NEAR(fusion.getSearchDurations()[0], 0.0, 1e-12);
}
