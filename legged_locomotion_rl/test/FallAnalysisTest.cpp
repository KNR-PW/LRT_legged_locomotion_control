#include <gtest/gtest.h>

#include <functional>
#include <limits>
#include <stdexcept>
#include <vector>

#include <legged_locomotion_rl/core/FallAnalysis.hpp>

using namespace legged_locomotion_rl;
using legged_locomotion_controller::PlannedFoothold;

namespace
{
  constexpr double period = 0.01;

  FallAnalysis::Settings settings()
  {
    FallAnalysis::Settings settings;
    settings.window = 1.0;
    settings.fallTilt = 0.35;
    settings.fallDrop = 0.1;
    settings.missingContactDuration = 0.1;
    settings.earlyContactDuration = 0.05;
    settings.footholdEdgeMargin = 0.01;
    return settings;
  }

  // Foothold at x with the region |x| <= 0.1, |y| <= 0.1 on the plane z = 0
  PlannedFoothold squareFoothold(double x)
  {
    PlannedFoothold foothold;
    foothold.valid = true;
    foothold.position = Eigen::Vector3d(x, 0.0, 0.0);
    foothold.edgeNormals.resize(4, 3);
    foothold.edgeNormals << 1.0, 0.0, 0.0,
                            -1.0, 0.0, 0.0,
                            0.0, 1.0, 0.0,
                            0.0, -1.0, 0.0;
    foothold.edgeOffsets = Eigen::VectorXd::Constant(4, 0.1);
    return foothold;
  }

  // Step of an episode with two end effectors that stand, changed by the scenario of a test
  struct Step
  {
    FallAnalysis::BaseState base;
    std::vector<FallAnalysis::EndEffectorState> endEffectors = std::vector<FallAnalysis::EndEffectorState>(2);
    std::vector<PlannedFoothold> footholds = {squareFoothold(0.0), squareFoothold(0.0)};
  };

  using Scenario = std::function<void(double time, Step& step)>;

  bool isIn(double time, double start, double end)
  {
    return time > start - 0.5 * period && time < end - 0.5 * period;
  }

  // Episode from the time 0 to the duration, step k at k * period
  void run(FallAnalysis& analysis, double duration, const Scenario& scenario)
  {
    analysis.clear();
    for(int k = 0; k * period < duration + 0.5 * period; ++k)
    {
      Step step;
      step.base.time = k * period;
      step.base.height = 0.4;
      for(auto& endEffector: step.endEffectors)
      {
        endEffector.plannedContact = true;
        endEffector.measuredContact = true;
      }
      scenario(step.base.time, step);
      analysis.update(step.base, step.endEffectors, step.footholds);
    }
  }

  FallAnalysis::Report analyse(double duration, const Scenario& scenario, bool terminated = true)
  {
    FallAnalysis analysis(2, settings());
    run(analysis, duration, scenario);
    return analysis.getReport(terminated);
  }

  // Swing from liftOff to touchdown, first contact at the time contact
  void swing(FallAnalysis::EndEffectorState& state, double time, double liftOff, double touchdown, double contact)
  {
    if(isIn(time, liftOff, touchdown))
    {
      state.plannedContact = false;
      state.timeToTouchdown = touchdown - time;
    }
    if(isIn(time, liftOff, contact)) state.measuredContact = false;
  }

  // Robot tilts from the time to the end of the episode
  void tilt(Step& step, double time, double start)
  {
    if(time > start - 0.5 * period) step.base.tilt = 0.5;
  }
} // namespace

// Missed contact in the region of the foothold, outside of it (plan or end effector), at its edge and not known
TEST(FallAnalysisTest, missedContactPlaces)
{
  const auto cause = [](double foothold, double planned, double position, bool known)
  {
    return analyse(3.0, [&](double time, Step& step)
    {
      step.footholds[1] = known ? squareFoothold(foothold) : PlannedFoothold();
      step.endEffectors[1].plannedPosition.x() = planned;
      step.endEffectors[1].position.x() = position;
      step.endEffectors[1].clearance = 0.08;
      swing(step.endEffectors[1], time, 1.7, 2.0, 3.0);
      tilt(step, time, 2.5);
    });
  };

  const auto inside = cause(0.0, 0.0, 0.0, true);
  EXPECT_EQ(inside.cause, FallAnalysis::MISSED_INSIDE);
  EXPECT_EQ(inside.fallStart, FallAnalysis::TILTED);
  EXPECT_NEAR(inside.fallStartTime, 2.5, 1e-9);
  ASSERT_EQ(inside.events.size(), 1u);
  EXPECT_EQ(inside.events[0].endEffector, 1);
  EXPECT_NEAR(inside.events[0].start, 2.0, 1e-9);
  EXPECT_NEAR(inside.events[0].value, 0.08, 1e-9);

  EXPECT_EQ(cause(0.0, 0.0, 0.12, true).cause, FallAnalysis::MISSED_OUTSIDE);
  EXPECT_EQ(cause(0.0, 0.12, 0.12, true).cause, FallAnalysis::MISSED_PLANNED_OUTSIDE);
  EXPECT_EQ(cause(0.095, 0.12, 0.12, true).cause, FallAnalysis::MISSED_FOOTHOLD_AT_EDGE);
  EXPECT_EQ(cause(0.0, 0.0, 0.0, false).cause, FallAnalysis::MISSED_REGION_NOT_KNOWN);
}

// Late contact shorter than the missing contact duration is not an event, a stance without any contact is
TEST(FallAnalysisTest, missedContactDuration)
{
  const auto late = [](double delay, double stanceEnd)
  {
    return analyse(3.0, [&](double time, Step& step)
    {
      swing(step.endEffectors[0], time, 1.7, 2.0, 2.0 + delay);
      if(time > stanceEnd - 0.5 * period)
      {
        step.endEffectors[0].plannedContact = false;
        step.endEffectors[0].measuredContact = false;
      }
      tilt(step, time, 2.5);
    });
  };
  EXPECT_EQ(late(0.09, 5.0).cause, FallAnalysis::NOT_KNOWN);
  EXPECT_EQ(late(0.12, 5.0).cause, FallAnalysis::MISSED_INSIDE);
  EXPECT_EQ(late(0.12, 5.0).events.size(), 1u);

  // Stance of 0.06 s: without contact, with contact in its last 0.02 s
  EXPECT_EQ(late(0.5, 2.06).cause, FallAnalysis::MISSED_INSIDE);
  EXPECT_EQ(late(0.04, 2.06).cause, FallAnalysis::NOT_KNOWN);

  // Contact that ends just before the lift off
  const auto early = analyse(3.0, [](double time, Step& step)
  {
    swing(step.endEffectors[0], time, 2.0, 2.3, 2.3);
    if(isIn(time, 1.95, 2.0)) step.endEffectors[0].measuredContact = false;
    tilt(step, time, 2.5);
  });
  EXPECT_TRUE(early.events.empty());
}

// Contact measured in the stance or just before the touchdown and lost, stance since the first update
TEST(FallAnalysisTest, contactLost)
{
  const auto lost = [](double contactStart, double contactEnd)
  {
    return analyse(3.0, [&](double time, Step& step)
    {
      swing(step.endEffectors[0], time, 1.6, 2.0, contactStart);
      if(isIn(time, contactEnd, 2.4))
      {
        step.endEffectors[0].measuredContact = false;
        step.endEffectors[0].clearance = time < 2.2 ? 0.03 : 0.06;
      }
      tilt(step, time, 2.5);
    });
  };
  const auto stance = lost(2.02, 2.1);
  EXPECT_EQ(stance.cause, FallAnalysis::CONTACT_LOST);
  ASSERT_EQ(stance.events.size(), 1u);
  EXPECT_NEAR(stance.events[0].start, 2.1, 1e-9);
  EXPECT_NEAR(stance.events[0].end, 2.39, 1e-9);
  EXPECT_NEAR(stance.events[0].value, 0.06, 1e-9);
  EXPECT_EQ(lost(1.96, 1.98).cause, FallAnalysis::CONTACT_LOST);
  EXPECT_EQ(lost(2.02, 2.35).cause, FallAnalysis::NOT_KNOWN);

  // Contact in the middle of the swing is a stumble, the touchdown after it is missed
  const auto stumble = lost(1.8, 1.85);
  EXPECT_EQ(stumble.cause, FallAnalysis::MISSED_INSIDE);
  ASSERT_EQ(stumble.events.size(), 2u);
  EXPECT_EQ(stumble.events[0].cause, FallAnalysis::STUMBLE);

  const auto standing = analyse(1.5, [](double time, Step& step)
  {
    step.endEffectors[0].measuredContact = time < 0.5;
    tilt(step, time, 1.0);
  });
  EXPECT_EQ(standing.cause, FallAnalysis::CONTACT_LOST);

  // Without contact since the first update there was no planned touchdown to miss
  const auto withoutContact = analyse(1.5, [](double time, Step& step)
  {
    step.endEffectors[0].measuredContact = false;
    tilt(step, time, 1.0);
  });
  EXPECT_EQ(withoutContact.cause, FallAnalysis::CONTACT_LOST);
}

// Contact in the planned swing long before the touchdown, once per swing, not just after the lift off
TEST(FallAnalysisTest, stumble)
{
  const auto touch = [](double start, double end)
  {
    return analyse(3.0, [&](double time, Step& step)
    {
      swing(step.endEffectors[0], time, 1.6, 2.0, 2.0);
      if(isIn(time, start, end) || isIn(time, start + 0.1, end + 0.1)) step.endEffectors[0].measuredContact = true;
      tilt(step, time, 2.5);
    });
  };
  const auto report = touch(1.75, 1.77);
  EXPECT_EQ(report.cause, FallAnalysis::STUMBLE);
  ASSERT_EQ(report.events.size(), 1u);
  EXPECT_NEAR(report.events[0].value, 0.25, 1e-9);
  EXPECT_EQ(touch(1.96, 1.97).cause, FallAnalysis::NOT_KNOWN);
  EXPECT_EQ(touch(1.60, 1.61).events.size(), 1u);
  EXPECT_NEAR(touch(1.60, 1.61).events[0].start, 1.7, 1e-9);

  // Every swing can have one
  const auto twoSwings = analyse(3.0, [](double time, Step& step)
  {
    swing(step.endEffectors[0], time, 1.6, 1.9, 1.9);
    swing(step.endEffectors[0], time, 2.0, 2.3, 2.3);
    if(isIn(time, 1.7, 1.72) || isIn(time, 2.1, 2.12)) step.endEffectors[0].measuredContact = true;
    tilt(step, time, 2.5);
  });
  EXPECT_EQ(twoSwings.events.size(), 2u);
}

// Events in the window before the start of the fall, not before it and not effects of the fall
TEST(FallAnalysisTest, window)
{
  const auto push = [](double start, double end, double force)
  {
    return analyse(4.0, [&](double time, Step& step)
    {
      if(isIn(time, start, end)) step.base.pushForce = force;
      if(time > 3.0 - 0.5 * period) step.base.height = 0.28;

      // Tilt without a fall, then effects of the fall
      if(isIn(time, 1.0, 1.2)) step.base.tilt = 0.5;
      if(time > 3.2) step.base.mpcDiverged = true;
    });
  };
  const auto report = push(2.5, 2.7, 50.0);
  EXPECT_EQ(report.fallStart, FallAnalysis::DROPPED);
  EXPECT_NEAR(report.fallStartTime, 3.0, 1e-9);
  EXPECT_EQ(report.cause, FallAnalysis::PUSH);
  ASSERT_EQ(report.events.size(), 1u);
  EXPECT_NEAR(report.events[0].value, 50.0, 1e-9);
  EXPECT_EQ(report.events[0].endEffector, -1);

  EXPECT_EQ(push(1.0, 1.9, 50.0).cause, FallAnalysis::NOT_KNOWN);
  EXPECT_EQ(push(1.0, 2.2, 50.0).cause, FallAnalysis::PUSH);
  EXPECT_EQ(push(3.1, 3.5, 50.0).cause, FallAnalysis::NOT_KNOWN);
}

// Missed contacts before other causes, the one highest above the terrain of several missed contacts
TEST(FallAnalysisTest, choiceOfCause)
{
  const auto cause = [](double firstClearance, double secondClearance)
  {
    return analyse(3.0, [&](double time, Step& step)
    {
      step.base.pushForce = 20.0;
      step.base.mpcDiverged = isIn(time, 2.3, 2.4);
      step.endEffectors[0].clearance = firstClearance;
      step.endEffectors[1].clearance = secondClearance;
      step.endEffectors[1].position.x() = 0.12;
      swing(step.endEffectors[0], time, 1.7, 2.0, firstClearance > 0.0 ? 2.2 : 2.0);
      swing(step.endEffectors[1], time, 1.8, 2.1, secondClearance > 0.0 ? 2.3 : 2.1);
      tilt(step, time, 2.5);
    }).cause;
  };
  EXPECT_EQ(cause(0.02, 0.07), FallAnalysis::MISSED_OUTSIDE);
  EXPECT_EQ(cause(0.07, 0.02), FallAnalysis::MISSED_INSIDE);
  EXPECT_EQ(cause(0.0, 0.0), FallAnalysis::MPC_DIVERGED);
}

// Terminations without a falling robot: diverged MPC solutions or an error of the controller
TEST(FallAnalysisTest, controllerFailures)
{
  const auto diverged = analyse(2.0, [](double time, Step& step) {step.base.mpcDiverged = isIn(time, 1.9, 3.0);});
  EXPECT_EQ(diverged.fallStart, FallAnalysis::NOT_FALLING);
  EXPECT_NEAR(diverged.fallStartTime, 2.0, 1e-9);
  EXPECT_EQ(diverged.cause, FallAnalysis::MPC_DIVERGED);
  ASSERT_EQ(diverged.events.size(), 1u);
  EXPECT_NEAR(diverged.events[0].value, 11.0, 1e-9);

  const auto failed = analyse(2.0, [](double, Step& step) {step.base.pushForce = 20.0;});
  EXPECT_EQ(failed.cause, FallAnalysis::CONTROLLER_FAILED);
  EXPECT_EQ(failed.events.size(), 1u);

  // Ended before the first control step
  const FallAnalysis analysis(2, settings());
  EXPECT_EQ(analysis.getReport(true).cause, FallAnalysis::CONTROLLER_FAILED);
  EXPECT_EQ(analysis.getReport(true).referenceWindows, 0u);
}

// Windows without a fall: whole episode without a fall, until the window of the fall otherwise
TEST(FallAnalysisTest, referenceWindows)
{
  const Scenario scenario = [](double time, Step& step)
  {
    if(isIn(time, 0.5, 0.6) || isIn(time, 4.5, 4.6)) step.base.pushForce = 50.0;
    tilt(step, time, 4.8);
  };
  const auto walking = analyse(4.7, scenario, false);
  EXPECT_FALSE(walking.terminated);
  EXPECT_TRUE(walking.events.empty());
  EXPECT_EQ(walking.referenceWindows, 4u);
  EXPECT_EQ(walking.referenceEvents[FallAnalysis::PUSH], 1u);

  const auto fall = analyse(5.0, scenario);
  EXPECT_EQ(fall.referenceWindows, 3u);
  EXPECT_EQ(fall.referenceEvents[FallAnalysis::PUSH], 1u);

  FallAnalysis::Counters counters;
  counters.add(walking);
  counters.add(fall);
  FallAnalysis::Counters sum;
  sum.add(counters);
  sum.add(counters);
  EXPECT_EQ(sum.falls, 2u);
  EXPECT_EQ(sum.referenceWindows, 14u);
  EXPECT_EQ(sum.causes[FallAnalysis::PUSH].falls, 2u);
  EXPECT_EQ(sum.causes[FallAnalysis::PUSH].fallEvents, 2u);
  EXPECT_EQ(sum.causes[FallAnalysis::PUSH].referenceEvents, 4u);
}

// Nothing of the previous episode is left after clear()
TEST(FallAnalysisTest, clear)
{
  FallAnalysis analysis(2, settings());
  run(analysis, 3.0, [](double time, Step& step)
  {
    step.base.height = 0.6;
    step.base.pushForce = 20.0;
    step.base.mpcDiverged = true;
    swing(step.endEffectors[0], time, 1.7, 2.0, 4.0);
    tilt(step, time, 2.5);
  });
  run(analysis, 1.5, [](double, Step&) {});
  const auto report = analysis.getReport(false);
  EXPECT_EQ(report.fallStart, FallAnalysis::NOT_FALLING);
  EXPECT_EQ(report.referenceWindows, 1u);
  for(const size_t events: report.referenceEvents) EXPECT_EQ(events, 0u);

  // Events that last at the end of an episode are not continued in the next one
  const Scenario lasting = [](double, Step& step)
  {
    step.base.pushForce = 20.0;
    step.base.mpcDiverged = true;
    step.endEffectors[0].measuredContact = false;
  };
  run(analysis, 0.5, lasting);
  run(analysis, 0.8, lasting);
  const auto next = analysis.getReport(true);
  ASSERT_EQ(next.events.size(), 3u);
  for(const auto& event: next.events)
  {
    EXPECT_NEAR(event.start, 0.0, 1e-9);
    EXPECT_NEAR(event.end, 0.8, 1e-9);
  }
}

TEST(FallAnalysisTest, invalidArguments)
{
  EXPECT_THROW(FallAnalysis(0, settings()), std::invalid_argument);
  EXPECT_THROW(FallAnalysis(9, settings()), std::invalid_argument);
  for(const double value: {0.0, -1.0, std::numeric_limits<double>::infinity()})
  {
    auto window = settings();
    window.window = value;
    EXPECT_THROW(FallAnalysis(2, window), std::invalid_argument);
    auto tilt = settings();
    tilt.fallTilt = value;
    EXPECT_THROW(FallAnalysis(2, tilt), std::invalid_argument);
    auto drop = settings();
    drop.fallDrop = value;
    EXPECT_THROW(FallAnalysis(2, drop), std::invalid_argument);
    auto missing = settings();
    missing.missingContactDuration = value;
    EXPECT_THROW(FallAnalysis(2, missing), std::invalid_argument);
    auto early = settings();
    early.earlyContactDuration = value;
    EXPECT_THROW(FallAnalysis(2, early), std::invalid_argument);
  }
  FallAnalysis analysis(2, settings());
  EXPECT_THROW(analysis.update({}, std::vector<FallAnalysis::EndEffectorState>(1), std::vector<PlannedFoothold>(2)),
    std::invalid_argument);
  EXPECT_THROW(analysis.update({}, std::vector<FallAnalysis::EndEffectorState>(2), std::vector<PlannedFoothold>(1)),
    std::invalid_argument);
}
