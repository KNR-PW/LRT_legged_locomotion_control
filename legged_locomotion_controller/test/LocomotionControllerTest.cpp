#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

// Full terrain type is needed to pass a terrain (also nullptr) to reset()
#include <terrain_model/core/TerrainModel.hpp>

#include <legged_locomotion_controller/LocomotionController.hpp>

using namespace ocs2;
using namespace legged_locomotion_controller;

namespace
{
  constexpr scalar_t infinityValue = std::numeric_limits<scalar_t>::infinity();
  constexpr scalar_t notANumber = std::numeric_limits<scalar_t>::quiet_NaN();

  // Robot configs of the ROS packages (MPC and WBC nodes)
  LocomotionController::Settings createSettings()
  {
    LocomotionController::Settings settings;
    settings.taskFile = std::string(MPC_CONFIG_DIRECTORY) + "/task.info";
    settings.modelFile = std::string(MPC_CONFIG_DIRECTORY) + "/legged_model.info";
    settings.wbcFile = std::string(WBC_CONFIG_DIRECTORY) + "/legged_wbc.info";
    settings.urdfFile = std::string(MPC_CONFIG_DIRECTORY) + "/meldog.urdf";
    return settings;
  }

  // Meldog standing still (joint angles of a standing robot in sim, T 0, H -0.8, K 1.6)
  LocomotionController::Observation standingObservation(const LocomotionController& controller, scalar_t time)
  {
    LocomotionController::Observation observation;
    observation.time = time;
    observation.basePosition = vector3_t(0.0, 0.0, 0.4);
    const auto& names = controller.getJointNames();
    observation.jointPositions = vector_t::Zero(names.size());
    observation.jointVelocities = vector_t::Zero(names.size());
    for(size_t i = 0; i < names.size(); ++i)
    {
      const char joint = names[i][2];  // T, H or K
      observation.jointPositions(i) = joint == 'H' ? -0.8 : (joint == 'K' ? 1.6 : 0.0);
    }
    observation.contacts = contact_flags_t((size_t(1) << controller.getEndEffectorNumber()) - 1);
    observation.contactsValid = true;
    return observation;
  }
} // namespace

TEST(LocomotionControllerTest, settings)
{
  auto settings = createSettings();
  settings.policyTimeout = 0.0;
  EXPECT_THROW(LocomotionController{settings}, std::invalid_argument);

  settings = createSettings();
  settings.policyDelay = -0.01;
  EXPECT_THROW(LocomotionController{settings}, std::invalid_argument);

  settings = createSettings();
  settings.maxDynamicsViolation = notANumber;
  EXPECT_THROW(LocomotionController{settings}, std::invalid_argument);

  // Policies would be too old when they are used (MPC period 25 ms): WBC would stand
  settings = createSettings();
  settings.policyTimeout = 0.1;
  settings.policyDelay = 0.08;
  EXPECT_THROW(LocomotionController{settings}, std::invalid_argument);
  settings.policyDelay = 0.07;
  EXPECT_NO_THROW(LocomotionController{settings});

  const LocomotionController controller(createSettings());
  EXPECT_EQ(controller.getJointNames().size(), 12u);
  EXPECT_EQ(controller.getEndEffectorNumber(), 4u);
  EXPECT_EQ(controller.getEndEffectorNames().size(), 4u);
  EXPECT_GT(controller.getRobotMass(), 0.0);
}

TEST(LocomotionControllerTest, standing)
{
  auto settings = createSettings();
  settings.policyDelay = 0.02;
  LocomotionController controller(settings);

  // Not started
  EXPECT_THROW(controller.step(standingObservation(controller, 0.0)), std::logic_error);
  EXPECT_THROW(controller.setCommand(0.0, 0.0, 0.0, 0.0), std::logic_error);
  EXPECT_THROW(controller.getMeasuredState(), std::logic_error);

  // Invalid reset
  EXPECT_THROW(controller.reset(standingObservation(controller, notANumber)), std::invalid_argument);
  EXPECT_THROW(controller.reset(standingObservation(controller, 0.0), nullptr), std::invalid_argument);

  controller.reset(standingObservation(controller, 10.0));

  // Command before the first solved WBC problem: standing torques, not zeros
  EXPECT_FALSE(controller.step(standingObservation(controller, 10.0)).jointTorques.isZero());

  // 0.2 s at the WBC rate: robot stands, MPC is solved every 25 ms
  const size_t steps = 100;
  size_t solvedSteps = 0;
  for(size_t k = 1; k <= steps; ++k)
  {
    const auto& command = controller.step(standingObservation(controller, 10.0 + 0.002 * k));
    EXPECT_TRUE(command.jointTorques.allFinite());
    if(!command.solved) continue;
    ++solvedSteps;

    EXPECT_TRUE(command.followingPolicy) << "step " << k;
    EXPECT_TRUE(command.jointPositions.allFinite());
    EXPECT_TRUE(command.jointVelocities.allFinite());
    EXPECT_LT(command.jointTorques.cwiseAbs().maxCoeff(), 35.0) << "step " << k;

    // Standing: all feet in contact, no planned contact switch
    EXPECT_EQ(controller.getContactFlags().count(), 4u);
    EXPECT_EQ(controller.getPlannedContactFlags().count(), 4u);
    for(size_t i = 0; i < 4; ++i)
    {
      EXPECT_EQ(controller.getTimesToTouchdown()[i], infinityValue);
      EXPECT_EQ(controller.getTimesToLiftOff()[i], infinityValue);
    }
  }
  EXPECT_GT(solvedSteps, steps * 9 / 10);
  EXPECT_LT(controller.getMpcPerformance().dynamicsViolationSSE, settings.maxDynamicsViolation);
  EXPECT_GT(controller.getMpcPerformance().solveDurationMs, 0.0);

  // Last valid MPC solution (solved at most 25 ms before the last step), times of the caller (reset at 10 s)
  const auto& solutionTimes = controller.getMpcSolutionTimes();
  const auto& solutionStates = controller.getMpcSolutionStates();
  const auto& solutionInputs = controller.getMpcSolutionInputs();
  ASSERT_FALSE(solutionTimes.empty());
  ASSERT_EQ(solutionStates.size(), solutionTimes.size());
  ASSERT_EQ(solutionInputs.size(), solutionTimes.size());
  EXPECT_GE(solutionTimes.front(), 10.0 + 0.002 * steps - 0.025 - 1e-9);
  EXPECT_LE(solutionTimes.front(), 10.0 + 0.002 * steps + 1e-9);
  EXPECT_GT(solutionTimes.back() - solutionTimes.front(), 0.5);
  for(size_t k = 0; k < solutionTimes.size(); ++k)
  {
    ASSERT_EQ(solutionStates[k].size(), controller.getMeasuredState().size());
    ASSERT_EQ(solutionInputs[k].size(), controller.getDesiredInput().size());
    EXPECT_TRUE(solutionStates[k].allFinite());
    EXPECT_TRUE(solutionInputs[k].allFinite());
  }
  EXPECT_NEAR(solutionStates.front()(8), 0.4, 0.01);  // base z of the standing robot

  // Standing robot: the feet carry its weight (forces are the first part of the input, 3 per end effector)
  scalar_t normalForce = 0.0;
  for(size_t i = 0; i < 4; ++i) normalForce += solutionInputs.front()(3 * i + 2);
  EXPECT_NEAR(normalForce, controller.getRobotMass() * 9.81, 0.1 * controller.getRobotMass() * 9.81);

  // Observations of the last step
  EXPECT_NEAR(controller.getMeasuredState()(8), 0.4, 1e-12);  // base z
  EXPECT_TRUE(controller.getDesiredState().allFinite());
  EXPECT_TRUE(controller.getDesiredInput().allFinite());
  EXPECT_EQ(controller.getGaitParameters().phaseOffsets.size(), 3u);
  EXPECT_TRUE(controller.getExternalWrench().isZero());

  // Inputs are checked
  EXPECT_THROW(controller.setCommand(notANumber, 0.0, 0.0, 0.0), std::invalid_argument);
  LocomotionController::GaitParameters gait;
  gait.steppingFrequency = 1.5;
  gait.swingRatio = 0.4;
  gait.phaseOffsets = {0.5};  // 3 offsets are needed
  EXPECT_THROW(controller.setGait(gait), std::invalid_argument);
  EXPECT_THROW(controller.setExternalWrench(vector6_t::Constant(infinityValue)), std::invalid_argument);

  // Invalid observation does not change the controller: time can be used again
  auto invalidObservation = standingObservation(controller, 10.3);
  invalidObservation.jointPositions(0) = notANumber;
  EXPECT_THROW(controller.step(invalidObservation), std::invalid_argument);
  EXPECT_NO_THROW(controller.step(standingObservation(controller, 10.202)));

  // Time can not go back
  EXPECT_THROW(controller.step(standingObservation(controller, 10.0)), std::invalid_argument);
}

TEST(LocomotionControllerTest, trotInPlace)
{
  LocomotionController controller(createSettings());
  controller.reset(standingObservation(controller, 0.0));

  LocomotionController::GaitParameters gait;
  gait.steppingFrequency = 1.6666666666666667;
  gait.swingRatio = 0.35;
  gait.phaseOffsets = {-0.5, -0.5, 0.0};
  controller.setGait(gait);
  EXPECT_DOUBLE_EQ(controller.getGaitParameters().swingRatio, 0.35);

  // Robot is not moved (no simulation), so this only checks that the plan switches to the trot:
  // some feet are planned in swing after the gait update offset, with a finite time to touchdown
  bool swingPlanned = false;
  for(size_t k = 0; k < 500; ++k)
  {
    auto observation = standingObservation(controller, 0.002 * k);
    // Contacts follow the plan, so the measured contacts do not stop the swing
    observation.contactsValid = false;
    const auto& command = controller.step(observation);
    EXPECT_TRUE(command.jointTorques.allFinite());

    const auto& planned = controller.getPlannedContactFlags();
    for(size_t i = 0; i < 4; ++i)
    {
      if(!planned[i])
      {
        swingPlanned = true;
        EXPECT_LT(controller.getTimesToTouchdown()[i], infinityValue) << "step " << k;
        EXPECT_EQ(controller.getTimesToLiftOff()[i], infinityValue) << "step " << k;
      }
    }
  }
  EXPECT_TRUE(swingPlanned);
}

// MPC solver with one thread (controllers of the training run in parallel threads) gives valid plans
TEST(LocomotionControllerTest, mpcThreadNumber)
{
  auto settings = createSettings();
  settings.mpcThreadNumber = 1;
  LocomotionController controller(settings);
  controller.reset(standingObservation(controller, 0.0));

  for(size_t k = 0; k < 100; ++k)
  {
    const auto& command = controller.step(standingObservation(controller, 0.002 * k));
    EXPECT_TRUE(command.jointTorques.allFinite()) << "step " << k;
    EXPECT_FALSE(command.mpcDiverged) << "step " << k;
  }
}

// Foot planned in stance without measured contact searches for the ground until its contact is measured
TEST(LocomotionControllerTest, contactSearch)
{
  LocomotionController controller(createSettings());
  controller.reset(standingObservation(controller, 0.0));
  EXPECT_TRUE(controller.getContactSearchFlags().none());

  size_t searchingSteps = 0;
  for(size_t k = 1; k <= 50; ++k)
  {
    auto observation = standingObservation(controller, 0.002 * k);
    observation.contacts[0] = false;
    const auto& command = controller.step(observation);
    EXPECT_TRUE(command.jointTorques.allFinite());
    EXPECT_TRUE(command.jointPositions.allFinite());
    EXPECT_TRUE(command.jointVelocities.allFinite());
    if(!command.followingPolicy) continue;

    ++searchingSteps;
    EXPECT_TRUE(controller.getContactSearchFlags()[0]) << "step " << k;
    EXPECT_EQ(controller.getContactSearchFlags().count(), 1u) << "step " << k;
    EXPECT_FALSE(controller.getContactFlags()[0]) << "step " << k;
  }
  EXPECT_GT(searchingSteps, 0u);

  // Contact is measured again: no search
  controller.step(standingObservation(controller, 0.102));
  EXPECT_TRUE(controller.getContactSearchFlags().none());
  EXPECT_EQ(controller.getContactFlags().count(), 4u);
}

// Footholds of a trot on the planar terrain: in swing the next touchdown at the planned time to touchdown, in stance
// the touchdown that started it, none in the stance since reset. Region of the planar terrain is the large
// triangle (-100, -100), (100, -100), (0, 100) around the foothold, its distances are without the terrain margin
TEST(LocomotionControllerTest, plannedFootholds)
{
  auto settings = createSettings();
  settings.policyDelay = 0.02;
  LocomotionController controller(settings);
  const scalar_t startTime = 10.0;
  controller.reset(standingObservation(controller, startTime));
  for(const auto& foothold: controller.getPlannedFootholds()) EXPECT_FALSE(foothold.valid);

  LocomotionController::GaitParameters gait;
  gait.steppingFrequency = 1.6666666666666667;
  gait.swingRatio = 0.35;
  gait.phaseOffsets = {-0.5, -0.5, 0.0};
  controller.setGait(gait);

  const scalar_t triangleEdgeDistance = 200.0 / std::sqrt(20.0);
  std::vector<bool> swung(4, false);
  size_t stanceSteps = 0;
  for(size_t k = 0; k < 500; ++k)
  {
    const scalar_t time = startTime + 0.002 * k;
    auto observation = standingObservation(controller, time);
    observation.contactsValid = false;
    controller.step(observation);

    const auto& planned = controller.getPlannedContactFlags();
    const auto& footholds = controller.getPlannedFootholds();
    const auto& desiredPositions = controller.getDesiredEndEffectorPositions();
    ASSERT_EQ(footholds.size(), 4u);
    ASSERT_EQ(desiredPositions.size(), 4u);
    for(size_t i = 0; i < 4; ++i)
    {
      EXPECT_TRUE(desiredPositions[i].allFinite()) << "step " << k;
      const auto& foothold = footholds[i];
      if(!planned[i])
      {
        swung[i] = true;
        ASSERT_TRUE(foothold.valid) << "step " << k << ", end effector " << i;
        EXPECT_NEAR(foothold.touchdownTime - time, controller.getTimesToTouchdown()[i], 1e-6) << "step " << k;
        ASSERT_TRUE(foothold.hasRegion()) << "step " << k << ", end effector " << i;
        EXPECT_NEAR(foothold.getEdgeDistance(foothold.position), triangleEdgeDistance, 1e-6) << "step " << k;
      }
      else if(swung[i])
      {
        ++stanceSteps;
        ASSERT_TRUE(foothold.valid) << "step " << k << ", end effector " << i;
        EXPECT_LE(foothold.touchdownTime, time + 1e-9) << "step " << k;

        // Robot is not moved: feet planned by the MPC stay near their footholds (legs are further apart, so this
        // also checks the end effector order)
        EXPECT_LT((desiredPositions[i] - foothold.position).head<2>().norm(), 0.1) << "step " << k;
      }
      else
      {
        EXPECT_FALSE(foothold.valid) << "step " << k << ", end effector " << i;
      }
    }
  }
  for(size_t i = 0; i < 4; ++i) EXPECT_TRUE(swung[i]) << "end effector " << i;
  EXPECT_GT(stanceSteps, 0u);
}
