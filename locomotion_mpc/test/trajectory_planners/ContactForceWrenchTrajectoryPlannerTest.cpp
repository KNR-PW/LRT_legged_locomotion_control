#include <gtest/gtest.h>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <stdexcept>

#include <legged_locomotion_mpc/trajectory_planners/ContactForceWrenchTrajectoryPlanner.hpp>

#include <floating_base_model/AccessHelperFunctions.hpp>
#include <floating_base_model/FloatingBaseModelPinocchioMapping.hpp>
#include <floating_base_model/FactoryFunctions.hpp>

#include <legged_locomotion_mpc/locomotion/GaitCommon.hpp>

#include "../include/definitions.hpp"

using namespace ocs2;
using namespace floating_base_model;
using namespace legged_locomotion_mpc;
using namespace legged_locomotion_mpc::planners;
using namespace legged_locomotion_mpc::locomotion;

const scalar_t tolerance = 1e-9;

TEST(ContactForceWrenchTrajectoryPlanner, updateTrajectory) 
{
  ocs2::PinocchioInterface interface = createPinocchioInterfaceFromUrdfFile(
    meldogWithBaseLinkUrdfFile, baseLink);
  const FloatingBaseModelInfo modelInfo = createFloatingBaseModelInfo(interface, 
    meldog3DofContactNames, meldog6DofContactNames);

  contact_flags_t zero = 0;

  contact_flags_t one;
  one[0] = 1;

  contact_flags_t two;
  two[0] = 1;
  two[1] = 1;

  contact_flags_t three;
  three[0] = 1;
  three[1] = 1;
  three[2] = 1;

  contact_flags_t four;
  four[0] = 1;
  four[1] = 1;
  four[2] = 1;
  four[3] = 1;

  contact_flags_t twoAgain;
  twoAgain[0] = 1;
  twoAgain[1] = 0;
  twoAgain[2] = 1;
  twoAgain[3] = 0;

  contact_flags_t threeAgain;
  threeAgain[0] = 1;
  threeAgain[1] = 0;
  threeAgain[2] = 1;
  threeAgain[3] = 1;

  contact_flags_t five;
  five[0] = 1;
  five[1] = 1;
  five[2] = 1;
  five[3] = 1;
  five[4] = 1;

  ModeSchedule modeSchedule;
  modeSchedule.clear();
  modeSchedule.eventTimes = {0.0, 0.2, 0.5, 0.7, 1.0, 1.5, 2.0};

  modeSchedule.modeSequence.push_back(contactFlags2ModeNumber(zero));
  modeSchedule.modeSequence.push_back(contactFlags2ModeNumber(one));
  modeSchedule.modeSequence.push_back(contactFlags2ModeNumber(two));
  modeSchedule.modeSequence.push_back(contactFlags2ModeNumber(three));
  modeSchedule.modeSequence.push_back(contactFlags2ModeNumber(four));
  modeSchedule.modeSequence.push_back(contactFlags2ModeNumber(five));
  modeSchedule.modeSequence.push_back(contactFlags2ModeNumber(twoAgain));
  modeSchedule.modeSequence.push_back(contactFlags2ModeNumber(threeAgain));
  
  TargetTrajectories targetTrajectories;

  targetTrajectories.timeTrajectory = modeSchedule.eventTimes;
  targetTrajectories.timeTrajectory.push_back(2.5);

  const size_t referenceSize = targetTrajectories.timeTrajectory.size();

  targetTrajectories.stateTrajectory.resize(referenceSize, 
    vector_t::Zero(modelInfo.stateDim));

  targetTrajectories.inputTrajectory.resize(referenceSize, 
    vector_t::Zero(modelInfo.inputDim));

  const vector3_t forceZero(0.0, 0.0, 0.0);
  const vector3_t forceOne(0.0, 0.0, modelInfo.robotMass / 1.0 * PLUS_GRAVITY_VALUE);
  const vector3_t forceTwo(0.0, 0.0, modelInfo.robotMass / 2.0 * PLUS_GRAVITY_VALUE);
  const vector3_t forceThree(0.0, 0.0, modelInfo.robotMass / 3.0 * PLUS_GRAVITY_VALUE);
  const vector3_t forceFour(0.0, 0.0, modelInfo.robotMass / 4.0 * PLUS_GRAVITY_VALUE);

  const vector_t zeroInput = utils::weightCompensatingInput(modelInfo, zero);
  const vector_t oneInput = utils::weightCompensatingInput(modelInfo, one);
  const vector_t twoInput = utils::weightCompensatingInput(modelInfo, two);
  const vector_t threeInput = utils::weightCompensatingInput(modelInfo, three);
  const vector_t fourInput = utils::weightCompensatingInput(modelInfo, four);
  const vector_t fiveInput = utils::weightCompensatingInput(modelInfo, five);
  const vector_t twoAgainInput = utils::weightCompensatingInput(modelInfo, twoAgain);
  const vector_t threeAgainInput = utils::weightCompensatingInput(modelInfo, threeAgain);

  PinocchioWeightCompensator compensator(interface, modelInfo);

  // Without ramps: weight split between end effectors in contact
  ContactForceWrenchTrajectoryPlanner planner(compensator, ContactForceWrenchTrajectoryPlanner::Settings());
  
  planner.updateTargetTrajectory(modeSchedule, targetTrajectories);

  EXPECT_TRUE((targetTrajectories.inputTrajectory[0] - zeroInput).norm() < tolerance);
  EXPECT_TRUE((targetTrajectories.inputTrajectory[1] - oneInput).norm() < tolerance);
  EXPECT_TRUE((targetTrajectories.inputTrajectory[2] - twoInput).norm() < tolerance);
  EXPECT_TRUE((targetTrajectories.inputTrajectory[3] - threeInput).norm() < tolerance);
  EXPECT_TRUE((targetTrajectories.inputTrajectory[4] - fourInput).norm() < tolerance);
  EXPECT_TRUE((targetTrajectories.inputTrajectory[5] - fiveInput).norm() < tolerance);
  EXPECT_TRUE((targetTrajectories.inputTrajectory[6] - twoAgainInput).norm() < tolerance);
  EXPECT_TRUE((targetTrajectories.inputTrajectory[7] - threeAgainInput).norm() < tolerance);
}

namespace
{
  // Trot with all feet in contact between pair changes: end effectors 0 and 3 swing 0.0-0.21 s and
  // 0.6-0.81 s, end effectors 1 and 2 swing 0.3-0.51 s and after 0.9 s
  ModeSchedule trotModeSchedule()
  {
    contact_flags_t all, firstPair, secondPair;
    for(size_t i = 0; i < 4; ++i) all[i] = true;
    firstPair[1] = firstPair[2] = true;   // 0 and 3 in swing
    secondPair[0] = secondPair[3] = true; // 1 and 2 in swing
    ModeSchedule modeSchedule;
    modeSchedule.eventTimes = {0.0, 0.21, 0.3, 0.51, 0.6, 0.81, 0.9};
    modeSchedule.modeSequence = {contactFlags2ModeNumber(all), contactFlags2ModeNumber(firstPair),
      contactFlags2ModeNumber(all), contactFlags2ModeNumber(secondPair), contactFlags2ModeNumber(all),
      contactFlags2ModeNumber(firstPair), contactFlags2ModeNumber(all), contactFlags2ModeNumber(secondPair)};
    return modeSchedule;
  }
} // namespace

TEST(ContactForceWrenchTrajectoryPlanner, loadFactors)
{
  const ModeSchedule modeSchedule = trotModeSchedule();
  const scalar_t ramp = 0.05;
  const auto factors = [&](scalar_t time)
  {
    return ContactForceWrenchTrajectoryPlanner::getLoadFactors(modeSchedule, time, 4, ramp);
  };

  // Swing: 0, end effector 0 touches down at 0.21 s
  EXPECT_EQ(factors(0.1)[0], 0.0);
  EXPECT_NEAR(factors(0.21 + 0.5 * ramp)[0], 0.5, 1e-9);
  EXPECT_NEAR(factors(0.21 + 0.25 * ramp)[0], 0.5 - 0.5 * std::cos(0.25 * M_PI), 1e-9);
  EXPECT_NEAR(factors(0.21 + ramp + 0.01)[0], 1.0, 1e-9);
  // End effector 0 lifts off at 0.6 s
  EXPECT_NEAR(factors(0.6 - 0.5 * ramp)[0], 0.5, 1e-9);
  EXPECT_NEAR(factors(0.4)[0], 1.0, 1e-9);
  // End effector 1 lifts off at 0.3 s, ramp down during the phase with all feet in contact
  EXPECT_NEAR(factors(0.3 - 0.2 * ramp)[1], 0.5 - 0.5 * std::cos(0.2 * M_PI), 1e-9);
  // Contact before the schedule start and after its end: factor 1 (no ramp)
  EXPECT_NEAR(factors(0.05)[1], 1.0, 1e-9);
  EXPECT_NEAR(factors(0.95)[0], 1.0, 1e-9);

  // Without ramps: 1 for every end effector in contact
  const auto noRamp = ContactForceWrenchTrajectoryPlanner::getLoadFactors(modeSchedule, 0.22, 4, 0.0);
  EXPECT_EQ(noRamp, std::vector<scalar_t>({1.0, 1.0, 1.0, 1.0}));
}

TEST(ContactForceWrenchTrajectoryPlanner, rampedForces)
{
  ocs2::PinocchioInterface interface = createPinocchioInterfaceFromUrdfFile(
    meldogWithBaseLinkUrdfFile, baseLink);
  const FloatingBaseModelInfo modelInfo = createFloatingBaseModelInfo(interface,
    meldog3DofContactNames, meldog6DofContactNames);
  PinocchioWeightCompensator compensator(interface, modelInfo);
  const scalar_t weight = modelInfo.robotMass * PLUS_GRAVITY_VALUE;

  ContactForceWrenchTrajectoryPlanner::Settings settings;
  settings.forceRampDuration = 0.05;
  ContactForceWrenchTrajectoryPlanner planner(compensator, settings);

  TargetTrajectories targetTrajectories;
  for(scalar_t time = 0.0; time < 1.0; time += 0.001) targetTrajectories.timeTrajectory.push_back(time);
  const size_t referenceSize = targetTrajectories.timeTrajectory.size();
  targetTrajectories.stateTrajectory.resize(referenceSize, vector_t::Zero(modelInfo.stateDim));
  targetTrajectories.inputTrajectory.resize(referenceSize, vector_t::Zero(modelInfo.inputDim));

  const ModeSchedule modeSchedule = trotModeSchedule();
  planner.updateTargetTrajectory(modeSchedule, targetTrajectories);

  scalar_t maximumStep = 0.0;
  for(size_t k = 0; k < referenceSize; ++k)
  {
    const auto& input = targetTrajectories.inputTrajectory[k];
    const contact_flags_t flags = modeNumber2ContactFlags(modeSchedule.modeSequence[
      utils::findIndexInTimeArray(modeSchedule.eventTimes, targetTrajectories.timeTrajectory[k])]);
    scalar_t total = 0.0;
    for(size_t i = 0; i < 4; ++i)
    {
      const vector3_t force = access_helper_functions::getContactForces(input, i, modelInfo);
      total += force.z();
      EXPECT_NEAR(force.head<2>().norm(), 0.0, tolerance);
      if(!flags[i]) EXPECT_EQ(force.z(), 0.0) << "end effector " << i << " in swing";
      if(k > 0)
      {
        const auto& previous = targetTrajectories.inputTrajectory[k - 1];
        maximumStep = std::max(maximumStep,
          std::abs(force.z() - access_helper_functions::getContactForces(previous, i, modelInfo).z()));
      }
    }
    // Total force is the weight of the robot
    EXPECT_NEAR(total, weight, 1e-6) << "time " << targetTrajectories.timeTrajectory[k];
  }
  // Without ramps the load of a foot steps by a quarter of the weight, with ramps the step per 1 ms is small:
  // maximum slope of the half cosine is pi / (2 * ramp) * (weight / 2)
  EXPECT_LT(maximumStep, M_PI / (2.0 * 0.05) * 0.5 * weight * 0.001 * 1.1);
  EXPECT_LT(maximumStep, 0.25 * weight * 0.25);
}

TEST(ContactForceWrenchTrajectoryPlanner, settings)
{
  ocs2::PinocchioInterface interface = createPinocchioInterfaceFromUrdfFile(
    meldogWithBaseLinkUrdfFile, baseLink);
  const FloatingBaseModelInfo modelInfo = createFloatingBaseModelInfo(interface,
    meldog3DofContactNames, meldog6DofContactNames);
  PinocchioWeightCompensator compensator(interface, modelInfo);
  ContactForceWrenchTrajectoryPlanner::Settings wrong;
  wrong.forceRampDuration = -0.01;
  EXPECT_THROW(ContactForceWrenchTrajectoryPlanner(compensator, wrong), std::invalid_argument);
  wrong.forceRampDuration = std::numeric_limits<scalar_t>::quiet_NaN();
  EXPECT_THROW(ContactForceWrenchTrajectoryPlanner(compensator, wrong), std::invalid_argument);

  const auto load = [](const std::string& ramp)
  {
    const std::string path = (std::filesystem::temp_directory_path() / "contact_force_planner_test.info").string();
    std::ofstream file(path);
    file << "contact_force_wrench_planner_settings\n{\n" << ramp << "}\n";
    file.close();
    return loadContactForceWrenchPlannerSettings(path, "contact_force_wrench_planner_settings", false);
  };
  EXPECT_EQ(load("  forceRampDuration 0.05\n").forceRampDuration, 0.05);
  EXPECT_EQ(load("  forceRampDuration 0.0\n").forceRampDuration, 0.0);
  EXPECT_THROW(load(""), std::invalid_argument);
  EXPECT_THROW(load("  forceRampDuration -0.1\n"), std::invalid_argument);
}
