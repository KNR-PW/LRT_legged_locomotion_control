#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <exception>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

#include <Eigen/Geometry>

// Full terrain type is needed to pass a terrain to reset()
#include <terrain_model/core/TerrainModel.hpp>

#include <legged_locomotion_controller/LocomotionController.hpp>

using namespace ocs2;
using namespace legged_locomotion_controller;

// Start of walking from standing with a velocity command, as at the start of an episode of the RL evaluation (trot of
// its first decision, command set before the first step). There the MPC threw "[SqpSolver] Failed to solve QP" in
// the first 0.5 s of about 1 in 10 starts with a command of 0.46 m/s or more, mostly before the first lift off
// (all feet in contact while the base reference already moves). Every start is run with the robot standing still
// and with the robot following the plan exactly. Times are relative to reset()
namespace
{
  constexpr scalar_t infinityValue = std::numeric_limits<scalar_t>::infinity();
  constexpr scalar_t notANumber = std::numeric_limits<scalar_t>::quiet_NaN();

  // Failures of the RL evaluation were at most 0.47 s after the start
  constexpr scalar_t startDuration = 1.0;

  // Maximum accelerations of the command from zero (CommandMode::SMOOTHED): heading, lateral [m/s^2], yaw [rad/s^2],
  // as the command smoothing of the RL environment (legged_environment.info) and a velocity smoother of the robot
  constexpr scalar_t maximumHeadingAcceleration = 1.0;
  constexpr scalar_t maximumLateralAcceleration = 0.6;
  constexpr scalar_t maximumYawAcceleration = 1.6;

  // Robot configs of the ROS packages (MPC and WBC nodes), no policy delay (as in the RL evaluation)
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
    return observation;
  }

  // Robot follows the plan exactly: desired MPC state and input of the last step (state: base linear and angular
  // velocity in the base frame, base position, ZYX Euler angles, joint positions; input ends with joint velocities)
  LocomotionController::Observation plannedObservation(const LocomotionController& controller, scalar_t time)
  {
    const auto& state = controller.getDesiredState();
    const auto& input = controller.getDesiredInput();
    const auto jointNumber = static_cast<Eigen::Index>(controller.getJointNames().size());

    LocomotionController::Observation observation;
    observation.time = time;
    observation.baseLinearVelocity = state.segment<3>(0);
    observation.baseAngularVelocity = state.segment<3>(3);
    observation.basePosition = state.segment<3>(6);
    observation.baseOrientation = quaternion_t(Eigen::AngleAxis<scalar_t>(state(9), vector3_t::UnitZ())
      * Eigen::AngleAxis<scalar_t>(state(10), vector3_t::UnitY())
      * Eigen::AngleAxis<scalar_t>(state(11), vector3_t::UnitX()));
    observation.jointPositions = state.tail(jointNumber);
    observation.jointVelocities = input.tail(jointNumber);
    return observation;
  }

  // Trot of the first decision of the RL evaluation: stepping frequency action -0.5, swing ratio action 0
  // (frequency 1.0-2.5 Hz, swing ratio 0.2-0.6), phase offsets -0.5, -0.5, 0.0
  LocomotionController::GaitParameters evaluationTrot()
  {
    LocomotionController::GaitParameters gait;
    gait.steppingFrequency = 1.375;
    gait.swingRatio = 0.4;
    gait.phaseOffsets = {-0.5, -0.5, 0.0};
    return gait;
  }

  // Swing parameters of the first decision of the RL evaluation (actions 0: middles of their ranges)
  LocomotionController::SwingParameters evaluationSwing(size_t endEffectorNumber)
  {
    LocomotionController::SwingParameters swing;
    swing.swingHeights.assign(endEffectorNumber, 0.09);
    swing.phases.assign(endEffectorNumber, 0.5);
    swing.tangentialProgresses.assign(endEffectorNumber, 0.5);
    swing.tangentialVelocityFactors.assign(endEffectorNumber, 1.0);
    return swing;
  }

  // Whole command before the first step (as in the RL evaluation before the command smoothing), command from zero
  // with the maximum accelerations, or whole command when the first end effector is planned in swing
  enum class CommandMode {STEP, SMOOTHED, AFTER_LIFT_OFF};

  std::string getModeName(CommandMode mode)
  {
    switch(mode)
    {
      case CommandMode::STEP: return "step";
      case CommandMode::SMOOTHED: return "smoothed";
      case CommandMode::AFTER_LIFT_OFF: return "after lift off";
    }
    return "";
  }

  struct Start
  {
    // Heading velocity [m/s], lateral velocity [m/s], yaw rate [rad/s]
    vector3_t command;
    CommandMode mode = CommandMode::STEP;

    // Robot follows the plan, otherwise it stands still
    bool followPlan = false;
  };

  struct StartResult
  {
    // Exception of step(), empty when there was none
    std::string error;
    scalar_t failureTime = notANumber;

    // First end effector planned in swing
    scalar_t firstSwingTime = notANumber;

    // Smallest knee angle of the MPC solutions [rad] (standing 1.6, straight leg 0.0): of all of them and of the
    // last one (before the failure, a failed solve starts from it)
    scalar_t minimumKneeAngle = infinityValue;
    scalar_t lastMinimumKneeAngle = infinityValue;

    // Largest dynamics violation of the solves (also of diverged ones) and number of diverged solves
    scalar_t maximumDynamicsViolation = 0.0;
    size_t divergedSolves = 0;
  };

  // Smallest knee angle of the states of an MPC solution
  scalar_t getMinimumKneeAngle(const LocomotionController& controller, const std::vector<vector_t>& states)
  {
    const auto& names = controller.getJointNames();
    const auto jointNumber = static_cast<Eigen::Index>(names.size());
    scalar_t minimum = infinityValue;
    for(const auto& state: states)
    {
      const vector_t jointPositions = state.tail(jointNumber);
      for(size_t i = 0; i < names.size(); ++i)
      {
        if(names[i][2] == 'K') minimum = std::min(minimum, jointPositions(static_cast<Eigen::Index>(i)));
      }
    }
    return minimum;
  }

  StartResult runStart(LocomotionController& controller, const Start& start)
  {
    StartResult result;
    controller.reset(standingObservation(controller, 0.0));
    controller.setGait(evaluationTrot());
    controller.setSwingParameters(evaluationSwing(controller.getEndEffectorNumber()));

    const auto setCommand = [&](scalar_t factor)
    {
      controller.setCommand(factor * start.command.x(), factor * start.command.y(), 0.0,
        factor * start.command.z());
    };
    if(start.mode == CommandMode::STEP) setCommand(1.0);

    // Command from zero with the maximum accelerations after the time since reset
    const auto setSmoothedCommand = [&](scalar_t time)
    {
      const auto limit = [time](scalar_t value, scalar_t acceleration)
      {
        return std::copysign(std::min(std::abs(value), acceleration * time), value);
      };
      controller.setCommand(limit(start.command.x(), maximumHeadingAcceleration),
        limit(start.command.y(), maximumLateralAcceleration), 0.0, limit(start.command.z(), maximumYawAcceleration));
    };

    const scalar_t period = controller.getControlPeriod();
    const auto steps = static_cast<size_t>(std::round(startDuration / period));
    scalar_t lastSolutionStart = notANumber;
    for(size_t k = 1; k <= steps; ++k)
    {
      const scalar_t time = period * static_cast<scalar_t>(k);
      if(start.mode == CommandMode::SMOOTHED) setSmoothedCommand(time);

      auto observation = start.followPlan ? plannedObservation(controller, time) :
        standingObservation(controller, time);

      // Contacts follow the plan
      observation.contactsValid = false;

      try
      {
        if(controller.step(observation).mpcDiverged) ++result.divergedSolves;
      }
      catch(const std::exception& e)
      {
        result.error = e.what();
        result.failureTime = time;
        break;
      }

      const scalar_t dynamicsViolation = controller.getMpcPerformance().dynamicsViolationSSE;
      result.maximumDynamicsViolation = std::max(result.maximumDynamicsViolation, dynamicsViolation);

      if(std::isnan(result.firstSwingTime) &&
         controller.getPlannedContactFlags().count() < controller.getEndEffectorNumber())
      {
        result.firstSwingTime = time;
        if(start.mode == CommandMode::AFTER_LIFT_OFF) setCommand(1.0);
      }

      const auto& solutionTimes = controller.getMpcSolutionTimes();
      if(!solutionTimes.empty() && !(solutionTimes.front() == lastSolutionStart))
      {
        lastSolutionStart = solutionTimes.front();
        const scalar_t knee = getMinimumKneeAngle(controller, controller.getMpcSolutionStates());
        result.minimumKneeAngle = std::min(result.minimumKneeAngle, knee);
        result.lastMinimumKneeAngle = knee;
      }
    }
    return result;
  }

  // Heading velocity 0.3 m/s (below the failures of the RL evaluation) and 0.45, 0.6 m/s with lateral velocities and
  // yaw rates at the limits of the RL commands
  std::vector<vector3_t> getStartCommands()
  {
    std::vector<vector3_t> commands{vector3_t(0.3, 0.0, 0.0)};
    for(const scalar_t heading: {0.45, 0.6})
    {
      for(const scalar_t lateral: {-0.3, 0.0, 0.3})
      {
        for(const scalar_t yawRate: {-0.8, 0.0, 0.8})
        {
          commands.emplace_back(heading, lateral, yawRate);
        }
      }
    }
    return commands;
  }

  std::string formatValue(scalar_t value)
  {
    if(std::isnan(value)) return "-";
    std::ostringstream stream;
    stream << std::fixed << std::setprecision(3) << value;
    return stream.str();
  }

  // Directory for CSV files of failed starts (environment variable START_TEST_DUMP_DIRECTORY), empty: no files
  std::string getDumpDirectory()
  {
    const char* directory = std::getenv("START_TEST_DUMP_DIRECTORY");
    return directory != nullptr ? std::string(directory) : std::string();
  }

  // Measured state of the failed step and the last valid MPC solution (the failed solve started from it), one row
  // per time point: kind (observation or solution), time, state, input (NaN for the observation). State: base linear
  // and angular velocity (base frame), base position, ZYX Euler angles, joint positions. Input: forces of the
  // end effectors (world frame), joint velocities
  void writeFailedStart(const LocomotionController& controller, scalar_t failureTime, const std::string& fileName)
  {
    const auto& jointNames = controller.getJointNames();
    const auto& endEffectorNames = controller.getEndEffectorNames();
    const auto& states = controller.getMpcSolutionStates();
    const auto& inputs = controller.getMpcSolutionInputs();
    const auto& times = controller.getMpcSolutionTimes();
    const vector_t& measuredState = controller.getMeasuredState();
    const auto inputDimension = inputs.empty() ? Eigen::Index(0) : inputs.front().size();
    const bool namedInput = inputDimension ==
      static_cast<Eigen::Index>(3 * endEffectorNames.size() + jointNames.size());

    std::ofstream file(fileName);
    file << "kind,time,vx,vy,vz,wx,wy,wz,x,y,z,yaw,pitch,roll";
    for(const auto& name: jointNames) file << ",q_" << name;
    if(namedInput)
    {
      for(const auto& name: endEffectorNames) file << ",f_" << name << "_x,f_" << name << "_y,f_" << name << "_z";
      for(const auto& name: jointNames) file << ",dq_" << name;
    }
    else
    {
      for(Eigen::Index i = 0; i < inputDimension; ++i) file << ",u" << i;
    }
    file << "\n" << std::setprecision(17);

    file << "observation," << failureTime;
    for(Eigen::Index i = 0; i < measuredState.size(); ++i) file << "," << measuredState(i);
    for(Eigen::Index i = 0; i < inputDimension; ++i) file << ",nan";
    file << "\n";

    for(size_t k = 0; k < times.size(); ++k)
    {
      file << "solution," << times[k];
      for(Eigen::Index i = 0; i < states[k].size(); ++i) file << "," << states[k](i);
      for(Eigen::Index i = 0; i < inputs[k].size(); ++i) file << "," << inputs[k](i);
      file << "\n";
    }
  }

  // Runs all start commands with the robot standing still and following the plan, prints every start, fails for
  // every start with an exception
  void testStarts(CommandMode mode)
  {
    LocomotionController controller(createSettings());
    const std::string dumpDirectory = getDumpDirectory();
    size_t failures = 0;
    size_t starts = 0;
    for(const bool followPlan: {false, true})
    {
      for(const auto& command: getStartCommands())
      {
        Start start;
        start.command = command;
        start.mode = mode;
        start.followPlan = followPlan;
        const StartResult result = runStart(controller, start);
        ++starts;

        std::ostringstream line;
        line << std::fixed << std::setprecision(2) << "START " << getModeName(mode)
          << (followPlan ? ", robot follows the plan" : ", robot stands still") << ", command " << command.x()
          << " " << command.y() << " " << command.z() << ": "
          << (result.error.empty() ? "ok" : "FAILED at " + formatValue(result.failureTime) + " s (" +
            result.error + ")")
          << ", first swing " << formatValue(result.firstSwingTime) << " s, smallest knee angle of the solutions "
          << formatValue(result.minimumKneeAngle) << " (last solution " << formatValue(result.lastMinimumKneeAngle)
          << "), largest dynamics violation " << formatValue(result.maximumDynamicsViolation) << ", diverged solves "
          << result.divergedSolves;
        std::cout << line.str() << std::endl;

        if(!result.error.empty())
        {
          ++failures;
          if(!dumpDirectory.empty() && !controller.getMpcSolutionTimes().empty())
          {
            std::string modeName = getModeName(mode);
            std::replace(modeName.begin(), modeName.end(), ' ', '_');
            std::ostringstream fileName;
            fileName << std::fixed << std::setprecision(2) << dumpDirectory << "/start_" << modeName
              << (followPlan ? "_plan_" : "_standing_") << command.x() << "_" << command.y() << "_" << command.z()
              << ".csv";
            writeFailedStart(controller, result.failureTime, fileName.str());
          }
        }
        EXPECT_TRUE(result.error.empty()) << line.str();
      }
    }
    std::cout << "START " << getModeName(mode) << ": " << failures << " of " << starts << " starts failed"
      << std::endl;
  }
} // namespace

TEST(StartFromStandingTest, commandStep)
{
  testStarts(CommandMode::STEP);
}

TEST(StartFromStandingTest, commandSmoothed)
{
  testStarts(CommandMode::SMOOTHED);
}

TEST(StartFromStandingTest, commandAfterLiftOff)
{
  testStarts(CommandMode::AFTER_LIFT_OFF);
}
