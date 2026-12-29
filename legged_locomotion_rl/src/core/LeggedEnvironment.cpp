// Copyright (c) 2026, Bartłomiej Krajewski
//
// This program is free software: you can redistribute it and/or modify
// it under the terms of the GNU General Public License as published by
// the Free Software Foundation, either version 3 of the License, or
// (at your option) any later version.

// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU General Public License for more details.

// You should have received a copy of the GNU General Public License
// along with this program.  If not, see <http://www.gnu.org/licenses/>.

/*
 * Authors: Bartłomiej Krajewski (https://github.com/BartlomiejK2)
 */

#include <legged_locomotion_rl/core/LeggedEnvironment.hpp>

#include <algorithm>
#include <cassert>
#include <cmath>
#include <stdexcept>

#include <terrain_model/core/TerrainModel.hpp>

#include <legged_locomotion_rl/core/TerrainSampling.hpp>

namespace legged_locomotion_rl
{
  using namespace ocs2;
  using legged_locomotion_controller::LocomotionController;
  using legged_locomotion_controller::vector3_t;

  namespace
  {
    // Periods closer than this are equal
    constexpr scalar_t timeEpsilon = 1e-9;

    // Number of controller steps of the period in the duration [s], the duration has to be an integer number of
    // steps
    size_t getStepNumber(scalar_t duration, scalar_t period, const std::string& name)
    {
      const scalar_t steps = std::round(duration / period);
      if(std::abs(steps * period - duration) > timeEpsilon)
      {
        throw std::invalid_argument("[LeggedEnvironment]: " + name + " has to be an integer number of controller "
          "steps of " + std::to_string(period) + " s!");
      }
      return static_cast<size_t>(steps);
    }

    const std::array<std::string, 3> axes = {"x", "y", "z"};

    // Reward terms in the order of getRewardTermNames()
    constexpr size_t LINEAR_VELOCITY_TERM = 0;
    constexpr size_t ANGULAR_VELOCITY_TERM = 1;
    constexpr size_t ENERGY_TERM = 2;
    constexpr size_t TORQUE_TERM = 3;
    constexpr size_t ACTION_RATE_TERM = 4;
    constexpr size_t MPC_DIVERGENCE_TERM = 5;
    constexpr size_t TERMINATION_TERM = 6;
    static_assert(TERMINATION_TERM + 1 == LeggedEnvironment::REWARD_TERM_NUMBER);

    LeggedEnvironment::ActionNames createActionNames(const std::vector<std::string>& endEffectorNames)
    {
      LeggedEnvironment::ActionNames names;
      names[Definitions::STEPPING_FREQUENCY_INDEX] = "stepping_frequency";
      names[Definitions::SWING_RATIO_INDEX] = "swing_ratio";
      for(size_t i = 0; i < Definitions::PHASE_OFFSETS_DIM; ++i)
      {
        names[Definitions::PHASE_OFFSETS_INDEX + i] = "phase_offset_" + endEffectorNames[i + 1];
      }
      for(size_t i = 0; i < Definitions::END_EFFECTOR_NUMBER; ++i)
      {
        const size_t index = Definitions::SWING_PARAMETERS_INDEX + Definitions::SWING_PARAMETER_DIM * i;
        names[index] = "swing_height_" + endEffectorNames[i];
        names[index + 1] = "swing_midpoint_phase_" + endEffectorNames[i];
        names[index + 2] = "tangential_progress_" + endEffectorNames[i];
        names[index + 3] = "tangential_velocity_factor_" + endEffectorNames[i];
      }
      for(size_t i = 0; i < 3; ++i)
      {
        names[Definitions::WRENCH_INDEX + i] = "wrench_force_" + axes[i];
        names[Definitions::WRENCH_INDEX + 3 + i] = "wrench_torque_" + axes[i];
      }
      return names;
    }

    LeggedEnvironment::ObservationNames createObservationNames(const std::vector<std::string>& jointNames,
      const std::vector<std::string>& endEffectorNames, const LeggedEnvironment::ActionNames& actionNames)
    {
      LeggedEnvironment::ObservationNames names;
      for(size_t i = 0; i < 3; ++i)
      {
        names[Definitions::COMMAND_INDEX + i] = "command_linear_velocity_" + axes[i];
        names[Definitions::COMMAND_INDEX + 3 + i] = "command_angular_velocity_" + axes[i];
        names[Definitions::BASE_VELOCITY_INDEX + i] = "base_linear_velocity_" + axes[i];
        names[Definitions::BASE_VELOCITY_INDEX + 3 + i] = "base_angular_velocity_" + axes[i];
        names[Definitions::GRAVITY_INDEX + i] = "gravity_" + axes[i];
      }
      names[Definitions::BASE_HEIGHT_INDEX] = "base_height";
      for(size_t i = 0; i < Definitions::JOINT_NUMBER; ++i)
      {
        names[Definitions::JOINT_POSITIONS_INDEX + i] = "joint_position_" + jointNames[i];
        names[Definitions::JOINT_VELOCITIES_INDEX + i] = "joint_velocity_" + jointNames[i];
        names[Definitions::JOINT_TORQUES_INDEX + i] = "joint_torque_" + jointNames[i];
      }
      for(size_t i = 0; i < Definitions::END_EFFECTOR_NUMBER; ++i)
      {
        const size_t index = Definitions::CONTACTS_INDEX + Definitions::CONTACT_DIM * i;
        names[index] = "planned_contact_" + endEffectorNames[i];
        names[index + 1] = "measured_contact_" + endEffectorNames[i];
        names[index + 2] = "time_to_touchdown_" + endEffectorNames[i];
        names[index + 3] = "time_to_lift_off_" + endEffectorNames[i];
      }
      for(size_t i = 0; i < Definitions::TERRAIN_HEADING_POINT_NUMBER; ++i)
      {
        for(size_t j = 0; j < Definitions::TERRAIN_LATERAL_POINT_NUMBER; ++j)
        {
          names[Definitions::TERRAIN_HEIGHTS_INDEX + i * Definitions::TERRAIN_LATERAL_POINT_NUMBER + j] =
            "terrain_height_" + std::to_string(i) + "_" + std::to_string(j);
        }
      }
      for(size_t i = 0; i < Definitions::ACTION_DIM; ++i)
      {
        names[Definitions::PREVIOUS_ACTION_INDEX + i] = "previous_" + actionNames[i];
      }
      return names;
    }

    // Heading of the base x axis in the world frame
    scalar_t getBaseYaw(const legged_locomotion_controller::quaternion_t& baseOrientation)
    {
      const vector3_t heading = baseOrientation.normalized() * vector3_t::UnitX();
      return std::atan2(heading.y(), heading.x());
    }

    // Gravity unit vector in the base frame
    vector3_t getGravityInBase(const legged_locomotion_controller::quaternion_t& baseOrientation)
    {
      return baseOrientation.normalized().toRotationMatrix().transpose() * vector3_t(0.0, 0.0, -1.0);
    }
  } // namespace

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  LeggedEnvironment::LeggedEnvironment(Settings settings,
    LocomotionController::Settings controllerSettings, std::unique_ptr<Simulator> simulator):
      settings_(std::move(settings)), controller_(std::move(controllerSettings)), simulator_(std::move(simulator))
  {
    checkLeggedEnvironmentSettings(settings_);

    if(!simulator_)
    {
      throw std::invalid_argument("[LeggedEnvironment]: Simulator is missing!");
    }

    // Policy dimensions are fixed at compile time
    if(controller_.getJointNames().size() != Definitions::JOINT_NUMBER ||
       controller_.getEndEffectorNumber() != Definitions::END_EFFECTOR_NUMBER)
    {
      throw std::invalid_argument("[LeggedEnvironment]: Robot has to have "
        + std::to_string(Definitions::JOINT_NUMBER)
        + " joints and " + std::to_string(Definitions::END_EFFECTOR_NUMBER) + " end effectors!");
    }

    // State and command of the simulator are used by the controller without reordering
    if(simulator_->getJointNames() != controller_.getJointNames() ||
       simulator_->getEndEffectorNames() != controller_.getEndEffectorNames())
    {
      throw std::invalid_argument("[LeggedEnvironment]: Joints or end effectors of the simulator and the "
        "controller differ (names or order)!");
    }

    const auto& startPlaces = simulator_->getStartPlaces();
    if(startPlaces.empty())
    {
      throw std::invalid_argument("[LeggedEnvironment]: Simulator has no start places!");
    }
    for(const auto& place: startPlaces)
    {
      if(!std::isfinite(place.x) || !std::isfinite(place.y) || !std::isfinite(place.yaw))
      {
        throw std::invalid_argument("[LeggedEnvironment]: Start place " + place.name + " is not finite!");
      }
    }

    // Initial joint positions by joint names: every joint of the controller, no other names
    const auto& jointNames = controller_.getJointNames();
    initialJointPositions_ = vector_t::Zero(Definitions::JOINT_NUMBER);
    for(size_t i = 0; i < Definitions::JOINT_NUMBER; ++i)
    {
      const auto position = settings_.initialJointPositions.find(jointNames[i]);
      if(position == settings_.initialJointPositions.end())
      {
        throw std::invalid_argument("[LeggedEnvironment]: Initial position of " + jointNames[i] + " is missing!");
      }
      initialJointPositions_(i) = position->second;
    }
    for(const auto& [jointName, position]: settings_.initialJointPositions)
    {
      if(std::find(jointNames.begin(), jointNames.end(), jointName) == jointNames.end())
      {
        throw std::invalid_argument("[LeggedEnvironment]: Initial position of unknown joint " + jointName + "!");
      }
    }

    actionNames_ = createActionNames(controller_.getEndEffectorNames());
    observationNames_ = createObservationNames(jointNames, controller_.getEndEffectorNames(), actionNames_);

    const scalar_t controlPeriod = controller_.getControlPeriod();
    controlStepsPerDecision_ = getStepNumber(settings_.decisionPeriod, controlPeriod, "Decision period");
    settleSteps_ = getStepNumber(settings_.settleDuration, controlPeriod, "Settle duration");

    previousAction_.fill(0.0);
    observation_.fill(0.0);
    jointTorques_ = vector_t::Zero(Definitions::JOINT_NUMBER);
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  const LeggedEnvironment::RewardTermNames& LeggedEnvironment::getRewardTermNames()
  {
    static const RewardTermNames names = {"linear_velocity", "angular_velocity", "energy", "torque", "action_rate",
      "mpc_divergence", "termination"};
    return names;
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  void LeggedEnvironment::reset(const UniformDistribution& uniform)
  {
    terminated_ = false;
    terminationReason_.clear();
    reward_ = 0.0;
    rewardTerms_.fill(0.0);
    previousAction_.fill(0.0);
    firstDecision_ = true;
    jointTorques_.setZero();
    consecutiveMpcDivergences_ = 0;

    // Every start place has the same probability
    const size_t startPlaceNumber = simulator_->getStartPlaces().size();
    startPlaceIndex_ = std::min(static_cast<size_t>(uniform(0.0, static_cast<scalar_t>(startPlaceNumber))),
      startPlaceNumber - 1);
    const StartPlace& startPlace = getStartPlace();
    const auto& terrain = simulator_->getTerrain();

    // Robot stands in the start place with joint position noise, base at rest
    Simulator::RobotState initialState;
    initialState.time = 0.0;
    initialState.basePosition = vector3_t(startPlace.x, startPlace.y,
      getGroundHeight(terrain, {startPlace.x, startPlace.y}) + settings_.initialBaseHeight);
    initialState.baseOrientation = Eigen::AngleAxis<scalar_t>(startPlace.yaw, vector3_t::UnitZ());
    initialState.jointPositions = vector_t::Zero(Definitions::JOINT_NUMBER);
    initialState.jointVelocities = vector_t::Zero(Definitions::JOINT_NUMBER);
    for(size_t i = 0; i < Definitions::JOINT_NUMBER; ++i)
    {
      initialState.jointPositions(i) = initialJointPositions_(i)
        + uniform(-settings_.initialJointPositionNoise, settings_.initialJointPositionNoise);
    }

    // New physical parameters of the simulated robot and terrain for the episode
    simulator_->randomize(uniform);
    simulator_->reset(initialState);

    // Robot lands and stands on joint controllers before the MPC and the WBC start: they need a standing robot,
    // with feet above the ground (joint position noise) it could fall before the first decision
    Simulator::JointCommand holdCommand;
    holdCommand.jointTorques = vector_t::Zero(Definitions::JOINT_NUMBER);
    holdCommand.jointPositions = initialState.jointPositions;
    holdCommand.jointVelocities = vector_t::Zero(Definitions::JOINT_NUMBER);
    for(size_t k = 0; k < settleSteps_ && !terminated_; ++k)
    {
      simulator_->step(holdCommand, controller_.getControlPeriod());
      checkTermination();
    }

    // Errors here are errors of settings (files, CppAD libraries), not of the episode
    controller_.reset(simulator_->getState(), std::unique_ptr<terrain_model::TerrainModel>(terrain.clone()));

    // Standing robot: the command of the reset controller is zero, it is smoothed towards the sampled one
    command_.fill(0.0);
    sampleCommand(uniform);

    // First push after the time between pushes from the first decision
    pushForce_.setZero();
    pushActive_ = false;
    pushEndTime_ = 0.0;
    nextPushTime_ = simulator_->getState().time
      + uniform(settings_.minimumTimeBetweenPushes, settings_.maximumTimeBetweenPushes);

    rewardTermSums_.fill(0.0);
    rewardSteps_ = 0;
    mpcDivergences_ = 0;

    // Robot can fall while it stands on joint controllers
    episodeStatistics_ = EpisodeStatistics();
    episodeStatistics_.startPlace = startPlace.name;
    episodeStatistics_.terminated = terminated_;
    episodeStatistics_.terminationReason = terminationReason_;
    linearVelocityErrorSum_ = 0.0;
    angularVelocityErrorSum_ = 0.0;
    episodeControlSteps_ = 0;

    updateObservation(uniform);
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  void LeggedEnvironment::step(const Action& action, const UniformDistribution& uniform)
  {
    // Episode already ended (e.g. robot fell while standing after reset)
    if(terminated_)
    {
      rewardTerms_.fill(0.0);
      rewardTerms_[TERMINATION_TERM] = -settings_.terminationPenalty;
      reward_ = rewardTerms_[TERMINATION_TERM];
      mpcDivergences_ = 0;
      updateEpisodeStatistics();
      return;
    }

    Action clippedAction;
    for(size_t i = 0; i < Definitions::ACTION_DIM; ++i)
    {
      clippedAction[i] = std::isfinite(action[i]) ? std::clamp(action[i], -1.0, 1.0) : 0.0;
    }

    // Filter starts from the first action of the episode
    const scalar_t filterFactor = firstDecision_ ? 0.0 : settings_.actionFilterFactor;
    Action appliedAction;
    for(size_t i = 0; i < Definitions::ACTION_DIM; ++i)
    {
      appliedAction[i] = filterFactor * previousAction_[i] + (1.0 - filterFactor) * clippedAction[i];
    }
    firstDecision_ = false;

    applyAction(appliedAction);

    rewardTermSums_.fill(0.0);
    rewardSteps_ = 0;
    mpcDivergences_ = 0;
    for(size_t k = 0; k < controlStepsPerDecision_; ++k)
    {
      if(!controlStep(uniform)) break;
    }

    scalar_t actionRate = 0.0;
    for(size_t i = 0; i < Definitions::ACTION_DIM; ++i)
    {
      const scalar_t change = appliedAction[i] - previousAction_[i];
      actionRate += change * change;
    }

    // Terms of the measured states are means over the controller steps of the decision
    for(size_t i = 0; i < REWARD_TERM_NUMBER; ++i)
    {
      rewardTerms_[i] = rewardSteps_ > 0 ? rewardTermSums_[i] / static_cast<scalar_t>(rewardSteps_) : 0.0;
    }
    rewardTerms_[ACTION_RATE_TERM] = -settings_.actionRateWeight * actionRate;
    rewardTerms_[MPC_DIVERGENCE_TERM] = -settings_.mpcDivergencePenalty * static_cast<scalar_t>(mpcDivergences_);
    rewardTerms_[TERMINATION_TERM] = terminated_ ? -settings_.terminationPenalty : 0.0;
    reward_ = 0.0;
    for(const scalar_t term: rewardTerms_) reward_ += term;

    updateEpisodeStatistics();

    previousAction_ = appliedAction;

    // New command after its duration, the next decision observes it
    if(commandDecisions_ > 0) --commandDecisions_;
    if(commandDecisions_ == 0 && !terminated_) sampleCommand(uniform);

    updateObservation(uniform);
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  void LeggedEnvironment::observe(Observation& observation) const
  {
    observation = observation_;
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  void LeggedEnvironment::sampleCommand(const UniformDistribution& uniform)
  {
    const bool zeroCommand = uniform(0.0, 1.0) < settings_.zeroCommandProbability;
    sampledCommand_ = {uniform(settings_.minimumHeadingVelocity, settings_.maximumHeadingVelocity),
      uniform(settings_.minimumLateralVelocity, settings_.maximumLateralVelocity),
      uniform(settings_.minimumYawRate, settings_.maximumYawRate)};
    if(zeroCommand) sampledCommand_.fill(0.0);

    const scalar_t duration = uniform(settings_.minimumCommandDuration, settings_.maximumCommandDuration);
    commandDecisions_ = std::max<size_t>(1, static_cast<size_t>(std::round(duration / settings_.decisionPeriod)));
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  void LeggedEnvironment::smoothCommand()
  {
    const scalar_t period = controller_.getControlPeriod();
    const std::array<scalar_t, 3> maximumChanges = {settings_.maximumHeadingAcceleration * period,
      settings_.maximumLateralAcceleration * period, settings_.maximumYawAcceleration * period};

    bool changed = false;
    for(size_t i = 0; i < command_.size(); ++i)
    {
      const scalar_t difference = sampledCommand_[i] - command_[i];
      if(difference == 0.0) continue;

      // Sampled command is reached exactly
      command_[i] = std::abs(difference) <= maximumChanges[i] ? sampledCommand_[i] :
        command_[i] + std::copysign(maximumChanges[i], difference);
      changed = true;
    }

    if(changed)
    {
      controller_.setCommand(command_[0], command_[1], 0.0, command_[2]);
    }
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  void LeggedEnvironment::updatePush(const UniformDistribution& uniform)
  {
    const scalar_t time = simulator_->getState().time;

    if(pushActive_ && time >= pushEndTime_ - timeEpsilon)
    {
      pushActive_ = false;
      pushForce_.setZero();
      simulator_->setBaseExternalForce(pushForce_);
      nextPushTime_ = time + uniform(settings_.minimumTimeBetweenPushes, settings_.maximumTimeBetweenPushes);
    }

    if(!pushActive_ && time >= nextPushTime_ - timeEpsilon)
    {
      const bool shortPush = uniform(0.0, 1.0) < settings_.shortPushProbability;
      const scalar_t force = shortPush ?
        uniform(settings_.minimumShortPushForce, settings_.maximumShortPushForce) :
        uniform(settings_.minimumLongPushForce, settings_.maximumLongPushForce);
      const scalar_t duration = shortPush ?
        uniform(settings_.minimumShortPushDuration, settings_.maximumShortPushDuration) :
        uniform(settings_.minimumLongPushDuration, settings_.maximumLongPushDuration);
      const scalar_t direction = uniform(-M_PI, M_PI);

      pushActive_ = true;
      pushEndTime_ = time + duration;
      pushForce_ = vector3_t(force * std::cos(direction), force * std::sin(direction), 0.0);
      simulator_->setBaseExternalForce(pushForce_);
    }
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  void LeggedEnvironment::updateObservation(const UniformDistribution& uniform)
  {
    const auto noise = [&uniform](scalar_t amplitude)
    {
      return amplitude > 0.0 ? uniform(-amplitude, amplitude) : 0.0;
    };

    const auto& state = simulator_->getState();
    Observation& observation = observation_;
    size_t index = 0;
    const auto push = [&](scalar_t value)
    {
      observation[index++] = value;
    };

    // Command: base linear and angular velocity in the base frame (vertical velocity is not commanded)
    assert(index == Definitions::COMMAND_INDEX);
    push(command_[0] / settings_.linearVelocityScale);
    push(command_[1] / settings_.linearVelocityScale);
    push(0.0);
    push(0.0);
    push(0.0);
    push(command_[2] / settings_.angularVelocityScale);

    // Measured state with noise (as of sensors and an estimator), the command, contacts and actions are exact
    assert(index == Definitions::BASE_VELOCITY_INDEX);
    for(size_t i = 0; i < 3; ++i)
    {
      push((state.baseLinearVelocity(i) + noise(settings_.linearVelocityObservationNoise))
        / settings_.linearVelocityScale);
    }
    for(size_t i = 0; i < 3; ++i)
    {
      push((state.baseAngularVelocity(i) + noise(settings_.angularVelocityObservationNoise))
        / settings_.angularVelocityScale);
    }

    assert(index == Definitions::GRAVITY_INDEX);
    const vector3_t gravity = getGravityInBase(state.baseOrientation);
    for(size_t i = 0; i < 3; ++i) push(gravity(i) + noise(settings_.gravityObservationNoise));

    assert(index == Definitions::BASE_HEIGHT_INDEX);
    push(getBaseHeight() + noise(settings_.baseHeightObservationNoise));

    assert(index == Definitions::JOINT_POSITIONS_INDEX);
    for(size_t i = 0; i < Definitions::JOINT_NUMBER; ++i)
    {
      push(state.jointPositions(i) + noise(settings_.jointPositionObservationNoise));
    }
    assert(index == Definitions::JOINT_VELOCITIES_INDEX);
    for(size_t i = 0; i < Definitions::JOINT_NUMBER; ++i)
    {
      push((state.jointVelocities(i) + noise(settings_.jointVelocityObservationNoise))
        / settings_.jointVelocityScale);
    }
    assert(index == Definitions::JOINT_TORQUES_INDEX);
    for(size_t i = 0; i < Definitions::JOINT_NUMBER; ++i) push(jointTorques_(i) / settings_.jointTorqueScale);

    // Contacts: plan of the MPC policy used by the WBC and the simulated contact sensors
    assert(index == Definitions::CONTACTS_INDEX);
    const auto& plannedFlags = controller_.getPlannedContactFlags();
    const auto& timesToTouchdown = controller_.getTimesToTouchdown();
    const auto& timesToLiftOff = controller_.getTimesToLiftOff();
    const scalar_t maximumTime = settings_.maximumTimeToContactSwitch;
    for(size_t i = 0; i < Definitions::END_EFFECTOR_NUMBER; ++i)
    {
      push(plannedFlags[i] ? 1.0 : 0.0);
      push(state.contactsValid ? (state.contacts[i] ? 1.0 : 0.0) : (plannedFlags[i] ? 1.0 : 0.0));
      push(std::min(timesToTouchdown[i], maximumTime) / maximumTime);
      push(std::min(timesToLiftOff[i], maximumTime) / maximumTime);
    }

    assert(index == Definitions::TERRAIN_HEIGHTS_INDEX);
    const TerrainHeights terrainHeights = getTerrainHeightsAroundBase(simulator_->getTerrain(),
      state.basePosition.head<2>(), getBaseYaw(state.baseOrientation), settings_.terrainHeightResolution);
    for(const scalar_t height: terrainHeights)
    {
      push(std::clamp((height + noise(settings_.terrainHeightObservationNoise)) / settings_.maximumTerrainHeight,
        -1.0, 1.0));
    }

    assert(index == Definitions::PREVIOUS_ACTION_INDEX);
    for(size_t i = 0; i < Definitions::ACTION_DIM; ++i) push(previousAction_[i]);

    assert(index == Definitions::OBSERVATION_DIM);
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  void LeggedEnvironment::applyAction(const Action& action)
  {
    // [-1, 1] -> [minimum, maximum]
    const auto scale = [](scalar_t value, scalar_t minimum, scalar_t maximum)
    {
      return minimum + 0.5 * (value + 1.0) * (maximum - minimum);
    };

    LocomotionController::GaitParameters gait;
    gait.steppingFrequency = scale(action[Definitions::STEPPING_FREQUENCY_INDEX],
      settings_.minimumSteppingFrequency, settings_.maximumSteppingFrequency);
    gait.swingRatio = scale(action[Definitions::SWING_RATIO_INDEX], settings_.minimumSwingRatio,
      settings_.maximumSwingRatio);
    gait.phaseOffsets.resize(Definitions::PHASE_OFFSETS_DIM);
    for(size_t i = 0; i < Definitions::PHASE_OFFSETS_DIM; ++i)
    {
      scalar_t offset = 0.5 * action[Definitions::PHASE_OFFSETS_INDEX + i];
      if(settings_.phaseOffsetStep > 0.0)
      {
        offset = std::round(offset / settings_.phaseOffsetStep) * settings_.phaseOffsetStep;
      }
      gait.phaseOffsets[i] = offset;
    }
    controller_.setGait(gait);

    LocomotionController::SwingParameters swing;
    for(size_t i = 0; i < Definitions::END_EFFECTOR_NUMBER; ++i)
    {
      const size_t index = Definitions::SWING_PARAMETERS_INDEX + Definitions::SWING_PARAMETER_DIM * i;
      swing.swingHeights.push_back(scale(action[index], settings_.minimumSwingHeight,
        settings_.maximumSwingHeight));
      swing.phases.push_back(scale(action[index + 1], settings_.minimumSwingMidpointPhase,
        settings_.maximumSwingMidpointPhase));
      swing.tangentialProgresses.push_back(scale(action[index + 2], settings_.minimumTangentialProgress,
        settings_.maximumTangentialProgress));
      swing.tangentialVelocityFactors.push_back(scale(action[index + 3],
        settings_.minimumTangentialVelocityFactor, settings_.maximumTangentialVelocityFactor));
    }
    controller_.setSwingParameters(swing);

    // Virtual external wrench of the MPC and WBC model
    legged_locomotion_controller::vector6_t wrench;
    for(size_t i = 0; i < 3; ++i)
    {
      wrench(i) = settings_.maximumForce * action[Definitions::WRENCH_INDEX + i];
      wrench(3 + i) = settings_.maximumTorque * action[Definitions::WRENCH_INDEX + 3 + i];
    }
    controller_.setExternalWrench(wrench);
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  bool LeggedEnvironment::controlStep(const UniformDistribution& uniform)
  {
    try
    {
      updatePush(uniform);
      smoothCommand();

      const auto& command = controller_.step(simulator_->getState());
      jointTorques_ = command.jointTorques;

      // Diverged solution is solved again in the next step, so divergences in a row are solutions in a row
      if(command.mpcDiverged)
      {
        ++mpcDivergences_;
        ++consecutiveMpcDivergences_;
      }
      else
      {
        consecutiveMpcDivergences_ = 0;
      }

      simulator_->step(command, controller_.getControlPeriod());
    }
    catch(const std::exception& e)
    {
      terminate(std::string("controller error: ") + e.what());
      return false;
    }

    if(controlStepCallback_)
    {
      controlStepCallback_();
    }

    if(controller_.getConsecutiveWbcFailures() >= settings_.maximumConsecutiveWbcFailures)
    {
      terminate("WBC problem not solved " + std::to_string(controller_.getConsecutiveWbcFailures())
        + " times in a row: " + controller_.getWbcFailureReason());
      return false;
    }

    if(consecutiveMpcDivergences_ >= settings_.maximumConsecutiveMpcDivergences)
    {
      terminate("MPC solution diverged " + std::to_string(consecutiveMpcDivergences_) + " times in a row");
      return false;
    }

    if(checkTermination()) return false;

    // Reward terms of the new state (joint space torques and velocities)
    const auto& state = simulator_->getState();
    const vector3_t linearVelocityError = vector3_t(command_[0], command_[1], 0.0) - state.baseLinearVelocity;
    const vector3_t angularVelocityError = vector3_t(0.0, 0.0, command_[2]) - state.baseAngularVelocity;
    const vector_t jointPowers = jointTorques_.cwiseProduct(state.jointVelocities);

    rewardTermSums_[LINEAR_VELOCITY_TERM] += settings_.linearVelocityWeight
      * std::exp(-linearVelocityError.squaredNorm());
    rewardTermSums_[ANGULAR_VELOCITY_TERM] += settings_.angularVelocityWeight
      * std::exp(-angularVelocityError.squaredNorm());
    rewardTermSums_[ENERGY_TERM] -= settings_.energyWeight * jointPowers.squaredNorm();
    rewardTermSums_[TORQUE_TERM] -= settings_.torqueWeight * jointTorques_.squaredNorm();
    ++rewardSteps_;

    linearVelocityErrorSum_ += linearVelocityError.norm();
    angularVelocityErrorSum_ += angularVelocityError.norm();
    ++episodeControlSteps_;

    return true;
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  bool LeggedEnvironment::checkTermination()
  {
    const auto& state = simulator_->getState();

    if(!state.basePosition.allFinite() || !state.baseOrientation.coeffs().allFinite() ||
       !state.baseLinearVelocity.allFinite() || !state.baseAngularVelocity.allFinite() ||
       !state.jointPositions.allFinite() || !state.jointVelocities.allFinite())
    {
      terminate("simulator state is not finite");
      return true;
    }

    if(getBaseHeight() < settings_.minimumBaseHeight)
    {
      terminate("base below the minimum height");
      return true;
    }

    // Angle between the base z axis and the world z axis
    const scalar_t tilt = std::acos(std::clamp(-getGravityInBase(state.baseOrientation).z(), -1.0, 1.0));
    if(tilt > settings_.maximumTilt)
    {
      terminate("base tilted more than the maximum tilt");
      return true;
    }

    return false;
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  void LeggedEnvironment::terminate(const std::string& reason)
  {
    terminated_ = true;
    terminationReason_ = reason;
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  scalar_t LeggedEnvironment::getBaseHeight() const
  {
    const vector3_t& position = simulator_->getState().basePosition;
    return position.z() - getGroundHeight(simulator_->getTerrain(), position.head<2>());
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  void LeggedEnvironment::updateEpisodeStatistics()
  {
    auto& statistics = episodeStatistics_;
    ++statistics.decisions;
    statistics.reward += reward_;
    for(size_t i = 0; i < REWARD_TERM_NUMBER; ++i) statistics.rewardTerms[i] += rewardTerms_[i];
    statistics.mpcDivergences += mpcDivergences_;
    if(episodeControlSteps_ > 0)
    {
      statistics.linearVelocityError = linearVelocityErrorSum_ / static_cast<scalar_t>(episodeControlSteps_);
      statistics.angularVelocityError = angularVelocityErrorSum_ / static_cast<scalar_t>(episodeControlSteps_);
    }
    statistics.terminated = terminated_;
    statistics.terminationReason = terminationReason_;
  }

} // namespace legged_locomotion_rl
