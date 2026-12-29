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

#ifndef __LEGGED_ENVIRONMENT_SETTINGS_CORE_LEGGED_LOCOMOTION_RL__
#define __LEGGED_ENVIRONMENT_SETTINGS_CORE_LEGGED_LOCOMOTION_RL__

#include <map>
#include <string>

#include <ocs2_core/Types.h>

namespace legged_locomotion_rl
{
  /** Settings of the LeggedEnvironment (config/legged_environment.info) */
  struct LeggedEnvironmentSettings
  {
    // Duration of one decision of the policy [s], an integer number of controller (WBC) steps
    // (LocomotionController::getControlPeriod(), checked by the LeggedEnvironment)
    ocs2::scalar_t decisionPeriod = 0.1;

    // Standing of the robot on joint controllers (initial joint positions, no MPC and WBC) after reset before the
    // first decision [s], an integer number of controller (WBC) steps
    ocs2::scalar_t settleDuration = 0.5;

    // Initial state: base height above the ground [m] and joint positions by joint names of the robot model [rad]
    // (every joint of the controller, checked by the LeggedEnvironment), joint positions get uniform noise in
    // [-initialJointPositionNoise, initialJointPositionNoise]
    ocs2::scalar_t initialBaseHeight = 0.4;
    std::map<std::string, ocs2::scalar_t> initialJointPositions;
    ocs2::scalar_t initialJointPositionNoise = 0.0;

    // Base velocity command, uniform in the ranges (base frame) [m/s], [rad/s]. A new command is sampled at the
    // reset and after a duration uniform in [minimumCommandDuration, maximumCommandDuration] [s] (rounded to
    // decisions, at least one), it is zero (standing in place) with zeroCommandProbability
    ocs2::scalar_t minimumHeadingVelocity = 0.0;
    ocs2::scalar_t maximumHeadingVelocity = 0.0;
    ocs2::scalar_t minimumLateralVelocity = 0.0;
    ocs2::scalar_t maximumLateralVelocity = 0.0;
    ocs2::scalar_t minimumYawRate = 0.0;
    ocs2::scalar_t maximumYawRate = 0.0;
    ocs2::scalar_t minimumCommandDuration = 1.0;
    ocs2::scalar_t maximumCommandDuration = 1.0;
    ocs2::scalar_t zeroCommandProbability = 0.0;

    // Command of the controller follows the sampled command with these maximum accelerations (positive): heading,
    // lateral [m/s^2], yaw [rad/s^2], as a velocity smoother of the robot (e.g. nav2 velocity_smoother with max_accel
    // and -max_decel equal to them). It starts from zero at the reset. Observation and reward use this command
    ocs2::scalar_t maximumHeadingAcceleration = 1.0;
    ocs2::scalar_t maximumLateralAcceleration = 1.0;
    ocs2::scalar_t maximumYawAcceleration = 1.0;

    // Pushes of the simulated robot: horizontal force at the center of mass of the base in a random direction of
    // the world frame. Time between pushes is uniform in its range [s] (from the end of a push, the first one from
    // the first decision). A push is short (impulse) with shortPushProbability, otherwise long: force [N] and
    // duration [s] are uniform in the ranges of its kind (duration rounded up to controller steps)
    ocs2::scalar_t minimumTimeBetweenPushes = 1.0;
    ocs2::scalar_t maximumTimeBetweenPushes = 1.0;
    ocs2::scalar_t shortPushProbability = 0.0;
    ocs2::scalar_t minimumShortPushForce = 0.0;
    ocs2::scalar_t maximumShortPushForce = 0.0;
    ocs2::scalar_t minimumShortPushDuration = 0.1;
    ocs2::scalar_t maximumShortPushDuration = 0.1;
    ocs2::scalar_t minimumLongPushForce = 0.0;
    ocs2::scalar_t maximumLongPushForce = 0.0;
    ocs2::scalar_t minimumLongPushDuration = 1.0;
    ocs2::scalar_t maximumLongPushDuration = 1.0;

    // Action ranges of the gait: stepping frequency [Hz], swing ratio
    ocs2::scalar_t minimumSteppingFrequency = 0.0;
    ocs2::scalar_t maximumSteppingFrequency = 0.0;
    ocs2::scalar_t minimumSwingRatio = 0.0;
    ocs2::scalar_t maximumSwingRatio = 0.0;

    // Action ranges of swing parameters, the same for every end effector: swing height [m], phase of the swing
    // midpoint in (0, 1), tangential progress at the midpoint in [0, 1], tangential velocity at the midpoint as
    // a factor of the average one
    ocs2::scalar_t minimumSwingHeight = 0.0;
    ocs2::scalar_t maximumSwingHeight = 0.0;
    ocs2::scalar_t minimumSwingMidpointPhase = 0.0;
    ocs2::scalar_t maximumSwingMidpointPhase = 0.0;
    ocs2::scalar_t minimumTangentialProgress = 0.0;
    ocs2::scalar_t maximumTangentialProgress = 0.0;
    ocs2::scalar_t minimumTangentialVelocityFactor = 0.0;
    ocs2::scalar_t maximumTangentialVelocityFactor = 0.0;

    // Action ranges of the virtual external wrench (absolute value) [N], [Nm]
    ocs2::scalar_t maximumForce = 0.0;
    ocs2::scalar_t maximumTorque = 0.0;

    // Phase offsets are in [-0.5, 0.5] rounded to this step (gait planner starts a new phase at every
    // change of offsets), 0.0: not rounded
    ocs2::scalar_t phaseOffsetStep = 0.0;

    // Observation scales (values are divided by them) [m/s], [rad/s], [rad/s], [Nm] and time clip [s]
    ocs2::scalar_t linearVelocityScale = 1.0;
    ocs2::scalar_t angularVelocityScale = 1.0;
    ocs2::scalar_t jointVelocityScale = 1.0;
    ocs2::scalar_t jointTorqueScale = 1.0;
    ocs2::scalar_t maximumTimeToContactSwitch = 1.0;

    // Uniform noise of the observation (not of the state used by the controller) in [-noise, noise] before
    // scaling, new in every decision: base linear velocity [m/s], base angular velocity [rad/s], gravity unit
    // vector, base height [m], joint positions [rad], joint velocities [rad/s], terrain heights [m]
    ocs2::scalar_t linearVelocityObservationNoise = 0.0;
    ocs2::scalar_t angularVelocityObservationNoise = 0.0;
    ocs2::scalar_t gravityObservationNoise = 0.0;
    ocs2::scalar_t baseHeightObservationNoise = 0.0;
    ocs2::scalar_t jointPositionObservationNoise = 0.0;
    ocs2::scalar_t jointVelocityObservationNoise = 0.0;
    ocs2::scalar_t terrainHeightObservationNoise = 0.0;

    // Terrain heights around the base: distance between points [m], heights relative to the ground under the base
    // are clipped to [-maximumTerrainHeight, maximumTerrainHeight] [m] and divided by it
    ocs2::scalar_t terrainHeightResolution = 0.1;
    ocs2::scalar_t maximumTerrainHeight = 0.5;

    // Reward weights, not negative
    ocs2::scalar_t linearVelocityWeight = 0.0;
    ocs2::scalar_t angularVelocityWeight = 0.0;
    ocs2::scalar_t energyWeight = 0.0;
    ocs2::scalar_t torqueWeight = 0.0;
    ocs2::scalar_t actionRateWeight = 0.0;
    ocs2::scalar_t terminationPenalty = 0.0;

    // Low-pass filter of actions in [0, 1): applied action = factor * previous applied action + (1 - factor) * action
    // of the policy (not in the first decision of an episode), 0.0: no filter. Exploration of a policy with random
    // actions in every decision (e.g. SAC) is smoother, it is a part of the controller (also on the robot)
    ocs2::scalar_t actionFilterFactor = 0.0;

    // Penalty of every diverged MPC solution of a decision (not used by the controller, solved again in the next
    // controller step), not negative
    ocs2::scalar_t mpcDivergencePenalty = 0.0;

    // Termination: base below the height above the ground [m], base tilted more than the angle [rad], WBC problems
    // not solved in a row, diverged MPC solutions in a row, controller error
    ocs2::scalar_t minimumBaseHeight = 0.0;
    ocs2::scalar_t maximumTilt = 0.0;
    size_t maximumConsecutiveWbcFailures = 1;
    size_t maximumConsecutiveMpcDivergences = 1;
  };

  /**
   * Checks values of LeggedEnvironment settings (joint names are checked with the robot by the LeggedEnvironment),
   * throws std::invalid_argument when they are invalid
   * @param [in] settings: LeggedEnvironment settings
   */
  void checkLeggedEnvironmentSettings(const LeggedEnvironmentSettings& settings);

  /**
   * Creates LeggedEnvironment settings, every value is required
   * @param [in] filename: file path with environment settings.
   * @param [in] fieldName: field where settings are defined
   * @param [in] verbose: verbose flag
   * @return LeggedEnvironmentSettings struct
   */
  LeggedEnvironmentSettings loadLeggedEnvironmentSettings(const std::string& filename,
    const std::string& fieldName = "legged_environment_settings", bool verbose = true);
} // namespace legged_locomotion_rl

#endif
