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

#ifndef __MUJOCO_SIMULATOR_SETTINGS_MUJOCO_LEGGED_LOCOMOTION_RL__
#define __MUJOCO_SIMULATOR_SETTINGS_MUJOCO_LEGGED_LOCOMOTION_RL__

#include <map>
#include <string>

#include <ocs2_core/Types.h>

#include <floating_base_model/JointTransmissions.hpp>

namespace legged_locomotion_rl
{
  /** Settings of the MujocoSimulator (config/mujoco_simulator.info) */
  struct MujocoSimulatorSettings
  {
    /** Gains of the joint controller: position [Nm/rad], velocity [Nms/rad] */
    struct JointGains
    {
      ocs2::scalar_t position = 0.0;
      ocs2::scalar_t velocity = 0.0;
    };

    // By joint names of the robot model (every joint, checked by the MujocoSimulator)
    std::map<std::string, JointGains> jointGains;

    // Transmissions between joints and actuators of the simulated robot (format of joint_transmissions of the MPC
    // and WBC configs). Torques of the joint controller are limited in the actuator space: limits of the scene
    // (actuatorfrcrange of joint i) and motor strengths are limits and strengths of actuator i
    floating_base_model::JointTransmissionsSettings jointTransmissions;

    // End effector is in contact when its normal force is greater [N]
    ocs2::scalar_t contactForceThreshold = 0.0;

    // Height map of the terrain: size of cells [m], margin around all terrain geoms and start places [m]
    ocs2::scalar_t terrainMapResolution = 0.0;
    ocs2::scalar_t terrainMapMargin = 0.0;

    // Segmentation of the height map into planes (other parameters of the plane decomposition keep their defaults):
    // largest root mean square distance of a window of 3 x 3 cells from its plane for a planar cell [m], largest
    // distance of a cell from the plane of its region before the region is split with RANSAC [m], largest distance
    // of a cell from a RANSAC plane [m]
    ocs2::scalar_t terrainPlanePatchErrorThreshold = 0.0;
    ocs2::scalar_t terrainPlaneFitDistanceThreshold = 0.0;
    ocs2::scalar_t terrainRansacDistanceThreshold = 0.0;

    /**
     * Domain randomization: every value is sampled uniformly in its range from the nominal model of the scene
     * (independently for every body, geom and joint), scales are positive
     */
    struct Randomization
    {
      // Base (body with the free joint): mass and inertia scale, offset of the center of mass in every axis of
      // the body frame in [-maximumBaseComOffset, maximumBaseComOffset] [m]
      ocs2::scalar_t minimumBaseMassScale = 1.0;
      ocs2::scalar_t maximumBaseMassScale = 1.0;
      ocs2::scalar_t maximumBaseComOffset = 0.0;

      // Other bodies of the robot (links), as the base
      ocs2::scalar_t minimumLinkMassScale = 1.0;
      ocs2::scalar_t maximumLinkMassScale = 1.0;
      ocs2::scalar_t maximumLinkComOffset = 0.0;

      // Sliding friction scale of every geom (robot and terrain, contact friction is the maximum of both geoms)
      ocs2::scalar_t minimumFrictionScale = 1.0;
      ocs2::scalar_t maximumFrictionScale = 1.0;

      // Every actuator: motor strength (scale of its torque and of its limit), every joint: damping and dry
      // friction (frictionloss) scales
      ocs2::scalar_t minimumMotorStrengthScale = 1.0;
      ocs2::scalar_t maximumMotorStrengthScale = 1.0;
      ocs2::scalar_t minimumJointDampingScale = 1.0;
      ocs2::scalar_t maximumJointDampingScale = 1.0;
      ocs2::scalar_t minimumJointFrictionScale = 1.0;
      ocs2::scalar_t maximumJointFrictionScale = 1.0;
    };

    Randomization randomization;
  };

  /**
   * Checks values of MujocoSimulator settings, throws std::invalid_argument when they are invalid
   * @param [in] settings: MujocoSimulator settings
   */
  void checkMujocoSimulatorSettings(const MujocoSimulatorSettings& settings);

  /**
   * Creates MujocoSimulator settings, every value is required
   * @param [in] filename: file path with simulator settings.
   * @param [in] fieldName: field where settings are defined
   * @param [in] verbose: verbose flag
   * @return MujocoSimulatorSettings struct
   */
  MujocoSimulatorSettings loadMujocoSimulatorSettings(const std::string& filename,
    const std::string& fieldName = "mujoco_simulator_settings", bool verbose = true);
} // namespace legged_locomotion_rl

#endif
