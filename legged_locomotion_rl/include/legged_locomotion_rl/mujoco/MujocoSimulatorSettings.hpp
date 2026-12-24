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

    // End effector is in contact when its normal force is greater [N]
    ocs2::scalar_t contactForceThreshold = 0.0;

    // Height map of the terrain: size of cells [m], margin around all terrain geoms and start places [m]
    ocs2::scalar_t terrainMapResolution = 0.0;
    ocs2::scalar_t terrainMapMargin = 0.0;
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
