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

#ifndef __MUJOCO_TERRAIN_MUJOCO_LEGGED_LOCOMOTION_RL__
#define __MUJOCO_TERRAIN_MUJOCO_LEGGED_LOCOMOTION_RL__

#include <memory>

#include <terrain_model/core/TerrainModel.hpp>

#include <legged_locomotion_rl/mujoco/MujocoScene.hpp>
#include <legged_locomotion_rl/mujoco/MujocoSimulatorSettings.hpp>

namespace legged_locomotion_rl
{
  /**
   * Terrain of the scene for the MPC: height map of the whole terrain area segmented into planes (slow, do it once
   * for all environments)
   * @param [in] scene: MuJoCo scene
   * @param [in] settings: resolution and margin of the height map, thresholds of its segmentation into planes
   * @return terrain in the world frame
   */
  std::unique_ptr<terrain_model::TerrainModel> createMujocoTerrain(const MujocoScene& scene,
    const MujocoSimulatorSettings& settings);
} // namespace legged_locomotion_rl

#endif
