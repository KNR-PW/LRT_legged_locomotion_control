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

#ifndef __TERRAIN_SAMPLING_CORE_LEGGED_LOCOMOTION_RL__
#define __TERRAIN_SAMPLING_CORE_LEGGED_LOCOMOTION_RL__

#include <array>

#include <terrain_model/core/TerrainModel.hpp>

#include <legged_locomotion_rl/core/Definitions.hpp>

namespace legged_locomotion_rl
{
  using TerrainHeights = std::array<ocs2::scalar_t, Definitions::TERRAIN_HEIGHTS_DIM>;

  /**
   * Smoothed ground height, the same as the MPC uses for the height of the base
   * @param [in] terrain: terrain in the world frame
   * @param [in] position: position in the world frame [m]
   * @return height in the world frame [m]
   */
  ocs2::scalar_t getGroundHeight(const terrain_model::TerrainModel& terrain,
    const terrain_model::vector2_t& position);

  /**
   * Terrain height without smoothing (edges of steps), smoothed ground height where the terrain has no data
   * (outside of its map)
   * @param [in] terrain: terrain in the world frame
   * @param [in] position: position in the world frame [m]
   * @return height in the world frame [m]
   */
  ocs2::scalar_t getTerrainHeight(const terrain_model::TerrainModel& terrain,
    const terrain_model::vector2_t& position);

  /**
   * Terrain heights on the grid of Definitions::TERRAIN_HEIGHTS_DIM points with the center at the base, rotated
   * with its yaw, in the order of the observation
   * @param [in] terrain: terrain in the world frame
   * @param [in] basePosition: base position in the world frame [m]
   * @param [in] baseYaw: yaw of the base [rad]
   * @param [in] resolution: distance between points [m]
   * @return heights relative to the ground height under the base [m]
   */
  TerrainHeights getTerrainHeightsAroundBase(const terrain_model::TerrainModel& terrain,
    const terrain_model::vector2_t& basePosition, ocs2::scalar_t baseYaw, ocs2::scalar_t resolution);
} // namespace legged_locomotion_rl

#endif
