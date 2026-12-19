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

#include <legged_locomotion_rl/core/TerrainSampling.hpp>

#include <cmath>

namespace legged_locomotion_rl
{
  using namespace ocs2;
  using terrain_model::TerrainModel;
  using terrain_model::vector2_t;
  using terrain_model::vector3_t;

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  scalar_t getGroundHeight(const TerrainModel& terrain, const vector2_t& position)
  {
    return terrain.getSmoothedPosition(position).z();
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  scalar_t getTerrainHeight(const TerrainModel& terrain, const vector2_t& position)
  {
    // Profile of a line with zero length is the height at the point, empty outside of the map
    const vector3_t point(position.x(), position.y(), 0.0);
    const auto profile = terrain.getHeightProfileAlongLine(point, point);
    if(!profile.empty() && std::isfinite(profile.front().y()))
    {
      return profile.front().y();
    }
    return getGroundHeight(terrain, position);
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  TerrainHeights getTerrainHeightsAroundBase(const TerrainModel& terrain, const vector2_t& basePosition,
    scalar_t baseYaw, scalar_t resolution)
  {
    const scalar_t groundHeight = getGroundHeight(terrain, basePosition);
    const vector2_t heading(std::cos(baseYaw), std::sin(baseYaw));
    const vector2_t lateral(-heading.y(), heading.x());

    // Distance of point i from the center of the grid
    const auto getOffset = [resolution](size_t i, size_t pointNumber)
    {
      return (static_cast<scalar_t>(i) - 0.5 * static_cast<scalar_t>(pointNumber - 1)) * resolution;
    };

    TerrainHeights heights;
    for(size_t i = 0; i < Definitions::TERRAIN_HEADING_POINT_NUMBER; ++i)
    {
      const scalar_t headingOffset = getOffset(i, Definitions::TERRAIN_HEADING_POINT_NUMBER);
      for(size_t j = 0; j < Definitions::TERRAIN_LATERAL_POINT_NUMBER; ++j)
      {
        const scalar_t lateralOffset = getOffset(j, Definitions::TERRAIN_LATERAL_POINT_NUMBER);
        const vector2_t position = basePosition + headingOffset * heading + lateralOffset * lateral;
        heights[i * Definitions::TERRAIN_LATERAL_POINT_NUMBER + j] = getTerrainHeight(terrain, position)
          - groundHeight;
      }
    }
    return heights;
  }
} // namespace legged_locomotion_rl
