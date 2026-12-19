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

#ifndef __USER_DEFINITIONS_CORE_LEGGED_LOCOMOTION_RL__
#define __USER_DEFINITIONS_CORE_LEGGED_LOCOMOTION_RL__

#include <cstddef>

/**
 * Parameters of the policy set by the user (robot, terrain points). Dimensions and layouts of actions and
 * observations are derived from them in Definitions.hpp. Robot is checked against them by the LeggedEnvironment.
 */
namespace legged_locomotion_rl
{
  namespace Definitions
  {
    // Number of actuated joints of the robot (Meldog: 4 legs, 3 joints each)
    static constexpr size_t JOINT_NUMBER = 12;

    // Number of end effectors (contacts) of the robot (Meldog: 4 feet)
    static constexpr size_t END_EFFECTOR_NUMBER = 4;

    // Number of terrain height points around the base: along its heading and lateral direction. Distance between
    // points is terrainHeightResolution of the settings (11 x 11 points every 0.1 m: 1 m x 1 m)
    static constexpr size_t TERRAIN_HEADING_POINT_NUMBER = 11;
    static constexpr size_t TERRAIN_LATERAL_POINT_NUMBER = 11;
  } // namespace Definitions
} // namespace legged_locomotion_rl

#endif
