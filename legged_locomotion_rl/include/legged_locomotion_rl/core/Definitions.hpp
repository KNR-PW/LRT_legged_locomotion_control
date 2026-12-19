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

#ifndef __DEFINITIONS_CORE_LEGGED_LOCOMOTION_RL__
#define __DEFINITIONS_CORE_LEGGED_LOCOMOTION_RL__

#include <cstddef>

#include <legged_locomotion_rl/core/UserDefinitions.hpp>

/**
 * Dimensions and layouts of actions and observations of the policy, derived from UserDefinitions.hpp
 * (do not change them here). *_INDEX: first element of the part, *_DIM: number of its elements.
 */
namespace legged_locomotion_rl
{
  namespace Definitions
  {
    /** Action */

    // Stepping frequency
    static constexpr size_t STEPPING_FREQUENCY_INDEX = 0;

    // Swing ratio
    static constexpr size_t SWING_RATIO_INDEX = STEPPING_FREQUENCY_INDEX + 1;

    // Phase offsets of end effectors 1, 2, ... relative to end effector 0
    static constexpr size_t PHASE_OFFSETS_INDEX = SWING_RATIO_INDEX + 1;
    static constexpr size_t PHASE_OFFSETS_DIM = END_EFFECTOR_NUMBER - 1;

    // Per end effector: swing height, phase of the swing midpoint, tangential progress and tangential velocity
    // factor at the midpoint
    static constexpr size_t SWING_PARAMETERS_INDEX = PHASE_OFFSETS_INDEX + PHASE_OFFSETS_DIM;
    static constexpr size_t SWING_PARAMETER_DIM = 4;

    // Virtual external wrench: force, torque
    static constexpr size_t WRENCH_INDEX = SWING_PARAMETERS_INDEX + SWING_PARAMETER_DIM * END_EFFECTOR_NUMBER;
    static constexpr size_t WRENCH_DIM = 6;

    static constexpr size_t ACTION_DIM = WRENCH_INDEX + WRENCH_DIM;

    /** Observation */

    // Commanded base linear and angular velocity (base frame)
    static constexpr size_t COMMAND_INDEX = 0;
    static constexpr size_t COMMAND_DIM = 6;

    // Measured base linear and angular velocity (base frame)
    static constexpr size_t BASE_VELOCITY_INDEX = COMMAND_INDEX + COMMAND_DIM;
    static constexpr size_t BASE_VELOCITY_DIM = 6;

    // Gravity unit vector (base frame)
    static constexpr size_t GRAVITY_INDEX = BASE_VELOCITY_INDEX + BASE_VELOCITY_DIM;
    static constexpr size_t GRAVITY_DIM = 3;

    // Base height above the ground
    static constexpr size_t BASE_HEIGHT_INDEX = GRAVITY_INDEX + GRAVITY_DIM;
    static constexpr size_t BASE_HEIGHT_DIM = 1;

    // Joint positions, velocities and torques
    static constexpr size_t JOINT_POSITIONS_INDEX = BASE_HEIGHT_INDEX + BASE_HEIGHT_DIM;
    static constexpr size_t JOINT_VELOCITIES_INDEX = JOINT_POSITIONS_INDEX + JOINT_NUMBER;
    static constexpr size_t JOINT_TORQUES_INDEX = JOINT_VELOCITIES_INDEX + JOINT_NUMBER;

    // Per end effector: planned contact flag, measured contact flag, time to touchdown, time to lift off
    static constexpr size_t CONTACTS_INDEX = JOINT_TORQUES_INDEX + JOINT_NUMBER;
    static constexpr size_t CONTACT_DIM = 4;

    // Terrain heights around the base relative to the ground under it: heading points from the rear to the front,
    // for each of them lateral points from the right to the left
    static constexpr size_t TERRAIN_HEIGHTS_INDEX = CONTACTS_INDEX + CONTACT_DIM * END_EFFECTOR_NUMBER;
    static constexpr size_t TERRAIN_HEIGHTS_DIM = TERRAIN_HEADING_POINT_NUMBER * TERRAIN_LATERAL_POINT_NUMBER;

    // Previous action
    static constexpr size_t PREVIOUS_ACTION_INDEX = TERRAIN_HEIGHTS_INDEX + TERRAIN_HEIGHTS_DIM;

    static constexpr size_t OBSERVATION_DIM = PREVIOUS_ACTION_INDEX + ACTION_DIM;
  } // namespace Definitions
} // namespace legged_locomotion_rl

#endif
