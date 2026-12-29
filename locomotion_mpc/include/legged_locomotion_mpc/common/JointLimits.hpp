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

#ifndef __JOINT_LIMITS_LEGGED_LOCOMOTION_MPC__
#define __JOINT_LIMITS_LEGGED_LOCOMOTION_MPC__

#include <cstddef>
#include <string>
#include <vector>

#include <ocs2_core/Types.h>

namespace legged_locomotion_mpc
{
  /**
   * Limits of the actuated joints of the MPC (joint limits and joint torque limits soft constraints, joint trajectory
   * planner) in the joint order of the robot model. Position limits are limits of the joints, velocity and torque
   * limits are symmetric limits of the actuators: the actuator of joint i (see joint transmissions) has limits i.
   * They can be tighter than the limits of the URDF (margins of the MPC), never wider
   */
  struct JointLimits
  {
    // [rad], lowerPositions < upperPositions
    ocs2::vector_t lowerPositions;
    ocs2::vector_t upperPositions;

    // [rad/s], positive
    ocs2::vector_t velocities;

    // [Nm], positive
    ocs2::vector_t torques;
  };

  /**
   * Limits of the actuated joints of a robot model (URDF): the last actuatedDofNum elements of its position limits
   * and of its velocity and effort limits, so it works for models with a fixed and a floating base
   *
   * @param [in] model: pinocchio model
   * @param [in] actuatedDofNum: number of actuated joints (the last joints of the model)
   * @return limits of the robot model
   */
  template <typename Model>
  JointLimits getRobotModelJointLimits(const Model& model, size_t actuatedDofNum)
  {
    const auto jointNumber = static_cast<Eigen::Index>(actuatedDofNum);
    JointLimits limits;
    limits.lowerPositions = model.lowerPositionLimit.tail(jointNumber);
    limits.upperPositions = model.upperPositionLimit.tail(jointNumber);
    limits.velocities = model.velocityLimit.tail(jointNumber);
    limits.torques = model.effortLimit.tail(jointNumber);
    return limits;
  }

  /**
   * Loads the limits of every actuated joint from the block fieldName: one block per joint name with the required
   * values lowerPosition, upperPosition [rad], velocity [rad/s] and torque [Nm]. Throws std::invalid_argument when
   * the block or a joint block is missing, a joint block is unknown or repeated, a value is missing or not finite,
   * lowerPosition is not smaller than upperPosition, velocity or torque is not positive, or a limit is wider than
   * the limit of the robot model: lowerPosition below it, upperPosition, velocity or torque above it
   *
   * @param [in] filename: file path with the settings
   * @param [in] jointNames: names of the actuated joints in the order of the robot model
   * @param [in] robotModelLimits: limits of the robot model (URDF) in the same order, see getRobotModelJointLimits()
   * @param [in] fieldName: field where the limits are defined
   * @param [in] verbose: print the loaded values
   * @return limits of the MPC
   */
  JointLimits loadJointLimits(const std::string& filename, const std::vector<std::string>& jointNames,
    const JointLimits& robotModelLimits, const std::string& fieldName = "joint_limits", bool verbose = true);
} // namespace legged_locomotion_mpc

#endif
