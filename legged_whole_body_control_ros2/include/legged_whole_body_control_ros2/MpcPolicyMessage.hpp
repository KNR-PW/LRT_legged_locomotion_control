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

#ifndef __MPC_POLICY_MESSAGE_LEGGED_WHOLE_BODY_CONTROL_ROS2__
#define __MPC_POLICY_MESSAGE_LEGGED_WHOLE_BODY_CONTROL_ROS2__

#include <string>

#include <ocs2_core/Types.h>

#include <legged_whole_body_control/MpcPolicyEvaluator.hpp>

#include <legged_locomotion_msgs/msg/mpc_policy.hpp>

namespace legged_whole_body_control_ros2
{
  /**
   * Reads MPC policy message into the evaluator, only feedforward controller is supported. All policy
   * times are shifted by timeOffset. Invalid message is ignored and the previous policy is kept.
   * @param [in] message: MPC policy message
   * @param [in] timeOffset: time added to policy times (MPC time -> caller time) [s]
   * @param [in, out] evaluator: policy evaluator (dimensions of the policy are checked against it)
   * @param [out] error: reason why message is invalid
   * @return true if policy of the evaluator was replaced
   */
  bool readMpcPolicy(const legged_locomotion_msgs::msg::MpcPolicy& message, ocs2::scalar_t timeOffset,
    legged_whole_body_control::MpcPolicyEvaluator& evaluator, std::string& error);
} // namespace legged_whole_body_control_ros2

#endif
