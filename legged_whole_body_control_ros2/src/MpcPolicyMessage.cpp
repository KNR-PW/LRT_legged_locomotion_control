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

#include <legged_whole_body_control_ros2/MpcPolicyMessage.hpp>

#include <cmath>
#include <memory>
#include <vector>

#include <ocs2_core/control/FeedforwardController.h>

#include <ocs2_ros_interfaces/common/RosMsgConversions.h>

namespace legged_whole_body_control_ros2
{
  using namespace ocs2;
  using namespace legged_whole_body_control;

  bool readMpcPolicy(const legged_locomotion_msgs::msg::MpcPolicy& message, scalar_t timeOffset,
    MpcPolicyEvaluator& evaluator, std::string& error)
  {
    const auto& policyMessage = message.policy;
    const size_t stateDim = evaluator.getStateDim();
    const size_t inputDim = evaluator.getInputDim();
    const size_t endEffectorNum = evaluator.getEndEffectorNumber();

    if(!std::isfinite(timeOffset))
    {
      error = "time offset is not finite";
      return false;
    }

    if(policyMessage.controller_type != ocs2_msgs::msg::MpcFlattenedController::CONTROLLER_FEEDFORWARD)
    {
      error = "only feedforward controller is supported";
      return false;
    }

    const size_t pointNum = policyMessage.time_trajectory.size();

    if(pointNum == 0)
    {
      error = "policy is empty";
      return false;
    }

    if(policyMessage.state_trajectory.size() != pointNum ||
       policyMessage.input_trajectory.size() != pointNum || policyMessage.data.size() != pointNum)
    {
      error = "policy trajectories have different lengths";
      return false;
    }

    if(message.normals.size() != pointNum * endEffectorNum)
    {
      error = "wrong number of terrain normals";
      return false;
    }

    // Negative modes would wrap around in the conversion to ocs2 mode schedule
    for(const auto mode: policyMessage.mode_schedule.mode_sequence)
    {
      if(mode < 0)
      {
        error = "mode is not valid for this number of end effectors";
        return false;
      }
    }

    auto policy = std::make_unique<PrimalSolution>();

    policy->timeTrajectory_.resize(pointNum);
    policy->stateTrajectory_.resize(pointNum);
    policy->inputTrajectory_.resize(pointNum);

    std::vector<std::vector<float> const*> controllerData(pointNum);

    for(size_t k = 0; k < pointNum; ++k)
    {
      const auto& stateValue = policyMessage.state_trajectory[k].value;
      const auto& inputValue = policyMessage.input_trajectory[k].value;
      const auto& dataValue = policyMessage.data[k].data;

      if(stateValue.size() != stateDim || inputValue.size() != inputDim || dataValue.size() != inputDim)
      {
        error = "wrong state, input or controller dimension";
        return false;
      }

      const Eigen::Map<const Eigen::VectorXf> dataMap(dataValue.data(), dataValue.size());

      // Non-finite values would make every WBC problem unsolvable (state and input are checked by evaluator)
      if(!dataMap.allFinite())
      {
        error = "state, input or controller has non-finite values";
        return false;
      }

      policy->timeTrajectory_[k] = policyMessage.time_trajectory[k] + timeOffset;
      policy->stateTrajectory_[k] = Eigen::Map<const Eigen::VectorXf>(
        stateValue.data(), stateValue.size()).cast<scalar_t>();
      policy->inputTrajectory_[k] = Eigen::Map<const Eigen::VectorXf>(
        inputValue.data(), inputValue.size()).cast<scalar_t>();
      controllerData[k] = &dataValue;
    }

    std::vector<std::vector<vector3_t>> terrainNormals(pointNum, std::vector<vector3_t>(endEffectorNum));

    for(size_t k = 0; k < pointNum; ++k)
    {
      for(size_t i = 0; i < endEffectorNum; ++i)
      {
        const auto& normalMessage = message.normals[k * endEffectorNum + i];
        terrainNormals[k][i] = vector3_t(normalMessage.x, normalMessage.y, normalMessage.z);
      }
    }

    policy->postEventIndices_.assign(policyMessage.post_event_indices.cbegin(),
      policyMessage.post_event_indices.cend());

    policy->modeSchedule_ = ros_msg_conversions::readModeScheduleMsg(policyMessage.mode_schedule);
    for(auto& eventTime: policy->modeSchedule_.eventTimes)
    {
      eventTime += timeOffset;
    }

    // Time trajectory is checked by the evaluator, unFlatten only copies the data
    policy->controllerPtr_ = std::make_unique<FeedforwardController>(
      FeedforwardController::unFlatten(policy->timeTrajectory_, controllerData));

    // Command and performance indices are not used by WBC, they are kept as in ocs2 MRT.
    // Target trajectories are not sent by MPC node (readTargetTrajectoriesMsg throws for empty ones)
    auto command = std::make_unique<CommandData>();

    command->mpcInitObservation_ = ros_msg_conversions::readObservationMsg(policyMessage.init_observation);
    command->mpcInitObservation_.time += timeOffset;

    auto performanceIndices = std::make_unique<PerformanceIndex>(
      ros_msg_conversions::readPerformanceIndicesMsg(policyMessage.performance_indices));

    return evaluator.setPolicy(std::move(policy), std::move(command), std::move(performanceIndices),
      std::move(terrainNormals), error);
  }
} // namespace legged_whole_body_control_ros2
