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

#include <legged_whole_body_control/MpcPolicyEvaluator.hpp>

#include <algorithm>
#include <cassert>
#include <cmath>
#include <stdexcept>

#include <legged_whole_body_control/ContactFlagsFusion.hpp>

namespace legged_whole_body_control
{
  using namespace ocs2;

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  MpcPolicyEvaluator::MpcPolicyEvaluator(size_t stateDim, size_t inputDim, size_t endEffectorNum):
    stateDim_(stateDim), inputDim_(inputDim), endEffectorNum_(endEffectorNum)
  {
    if(stateDim_ == 0 || inputDim_ == 0)
    {
      throw std::invalid_argument("[MpcPolicyEvaluator]: State and input dimensions have to be positive!");
    }

    // Modes are converted to contact flags
    if(endEffectorNum_ == 0 || endEffectorNum_ > MAX_LEG_NUMBER)
    {
      throw std::invalid_argument("[MpcPolicyEvaluator]: Number of end effectors has to be in [1, "
        + std::to_string(MAX_LEG_NUMBER) + "]!");
    }
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  bool MpcPolicyEvaluator::isValid(const PrimalSolution& policy,
    const std::vector<std::vector<vector3_t>>& terrainNormals, std::string& error) const
  {
    const size_t pointNum = policy.timeTrajectory_.size();

    if(pointNum == 0)
    {
      error = "policy is empty";
      return false;
    }

    if(policy.stateTrajectory_.size() != pointNum || policy.inputTrajectory_.size() != pointNum)
    {
      error = "policy trajectories have different lengths";
      return false;
    }

    if(terrainNormals.size() != pointNum)
    {
      error = "wrong number of terrain normals";
      return false;
    }

    if(policy.controllerPtr_ == nullptr)
    {
      error = "policy has no controller";
      return false;
    }

    // Time trajectory has to be sorted for interpolation
    for(size_t k = 0; k < pointNum; ++k)
    {
      const scalar_t time = policy.timeTrajectory_[k];
      if(!std::isfinite(time) || (k > 0 && time < policy.timeTrajectory_[k - 1]))
      {
        error = "time trajectory is not finite or not sorted";
        return false;
      }
    }

    for(const auto index: policy.postEventIndices_)
    {
      if(index >= pointNum)
      {
        error = "post event index outside of the time trajectory";
        return false;
      }
    }

    const auto& eventTimes = policy.modeSchedule_.eventTimes;
    const auto& modeSequence = policy.modeSchedule_.modeSequence;

    if(modeSequence.size() != eventTimes.size() + 1)
    {
      error = "mode sequence size is not number of event times + 1";
      return false;
    }

    for(size_t i = 0; i < eventTimes.size(); ++i)
    {
      if(!std::isfinite(eventTimes[i]) || (i > 0 && eventTimes[i] < eventTimes[i - 1]))
      {
        error = "event times are not finite or not sorted";
        return false;
      }
    }

    // Mode is a bit set of contact flags, only end effector bits can be set
    const size_t modeNum = size_t(1) << endEffectorNum_;
    for(const auto mode: modeSequence)
    {
      if(mode >= modeNum)
      {
        error = "mode is not valid for this number of end effectors";
        return false;
      }
    }

    for(size_t k = 0; k < pointNum; ++k)
    {
      const auto& state = policy.stateTrajectory_[k];
      const auto& input = policy.inputTrajectory_[k];

      if(static_cast<size_t>(state.size()) != stateDim_ || static_cast<size_t>(input.size()) != inputDim_)
      {
        error = "wrong state or input dimension";
        return false;
      }

      // Non-finite values would make every WBC problem unsolvable
      if(!state.allFinite() || !input.allFinite())
      {
        error = "state or input has non-finite values";
        return false;
      }

      if(terrainNormals[k].size() != endEffectorNum_)
      {
        error = "wrong number of terrain normals";
        return false;
      }

      for(const auto& normal: terrainNormals[k])
      {
        // WBC requires finite, non-zero normals (only asserted there)
        if(!normal.allFinite() || normal.norm() < 1e-6)
        {
          error = "terrain normal is zero or not finite";
          return false;
        }
      }
    }

    return true;
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  bool MpcPolicyEvaluator::setPolicy(std::unique_ptr<PrimalSolution> policy, std::unique_ptr<CommandData> command,
    std::unique_ptr<PerformanceIndex> performanceIndices, std::vector<std::vector<vector3_t>> terrainNormals,
    std::string& error)
  {
    if(policy == nullptr || command == nullptr || performanceIndices == nullptr)
    {
      error = "policy, command or performance indices are missing";
      return false;
    }

    // Active policy of MRT is kept until the new one is valid
    if(!isValid(*policy, terrainNormals, error))
    {
      return false;
    }

    mrt_.setNewPolicy(std::move(command), std::move(policy), std::move(performanceIndices));

    // Evaluator is used by one thread, so MRT buffer is never locked and the new policy
    // becomes active at once. Otherwise it would stay in the buffer until the next policy
    if(!mrt_.updatePolicy())
    {
      error = "MRT policy buffer is locked";
      return false;
    }

    terrainNormals_ = std::move(terrainNormals);
    hasPolicy_ = true;

    return true;
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  void MpcPolicyEvaluator::reset()
  {
    mrt_.reset();
    hasPolicy_ = false;
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  scalar_t MpcPolicyEvaluator::getStartTime() const
  {
    assert(hasPolicy_);
    return mrt_.getPolicy().timeTrajectory_.front();
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  scalar_t MpcPolicyEvaluator::getFinalTime() const
  {
    assert(hasPolicy_);
    return mrt_.getPolicy().timeTrajectory_.back();
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  void MpcPolicyEvaluator::evaluate(scalar_t time, const vector_t& measuredState,
    vector_t& state, vector_t& input)
  {
    assert(hasPolicy_);

    size_t mode = 0;
    mrt_.evaluatePolicy(time, measuredState, state, input, mode);
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  contact_flags_t MpcPolicyEvaluator::getContactFlags(scalar_t time) const
  {
    assert(hasPolicy_);

    // Modes are checked in setPolicy, only end effector bits are set
    return contact_flags_t(mrt_.getPolicy().modeSchedule_.modeAtTime(time));
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  void MpcPolicyEvaluator::getTimesToTouchdown(scalar_t time,
    std::vector<scalar_t>& timesToTouchdown) const
  {
    assert(hasPolicy_);

    const auto& modeSchedule = mrt_.getPolicy().modeSchedule_;
    computeTimesToTouchdown(modeSchedule.eventTimes, modeSchedule.modeSequence, time,
      endEffectorNum_, timesToTouchdown);
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  void MpcPolicyEvaluator::getTimesToLiftOff(scalar_t time, std::vector<scalar_t>& timesToLiftOff) const
  {
    assert(hasPolicy_);

    const auto& modeSchedule = mrt_.getPolicy().modeSchedule_;
    computeTimesToLiftOff(modeSchedule.eventTimes, modeSchedule.modeSequence, time,
      endEffectorNum_, timesToLiftOff);
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  const std::vector<vector3_t>& MpcPolicyEvaluator::getTerrainNormals(scalar_t time) const
  {
    assert(hasPolicy_);
    return terrainNormals_[findTimePointIndex(time)];
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  size_t MpcPolicyEvaluator::findTimePointIndex(scalar_t time) const
  {
    const auto& times = mrt_.getPolicy().timeTrajectory_;
    const auto firstLaterTime = std::upper_bound(times.cbegin(), times.cend(), time);

    if(firstLaterTime == times.cbegin())
    {
      return 0;
    }

    return static_cast<size_t>(firstLaterTime - times.cbegin()) - 1;
  }
} // namespace legged_whole_body_control
