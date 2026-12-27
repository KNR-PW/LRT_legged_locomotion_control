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

#include <legged_locomotion_controller/PlannedFoothold.hpp>

#include <algorithm>
#include <limits>
#include <stdexcept>
#include <utility>

namespace legged_locomotion_controller
{
  using ocs2::scalar_t;

  namespace
  {
    // Touchdown at the time of a step belongs to the stance of planned contact and to the swing of planned swing
    constexpr scalar_t timeEpsilon = 1e-9;
  } // namespace

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  bool PlannedFoothold::hasRegion() const
  {
    return edgeNormals.rows() > 0 && edgeOffsets.size() == edgeNormals.rows();
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  scalar_t PlannedFoothold::getEdgeDistance(const Eigen::Matrix<scalar_t, 3, 1>& point) const
  {
    if(!hasRegion())
    {
      return std::numeric_limits<scalar_t>::quiet_NaN();
    }
    return (edgeNormals * point + edgeOffsets).minCoeff();
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  PlannedFootholdSelector::PlannedFootholdSelector(size_t endEffectorNumber):
    touchdowns_(endEffectorNumber), footholds_(endEffectorNumber)
  {
    if(endEffectorNumber > 8)
    {
      throw std::invalid_argument("[PlannedFootholdSelector]: At most 8 end effectors (contact flags)!");
    }
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  void PlannedFootholdSelector::reset()
  {
    for(auto& touchdowns: touchdowns_) touchdowns.clear();
    std::fill(footholds_.begin(), footholds_.end(), PlannedFoothold());
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  void PlannedFootholdSelector::setTouchdowns(std::vector<std::vector<PlannedFoothold>> touchdowns)
  {
    if(touchdowns.size() != footholds_.size())
    {
      throw std::invalid_argument("[PlannedFootholdSelector]: Touchdowns of every end effector are needed!");
    }
    for(const auto& endEffectorTouchdowns: touchdowns)
    {
      const bool sorted = std::is_sorted(endEffectorTouchdowns.begin(), endEffectorTouchdowns.end(),
        [](const PlannedFoothold& lhs, const PlannedFoothold& rhs) {return lhs.touchdownTime < rhs.touchdownTime;});
      const bool valid = std::all_of(endEffectorTouchdowns.begin(), endEffectorTouchdowns.end(),
        [](const PlannedFoothold& foothold) {return foothold.valid;});
      if(!sorted || !valid)
      {
        throw std::invalid_argument("[PlannedFootholdSelector]: Touchdowns have to be valid and in time order!");
      }
    }
    touchdowns_ = std::move(touchdowns);
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  const std::vector<PlannedFoothold>& PlannedFootholdSelector::update(scalar_t time,
    const std::bitset<8>& plannedContactFlags)
  {
    for(size_t i = 0; i < footholds_.size(); ++i)
    {
      const auto& touchdowns = touchdowns_[i];
      if(plannedContactFlags[i])
      {
        // Last touchdown up to now started the stance, without it the stance started before the policy
        const auto last = std::find_if(touchdowns.rbegin(), touchdowns.rend(),
          [&](const PlannedFoothold& foothold) {return foothold.touchdownTime <= time + timeEpsilon;});
        if(last != touchdowns.rend())
        {
          footholds_[i] = *last;
        }
      }
      else
      {
        // Next touchdown, none in the policy: no foothold
        const auto next = std::find_if(touchdowns.begin(), touchdowns.end(),
          [&](const PlannedFoothold& foothold) {return foothold.touchdownTime >= time - timeEpsilon;});
        footholds_[i] = next != touchdowns.end() ? *next : PlannedFoothold();
      }
    }
    return footholds_;
  }
} // namespace legged_locomotion_controller
