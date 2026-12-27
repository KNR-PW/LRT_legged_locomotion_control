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

#include <legged_locomotion_rl/core/TouchdownStatistics.hpp>

#include <cmath>
#include <stdexcept>

namespace legged_locomotion_rl
{
  using legged_locomotion_controller::PlannedFoothold;

  namespace
  {
    // Sums of control periods
    constexpr double timeEpsilon = 1e-9;
  } // namespace

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  TouchdownStatistics::TouchdownStatistics(size_t endEffectorNumber, double lateTouchdownDuration,
    double edgeMargin): endEffectorNumber_(endEffectorNumber), lateTouchdownDuration_(lateTouchdownDuration),
    edgeMargin_(edgeMargin), pending_(endEffectorNumber)
  {
    if(endEffectorNumber == 0 || endEffectorNumber > 8)
    {
      throw std::invalid_argument("[TouchdownStatistics]: Number of end effectors has to be in [1, 8]!");
    }
    if(!std::isfinite(lateTouchdownDuration) || !(lateTouchdownDuration > 0.0))
    {
      throw std::invalid_argument("[TouchdownStatistics]: Late touchdown duration has to be finite and positive!");
    }
    if(!std::isfinite(edgeMargin) || edgeMargin < 0.0)
    {
      throw std::invalid_argument("[TouchdownStatistics]: Edge margin has to be finite and not negative!");
    }
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  const std::array<std::string, TouchdownStatistics::CATEGORY_NUMBER>& TouchdownStatistics::getCategoryNames()
  {
    static const std::array<std::string, CATEGORY_NUMBER> names = {
      "region of the planned foothold not known",
      "planned foothold at the edge of its region",
      "end effector planned by the MPC outside the region",
      "end effector outside the region",
      "end effector inside the region"
    };
    return names;
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  TouchdownStatistics::Category TouchdownStatistics::classify(const PlannedFoothold& foothold,
    const vector3_t& plannedPosition, const vector3_t& position) const
  {
    if(!foothold.valid || !foothold.hasRegion())
    {
      return REGION_NOT_KNOWN;
    }
    if(foothold.getEdgeDistance(foothold.position) < edgeMargin_)
    {
      return FOOTHOLD_AT_EDGE;
    }
    if(foothold.getEdgeDistance(plannedPosition) < 0.0)
    {
      return PLANNED_OUTSIDE;
    }
    if(foothold.getEdgeDistance(position) < 0.0)
    {
      return OUTSIDE;
    }
    return INSIDE;
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  void TouchdownStatistics::clear()
  {
    for(auto& pending: pending_) pending.active = false;
    hasPreviousUpdate_ = false;
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  void TouchdownStatistics::update(double time, const std::bitset<8>& plannedContactFlags,
    const std::bitset<8>& measuredContacts, const std::vector<PlannedFoothold>& footholds,
    const std::vector<vector3_t>& plannedPositions, const std::vector<vector3_t>& positions)
  {
    if(footholds.size() != endEffectorNumber_ || plannedPositions.size() != endEffectorNumber_ ||
       positions.size() != endEffectorNumber_)
    {
      throw std::invalid_argument("[TouchdownStatistics]: Footholds and positions of every end effector are "
        "needed!");
    }

    for(size_t i = 0; i < endEffectorNumber_; ++i)
    {
      // Touchdown in progress: contact measured in time, or not until the late duration or the end of the stance
      auto& pending = pending_[i];
      if(pending.active)
      {
        if(measuredContacts[i])
        {
          finish(i, false);
        }
        else if(time - pending.time >= lateTouchdownDuration_ - timeEpsilon || !plannedContactFlags[i])
        {
          finish(i, true);
        }
      }

      if(hasPreviousUpdate_ && plannedContactFlags[i] && !previousPlannedContactFlags_[i])
      {
        pending.active = true;
        pending.time = time;
        pending.category = classify(footholds[i], plannedPositions[i], positions[i]);
        if(measuredContacts[i])
        {
          finish(i, false);
        }
      }
    }
    previousPlannedContactFlags_ = plannedContactFlags;
    hasPreviousUpdate_ = true;
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  void TouchdownStatistics::add(Counters& sum, const Counters& counters)
  {
    for(size_t i = 0; i < CATEGORY_NUMBER; ++i)
    {
      sum[i].touchdowns += counters[i].touchdowns;
      sum[i].late += counters[i].late;
    }
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  void TouchdownStatistics::finish(size_t endEffectorIndex, bool late)
  {
    auto& pending = pending_[endEffectorIndex];
    auto& counter = counters_[pending.category];
    ++counter.touchdowns;
    if(late) ++counter.late;
    pending.active = false;
  }
} // namespace legged_locomotion_rl
