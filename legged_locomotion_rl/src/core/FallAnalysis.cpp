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

#include <legged_locomotion_rl/core/FallAnalysis.hpp>

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace legged_locomotion_rl
{
  using legged_locomotion_controller::PlannedFoothold;

  namespace
  {
    // Sums of control periods
    constexpr double timeEpsilon = 1e-9;

    FallAnalysis::Cause getMissedContactCause(TouchdownStatistics::Category category)
    {
      switch(category)
      {
        case TouchdownStatistics::FOOTHOLD_AT_EDGE: return FallAnalysis::MISSED_FOOTHOLD_AT_EDGE;
        case TouchdownStatistics::PLANNED_OUTSIDE: return FallAnalysis::MISSED_PLANNED_OUTSIDE;
        case TouchdownStatistics::OUTSIDE: return FallAnalysis::MISSED_OUTSIDE;
        case TouchdownStatistics::INSIDE: return FallAnalysis::MISSED_INSIDE;
        default: return FallAnalysis::MISSED_REGION_NOT_KNOWN;
      }
    }

    void checkPositive(double value, const std::string& name)
    {
      if(!std::isfinite(value) || !(value > 0.0))
      {
        throw std::invalid_argument("[FallAnalysis]: " + name + " has to be finite and positive!");
      }
    }
  } // namespace

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  FallAnalysis::FallAnalysis(size_t endEffectorNumber, Settings settings): settings_(settings),
    touchdownStatistics_(endEffectorNumber, settings.missingContactDuration, settings.footholdEdgeMargin),
    endEffectors_(endEffectorNumber)
  {
    checkPositive(settings_.window, "Window");
    checkPositive(settings_.fallTilt, "Tilt of a fall");
    checkPositive(settings_.fallDrop, "Drop of a fall");
    checkPositive(settings_.earlyContactDuration, "Early contact duration");
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  const std::array<std::string, FallAnalysis::CAUSE_NUMBER>& FallAnalysis::getCauseNames()
  {
    static const std::array<std::string, CAUSE_NUMBER> names = {
      "controller failed",
      "missed contact with the planned foothold at the edge of its region",
      "missed contact with the end effector planned by the MPC outside the region",
      "missed contact with the end effector outside the region",
      "missed contact with the end effector inside the region",
      "missed contact with the region not known",
      "contact lost in the planned stance",
      "stumble in the planned swing",
      "MPC diverged",
      "push",
      "not known"
    };
    return names;
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  const std::string& FallAnalysis::getFallStartName(FallStart fallStart)
  {
    static const std::array<std::string, 3> names = {"not falling", "tilted", "dropped"};
    return names.at(static_cast<size_t>(fallStart));
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  bool FallAnalysis::isMissedContact(Cause cause)
  {
    return cause >= MISSED_FOOTHOLD_AT_EDGE && cause <= MISSED_REGION_NOT_KNOWN;
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  void FallAnalysis::clear()
  {
    hasPreviousUpdate_ = false;
    fallStart_ = NOT_FALLING;
    std::fill(endEffectors_.begin(), endEffectors_.end(), EndEffectorMemory());
    mpcDivergedEvent_ = NO_EVENT;
    pushEvent_ = NO_EVENT;
    events_.clear();
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  void FallAnalysis::update(const BaseState& base, const std::vector<EndEffectorState>& endEffectors,
    const std::vector<PlannedFoothold>& footholds)
  {
    if(endEffectors.size() != endEffectors_.size() || footholds.size() != endEffectors_.size())
    {
      throw std::invalid_argument("[FallAnalysis]: States and footholds of every end effector are needed!");
    }

    if(!hasPreviousUpdate_)
    {
      startTime_ = base.time;
      startHeight_ = base.height;
    }

    updateFallStart(base);
    const double divergences = mpcDivergedEvent_ == NO_EVENT ? 1.0 : events_[mpcDivergedEvent_].value + 1.0;
    updateRobotEvent(mpcDivergedEvent_, MPC_DIVERGED, base.mpcDiverged, base.time, divergences);
    updateRobotEvent(pushEvent_, PUSH, base.pushForce > 0.0, base.time, base.pushForce);
    for(size_t i = 0; i < endEffectors_.size(); ++i)
    {
      updateEndEffector(i, base.time, endEffectors[i], footholds[i]);
    }

    lastTime_ = base.time;
    hasPreviousUpdate_ = true;
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  void FallAnalysis::updateFallStart(const BaseState& base)
  {
    const bool tilted = base.tilt > settings_.fallTilt;
    const bool dropped = startHeight_ - base.height > settings_.fallDrop;
    if(!tilted && !dropped)
    {
      fallStart_ = NOT_FALLING;
    }
    else if(fallStart_ == NOT_FALLING)
    {
      fallStart_ = tilted ? TILTED : DROPPED;
      fallStartTime_ = base.time;
    }
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  void FallAnalysis::updateRobotEvent(size_t& activeEvent, Cause cause, bool active, double time, double value)
  {
    if(!active)
    {
      activeEvent = NO_EVENT;
      return;
    }
    if(activeEvent == NO_EVENT)
    {
      activeEvent = events_.size();
      events_.push_back({cause, -1, time, time, value});
    }
    Event& event = events_[activeEvent];
    event.end = time;
    event.value = std::max(event.value, value);
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  void FallAnalysis::updateEndEffector(size_t endEffectorIndex, double time, const EndEffectorState& state,
    const PlannedFoothold& foothold)
  {
    EndEffectorMemory& memory = endEffectors_[endEffectorIndex];
    const bool wasPlannedContact = hasPreviousUpdate_ ? memory.plannedContact : state.plannedContact;
    memory.plannedContact = state.plannedContact;

    if(state.plannedContact && !wasPlannedContact)
    {
      memory.touchdownTime = time;
      memory.touchdownCause = getMissedContactCause(touchdownStatistics_.classify(foothold, state.plannedPosition,
        state.position));
      memory.touchdownClearance = state.clearance;
    }

    // Contact before this time was in the last swing, not in the touchdown
    const double touchdownStart = memory.touchdownTime - settings_.earlyContactDuration - timeEpsilon;

    if(!state.plannedContact)
    {
      if(wasPlannedContact)
      {
        // Stance shorter than the missing contact duration, without any contact
        if(memory.contactMissing && memory.missingContactEvent == NO_EVENT &&
           isMissedContact(memory.missingContact.cause))
        {
          memory.missingContact.end = time;
          events_.push_back(memory.missingContact);
        }
        memory.contactMissing = false;
        memory.missingContactEvent = NO_EVENT;
        memory.stumbled = false;
      }
      if(state.measuredContact)
      {
        // End effector has to be above the ground before it, contacts just after the lift off are not stumbles
        if(!memory.stumbled && time - memory.lastContactTime > settings_.earlyContactDuration - timeEpsilon &&
           state.timeToTouchdown > settings_.earlyContactDuration + timeEpsilon)
        {
          memory.stumbled = true;
          events_.push_back({STUMBLE, static_cast<int>(endEffectorIndex), time, time, state.timeToTouchdown});
        }
        memory.lastContactTime = time;
      }
      return;
    }

    if(state.measuredContact)
    {
      memory.lastContactTime = time;
      memory.contactMissing = false;
      memory.missingContactEvent = NO_EVENT;
      return;
    }

    if(!memory.contactMissing)
    {
      const bool lost = memory.lastContactTime >= touchdownStart;
      memory.contactMissing = true;
      memory.missingContact = {lost ? CONTACT_LOST : memory.touchdownCause, static_cast<int>(endEffectorIndex), time,
        time, lost ? state.clearance : memory.touchdownClearance};
    }
    if(memory.missingContactEvent == NO_EVENT &&
       time - memory.missingContact.start >= settings_.missingContactDuration - timeEpsilon)
    {
      memory.missingContactEvent = events_.size();
      events_.push_back(memory.missingContact);
    }
    if(memory.missingContact.cause == CONTACT_LOST)
    {
      memory.missingContact.value = std::max(memory.missingContact.value, state.clearance);
    }
    if(memory.missingContactEvent != NO_EVENT)
    {
      events_[memory.missingContactEvent].end = time;
      events_[memory.missingContactEvent].value = memory.missingContact.value;
    }
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  bool FallAnalysis::isInWindow(const Event& event, double windowEnd) const
  {
    return event.start <= windowEnd + timeEpsilon && event.end > windowEnd - settings_.window + timeEpsilon;
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  FallAnalysis::Report FallAnalysis::getReport(bool terminated) const
  {
    Report report;
    report.terminated = terminated;
    if(!hasPreviousUpdate_)
    {
      // Ended before the first control step
      report.cause = terminated ? CONTROLLER_FAILED : NOT_KNOWN;
      return report;
    }

    report.fallStart = fallStart_;
    report.fallStartTime = fallStart_ == NOT_FALLING ? lastTime_ : fallStartTime_;

    // Reference windows one after another from the start of the episode
    const bool windowOfFall = terminated || fallStart_ != NOT_FALLING;
    const double referenceEnd = report.fallStartTime - (windowOfFall ? settings_.window : 0.0);
    for(size_t k = 1; startTime_ + static_cast<double>(k) * settings_.window <= referenceEnd + timeEpsilon; ++k)
    {
      ++report.referenceWindows;
      std::array<bool, CAUSE_NUMBER> found{};
      for(const Event& event: events_)
      {
        if(isInWindow(event, startTime_ + static_cast<double>(k) * settings_.window)) found[event.cause] = true;
      }
      for(size_t i = 0; i < CAUSE_NUMBER; ++i)
      {
        if(found[i]) ++report.referenceEvents[i];
      }
    }

    if(!terminated)
    {
      return report;
    }

    for(const Event& event: events_)
    {
      if(isInWindow(event, report.fallStartTime)) report.events.push_back(event);
    }
    std::stable_sort(report.events.begin(), report.events.end(), [](const Event& lhs, const Event& rhs)
    {
      return lhs.start < rhs.start;
    });

    double missedContactHeight = -std::numeric_limits<double>::infinity();
    bool mpcDiverged = false;
    for(const Event& event: report.events)
    {
      mpcDiverged = mpcDiverged || event.cause == MPC_DIVERGED;
      if(isMissedContact(event.cause))
      {
        if(event.value > missedContactHeight)
        {
          missedContactHeight = event.value;
          report.cause = event.cause;
        }
      }
      else
      {
        // Missed contacts are before the other causes of events
        report.cause = std::min(report.cause, event.cause);
      }
    }
    if(fallStart_ == NOT_FALLING && !mpcDiverged)
    {
      report.cause = CONTROLLER_FAILED;
    }
    return report;
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  void FallAnalysis::Counters::add(const Report& report)
  {
    referenceWindows += report.referenceWindows;
    for(size_t i = 0; i < CAUSE_NUMBER; ++i) causes[i].referenceEvents += report.referenceEvents[i];
    if(!report.terminated)
    {
      return;
    }

    ++falls;
    ++causes[report.cause].falls;
    std::array<bool, CAUSE_NUMBER> found{};
    for(const Event& event: report.events) found[event.cause] = true;
    for(size_t i = 0; i < CAUSE_NUMBER; ++i)
    {
      if(found[i]) ++causes[i].fallEvents;
    }
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  void FallAnalysis::Counters::add(const Counters& other)
  {
    falls += other.falls;
    referenceWindows += other.referenceWindows;
    for(size_t i = 0; i < CAUSE_NUMBER; ++i)
    {
      causes[i].falls += other.causes[i].falls;
      causes[i].fallEvents += other.causes[i].fallEvents;
      causes[i].referenceEvents += other.causes[i].referenceEvents;
    }
  }
} // namespace legged_locomotion_rl
