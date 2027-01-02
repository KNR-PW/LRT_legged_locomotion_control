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

#ifndef __FALL_ANALYSIS_LEGGED_LOCOMOTION_RL__
#define __FALL_ANALYSIS_LEGGED_LOCOMOTION_RL__

#include <array>
#include <limits>
#include <string>
#include <vector>

#include <Eigen/Core>

#include <legged_locomotion_controller/PlannedFoothold.hpp>

#include <legged_locomotion_rl/core/TouchdownStatistics.hpp>

namespace legged_locomotion_rl
{
  /**
   * Probable causes of falls: events of an episode (missed contacts, pushes, ...) in the last seconds before the
   * robot started to fall. The robot starts to fall when the base tilts or drops more than the thresholds and does
   * not come back before the end of the episode, later events are effects of the fall (e.g. most of the diverged
   * MPC solutions) and are not used.
   *
   * An event before a fall does not have to be its cause (e.g. pushes are frequent), so the same events are counted
   * in windows of the same length without a fall (reference windows): a cause is probable when its event is much
   * more frequent before falls than in the reference windows.
   *
   * Works for any number of end effectors up to 8.
   */
  class FallAnalysis
  {
    public:
      /**
       * Causes in the order of the choice: the cause of a fall is the first one with an event in the window before
       * the start of the fall, but of several missed contacts the end effector highest above the terrain at its
       * planned touchdown decides
       */
      enum Cause
      {
        // Episode ended by an error of the controller (without a diverged MPC solution before it), robot did not
        // start to fall
        CONTROLLER_FAILED = 0,

        // Missed contact: no measured contact for the missing contact duration after the planned touchdown (or in
        // the whole planned stance), by the place at the planned touchdown (TouchdownStatistics::classify()).
        // Value of the event: height of the end effector above the terrain at the planned touchdown [m]
        MISSED_FOOTHOLD_AT_EDGE,
        MISSED_PLANNED_OUTSIDE,
        MISSED_OUTSIDE,
        MISSED_INSIDE,
        MISSED_REGION_NOT_KNOWN,

        // Contact measured in the planned stance (or just before it) and then lost for the missing contact
        // duration, e.g. an end effector that slipped off an edge. Value: largest height above the terrain [m]
        CONTACT_LOST,

        // End effector touched something in the planned swing earlier than the early contact duration before the
        // planned touchdown, e.g. the edge of a step. Value: time to the planned touchdown [s]
        STUMBLE,

        // MPC solution diverged, value: number of diverged solutions in a row
        MPC_DIVERGED,

        // External force acted on the base, value: largest force [N]
        PUSH,

        // None of the above
        NOT_KNOWN,

        CAUSE_NUMBER
      };

      struct Settings
      {
        // Events in this time before the start of the fall can be its cause, length of the reference windows [s]
        double window = 1.0;

        // Robot is falling with the base tilted from the vertical more than this [rad] or lower than at the start
        // of the episode by more than this [m]
        double fallTilt = 0.35;
        double fallDrop = 0.1;

        // Contact is missing without measured contact for this time in the planned stance [s]
        double missingContactDuration = 0.1;

        // Contact this long before the planned touchdown is a normal early touchdown [s]
        double earlyContactDuration = 0.05;

        // Planned foothold closer than this to the edge of its region is at the edge [m]
        double footholdEdgeMargin = 0.01;
      };

      struct BaseState
      {
        double time = 0.0;

        // Height above the terrain [m], e.g. above the mean terrain height under the end effectors
        double height = 0.0;

        // Angle between the base z axis and the vertical [rad]
        double tilt = 0.0;

        // Norm of the external force acting on the base [N]
        double pushForce = 0.0;

        // MPC was solved in this step and its solution diverged
        bool mpcDiverged = false;
      };

      struct EndEffectorState
      {
        // Contact flags of the MPC policy and of the contact sensor
        bool plannedContact = false;
        bool measuredContact = false;

        // Planned time to the next touchdown [s]
        double timeToTouchdown = std::numeric_limits<double>::infinity();

        // Height of the lowest point of the end effector above the terrain [m]
        double clearance = 0.0;

        // End effector frame planned by the MPC and measured, world frame [m]
        Eigen::Vector3d plannedPosition = Eigen::Vector3d::Zero();
        Eigen::Vector3d position = Eigen::Vector3d::Zero();
      };

      struct Event
      {
        // MISSED_..., CONTACT_LOST, STUMBLE, MPC_DIVERGED or PUSH
        Cause cause = NOT_KNOWN;

        // End effector index, -1: event of the whole robot
        int endEffector = -1;

        // Start and end [s]
        double start = 0.0;
        double end = 0.0;

        // See Cause
        double value = 0.0;
      };

      enum FallStart
      {
        // Robot was not falling at the end of the episode
        NOT_FALLING = 0,
        TILTED,
        DROPPED
      };

      /** Analysis of one episode */
      struct Report
      {
        // Episode ended by a termination (other members of the fall are not used without it)
        bool terminated = false;

        // How the robot started to fall and when [s], the end of the episode when it was not falling
        FallStart fallStart = NOT_FALLING;
        double fallStartTime = 0.0;

        Cause cause = NOT_KNOWN;

        // Events in the window before the start of the fall in time order
        std::vector<Event> events;

        // Reference windows: windows of the episode that ended before the window of the fall, and in how many of them
        // there was an event of every cause
        size_t referenceWindows = 0;
        std::array<size_t, CAUSE_NUMBER> referenceEvents{};
      };

      /** Sums of reports */
      struct Counters
      {
        size_t falls = 0;
        size_t referenceWindows = 0;

        struct Counter
        {
          // Falls with this cause, falls with its event in the window (also when another cause was chosen)
          size_t falls = 0;
          size_t fallEvents = 0;

          // Reference windows with its event
          size_t referenceEvents = 0;
        };

        std::array<Counter, CAUSE_NUMBER> causes{};

        void add(const Report& report);
        void add(const Counters& other);
      };

      /**
       * @param [in] endEffectorNumber: number of end effectors, at most 8
       * @param [in] settings: durations and thresholds, throws std::invalid_argument when they are invalid
       */
      FallAnalysis(size_t endEffectorNumber, Settings settings);

      // Names of the causes and of the starts of falls (for results, without commas)
      static const std::array<std::string, CAUSE_NUMBER>& getCauseNames();
      static const std::string& getFallStartName(FallStart fallStart);

      // One of the MISSED_... causes
      static bool isMissedContact(Cause cause);

      // New episode, the first update after it gives the height of the standing robot
      void clear();

      /**
       * One control step
       * @param [in] base: state of the base, time not smaller than in the last update
       * @param [in] endEffectors: states in the end effector order
       * @param [in] footholds: planned footholds in the end effector order (LocomotionController)
       */
      void update(const BaseState& base, const std::vector<EndEffectorState>& endEffectors,
        const std::vector<legged_locomotion_controller::PlannedFoothold>& footholds);

      /**
       * Analysis of the episode from clear() to the last update
       * @param [in] terminated: episode ended by a termination (fall, controller failure), not by a time limit
       */
      Report getReport(bool terminated) const;

    private:
      static constexpr size_t NO_EVENT = std::numeric_limits<size_t>::max();

      struct EndEffectorMemory
      {
        bool plannedContact = false;
        double lastContactTime = -std::numeric_limits<double>::infinity();

        // Planned touchdown that started the stance (minus infinity: stance since the first update)
        double touchdownTime = -std::numeric_limits<double>::infinity();
        Cause touchdownCause = NOT_KNOWN;
        double touchdownClearance = 0.0;

        // Missing contact in the planned stance and its event (NO_EVENT: shorter than the duration)
        bool contactMissing = false;
        Event missingContact;
        size_t missingContactEvent = NO_EVENT;

        // Contact of the current swing already found
        bool stumbled = false;
      };

      void updateFallStart(const BaseState& base);
      void updateRobotEvent(size_t& activeEvent, Cause cause, bool active, double time, double value);
      void updateEndEffector(size_t endEffectorIndex, double time, const EndEffectorState& state,
        const legged_locomotion_controller::PlannedFoothold& foothold);

      // Any part of the event in the window that ends at the time
      bool isInWindow(const Event& event, double windowEnd) const;

      const Settings settings_;
      const TouchdownStatistics touchdownStatistics_;

      bool hasPreviousUpdate_ = false;
      double startTime_ = 0.0;
      double lastTime_ = 0.0;
      double startHeight_ = 0.0;
      FallStart fallStart_ = NOT_FALLING;
      double fallStartTime_ = 0.0;

      std::vector<EndEffectorMemory> endEffectors_;
      size_t mpcDivergedEvent_ = NO_EVENT;
      size_t pushEvent_ = NO_EVENT;

      // All events of the episode in the order they were found
      std::vector<Event> events_;
  };
} // namespace legged_locomotion_rl

#endif
