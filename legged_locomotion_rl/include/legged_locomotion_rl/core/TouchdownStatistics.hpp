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

#ifndef __TOUCHDOWN_STATISTICS_LEGGED_LOCOMOTION_RL__
#define __TOUCHDOWN_STATISTICS_LEGGED_LOCOMOTION_RL__

#include <array>
#include <bitset>
#include <string>
#include <vector>

#include <Eigen/Core>

#include <legged_locomotion_controller/PlannedFoothold.hpp>

namespace legged_locomotion_rl
{
  /**
   * Planned touchdowns of the end effectors, to tell why contacts come late (the WBC searches for the ground):
   * where the planned foothold, the end effector planned by the MPC and the measured end effector are relative to
   * the region of the foothold at the planned touchdown, and whether the contact is measured within the late
   * touchdown duration after it (or before the planned stance ends). Every touchdown is counted in the first
   * category that fits:
   *  - REGION_NOT_KNOWN: no planned foothold or its region is not known,
   *  - FOOTHOLD_AT_EDGE: planned foothold closer to the edge of its region than the edge margin (the swing goes
   *    to the edge, e.g. a foothold projected on the region),
   *  - PLANNED_OUTSIDE: end effector planned by the MPC outside the region,
   *  - OUTSIDE: end effector outside the region (it does not follow the plan),
   *  - INSIDE: end effector inside the region.
   * End effector positions are of the end effector frames of the MPC (in contact: above the terrain by their
   * heights above terrain, e.g. foot sphere centers).
   */
  class TouchdownStatistics
  {
    public:
      enum Category
      {
        REGION_NOT_KNOWN = 0,
        FOOTHOLD_AT_EDGE,
        PLANNED_OUTSIDE,
        OUTSIDE,
        INSIDE,
        CATEGORY_NUMBER
      };

      struct Counter
      {
        size_t touchdowns = 0;

        // Without measured contact within the late touchdown duration after the planned touchdown
        size_t late = 0;
      };

      using Counters = std::array<Counter, CATEGORY_NUMBER>;

      using vector3_t = Eigen::Matrix<double, 3, 1>;

      /**
       * @param [in] endEffectorNumber: number of end effectors, at most 8
       * @param [in] lateTouchdownDuration: touchdown is late without measured contact this long after it [s]
       * @param [in] edgeMargin: planned foothold closer than this to the edge of its region is at the edge [m]
       */
      TouchdownStatistics(size_t endEffectorNumber, double lateTouchdownDuration, double edgeMargin);

      // Names of the categories (for results)
      static const std::array<std::string, CATEGORY_NUMBER>& getCategoryNames();

      // Category of a planned touchdown (see the class description)
      Category classify(const legged_locomotion_controller::PlannedFoothold& foothold,
        const vector3_t& plannedPosition, const vector3_t& position) const;

      // New episode: touchdowns in progress are not counted, the first update does not find touchdowns
      void clear();

      /**
       * One control step: a touchdown is planned when the planned contact flag of an end effector switches on
       * @param [in] time: time of the step [s], not smaller than in the last update
       * @param [in] plannedContactFlags: contact flags of the MPC policy (end effector i: bit i)
       * @param [in] measuredContacts: measured contacts (end effector i: bit i)
       * @param [in] footholds: planned footholds in the end effector order (LocomotionController)
       * @param [in] plannedPositions: end effector positions planned by the MPC (world frame)
       * @param [in] positions: measured end effector positions (world frame)
       */
      void update(double time, const std::bitset<8>& plannedContactFlags, const std::bitset<8>& measuredContacts,
        const std::vector<legged_locomotion_controller::PlannedFoothold>& footholds,
        const std::vector<vector3_t>& plannedPositions, const std::vector<vector3_t>& positions);

      const Counters& getCounters() const { return counters_; }

      // Counters of several statistics (e.g. of environments in parallel threads)
      static void add(Counters& sum, const Counters& counters);

    private:
      struct PendingTouchdown
      {
        bool active = false;
        double time = 0.0;
        Category category = REGION_NOT_KNOWN;
      };

      void finish(size_t endEffectorIndex, bool late);

      const size_t endEffectorNumber_;
      const double lateTouchdownDuration_;
      const double edgeMargin_;

      Counters counters_{};
      std::vector<PendingTouchdown> pending_;
      std::bitset<8> previousPlannedContactFlags_;
      bool hasPreviousUpdate_ = false;
  };
} // namespace legged_locomotion_rl

#endif
