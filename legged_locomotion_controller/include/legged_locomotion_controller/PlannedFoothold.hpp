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

#ifndef __PLANNED_FOOTHOLD_LEGGED_LOCOMOTION_CONTROLLER__
#define __PLANNED_FOOTHOLD_LEGGED_LOCOMOTION_CONTROLLER__

#include <bitset>
#include <vector>

#include <Eigen/Core>

#include <ocs2_core/Types.h>

namespace legged_locomotion_controller
{
  /**
   * Foothold planned by the MPC for one touchdown of an end effector: the end of its swing and the region of the
   * terrain plane where the foot placement constraint of the MPC keeps the end effector in the stance after the
   * touchdown (convex terrain chosen by the swing planner)
   */
  struct PlannedFoothold
  {
    // False: there is no foothold, other members are not used
    bool valid = false;

    // Planned touchdown [s], in the time of LocomotionController::step()
    ocs2::scalar_t touchdownTime = 0.0;

    // End effector frame in contact at the end of the swing (reference of the swing planner), world frame [m]
    Eigen::Matrix<ocs2::scalar_t, 3, 1> position = Eigen::Matrix<ocs2::scalar_t, 3, 1>::Zero();

    /**
     * Edges of the region along the terrain plane: edgeNormals * p + edgeOffsets are the distances [m] of the
     * point p (world frame) to every edge, positive inside (rows of edgeNormals are unit vectors in the terrain
     * plane that point inside). Without the terrain margin of the MPC, so 0 is the edge of the terrain region.
     * No rows: region is not known (stance that started before the policy, e.g. at reset)
     */
    Eigen::Matrix<ocs2::scalar_t, Eigen::Dynamic, 3> edgeNormals;
    ocs2::vector_t edgeOffsets;

    bool hasRegion() const;

    /**
     * Signed distance of the point (world frame) to the edge of the region along the terrain plane [m]: positive
     * inside, negative outside (minus the largest distance beyond one edge, beyond a corner it is smaller than
     * the distance to the region), NaN without region
     */
    ocs2::scalar_t getEdgeDistance(const Eigen::Matrix<ocs2::scalar_t, 3, 1>& point) const;
  };

  /**
   * Chooses the planned foothold of every end effector at the time of a step from the touchdowns of the policy
   * in use: the next touchdown for end effectors planned in swing, the touchdown that started the stance for end
   * effectors planned in contact. A stance that started before the policy keeps the foothold of its swing (from
   * an older policy), it is not valid when there was no swing (e.g. after reset()).
   */
  class PlannedFootholdSelector
  {
    public:
      explicit PlannedFootholdSelector(size_t endEffectorNumber);

      // No touchdowns, all footholds are not valid (e.g. standing without a policy)
      void reset();

      /**
       * Touchdowns of a new policy
       * @param [in] touchdowns: valid footholds of every end effector in time order, one per touchdown
       */
      void setTouchdowns(std::vector<std::vector<PlannedFoothold>> touchdowns);

      /**
       * Footholds at the time of a step
       * @param [in] time: time of the step, not smaller than in the last update
       * @param [in] plannedContactFlags: contact flags of the policy at time (end effector i: bit i)
       * @return footholds in the end effector order
       */
      const std::vector<PlannedFoothold>& update(ocs2::scalar_t time, const std::bitset<8>& plannedContactFlags);

      const std::vector<PlannedFoothold>& getFootholds() const { return footholds_; }

    private:
      std::vector<std::vector<PlannedFoothold>> touchdowns_;
      std::vector<PlannedFoothold> footholds_;
  };
} // namespace legged_locomotion_controller

#endif
