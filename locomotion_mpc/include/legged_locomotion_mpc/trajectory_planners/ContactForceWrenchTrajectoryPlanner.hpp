// Copyright (c) 2025, Bartłomiej Krajewski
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
 * Based on rgrandia on 02.03.20 (https://github.com/leggedrobotics/ocs2)
 */


#ifndef __CONTACT_FORCE_WRENCH_TRAJECTORY_PLANNER_LEGGED_LOCOMOTION_MPC__
#define __CONTACT_FORCE_WRENCH_TRAJECTORY_PLANNER_LEGGED_LOCOMOTION_MPC__

#include <string>
#include <vector>

#include <ocs2_core/Types.h>
#include <ocs2_core/reference/ModeSchedule.h>
#include <ocs2_core/reference/TargetTrajectories.h>

#include <floating_base_model/FloatingBaseModelInfo.hpp>

#include <legged_locomotion_mpc/common/Types.hpp>
#include <legged_locomotion_mpc/common/Utils.hpp>
#include <legged_locomotion_mpc/weight_compensation/PinocchioWeightCompensator.hpp>

namespace legged_locomotion_mpc
{
  namespace planners
  {
    /**
     * Reference contact forces and wrenches: weight compensation of the end effectors in contact. Load of an end
     * effector is ramped up after its touchdown and down before its liftoff (half cosine), the total force stays
     * the weight of the robot, so the load is moved smoothly between end effectors when contacts change.
     */
    class ContactForceWrenchTrajectoryPlanner
    {
      public:

        struct Settings
        {
          // Duration of the load ramps after touchdown and before liftoff [s], finite, not negative (required).
          // 0.0: load changes at once when contacts change (weight split between end effectors in contact)
          ocs2::scalar_t forceRampDuration = 0.0;
        };

        /**
         * Constructor for a ContactForceWrenchTrajectoryPlanner.
         * @param [in] weightCompensator: weight compensator
         * @param [in] settings: planner settings
         */
        ContactForceWrenchTrajectoryPlanner(
          const PinocchioWeightCompensator& weightCompensator, Settings settings);

        /**
         * Load factors of end effectors in [0, 1] at time: 0 in swing, half cosine ramp from 0 to 1 during
         * rampDuration after touchdown and from 1 to 0 during rampDuration before liftoff, 1 otherwise.
         * Contact changes outside of the mode schedule are assumed far away (factor 1).
         * @param [in] modeSchedule: mode schedule (contact flags)
         * @param [in] time: query time
         * @param [in] endEffectorNumber: number of end effectors
         * @param [in] rampDuration: duration of the ramps [s], 0.0: 1 for every end effector in contact
         */
        static std::vector<ocs2::scalar_t> getLoadFactors(const ocs2::ModeSchedule& modeSchedule,
          ocs2::scalar_t time, size_t endEffectorNumber, ocs2::scalar_t rampDuration);

        /** 
         * Update target trajectories with force and wrench trajectory.
         * Call BaseTrajectoryPlanner::updateTrajectory() before calling this function.
         * @param [in] contactFlagsTrajectory: trajectory of contact flags
         * @param [out] targetTrajectories: target trajectories
         * 
         * @remark Every element of contactFlagsTrajectory should be generated at every 
         * time point in targetTrajectories.timeTrajectory
         * (contactFlagsTrajectory[i]  at targetTrajectories.timeTrajectory[i]).
         * Generate contact trajectory with GaitPlanner::getContactFlagsAtTimes() 
         * using targetTrajectories.timeTrajectory.
         */
        void updateTargetTrajectory(const ocs2::ModeSchedule& modeSchedule,
          ocs2::TargetTrajectories& targetTrajectories);

      private:

        PinocchioWeightCompensator weightCompensator_;
        Settings settings_;
    };

    /**
     * Creates ContactForceWrenchTrajectoryPlanner settings
     * @param [in] filename: file path with planner settings.
     * @param [in] fieldName: field where settings are defined
     * @param [in] verbose: verbose flag
     * @return ContactForceWrenchTrajectoryPlanner::Settings struct
     */
    ContactForceWrenchTrajectoryPlanner::Settings loadContactForceWrenchPlannerSettings(
      const std::string& filename,
      const std::string& fieldName = "contact_force_wrench_planner_settings",
      bool verbose = true);
  } // namespace planners
} // namespace legged_locomotion_mpc

#endif