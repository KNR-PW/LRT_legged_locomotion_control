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
 * Based on rgrandia on 13.03.20 (https://github.com/leggedrobotics/ocs2)
 */

#ifndef __SWING_PARAMETERS_LEGGED_LOCOMOTION_MPC__
#define __SWING_PARAMETERS_LEGGED_LOCOMOTION_MPC__

#include <vector>

#include <ocs2_core/Types.h>

/**
 * Settings of the swing trajectory planner (SwingTrajectoryPlanner::StaticSettings and DynamicSettings) in a light
 * header, so they can be used without the planner (pinocchio, CppAD, terrain). Loaders are in
 * SwingTrajectoryPlanner.hpp, they need the floating base model info.
 */
namespace legged_locomotion_mpc
{
  namespace locomotion
  {
    /** Swing settings loaded once (SwingTrajectoryPlanner::StaticSettings) */
    struct SwingStaticSettings
    {
      /** Velocity at the start of swing */
      ocs2::scalar_t liftOffVelocity = 0.0;

      /** Velocity at the end of swing */
      ocs2::scalar_t touchDownVelocity = 0.0;
      
      /**
       * Proportional gain for returning to the planned swing trajectory along the terrain
       * normal (used by NormalVelocityConstraint: nT (v - v_ref) + errorGain * nT (p - p_ref) = 0).
       * 10-90%-rise_time ~= 2.2 / errorGain
       * Alternatively can be measured as:
       * (velocity feedback) / (tracking error) ([m/s] / [m])
       * 0.0: position error along the normal is not corrected
       */
      ocs2::scalar_t errorGain = 0.0;
      
      /** Swing phases shorter than this time will be scaled down in height and velocity */ 
      ocs2::scalar_t swingTimeScale = 0.15;

      /** Desired sdf based clearance in the middle of the swing phase [m] */
      ocs2::scalar_t sdfMidswingMargin = 0.0; 

      /** Shrinkage of the convex terrain constrains in [m] */
      ocs2::scalar_t terrainMargin = 0.0; 
      
      /** Factor in [0, 1] with which to take previous foothold into account */ 
      ocs2::scalar_t previousFootholdFactor = 0.0;

      /** Previous foothold is taken if the new reference is within this threshold. [m] */
      ocs2::scalar_t previousFootholdDeadzone = 0.0;

      /** Previous foothold is taken if the contact phase is starting withing this time. [s] */
      ocs2::scalar_t previousFootholdTimeDeadzone = 0.0; 
      
      /** 
       * Base and foot references generated for this amount of seconds
       * after the horizon ends. 
       */
      ocs2::scalar_t referenceExtensionAfterHorizon = 0.2;

      /** Limits the amount of additional swing height from terrain adaptation. */
      ocs2::scalar_t maxSwingHeightAdaptation = 0.4;

      /**
       * Height of every end effector frame above the terrain when it is in contact [m],
       * e.g. radius of a spherical foot with its frame in the center. Planned footholds are
       * moved by it along the terrain normal. Required: one finite, not negative height for
       * each end effector (3 DoF, then 6 DoF), 0.0 for end effector frames on the contact surface.
       */
      std::vector<ocs2::scalar_t> endEffectorHeightsAboveTerrain;
    };

    /**
     * Swing parameters that can be changed at runtime (SwingTrajectoryPlanner::DynamicSettings, /swing_parameters),
     * one value per end effector
     */
    struct SwingDynamicSettings
    {
      /** Maximum height of foots at midpoint of swing phase */
      std::vector<ocs2::scalar_t> swingHeights;

      /** Time progress for midpoints in the swing phase in [0, 1) */
      std::vector<ocs2::scalar_t> phases;

      /** Swing progress for midpoints in tangential direction in [0, 1] */
      std::vector<ocs2::scalar_t> tangentialProgresses;

      /** Tangantial velocity as a factor of the average velocity.
       *  The tangential velocity will be: velocityFactor * swingdistance / dt 
       */
      std::vector<ocs2::scalar_t> tangentialVelocityFactors;
    };
  } // namespace locomotion
} // namespace legged_locomotion_mpc

#endif
