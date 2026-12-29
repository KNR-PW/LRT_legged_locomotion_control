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

#ifndef __LOCOMOTION_CONTROLLER_LEGGED_LOCOMOTION_CONTROLLER__
#define __LOCOMOTION_CONTROLLER_LEGGED_LOCOMOTION_CONTROLLER__

#include <bitset>
#include <memory>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <ocs2_core/Types.h>

// Light parameter headers of the MPC (ocs2_core, Boost property tree), no pinocchio
#include <legged_locomotion_mpc/locomotion/GaitParameters.hpp>
#include <legged_locomotion_mpc/locomotion/SwingParameters.hpp>

#include <legged_locomotion_controller/PlannedFoothold.hpp>

// Only the user of setTerrain() or reset() with terrain needs the full type (terrain_model/core/TerrainModel.hpp)
namespace terrain_model
{
  class TerrainModel;
} // namespace terrain_model

namespace legged_locomotion_controller
{
  using vector3_t = Eigen::Matrix<ocs2::scalar_t, 3, 1>;
  using vector6_t = Eigen::Matrix<ocs2::scalar_t, 6, 1>;
  using quaternion_t = Eigen::Quaternion<ocs2::scalar_t>;

  // Contact flag i of end effector i (same type as in the MPC and the WBC)
  using contact_flags_t = std::bitset<8>;

  /**
   * MPC and whole body controller of the ROS nodes (legged_locomotion_mpc_ros2, legged_whole_body_control_ros2)
   * in one synchronous class without ROS, e.g. for simulation and learning. The caller steps it at the WBC rate
   * (wbc_base_settings.desiredFrequency) with the measured robot state; the MPC is solved inside step() at its
   * rate (task.info mpc.mpcDesiredFrequency), so the result does not depend on computation time.
   *
   * Differences to the ROS nodes:
   *  - no message timeouts: commands, gait, swing parameters and external wrench stay until they are changed
   *    (the MPC node stops the robot after velocity_timeout and sets the wrench to zero after wrench_timeout),
   *  - the MPC policy is handed to the WBC policyDelay after the observation it was computed from (in ROS: the
   *    solve and transport time), not converted to float,
   *  - a diverged MPC solution is solved again in the next step, not at once,
   *  - errors are exceptions and status flags, the caller decides what to do (the nodes deactivate).
   *
   * The header depends only on Eigen, ocs2_core and the light gait and swing parameter headers of the MPC
   * (implementation is hidden), so it can be included without pinocchio and its compile flags.
   *
   * Times are in seconds of the caller (e.g. simulation time), only their differences are used.
   * Joints are in the order of getJointNames(), end effectors in the order of getEndEffectorNames().
   */
  class LocomotionController
  {
    public:

      struct Settings
      {
        // ocs2 task file (task.info), model file (legged_model.info), WBC file (legged_wbc.info) and URDF
        std::string taskFile;
        std::string modelFile;
        std::string wbcFile;
        std::string urdfFile;

        // Maximum age of the MPC policy (from its start time) [s], the WBC stands after that
        // (policy_timeout of the WBC node). Has to be greater than policyDelay + MPC period
        ocs2::scalar_t policyTimeout = 0.5;

        // Divergence guard of the MPC (max_dynamics_violation of the MPC node), 0.0: off
        ocs2::scalar_t maxDynamicsViolation = 0.05;

        // Time from the observation of an MPC solve to the use of its policy by the WBC [s], not negative.
        // 0.0: policy is used at once (no solve time)
        ocs2::scalar_t policyDelay = 0.0;

        // Measured contacts correct the planned contact flags of the WBC (use_contact_sensors of the WBC node)
        bool useContactSensors = true;

        // Maximum number of MPC solves after reset() to get the first valid policy
        size_t maxInitialSolves = 100;

        // Threads of the MPC solver (nThreads of the sqp or ddp settings of the task file), e.g. 1 when several
        // controllers run in parallel threads (training), 0: number of the task file
        size_t mpcThreadNumber = 0;
      };

      /** Measured robot state */
      struct Observation
      {
        ocs2::scalar_t time = 0.0;

        // Base position and orientation in the world frame
        vector3_t basePosition = vector3_t::Zero();
        quaternion_t baseOrientation = quaternion_t::Identity();

        // Base velocities in the base frame
        vector3_t baseLinearVelocity = vector3_t::Zero();
        vector3_t baseAngularVelocity = vector3_t::Zero();

        // In the order of getJointNames()
        ocs2::vector_t jointPositions;
        ocs2::vector_t jointVelocities;

        // Measured contacts in the end effector order, used only when contactsValid is true
        contact_flags_t contacts;
        bool contactsValid = false;
      };

      /** Joint command of one step (joint controller input, as the joint trajectory of the WBC node) */
      struct Command
      {
        ocs2::vector_t jointTorques;

        // Desired joint state one WBC period ahead
        ocs2::vector_t jointPositions;
        ocs2::vector_t jointVelocities;

        // WBC problem solved in this step, otherwise the command of the last solved step is returned
        // (after reset(): standing torques of the MPC torque approximation, measured joint positions)
        bool solved = false;

        // WBC follows the MPC policy, otherwise it stands (no valid policy)
        bool followingPolicy = false;

        // MPC was solved in this step and its solution diverged (it is not used)
        bool mpcDiverged = false;
      };

      /**
       * Gait (as /gait_parameters): stepping frequency [Hz] (0.0: standing), swing ratio (part of the period
       * in swing, in [0, 1]), phase offsets of end effectors 1, 2, ... relative to end effector 0
       */
      using GaitParameters = legged_locomotion_mpc::locomotion::GaitDynamicParameters;

      /**
       * Swing parameters (as /swing_parameters), one value per end effector: swing heights [m] (not negative),
       * phases of the midpoint in (0, 1), tangential progresses in [0, 1], tangential velocity factors
       * (not negative)
       */
      using SwingParameters = legged_locomotion_mpc::locomotion::SwingDynamicSettings;

      /** Performance of the last MPC solve */
      struct MpcPerformance
      {
        ocs2::scalar_t cost = 0.0;
        ocs2::scalar_t dynamicsViolationSSE = 0.0;
        ocs2::scalar_t equalityConstraintsSSE = 0.0;

        // Duration of the solve (wall time) [ms]
        ocs2::scalar_t solveDurationMs = 0.0;
      };

      /** Loads the settings files and the URDF, throws when they are invalid */
      explicit LocomotionController(Settings settings);

      ~LocomotionController();

      LocomotionController(LocomotionController&&) noexcept;
      LocomotionController& operator=(LocomotionController&&) noexcept;

      LocomotionController(const LocomotionController&) = delete;
      LocomotionController& operator=(const LocomotionController&) = delete;

      /**
       * Creates the MPC (CppAD libraries are compiled or loaded, slow) and the WBC for the robot state on flat
       * terrain at z = 0, solves the MPC until the first valid policy. Gait, swing parameters and command are
       * reset to the ones in the model file, the external wrench to zero. Throws when no valid policy is found.
       * Controllers in parallel threads are reset one after another (creation of the MPC is not thread safe).
       * @param [in] observation: current robot state
       */
      void reset(const Observation& observation);

      /** As reset(observation), with terrain in the world frame (not nullptr) */
      void reset(const Observation& observation, std::unique_ptr<terrain_model::TerrainModel> terrainModel);

      /**
       * One WBC step, the MPC is solved before it when its period passed since the last solve.
       * Call reset() first. Throws on invalid observation or solver errors.
       * @param [in] observation: current robot state, time not smaller than in the last step
       * @return joint command
       */
      const Command& step(const Observation& observation);

      /** Base velocity command in the base frame (forward, lateral, vertical [m/s]) and yaw rate [rad/s] */
      void setCommand(ocs2::scalar_t headingVelocity, ocs2::scalar_t lateralVelocity,
        ocs2::scalar_t verticalVelocity, ocs2::scalar_t yawRate);

      /**
       * Gait, applied by the MPC gait planner (rate limits, gait update offset). Throws when invalid:
       * phase offsets size = end effectors - 1, swing ratio in [0, 1], stepping frequency not below the minimum
       * of the model file. The same gait can be set repeatedly, it does not change the plan.
       */
      void setGait(const GaitParameters& parameters);

      /** Swing parameters, throws when invalid */
      void setSwingParameters(const SwingParameters& parameters);

      /**
       * External wrench [force; torque] acting at the base frame origin, in the base frame
       * (as /base_external_wrench). MPC and WBC plan contact forces that balance it, so without this wrench
       * acting on the robot, the robot is pushed in the opposite direction.
       */
      void setExternalWrench(const vector6_t& wrench);

      /** New terrain in the world frame for the MPC (not nullptr) */
      void setTerrain(std::unique_ptr<terrain_model::TerrainModel> terrainModel);

      // Model (available after construction)

      const std::vector<std::string>& getJointNames() const;
      const std::vector<std::string>& getEndEffectorNames() const;
      size_t getEndEffectorNumber() const;
      ocs2::scalar_t getRobotMass() const;

      /** Period of step() [s]: WBC period (wbc_base_settings.desiredFrequency) */
      ocs2::scalar_t getControlPeriod() const;

      // State of the last step (reset() has to be called first), e.g. observations of a learned policy

      /**
       * Measured MPC state of the last step: [base linear velocity (base frame), base angular velocity (base
       * frame), base position (world), base orientation ZYX Euler angles (continuous over turns), joint positions]
       */
      const ocs2::vector_t& getMeasuredState() const;

      /** Desired MPC state and input at the time of the last step (policy or standing reference) */
      const ocs2::vector_t& getDesiredState() const;
      const ocs2::vector_t& getDesiredInput() const;

      /** Contact flags of the policy at the time of the last step (all in contact when standing) */
      const contact_flags_t& getPlannedContactFlags() const;

      /** Contact flags used by the WBC in the last step (planned, corrected by measured contacts) */
      const contact_flags_t& getContactFlags() const;

      /**
       * End effectors searching for the ground in the last step: planned contact without measured contact, the WBC
       * moves them down along the terrain normal (wbc_base_settings.contactSearchSettings)
       */
      const contact_flags_t& getContactSearchFlags() const;

      /**
       * Planned time [s] to the next touchdown (end effectors in swing) and to the next lift off (end effectors
       * in contact) at the time of the last step, infinity when there is none in the policy (or when standing)
       */
      const std::vector<ocs2::scalar_t>& getTimesToTouchdown() const;
      const std::vector<ocs2::scalar_t>& getTimesToLiftOff() const;

      /**
       * Footholds planned by the MPC at the time of the last step: of the next touchdown for end effectors planned
       * in swing, of the touchdown that started the stance for end effectors planned in contact (see
       * PlannedFootholdSelector). Not valid when there is none: no touchdown in the policy, stance since reset() or
       * since the policy was lost, standing
       */
      const std::vector<PlannedFoothold>& getPlannedFootholds() const;

      /**
       * Positions of the end effector frames planned by the MPC at the time of the last step (desired state of the
       * WBC), world frame [m], NaN before the first step
       */
      const std::vector<vector3_t>& getDesiredEndEffectorPositions() const;

      /**
       * Time points [s], MPC states (as getMeasuredState()) and inputs (as getDesiredInput()) of the last valid MPC
       * solution (also of the solves in reset()), e.g. joint positions planned over the horizon. The solver starts
       * from its previous solution, so after a failed solve that followed valid ones this is the plan the failed
       * solve started from
       */
      const std::vector<ocs2::scalar_t>& getMpcSolutionTimes() const;
      const std::vector<ocs2::vector_t>& getMpcSolutionStates() const;
      const std::vector<ocs2::vector_t>& getMpcSolutionInputs() const;

      /** Last gait set by setGait() (or loaded by reset()), it is applied by the MPC with a delay */
      const GaitParameters& getGaitParameters() const;

      /** Last external wrench set by setExternalWrench() (zero after reset()) */
      const vector6_t& getExternalWrench() const;

      /** Performance of the last MPC solve */
      const MpcPerformance& getMpcPerformance() const;

      /** Reasons of the last WBC failure and of the relaxation of its torque rate limits (empty: none) */
      const std::string& getWbcFailureReason() const;
      const std::string& getWbcTorqueRateLimitsRelaxationReason() const;

      /** Number of WBC problems in a row that were not solved */
      size_t getConsecutiveWbcFailures() const;

    private:

      struct Impl;
      std::unique_ptr<Impl> impl_;
  };
} // namespace legged_locomotion_controller

#endif
