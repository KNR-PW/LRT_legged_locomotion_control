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

#ifndef __LEGGED_ENVIRONMENT_CORE_LEGGED_LOCOMOTION_RL__
#define __LEGGED_ENVIRONMENT_CORE_LEGGED_LOCOMOTION_RL__

#include <array>
#include <functional>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <ocs2_core/Types.h>

#include <legged_locomotion_controller/LocomotionController.hpp>

#include <legged_locomotion_rl/core/Definitions.hpp>
#include <legged_locomotion_rl/core/LeggedEnvironmentSettings.hpp>
#include <legged_locomotion_rl/core/Simulator.hpp>

namespace legged_locomotion_rl
{
  /**
   * Learning environment of the adaptive gait subsystem: a learned policy sets the gait, the swing parameters and
   * the virtual external wrench of the MPC and WBC (LocomotionController) to follow a base velocity command. One
   * environment step (decision of the policy) is several steps of the controller and the simulator.
   *
   * Terrain and start places of episodes come from the simulator, the MPC and the observation use the same
   * terrain. Base heights (initial, observed, minimum) are above the smoothed ground under the base.
   *
   * Robustness: physical parameters of the simulated robot and terrain are randomized at every reset (simulator
   * settings, the controller keeps its nominal model), the velocity command changes during the episode (also to
   * zero), the base is pushed (short and long pushes) and the observation is noisy (the controller gets the
   * exact simulator state).
   *
   * Velocity command: the sampled command is smoothed with maximum accelerations (as a velocity smoother of the
   * robot, starting from zero at the reset) at every controller step. The controller, the observation and the
   * reward get the smoothed command (getCommand()).
   *
   * Joints and end effectors are in the order of the controller (robot model of the MPC: joints of the URDF,
   * end effectors of endEffectorThreeDofNames, then endEffectorSixDofNames), every element of the action and the
   * observation has a name with the joint or end effector name (getActionNames(), getObservationNames()).
   *
   * Action (every value in [-1, 1], clipped and filtered with actionFilterFactor, Definitions::ACTION_DIM):
   *  stepping frequency, swing ratio, phase offsets of end effectors 1, 2, ... relative to end effector 0,
   *  per end effector: swing height, phase of the swing midpoint, tangential progress and tangential velocity
   *  factor at the midpoint, then virtual external wrench (force, torque) acting at the base frame origin in the
   *  base frame
   *
   * Observation (with noise of the settings, scaled by the settings, Definitions::OBSERVATION_DIM):
   *  commanded base linear velocity (3) and angular velocity (3) in the base frame, measured base linear velocity
   *  (3) and angular velocity (3) in the base frame, gravity unit vector in the base frame (3), base height (1),
   *  joint positions, velocities and torques, per end effector: planned contact flag, measured contact flag,
   *  time to touchdown and time to lift off (clipped and divided by maximumTimeToContactSwitch), terrain heights
   *  around the base relative to the ground under it (clipped and divided by maximumTerrainHeight), previous
   *  applied (filtered) action
   *
   * Reward (mean of the controller steps of a decision, then the terms of the decision):
   *  + linearVelocityWeight * exp(-|commanded - measured base linear velocity|^2)
   *  + angularVelocityWeight * exp(-|commanded - measured base angular velocity|^2)
   *  - energyWeight * |joint torques * joint velocities (elementwise)|^2
   *  - torqueWeight * |joint torques|^2
   *  - actionRateWeight * |applied action - previous applied action|^2
   *  - mpcDivergencePenalty * number of diverged MPC solutions of the decision
   *  - terminationPenalty (episode ended)
   *  with joint torques and velocities in the joint space, base velocities in the base frame
   */
  class LeggedEnvironment
  {
    public:

      using Action = std::array<ocs2::scalar_t, Definitions::ACTION_DIM>;
      using Observation = std::array<ocs2::scalar_t, Definitions::OBSERVATION_DIM>;

      // Uniform random number in [minimum, maximum]
      using UniformDistribution = legged_locomotion_rl::UniformDistribution;

      using Settings = LeggedEnvironmentSettings;

      using ActionNames = std::array<std::string, Definitions::ACTION_DIM>;
      using ObservationNames = std::array<std::string, Definitions::OBSERVATION_DIM>;

      // Terms of the reward (class comment) in the order of getRewardTermNames(), weighted and with their signs
      static constexpr size_t REWARD_TERM_NUMBER = 7;
      using RewardTerms = std::array<ocs2::scalar_t, REWARD_TERM_NUMBER>;
      using RewardTermNames = std::array<std::string, REWARD_TERM_NUMBER>;

      /** Statistics of an episode from its reset (of an ended episode until the next reset) */
      struct EpisodeStatistics
      {
        // Name of the start place of the episode
        std::string startPlace;

        // Steps (decisions) of the episode
        size_t decisions = 0;

        // Sum of the rewards of the steps and sums of their terms
        ocs2::scalar_t reward = 0.0;
        RewardTerms rewardTerms{};

        // Diverged MPC solutions
        size_t mpcDivergences = 0;

        // Means over controller steps of the norms of base velocity errors (commanded - measured, base frame)
        // [m/s], [rad/s]
        ocs2::scalar_t linearVelocityError = 0.0;
        ocs2::scalar_t angularVelocityError = 0.0;

        // Episode ended by a termination (fall, controller failure) and its reason, otherwise it was not ended
        // or was truncated (time limit of the caller)
        bool terminated = false;
        std::string terminationReason;
      };

      /**
       * @param [in] settings: environment settings
       * @param [in] controllerSettings: settings of the MPC and WBC
       * @param [in] simulator: simulator of the robot (not nullptr)
       */
      LeggedEnvironment(Settings settings, legged_locomotion_controller::LocomotionController::Settings
        controllerSettings, std::unique_ptr<Simulator> simulator);

      /**
       * New episode: physical parameters of the simulator are randomized, robot is put in the initial state (with
       * noise) in a random start place and stands on joint controllers for settleDuration, then the controller is
       * reset (MPC is created, slow), a new velocity command is sampled and the first push is planned.
       * @param [in] uniform: random numbers, e.g. the midpoint of the range for a deterministic reset
       */
      void reset(const UniformDistribution& uniform);

      /**
       * One decision of the policy: action is applied, controller and simulator run for decisionPeriod
       * (until termination) with pushes. Reward and termination are stored, then the velocity command changes
       * (if its duration ended) and the observation is updated.
       * @param [in] action: action in [-1, 1] (clipped)
       * @param [in] uniform: random numbers of pushes, commands and observation noise
       */
      void step(const Action& action, const UniformDistribution& uniform);

      /** Observation after the last reset or step (its noise does not change until the next one) */
      void observe(Observation& observation) const;

      /** Reward of the last step */
      ocs2::scalar_t getReward() const { return reward_; }

      /** Terms of the reward of the last step, their sum is getReward() */
      const RewardTerms& getRewardTerms() const { return rewardTerms_; }

      /**
       * Names of the reward terms: "linear_velocity", "angular_velocity", "energy", "torque", "action_rate",
       * "mpc_divergence", "termination"
       */
      static const RewardTermNames& getRewardTermNames();

      /** Statistics of the current episode (of the ended one until the next reset) */
      const EpisodeStatistics& getEpisodeStatistics() const { return episodeStatistics_; }

      /** Episode ended in the last step or reset (robot fell, controller failed) */
      bool isTerminated() const { return terminated_; }

      /** Reason of the termination, empty if not terminated */
      const std::string& getTerminationReason() const { return terminationReason_; }

      /** Diverged MPC solutions of the last step (penalized) */
      size_t getMpcDivergences() const { return mpcDivergences_; }

      /** MPC solutions diverged in a row until the last control step (0: it did not diverge or was not solved) */
      size_t getConsecutiveMpcDivergences() const { return consecutiveMpcDivergences_; }

      /**
       * Names of the action elements, e.g. "stepping_frequency", "phase_offset_<end effector>" (relative to the
       * first end effector), "wrench_force_x"
       */
      const ActionNames& getActionNames() const { return actionNames_; }

      /**
       * Names of the observation elements, e.g. "base_height", "joint_position_<joint>",
       * "time_to_touchdown_<end effector>", "previous_<action name>"
       */
      const ObservationNames& getObservationNames() const { return observationNames_; }

      /** Start place of the episode */
      const StartPlace& getStartPlace() const { return simulator_->getStartPlaces()[startPlaceIndex_]; }

      /** Base velocity command of the controller (smoothed sampled command): heading, lateral, yaw rate */
      const std::array<ocs2::scalar_t, 3>& getCommand() const { return command_; }

      /** Last sampled base velocity command, the smoothed command moves towards it: heading, lateral, yaw rate */
      const std::array<ocs2::scalar_t, 3>& getSampledCommand() const { return sampledCommand_; }

      /** Current push force at the center of mass of the base in the world frame [N] (zero without a push) */
      const legged_locomotion_controller::vector3_t& getPushForce() const { return pushForce_; }

      const Settings& getSettings() const { return settings_; }

      const legged_locomotion_controller::LocomotionController& getController() const { return controller_; }

      const Simulator& getSimulator() const { return *simulator_; }

      /**
       * Function called after every control step (controller and simulator stepped, before the termination
       * checks), e.g. to record the state at the control rate for diagnostics, empty function: none (default)
       */
      void setControlStepCallback(std::function<void()> callback) { controlStepCallback_ = std::move(callback); }

    private:

      // Sets the gait and the virtual wrench of the action
      void applyAction(const Action& action);

      // New sampled velocity command and its duration in decisions
      void sampleCommand(const UniformDistribution& uniform);

      // Moves the command of the controller towards the sampled one with the maximum accelerations for one controller
      // period, gives it to the controller when it changes
      void smoothCommand();

      // Starts and ends pushes at the current simulator time
      void updatePush(const UniformDistribution& uniform);

      // Observation of the current state with noise
      void updateObservation(const UniformDistribution& uniform);

      // One controller and simulator step (with pushes), adds the reward terms of the measured state, false if
      // terminated
      bool controlStep(const UniformDistribution& uniform);

      // Checks termination of the simulator state, sets the reason
      bool checkTermination();

      void terminate(const std::string& reason);

      // Height of the base above the ground under it
      ocs2::scalar_t getBaseHeight() const;

      // Adds the last step to the statistics of the episode
      void updateEpisodeStatistics();

      const Settings settings_;
      legged_locomotion_controller::LocomotionController controller_;
      std::unique_ptr<Simulator> simulator_;

      size_t controlStepsPerDecision_ = 0;
      size_t settleSteps_ = 0;
      std::function<void()> controlStepCallback_;

      // Initial joint positions of the settings in the joint order of the controller
      ocs2::vector_t initialJointPositions_;

      size_t startPlaceIndex_ = 0;

      ActionNames actionNames_;
      ObservationNames observationNames_;

      // Smoothed command of the controller and the last sampled command
      std::array<ocs2::scalar_t, 3> command_ = {0.0, 0.0, 0.0};
      std::array<ocs2::scalar_t, 3> sampledCommand_ = {0.0, 0.0, 0.0};
      // Decisions left until a new command
      size_t commandDecisions_ = 0;

      // Push: force of the current push (zero between pushes), end of the current push, start of the next one
      // (simulator time) [s]
      legged_locomotion_controller::vector3_t pushForce_ = legged_locomotion_controller::vector3_t::Zero();
      bool pushActive_ = false;
      ocs2::scalar_t pushEndTime_ = 0.0;
      ocs2::scalar_t nextPushTime_ = 0.0;

      Observation observation_;
      // Applied (filtered) action of the last decision
      Action previousAction_;
      bool firstDecision_ = true;
      ocs2::vector_t jointTorques_;

      // Sums of the reward terms of the controller steps of the current decision (terms of the measured state,
      // the others are zero)
      RewardTerms rewardTermSums_{};
      size_t rewardSteps_ = 0;

      // Diverged MPC solutions of the current decision and in a row
      size_t mpcDivergences_ = 0;
      size_t consecutiveMpcDivergences_ = 0;

      ocs2::scalar_t reward_ = 0.0;
      RewardTerms rewardTerms_{};
      bool terminated_ = false;
      std::string terminationReason_;

      // Statistics of the episode, sums of the base velocity errors of its controller steps
      EpisodeStatistics episodeStatistics_;
      ocs2::scalar_t linearVelocityErrorSum_ = 0.0;
      ocs2::scalar_t angularVelocityErrorSum_ = 0.0;
      size_t episodeControlSteps_ = 0;
  };

} // namespace legged_locomotion_rl

#endif
