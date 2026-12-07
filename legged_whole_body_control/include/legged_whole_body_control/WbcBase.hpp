//
// Created by qiayuan on 2022/7/1.
//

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
 * Modified by: Bartłomiej Krajewski (https://github.com/BartlomiejK2)
 */

#ifndef __LEGGED_WHOLE_BODY_CONTROL_WBC_BASE__
#define __LEGGED_WHOLE_BODY_CONTROL_WBC_BASE__

#include <ocs2_pinocchio_interface/PinocchioInterface.h>

#include <floating_base_model/FloatingBaseModelInfo.hpp>
#include <floating_base_model/FloatingBaseModelPinocchioMapping.hpp>
#include <floating_base_model/JointTransmissions.hpp>

#include <legged_whole_body_control/Task.h>

namespace legged_whole_body_control 
{
  // Decision Variables: x = [\dot u^T, F^T, \tau^T]^T
  class WbcBase 
  {
    public:

      struct BaseTrackingTaskSettings
      {
        vector3_t linearFeedForwardGain;
        vector3_t linearProportionalGain;
        vector3_t linearDerivativeGain;
      
        vector3_t angularFeedForwardGain;
        vector3_t angularProportionalGain;
        vector3_t angularDerivativeGain;
      };
    
      struct EndEffectorsTrackingTaskSettings
      {
        // For 3 DoF end-effectors
        std::vector<vector3_t> linearFeedForwardGain;
        std::vector<vector3_t> linearProportionalGain;
        std::vector<vector3_t> linearDerivativeGain;
      
        // For 6 DoF end-effectors
        std::vector<vector3_t> angularFeedForwardGain;
        std::vector<vector3_t> angularProportionalGain;
        std::vector<vector3_t> angularDerivativeGain;
      };
    
      struct FrictionConeTaskSettings
      {
        ocs2::scalar_t frictionCoefficient = 0.5;
      };

      struct TorqueLimitsTaskSettings
      {
        // Torque limits are the URDF effort limits times this scale, in (0, 1] (required when the
        // torque limits task is used). 1.0: URDF limits
        ocs2::scalar_t torqueLimitScale = 1.0;
      };

      struct TorqueRateLimitsTaskSettings
      {
        // Maximum change of joint torques per second [Nm/s], must be positive. Change since the last
        // solution is maximumTorqueRate * max(1 / desiredFrequency, time since the last solution):
        // one WBC period between solutions, bigger after unsolved problems (previous command kept)
        ocs2::scalar_t maximumTorqueRate = 0.0;

        // Rate of the second try [Nm/s], not smaller than maximumTorqueRate: a problem that is not solved
        // with maximumTorqueRate (e.g. infeasible after a contact switch) is solved again with this rate,
        // and only then without torque rate limits, so the torque jump stays limited
        ocs2::scalar_t relaxedMaximumTorqueRate = 0.0;
      };
    
      struct Settings
      {
        std::string worldLinkName;
        std::string baseLinkName;
      
        std::vector<std::string> endEffectorThreeDofNames;
        std::vector<std::string> endEffectorSixDofNames;

        // Radiuses of spherical 3 DoF end effectors [m] in endEffectorThreeDofNames order (required, 0.0: point
        // contact), end effector frames are in sphere centers. Point touching the ground does not slip (sphere
        // rolls) and contact force acts at this point. 6 DoF contacts do not roll
        std::vector<ocs2::scalar_t> contactSphereRadiuses;

        bool useDynamicsTask = true;
        bool useBaseTrackingTask = true;
        bool useEndEffectorsTrackingTask = true;
        bool useContactForceTrackingTask = true;
        bool useTorqueLimitsTask = true;
        bool useKinematicContactTask = true;
        bool useFrictionConeTask = true;
        bool useTorqueRegularizationTask = false;

        // Hard limit of joint torque changes since the last solution (removes torque jumps,
        // e.g. at contact switches, forces are built up later)
        bool useTorqueRateLimitsTask = false;

        BaseTrackingTaskSettings baseSettings;
        EndEffectorsTrackingTaskSettings endEffectorSettings;
        FrictionConeTaskSettings frictionConeSettings;
        TorqueLimitsTaskSettings torqueLimitsSettings;
        TorqueRateLimitsTaskSettings torqueRateLimitsSettings;

        // Transmissions between joints and actuators (empty: actuators = joints). Torque limits, torque rate
        // limits, torque rate cost and torque regularization are formulated for actuator torques T tau,
        // URDF effort limits of joint i are limits of actuator i
        floating_base_model::JointTransmissionsSettings jointTransmissions;

        ocs2::scalar_t desiredFrequency;
      };

      WbcBase(const ocs2::PinocchioInterface& pinocchioInterface,
        floating_base_model::FloatingBaseModelInfo info,
        Settings settings);

      virtual ~WbcBase() = default;

      // Mappings keep pointers to the owned Pinocchio interfaces, so copies would point to the source object
      WbcBase(const WbcBase&) = delete;
      WbcBase& operator=(const WbcBase&) = delete;

      void updateDesired(ocs2::scalar_t time, const ocs2::vector_t& state, 
        const ocs2::vector_t& input);

      void updateMeasured(ocs2::scalar_t time, const ocs2::vector_t& state, 
        const ocs2::vector_t& input);

      void updateContactFlags(ocs2::scalar_t time, const contact_flags_t& contactFlags);

      // One finite, non-zero normal per end effector (asserted), normals are normalized
      void updateTerrainNormals(ocs2::scalar_t time, const std::vector<vector3_t>& normals);

      // External wrench [force; torque] acting at the base frame origin, expressed in the base frame
      void updateExternalWrench(ocs2::scalar_t time, const vector6_t& externalBaseWrench);

      Eigen::Ref<const vector6_t> getBaseAcceleration() const;

      Eigen::Ref<const ocs2::vector_t> getJointAcceleration() const;

      Eigen::Ref<const ocs2::vector_t> getJointTorque() const;

      Eigen::Ref<const vector3_t> getEndEffectorForce(size_t endEffectorIndex) const;

      Eigen::Ref<const vector6_t> getEndEffectorWrench(size_t endEffectorIndex) const;

      /**
       * Computes the whole body control solution.
       * @param [in] time: current time
       * @return true if a new solution was computed, false if the previous solution is kept
       */
      virtual bool calculate(ocs2::scalar_t time);

      /** Reason of the last failure of calculate(), empty after a solved problem */
      const std::string& getFailureReason() const;

      /**
       * Why the last problem solved by calculate() was solved with relaxed torque rate limits or without them
       * (problem with maximumTorqueRate was not solved), empty when torque rate limits were satisfied or not used
       */
      const std::string& getTorqueRateLimitsRelaxationReason() const;

   protected:

    void calculateMeasured();

    void calculateDesired();

    Task formulateDynamicsTask() const;
    Task formulateTorqueLimitsTask() const;
    Task formulateKinematicContactTask() const;
    Task formulateFrictionConeTask() const;
    Task formulateBaseTrackingTask() const;
    Task formulateEndEffectorsTrackingTask() const;
    Task formulateContactForceTrackingTask() const;
    Task formulateTorqueRegularizationTask() const;

    /**
     * Actuator torques within maximumTorqueRate / desiredFrequency (one WBC period) of the last solution,
     * also when the observation time did not change or some problems were not solved. Empty task (no rows)
     * before the first solution and when the last solution is older than 10 WBC periods (or newer than time)
     */
    Task formulateTorqueRateLimitsTask(ocs2::scalar_t time) const;

    // Torque rate limits with the given maximum torque rate [Nm/s]
    Task formulateTorqueRateLimitsTask(ocs2::scalar_t time, ocs2::scalar_t maximumTorqueRate) const;

    // Change of actuator torques since the last solution: [0 0 T] x = T tau_prev (to be weighted).
    // Empty (no rows) when there is no valid previous solution
    Task formulateTorqueRateTask(ocs2::scalar_t time) const;

    // Last solution can be used for torque rate limits and costs: it exists, time does not go back
    // and it is not older than 10 WBC periods (e.g. after reactivation)
    bool isPreviousSolutionValid(ocs2::scalar_t time) const;

    size_t numberOfDecisionVariables_;
    
    Settings settings_;
    floating_base_model::FloatingBaseModelInfo info_;
    
    floating_base_model::FloatingBaseModelPinocchioMapping mappingMeasured_;
    floating_base_model::FloatingBaseModelPinocchioMapping mappingDesired_;
    ocs2::PinocchioInterface pinocchioInterfaceMeasured_;
    ocs2::PinocchioInterface pinocchioInterfaceDesired_;

    ocs2::scalar_t timeMeasured_;
    ocs2::vector_t stateMeasured_;
    ocs2::vector_t inputMeasured_;

    bool desiredCached_ = false;
    ocs2::scalar_t timeDesired_;
    ocs2::scalar_t previousTimeDesired_;
    ocs2::vector_t stateDesired_;
    ocs2::vector_t inputDesired_;
    ocs2::vector_t previousStateDesired_;
    ocs2::vector_t previousInputDesired_;

    ocs2::scalar_t timeContact_;
    contact_flags_t contactFlags_;

    ocs2::scalar_t timeNormals_;
    std::vector<vector3_t> terrainNormals_;

    ocs2::scalar_t timeExternalWrench_;
    vector6_t externalWrench_;

    size_t baseFrameIndex_;
    // Base frame Jacobian and acceleration bias (\dot J u) in LOCAL_WORLD_ALIGNED frame
    Eigen::Matrix<ocs2::scalar_t, 6, Eigen::Dynamic> baseJacobian_;
    vector6_t baseAccelerationBias_;

    // Contact Jacobians and acceleration biases (\dot J u) in LOCAL_WORLD_ALIGNED frame: point touching
    // the ground for spherical 3 DoF end effectors, end effector frame otherwise
    ocs2::matrix_t stackedJacobians_;
    ocs2::vector_t stackedAccelerationBiases_;

    // Linear Jacobians and acceleration biases of 3 DoF end effector frames (swing tracking)
    ocs2::matrix_t threeDofFrameJacobians_;
    ocs2::vector_t threeDofFrameAccelerationBiases_;

    ocs2::vector_t currentResult_;

    // Time of currentResult_ (set by the solver when a solution is accepted), used by torque rate limits
    bool solutionAvailable_ = false;
    ocs2::scalar_t solutionTime_ = 0.0;

    // Set by the solver when the problem is not solved
    std::string failureReason_;

    // Set by the solver when the problem is solved only without torque rate limits
    std::string torqueRateLimitsRelaxationReason_;

    ocs2::matrix_t jointActuationMatrix_;

    // T: actuator torques from joint torques, tau_a = T tau (identity without transmissions)
    ocs2::matrix_t jointToActuatorTorqueMap_;

    // Depends only on the model, formulated once
    Task torqueLimitsTask_;
  };

  /**
   * Creates WbcBase settings
   * @param [in] filename: file path with wbc base settings.
   * @param [in] fieldName: field where settings are defined
   * @param [in] verbose: verbose flag
   * @return WbcBaseSettings struct
   */
  WbcBase::Settings loadWbcBaseSettings(const std::string& filename,
    const std::string& fieldName = "wbc_base_settings",
    bool verbose = true);
} // namespace legged_whole_body_control
#endif