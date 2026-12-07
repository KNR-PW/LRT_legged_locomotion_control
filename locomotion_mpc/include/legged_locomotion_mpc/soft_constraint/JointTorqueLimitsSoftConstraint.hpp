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
 * Based on: rgrandia (https://github.com/leggedrobotics/ocs2)
 */


#ifndef __TORQUE_LIMITS_SOFT_CONSTRAINT_LEGGED_LOCOMOTION_MPC__
#define __TORQUE_LIMITS_SOFT_CONSTRAINT_LEGGED_LOCOMOTION_MPC__


#include <ocs2_core/cost/StateInputCost.h>
#include <ocs2_core/penalties/Penalties.h>

#include <floating_base_model/FloatingBaseModelInfo.hpp>

#include <legged_locomotion_mpc/common/Types.hpp>
#include <legged_locomotion_mpc/torque_approx/PinocchioTorqueApproximationCppAd.hpp>


namespace legged_locomotion_mpc
{
  /**
   * Soft limits of actuator torques: -scale tau_max <= T tau <= scale tau_max, tau: approximated joint torques,
   * T: joint to actuator torque map of the transmissions (identity without transmissions)
   */
  class JointTorqueLimitsSoftConstraint final: public ocs2::StateInputCost
  {
    public:
      EIGEN_MAKE_ALIGNED_OPERATOR_NEW

      struct Settings
      {
        ocs2::RelaxedBarrierPenalty::Config barrierSettings;

        /**
         * Torque limits of the MPC are the URDF effort limits times this scale, in (0, 1] (required).
         * Scale below 1.0 leaves a margin for the whole body controller (dynamics of the legs, not in the
         * static torque approximation of the MPC). 1.0: URDF limits
         */
        ocs2::scalar_t torqueLimitScale = 1.0;
      };
    
      /**
       * @param [in] info: floating base model info
       * @param [in] nominalTorques: nominal joint torques (offset of the cost)
       * @param [in] torqueLimits: actuator torque limits (URDF effort limits, actuator i has the index of joint i)
       * @param [in] jointToActuatorTorqueMap: tau_a = T tau_j (JointTransmissions::getJointToActuatorEffortMap())
       * @param [in] settings: settings
       */
      JointTorqueLimitsSoftConstraint(floating_base_model::FloatingBaseModelInfo info,
        ocs2::vector_t nominalTorques, ocs2::vector_t torqueLimits,
        ocs2::matrix_t jointToActuatorTorqueMap, Settings settings);

      ~JointTorqueLimitsSoftConstraint() override = default;

      JointTorqueLimitsSoftConstraint* clone() const override;

      /** Get cost term value */
      ocs2::scalar_t getValue(ocs2::scalar_t time, const ocs2::vector_t& state,
        const ocs2::vector_t& input, const ocs2::TargetTrajectories& targetTrajectories,
        const ocs2::PreComputation& preComp) const override;
        
      /** Get cost term quadratic approximation */
      ocs2::ScalarFunctionQuadraticApproximation getQuadraticApproximation(
        ocs2::scalar_t time, const ocs2::vector_t& state, const ocs2::vector_t& input,
        const ocs2::TargetTrajectories& targetTrajectories,
        const ocs2::PreComputation& preComp) const override;

    private:

      JointTorqueLimitsSoftConstraint(const JointTorqueLimitsSoftConstraint &rhs);

      const floating_base_model::FloatingBaseModelInfo info_;
        
      std::unique_ptr<ocs2::RelaxedBarrierPenalty> torqueRelaxedBarrierPenaltyPtr_;

      const ocs2::vector_t torqueLimits_;

      const ocs2::matrix_t jointToActuatorTorqueMap_;
      
      ocs2::scalar_t nominalTorqueOffset_;
    };

    /**
     * Creates JointTorqueLimitsSoftConstraint settings 
     * @param [in] filename: file path with model settings.
     * @param [in] fieldName: field where settings are defined
     * @param [in] verbose: verbose flag
     * @return JointTorqueLimitsSoftConstraint::Settings struct
     */
    JointTorqueLimitsSoftConstraint::Settings loadJointTorqueLimitsSoftConstraintSettings(
      const std::string& filename,
      const std::string& fieldName = "joint_torque_limits_soft_constraint_settings",
      bool verbose = true);
} // namespace legged_locomotion_mpc

#endif