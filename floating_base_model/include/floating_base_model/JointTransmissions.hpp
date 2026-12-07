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

#ifndef __FLOATING_BASE_MODEL_JOINT_TRANSMISSIONS__
#define __FLOATING_BASE_MODEL_JOINT_TRANSMISSIONS__

#include <string>
#include <vector>

#include <pinocchio/fwd.hpp>
#include <pinocchio/multibody.hpp>

#include <ocs2_core/Types.h>

namespace floating_base_model
{
  /**
   * Simple transmission (ros2_control transmission_interface::SimpleTransmission), reduction n:
   * tau_j = n tau_a, dq_j = dq_a / n.
   */
  struct SimpleTransmissionSettings
  {
    std::string joint;
    ocs2::scalar_t reduction = 1.0;
  };

  /**
   * Transmission of two joints driven by two actuators (ros2_control DifferentialTransmission or
   * FourBarLinkageTransmission). First actuator has the index of the first joint, second actuator the index of
   * the second joint.
   */
  struct TwoJointTransmissionSettings
  {
    std::string firstJoint;
    std::string secondJoint;
    ocs2::scalar_t firstJointReduction = 1.0;     // n_j1
    ocs2::scalar_t secondJointReduction = 1.0;    // n_j2
    ocs2::scalar_t firstActuatorReduction = 1.0;  // n_a1
    ocs2::scalar_t secondActuatorReduction = 1.0; // n_a2
  };

  /**
   * Transmissions between joints and actuators. Joints without a transmission are driven directly (actuator = joint).
   * Reductions must be finite and not zero (sign is the direction).
   *
   * Differential: tau_j1 = n_j1 (n_a1 tau_a1 + n_a2 tau_a2), tau_j2 = n_j2 (n_a1 tau_a1 - n_a2 tau_a2)
   * Four bar linkage: tau_j1 = n_j1 n_a1 tau_a1 + n_a2 tau_a2, tau_j2 = n_j2 n_a2 tau_a2
   * Velocities follow from the conservation of energy: tau_a^T dq_a = tau_j^T dq_j.
   */
  struct JointTransmissionsSettings
  {
    std::vector<SimpleTransmissionSettings> simpleTransmissions;
    std::vector<TwoJointTransmissionSettings> differentialTransmissions;
    std::vector<TwoJointTransmissionSettings> fourBarLinkages;
  };

  /**
   * Linear maps from joint space to actuator space (offsets of positions are not used). Actuators are taken at
   * the outputs of their gearboxes (n_a tau_a, dq_a / n_a), so their limits are the joint side (URDF) limits and
   * reductions of actuators (n_a, reduction of simple transmissions) do not change the maps:
   * tau_out = T tau_j (efforts), dq_out = T^-T dq_j (velocities, conservation of energy).
   * Actuator i has the index of joint i (first actuator of a two joint transmission: first joint).
   * Without transmissions and for simple transmissions both maps are identities.
   * Four bar linkage: tau_out1 = (tau_j1 - tau_j2 / n_j2) / n_j1, tau_out2 = tau_j2 / n_j2,
   * dq_out1 = n_j1 dq_j1, dq_out2 = dq_j1 + n_j2 dq_j2.
   */
  class JointTransmissions
  {
    public:

      /**
       * @param [in] jointNames: names of actuated joints in the order of the model
       * @param [in] settings: transmissions, every joint in at most one transmission
       */
      JointTransmissions(const std::vector<std::string>& jointNames, const JointTransmissionsSettings& settings);

      /** T: efforts at actuator gearbox outputs from joint efforts, tau_out = T tau_j */
      const ocs2::matrix_t& getJointToActuatorEffortMap() const;

      /** T^-T: velocities at actuator gearbox outputs from joint velocities, dq_out = T^-T dq_j */
      const ocs2::matrix_t& getJointToActuatorVelocityMap() const;

    private:

      ocs2::matrix_t jointToActuatorEffortMap_;
      ocs2::matrix_t jointToActuatorVelocityMap_;
  };

  /**
   * Names of actuated joints in the model order (universe and the floating base joint are skipped),
   * every actuated joint must have one degree of freedom.
   * @param [in] model: pinocchio model with a floating base joint
   */
  std::vector<std::string> getActuatedJointNames(const pinocchio::Model& model);

  /**
   * Loads transmissions (required field with required lists simpleTransmissions, differentialTransmissions and
   * fourBarLinkages, lists can be empty)
   * @param [in] filename: file path with transmissions
   * @param [in] fieldName: field where transmissions are defined
   * @param [in] verbose: verbose flag
   * @return JointTransmissionsSettings struct
   */
  JointTransmissionsSettings loadJointTransmissionsSettings(const std::string& filename,
    const std::string& fieldName = "joint_transmissions", bool verbose = true);
} // namespace floating_base_model

#endif
