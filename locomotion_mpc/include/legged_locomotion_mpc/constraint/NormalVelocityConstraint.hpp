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
 */

#ifndef __NORMAL_VELOCITY_CONSTRAINT_LEGGED_LOCOMOTION_MPC__
#define __NORMAL_VELOCITY_CONSTRAINT_LEGGED_LOCOMOTION_MPC__

#include <ocs2_core/constraint/StateInputConstraint.h>

#include <legged_locomotion_mpc/common/Types.hpp>
#include <legged_locomotion_mpc/reference_manager/LeggedReferenceManager.hpp>

namespace legged_locomotion_mpc
{
    /**
    * Normal to terrain linear velocity constraint of an end effector in swing with feedback of
    * the position error along the normal:
    * nT (v(x, u) - v_ref) + errorGain * nT (p(x) - p_ref) = 0
    * The position error along the normal decays as exp(-errorGain * t). Without feedback
    * (errorGain = 0) the position error is never corrected, e.g. an end effector that lifted off
    * late stays below its swing reference and touches down early.
    */
  class NormalVelocityConstraint final: public ocs2::StateInputConstraint {
    public:

      /**
       * Constructor
       * @param [in] referenceManager: Legged model ReferenceManager.
       * @param [in] endEffectorIndex: The 3 DoF or 6 DoF end effector index.
       * @param [in] errorGain: Gain of the position error feedback [1/s], finite, not negative
       * (0.0: velocity only). 10-90% rise time of the position error correction ~= 2.2 / errorGain
       */
      NormalVelocityConstraint(const LeggedReferenceManager &referenceManager,
        size_t endEffectorIndex, ocs2::scalar_t errorGain);

      ~NormalVelocityConstraint() override = default;

      NormalVelocityConstraint* clone() const override;

      bool isActive(ocs2::scalar_t time) const override;

      size_t getNumConstraints(ocs2::scalar_t time) const override;

      ocs2::vector_t getValue(ocs2::scalar_t time, const ocs2::vector_t &state,
        const ocs2::vector_t &input, const ocs2::PreComputation &preComp) const override;

      ocs2::VectorFunctionLinearApproximation getLinearApproximation(ocs2::scalar_t time,
        const ocs2::vector_t &state, const ocs2::vector_t &input,
        const ocs2::PreComputation &preComp) const override;

    private:
      NormalVelocityConstraint(const NormalVelocityConstraint &rhs) = default;

      const LeggedReferenceManager& referenceManager_;
      const size_t endEffectorIndex_;
      const ocs2::scalar_t errorGain_;
    };

} // namespace legged_locomotion_mpc

#endif