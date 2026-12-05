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

#ifndef __ZERO_3_DOF_VELOCITY_CONSTRAINT_LEGGED_LOCOMOTION_MPC__
#define __ZERO_3_DOF_VELOCITY_CONSTRAINT_LEGGED_LOCOMOTION_MPC__

#include <ocs2_core/constraint/StateInputConstraint.h>

#include <legged_locomotion_mpc/common/Types.hpp>
#include <legged_locomotion_mpc/reference_manager/LeggedReferenceManager.hpp>

namespace legged_locomotion_mpc
{
  /**
   * Zero velocity of the point of a 3 DoF end effector in contact with the terrain. Spherical end effector
   * (frame in the sphere center) rolls without slipping: the point touching the terrain p - r * n does not
   * move, the frame does. Velocity of this point (a point of the sphere at -r * n from the frame):
   * v_c = v + w x (-r * n) = v + r * (n x w)
   * v, w: linear and angular velocity of the end effector frame in the world frame, n: terrain normal of
   * the reference (depends only on time). Partial derivatives:
   * d v_c / d x = d v / d x + r * [n]x * d w / d x, the same for the input.
   * Radius 0.0: point contact, frame velocity is zero.
   */
  class Zero3DofVelocityConstraint final: public ocs2::StateInputConstraint {
    public:

      /**
       * Constructor
       * @param [in] referenceManager: Legged model ReferenceManager
       * @param [in] endEffectorIndex: The 3 DoF end effector index.
       * @param [in] contactSphereRadius: Radius of the spherical end effector [m] (frame in the sphere
       * center), finite, not negative. 0.0: point contact
       */
      Zero3DofVelocityConstraint(const LeggedReferenceManager& referenceManager,
        size_t endEffectorIndex, ocs2::scalar_t contactSphereRadius);

      ~Zero3DofVelocityConstraint() override = default;

      Zero3DofVelocityConstraint *clone() const override;

      bool isActive(ocs2::scalar_t time) const override;

      size_t getNumConstraints(ocs2::scalar_t time) const override;

      ocs2::vector_t getValue(ocs2::scalar_t time,
        const ocs2::vector_t &state, const ocs2::vector_t &input,
        const ocs2::PreComputation &preComp) const override;

      ocs2::VectorFunctionLinearApproximation getLinearApproximation(ocs2::scalar_t time,
        const ocs2::vector_t &state, const ocs2::vector_t &input,
        const ocs2::PreComputation &preComp) const override;

    private:
      Zero3DofVelocityConstraint(const Zero3DofVelocityConstraint &rhs) = default;

      const LeggedReferenceManager& referenceManager_;
      const size_t endEffectorIndex_;
      const ocs2::scalar_t contactSphereRadius_;
    };

} // namespace legged_locomotion_mpc

#endif