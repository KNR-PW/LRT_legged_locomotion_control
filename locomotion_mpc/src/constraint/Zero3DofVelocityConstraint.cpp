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

#include <legged_locomotion_mpc/constraint/Zero3DofVelocityConstraint.hpp>
#include <legged_locomotion_mpc/precomputation/LeggedPrecomputation.hpp>

#include <cmath>
#include <stdexcept>

#include <ocs2_robotic_tools/common/SkewSymmetricMatrix.h>

namespace legged_locomotion_mpc
{
  using namespace ocs2;

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  Zero3DofVelocityConstraint::Zero3DofVelocityConstraint(
    const LeggedReferenceManager& referenceManager,
    size_t endEffectorIndex, scalar_t contactSphereRadius): 
      StateInputConstraint(ConstraintOrder::Linear),
      referenceManager_(referenceManager),
      endEffectorIndex_(endEffectorIndex),
      contactSphereRadius_(contactSphereRadius)
  {
    if(!std::isfinite(contactSphereRadius_) || contactSphereRadius_ < 0.0)
    {
      throw std::invalid_argument("[Zero3DofVelocityConstraint]: Contact sphere radius smaller than 0.0 or not finite!");
    }
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  bool Zero3DofVelocityConstraint::isActive(scalar_t time) const
  {
    return referenceManager_.getContactFlags(time)[endEffectorIndex_]; 
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  Zero3DofVelocityConstraint* Zero3DofVelocityConstraint::clone() const
  { 
    return new Zero3DofVelocityConstraint(*this); 
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  size_t Zero3DofVelocityConstraint::getNumConstraints(scalar_t time) const
  { 
    return 3; 
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  vector_t Zero3DofVelocityConstraint::getValue(scalar_t time, 
    const vector_t &state, const vector_t &input,
    const PreComputation &preComp) const
  {
    const auto& leggedPrecomputation = cast<LeggedPrecomputation>(preComp);
    const vector3_t& velocity = leggedPrecomputation.getEndEffectorLinearVelocity(endEffectorIndex_);

    if(contactSphereRadius_ == 0.0)
    {
      return velocity;
    }

    // Velocity of the point touching the terrain: v + r * (n x w)
    const vector3_t& normal = leggedPrecomputation.getSurfaceNormal(endEffectorIndex_);
    const vector3_t& angularVelocity = leggedPrecomputation.getEndEffectorAngularVelocity(endEffectorIndex_);
    return velocity + contactSphereRadius_ * normal.cross(angularVelocity);
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  VectorFunctionLinearApproximation Zero3DofVelocityConstraint::getLinearApproximation(
    scalar_t time,
    const vector_t &state, const vector_t &input,
    const PreComputation &preComp) const
  {
    const auto& leggedPrecomputation = cast<LeggedPrecomputation>(preComp);
    VectorFunctionLinearApproximation constraint =
      leggedPrecomputation.getEndEffectorLinearVelocityDerivatives(endEffectorIndex_);

    if(contactSphereRadius_ == 0.0)
    {
      return constraint;
    }

    // Normal depends only on time: d v_c = d v + r * [n]x * d w
    const vector3_t& normal = leggedPrecomputation.getSurfaceNormal(endEffectorIndex_);
    const auto& angularVelocity =
      leggedPrecomputation.getEndEffectorAngularVelocityDerivatives(endEffectorIndex_);
    const matrix3_t rollingMatrix = contactSphereRadius_ * skewSymmetricMatrix(normal);

    constraint.f.noalias() += rollingMatrix * angularVelocity.f;
    constraint.dfdx.noalias() += rollingMatrix * angularVelocity.dfdx;
    constraint.dfdu.noalias() += rollingMatrix * angularVelocity.dfdu;
    return constraint;
  }
} // namespace legged_locomotion_mpc