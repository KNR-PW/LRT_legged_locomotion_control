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

#include <legged_locomotion_mpc/constraint/NormalVelocityConstraint.hpp>

#include <legged_locomotion_mpc/precomputation/LeggedPrecomputation.hpp>

#include <cmath>
#include <stdexcept>

namespace legged_locomotion_mpc
{

  using namespace ocs2;
  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  NormalVelocityConstraint::NormalVelocityConstraint(
    const LeggedReferenceManager& referenceManager,
    size_t endEffectorIndex, scalar_t errorGain):
      StateInputConstraint(ConstraintOrder::Linear),
      referenceManager_(referenceManager),
      endEffectorIndex_(endEffectorIndex),
      errorGain_(errorGain)
  {
    if(!std::isfinite(errorGain_) || errorGain_ < 0.0)
    {
      throw std::invalid_argument("[NormalVelocityConstraint]: Error gain smaller than 0.0 or not finite!");
    }
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  NormalVelocityConstraint* NormalVelocityConstraint::clone() const
  { 
    return new NormalVelocityConstraint(*this); 
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  bool NormalVelocityConstraint::isActive(scalar_t time) const
  {
    return !referenceManager_.getContactFlags(time)[endEffectorIndex_]; 
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  size_t NormalVelocityConstraint::getNumConstraints(scalar_t time) const 
  { 
    return 1; 
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  vector_t NormalVelocityConstraint::getValue(scalar_t time, 
    const vector_t &state, const vector_t &input,
    const PreComputation &preComp) const
  {
    const auto& leggedPrecomputation = cast<LeggedPrecomputation>(preComp);

    const vector3_t& surfaceNormal = leggedPrecomputation.getSurfaceNormal(
      endEffectorIndex_);

    const vector3_t& velocity = 
      leggedPrecomputation.getEndEffectorLinearVelocity(endEffectorIndex_);
    
    const vector3_t& referenceVelocity =
      leggedPrecomputation.getReferenceEndEffectorLinearVelocity(endEffectorIndex_);

    scalar_t value = surfaceNormal.dot(velocity - referenceVelocity);

    // Feedback of the position error along the normal
    if(errorGain_ > 0.0)
    {
      const vector3_t& position = leggedPrecomputation.getEndEffectorPosition(endEffectorIndex_);
      const vector3_t& referencePosition =
        leggedPrecomputation.getReferenceEndEffectorPosition(endEffectorIndex_);
      value += errorGain_ * surfaceNormal.dot(position - referencePosition);
    }

    return (vector_t(1) << value).finished();
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  VectorFunctionLinearApproximation NormalVelocityConstraint::getLinearApproximation(
    scalar_t time,
    const vector_t &state, const vector_t &input,
    const PreComputation &preComp) const
  {
    const auto& leggedPrecomputation = cast<LeggedPrecomputation>(preComp);

    const vector3_t& surfaceNormal = leggedPrecomputation.getSurfaceNormal(
      endEffectorIndex_);

    const vector3_t& velocity = 
      leggedPrecomputation.getEndEffectorLinearVelocity(endEffectorIndex_);
    
    const vector3_t& referenceVelocity = 
      leggedPrecomputation.getReferenceEndEffectorLinearVelocity(endEffectorIndex_);

    const auto& velocityDerivatives = 
      leggedPrecomputation.getEndEffectorLinearVelocityDerivatives(endEffectorIndex_);

    VectorFunctionLinearApproximation constraint;

    constraint.f = (vector_t(1) << surfaceNormal.dot(velocity - referenceVelocity)).finished();
    constraint.dfdx = surfaceNormal.transpose() * velocityDerivatives.dfdx;
    constraint.dfdu = surfaceNormal.transpose() * velocityDerivatives.dfdu;

    // Feedback of the position error along the normal (position depends only on the state)
    if(errorGain_ > 0.0)
    {
      const vector3_t& position = leggedPrecomputation.getEndEffectorPosition(endEffectorIndex_);
      const vector3_t& referencePosition =
        leggedPrecomputation.getReferenceEndEffectorPosition(endEffectorIndex_);
      const auto& positionDerivatives =
        leggedPrecomputation.getEndEffectorPositionDerivatives(endEffectorIndex_);

      constraint.f(0) += errorGain_ * surfaceNormal.dot(position - referencePosition);
      constraint.dfdx.noalias() += errorGain_ * surfaceNormal.transpose() * positionDerivatives.dfdx;
    }

    return constraint;
  }
} // namespace legged_locomotion_mpc