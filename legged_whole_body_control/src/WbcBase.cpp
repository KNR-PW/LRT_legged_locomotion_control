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

#include <pinocchio/fwd.hpp>  // forward declarations must be included first.

#include <legged_whole_body_control/WbcBase.hpp>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <utility>
#include <unordered_set>

#include <boost/property_tree/info_parser.hpp>
#include <boost/property_tree/ptree.hpp>

#include <pinocchio/algorithm/crba.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/rnea.hpp>

#include <ocs2_core/misc/LoadData.h>
#include <ocs2_robotic_tools/common/RotationTransforms.h>
#include <ocs2_robotic_tools/common/SkewSymmetricMatrix.h>

#include <floating_base_model/AccessHelperFunctions.hpp>
#include <floating_base_model/ModelHelperFunctions.hpp>

namespace legged_whole_body_control  
{
  using namespace ocs2;
  using namespace floating_base_model;

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  WbcBase::WbcBase(const PinocchioInterface& pinocchioInterface, 
    FloatingBaseModelInfo info, WbcBase::Settings settings):
      settings_(std::move(settings)), info_(std::move(info)),
      mappingMeasured_(info_),
      mappingDesired_(info_),
      pinocchioInterfaceMeasured_(pinocchioInterface), 
      pinocchioInterfaceDesired_(pinocchioInterface)
  {
    numberOfDecisionVariables_ = info_.generalizedCoordinatesNum;
    numberOfDecisionVariables_ += 3 * info_.numThreeDofContacts + 6 * info_.numSixDofContacts;
    numberOfDecisionVariables_ += info_.actuatedDofNum;

    timeMeasured_ = 0.0;
    stateMeasured_ = vector_t::Zero(info_.stateDim);
    inputMeasured_ = vector_t::Zero(info_.inputDim);

    timeDesired_ = 0.0;
    previousTimeDesired_ = 0.0;
    stateDesired_ = vector_t::Zero(info_.stateDim);
    inputDesired_ = vector_t::Zero(info_.inputDim);
    previousStateDesired_ = vector_t::Zero(info_.stateDim);
    previousInputDesired_ = vector_t::Zero(info_.inputDim);

    timeContact_ = 0.0;
    timeNormals_ = 0.0;
    timeExternalWrench_ = 0.0;
    externalWrench_.setZero();

    baseJacobian_ = Eigen::Matrix<scalar_t, 6, Eigen::Dynamic>::Zero(6, info_.generalizedCoordinatesNum);
    baseAccelerationBias_.setZero();

    stackedJacobians_ = matrix_t::Zero(3 * info_.numThreeDofContacts + 6 * info_.numSixDofContacts,
      info_.generalizedCoordinatesNum);
    stackedAccelerationBiases_ = vector_t::Zero(3 * info_.numThreeDofContacts + 6 * info_.numSixDofContacts);

    threeDofFrameJacobians_ = matrix_t::Zero(3 * info_.numThreeDofContacts, info_.generalizedCoordinatesNum);
    threeDofFrameAccelerationBiases_ = vector_t::Zero(3 * info_.numThreeDofContacts);

    currentResult_ = vector_t::Zero(numberOfDecisionVariables_);

    // S^T: maps joint torques to generalized forces (nv x nj)
    jointActuationMatrix_ = matrix_t::Zero(info_.generalizedCoordinatesNum,
      info_.actuatedDofNum);
    jointActuationMatrix_.block(6, 0, info_.actuatedDofNum, info_.actuatedDofNum).setIdentity();

    const auto& model = pinocchioInterfaceMeasured_.getModel();

    jointToActuatorTorqueMap_ = JointTransmissions(getActuatedJointNames(model),
      settings_.jointTransmissions).getJointToActuatorEffortMap();
    if(static_cast<size_t>(jointToActuatorTorqueMap_.rows()) != info_.actuatedDofNum)
    {
      throw std::invalid_argument("[WbcBase]: Number of actuated joints of the model and model info differ!");
    }
    if(!model.existFrame(settings_.baseLinkName))
    {
      throw std::invalid_argument("[WbcBase]: Base link " + settings_.baseLinkName + " not found in the model!");
    }
    baseFrameIndex_ = model.getFrameId(settings_.baseLinkName);

    // End effectors from settings must be the same (and in the same order) as in the model info,
    // because gains are indexed with model info end effector indices
    const size_t numberOfEndEffectors = info_.numThreeDofContacts + info_.numSixDofContacts;
    if(numberOfEndEffectors > MAX_LEG_NUMBER)
    {
      throw std::invalid_argument("[WbcBase]: More end effectors than supported contact flags ("
        + std::to_string(MAX_LEG_NUMBER) + ")!");
    }

    if(settings_.endEffectorThreeDofNames.size() != info_.numThreeDofContacts
      || settings_.endEffectorSixDofNames.size() != info_.numSixDofContacts
      || info_.endEffectorFrameIndices.size() < numberOfEndEffectors)
    {
      throw std::invalid_argument("[WbcBase]: Number of end effectors different than in the model info!");
    }

    for(size_t i = 0; i < numberOfEndEffectors; ++i)
    {
      const std::string& name = (i < info_.numThreeDofContacts) ? settings_.endEffectorThreeDofNames[i] :
        settings_.endEffectorSixDofNames[i - info_.numThreeDofContacts];
      if(!model.existFrame(name)
        || model.getFrameId(name) != static_cast<size_t>(info_.endEffectorFrameIndices[i]))
      {
        throw std::invalid_argument("[WbcBase]: End effector " + name + " is not end effector "
          + std::to_string(i) + " of the model info!");
      }
    }

    // One radius for each 3 DoF end effector, 0.0 for point contacts
    const auto& radiuses = settings_.contactSphereRadiuses;
    if(radiuses.size() != info_.numThreeDofContacts || std::any_of(radiuses.cbegin(), radiuses.cend(),
      [](scalar_t radius) { return !std::isfinite(radius) || radius < 0.0; }))
    {
      throw std::invalid_argument("[WbcBase]: Contact sphere radiuses must have one finite, not negative "
        "radius for each 3 DoF end effector!");
    }

    if(settings_.useEndEffectorsTrackingTask)
    {
      const auto& gains = settings_.endEffectorSettings;
      if(gains.linearFeedForwardGain.size() != numberOfEndEffectors
        || gains.linearProportionalGain.size() != numberOfEndEffectors
        || gains.linearDerivativeGain.size() != numberOfEndEffectors
        || gains.angularFeedForwardGain.size() != info_.numSixDofContacts
        || gains.angularProportionalGain.size() != info_.numSixDofContacts
        || gains.angularDerivativeGain.size() != info_.numSixDofContacts)
      {
        throw std::invalid_argument("[WbcBase]: Number of end effector gains different than number of end effectors!");
      }
    }

    if(settings_.useTorqueLimitsTask)
    {
      const scalar_t scale = settings_.torqueLimitsSettings.torqueLimitScale;
      if(!std::isfinite(scale) || !(scale > 0.0) || scale > 1.0)
      {
        throw std::invalid_argument("[WbcBase]: Torque limit scale not in (0, 1]!");
      }
    }

    if(settings_.useTorqueRateLimitsTask)
    {
      const scalar_t rate = settings_.torqueRateLimitsSettings.maximumTorqueRate;
      if(!std::isfinite(rate) || !(rate > 0.0))
      {
        throw std::invalid_argument("[WbcBase]: Maximum torque rate must be finite and positive!");
      }
      const scalar_t relaxedRate = settings_.torqueRateLimitsSettings.relaxedMaximumTorqueRate;
      if(!std::isfinite(relaxedRate) || relaxedRate < rate)
      {
        throw std::invalid_argument("[WbcBase]: Relaxed maximum torque rate must be finite and not smaller "
          "than maximum torque rate!");
      }
    }

    const auto& search = settings_.contactSearchSettings;
    if(!std::isfinite(search.velocity) || search.velocity < 0.0 || !std::isfinite(search.maximumDepth)
      || search.maximumDepth < 0.0)
    {
      throw std::invalid_argument("[WbcBase]: Contact search velocity and maximum depth must be finite and not "
        "negative!");
    }

    // Actuated joints supporting every end effector frame: joints of the model after the 6 base velocities
    endEffectorJointIndices_.resize(numberOfEndEffectors);
    for(size_t i = 0; i < numberOfEndEffectors; ++i)
    {
      const pinocchio::JointIndex parentJoint = model.frames[info_.endEffectorFrameIndices[i]].parentJoint;
      for(const pinocchio::JointIndex joint: model.supports[parentJoint])
      {
        if(joint == 0) continue;
        for(int k = 0; k < model.joints[joint].nv(); ++k)
        {
          const int velocityIndex = model.joints[joint].idx_v() + k;
          if(velocityIndex >= 6)
          {
            endEffectorJointIndices_[i].push_back(static_cast<size_t>(velocityIndex - 6));
          }
        }
      }
    }
    searchDurations_.assign(numberOfEndEffectors, 0.0);

    torqueLimitsTask_ = formulateTorqueLimitsTask();

    mappingMeasured_.setPinocchioInterface(pinocchioInterfaceMeasured_);
    mappingDesired_.setPinocchioInterface(pinocchioInterfaceDesired_);
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  void WbcBase::updateDesired(scalar_t time, const vector_t& state, 
    const vector_t& input)
  {
    assert(state.size() == info_.stateDim);
    assert(input.size() == info_.inputDim);

    if(desiredCached_)
    {
      previousTimeDesired_ = timeDesired_;
      timeDesired_ = time;

      // Swap reuses the old previous buffers, so assignment does not allocate
      previousStateDesired_.swap(stateDesired_);
      stateDesired_ = state;

      previousInputDesired_.swap(inputDesired_);
      inputDesired_ = input;
    }
    else
    {
      desiredCached_ = true;

      timeDesired_ = time;
      previousTimeDesired_ = time;

      stateDesired_ = state;
      previousStateDesired_ = state;

      inputDesired_ = input;
      previousInputDesired_ = input;
    }
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  void WbcBase::updateMeasured(scalar_t time, const vector_t& state, 
    const vector_t& input)
  {
    assert(state.size() == info_.stateDim);
    assert(input.size() == info_.inputDim);

    timeMeasured_ = time;
    stateMeasured_ = state;
    inputMeasured_ = input;
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  void WbcBase::updateContactFlags(scalar_t time, 
    const contact_flags_t& contactFlags)
  {
    // Only the first numThreeDofContacts + numSixDofContacts flags may be set
    assert((contactFlags >> (info_.numThreeDofContacts + info_.numSixDofContacts)).none());

    timeContact_ = time;
    contactFlags_ = contactFlags;
    plannedContactFlags_ = contactFlags;
    searchFlags_.reset();
    std::fill(searchDurations_.begin(), searchDurations_.end(), 0.0);
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  void WbcBase::updateContactFlags(scalar_t time, const contact_flags_t& contactFlags,
    const contact_flags_t& plannedContactFlags, const contact_flags_t& searchFlags,
    const std::vector<scalar_t>& searchDurations)
  {
    const size_t numberOfEndEffectors = info_.numThreeDofContacts + info_.numSixDofContacts;
    assert((plannedContactFlags >> numberOfEndEffectors).none());
    // End effectors in contact do not search for the ground
    assert((searchFlags & contactFlags).none());
    assert(searchDurations.size() == numberOfEndEffectors);
    assert(std::all_of(searchDurations.cbegin(), searchDurations.cend(), [](scalar_t duration) {
      return std::isfinite(duration) && duration >= 0.0;
    }));

    updateContactFlags(time, contactFlags);
    plannedContactFlags_ = plannedContactFlags;
    searchFlags_ = searchFlags;
    std::copy(searchDurations.cbegin(), searchDurations.cbegin() + numberOfEndEffectors, searchDurations_.begin());
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  void WbcBase::updateTerrainNormals(ocs2::scalar_t time, 
    const std::vector<vector3_t>& normals)
  {
    assert(normals.size() == (info_.numThreeDofContacts + info_.numSixDofContacts));
    // Normals must be finite and non-zero
    assert(std::all_of(normals.cbegin(), normals.cend(), [](const vector3_t& normal) {
      return normal.allFinite() && normal.norm() > 1e-6;
    }));

    timeNormals_ = time;
    terrainNormals_.resize(normals.size());
    for(size_t i = 0; i < normals.size(); ++i)
    {
      terrainNormals_[i] = normals[i].normalized();
    }
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  void WbcBase::updateExternalWrench(ocs2::scalar_t time, 
    const vector6_t& externalBaseWrench)
  {
    timeExternalWrench_ = time;
    externalWrench_ = externalBaseWrench;
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  Eigen::Ref<const vector6_t> WbcBase::getBaseAcceleration() const
  {
    return currentResult_.head<6>();
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  Eigen::Ref<const vector_t> WbcBase::getJointAcceleration() const
  {
    return currentResult_.block(6, 0, info_.actuatedDofNum, 1);
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  Eigen::Ref<const vector_t> WbcBase::getJointTorque() const
  {
    return currentResult_.tail(info_.actuatedDofNum);
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  Eigen::Ref<const vector3_t> WbcBase::getEndEffectorForce(size_t endEffectorIndex) const
  {
    assert(endEffectorIndex < info_.numThreeDofContacts);
    size_t contactStartIndex = info_.generalizedCoordinatesNum + 3 * endEffectorIndex;
    return currentResult_.block<3, 1>(contactStartIndex, 0);
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  vector3_t WbcBase::getDesiredEndEffectorPosition(size_t endEffectorIndex) const
  {
    assert(endEffectorIndex < info_.numThreeDofContacts + info_.numSixDofContacts);
    const size_t frameId = info_.endEffectorFrameIndices[endEffectorIndex];
    return pinocchioInterfaceDesired_.getData().oMf[frameId].translation();
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  const std::vector<std::vector<size_t>>& WbcBase::getEndEffectorJointIndices() const
  {
    return endEffectorJointIndices_;
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  void WbcBase::getJointCommand(Eigen::Ref<const vector_t> plannedPositions,
    Eigen::Ref<const vector_t> plannedVelocities, scalar_t duration, Eigen::Ref<vector_t> positions,
    Eigen::Ref<vector_t> velocities) const
  {
    assert(static_cast<size_t>(plannedPositions.size()) == info_.actuatedDofNum);
    assert(static_cast<size_t>(plannedVelocities.size()) == info_.actuatedDofNum);
    assert(static_cast<size_t>(positions.size()) == info_.actuatedDofNum);
    assert(static_cast<size_t>(velocities.size()) == info_.actuatedDofNum);

    positions = plannedPositions;
    velocities = plannedVelocities;

    // Contact flags of the WBC differ from the plan or the end effector searches for the ground
    const contact_flags_t measuredJoints = (contactFlags_ ^ plannedContactFlags_) | searchFlags_;
    if(measuredJoints.none()) return;

    const auto measuredPositions = access_helper_functions::getJointPositions(stateMeasured_, info_);
    const auto measuredVelocities = access_helper_functions::getJointVelocities(inputMeasured_, info_);
    const auto accelerations = getJointAcceleration();
    for(size_t i = 0; i < endEffectorJointIndices_.size(); ++i)
    {
      if(!measuredJoints[i]) continue;
      for(const size_t joint: endEffectorJointIndices_[i])
      {
        velocities(joint) = measuredVelocities(joint) + accelerations(joint) * duration;
        positions(joint) = measuredPositions(joint) + velocities(joint) * duration;
      }
    }
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  const std::string& WbcBase::getFailureReason() const
  {
    return failureReason_;
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  const std::string& WbcBase::getTorqueRateLimitsRelaxationReason() const
  {
    return torqueRateLimitsRelaxationReason_;
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  Eigen::Ref<const vector6_t> WbcBase::getEndEffectorWrench(size_t endEffectorIndex) const
  {
    assert(endEffectorIndex >= info_.numThreeDofContacts);
    assert(endEffectorIndex < info_.numThreeDofContacts + info_.numSixDofContacts);
    size_t contactStartIndex = info_.generalizedCoordinatesNum + 3 * info_.numThreeDofContacts + 6 * (endEffectorIndex - info_.numThreeDofContacts);
    return currentResult_.block<6, 1>(contactStartIndex, 0);
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  bool WbcBase::calculate(scalar_t /* time */)
  {
    calculateMeasured();
    calculateDesired();
    return true;
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  void WbcBase::calculateMeasured() 
  {
    const vector_t generalizedPositions = mappingMeasured_.getPinocchioJointPosition(stateMeasured_);
    const vector_t generalizedVelocities = mappingMeasured_.getPinocchioJointVelocity(stateMeasured_, 
      inputMeasured_);

    const auto& model = pinocchioInterfaceMeasured_.getModel();
    auto& data = pinocchioInterfaceMeasured_.getData();

    // Forward kinematics with zero generalized acceleration: the classical frame acceleration
    // is then equal to the acceleration bias \dot J u. getFrameJacobianTimeVariation is not used,
    // because it is not exact for composite (translation + spherical ZYX) base joints.
    pinocchio::forwardKinematics(model, data, generalizedPositions, generalizedVelocities,
      vector_t::Zero(info_.generalizedCoordinatesNum));
    pinocchio::updateFramePlacements(model, data);
    pinocchio::computeJointJacobians(model, data);

    const pinocchio::ReferenceFrame rf = pinocchio::LOCAL_WORLD_ALIGNED;

    baseJacobian_.setZero();
    pinocchio::getFrameJacobian(model, data, baseFrameIndex_, rf, baseJacobian_);
    baseAccelerationBias_ = pinocchio::getFrameClassicalAcceleration(model, data,
      baseFrameIndex_, rf).toVector();

    Eigen::Matrix<scalar_t, 6, Eigen::Dynamic> jac(6, info_.generalizedCoordinatesNum);

    for (size_t i = 0; i < info_.numThreeDofContacts; ++i)
    {
      const size_t frameId = info_.endEffectorFrameIndices[i];
      jac.setZero();
      pinocchio::getFrameJacobian(model, data, frameId, rf, jac);
      const pinocchio::Motion accelerationBias = pinocchio::getFrameClassicalAcceleration(model,
        data, frameId, rf);

      threeDofFrameJacobians_.middleRows<3>(3 * i) = jac.template topRows<3>();
      threeDofFrameAccelerationBiases_.segment<3>(3 * i) = accelerationBias.linear();

      stackedJacobians_.middleRows<3>(3 * i) = jac.template topRows<3>();
      stackedAccelerationBiases_.segment<3>(3 * i) = accelerationBias.linear();

      // Rolling sphere: velocity of the point touching the ground (radius below the center along the terrain
      // normal) v_c + r * n x omega is zero and contact force acts at this point. This point moves on the sphere
      // and stays at -r * n from the center, so derivative of the constraint is a_c + r * n x alpha
      // (no centripetal term, unlike for a point fixed to the end effector)
      const scalar_t radius = settings_.contactSphereRadiuses[i];
      if(radius > 0.0)
      {
        const vector3_t normal = terrainNormals_.empty() ? vector3_t::UnitZ() : terrainNormals_[i];
        const matrix3_t normalSkew = radius * skewSymmetricMatrix(normal);
        stackedJacobians_.middleRows<3>(3 * i).noalias() += normalSkew * jac.template bottomRows<3>();
        stackedAccelerationBiases_.segment<3>(3 * i).noalias() += normalSkew * accelerationBias.angular();
      }
    }

    for (size_t i = info_.numThreeDofContacts;
      i < (info_.numThreeDofContacts + info_.numSixDofContacts); ++i)
    {
      const size_t frameId = info_.endEffectorFrameIndices[i];
      const size_t startIndex = 3 * info_.numThreeDofContacts + 6 * (i - info_.numThreeDofContacts);
      jac.setZero();
      pinocchio::getFrameJacobian(model, data, frameId, rf, jac);
      stackedJacobians_.block(startIndex, 0, 6, info_.generalizedCoordinatesNum) = jac;
      stackedAccelerationBiases_.segment<6>(startIndex) = pinocchio::getFrameClassicalAcceleration(model,
        data, frameId, rf).toVector();
    }

    pinocchio::crba(model, data, generalizedPositions);
    data.M.triangularView<Eigen::StrictlyLower>() = data.M.transpose().triangularView<Eigen::StrictlyLower>();
    pinocchio::nonLinearEffects(model, data, generalizedPositions, generalizedVelocities);
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  void WbcBase::calculateDesired() 
  {
    const auto& model = pinocchioInterfaceDesired_.getModel();
    auto& data = pinocchioInterfaceDesired_.getData();

    const vector_t generalizedPosition = mappingDesired_.getPinocchioJointPosition(stateDesired_);
    const vector_t currentVelocities = mappingDesired_.getPinocchioJointVelocity(stateDesired_, inputDesired_);
    const vector_t previousVelocities = mappingDesired_.getPinocchioJointVelocity(
      previousStateDesired_, previousInputDesired_);

    // Finite difference is undefined for the first sample (or repeated time stamps)
    constexpr scalar_t minimalTimeStep = 1e-6;
    const scalar_t timeStep = timeDesired_ - previousTimeDesired_;
    const vector_t generalizedAcceleration = (timeStep > minimalTimeStep) ?
      vector_t((currentVelocities - previousVelocities) / timeStep) :
      vector_t::Zero(info_.generalizedCoordinatesNum);

    // Desired Jacobians are not used, only frame placements, velocities and accelerations
    pinocchio::forwardKinematics(model, data, generalizedPosition, currentVelocities,
      generalizedAcceleration);
    pinocchio::updateFramePlacements(model, data);
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  Task WbcBase::formulateDynamicsTask() const
  {
    auto& data = pinocchioInterfaceMeasured_.getData();

    matrix_t a = (matrix_t(info_.generalizedCoordinatesNum, numberOfDecisionVariables_) 
      << data.M, -stackedJacobians_.transpose(), -jointActuationMatrix_).finished();
    vector_t b = -data.nle;

    // External wrench is expressed in the base frame: rotated to LOCAL_WORLD_ALIGNED frame
    // and mapped to generalized forces with the base Jacobian (J_B^T w)
    const matrix3_t& baseRotation = data.oMf[baseFrameIndex_].rotation();
    vector6_t externalWrenchWorldAligned;
    externalWrenchWorldAligned << baseRotation * externalWrench_.head<3>(),
      baseRotation * externalWrench_.tail<3>();
    b.noalias() += baseJacobian_.transpose() * externalWrenchWorldAligned;

    return Task(std::move(a), std::move(b), matrix_t(), vector_t());
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  Task WbcBase::formulateTorqueLimitsTask() const
  {
    // Limits of actuator torques T tau
    const matrix_t& T = jointToActuatorTorqueMap_;

    matrix_t d(2 * info_.actuatedDofNum, numberOfDecisionVariables_);
    d.setZero();
    const size_t startIndex = info_.generalizedCoordinatesNum + 3 * info_.numThreeDofContacts + 6 * info_.numSixDofContacts;
    d.block(0, startIndex, info_.actuatedDofNum, info_.actuatedDofNum) = T;
    d.block(info_.actuatedDofNum, startIndex, info_.actuatedDofNum, 
      info_.actuatedDofNum) = -T;

    const auto& model = pinocchioInterfaceDesired_.getModel();
#if PINOCCHIO_VERSION_AT_LEAST(4, 0, 0)
    const vector_t jointMaxTorque = model.upperEffortLimit.segment(6, info_.actuatedDofNum);
    const vector_t jointMinTorque = model.lowerEffortLimit.segment(6, info_.actuatedDofNum);
#else
    const vector_t jointMaxTorque = model.effortLimit.segment(6, info_.actuatedDofNum);
    const vector_t jointMinTorque = -jointMaxTorque;
#endif

    // T tau <= scale * tau_max, -T tau <= -scale * tau_min (actuator limits)
    const scalar_t scale = settings_.torqueLimitsSettings.torqueLimitScale;
    vector_t f(2 * info_.actuatedDofNum);
    f << scale * jointMaxTorque, -scale * jointMinTorque;
    
    return Task(matrix_t(), vector_t(), std::move(d), std::move(f));
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  Task WbcBase::formulateKinematicContactTask() const
  {
    const size_t numberOf6DofContacts = (contactFlags_ >> info_.numThreeDofContacts).count();
    const size_t numberOf3DofContacts = contactFlags_.count() - numberOf6DofContacts;

    matrix_t a = matrix_t::Zero(3 * numberOf3DofContacts + 6 * numberOf6DofContacts,
      numberOfDecisionVariables_);
    vector_t b(a.rows());

    size_t j = 0;
    for (size_t i = 0; i < info_.numThreeDofContacts; i++)
    {
      if(contactFlags_[i])
      {
        a.block(3 * j, 0, 3, info_.generalizedCoordinatesNum) = stackedJacobians_.block(3 * i, 0, 3, info_.generalizedCoordinatesNum);
        b.segment<3>(3 * j) = -stackedAccelerationBiases_.segment<3>(3 * i);
        j++;
      }
    }
    
    j *= 3;
    size_t k = 0;
    for (size_t i = info_.numThreeDofContacts; 
      i < info_.numThreeDofContacts + info_.numSixDofContacts; i++) 
    {
      if(contactFlags_[i]) 
      {
        const size_t startIndex = 6 * i - 3 * info_.numThreeDofContacts;
        a.block(6 * k + j, 0, 6, info_.generalizedCoordinatesNum) = stackedJacobians_.block(startIndex, 0, 6, info_.generalizedCoordinatesNum);
        b.segment<6>(6 * k + j) = -stackedAccelerationBiases_.segment<6>(startIndex);
        k++;
      }
    }

    return Task(std::move(a), std::move(b), matrix_t(), vector_t());
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  Task WbcBase::formulateFrictionConeTask() const
  {
    // No contact == zero force/wrench
    const size_t numberOf6DofContacts = (contactFlags_ >> info_.numThreeDofContacts).count();
    const size_t numberOf3DofContacts = contactFlags_.count() - numberOf6DofContacts;

    matrix_t a(3 * (info_.numThreeDofContacts - numberOf3DofContacts) 
      + 6 * (info_.numSixDofContacts - numberOf6DofContacts), 
      numberOfDecisionVariables_);
    a.setZero();

    size_t j = 0;
    for (size_t i = 0; i < info_.numThreeDofContacts; ++i)
    {
      if(!contactFlags_[i]) 
      {
        a.block(3 * j, info_.generalizedCoordinatesNum + 3 * i, 3, 3) = matrix3_t::Identity();
        j++;
      }
    }

    j *= 3;
    size_t k = 0;
    for (size_t i = info_.numThreeDofContacts; 
      i < info_.numThreeDofContacts + info_.numSixDofContacts; i++)
    {
      if(!contactFlags_[i]) 
      {
        const size_t startIndex = 6 * i - 3 * info_.numThreeDofContacts;
        a.block(6 * k + j, info_.generalizedCoordinatesNum + startIndex, 6, 6) = matrix6_t::Identity();
        k++;
      }
    }

    vector_t b(a.rows());
    b.setZero();

    // Calculate heading and lateral vectors:
    const vector3_t baseEulerAngles = access_helper_functions::getBaseOrientationZyx(
      stateMeasured_, info_);

    const matrix3_t baseRotationMatrix = getRotationMatrixFromZyxEulerAngles(baseEulerAngles);

    const vector3_t baseHeading =  baseRotationMatrix.col(0);
    const vector3_t baseLateral =  baseRotationMatrix.col(1);

    matrix_t d(5 * (numberOf3DofContacts + numberOf6DofContacts), numberOfDecisionVariables_);
    d.setZero();

    j = 0;
    for(size_t i = 0; i < info_.numThreeDofContacts + info_.numSixDofContacts; ++i)
    {
      if(contactFlags_[i])
      {
        // Terrain normals are normalized in updateTerrainNormals
        const vector3_t normal = [&](){
        if(terrainNormals_.size() == 0)
        {
          return vector3_t(0.0, 0.0, 1.0);
        }
        else
        {
          return terrainNormals_[i];
        }}();

        // Base heading projected on the terrain plane, base lateral axis if heading is parallel to normal
        const vector3_t heading = [&](){
          constexpr scalar_t minimalProjectionNorm = 1e-6;
          const vector3_t projectedHeading = baseHeading - normal.dot(baseHeading) * normal;
          if(projectedHeading.norm() > minimalProjectionNorm)
          {
            return vector3_t(projectedHeading.normalized());
          }
          return vector3_t((baseLateral - normal.dot(baseLateral) * normal).normalized());
        }();
        const vector3_t lateral = normal.cross(heading);
        const vector3_t frictionNormal = settings_.frictionConeSettings.frictionCoefficient * normal;
        
        Eigen::Matrix<scalar_t, 5, 3> frictionPyramid;
        frictionPyramid << -normal.transpose(),
                           (heading - frictionNormal).transpose(),
                           -(heading + frictionNormal).transpose(),
                           (lateral - frictionNormal).transpose(),
                           -(lateral + frictionNormal).transpose();

        const size_t offset = [&]()
        {
          if(i < info_.numThreeDofContacts)
          {
            return info_.generalizedCoordinatesNum + 3 * i;
          }
          else
          {
            return info_.generalizedCoordinatesNum + 6 * i - 3 * info_.numThreeDofContacts;
          }
        }();

        d.block(5 * j++, offset, 5, 3) = frictionPyramid;
      }
    }

    vector_t f = Eigen::VectorXd::Zero(d.rows());

    return Task(std::move(a), std::move(b), std::move(d), std::move(f));
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  Task WbcBase::formulateBaseTrackingTask() const
  {
    // Task is formulated on the base frame in LOCAL_WORLD_ALIGNED frame (J_B \dot u = a_des - \dot J_B u),
    // so it does not depend on the parametrization of the base joint velocity.
    matrix_t a = matrix_t::Zero(6, numberOfDecisionVariables_);
    a.block(0, 0, 6, info_.generalizedCoordinatesNum) = baseJacobian_;

    const auto& baseSettings = settings_.baseSettings;

    const pinocchio::ReferenceFrame rf = pinocchio::ReferenceFrame::LOCAL_WORLD_ALIGNED;

    const auto& modelMeasured = pinocchioInterfaceMeasured_.getModel();
    const auto& dataMeasured = pinocchioInterfaceMeasured_.getData();

    const auto& modelDesired = pinocchioInterfaceDesired_.getModel();
    const auto& dataDesired  = pinocchioInterfaceDesired_.getData();

    const auto& basePositionMeasured = dataMeasured.oMf[baseFrameIndex_].translation();
    const auto& basePositionDesired = dataDesired.oMf[baseFrameIndex_].translation();

    const auto& currentRotation = dataMeasured.oMf[baseFrameIndex_].rotation();
    const auto& targetRotation = dataDesired.oMf[baseFrameIndex_].rotation();

    const vector6_t baseVelocityMeasured = pinocchio::getFrameVelocity(modelMeasured,
      dataMeasured, baseFrameIndex_, rf).toVector();
    const vector6_t baseVelocityDesired = pinocchio::getFrameVelocity(modelDesired,
      dataDesired, baseFrameIndex_, rf).toVector();

    const vector6_t accelerationFeedForward = pinocchio::getFrameClassicalAcceleration(
      modelDesired, dataDesired, baseFrameIndex_, rf).toVector();

    const vector3_t basePositionError = basePositionDesired - basePositionMeasured;
    const vector3_t baseOrientationError = currentRotation * pinocchio::log3(currentRotation.transpose() * targetRotation);
    const vector6_t baseVelocityError = baseVelocityDesired - baseVelocityMeasured;

    vector6_t b;
    b.segment<3>(0)  = baseSettings.linearFeedForwardGain.asDiagonal() * accelerationFeedForward.segment<3>(0);
    b.segment<3>(0) += baseSettings.linearProportionalGain.asDiagonal() * basePositionError;
    b.segment<3>(0) += baseSettings.linearDerivativeGain.asDiagonal() * baseVelocityError.segment<3>(0);

    b.segment<3>(3)  = baseSettings.angularFeedForwardGain.asDiagonal() * accelerationFeedForward.segment<3>(3);
    b.segment<3>(3) += baseSettings.angularProportionalGain.asDiagonal() * baseOrientationError;
    b.segment<3>(3) += baseSettings.angularDerivativeGain.asDiagonal() * baseVelocityError.segment<3>(3);

    b -= baseAccelerationBias_;

    return Task(std::move(a), std::move(b), matrix_t(), vector_t());
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  Task WbcBase::formulateEndEffectorsTrackingTask() const
  {
    const size_t numberOf6DofContacts = (contactFlags_ >> info_.numThreeDofContacts).count();
    const size_t numberOf3DofContacts = contactFlags_.count() - numberOf6DofContacts;

    const pinocchio::ReferenceFrame rf = pinocchio::ReferenceFrame::LOCAL_WORLD_ALIGNED;

    const auto& modelMeasured = pinocchioInterfaceMeasured_.getModel();
    auto& dataMeasured = pinocchioInterfaceMeasured_.getData();

    const auto& modelDesired = pinocchioInterfaceDesired_.getModel();
    auto& dataDesired  = pinocchioInterfaceDesired_.getData();

    const auto& endEffectorSettings = settings_.endEffectorSettings;

    matrix_t a = matrix_t::Zero(3 * (info_.numThreeDofContacts - numberOf3DofContacts)
      + 6 * (info_.numSixDofContacts - numberOf6DofContacts), numberOfDecisionVariables_);

    vector_t b(a.rows());

    size_t j = 0;
    for(size_t i = 0; i < info_.numThreeDofContacts; ++i) 
    {
      if(!contactFlags_[i]) 
      {
        const size_t frameId = info_.endEffectorFrameIndices[i];

        const auto& ff = endEffectorSettings.linearFeedForwardGain[i];
        const auto& kp = endEffectorSettings.linearProportionalGain[i];
        const auto& kd = endEffectorSettings.linearDerivativeGain[i];

        const auto& positionDesired = dataDesired.oMf[frameId].translation();
        const vector3_t velocityDesired = pinocchio::getFrameVelocity(modelDesired, 
          dataDesired, frameId, rf).linear();

        const auto& positionMeasured = dataMeasured.oMf[frameId].translation();
        const vector3_t velocityMeasured = pinocchio::getFrameVelocity(modelMeasured, 
          dataMeasured, frameId, rf).linear();

        const vector3_t accelerationFeedForward = getFrameClassicalAcceleration(
          modelDesired, dataDesired, frameId, rf).linear();

        vector3_t acceleration = ff.asDiagonal() * accelerationFeedForward;
        acceleration += kp.asDiagonal() * (positionDesired - positionMeasured);
        acceleration += kd.asDiagonal() * (velocityDesired - velocityMeasured);
        if(searchFlags_[i])
        {
          acceleration = getContactSearchAcceleration(i, acceleration, kd, velocityMeasured);
        }
        // Swing trajectories are trajectories of end effector frames (sphere centers)
        a.block(3 * j, 0, 3, info_.generalizedCoordinatesNum) = threeDofFrameJacobians_.middleRows<3>(3 * i);
        b.segment(3 * j, 3) = acceleration - threeDofFrameAccelerationBiases_.segment<3>(3 * i);
        j++;
      }
    }

    j *= 3;
    size_t k = 0;
    for(size_t i =  info_.numThreeDofContacts; 
      i < info_.numThreeDofContacts +  info_.numSixDofContacts; ++i) 
    {
      if(!contactFlags_[i]) 
      {
        const size_t frameId = info_.endEffectorFrameIndices[i];

        const auto& linearFf = endEffectorSettings.linearFeedForwardGain[i];
        const auto& linearKp = endEffectorSettings.linearProportionalGain[i];
        const auto& linearKd = endEffectorSettings.linearDerivativeGain[i];

        const auto& angularFf = endEffectorSettings.angularFeedForwardGain[i - info_.numThreeDofContacts];
        const auto& angularKp = endEffectorSettings.angularProportionalGain[i - info_.numThreeDofContacts];
        const auto& angularKd = endEffectorSettings.angularDerivativeGain[i - info_.numThreeDofContacts];

        const auto& positionDesired = dataDesired.oMf[frameId].translation();
        const auto& rotationDesired = dataDesired.oMf[frameId].rotation();
        const vector6_t velocityDesired = pinocchio::getFrameVelocity(modelDesired, 
          dataDesired, frameId, rf).toVector();

        const auto& positionMeasured = dataMeasured.oMf[frameId].translation();
        const auto& rotationMeasured = dataMeasured.oMf[frameId].rotation();
        const vector6_t velocityMeasured = pinocchio::getFrameVelocity(modelMeasured, 
          dataMeasured, frameId, rf).toVector();
        
        const vector3_t orientationError = rotationMeasured * pinocchio::log3(rotationMeasured.transpose() * rotationDesired);
        const vector6_t velocityError = velocityDesired - velocityMeasured;

        const vector6_t accelerationFeedForward = getFrameClassicalAcceleration(
          modelDesired, dataDesired, frameId, rf).toVector();

        vector6_t acceleration; 

        acceleration.segment<3>(0) =  linearFf.asDiagonal() * accelerationFeedForward.segment<3>(0);
        acceleration.segment<3>(0) += linearKp.asDiagonal() * (positionDesired - positionMeasured);
        acceleration.segment<3>(0) += linearKd.asDiagonal() * velocityError.segment<3>(0);
        if(searchFlags_[i])
        {
          acceleration.segment<3>(0) = getContactSearchAcceleration(i, acceleration.segment<3>(0), linearKd,
            velocityMeasured.segment<3>(0));
        }

        acceleration.segment<3>(3) =  angularFf.asDiagonal() * accelerationFeedForward.segment<3>(3);
        acceleration.segment<3>(3) += angularKp.asDiagonal() * orientationError;
        acceleration.segment<3>(3) += angularKd.asDiagonal() * velocityError.segment<3>(3);

        const size_t startIndex = 6 * i - 3 * info_.numThreeDofContacts;

        a.block(6 * k + j, 0, 6, info_.generalizedCoordinatesNum) = stackedJacobians_.block(startIndex, 0, 6, info_.generalizedCoordinatesNum);
        b.segment(6 * k + j, 6) = acceleration - stackedAccelerationBiases_.segment<6>(startIndex);
        k++;
      }
    }

    return Task(std::move(a), std::move(b), matrix_t(), vector_t());
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  vector3_t WbcBase::getContactSearchAcceleration(size_t i, const vector3_t& acceleration,
    const vector3_t& derivativeGain, const vector3_t& velocityMeasured) const
  {
    const auto& search = settings_.contactSearchSettings;
    if(!(search.velocity > 0.0))
    {
      return acceleration;
    }
    assert(terrainNormals_.size() > i);
    const vector3_t& normal = terrainNormals_[i];

    // Down along the normal until the maximum depth, then the end effector stops (velocity damping only)
    const scalar_t velocity = search.velocity * searchDurations_[i] < search.maximumDepth ? search.velocity : 0.0;
    const scalar_t normalGain = normal.dot(derivativeGain.cwiseProduct(normal));
    return acceleration - normal * normal.dot(acceleration)
      + normal * (normalGain * (-velocity - normal.dot(velocityMeasured)));
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  Task WbcBase::formulateContactForceTrackingTask() const 
  {
    // Contacts planned in swing (early touchdown, delayed lift off) have free forces, the plan has zero force.
    // While an end effector searches for the ground, its planned force cannot be applied: with
    // freeContactForces no force is tracked, so the contacts carry it (with tracking only about a half of it)
    contact_flags_t trackedFlags = contactFlags_ & plannedContactFlags_;
    if(settings_.contactSearchSettings.freeContactForces && searchFlags_.any())
    {
      trackedFlags.reset();
    }
    const size_t numberOf6DofContacts = (trackedFlags >> info_.numThreeDofContacts).count();
    const size_t numberOf3DofContacts = trackedFlags.count() - numberOf6DofContacts;

    matrix_t a = matrix_t::Zero(3 * numberOf3DofContacts + 6 * numberOf6DofContacts,
      numberOfDecisionVariables_);

    vector_t b(a.rows());

    // Desired contact forces/wrenches are stacked at the beginning of the input vector
    size_t j = 0;
    for (size_t i = 0; i < info_.numThreeDofContacts; ++i)
    {
      if(trackedFlags[i])
      {
        a.block(3 * j, info_.generalizedCoordinatesNum + 3 * i, 3, 3) = matrix3_t::Identity();
        b.segment<3>(3 * j) = inputDesired_.segment<3>(3 * i);
        j++;
      }
    }

    j *= 3;
    size_t k = 0;
    for(size_t i =  info_.numThreeDofContacts; 
      i < info_.numThreeDofContacts +  info_.numSixDofContacts; ++i)
    {
      if(trackedFlags[i])
      {
        const size_t startIndex = 6 * i - 3 * info_.numThreeDofContacts;
        a.block(6 * k + j, info_.generalizedCoordinatesNum + startIndex, 6, 6) = matrix6_t::Identity();
        b.segment<6>(6 * k + j) = inputDesired_.segment<6>(startIndex);
        k++;
      }
    }

    return Task(std::move(a), std::move(b), matrix_t(), vector_t());
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  Task WbcBase::formulateTorqueRateLimitsTask(scalar_t time) const
  {
    return formulateTorqueRateLimitsTask(time, settings_.torqueRateLimitsSettings.maximumTorqueRate);
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  Task WbcBase::formulateTorqueRateLimitsTask(scalar_t time, scalar_t maximumTorqueRate) const
  {
    // Nothing to limit before the first solution and when it is outdated (e.g. after reactivation)
    if(!isPreviousSolutionValid(time))
    {
      return Task(numberOfDecisionVariables_);
    }
    const scalar_t period = 1.0 / settings_.desiredFrequency;

    // Change is limited since the last solution, commands are sent once per WBC period, so at least
    // one period: repeated observation times do not allow bigger changes. Unsolved problems keep the
    // previous command, so the allowed change grows with time and the problem becomes feasible again
    // (with the change of one period only, it stayed infeasible until the deactivation of WBC).
    // Actuator torques: T tau <= T tau_prev + max_change, -T tau <= -(T tau_prev - max_change). Previous
    // solution satisfies the torque limits, so both constraints together are always feasible
    const scalar_t maximumChange = maximumTorqueRate * std::max(period, time - solutionTime_);
    const size_t startIndex = info_.generalizedCoordinatesNum + 3 * info_.numThreeDofContacts + 6 * info_.numSixDofContacts;
    const matrix_t& T = jointToActuatorTorqueMap_;
    const vector_t previousTorques = T * currentResult_.tail(info_.actuatedDofNum);

    matrix_t d = matrix_t::Zero(2 * info_.actuatedDofNum, numberOfDecisionVariables_);
    d.block(0, startIndex, info_.actuatedDofNum, info_.actuatedDofNum) = T;
    d.block(info_.actuatedDofNum, startIndex, info_.actuatedDofNum, info_.actuatedDofNum) = -T;

    vector_t f(2 * info_.actuatedDofNum);
    f << previousTorques.array() + maximumChange, -(previousTorques.array() - maximumChange);

    return Task(matrix_t(), vector_t(), std::move(d), std::move(f));
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  bool WbcBase::isPreviousSolutionValid(scalar_t time) const
  {
    const scalar_t period = 1.0 / settings_.desiredFrequency;
    constexpr scalar_t maximumSolutionAgePeriods = 10.0;
    return solutionAvailable_ && time >= solutionTime_ && time - solutionTime_ <= maximumSolutionAgePeriods * period;
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  Task WbcBase::formulateTorqueRateTask(scalar_t time) const
  {
    if(!isPreviousSolutionValid(time))
    {
      return Task(numberOfDecisionVariables_);
    }

    // Actuator torques: [0 0 T] x = T tau_prev
    const matrix_t& T = jointToActuatorTorqueMap_;
    matrix_t a = matrix_t::Zero(info_.actuatedDofNum, numberOfDecisionVariables_);
    const size_t startIndex = info_.generalizedCoordinatesNum + 3 * info_.numThreeDofContacts + 6 * info_.numSixDofContacts;
    a.block(0, startIndex, info_.actuatedDofNum, info_.actuatedDofNum) = T;
    vector_t b = T * currentResult_.tail(info_.actuatedDofNum);

    return Task(std::move(a), std::move(b), matrix_t(), vector_t());
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  Task WbcBase::formulateTorqueRegularizationTask() const
  {
    // Minimizes actuator torques: [0 0 T] x = 0
    matrix_t a = matrix_t::Zero(info_.actuatedDofNum, numberOfDecisionVariables_);
    const size_t startIndex = info_.generalizedCoordinatesNum + 3 * info_.numThreeDofContacts + 6 * info_.numSixDofContacts;
    a.block(0, startIndex, info_.actuatedDofNum, info_.actuatedDofNum) = jointToActuatorTorqueMap_;

    vector_t b = vector_t::Zero(info_.actuatedDofNum);

    return Task(std::move(a), std::move(b), matrix_t(), vector_t());
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  WbcBase::Settings loadWbcBaseSettings(const std::string& filename,
    const std::string& fieldName, bool verbose)
  {
    WbcBase::Settings settings;

    boost::property_tree::ptree pt;
    read_info(filename, pt);

    if(verbose) 
    {
      std::cerr << "\n #### Legged Whole Body Controller Base Settings:";
      std::cerr << "\n #### =============================================================================\n";
    }

    auto& endEffectorThreeDofNames = settings.endEffectorThreeDofNames;
    auto& endEffectorSixDofNames = settings.endEffectorSixDofNames;

    loadData::loadPtreeValue(pt, settings.desiredFrequency, fieldName + ".desiredFrequency", verbose);
    if(settings.desiredFrequency <= 0.0)
    {
      throw std::invalid_argument("[WbcBase]: desired frequency not greater than 0!");
    }

    loadData::loadPtreeValue(pt, settings.worldLinkName, fieldName + ".worldLinkName", verbose);

    loadData::loadPtreeValue(pt, settings.baseLinkName, fieldName + ".baseLinkName", verbose);

    loadData::loadStdVector(filename, fieldName + ".endEffectorThreeDofNames", endEffectorThreeDofNames, verbose);

    loadData::loadStdVector(filename, fieldName + ".endEffectorSixDofNames", endEffectorSixDofNames, verbose);

    std::unordered_set<std::string> namesSet;

    std::vector<std::string> namesVector = endEffectorThreeDofNames;
    namesVector.insert(namesVector.end(), 
        endEffectorSixDofNames.begin(), endEffectorSixDofNames.end());

    for(const auto& endEffectorName: namesVector)
    {
      if(namesSet.find(endEffectorName) == namesSet.cend())
      {
        namesSet.emplace(endEffectorName);
      }
      else
      {
        std::string message = "[ModelSettings]: End effector " +  endEffectorName + " already used!";
        throw std::invalid_argument(message);
      }
    }

    // One radius for each 3 DoF end effector, 0.0 for point contacts
    loadData::loadStdVector(filename, fieldName + ".contactSphereRadiuses", settings.contactSphereRadiuses, verbose);
    if(settings.contactSphereRadiuses.size() != endEffectorThreeDofNames.size())
    {
      throw std::invalid_argument("[WbcBase]: Number of contact sphere radiuses different than number of "
        "3 DoF end effectors!");
    }

    for(const scalar_t radius: settings.contactSphereRadiuses)
    {
      if(!std::isfinite(radius) || radius < 0.0)
      {
        throw std::invalid_argument("[WbcBase]: Contact sphere radius not finite or smaller than 0!");
      }
    }

    loadData::loadPtreeValue(pt, settings.useDynamicsTask, fieldName + ".useDynamicsTask", verbose);
    loadData::loadPtreeValue(pt, settings.useEndEffectorsTrackingTask, fieldName + ".useEndEffectorsTrackingTask", verbose);
    loadData::loadPtreeValue(pt, settings.useContactForceTrackingTask, fieldName + ".useContactForceTrackingTask", verbose);
    loadData::loadPtreeValue(pt, settings.useTorqueLimitsTask, fieldName + ".useTorqueLimitsTask", verbose);
    loadData::loadPtreeValue(pt, settings.useKinematicContactTask, fieldName + ".useKinematicContactTask", verbose);
    loadData::loadPtreeValue(pt, settings.useFrictionConeTask, fieldName + ".useFrictionConeTask", verbose);
    loadData::loadPtreeValue(pt, settings.useBaseTrackingTask, fieldName + ".useBaseTrackingTask", verbose);
    loadData::loadPtreeValue(pt, settings.useTorqueRegularizationTask, fieldName + ".useTorqueRegularizationTask", verbose);
    loadData::loadPtreeValue(pt, settings.useTorqueRateLimitsTask, fieldName + ".useTorqueRateLimitsTask", verbose);

    // Required when the task is used
    if(settings.useTorqueLimitsTask)
    {
      const std::string scaleName = fieldName + ".torqueLimitsSettings.torqueLimitScale";
      if(!pt.get_child_optional(scaleName))
      {
        throw std::invalid_argument("[WbcBase]: torqueLimitsSettings.torqueLimitScale must be set (1.0: URDF limits)!");
      }
      loadData::loadPtreeValue(pt, settings.torqueLimitsSettings.torqueLimitScale, scaleName, verbose);
      const scalar_t scale = settings.torqueLimitsSettings.torqueLimitScale;
      if(!std::isfinite(scale) || !(scale > 0.0) || scale > 1.0)
      {
        throw std::invalid_argument("[WbcBase]: Torque limit scale not in (0, 1]!");
      }
    }

    // Required when the task is used
    if(settings.useTorqueRateLimitsTask)
    {
      const std::string rateName = fieldName + ".torqueRateLimitsSettings.maximumTorqueRate";
      if(!pt.get_child_optional(rateName))
      {
        throw std::invalid_argument("[WbcBase]: torqueRateLimitsSettings.maximumTorqueRate must be set!");
      }
      loadData::loadPtreeValue(pt, settings.torqueRateLimitsSettings.maximumTorqueRate, rateName, verbose);
      const scalar_t rate = settings.torqueRateLimitsSettings.maximumTorqueRate;
      if(!std::isfinite(rate) || !(rate > 0.0))
      {
        throw std::invalid_argument("[WbcBase]: Maximum torque rate must be finite and positive!");
      }

      const std::string relaxedRateName = fieldName + ".torqueRateLimitsSettings.relaxedMaximumTorqueRate";
      if(!pt.get_child_optional(relaxedRateName))
      {
        throw std::invalid_argument("[WbcBase]: torqueRateLimitsSettings.relaxedMaximumTorqueRate must be set!");
      }
      loadData::loadPtreeValue(pt, settings.torqueRateLimitsSettings.relaxedMaximumTorqueRate, relaxedRateName, verbose);
      const scalar_t relaxedRate = settings.torqueRateLimitsSettings.relaxedMaximumTorqueRate;
      if(!std::isfinite(relaxedRate) || relaxedRate < rate)
      {
        throw std::invalid_argument("[WbcBase]: Relaxed maximum torque rate must be finite and not smaller "
          "than maximum torque rate!");
      }
    }

    // Required: search for the ground of end effectors without the planned contact
    const std::string searchName = fieldName + ".contactSearchSettings";
    for(const std::string key: {".velocity", ".maximumDepth", ".freeContactForces"})
    {
      if(!pt.get_child_optional(searchName + key))
      {
        throw std::invalid_argument("[WbcBase]: contactSearchSettings" + key + " must be set!");
      }
    }
    auto& search = settings.contactSearchSettings;
    loadData::loadPtreeValue(pt, search.velocity, searchName + ".velocity", verbose);
    loadData::loadPtreeValue(pt, search.maximumDepth, searchName + ".maximumDepth", verbose);
    loadData::loadPtreeValue(pt, search.freeContactForces, searchName + ".freeContactForces", verbose);
    if(!std::isfinite(search.velocity) || search.velocity < 0.0 || !std::isfinite(search.maximumDepth)
      || search.maximumDepth < 0.0)
    {
      throw std::invalid_argument("[WbcBase]: Contact search velocity and maximum depth must be finite and not "
        "negative!");
    }

    if(settings.useBaseTrackingTask)
    {
      loadData::loadEigenMatrix(filename, fieldName + ".baseSettings" + ".linearFeedForwardGain", settings.baseSettings.linearFeedForwardGain);
      if((settings.baseSettings.linearFeedForwardGain.array() < 0.0).any())
      {
        throw std::invalid_argument("[WbcBase]: Base linear feedforward gain weights vector element smaller than 0!");
      }

      loadData::loadEigenMatrix(filename, fieldName + ".baseSettings" + ".linearProportionalGain", settings.baseSettings.linearProportionalGain);
      if((settings.baseSettings.linearProportionalGain.array() < 0.0).any())
      {
        throw std::invalid_argument("[WbcBase]: Base linear proportional gain weights vector element smaller than 0!");
      }

      loadData::loadEigenMatrix(filename, fieldName + ".baseSettings" + ".linearDerivativeGain", settings.baseSettings.linearDerivativeGain);
      if((settings.baseSettings.linearDerivativeGain.array() < 0.0).any())
      {
        throw std::invalid_argument("[WbcBase]: Base linear derivative gain weights vector element smaller than 0!");
      }

      loadData::loadEigenMatrix(filename, fieldName + ".baseSettings" + ".angularFeedForwardGain", settings.baseSettings.angularFeedForwardGain);
      if((settings.baseSettings.angularFeedForwardGain.array() < 0.0).any())
      {
        throw std::invalid_argument("[WbcBase]: Base angular feedforward gain weights vector element smaller than 0!");
      }

      loadData::loadEigenMatrix(filename, fieldName + ".baseSettings" + ".angularProportionalGain", settings.baseSettings.angularProportionalGain);
      if((settings.baseSettings.angularProportionalGain.array() < 0.0).any())
      {
        throw std::invalid_argument("[WbcBase]: Base angular proportional gain weights vector element smaller than 0!");
      }

      loadData::loadEigenMatrix(filename, fieldName + ".baseSettings" + ".angularDerivativeGain", settings.baseSettings.angularDerivativeGain);
      if((settings.baseSettings.angularDerivativeGain.array() < 0.0).any())
      {
        throw std::invalid_argument("[WbcBase]: Base angular derivative gain weights vector element smaller than 0!");
      }
    }

    if(settings.useFrictionConeTask)
    {
      loadData::loadPtreeValue(pt, settings.frictionConeSettings.frictionCoefficient, fieldName + ".frictionConeSettings.frictionCoefficient", verbose);
      if(settings.frictionConeSettings.frictionCoefficient < 0.0)
      {
        throw std::invalid_argument("[WbcBase]: Friction coefficient smaller than 0!");
      }
    }

    if(settings.useEndEffectorsTrackingTask)
    {
      auto& endEffectorWeights = settings.endEffectorSettings;
      
      const size_t endEffectorNum = endEffectorThreeDofNames.size() 
        + endEffectorSixDofNames.size();

      endEffectorWeights.linearFeedForwardGain.resize(endEffectorNum);
      endEffectorWeights.linearProportionalGain.resize(endEffectorNum);
      endEffectorWeights.linearDerivativeGain.resize(endEffectorNum);
      endEffectorWeights.angularFeedForwardGain.resize(endEffectorSixDofNames.size());
      endEffectorWeights.angularProportionalGain.resize(endEffectorSixDofNames.size());
      endEffectorWeights.angularDerivativeGain.resize(endEffectorSixDofNames.size());

      std::vector<std::reference_wrapper<const std::string>> endEffectorNames;

      for(const auto& threeDofContact: endEffectorThreeDofNames)
      {
        endEffectorNames.push_back(threeDofContact);
      }

      for(const auto& sixDofContact: endEffectorSixDofNames)
      {
        endEffectorNames.push_back(sixDofContact);
      }

      for(size_t i = 0; i < endEffectorNum; ++i)
      {
        const std::string& name = endEffectorNames[i].get();
        auto& linearFF = endEffectorWeights.linearFeedForwardGain[i];
        auto& linearKp = endEffectorWeights.linearProportionalGain[i];
        auto& linearKd = endEffectorWeights.linearDerivativeGain[i];

        loadData::loadEigenMatrix(filename, fieldName + ".endEffectorSettings" + "." + name + ".linearFeedForwardGain", linearFF);
        if((linearFF.array() < 0.0).any())
        {
          std::string message = "[WbcBase]: " + name + " feedforward weights vector element smaller than 0!";
          throw std::invalid_argument(message);
        }

        loadData::loadEigenMatrix(filename, fieldName + ".endEffectorSettings" + "." + name + ".linearProportionalGain", linearKp);
        if((linearKp.array() < 0.0).any())
        {
          std::string message = "[WbcBase]: " + name + " linear proportional weights vector element smaller than 0!";
          throw std::invalid_argument(message);
        }

        loadData::loadEigenMatrix(filename, fieldName + ".endEffectorSettings" + "." + name + ".linearDerivativeGain", linearKd);
        if((linearKd.array() < 0.0).any())
        {
          std::string message = "[WbcBase]: " + name + " linear derivative weights vector element smaller than 0!";
          throw std::invalid_argument(message);
        }

        // Only for 6 DoF end effectors
        if(i >= endEffectorThreeDofNames.size())
        {
          auto& angularFF = endEffectorWeights.angularFeedForwardGain[i - endEffectorThreeDofNames.size()];
          auto& angularKp = endEffectorWeights.angularProportionalGain[i - endEffectorThreeDofNames.size()];
          auto& angularKd = endEffectorWeights.angularDerivativeGain[i - endEffectorThreeDofNames.size()];

          loadData::loadEigenMatrix(filename, fieldName + ".endEffectorSettings" + "." + name + ".angularFeedForwardGain", angularFF);
          if((angularFF.array() < 0.0).any())
          {
            std::string message = "[WbcBase]: " + name + " feedforward weights vector element smaller than 0!";
            throw std::invalid_argument(message);
          }

          loadData::loadEigenMatrix(filename, fieldName + ".endEffectorSettings" + "." + name + ".angularProportionalGain", angularKp);
          if((angularKp.array() < 0.0).any())
          {
            std::string message = "[WbcBase]: " + name + " angular proportional weights vector element smaller than 0!";
            throw std::invalid_argument(message);
          }

          loadData::loadEigenMatrix(filename, fieldName + ".endEffectorSettings" + "." + name + ".angularDerivativeGain", angularKd);
          if((angularKd.array() < 0.0).any())
          {
            std::string message = "[WbcBase]: " + name + " angular derivative weights vector element smaller than 0!";
            throw std::invalid_argument(message);
          }
        }
      }
    }

    if(verbose) 
    {
      std::cerr << " #### =============================================================================" <<
      std::endl;
    }

    // Required top level field (empty lists: actuators = joints), same format as in the MPC model file
    settings.jointTransmissions = loadJointTransmissionsSettings(filename, "joint_transmissions", verbose);

    return settings;
  }
} // namespace legged_whole_body_control 