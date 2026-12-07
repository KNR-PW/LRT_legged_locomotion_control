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

#include <floating_base_model/JointTransmissions.hpp>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>

#include <boost/property_tree/info_parser.hpp>
#include <boost/property_tree/ptree.hpp>

#include <Eigen/LU>

#include <ocs2_core/misc/LoadData.h>

namespace floating_base_model
{
  using namespace ocs2;

  namespace
  {
    void checkReduction(scalar_t reduction, const std::string& name)
    {
      if(!std::isfinite(reduction) || reduction == 0.0)
      {
        throw std::invalid_argument("[JointTransmissions]: Reduction " + name + " must be finite and not zero!");
      }
    }

    size_t getJointIndex(const std::vector<std::string>& jointNames, const std::string& jointName,
      std::vector<bool>& used)
    {
      const auto it = std::find(jointNames.begin(), jointNames.end(), jointName);
      if(it == jointNames.end())
      {
        throw std::invalid_argument("[JointTransmissions]: Joint " + jointName + " not found in the model!");
      }
      const size_t index = static_cast<size_t>(it - jointNames.begin());
      if(used[index])
      {
        throw std::invalid_argument("[JointTransmissions]: Joint " + jointName + " in more than one transmission!");
      }
      used[index] = true;
      return index;
    }

    void checkTwoJointTransmission(const TwoJointTransmissionSettings& transmission)
    {
      if(transmission.firstJoint == transmission.secondJoint)
      {
        throw std::invalid_argument("[JointTransmissions]: Transmission with the same first and second joint "
          + transmission.firstJoint + "!");
      }
      checkReduction(transmission.firstJointReduction, "of " + transmission.firstJoint);
      checkReduction(transmission.secondJointReduction, "of " + transmission.secondJoint);
      checkReduction(transmission.firstActuatorReduction, "of the first actuator of " + transmission.firstJoint);
      checkReduction(transmission.secondActuatorReduction, "of the second actuator of " + transmission.secondJoint);
    }
  } // namespace

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  JointTransmissions::JointTransmissions(const std::vector<std::string>& jointNames,
    const JointTransmissionsSettings& settings)
  {
    const size_t jointNumber = jointNames.size();
    std::vector<bool> used(jointNumber, false);

    // Torques of actuators (motors) from joint torques, rows: actuators, columns: joints
    matrix_t T = matrix_t::Identity(jointNumber, jointNumber);

    // Reductions of actuators (gearboxes of motors), 1 for direct drive joints
    vector_t actuatorReductions = vector_t::Ones(jointNumber);

    for(const auto& transmission: settings.simpleTransmissions)
    {
      checkReduction(transmission.reduction, "of " + transmission.joint);
      const size_t j = getJointIndex(jointNames, transmission.joint, used);

      // tau_a = tau_j / n
      T(j, j) = 1.0 / transmission.reduction;
      actuatorReductions(j) = transmission.reduction;
    }

    for(const auto& transmission: settings.differentialTransmissions)
    {
      checkTwoJointTransmission(transmission);
      const size_t j1 = getJointIndex(jointNames, transmission.firstJoint, used);
      const size_t j2 = getJointIndex(jointNames, transmission.secondJoint, used);
      const scalar_t nj1 = transmission.firstJointReduction;
      const scalar_t nj2 = transmission.secondJointReduction;
      const scalar_t na1 = transmission.firstActuatorReduction;
      const scalar_t na2 = transmission.secondActuatorReduction;

      // tau_a1 = (tau_j1 / n_j1 + tau_j2 / n_j2) / (2 n_a1), tau_a2 = (tau_j1 / n_j1 - tau_j2 / n_j2) / (2 n_a2)
      T(j1, j1) = 1.0 / (2.0 * na1 * nj1);
      T(j1, j2) = 1.0 / (2.0 * na1 * nj2);
      T(j2, j1) = 1.0 / (2.0 * na2 * nj1);
      T(j2, j2) = -1.0 / (2.0 * na2 * nj2);
      actuatorReductions(j1) = na1;
      actuatorReductions(j2) = na2;
    }

    for(const auto& transmission: settings.fourBarLinkages)
    {
      checkTwoJointTransmission(transmission);
      const size_t j1 = getJointIndex(jointNames, transmission.firstJoint, used);
      const size_t j2 = getJointIndex(jointNames, transmission.secondJoint, used);
      const scalar_t nj1 = transmission.firstJointReduction;
      const scalar_t nj2 = transmission.secondJointReduction;
      const scalar_t na1 = transmission.firstActuatorReduction;
      const scalar_t na2 = transmission.secondActuatorReduction;

      // tau_a1 = (tau_j1 - tau_j2 / n_j2) / (n_j1 n_a1), tau_a2 = tau_j2 / (n_j2 n_a2)
      T(j1, j1) = 1.0 / (nj1 * na1);
      T(j1, j2) = -1.0 / (nj2 * nj1 * na1);
      T(j2, j2) = 1.0 / (nj2 * na2);
      actuatorReductions(j1) = na1;
      actuatorReductions(j2) = na2;
    }

    // Actuators at the outputs of their gearboxes: n_a tau_a and dq_a / n_a (limits from the URDF are joint side
    // limits, i.e. at the gearbox output). Reductions of actuators do not change the maps then
    jointToActuatorEffortMap_ = actuatorReductions.asDiagonal() * T;

    // Conservation of energy: tau_a^T dq_a = tau_j^T dq_j for every tau_j -> dq_a = T^-T dq_j.
    // Every block has a non-zero determinant (reductions are not zero), so T is invertible
    jointToActuatorVelocityMap_ = jointToActuatorEffortMap_.transpose().fullPivLu().inverse();
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  const matrix_t& JointTransmissions::getJointToActuatorEffortMap() const
  {
    return jointToActuatorEffortMap_;
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  const matrix_t& JointTransmissions::getJointToActuatorVelocityMap() const
  {
    return jointToActuatorVelocityMap_;
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  std::vector<std::string> getActuatedJointNames(const pinocchio::Model& model)
  {
    std::vector<std::string> jointNames;
    // Joint 0 is universe, joint 1 is the floating base
    for(size_t i = 2; i < static_cast<size_t>(model.njoints); ++i)
    {
      if(model.nvs[i] != 1)
      {
        throw std::invalid_argument("[JointTransmissions]: Actuated joint " + model.names[i]
          + " must have one degree of freedom!");
      }
      jointNames.push_back(model.names[i]);
    }
    return jointNames;
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  JointTransmissionsSettings loadJointTransmissionsSettings(const std::string& filename,
    const std::string& fieldName, bool verbose)
  {
    boost::property_tree::ptree pt;
    boost::property_tree::read_info(filename, pt);

    if(verbose)
    {
      std::cerr << "\n #### Joint Transmissions:";
      std::cerr << "\n #### =============================================================================\n";
    }

    const auto requireChild = [&](const std::string& name) -> const boost::property_tree::ptree&
    {
      const auto child = pt.get_child_optional(name);
      if(!child)
      {
        throw std::invalid_argument("[JointTransmissions]: " + name + " must be set (empty: no transmissions)!");
      }
      return *child;
    };

    const auto loadValue = [&](const std::string& name, auto& value)
    {
      if(!pt.get_child_optional(name))
      {
        throw std::invalid_argument("[JointTransmissions]: " + name + " must be set!");
      }
      loadData::loadPtreeValue(pt, value, name, verbose);
    };

    requireChild(fieldName);

    JointTransmissionsSettings settings;

    const std::string simpleName = fieldName + ".simpleTransmissions";
    for(const auto& item: requireChild(simpleName))
    {
      const std::string prefix = simpleName + "." + item.first;
      SimpleTransmissionSettings transmission;
      loadValue(prefix + ".joint", transmission.joint);
      loadValue(prefix + ".reduction", transmission.reduction);
      checkReduction(transmission.reduction, "of " + transmission.joint);
      settings.simpleTransmissions.push_back(transmission);
    }

    const auto loadTwoJointTransmissions = [&](const std::string& listName)
    {
      std::vector<TwoJointTransmissionSettings> transmissions;
      for(const auto& item: requireChild(listName))
      {
        const std::string prefix = listName + "." + item.first;
        TwoJointTransmissionSettings transmission;
        loadValue(prefix + ".firstJoint", transmission.firstJoint);
        loadValue(prefix + ".secondJoint", transmission.secondJoint);
        loadValue(prefix + ".firstJointReduction", transmission.firstJointReduction);
        loadValue(prefix + ".secondJointReduction", transmission.secondJointReduction);
        loadValue(prefix + ".firstActuatorReduction", transmission.firstActuatorReduction);
        loadValue(prefix + ".secondActuatorReduction", transmission.secondActuatorReduction);
        checkTwoJointTransmission(transmission);
        transmissions.push_back(transmission);
      }
      return transmissions;
    };

    settings.differentialTransmissions = loadTwoJointTransmissions(fieldName + ".differentialTransmissions");
    settings.fourBarLinkages = loadTwoJointTransmissions(fieldName + ".fourBarLinkages");

    if(verbose)
    {
      std::cerr << " #### =============================================================================" <<
      std::endl;
    }

    return settings;
  }
} // namespace floating_base_model
