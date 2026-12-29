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

#include <legged_locomotion_mpc/common/JointLimits.hpp>

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <set>
#include <sstream>
#include <stdexcept>

#include <boost/property_tree/info_parser.hpp>
#include <boost/property_tree/ptree.hpp>

#include <ocs2_core/misc/LoadData.h>

namespace legged_locomotion_mpc
{
  using namespace ocs2;

  namespace
  {
    // A value of the file written as in the URDF is parsed to the same number, the tolerance only covers rounding
    constexpr scalar_t robotModelTolerance = 1e-9;

    std::string formatValue(scalar_t value)
    {
      std::ostringstream stream;
      stream << std::setprecision(10) << value;
      return stream.str();
    }

    // Value wider than the limit of the robot model (larger: maximum, smaller: minimum)
    void checkRobotModelLimit(scalar_t value, scalar_t robotModelValue, bool maximum, const std::string& name)
    {
      const bool wider = maximum ? value > robotModelValue + robotModelTolerance :
        value < robotModelValue - robotModelTolerance;
      if(wider)
      {
        throw std::invalid_argument("[JointLimits]: " + name + " " + formatValue(value) + " is " +
          (maximum ? "above" : "below") + " the limit of the robot model (URDF) " + formatValue(robotModelValue)
          + "!");
      }
    }
  } // namespace

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  JointLimits loadJointLimits(const std::string& filename, const std::vector<std::string>& jointNames,
    const JointLimits& robotModelLimits, const std::string& fieldName, bool verbose)
  {
    const auto jointNumber = static_cast<Eigen::Index>(jointNames.size());
    if(robotModelLimits.lowerPositions.size() != jointNumber || robotModelLimits.upperPositions.size() != jointNumber
      || robotModelLimits.velocities.size() != jointNumber || robotModelLimits.torques.size() != jointNumber)
    {
      throw std::invalid_argument("[JointLimits]: Sizes of the limits of the robot model differ from the number of "
        "joint names!");
    }

    boost::property_tree::ptree pt;
    boost::property_tree::read_info(filename, pt);

    const auto block = pt.get_child_optional(fieldName);
    if(!block)
    {
      throw std::invalid_argument("[JointLimits]: " + fieldName + " must be set!");
    }

    // Every block is an actuated joint of the robot model, set once
    std::set<std::string> jointBlocks;
    for(const auto& child: *block)
    {
      const std::string& jointName = child.first;
      if(std::find(jointNames.begin(), jointNames.end(), jointName) == jointNames.end())
      {
        throw std::invalid_argument("[JointLimits]: " + fieldName + "." + jointName
          + " is not an actuated joint of the robot model!");
      }
      if(!jointBlocks.insert(jointName).second)
      {
        throw std::invalid_argument("[JointLimits]: " + fieldName + "." + jointName + " is set more than once!");
      }
    }

    if(verbose)
    {
      std::cerr << "\n #### Legged Locomotion MPC Joint Limits:";
      std::cerr << "\n #### =============================================================================\n";
    }

    JointLimits limits;
    limits.lowerPositions.resize(jointNumber);
    limits.upperPositions.resize(jointNumber);
    limits.velocities.resize(jointNumber);
    limits.torques.resize(jointNumber);

    for(Eigen::Index i = 0; i < jointNumber; ++i)
    {
      const std::string jointField = fieldName + "." + jointNames[static_cast<size_t>(i)];
      if(jointBlocks.count(jointNames[static_cast<size_t>(i)]) == 0)
      {
        throw std::invalid_argument("[JointLimits]: " + jointField + " must be set!");
      }

      // Every value is required and finite
      const auto load = [&](const std::string& name)
      {
        const std::string key = jointField + "." + name;
        if(!pt.get_child_optional(key))
        {
          throw std::invalid_argument("[JointLimits]: " + key + " must be set!");
        }
        scalar_t value = 0.0;
        loadData::loadPtreeValue(pt, value, key, verbose);
        if(!std::isfinite(value))
        {
          throw std::invalid_argument("[JointLimits]: " + key + " is not finite!");
        }
        return value;
      };

      const scalar_t lowerPosition = load("lowerPosition");
      const scalar_t upperPosition = load("upperPosition");
      const scalar_t velocity = load("velocity");
      const scalar_t torque = load("torque");

      if(!(lowerPosition < upperPosition))
      {
        throw std::invalid_argument("[JointLimits]: " + jointField + ".lowerPosition " + formatValue(lowerPosition)
          + " is not smaller than upperPosition " + formatValue(upperPosition) + "!");
      }
      if(!(velocity > 0.0))
      {
        throw std::invalid_argument("[JointLimits]: " + jointField + ".velocity has to be positive!");
      }
      if(!(torque > 0.0))
      {
        throw std::invalid_argument("[JointLimits]: " + jointField + ".torque has to be positive!");
      }

      checkRobotModelLimit(lowerPosition, robotModelLimits.lowerPositions(i), false, jointField + ".lowerPosition");
      checkRobotModelLimit(upperPosition, robotModelLimits.upperPositions(i), true, jointField + ".upperPosition");
      checkRobotModelLimit(velocity, robotModelLimits.velocities(i), true, jointField + ".velocity");
      checkRobotModelLimit(torque, robotModelLimits.torques(i), true, jointField + ".torque");

      limits.lowerPositions(i) = lowerPosition;
      limits.upperPositions(i) = upperPosition;
      limits.velocities(i) = velocity;
      limits.torques(i) = torque;
    }

    if(verbose)
    {
      std::cerr << " #### =============================================================================" <<
        std::endl;
    }

    return limits;
  }
} // namespace legged_locomotion_mpc
