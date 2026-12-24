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

#include <legged_locomotion_rl/mujoco/MujocoSimulatorSettings.hpp>

#include <cmath>
#include <iostream>
#include <stdexcept>

#include <boost/property_tree/info_parser.hpp>
#include <boost/property_tree/ptree.hpp>

#include <ocs2_core/misc/LoadData.h>

namespace legged_locomotion_rl
{
  using namespace ocs2;

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  void checkMujocoSimulatorSettings(const MujocoSimulatorSettings& settings)
  {
    const auto checkNotNegative = [](scalar_t value, const std::string& name)
    {
      if(!std::isfinite(value) || value < 0.0)
      {
        throw std::invalid_argument("[MujocoSimulatorSettings]: " + name + " has to be finite and not negative!");
      }
    };

    if(settings.jointGains.empty())
    {
      throw std::invalid_argument("[MujocoSimulatorSettings]: Joint gains are empty!");
    }
    for(const auto& [jointName, gains]: settings.jointGains)
    {
      checkNotNegative(gains.position, "Position gain of " + jointName);
      checkNotNegative(gains.velocity, "Velocity gain of " + jointName);
    }

    // Positive scales, minimum not greater than maximum
    const auto checkScales = [](scalar_t minimum, scalar_t maximum, const std::string& name)
    {
      if(!std::isfinite(minimum) || !std::isfinite(maximum) || !(minimum > 0.0) || minimum > maximum)
      {
        throw std::invalid_argument("[MujocoSimulatorSettings]: Range of " + name + " scale has to be finite and "
          "positive, minimum not greater than maximum!");
      }
    };

    const auto& randomization = settings.randomization;
    checkScales(randomization.minimumBaseMassScale, randomization.maximumBaseMassScale, "base mass");
    checkNotNegative(randomization.maximumBaseComOffset, "Maximum base center of mass offset");
    checkScales(randomization.minimumLinkMassScale, randomization.maximumLinkMassScale, "link mass");
    checkNotNegative(randomization.maximumLinkComOffset, "Maximum link center of mass offset");
    checkScales(randomization.minimumFrictionScale, randomization.maximumFrictionScale, "friction");
    checkScales(randomization.minimumMotorStrengthScale, randomization.maximumMotorStrengthScale, "motor strength");
    checkScales(randomization.minimumJointDampingScale, randomization.maximumJointDampingScale, "joint damping");
    checkScales(randomization.minimumJointFrictionScale, randomization.maximumJointFrictionScale, "joint friction");

    checkNotNegative(settings.contactForceThreshold, "Contact force threshold");
    checkNotNegative(settings.terrainMapMargin, "Terrain map margin");
    if(!std::isfinite(settings.terrainMapResolution) || !(settings.terrainMapResolution > 0.0))
    {
      throw std::invalid_argument("[MujocoSimulatorSettings]: Terrain map resolution has to be finite and "
        "positive!");
    }
    for(const scalar_t threshold: {settings.terrainPlanePatchErrorThreshold, settings.terrainPlaneFitDistanceThreshold,
      settings.terrainRansacDistanceThreshold})
    {
      if(!std::isfinite(threshold) || !(threshold > 0.0))
      {
        throw std::invalid_argument("[MujocoSimulatorSettings]: Thresholds of the terrain plane segmentation have "
          "to be finite and positive!");
      }
    }
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  MujocoSimulatorSettings loadMujocoSimulatorSettings(const std::string& filename,
    const std::string& fieldName, bool verbose)
  {
    boost::property_tree::ptree pt;
    boost::property_tree::read_info(filename, pt);

    if(verbose)
    {
      std::cerr << "\n #### Legged Locomotion RL MuJoCo Simulator Settings:";
      std::cerr << "\n #### =============================================================================\n";
    }

    MujocoSimulatorSettings settings;

    // Every value is required
    const auto load = [&](const std::string& name, auto& value)
    {
      const std::string key = fieldName + "." + name;
      if(!pt.get_child_optional(key))
      {
        throw std::invalid_argument("[MujocoSimulatorSettings]: " + key + " must be set!");
      }
      loadData::loadPtreeValue(pt, value, key, verbose);
    };

    // Block of every joint (joint name of the robot model) with its gains
    const std::string jointGainsName = fieldName + ".jointGains";
    const auto jointGains = pt.get_child_optional(jointGainsName);
    if(!jointGains)
    {
      throw std::invalid_argument("[MujocoSimulatorSettings]: " + jointGainsName + " must be set!");
    }
    for(const auto& joint: *jointGains)
    {
      const std::string& jointName = joint.first;
      if(settings.jointGains.count(jointName) > 0)
      {
        throw std::invalid_argument("[MujocoSimulatorSettings]: " + jointGainsName + "." + jointName
          + " is set more than once!");
      }
      MujocoSimulatorSettings::JointGains gains;
      load("jointGains." + jointName + ".positionGain", gains.position);
      load("jointGains." + jointName + ".velocityGain", gains.velocity);
      settings.jointGains[jointName] = gains;
    }

    // Required block with required (possibly empty) lists of transmissions
    settings.jointTransmissions = floating_base_model::loadJointTransmissionsSettings(filename,
      fieldName + ".jointTransmissions", verbose);

    load("contactForceThreshold", settings.contactForceThreshold);
    load("terrainMapResolution", settings.terrainMapResolution);
    load("terrainMapMargin", settings.terrainMapMargin);
    load("terrainPlanePatchErrorThreshold", settings.terrainPlanePatchErrorThreshold);
    load("terrainPlaneFitDistanceThreshold", settings.terrainPlaneFitDistanceThreshold);
    load("terrainRansacDistanceThreshold", settings.terrainRansacDistanceThreshold);

    auto& randomization = settings.randomization;
    load("randomization.minimumBaseMassScale", randomization.minimumBaseMassScale);
    load("randomization.maximumBaseMassScale", randomization.maximumBaseMassScale);
    load("randomization.maximumBaseComOffset", randomization.maximumBaseComOffset);
    load("randomization.minimumLinkMassScale", randomization.minimumLinkMassScale);
    load("randomization.maximumLinkMassScale", randomization.maximumLinkMassScale);
    load("randomization.maximumLinkComOffset", randomization.maximumLinkComOffset);
    load("randomization.minimumFrictionScale", randomization.minimumFrictionScale);
    load("randomization.maximumFrictionScale", randomization.maximumFrictionScale);
    load("randomization.minimumMotorStrengthScale", randomization.minimumMotorStrengthScale);
    load("randomization.maximumMotorStrengthScale", randomization.maximumMotorStrengthScale);
    load("randomization.minimumJointDampingScale", randomization.minimumJointDampingScale);
    load("randomization.maximumJointDampingScale", randomization.maximumJointDampingScale);
    load("randomization.minimumJointFrictionScale", randomization.minimumJointFrictionScale);
    load("randomization.maximumJointFrictionScale", randomization.maximumJointFrictionScale);

    checkMujocoSimulatorSettings(settings);

    if(verbose)
    {
      std::cerr << " #### =============================================================================" <<
      std::endl;
    }

    return settings;
  }
} // namespace legged_locomotion_rl
