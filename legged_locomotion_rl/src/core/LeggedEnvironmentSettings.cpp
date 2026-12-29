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

#include <legged_locomotion_rl/core/LeggedEnvironmentSettings.hpp>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>

#include <boost/property_tree/info_parser.hpp>
#include <boost/property_tree/ptree.hpp>

#include <ocs2_core/misc/LoadData.h>

namespace legged_locomotion_rl
{
  using namespace ocs2;

  namespace
  {
    bool isFinite(scalar_t value)
    {
      return std::isfinite(value);
    }

    void checkRange(scalar_t minimum, scalar_t maximum, const std::string& name)
    {
      if(!isFinite(minimum) || !isFinite(maximum) || minimum > maximum)
      {
        throw std::invalid_argument("[LeggedEnvironmentSettings]: Range of " + name + " is not finite or minimum is "
          "greater than maximum!");
      }
    }

    void checkNotNegative(scalar_t value, const std::string& name)
    {
      if(!isFinite(value) || value < 0.0)
      {
        throw std::invalid_argument("[LeggedEnvironmentSettings]: " + name + " has to be finite and not negative!");
      }
    }

    void checkPositive(scalar_t value, const std::string& name)
    {
      if(!isFinite(value) || !(value > 0.0))
      {
        throw std::invalid_argument("[LeggedEnvironmentSettings]: " + name + " has to be finite and positive!");
      }
    }

    void checkProbability(scalar_t value, const std::string& name)
    {
      if(!isFinite(value) || value < 0.0 || value > 1.0)
      {
        throw std::invalid_argument("[LeggedEnvironmentSettings]: " + name + " has to be in [0, 1]!");
      }
    }
  } // namespace

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  void checkLeggedEnvironmentSettings(const LeggedEnvironmentSettings& settings)
  {
    checkPositive(settings.decisionPeriod, "Decision period");
    checkNotNegative(settings.settleDuration, "Settle duration");

    checkPositive(settings.initialBaseHeight, "Initial base height");
    if(settings.initialJointPositions.empty())
    {
      throw std::invalid_argument("[LeggedEnvironmentSettings]: Initial joint positions are empty!");
    }
    for(const auto& [jointName, position]: settings.initialJointPositions)
    {
      if(!isFinite(position))
      {
        throw std::invalid_argument("[LeggedEnvironmentSettings]: Initial position of " + jointName
          + " is not finite!");
      }
    }
    checkNotNegative(settings.initialJointPositionNoise, "Initial joint position noise");

    checkRange(settings.minimumHeadingVelocity, settings.maximumHeadingVelocity, "heading velocity");
    checkRange(settings.minimumLateralVelocity, settings.maximumLateralVelocity, "lateral velocity");
    checkRange(settings.minimumYawRate, settings.maximumYawRate, "yaw rate");
    checkRange(settings.minimumCommandDuration, settings.maximumCommandDuration, "command duration");
    checkPositive(settings.minimumCommandDuration, "Minimum command duration");
    checkProbability(settings.zeroCommandProbability, "Zero command probability");
    checkPositive(settings.maximumHeadingAcceleration, "Maximum heading acceleration");
    checkPositive(settings.maximumLateralAcceleration, "Maximum lateral acceleration");
    checkPositive(settings.maximumYawAcceleration, "Maximum yaw acceleration");

    checkRange(settings.minimumTimeBetweenPushes, settings.maximumTimeBetweenPushes, "time between pushes");
    checkNotNegative(settings.minimumTimeBetweenPushes, "Minimum time between pushes");
    checkProbability(settings.shortPushProbability, "Short push probability");
    checkRange(settings.minimumShortPushForce, settings.maximumShortPushForce, "short push force");
    checkNotNegative(settings.minimumShortPushForce, "Minimum short push force");
    checkRange(settings.minimumShortPushDuration, settings.maximumShortPushDuration, "short push duration");
    checkPositive(settings.minimumShortPushDuration, "Minimum short push duration");
    checkRange(settings.minimumLongPushForce, settings.maximumLongPushForce, "long push force");
    checkNotNegative(settings.minimumLongPushForce, "Minimum long push force");
    checkRange(settings.minimumLongPushDuration, settings.maximumLongPushDuration, "long push duration");
    checkPositive(settings.minimumLongPushDuration, "Minimum long push duration");

    checkRange(settings.minimumSteppingFrequency, settings.maximumSteppingFrequency, "stepping frequency");
    checkNotNegative(settings.minimumSteppingFrequency, "Minimum stepping frequency");
    checkRange(settings.minimumSwingRatio, settings.maximumSwingRatio, "swing ratio");
    if(settings.minimumSwingRatio < 0.0 || settings.maximumSwingRatio > 1.0)
    {
      throw std::invalid_argument("[LeggedEnvironmentSettings]: Swing ratio range has to be in [0, 1]!");
    }
    checkRange(settings.minimumSwingHeight, settings.maximumSwingHeight, "swing height");
    checkRange(settings.minimumSwingMidpointPhase, settings.maximumSwingMidpointPhase, "swing midpoint phase");
    checkRange(settings.minimumTangentialProgress, settings.maximumTangentialProgress, "tangential progress");
    checkRange(settings.minimumTangentialVelocityFactor, settings.maximumTangentialVelocityFactor,
      "tangential velocity factor");
    checkNotNegative(settings.minimumSwingHeight, "Minimum swing height");
    if(!(settings.minimumSwingMidpointPhase > 0.0) || !(settings.maximumSwingMidpointPhase < 1.0))
    {
      throw std::invalid_argument("[LeggedEnvironmentSettings]: Swing midpoint phase range has to be in (0, 1)!");
    }
    if(settings.minimumTangentialProgress < 0.0 || settings.maximumTangentialProgress > 1.0)
    {
      throw std::invalid_argument("[LeggedEnvironmentSettings]: Tangential progress range has to be in [0, 1]!");
    }
    checkNotNegative(settings.minimumTangentialVelocityFactor, "Minimum tangential velocity factor");
    checkNotNegative(settings.maximumForce, "Maximum force");
    checkNotNegative(settings.maximumTorque, "Maximum torque");
    if(!isFinite(settings.phaseOffsetStep) || settings.phaseOffsetStep < 0.0 || settings.phaseOffsetStep > 0.5)
    {
      throw std::invalid_argument("[LeggedEnvironmentSettings]: Phase offset step has to be in [0, 0.5]!");
    }

    checkPositive(settings.linearVelocityScale, "Linear velocity scale");
    checkPositive(settings.angularVelocityScale, "Angular velocity scale");
    checkPositive(settings.jointVelocityScale, "Joint velocity scale");
    checkPositive(settings.jointTorqueScale, "Joint torque scale");
    checkPositive(settings.maximumTimeToContactSwitch, "Maximum time to contact switch");
    checkNotNegative(settings.linearVelocityObservationNoise, "Linear velocity observation noise");
    checkNotNegative(settings.angularVelocityObservationNoise, "Angular velocity observation noise");
    checkNotNegative(settings.gravityObservationNoise, "Gravity observation noise");
    checkNotNegative(settings.baseHeightObservationNoise, "Base height observation noise");
    checkNotNegative(settings.jointPositionObservationNoise, "Joint position observation noise");
    checkNotNegative(settings.jointVelocityObservationNoise, "Joint velocity observation noise");
    checkNotNegative(settings.terrainHeightObservationNoise, "Terrain height observation noise");
    checkPositive(settings.terrainHeightResolution, "Terrain height resolution");
    checkPositive(settings.maximumTerrainHeight, "Maximum terrain height");

    checkNotNegative(settings.linearVelocityWeight, "Linear velocity weight");
    checkNotNegative(settings.angularVelocityWeight, "Angular velocity weight");
    checkNotNegative(settings.energyWeight, "Energy weight");
    checkNotNegative(settings.torqueWeight, "Torque weight");
    checkNotNegative(settings.actionRateWeight, "Action rate weight");
    checkNotNegative(settings.terminationPenalty, "Termination penalty");
    if(!isFinite(settings.actionFilterFactor) || settings.actionFilterFactor < 0.0 ||
       !(settings.actionFilterFactor < 1.0))
    {
      throw std::invalid_argument("[LeggedEnvironmentSettings]: Action filter factor has to be in [0, 1)!");
    }
    checkNotNegative(settings.mpcDivergencePenalty, "MPC divergence penalty");

    checkNotNegative(settings.minimumBaseHeight, "Minimum base height");
    if(!isFinite(settings.maximumTilt) || !(settings.maximumTilt > 0.0) || settings.maximumTilt > M_PI)
    {
      throw std::invalid_argument("[LeggedEnvironmentSettings]: Maximum tilt has to be in (0, pi]!");
    }
    if(settings.maximumConsecutiveWbcFailures == 0)
    {
      throw std::invalid_argument("[LeggedEnvironmentSettings]: Maximum consecutive WBC failures has to be positive!");
    }
    if(settings.maximumConsecutiveMpcDivergences == 0)
    {
      throw std::invalid_argument("[LeggedEnvironmentSettings]: Maximum consecutive MPC divergences has to be "
        "positive!");
    }
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  LeggedEnvironmentSettings loadLeggedEnvironmentSettings(const std::string& filename,
    const std::string& fieldName, bool verbose)
  {
    boost::property_tree::ptree pt;
    boost::property_tree::read_info(filename, pt);

    if(verbose)
    {
      std::cerr << "\n #### Legged Locomotion RL Environment Settings:";
      std::cerr << "\n #### =============================================================================\n";
    }

    LeggedEnvironmentSettings settings;

    // Every value is required
    const auto load = [&](const std::string& name, auto& value)
    {
      const std::string key = fieldName + "." + name;
      if(!pt.get_child_optional(key))
      {
        throw std::invalid_argument("[LeggedEnvironmentSettings]: " + key + " must be set!");
      }
      loadData::loadPtreeValue(pt, value, key, verbose);
    };

    load("decisionPeriod", settings.decisionPeriod);
    load("settleDuration", settings.settleDuration);

    load("initialBaseHeight", settings.initialBaseHeight);

    // Block of every joint (joint name of the robot model) with its position
    const std::string jointPositionsName = fieldName + ".initialJointPositions";
    const auto jointPositions = pt.get_child_optional(jointPositionsName);
    if(!jointPositions)
    {
      throw std::invalid_argument("[LeggedEnvironmentSettings]: " + jointPositionsName + " must be set!");
    }
    for(const auto& joint: *jointPositions)
    {
      const std::string& jointName = joint.first;
      if(settings.initialJointPositions.count(jointName) > 0)
      {
        throw std::invalid_argument("[LeggedEnvironmentSettings]: " + jointPositionsName + "." + jointName
          + " is set more than once!");
      }
      scalar_t position = 0.0;
      load("initialJointPositions." + jointName + ".position", position);
      settings.initialJointPositions[jointName] = position;
    }
    load("initialJointPositionNoise", settings.initialJointPositionNoise);

    load("minimumHeadingVelocity", settings.minimumHeadingVelocity);
    load("maximumHeadingVelocity", settings.maximumHeadingVelocity);
    load("minimumLateralVelocity", settings.minimumLateralVelocity);
    load("maximumLateralVelocity", settings.maximumLateralVelocity);
    load("minimumYawRate", settings.minimumYawRate);
    load("maximumYawRate", settings.maximumYawRate);
    load("minimumCommandDuration", settings.minimumCommandDuration);
    load("maximumCommandDuration", settings.maximumCommandDuration);
    load("zeroCommandProbability", settings.zeroCommandProbability);
    load("maximumHeadingAcceleration", settings.maximumHeadingAcceleration);
    load("maximumLateralAcceleration", settings.maximumLateralAcceleration);
    load("maximumYawAcceleration", settings.maximumYawAcceleration);

    load("minimumTimeBetweenPushes", settings.minimumTimeBetweenPushes);
    load("maximumTimeBetweenPushes", settings.maximumTimeBetweenPushes);
    load("shortPushProbability", settings.shortPushProbability);
    load("minimumShortPushForce", settings.minimumShortPushForce);
    load("maximumShortPushForce", settings.maximumShortPushForce);
    load("minimumShortPushDuration", settings.minimumShortPushDuration);
    load("maximumShortPushDuration", settings.maximumShortPushDuration);
    load("minimumLongPushForce", settings.minimumLongPushForce);
    load("maximumLongPushForce", settings.maximumLongPushForce);
    load("minimumLongPushDuration", settings.minimumLongPushDuration);
    load("maximumLongPushDuration", settings.maximumLongPushDuration);

    load("minimumSteppingFrequency", settings.minimumSteppingFrequency);
    load("maximumSteppingFrequency", settings.maximumSteppingFrequency);
    load("minimumSwingRatio", settings.minimumSwingRatio);
    load("maximumSwingRatio", settings.maximumSwingRatio);
    load("minimumSwingHeight", settings.minimumSwingHeight);
    load("maximumSwingHeight", settings.maximumSwingHeight);
    load("minimumSwingMidpointPhase", settings.minimumSwingMidpointPhase);
    load("maximumSwingMidpointPhase", settings.maximumSwingMidpointPhase);
    load("minimumTangentialProgress", settings.minimumTangentialProgress);
    load("maximumTangentialProgress", settings.maximumTangentialProgress);
    load("minimumTangentialVelocityFactor", settings.minimumTangentialVelocityFactor);
    load("maximumTangentialVelocityFactor", settings.maximumTangentialVelocityFactor);
    load("maximumForce", settings.maximumForce);
    load("maximumTorque", settings.maximumTorque);
    load("phaseOffsetStep", settings.phaseOffsetStep);

    load("linearVelocityScale", settings.linearVelocityScale);
    load("angularVelocityScale", settings.angularVelocityScale);
    load("jointVelocityScale", settings.jointVelocityScale);
    load("jointTorqueScale", settings.jointTorqueScale);
    load("maximumTimeToContactSwitch", settings.maximumTimeToContactSwitch);
    load("linearVelocityObservationNoise", settings.linearVelocityObservationNoise);
    load("angularVelocityObservationNoise", settings.angularVelocityObservationNoise);
    load("gravityObservationNoise", settings.gravityObservationNoise);
    load("baseHeightObservationNoise", settings.baseHeightObservationNoise);
    load("jointPositionObservationNoise", settings.jointPositionObservationNoise);
    load("jointVelocityObservationNoise", settings.jointVelocityObservationNoise);
    load("terrainHeightObservationNoise", settings.terrainHeightObservationNoise);
    load("terrainHeightResolution", settings.terrainHeightResolution);
    load("maximumTerrainHeight", settings.maximumTerrainHeight);

    load("linearVelocityWeight", settings.linearVelocityWeight);
    load("angularVelocityWeight", settings.angularVelocityWeight);
    load("energyWeight", settings.energyWeight);
    load("torqueWeight", settings.torqueWeight);
    load("actionRateWeight", settings.actionRateWeight);
    load("terminationPenalty", settings.terminationPenalty);
    load("actionFilterFactor", settings.actionFilterFactor);
    load("mpcDivergencePenalty", settings.mpcDivergencePenalty);

    load("minimumBaseHeight", settings.minimumBaseHeight);
    load("maximumTilt", settings.maximumTilt);
    load("maximumConsecutiveWbcFailures", settings.maximumConsecutiveWbcFailures);
    load("maximumConsecutiveMpcDivergences", settings.maximumConsecutiveMpcDivergences);

    checkLeggedEnvironmentSettings(settings);

    if(verbose)
    {
      std::cerr << " #### =============================================================================" <<
      std::endl;
    }

    return settings;
  }
} // namespace legged_locomotion_rl
