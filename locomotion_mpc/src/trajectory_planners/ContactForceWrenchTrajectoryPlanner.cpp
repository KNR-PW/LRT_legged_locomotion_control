#include <legged_locomotion_mpc/trajectory_planners/ContactForceWrenchTrajectoryPlanner.hpp>

#include <legged_locomotion_mpc/locomotion/GaitCommon.hpp>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

#include <boost/property_tree/info_parser.hpp>
#include <boost/property_tree/ptree.hpp>

#include <ocs2_core/NumericTraits.h>
#include <ocs2_core/misc/LoadData.h>

namespace legged_locomotion_mpc
{
  namespace planners
  {
    using namespace ocs2;
    using namespace floating_base_model;
    using namespace access_helper_functions;

    namespace
    {
      // Half cosine from 0 (elapsed = 0) to 1 (elapsed >= duration)
      scalar_t ramp(scalar_t elapsed, scalar_t duration)
      {
        if(elapsed >= duration) return 1.0;
        if(elapsed <= 0.0) return 0.0;
        return 0.5 - 0.5 * std::cos(M_PI * elapsed / duration);
      }
    } // namespace

    ContactForceWrenchTrajectoryPlanner::ContactForceWrenchTrajectoryPlanner(
      const PinocchioWeightCompensator& weightCompensator, Settings settings): 
      weightCompensator_(weightCompensator), settings_(std::move(settings))
    {
      if(!std::isfinite(settings_.forceRampDuration) || settings_.forceRampDuration < 0.0)
      {
        throw std::invalid_argument("[ContactForceWrenchTrajectoryPlanner]: Force ramp duration smaller than 0.0 "
          "or not finite!");
      }
    }

    std::vector<scalar_t> ContactForceWrenchTrajectoryPlanner::getLoadFactors(const ModeSchedule& modeSchedule,
      scalar_t time, size_t endEffectorNumber, scalar_t rampDuration)
    {
      const auto& eventTimes = modeSchedule.eventTimes;
      const auto& modeSequence = modeSchedule.modeSequence;

      // Mode modeSequence[k] is active between eventTimes[k - 1] and eventTimes[k]
      const size_t currentIndex = utils::findIndexInTimeArray(eventTimes, time);
      const auto inContact = [&](size_t modeIndex, size_t i) -> bool
      {
        return locomotion::modeNumber2ContactFlags(modeSequence[modeIndex])[i];
      };

      std::vector<scalar_t> factors(endEffectorNumber, 0.0);
      for(size_t i = 0; i < endEffectorNumber; ++i)
      {
        if(!inContact(currentIndex, i)) continue;

        if(!(rampDuration > 0.0))
        {
          factors[i] = 1.0;
          continue;
        }

        // Last touchdown (event after a mode without contact) and next liftoff
        scalar_t touchdownTime = -std::numeric_limits<scalar_t>::infinity();
        for(size_t k = currentIndex; k > 0; --k)
        {
          if(!inContact(k - 1, i))
          {
            touchdownTime = eventTimes[k - 1];
            break;
          }
        }

        scalar_t liftoffTime = std::numeric_limits<scalar_t>::infinity();
        for(size_t k = currentIndex + 1; k < modeSequence.size(); ++k)
        {
          if(!inContact(k, i))
          {
            liftoffTime = eventTimes[k - 1];
            break;
          }
        }

        factors[i] = std::min(ramp(time - touchdownTime, rampDuration), ramp(liftoffTime - time, rampDuration));
      }
      return factors;
    }

    void ContactForceWrenchTrajectoryPlanner::updateTargetTrajectory(
      const ModeSchedule& modeSchedule, TargetTrajectories& targetTrajectories)
    {
      const auto& info = weightCompensator_.getInfo();
      const size_t endEffectorNumber = info.numThreeDofContacts + info.numSixDofContacts;
      const size_t referenceSize = targetTrajectories.timeTrajectory.size();

      const auto& timeTrajectory = targetTrajectories.timeTrajectory;
      const auto& stateTrajectory = targetTrajectories.stateTrajectory;
      auto& inputTrajectory = targetTrajectories.inputTrajectory;

      const auto& eventTimes = modeSchedule.eventTimes;
      const auto& modeSequence = modeSchedule.modeSequence;

      for(size_t k = 0; k < referenceSize; ++k)
      {
        const scalar_t time = timeTrajectory[k];
        vector_t& input = inputTrajectory[k];

        // Weight compensation of the end effectors in contact
        const contact_flags_t flags = locomotion::modeNumber2ContactFlags(
          modeSequence[utils::findIndexInTimeArray(eventTimes, time)]);
        weightCompensator_.appendInput(stateTrajectory[k], input, flags);

        if(!(settings_.forceRampDuration > 0.0)) continue;

        // Loads are scaled by the ramp factors, total vertical force stays the same
        const std::vector<scalar_t> factors = getLoadFactors(modeSchedule, time, endEffectorNumber,
          settings_.forceRampDuration);

        scalar_t totalForce = 0.0;
        scalar_t scaledForce = 0.0;
        for(size_t i = 0; i < endEffectorNumber; ++i)
        {
          const scalar_t verticalForce = getContactForces(input, i, info).z();
          totalForce += verticalForce;
          scaledForce += factors[i] * verticalForce;
        }

        // All end effectors in contact at the start of their ramps (e.g. touchdown after flight): no scaling
        if(!(scaledForce > numeric_traits::limitEpsilon<scalar_t>())) continue;

        const scalar_t normalization = totalForce / scaledForce;
        for(size_t i = 0; i < info.numThreeDofContacts; ++i)
        {
          getContactForces(input, i, info) *= factors[i] * normalization;
        }
        for(size_t i = info.numThreeDofContacts; i < endEffectorNumber; ++i)
        {
          getContactWrenches(input, i, info) *= factors[i] * normalization;
        }
      }
    }

    ContactForceWrenchTrajectoryPlanner::Settings loadContactForceWrenchPlannerSettings(
      const std::string& filename, const std::string& fieldName, bool verbose)
    {
      boost::property_tree::ptree pt;
      boost::property_tree::read_info(filename, pt);

      if(verbose)
      {
        std::cerr << "\n #### Legged Locomotion MPC Contact Force Wrench Planner Settings:";
        std::cerr << "\n #### =============================================================================\n";
      }

      ContactForceWrenchTrajectoryPlanner::Settings settings;

      // Required (0.0: no ramps)
      const std::string rampName = fieldName + ".forceRampDuration";
      if(!pt.get_child_optional(rampName))
      {
        throw std::invalid_argument("[ContactForceWrenchTrajectoryPlanner]: " + rampName
          + " must be set (0.0: no ramps)!");
      }
      loadData::loadPtreeValue(pt, settings.forceRampDuration, rampName, verbose);
      if(!std::isfinite(settings.forceRampDuration) || settings.forceRampDuration < 0.0)
      {
        throw std::invalid_argument("[ContactForceWrenchTrajectoryPlanner]: Force ramp duration smaller than 0.0 "
          "or not finite!");
      }

      if(verbose)
      {
        std::cerr << " #### =============================================================================" <<
        std::endl;
      }

      return settings;
    }
  } // namespace planners
} // namespace legged_locomotion_mp