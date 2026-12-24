#include <legged_locomotion_mpc/locomotion/GaitDynamicPhaseController.hpp>

#include <algorithm>
#include <iostream>

#include <ocs2_core/misc/Numerics.h>

#include <legged_locomotion_mpc/common/Utils.hpp>
#include <legged_locomotion_mpc/locomotion/GaitCommon.hpp>

namespace legged_locomotion_mpc
{
  namespace locomotion
  {
    using namespace ocs2;

    GaitDynamicPhaseController::GaitDynamicPhaseController(scalar_t initTime,
      const GaitStaticParameters& staticParams,
      const GaitDynamicParameters& initDynamicParams)
        : staticParams_(staticParams)
    {
      // Allocate memory in advance 
      eventTimes_.reserve(Definitions::DEFAULT_BUFFER_SIZE);
      dynamicParamsVec_.reserve(Definitions::DEFAULT_BUFFER_SIZE);
      cachedPhase_.reserve(Definitions::DEFAULT_BUFFER_SIZE);
      startPhaseOffsets_.reserve(Definitions::DEFAULT_BUFFER_SIZE);
      phaseOffsetRates_.reserve(Definitions::DEFAULT_BUFFER_SIZE);
      
      eventTimes_.push_back(initTime);
      dynamicParamsVec_.push_back(initDynamicParams);
      cachedPhase_.push_back(staticParams.initPhase);
      startPhaseOffsets_.push_back(initDynamicParams.phaseOffsets);
      phaseOffsetRates_.push_back(0.0);
    }

    size_t GaitDynamicPhaseController::getSegmentIndex(scalar_t time) const
    {
      assert(time >= eventTimes_.front());

      if(numerics::almost_eq(time, eventTimes_.front(), SCALAR_EPSILON)) return 0;

      // Find index of time larger that query time
      // - SCALAR_EPSILON -> Compatibility with ModeSchedule
      return utils::findIndexInTimeArray(eventTimes_, time - SCALAR_EPSILON) - 1;
    }

    std::vector<scalar_t> GaitDynamicPhaseController::getPhaseOffsetsInSegment(size_t index,
      scalar_t time) const
    {
      const auto& targetOffsets = dynamicParamsVec_[index].phaseOffsets;
      const scalar_t rate = phaseOffsetRates_[index];
      if(rate <= 0.0) return targetOffsets;

      const auto& startOffsets = startPhaseOffsets_[index];
      const scalar_t maximumChange = rate * std::max(0.0, time - eventTimes_[index]);

      std::vector<scalar_t> offsets(targetOffsets.size());
      for(size_t i = 0; i < offsets.size(); ++i)
      {
        const scalar_t difference = getShortestPhaseDifference(startOffsets[i], targetOffsets[i]);
        offsets[i] = std::abs(difference) <= maximumChange ? targetOffsets[i] :
          normalizePhase(startOffsets[i] + std::copysign(maximumChange, difference));
      }
      return offsets;
    }

    std::vector<scalar_t> GaitDynamicPhaseController::getPhaseOffsetsAtTime(scalar_t time) const
    {
      return getPhaseOffsetsInSegment(getSegmentIndex(time), time);
    }

    scalar_t GaitDynamicPhaseController::getPhaseOffsetsTransitionEndTime() const
    {
      const size_t index = eventTimes_.size() - 1;
      const scalar_t rate = phaseOffsetRates_[index];
      if(rate <= 0.0) return eventTimes_[index];

      scalar_t maximumDifference = 0.0;
      const auto& targetOffsets = dynamicParamsVec_[index].phaseOffsets;
      for(size_t i = 0; i < targetOffsets.size(); ++i)
      {
        maximumDifference = std::max(maximumDifference,
          std::abs(getShortestPhaseDifference(startPhaseOffsets_[index][i], targetOffsets[i])));
      }
      return eventTimes_[index] + maximumDifference / rate;
    }

    scalar_t GaitDynamicPhaseController::getLastPhaseOffsetRate() const
    {
      return phaseOffsetRates_.back();
    }

    std::vector<scalar_t> GaitDynamicPhaseController::getPhasesAtTime(scalar_t time) const
    {
      const size_t index = getSegmentIndex(time);

      const auto frequency = dynamicParamsVec_[index].steppingFrequency;
      const scalar_t basePhase = cachedPhase_[index] + (time - eventTimes_[index]) * frequency;
      const auto offsets = getPhaseOffsetsInSegment(index, time);

      std::vector<scalar_t> returnPhases(staticParams_.endEffectorNumber);
      returnPhases[0] = normalizePhase(basePhase);
      for(size_t i = 1; i < staticParams_.endEffectorNumber; ++i)
      {
        returnPhases[i] = normalizePhase(basePhase + offsets[i - 1]);
      }
      return returnPhases;
    }

    contact_flags_t GaitDynamicPhaseController::getContactFlagsAtTime(scalar_t time) const
    {
      const size_t index = getSegmentIndex(time);

      const auto frequency = dynamicParamsVec_[index].steppingFrequency;
      const scalar_t basePhase = cachedPhase_[index] + (time - eventTimes_[index]) * frequency;
      const auto offsets = getPhaseOffsetsInSegment(index, time);
      const scalar_t swingRatio = dynamicParamsVec_[index].swingRatio;

      // - SCALAR_EPSILON -> Compatibility with ModeSchedule
      contact_flags_t returnFlags(staticParams_.endEffectorNumber);
      returnFlags[0] = normalizePhase(basePhase - SCALAR_EPSILON) >= swingRatio;
      for(size_t i = 1; i < staticParams_.endEffectorNumber; ++i)
      {
        returnFlags[i] = normalizePhase(basePhase + offsets[i - 1] - SCALAR_EPSILON) >= swingRatio;
      }
      return returnFlags;
    }

    const GaitDynamicParameters& GaitDynamicPhaseController::getDynamicParametersAtTime(
      scalar_t time) const
    {
      assert(time >= eventTimes_.front());

      if(numerics::almost_eq(time, eventTimes_.front(), SCALAR_EPSILON))
      {
        return dynamicParamsVec_.front();
      }

      // Find index of time larger that query time
      const size_t index = utils::findIndexInTimeArray(eventTimes_, time);

      return dynamicParamsVec_[index - 1];
    }

    scalar_t GaitDynamicPhaseController::getBasePhaseAfterTime(scalar_t time) const
    {
      assert(time >= eventTimes_.front());

      // Index of first segment starting at (or almost at) or after query time
      size_t index = utils::findIndexInTimeArray(eventTimes_, time);

      // Segment starting at query time is used, otherwise segment before query time
      if(index == eventTimes_.size() || !numerics::almost_eq(eventTimes_[index], time, SCALAR_EPSILON))
      {
        index -= 1;
      }

      const auto frequency = dynamicParamsVec_[index].steppingFrequency;
      return normalizePhase(cachedPhase_[index] + (time - eventTimes_[index]) * frequency);
    }

    void GaitDynamicPhaseController::remove(scalar_t time)
    {
      // Find index of time larger that query time
     const size_t index = utils::findIndexInTimeArray(eventTimes_, time);

      if(index == 0) return;

      // delete the old time and frequency values to time smaller than query time
      eventTimes_.erase(eventTimes_.begin(), eventTimes_.begin() + index - 1);
      dynamicParamsVec_.erase(dynamicParamsVec_.begin(), dynamicParamsVec_.begin() + index - 1);
      cachedPhase_.erase(cachedPhase_.begin(), cachedPhase_.begin() + index - 1);
      startPhaseOffsets_.erase(startPhaseOffsets_.begin(), startPhaseOffsets_.begin() + index - 1);
      phaseOffsetRates_.erase(phaseOffsetRates_.begin(), phaseOffsetRates_.begin() + index - 1);
    }

    void GaitDynamicPhaseController::update(scalar_t newTime,
      const GaitDynamicParameters& newDynamicParams)
    {
      updateWithPhaseOffsetRate(newTime, newDynamicParams, 0.0);
    }

    void GaitDynamicPhaseController::updateWithPhaseOffsetRate(scalar_t newTime,
      const GaitDynamicParameters& newDynamicParams, scalar_t phaseOffsetRate)
    {
      assert(newTime > eventTimes_.back());

      // Phases and offsets are continuous (offsets of the last segment at new time)
      const size_t lastIndex = eventTimes_.size() - 1;
      const scalar_t newCachedPhase = normalizePhase(cachedPhase_.back() +
        (newTime - eventTimes_.back()) * dynamicParamsVec_.back().steppingFrequency);
      auto startOffsets = getPhaseOffsetsInSegment(lastIndex, newTime);

      eventTimes_.push_back(newTime);
      dynamicParamsVec_.push_back(newDynamicParams);
      cachedPhase_.push_back(newCachedPhase);
      startPhaseOffsets_.push_back(std::move(startOffsets));
      phaseOffsetRates_.push_back(std::max(0.0, phaseOffsetRate));
    }

    void GaitDynamicPhaseController::update(scalar_t newTime,
      const GaitDynamicParameters& newDynamicParams, scalar_t newBasePhase)
    {
      assert(newTime > eventTimes_.back());

      eventTimes_.push_back(newTime);
      dynamicParamsVec_.push_back(newDynamicParams);
      cachedPhase_.push_back(normalizePhase(newBasePhase));
      startPhaseOffsets_.push_back(newDynamicParams.phaseOffsets);
      phaseOffsetRates_.push_back(0.0);
    }
  }
}