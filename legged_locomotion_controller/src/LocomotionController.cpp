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

#include <legged_locomotion_controller/LocomotionController.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iterator>
#include <limits>
#include <mutex>
#include <stdexcept>
#include <type_traits>

#include <ocs2_core/control/FeedforwardController.h>
#include <ocs2_ddp/GaussNewtonDDP_MPC.h>
#include <ocs2_mpc/MPC_BASE.h>
#include <ocs2_mpc/MPC_MRT_Interface.h>
#include <ocs2_mpc/MPC_Settings.h>
#include <ocs2_mpc/SystemObservation.h>
#include <ocs2_oc/oc_data/PerformanceIndex.h>
#include <ocs2_pinocchio_interface/PinocchioInterface.h>
#include <ocs2_sqp/SqpMpc.h>

#include <terrain_model/core/TerrainModel.hpp>
#include <terrain_model/core/TerrainPlane.hpp>
#include <terrain_model/planar_model/PlanarTerrainModel.hpp>

#include <floating_base_model/AccessHelperFunctions.hpp>
#include <floating_base_model/FactoryFunctions.hpp>
#include <floating_base_model/FloatingBaseModelInfo.hpp>
#include <floating_base_model/JointTransmissions.hpp>
#include <floating_base_model/QuaterionEulerTransforms.hpp>

#include <legged_locomotion_mpc/common/ModelSettings.hpp>
#include <legged_locomotion_mpc/common/MpcSolutionMonitor.hpp>
#include <legged_locomotion_mpc/common/Utils.hpp>
#include <legged_locomotion_mpc/locomotion/GaitCommon.hpp>
#include <legged_locomotion_mpc/locomotion/GaitParameters.hpp>
#include <legged_locomotion_mpc/locomotion/SwingTrajectoryPlanner.hpp>
#include <legged_locomotion_mpc/robot_interface/LeggedInterface.hpp>
#include <legged_locomotion_mpc/trajectory_planners/BaseTrajectoryPlanner.hpp>

#include <legged_whole_body_control/ContactFlagsFusion.hpp>
#include <legged_whole_body_control/MpcPolicyEvaluator.hpp>
#include <legged_whole_body_control/WeightedWbc.hpp>

namespace legged_locomotion_controller
{
  using namespace ocs2;
  using namespace floating_base_model;
  using namespace legged_locomotion_mpc;
  using legged_whole_body_control::ContactFlagsFusion;
  using legged_whole_body_control::MpcPolicyEvaluator;
  using legged_whole_body_control::WeightedWbc;

  // Explicit aliases, namespaces with these names could exist in more than one library
  namespace access = floating_base_model::access_helper_functions;
  namespace euler = ::quaterion_euler_transforms;
  namespace locomotion = legged_locomotion_mpc::locomotion;
  namespace planners = legged_locomotion_mpc::planners;
  namespace mpc_utils = legged_locomotion_mpc::utils;

  // The header does not include the MPC and WBC, contact flags have to be the same type
  static_assert(std::is_same<contact_flags_t, legged_whole_body_control::contact_flags_t>::value,
    "Contact flags of the controller and the WBC differ");
  static_assert(std::is_same<contact_flags_t, legged_locomotion_mpc::contact_flags_t>::value,
    "Contact flags of the controller and the MPC differ");

  namespace
  {
    // Times closer than this are equal (sums of periods)
    constexpr scalar_t timeEpsilon = 1e-9;

    constexpr scalar_t infinity = std::numeric_limits<scalar_t>::infinity();

    constexpr scalar_t notANumber = std::numeric_limits<scalar_t>::quiet_NaN();

    // Creation and destruction of MPC interfaces (CppAD models of ocs2) is not thread safe, controllers in parallel
    // threads (e.g. learning environments) are reset one after another
    std::mutex resetMutex;
  } // namespace

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  struct LocomotionController::Impl
  {
    // Policy waiting for its delay
    struct PendingPolicy
    {
      scalar_t availableTime = 0.0;
      std::unique_ptr<PrimalSolution> policy;
      std::unique_ptr<CommandData> command;
      std::unique_ptr<PerformanceIndex> performanceIndices;
      std::vector<std::vector<legged_whole_body_control::vector3_t>> terrainNormals;
      std::vector<std::vector<PlannedFoothold>> touchdowns;
    };

    explicit Impl(Settings settings);

    ~Impl();

    void reset(const Observation& observation, std::unique_ptr<terrain_model::TerrainModel> terrainModel);

    const Command& step(const Observation& observation);

    void setCommand(scalar_t headingVelocity, scalar_t lateralVelocity, scalar_t verticalVelocity,
      scalar_t yawRate);

    void setGait(const GaitParameters& parameters);

    void setSwingParameters(const SwingParameters& parameters);

    void setExternalWrench(const vector6_t& wrench);

    void setTerrain(std::unique_ptr<terrain_model::TerrainModel> terrainModel);

    // Throws when observation is invalid, does not change anything
    void checkObservation(const Observation& observation) const;

    // Valid observation to MPC state (Euler angles continuous with the previous state) and WBC input
    void updateState(const Observation& observation);

    // Footholds of the touchdowns of a new policy (from the references of its solve) of every end effector
    std::vector<std::vector<PlannedFoothold>> getPlannedTouchdowns(const PrimalSolution& policy) const;

    // Solves the MPC once, queues a valid policy for the WBC delay after its observation.
    // False if the solution diverged
    bool solveMpc(scalar_t delay);

    // Moves the newest policy that is available at time to the evaluator
    void updatePolicy(scalar_t time);

    void setStandingReference();

    void checkStarted() const;

    const Settings settings;

    // Loaded once
    ModelSettings modelSettings;
    locomotion::GaitStaticParameters gaitStaticParameters;
    legged_whole_body_control::WbcBase::Settings wbcSettings;
    WeightedWbc::Weights wbcWeights;
    std::unique_ptr<PinocchioInterface> pinocchioInterfacePtr;
    FloatingBaseModelInfo modelInfo;
    std::vector<std::string> jointNames;
    std::vector<std::string> endEffectorNames;
    size_t endEffectorNum = 0;
    contact_flags_t standingFlags;
    scalar_t wbcPeriod = 0.0;
    scalar_t mpcPeriod = 0.0;

    // Margin of the foot placement constraint of the MPC (swing_planner_static_settings.terrainMargin), regions of
    // planned footholds are without it
    scalar_t terrainMargin = 0.0;

    // MPC, created by reset()
    std::unique_ptr<LeggedInterface> leggedInterfacePtr;
    LeggedReferenceManager* referenceManagerPtr = nullptr;
    std::unique_ptr<MPC_BASE> mpcPtr;
    std::unique_ptr<MPC_MRT_Interface> mpcMrtPtr;
    MpcSolutionMonitor solutionMonitor;
    scalar_t nextMpcTime = 0.0;
    std::vector<PendingPolicy> pendingPolicies;
    MpcPerformance mpcPerformance;

    // Last valid MPC solution, times of the caller
    std::vector<scalar_t> mpcSolutionTimes;
    std::vector<vector_t> mpcSolutionStates;
    std::vector<vector_t> mpcSolutionInputs;

    // WBC, created by reset()
    std::unique_ptr<legged_whole_body_control::WbcBase> wbcPtr;
    std::unique_ptr<MpcPolicyEvaluator> policyEvaluatorPtr;
    std::unique_ptr<ContactFlagsFusion> contactFlagsFusionPtr;
    std::vector<scalar_t> timesToTouchdown;
    std::vector<scalar_t> timesToLiftOff;
    std::vector<legged_whole_body_control::vector3_t> terrainNormals;
    contact_flags_t plannedContactFlags;
    contact_flags_t contactFlags;
    // Search for the ground of the contact flags fusion (planned contact without measured contact)
    contact_flags_t searchFlags;
    std::vector<scalar_t> searchDurations;
    std::unique_ptr<PlannedFootholdSelector> footholdSelectorPtr;
    std::vector<vector3_t> desiredEndEffectorPositions;
    bool followingPolicy = false;
    size_t consecutiveWbcFailures = 0;

    // Time of reset() (times of MPC and WBC are relative to it) and of the last step
    bool started = false;
    bool stateInitialized = false;
    scalar_t startTime = 0.0;
    scalar_t lastTime = 0.0;

    // MPC observation (state, weight compensating input) and WBC measured input (joint velocities)
    SystemObservation observation;
    vector_t measuredInput;

    vector_t standingState, standingInput;
    vector_t previousDesiredState, previousDesiredInput;
    vector_t desiredState, desiredInput;
    vector_t nextDesiredState, nextDesiredInput;

    GaitParameters gaitParameters;
    vector6_t externalWrench = vector6_t::Zero();

    Command command;
  };

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  LocomotionController::Impl::Impl(Settings settingsToUse): settings(std::move(settingsToUse))
  {
    if(!std::isfinite(settings.policyTimeout) || !(settings.policyTimeout > 0.0))
    {
      throw std::invalid_argument("[LocomotionController]: Policy timeout has to be finite and positive!");
    }
    if(!std::isfinite(settings.maxDynamicsViolation) || settings.maxDynamicsViolation < 0.0)
    {
      throw std::invalid_argument("[LocomotionController]: Maximum dynamics violation has to be finite and "
        "not negative!");
    }
    if(!std::isfinite(settings.policyDelay) || settings.policyDelay < 0.0)
    {
      throw std::invalid_argument("[LocomotionController]: Policy delay has to be finite and not negative!");
    }
    if(settings.maxInitialSolves == 0)
    {
      throw std::invalid_argument("[LocomotionController]: Maximum number of initial solves has to be positive!");
    }

    // Not positive desired frequency: MPC as fast as possible, here in every step
    const auto mpcSettings = ocs2::mpc::loadSettings(settings.taskFile, "mpc", false);
    mpcPeriod = mpcSettings.mpcDesiredFrequency_ > 0.0 ? 1.0 / mpcSettings.mpcDesiredFrequency_ : 0.0;

    // A policy is used policyDelay after its start and replaced one MPC period later, it has to be valid
    // until then, otherwise the WBC would stand (silently) most of the time
    if(!(settings.policyDelay + mpcPeriod < settings.policyTimeout))
    {
      throw std::invalid_argument("[LocomotionController]: Policy delay + MPC period has to be smaller than "
        "policy timeout!");
    }

    modelSettings = loadModelSettings(settings.modelFile, "legged_model_settings", false);

    // Gait limits for validation, initial gait is loaded by reset()
    gaitStaticParameters = locomotion::loadGaitStaticParameters(settings.modelFile, modelSettings,
      "gait_static_settings", false);

    wbcSettings = legged_whole_body_control::loadWbcBaseSettings(settings.wbcFile, "wbc_base_settings", false);
    wbcWeights = legged_whole_body_control::loadWeightedWbcSettings(settings.wbcFile, "weighted_wbc_settings",
      false);

    // Policy of the MPC is used by the WBC, end effectors have to be the same and in the same order
    if(modelSettings.endEffectorThreeDofNames != wbcSettings.endEffectorThreeDofNames ||
       modelSettings.endEffectorSixDofNames != wbcSettings.endEffectorSixDofNames ||
       modelSettings.baseLinkName != wbcSettings.baseLinkName ||
       modelSettings.worldLinkName != wbcSettings.worldLinkName)
    {
      throw std::invalid_argument("[LocomotionController]: End effectors, base or world link of the MPC model "
        "file and the WBC file differ!");
    }

    // URDF is parsed once, WBC is created from this interface on every reset
    pinocchioInterfacePtr = std::make_unique<PinocchioInterface>(
      createPinocchioInterfaceFromUrdfFile(settings.urdfFile, wbcSettings.baseLinkName));
    modelInfo = createFloatingBaseModelInfo(*pinocchioInterfacePtr,
      wbcSettings.endEffectorThreeDofNames, wbcSettings.endEffectorSixDofNames);
    jointNames = getActuatedJointNames(pinocchioInterfacePtr->getModel());

    endEffectorNames = wbcSettings.endEffectorThreeDofNames;
    endEffectorNames.insert(endEffectorNames.end(), wbcSettings.endEffectorSixDofNames.begin(),
      wbcSettings.endEffectorSixDofNames.end());
    endEffectorNum = modelInfo.numThreeDofContacts + modelInfo.numSixDofContacts;
    standingFlags = contact_flags_t((size_t(1) << endEffectorNum) - 1);
    wbcPeriod = 1.0 / wbcSettings.desiredFrequency;

    terrainMargin = locomotion::loadSwingPlannerStaticSettings(settings.modelFile, "swing_planner_static_settings",
      false).terrainMargin;
    footholdSelectorPtr = std::make_unique<PlannedFootholdSelector>(endEffectorNum);
    desiredEndEffectorPositions.assign(endEffectorNum, vector3_t::Constant(notANumber));

    solutionMonitor = MpcSolutionMonitor(settings.maxDynamicsViolation);

    policyEvaluatorPtr = std::make_unique<MpcPolicyEvaluator>(modelInfo.stateDim, modelInfo.inputDim,
      endEffectorNum);
    contactFlagsFusionPtr = std::make_unique<ContactFlagsFusion>(endEffectorNum);
    timesToTouchdown.assign(endEffectorNum, infinity);
    timesToLiftOff.assign(endEffectorNum, infinity);

    observation.state = vector_t::Zero(modelInfo.stateDim);
    observation.input = vector_t::Zero(modelInfo.inputDim);
    measuredInput = vector_t::Zero(modelInfo.inputDim);

    for(auto* vector: {&standingState, &previousDesiredState, &desiredState, &nextDesiredState})
    {
      *vector = vector_t::Zero(modelInfo.stateDim);
    }
    for(auto* vector: {&standingInput, &previousDesiredInput, &desiredInput, &nextDesiredInput})
    {
      *vector = vector_t::Zero(modelInfo.inputDim);
    }

    command.jointTorques = vector_t::Zero(modelInfo.actuatedDofNum);
    command.jointPositions = vector_t::Zero(modelInfo.actuatedDofNum);
    command.jointVelocities = vector_t::Zero(modelInfo.actuatedDofNum);
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  LocomotionController::Impl::~Impl()
  {
    const std::lock_guard<std::mutex> lock(resetMutex);

    // MPC uses data of the interface
    mpcMrtPtr.reset();
    mpcPtr.reset();
    referenceManagerPtr = nullptr;
    leggedInterfacePtr.reset();
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  void LocomotionController::Impl::reset(const Observation& newObservation,
    std::unique_ptr<terrain_model::TerrainModel> terrainModel)
  {
    if(!terrainModel)
    {
      throw std::invalid_argument("[LocomotionController]: Terrain model is missing!");
    }
    if(!std::isfinite(newObservation.time))
    {
      throw std::invalid_argument("[LocomotionController]: Observation time is not finite!");
    }
    checkObservation(newObservation);

    const std::lock_guard<std::mutex> lock(resetMutex);

    started = false;

    // Destroy objects from previous reset, MPC uses data from interface
    mpcMrtPtr.reset();
    mpcPtr.reset();
    referenceManagerPtr = nullptr;
    leggedInterfacePtr.reset();
    wbcPtr.reset();

    // Times of MPC and WBC start at reset
    startTime = newObservation.time;
    lastTime = newObservation.time;
    stateInitialized = false;
    updateState(newObservation);

    leggedInterfacePtr = std::make_unique<LeggedInterface>(observation.time, observation.state,
      std::move(terrainModel), settings.taskFile, settings.modelFile, settings.urdfFile);
    referenceManagerPtr = &leggedInterfacePtr->getLeggedReferenceManager();

    const auto& mpcSettings = leggedInterfacePtr->mpcSettings();
    const auto& optimalProblem = leggedInterfacePtr->getOptimalControlProblem();
    const auto& initializer = leggedInterfacePtr->getInitializer();

    if(modelSettings.algorithm == "DDP")
    {
      auto ddpSettings = leggedInterfacePtr->ddpSettings();
      if(settings.mpcThreadNumber > 0)
      {
        ddpSettings.nThreads_ = settings.mpcThreadNumber;
      }
      mpcPtr = std::make_unique<GaussNewtonDDP_MPC>(mpcSettings, ddpSettings, leggedInterfacePtr->getRollout(),
        optimalProblem, initializer);
    }
    else if(modelSettings.algorithm == "SQP")
    {
      auto sqpSettings = leggedInterfacePtr->sqpSettings();
      if(settings.mpcThreadNumber > 0)
      {
        sqpSettings.nThreads = settings.mpcThreadNumber;
      }
      mpcPtr = std::make_unique<SqpMpc>(mpcSettings, sqpSettings, optimalProblem, initializer);
    }
    else
    {
      throw std::invalid_argument("[LocomotionController]: Unknown MPC algorithm " + modelSettings.algorithm + "!");
    }

    mpcPtr->getSolverPtr()->setReferenceManager(leggedInterfacePtr->getReferenceManagerPtr());
    mpcPtr->getSolverPtr()->setSynchronizedModules(leggedInterfacePtr->getSynchronizedModulePtrs());
    mpcMrtPtr = std::make_unique<MPC_MRT_Interface>(*mpcPtr);

    observation.input = leggedInterfacePtr->weightCompensator().getInput(observation.state, standingFlags);

    if(newObservation.contactsValid)
    {
      referenceManagerPtr->updateContactFlags(newObservation.contacts);
    }

    // Gait of the model file, the interface starts with it
    gaitParameters = locomotion::loadGaitDynamicParameters(settings.modelFile, modelSettings,
      gaitStaticParameters, "gait_dynamic_settings", false);
    externalWrench.setZero();

    mpcMrtPtr->setCurrentObservation(observation);
    solutionMonitor.reset();
    pendingPolicies.clear();
    mpcSolutionTimes.clear();
    mpcSolutionStates.clear();
    mpcSolutionInputs.clear();
    policyEvaluatorPtr->reset();

    // First valid policy, it is used at once (MPC node sends it at activation)
    bool initialPolicyValid = false;
    for(size_t i = 0; i < settings.maxInitialSolves && !initialPolicyValid; ++i)
    {
      initialPolicyValid = solveMpc(0.0);
    }
    if(!initialPolicyValid || pendingPolicies.empty())
    {
      throw std::runtime_error("[LocomotionController]: Initial policy not received or MPC diverged!");
    }
    nextMpcTime = observation.time + mpcPeriod;

    // WBC stands on flat terrain until the policy is used
    wbcPtr = std::make_unique<WeightedWbc>(*pinocchioInterfacePtr, modelInfo, wbcSettings, wbcWeights);

    contactFlags = standingFlags;
    plannedContactFlags = standingFlags;
    searchFlags.reset();
    searchDurations.assign(endEffectorNum, 0.0);
    timesToTouchdown.assign(endEffectorNum, infinity);
    timesToLiftOff.assign(endEffectorNum, infinity);
    terrainNormals.assign(endEffectorNum, legged_whole_body_control::vector3_t::UnitZ());
    footholdSelectorPtr->reset();
    desiredEndEffectorPositions.assign(endEffectorNum, vector3_t::Constant(notANumber));
    setStandingReference();
    previousDesiredState = desiredState = nextDesiredState = standingState;
    previousDesiredInput = desiredInput = nextDesiredInput = standingInput;

    const scalar_t time = observation.time;
    wbcPtr->updateDesired(time, standingState, standingInput);
    wbcPtr->updateMeasured(time, observation.state, measuredInput);
    wbcPtr->updateContactFlags(time, contactFlags);
    wbcPtr->updateTerrainNormals(time, terrainNormals);

    followingPolicy = false;
    consecutiveWbcFailures = 0;

    // Command until the first solved WBC problem: standing torques with the weight compensating forces
    // (there is no previous command, zero torques would let the robot fall)
    command.jointTorques = leggedInterfacePtr->torqueApproximator().getValue(observation.state, observation.input);
    command.jointPositions = access::getJointPositions(observation.state, modelInfo);
    command.jointVelocities.setZero();
    command.solved = false;
    command.followingPolicy = false;
    command.mpcDiverged = false;

    started = true;
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  const LocomotionController::Command& LocomotionController::Impl::step(const Observation& newObservation)
  {
    checkStarted();

    // Nothing is changed by an invalid observation
    if(!std::isfinite(newObservation.time) || newObservation.time < lastTime)
    {
      throw std::invalid_argument("[LocomotionController]: Observation time is not finite or goes back!");
    }
    checkObservation(newObservation);

    lastTime = newObservation.time;
    updateState(newObservation);
    const scalar_t time = observation.time;

    if(newObservation.contactsValid)
    {
      referenceManagerPtr->updateContactFlags(newObservation.contacts);
    }

    // MPC at its rate, a diverged solution is solved again in the next step
    command.mpcDiverged = false;
    if(time + timeEpsilon >= nextMpcTime)
    {
      mpcMrtPtr->setCurrentObservation(observation);
      if(solveMpc(settings.policyDelay))
      {
        // Next solve one period after the planned one (fixed rate), one period after now when steps were missed
        nextMpcTime += mpcPeriod;
        if(nextMpcTime <= time + timeEpsilon)
        {
          nextMpcTime = time + mpcPeriod;
        }
      }
      else
      {
        command.mpcDiverged = true;
      }
    }

    updatePolicy(time);

    const bool policyValid = policyEvaluatorPtr->hasPolicy() &&
      (time - policyEvaluatorPtr->getStartTime()) <= settings.policyTimeout &&
      time <= policyEvaluatorPtr->getFinalTime();

    if(policyValid)
    {
      if(!followingPolicy)
      {
        followingPolicy = true;

        // Robot was standing, every end effector in swing lifts off now
        contactFlagsFusionPtr->reset(time, standingFlags);
      }

      const auto& measuredState = observation.state;

      // WBC computes desired accelerations from two last desired points, both from the same policy
      policyEvaluatorPtr->evaluate(time - wbcPeriod, measuredState, previousDesiredState, previousDesiredInput);
      policyEvaluatorPtr->evaluate(time, measuredState, desiredState, desiredInput);
      const scalar_t nextTime = std::min(time + wbcPeriod, policyEvaluatorPtr->getFinalTime());
      policyEvaluatorPtr->evaluate(nextTime, measuredState, nextDesiredState, nextDesiredInput);

      plannedContactFlags = policyEvaluatorPtr->getContactFlags(time);
      policyEvaluatorPtr->getTimesToTouchdown(time, timesToTouchdown);
      policyEvaluatorPtr->getTimesToLiftOff(time, timesToLiftOff);

      if(!settings.useContactSensors)
      {
        contactFlags = plannedContactFlags;
      }
      else if(!newObservation.contactsValid)
      {
        // Lift off times are not known when contacts are back, swing is assumed to start then
        contactFlagsFusionPtr->reset(time, plannedContactFlags);
        contactFlags = plannedContactFlags;
      }
      else
      {
        contactFlags = contactFlagsFusionPtr->update(time, plannedContactFlags, newObservation.contacts,
          timesToTouchdown);
      }

      // Without the fusion (no sensors, reset) there is no search
      searchFlags = contactFlagsFusionPtr->getSearchFlags();
      searchDurations = contactFlagsFusionPtr->getSearchDurations();

      terrainNormals = policyEvaluatorPtr->getTerrainNormals(time);

      // Touchdown times of the footholds are in the time of the caller
      footholdSelectorPtr->update(time + startTime, plannedContactFlags);
    }
    else
    {
      // Robot stops where it is, when policy is lost
      if(followingPolicy)
      {
        followingPolicy = false;
        setStandingReference();
      }

      previousDesiredState = desiredState = nextDesiredState = standingState;
      previousDesiredInput = desiredInput = nextDesiredInput = standingInput;

      // All end effectors in contact, last terrain normals are kept
      plannedContactFlags = standingFlags;
      contactFlags = standingFlags;
      searchFlags.reset();
      std::fill(searchDurations.begin(), searchDurations.end(), 0.0);
      timesToTouchdown.assign(endEffectorNum, infinity);
      timesToLiftOff.assign(endEffectorNum, infinity);
      footholdSelectorPtr->reset();
    }

    wbcPtr->updateDesired(time - wbcPeriod, previousDesiredState, previousDesiredInput);
    wbcPtr->updateDesired(time, desiredState, desiredInput);
    wbcPtr->updateMeasured(time, observation.state, measuredInput);
    wbcPtr->updateContactFlags(time, contactFlags, plannedContactFlags, searchFlags, searchDurations);
    wbcPtr->updateTerrainNormals(time, terrainNormals);

    command.followingPolicy = followingPolicy;
    command.solved = wbcPtr->calculate(time);

    // Desired state is used also when the problem is not solved
    for(size_t i = 0; i < endEffectorNum; ++i)
    {
      desiredEndEffectorPositions[i] = wbcPtr->getDesiredEndEffectorPosition(i);
    }

    // WBC keeps the previous result when the problem is not solved, the previous command is kept
    if(!command.solved)
    {
      ++consecutiveWbcFailures;
      return command;
    }
    consecutiveWbcFailures = 0;

    if(followingPolicy)
    {
      // Planned joint state one WBC period ahead, joints of legs whose contacts differ from the plan follow the WBC
      wbcPtr->getJointCommand(access::getJointPositions(nextDesiredState, modelInfo),
        access::getJointVelocities(nextDesiredInput, modelInfo), wbcPeriod, command.jointPositions,
        command.jointVelocities);
    }
    else
    {
      // Standing joint state moved by WBC joint accelerations
      command.jointVelocities = access::getJointVelocities(desiredInput, modelInfo)
        + wbcPtr->getJointAcceleration() * wbcPeriod;
      command.jointPositions = access::getJointPositions(desiredState, modelInfo)
        + command.jointVelocities * wbcPeriod;
    }
    command.jointTorques = wbcPtr->getJointTorque();

    return command;
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  void LocomotionController::Impl::setCommand(scalar_t headingVelocity, scalar_t lateralVelocity,
    scalar_t verticalVelocity, scalar_t yawRate)
  {
    checkStarted();

    // NaN would pass through velocity limits of base planner
    if(!std::isfinite(headingVelocity) || !std::isfinite(lateralVelocity) || !std::isfinite(verticalVelocity) ||
       !std::isfinite(yawRate))
    {
      throw std::invalid_argument("[LocomotionController]: Base command has non-finite values!");
    }

    planners::BaseTrajectoryPlanner::BaseReferenceCommand baseCommand;
    baseCommand.baseHeadingVelocity = headingVelocity;
    baseCommand.baseLateralVelocity = lateralVelocity;
    baseCommand.baseVerticalVelocity = verticalVelocity;
    baseCommand.yawRate = yawRate;
    referenceManagerPtr->updateCommand(baseCommand);
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  void LocomotionController::Impl::setGait(const GaitParameters& parameters)
  {
    checkStarted();

    const auto& phaseOffsets = parameters.phaseOffsets;
    const bool phaseOffsetsFinite = std::all_of(phaseOffsets.begin(), phaseOffsets.end(),
      [](scalar_t offset) {return std::isfinite(offset);});

    // Maximum stepping frequency is clamped by gait planner
    if(phaseOffsets.size() != endEffectorNum - 1 || !phaseOffsetsFinite ||
       !std::isfinite(parameters.swingRatio) || parameters.swingRatio < 0.0 || parameters.swingRatio > 1.0 ||
       !std::isfinite(parameters.steppingFrequency) ||
       parameters.steppingFrequency < gaitStaticParameters.minimumSteppingFrequency)
    {
      throw std::invalid_argument("[LocomotionController]: Invalid gait parameters!");
    }

    referenceManagerPtr->updateGaitParemeters(parameters);

    gaitParameters = parameters;
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  void LocomotionController::Impl::setSwingParameters(const SwingParameters& parameters)
  {
    checkStarted();

    if(parameters.phases.size() != endEffectorNum || parameters.swingHeights.size() != endEffectorNum ||
       parameters.tangentialProgresses.size() != endEffectorNum ||
       parameters.tangentialVelocityFactors.size() != endEffectorNum)
    {
      throw std::invalid_argument("[LocomotionController]: Swing parameters have wrong sizes!");
    }

    const auto allOf = [](const std::vector<scalar_t>& values, auto predicate)
    {
      return std::all_of(values.begin(), values.end(), predicate);
    };

    // Same limits as in loadSwingPlannerDynamicSettings()
    const bool validValues =
      allOf(parameters.swingHeights, [](scalar_t height) {return std::isfinite(height) && height >= 0.0;}) &&
      allOf(parameters.phases, [](scalar_t phase) {return std::isfinite(phase) && phase > 0.0 && phase < 1.0;}) &&
      allOf(parameters.tangentialProgresses,
        [](scalar_t progress) {return std::isfinite(progress) && progress >= 0.0 && progress <= 1.0;}) &&
      allOf(parameters.tangentialVelocityFactors,
        [](scalar_t factor) {return std::isfinite(factor) && factor >= 0.0;});

    if(!validValues)
    {
      throw std::invalid_argument("[LocomotionController]: Swing parameters out of range!");
    }

    referenceManagerPtr->updateSwingParameters(parameters);
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  void LocomotionController::Impl::setExternalWrench(const vector6_t& wrench)
  {
    checkStarted();

    // Non-finite values would break MPC and WBC
    if(!wrench.allFinite())
    {
      throw std::invalid_argument("[LocomotionController]: External wrench has non-finite values!");
    }

    // Same time base as the observation
    leggedInterfacePtr->disturbanceModule().updateDistrubance(observation.time, wrench);
    wbcPtr->updateExternalWrench(observation.time, wrench);
    externalWrench = wrench;
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  void LocomotionController::Impl::setTerrain(std::unique_ptr<terrain_model::TerrainModel> terrainModel)
  {
    checkStarted();

    if(!terrainModel)
    {
      throw std::invalid_argument("[LocomotionController]: Terrain model is missing!");
    }

    referenceManagerPtr->updateTerrainModel(std::move(terrainModel));
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  void LocomotionController::Impl::checkObservation(const Observation& newObservation) const
  {
    if(!newObservation.basePosition.allFinite() || !newObservation.baseOrientation.coeffs().allFinite() ||
       newObservation.baseOrientation.norm() < 1e-6 || !newObservation.baseLinearVelocity.allFinite() ||
       !newObservation.baseAngularVelocity.allFinite())
    {
      throw std::invalid_argument("[LocomotionController]: Base state has non-finite values or zero quaternion!");
    }

    if(static_cast<size_t>(newObservation.jointPositions.size()) != modelInfo.actuatedDofNum ||
       static_cast<size_t>(newObservation.jointVelocities.size()) != modelInfo.actuatedDofNum ||
       !newObservation.jointPositions.allFinite() || !newObservation.jointVelocities.allFinite())
    {
      throw std::invalid_argument("[LocomotionController]: Joint state has wrong size or non-finite values!");
    }
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  void LocomotionController::Impl::updateState(const Observation& newObservation)
  {
    // Relative to reset, double keeps the resolution of small times
    observation.time = newObservation.time - startTime;

    const Eigen::Matrix<scalar_t, 3, 3> rotationMatrix = newObservation.baseOrientation.normalized().toRotationMatrix();
    vector3_t eulerAngles = euler::getEulerAnglesFromRotationMatrix(rotationMatrix);

    // Angles from rotation matrix are wrapped, keep them continuous with previous state
    // (e.g. yaw crossing +-pi would jump by 2 pi)
    if(stateInitialized)
    {
      const vector3_t previousAngles = access::getBaseOrientationZyx(observation.state, modelInfo);
      for(size_t i = 0; i < 3; ++i)
      {
        eulerAngles(i) = previousAngles(i) + std::remainder(eulerAngles(i) - previousAngles(i), 2.0 * M_PI);
      }
    }
    stateInitialized = true;

    auto& state = observation.state;
    access::getBasePosition(state, modelInfo) = newObservation.basePosition;
    access::getBaseOrientationZyx(state, modelInfo) = eulerAngles;
    access::getBaseLinearVelocity(state, modelInfo) = newObservation.baseLinearVelocity;
    access::getBaseAngularVelocity(state, modelInfo) = newObservation.baseAngularVelocity;
    access::getJointPositions(state, modelInfo) = newObservation.jointPositions;

    // Joint velocities are part of the input
    access::getJointVelocities(measuredInput, modelInfo) = newObservation.jointVelocities;
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  std::vector<std::vector<PlannedFoothold>> LocomotionController::Impl::getPlannedTouchdowns(
    const PrimalSolution& policy) const
  {
    std::vector<std::vector<PlannedFoothold>> touchdowns(endEffectorNum);

    // Touchdowns before the policy have no references, from the end of its horizon no stance is planned
    const auto& eventTimes = policy.modeSchedule_.eventTimes;
    const auto& modeSequence = policy.modeSchedule_.modeSequence;
    const scalar_t policyStartTime = policy.timeTrajectory_.front();
    const scalar_t policyFinalTime = policy.timeTrajectory_.back();

    // Mode k starts at event k - 1
    for(size_t k = 1; k < modeSequence.size() && k - 1 < eventTimes.size(); ++k)
    {
      const scalar_t touchdownTime = eventTimes[k - 1];
      if(touchdownTime < policyStartTime - timeEpsilon || touchdownTime > policyFinalTime - timeEpsilon)
      {
        continue;
      }
      const contact_flags_t previousFlags = locomotion::modeNumber2ContactFlags(modeSequence[k - 1]);
      const contact_flags_t flags = locomotion::modeNumber2ContactFlags(modeSequence[k]);
      if((flags & ~previousFlags).none())
      {
        continue;
      }

      // References of a stance are its foothold, at the middle of the mode they are not interpolated with the swing
      const scalar_t modeEndTime = k < eventTimes.size() ? std::min(eventTimes[k], policyFinalTime) : policyFinalTime;
      const scalar_t referenceTime = 0.5 * (touchdownTime + modeEndTime);
      const auto point = referenceManagerPtr->getEndEffectorTrajectoryPoint(referenceTime);
      const auto& constraints = referenceManagerPtr->getEndEffectorConstraintMatrixes(referenceTime);

      for(size_t i = 0; i < endEffectorNum; ++i)
      {
        if(!flags[i] || previousFlags[i])
        {
          continue;
        }
        PlannedFoothold foothold;
        foothold.valid = true;
        foothold.touchdownTime = touchdownTime + startTime;
        foothold.position = point.positions[i];

        // Constraint keeps the end effector terrainMargin inside the region (A * p + b >= 0)
        if(constraints[i].isActive())
        {
          foothold.edgeNormals = constraints[i].A;
          foothold.edgeOffsets = constraints[i].b.array() + terrainMargin;
        }
        touchdowns[i].push_back(std::move(foothold));
      }
    }
    return touchdowns;
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  bool LocomotionController::Impl::solveMpc(scalar_t delay)
  {
    const auto solveStartTime = std::chrono::steady_clock::now();
    mpcMrtPtr->advanceMpc();
    mpcPerformance.solveDurationMs = std::chrono::duration<scalar_t, std::milli>(
      std::chrono::steady_clock::now() - solveStartTime).count();

    const auto& performanceIndices = mpcPtr->getSolverPtr()->getPerformanceIndeces();
    mpcPerformance.cost = performanceIndices.cost;
    mpcPerformance.dynamicsViolationSSE = performanceIndices.dynamicsViolationSSE;
    mpcPerformance.equalityConstraintsSSE = performanceIndices.equalityConstraintsSSE;

    // Diverged solution is not used, the solver is reset after a few of them
    const auto result = solutionMonitor.update(performanceIndices);
    if(result != MpcSolutionMonitor::Result::VALID)
    {
      if(result == MpcSolutionMonitor::Result::DIVERGED_RESET)
      {
        // Clears performance indices, next solution starts from the initializer
        mpcPtr->reset();
      }
      return false;
    }

    if(!mpcMrtPtr->updatePolicy())
    {
      return true;
    }

    const auto& policy = mpcMrtPtr->getPolicy();
    const auto& mpcCommand = mpcMrtPtr->getCommand();

    mpcSolutionTimes.resize(policy.timeTrajectory_.size());
    for(size_t k = 0; k < policy.timeTrajectory_.size(); ++k)
    {
      mpcSolutionTimes[k] = policy.timeTrajectory_[k] + startTime;
    }
    mpcSolutionStates.assign(policy.stateTrajectory_.begin(), policy.stateTrajectory_.end());
    mpcSolutionInputs.assign(policy.inputTrajectory_.begin(), policy.inputTrajectory_.end());

    PendingPolicy pending;
    pending.availableTime = mpcCommand.mpcInitObservation_.time + delay;

    // Feedforward policy with the inputs at the policy time points, as sent by the MPC node
    pending.policy = std::make_unique<PrimalSolution>();
    pending.policy->timeTrajectory_ = policy.timeTrajectory_;
    pending.policy->stateTrajectory_ = policy.stateTrajectory_;
    pending.policy->inputTrajectory_ = policy.inputTrajectory_;
    pending.policy->postEventIndices_ = policy.postEventIndices_;
    pending.policy->modeSchedule_ = policy.modeSchedule_;
    pending.policy->controllerPtr_ = std::make_unique<FeedforwardController>(policy.timeTrajectory_,
      policy.inputTrajectory_);

    pending.command = std::make_unique<CommandData>(mpcCommand);
    pending.performanceIndices = std::make_unique<PerformanceIndex>(mpcMrtPtr->getPerformanceIndices());

    // Terrain normals at policy time points. References are changed only by the MPC (preSolverRun),
    // so these are the normals the policy was optimized with
    const size_t pointNum = policy.timeTrajectory_.size();
    pending.terrainNormals.resize(pointNum);
    for(size_t k = 0; k < pointNum; ++k)
    {
      const auto point = referenceManagerPtr->getEndEffectorTrajectoryPoint(policy.timeTrajectory_[k]);
      pending.terrainNormals[k].assign(point.surfaceNormals.begin(), point.surfaceNormals.end());
    }
    pending.touchdowns = getPlannedTouchdowns(policy);

    pendingPolicies.push_back(std::move(pending));
    return true;
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  void LocomotionController::Impl::updatePolicy(scalar_t time)
  {
    // Policies are queued in time order, the newest available one is used
    const auto firstNotAvailable = std::find_if(pendingPolicies.begin(), pendingPolicies.end(),
      [&](const PendingPolicy& pending) {return pending.availableTime > time + timeEpsilon;});

    if(firstNotAvailable == pendingPolicies.begin()) return;

    auto& newest = *std::prev(firstNotAvailable);
    std::string error;
    if(!policyEvaluatorPtr->setPolicy(std::move(newest.policy), std::move(newest.command),
      std::move(newest.performanceIndices), std::move(newest.terrainNormals), error))
    {
      throw std::runtime_error("[LocomotionController]: Invalid MPC policy: " + error);
    }
    footholdSelectorPtr->setTouchdowns(std::move(newest.touchdowns));

    pendingPolicies.erase(pendingPolicies.begin(), firstNotAvailable);
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  void LocomotionController::Impl::setStandingReference()
  {
    // Robot stays where it is now
    standingState = observation.state;
    access::getBaseVelocity(standingState, modelInfo).setZero();

    // Weight is distributed equally on all end effectors, joints do not move
    standingInput = mpc_utils::weightCompensatingInput(modelInfo, standingFlags);
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  void LocomotionController::Impl::checkStarted() const
  {
    if(!started)
    {
      throw std::logic_error("[LocomotionController]: Call reset() first!");
    }
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  // Public interface

  LocomotionController::LocomotionController(Settings settings):
    impl_(std::make_unique<Impl>(std::move(settings))) {}

  LocomotionController::~LocomotionController() = default;

  LocomotionController::LocomotionController(LocomotionController&&) noexcept = default;

  LocomotionController& LocomotionController::operator=(LocomotionController&&) noexcept = default;

  void LocomotionController::reset(const Observation& observation)
  {
    const terrain_model::TerrainPlane plane(terrain_model::vector3_t::Zero(), terrain_model::matrix3_t::Identity());
    impl_->reset(observation,
      std::make_unique<terrain_model::PlanarTerrainModel>(plane, impl_->modelSettings.worldLinkName));
  }

  void LocomotionController::reset(const Observation& observation,
    std::unique_ptr<terrain_model::TerrainModel> terrainModel)
  {
    impl_->reset(observation, std::move(terrainModel));
  }

  const LocomotionController::Command& LocomotionController::step(const Observation& observation)
  {
    return impl_->step(observation);
  }

  void LocomotionController::setCommand(scalar_t headingVelocity, scalar_t lateralVelocity,
    scalar_t verticalVelocity, scalar_t yawRate)
  {
    impl_->setCommand(headingVelocity, lateralVelocity, verticalVelocity, yawRate);
  }

  void LocomotionController::setGait(const GaitParameters& parameters)
  {
    impl_->setGait(parameters);
  }

  void LocomotionController::setSwingParameters(const SwingParameters& parameters)
  {
    impl_->setSwingParameters(parameters);
  }

  void LocomotionController::setExternalWrench(const vector6_t& wrench)
  {
    impl_->setExternalWrench(wrench);
  }

  void LocomotionController::setTerrain(std::unique_ptr<terrain_model::TerrainModel> terrainModel)
  {
    impl_->setTerrain(std::move(terrainModel));
  }

  const std::vector<std::string>& LocomotionController::getJointNames() const
  {
    return impl_->jointNames;
  }

  const std::vector<std::string>& LocomotionController::getEndEffectorNames() const
  {
    return impl_->endEffectorNames;
  }

  size_t LocomotionController::getEndEffectorNumber() const
  {
    return impl_->endEffectorNum;
  }

  scalar_t LocomotionController::getRobotMass() const
  {
    return impl_->modelInfo.robotMass;
  }

  scalar_t LocomotionController::getControlPeriod() const
  {
    return impl_->wbcPeriod;
  }

  const vector_t& LocomotionController::getMeasuredState() const
  {
    impl_->checkStarted();
    return impl_->observation.state;
  }

  const vector_t& LocomotionController::getDesiredState() const
  {
    impl_->checkStarted();
    return impl_->desiredState;
  }

  const vector_t& LocomotionController::getDesiredInput() const
  {
    impl_->checkStarted();
    return impl_->desiredInput;
  }

  const contact_flags_t& LocomotionController::getPlannedContactFlags() const
  {
    impl_->checkStarted();
    return impl_->plannedContactFlags;
  }

  const contact_flags_t& LocomotionController::getContactSearchFlags() const
  {
    impl_->checkStarted();
    return impl_->searchFlags;
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  const contact_flags_t& LocomotionController::getContactFlags() const
  {
    impl_->checkStarted();
    return impl_->contactFlags;
  }

  const std::vector<scalar_t>& LocomotionController::getTimesToTouchdown() const
  {
    impl_->checkStarted();
    return impl_->timesToTouchdown;
  }

  const std::vector<scalar_t>& LocomotionController::getTimesToLiftOff() const
  {
    impl_->checkStarted();
    return impl_->timesToLiftOff;
  }

  const std::vector<PlannedFoothold>& LocomotionController::getPlannedFootholds() const
  {
    impl_->checkStarted();
    return impl_->footholdSelectorPtr->getFootholds();
  }

  const std::vector<vector3_t>& LocomotionController::getDesiredEndEffectorPositions() const
  {
    impl_->checkStarted();
    return impl_->desiredEndEffectorPositions;
  }

  const std::vector<scalar_t>& LocomotionController::getMpcSolutionTimes() const
  {
    impl_->checkStarted();
    return impl_->mpcSolutionTimes;
  }

  const std::vector<vector_t>& LocomotionController::getMpcSolutionStates() const
  {
    impl_->checkStarted();
    return impl_->mpcSolutionStates;
  }

  const std::vector<vector_t>& LocomotionController::getMpcSolutionInputs() const
  {
    impl_->checkStarted();
    return impl_->mpcSolutionInputs;
  }

  const LocomotionController::GaitParameters& LocomotionController::getGaitParameters() const
  {
    impl_->checkStarted();
    return impl_->gaitParameters;
  }

  const vector6_t& LocomotionController::getExternalWrench() const
  {
    impl_->checkStarted();
    return impl_->externalWrench;
  }

  const LocomotionController::MpcPerformance& LocomotionController::getMpcPerformance() const
  {
    impl_->checkStarted();
    return impl_->mpcPerformance;
  }

  const std::string& LocomotionController::getWbcFailureReason() const
  {
    impl_->checkStarted();
    return impl_->wbcPtr->getFailureReason();
  }

  const std::string& LocomotionController::getWbcTorqueRateLimitsRelaxationReason() const
  {
    impl_->checkStarted();
    return impl_->wbcPtr->getTorqueRateLimitsRelaxationReason();
  }

  size_t LocomotionController::getConsecutiveWbcFailures() const
  {
    impl_->checkStarted();
    return impl_->consecutiveWbcFailures;
  }
} // namespace legged_locomotion_controller
