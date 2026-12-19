#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <limits>

#include <legged_locomotion_mpc/locomotion/SwingTrajectoryPlanner.hpp>

#include <legged_locomotion_mpc/locomotion/GaitPlanner.hpp>
#include <legged_locomotion_mpc/trajectory_planners/BaseTrajectoryPlanner.hpp>

#include <floating_base_model/FactoryFunctions.hpp>

#include <terrain_model/core/TerrainPlane.hpp>
#include <terrain_model/planar_model/PlanarTerrainModel.hpp>

#include "../test/include/definitions.hpp"

using namespace legged_locomotion_mpc;
using namespace legged_locomotion_mpc::locomotion;
using namespace legged_locomotion_mpc::planners;
using namespace floating_base_model;
using namespace ocs2;
using namespace terrain_model;

const double eps = 1e-9;
const size_t TEST_NUM = 100;

// Not round because std::lower_bound is sensitive for time points of mode change
const size_t ITERATIONS = 50;

TEST(SwingTrajectoryPlannerTest, standingInPlace)
{
  const scalar_t defTime = 0.0;
  const scalar_t initTime = 0.0;
  const scalar_t finalTime = 2.1;
  const scalar_t deltaTime = 0.05;

  /** STANDING IN PLACE */
  scalar_t currentPhase = 3.5 / 7.0;

  GaitStaticParameters staticParams;
  staticParams.endEffectorNumber = 4;
  staticParams.initPhase = currentPhase;

  GaitDynamicParameters dynamicParams;
  dynamicParams.steppingFrequency = 0.0;
  dynamicParams.swingRatio = 3.0 / 7.0;
  
  dynamicParams.phaseOffsets = {0, 0, 0};

  const vector3_t terrainEulerZyx{0.0, 0.0, 0.0};
  const matrix3_t terrainRotation = getRotationMatrixFromZyxEulerAngles(terrainEulerZyx); 

  TerrainPlane slopyTerrain(vector3_t::Zero(), terrainRotation.transpose());

  PlanarTerrainModel terrainModel(slopyTerrain);

  BaseTrajectoryPlanner::StaticSettings staticSettings;
  staticSettings.deltaTime = deltaTime;
  scalar_t initialBaseHeight = 0.25 * std::sqrt(2.0);
  staticSettings.minimumBaseHeight = 0.1;
  staticSettings.maximumBaseHeight = 0.5;
  staticSettings.nominalBaseWidthHeading = 0.2;
  staticSettings.nominalBaseWidthLateral = 0.2;
  staticSettings.maximumBaseHeadingVelocity = 1.0;
  staticSettings.maximumBaseLateralVelocity = 1.0;
  staticSettings.maximumBaseVerticalVelocity = 1.0;
  staticSettings.maximumYawRate = 1.0;

  std::string urdfPathName = meldogWithBaseLinkUrdfFile;

  ocs2::PinocchioInterface interface = createPinocchioInterfaceFromUrdfFile(urdfPathName, baseLink);
  const FloatingBaseModelInfo modelInfo = createFloatingBaseModelInfo(interface, meldog3DofContactNames, meldog6DofContactNames);

  BaseTrajectoryPlanner::BaseReferenceCommand command;
  command.baseHeadingVelocity = 0.0;
  command.baseLateralVelocity = 0.0;
  command.baseVerticalVelocity = 0.0;
  command.yawRate = 0.0;
  
  std::string modelName = "meldogForwardKinematics";
  PinocchioForwardEndEffectorKinematicsCppAd forwardKinematics(interface, 
    modelInfo, modelName);

  SwingTrajectoryPlanner::StaticSettings swingStaticSettings;
  swingStaticSettings.endEffectorHeightsAboveTerrain = std::vector<scalar_t>(4, 0.0);
  SwingTrajectoryPlanner::DynamicSettings swingDynamicSettings;
  scalar_t invertedPendulumHeight = initialBaseHeight;
  swingDynamicSettings.phases.resize(4);
  swingDynamicSettings.swingHeights.resize(4);
  swingDynamicSettings.tangentialProgresses.resize(4);
  swingDynamicSettings.tangentialVelocityFactors.resize(4);
  for(size_t i = 0; i < 4; ++i)
  {
    swingDynamicSettings.phases[i] = 0.5;
    swingDynamicSettings.swingHeights[i] = 0.1;
    swingDynamicSettings.tangentialProgresses[i] = 0.5;
    swingDynamicSettings.tangentialVelocityFactors[i] = 2.0;
  }


  GaitPlanner gaitPlanner(staticParams, dynamicParams, defTime);

  BaseTrajectoryPlanner basePlanner(modelInfo, staticSettings);

  ModelSettings modelSettings;
  modelSettings.baseLinkName =  baseLink;
  modelSettings.endEffectorThreeDofNames = meldog3DofContactNames;
  modelSettings.endEffectorSixDofNames = meldog6DofContactNames;
  modelSettings.hipFrameNames = meldogHipNames;

  OverExtensionPenalty::Settings penaltySettings;
  penaltySettings.nominalLegExtension = 0.5;
  penaltySettings.legOverExtensionWeight = 1.0;

  const std::string penaltyName = "over_extension_penalty";

  OverExtensionPenalty penalty(interface, modelSettings, penaltySettings, modelInfo, 
    penaltyName);

  SwingTrajectoryPlanner swingPlanner(modelInfo, swingStaticSettings, 
    swingDynamicSettings, forwardKinematics, penalty);

  swingPlanner.updateInvertedPendulumHeight(invertedPendulumHeight);

  const auto modeSchedule = gaitPlanner.getModeSchedule(initTime, finalTime);

  std::vector<scalar_t> goodTimings = {2.1};
  std::vector<size_t> goodSequence = {15, 15};

  EXPECT_TRUE(modeSchedule.modeSequence == goodSequence);

  for(size_t i = 0; i < goodTimings.size(); ++i)
  {
    EXPECT_NEAR(modeSchedule.eventTimes[i], goodTimings[i], 1e-6);
  }

  const vector3_t initPosition = vector3_t{0.0, 0.0, 0.0};

  const vector3_t planeLocalEulerZyx = vector3_t{0.0, 0.0, 0.0};

  matrix3_t initRotationOnPlane = getRotationMatrixFromZyxEulerAngles(planeLocalEulerZyx);

  const vector3_t headingVector = initRotationOnPlane.col(0);
  const vector3_t xAxis = slopyTerrain.projectVectorInWorldOntoPlaneAlongGravity(headingVector).normalized();
  const vector3_t zAxis = slopyTerrain.getSurfaceNormalInWorld();
  const vector3_t yAxis = zAxis.cross(xAxis);

  matrix3_t initRotationMatrix;
  initRotationMatrix.col(0) = xAxis;
  initRotationMatrix.col(1) = yAxis;
  initRotationMatrix.col(2) = zAxis;

  const vector3_t initEulerZyx = quaterion_euler_transforms::getEulerAnglesFromRotationMatrix(
    initRotationMatrix);

  const vector2_t initPositionXY{initPosition.x(), initPosition.y()};

  vector3_t initialBasePosition(initPosition.x(), initPosition.y(),
    terrainModel.getSmoothedPosition(initPositionXY).z());
  
  initialBasePosition.z() += initialBaseHeight / slopyTerrain.getSurfaceNormalInWorld().z();
  
  SystemObservation initialObservation;
  initialObservation.state = vector_t::Zero(modelInfo.stateDim);
  initialObservation.input = vector_t::Zero(modelInfo.inputDim);
  initialObservation.state.block<3,1>(6, 0) = initialBasePosition;
  initialObservation.state.block<3,1>(9, 0) = initEulerZyx;

  auto& initialState = initialObservation.state;

  access_helper_functions::getJointPositions(initialState, modelInfo) << 0, -0.785398163, 1.570796326, 0, -0.785398163, 1.570796326, 0, -0.785398163, 1.570796326, 0, -0.785398163, 1.570796326;
  contact_flags_t contactFlag = modeSchedule.modeAtTime(initTime);
  
  basePlanner.updateTerrain(terrainModel);
  swingPlanner.updateTerrain(terrainModel);

  TargetTrajectories trajectory;

  basePlanner.updateTargetTrajectory(initTime, finalTime, command, initialObservation, 
    trajectory);
  swingPlanner.updateSwingMotions(initTime, finalTime, initialObservation, trajectory, 
    modeSchedule);
  
  scalar_t testTime = initTime;
  const auto startPositions = swingPlanner.getEndEffectorPositions(testTime);
  while(testTime < finalTime)
  { 
    const auto positions = swingPlanner.getEndEffectorPositions(testTime);
    for(size_t i = 0; i < 4; ++i)
    {
      EXPECT_NEAR(positions[i].x(), startPositions[i].x(), 1e-6);
      EXPECT_NEAR(positions[i].y(), startPositions[i].y(), 1e-6);
      EXPECT_NEAR(positions[i].z(), startPositions[i].z(), 1e-6);
    }
    testTime += deltaTime;
  }
}

TEST(SwingTrajectoryPlannerTest, TrotInPlace)
{
  const scalar_t defTime = 0.0;
  const scalar_t initTime = 0.0;
  const scalar_t finalTime = 2.1;
  const scalar_t deltaTime = 0.05;

  /* STANDING TROT */
  scalar_t currentPhase = 3.5 / 7.0;

  GaitStaticParameters staticParams;
  staticParams.endEffectorNumber = 4;
  staticParams.initPhase = currentPhase;
  
  GaitDynamicParameters dynamicParams;
  dynamicParams.steppingFrequency = 1.0 / 0.7;
  dynamicParams.swingRatio = 3.0 / 7.0;
  
  dynamicParams.phaseOffsets = {-currentPhase , -currentPhase , 0};

  const vector3_t terrainEulerZyx{0.0, 0.0, 0.0};
  const matrix3_t terrainRotation = getRotationMatrixFromZyxEulerAngles(terrainEulerZyx); 

  TerrainPlane slopyTerrain(vector3_t::Zero(), terrainRotation.transpose());

  PlanarTerrainModel terrainModel(slopyTerrain);

  BaseTrajectoryPlanner::StaticSettings staticSettings;
  staticSettings.deltaTime = deltaTime;
  scalar_t initialBaseHeight = 0.25 * std::sqrt(2.0);
  staticSettings.minimumBaseHeight = 0.1;
  staticSettings.maximumBaseHeight = 0.5;
  staticSettings.nominalBaseWidthHeading = 0.2;
  staticSettings.nominalBaseWidthLateral = 0.2;
  staticSettings.maximumBaseHeadingVelocity = 1.0;
  staticSettings.maximumBaseLateralVelocity = 1.0;
  staticSettings.maximumBaseVerticalVelocity = 1.0;
  staticSettings.maximumYawRate = 1.0;

  std::string urdfPathName = meldogWithBaseLinkUrdfFile;

  ocs2::PinocchioInterface interface = createPinocchioInterfaceFromUrdfFile(urdfPathName, baseLink);
  const FloatingBaseModelInfo modelInfo = createFloatingBaseModelInfo(interface, meldog3DofContactNames, meldog6DofContactNames);

  BaseTrajectoryPlanner::BaseReferenceCommand command;
  command.baseHeadingVelocity = 0.0;
  command.baseLateralVelocity = 0.0;
  command.baseVerticalVelocity = 0.0;
  command.yawRate = 0.0;
  
  std::string modelName = "meldogForwardKinematics";
  PinocchioForwardEndEffectorKinematicsCppAd forwardKinematics(interface, 
    modelInfo, modelName);

  SwingTrajectoryPlanner::StaticSettings swingStaticSettings;
  swingStaticSettings.endEffectorHeightsAboveTerrain = std::vector<scalar_t>(4, 0.0);
  SwingTrajectoryPlanner::DynamicSettings swingDynamicSettings;
  scalar_t invertedPendulumHeight = initialBaseHeight;
  swingDynamicSettings.phases.resize(4);
  swingDynamicSettings.swingHeights.resize(4);
  swingDynamicSettings.tangentialProgresses.resize(4);
  swingDynamicSettings.tangentialVelocityFactors.resize(4);
  for(size_t i = 0; i < 4; ++i)
  {
    swingDynamicSettings.phases[i] = 0.5;
    swingDynamicSettings.swingHeights[i] = 0.1;
    swingDynamicSettings.tangentialProgresses[i] = 0.5;
    swingDynamicSettings.tangentialVelocityFactors[i] = 2.0;
  }

  GaitPlanner gaitPlanner(staticParams, dynamicParams, defTime);

  BaseTrajectoryPlanner basePlanner(modelInfo, staticSettings);

  ModelSettings modelSettings;
  modelSettings.baseLinkName =  baseLink;
  modelSettings.endEffectorThreeDofNames = meldog3DofContactNames;
  modelSettings.endEffectorSixDofNames = meldog6DofContactNames;
  modelSettings.hipFrameNames = meldogHipNames;

  OverExtensionPenalty::Settings penaltySettings;
  penaltySettings.nominalLegExtension = 0.5;
  penaltySettings.legOverExtensionWeight = 1.0;

  const std::string penaltyName = "over_extension_penalty";

  OverExtensionPenalty penalty(interface, modelSettings, penaltySettings, modelInfo, 
    penaltyName);

  SwingTrajectoryPlanner swingPlanner(modelInfo, swingStaticSettings, 
    swingDynamicSettings, forwardKinematics, penalty);

  swingPlanner.updateInvertedPendulumHeight(invertedPendulumHeight);

  const auto modeSchedule = gaitPlanner.getModeSchedule(initTime, finalTime);

  std::vector<scalar_t> goodTimings = {0.0, 0.3, 0.35, 0.65, 0.7, 1, 1.05, 1.35, 1.4, 1.7, 1.75, 2.05, 2.1};
  std::vector<size_t> goodSequence = {15, 9, 15, 6, 15, 9, 15, 6, 15, 9, 15, 6, 15, 15};

  EXPECT_TRUE(modeSchedule.modeSequence == goodSequence);

  for(size_t i = 0; i < goodTimings.size(); ++i)
  {
    EXPECT_NEAR(modeSchedule.eventTimes[i], goodTimings[i], 1e-6);
  }

  const vector3_t initPosition = vector3_t{0.0, 0.0, 0.0};

  const vector3_t planeLocalEulerZyx = vector3_t{0.0, 0.0, 0.0};

  matrix3_t initRotationOnPlane = getRotationMatrixFromZyxEulerAngles(planeLocalEulerZyx);

  const vector3_t headingVector = initRotationOnPlane.col(0);
  const vector3_t xAxis = slopyTerrain.projectVectorInWorldOntoPlaneAlongGravity(headingVector).normalized();
  const vector3_t zAxis = slopyTerrain.getSurfaceNormalInWorld();
  const vector3_t yAxis = zAxis.cross(xAxis);

  matrix3_t initRotationMatrix;
  initRotationMatrix.col(0) = xAxis;
  initRotationMatrix.col(1) = yAxis;
  initRotationMatrix.col(2) = zAxis;

  const vector3_t initEulerZyx = quaterion_euler_transforms::getEulerAnglesFromRotationMatrix(
    initRotationMatrix);

  const vector2_t initPositionXY{initPosition.x(), initPosition.y()};

  vector3_t initialBasePosition(initPosition.x(), initPosition.y(),
    terrainModel.getSmoothedPosition(initPositionXY).z());
  
  initialBasePosition.z() += initialBaseHeight / slopyTerrain.getSurfaceNormalInWorld().z();
  
  SystemObservation initialObservation;
  initialObservation.state = vector_t::Zero(modelInfo.stateDim);
  initialObservation.input = vector_t::Zero(modelInfo.inputDim);
  initialObservation.state.block<3,1>(6, 0) = initialBasePosition;
  initialObservation.state.block<3,1>(9, 0) = initEulerZyx;

  auto& initialState = initialObservation.state;

  access_helper_functions::getJointPositions(initialState, modelInfo) << 0, -0.785398163, 1.570796326, 0, -0.785398163, 1.570796326, 0, -0.785398163, 1.570796326, 0, -0.785398163, 1.570796326;
  contact_flags_t contactFlag = modeSchedule.modeAtTime(initTime);
  
  basePlanner.updateTerrain(terrainModel);
  swingPlanner.updateTerrain(terrainModel);

  TargetTrajectories trajectory;

  basePlanner.updateTargetTrajectory(initTime, finalTime, command, initialObservation, 
    trajectory);
  swingPlanner.updateSwingMotions(initTime, finalTime, initialObservation, trajectory, 
    modeSchedule);
  
  scalar_t testTime = initTime;
  const auto startPositions = swingPlanner.getEndEffectorPositions(testTime);
  while(testTime < finalTime)
  { 
    const auto positions = swingPlanner.getEndEffectorPositions(testTime);
    for(size_t i = 0; i < 4; ++i)
    {
      EXPECT_NEAR(positions[i].x(), startPositions[i].x(), 1e-6);
      EXPECT_NEAR(positions[i].y(), startPositions[i].y(), 1e-6);
    }
    testTime += deltaTime;
  }
}

TEST(SwingTrajectoryPlannerTest, Troting)
{
  const scalar_t defTime = 0.0;
  const scalar_t initTime = 0.0;
  const scalar_t finalTime = 2.1;
  const scalar_t deltaTime = 0.05;

  /* STANDING TROT */
  scalar_t currentPhase = 3.5 / 7.0;

  GaitStaticParameters staticParams;
  staticParams.endEffectorNumber = 4;
  staticParams.initPhase = currentPhase;
  
  GaitDynamicParameters dynamicParams;
  dynamicParams.steppingFrequency = 1.0 / 0.7;
  dynamicParams.swingRatio = 3.0 / 7.0;
  
  dynamicParams.phaseOffsets = {-currentPhase , -currentPhase , 0};

  const vector3_t terrainEulerZyx{0.0, 0.0, 0.0};
  const matrix3_t terrainRotation = getRotationMatrixFromZyxEulerAngles(terrainEulerZyx); 

  TerrainPlane slopyTerrain(vector3_t::Zero(), terrainRotation.transpose());

  PlanarTerrainModel terrainModel(slopyTerrain);

  BaseTrajectoryPlanner::StaticSettings staticSettings;
  staticSettings.deltaTime = deltaTime;
  scalar_t initialBaseHeight = 0.25 * std::sqrt(2.0);
  staticSettings.minimumBaseHeight = 0.1;
  staticSettings.maximumBaseHeight = 0.5;
  staticSettings.nominalBaseWidthHeading = 0.2;
  staticSettings.nominalBaseWidthLateral = 0.2;
  staticSettings.maximumBaseHeadingVelocity = 1.0;
  staticSettings.maximumBaseLateralVelocity = 1.0;
  staticSettings.maximumBaseVerticalVelocity = 1.0;
  staticSettings.maximumYawRate = 1.0;

  std::string urdfPathName = meldogWithBaseLinkUrdfFile;

  ocs2::PinocchioInterface interface = createPinocchioInterfaceFromUrdfFile(urdfPathName, baseLink);
  const FloatingBaseModelInfo modelInfo = createFloatingBaseModelInfo(interface, meldog3DofContactNames, meldog6DofContactNames);

  BaseTrajectoryPlanner::BaseReferenceCommand command;
  command.baseHeadingVelocity = 0.5;
  command.baseLateralVelocity = 0.5;
  command.baseVerticalVelocity = 0.0;
  command.yawRate = 0.0;
  
  std::string modelName = "meldogForwardKinematics";
  PinocchioForwardEndEffectorKinematicsCppAd forwardKinematics(interface, 
    modelInfo, modelName);

  SwingTrajectoryPlanner::StaticSettings swingStaticSettings;
  swingStaticSettings.endEffectorHeightsAboveTerrain = std::vector<scalar_t>(4, 0.0);
  SwingTrajectoryPlanner::DynamicSettings swingDynamicSettings;
  scalar_t invertedPendulumHeight = initialBaseHeight;
  swingDynamicSettings.phases.resize(4);
  swingDynamicSettings.swingHeights.resize(4);
  swingDynamicSettings.tangentialProgresses.resize(4);
  swingDynamicSettings.tangentialVelocityFactors.resize(4);
  for(size_t i = 0; i < 4; ++i)
  {
    swingDynamicSettings.phases[i] = 0.5;
    swingDynamicSettings.swingHeights[i] = 0.1;
    swingDynamicSettings.tangentialProgresses[i] = 0.5;
    swingDynamicSettings.tangentialVelocityFactors[i] = 2.0;
  }

  GaitPlanner gaitPlanner(staticParams, dynamicParams, defTime);

  BaseTrajectoryPlanner basePlanner(modelInfo, staticSettings);

  ModelSettings modelSettings;
  modelSettings.baseLinkName =  baseLink;
  modelSettings.endEffectorThreeDofNames = meldog3DofContactNames;
  modelSettings.endEffectorSixDofNames = meldog6DofContactNames;
  modelSettings.hipFrameNames = meldogHipNames;

  OverExtensionPenalty::Settings penaltySettings;
  penaltySettings.nominalLegExtension = 0.5;
  penaltySettings.legOverExtensionWeight = 1.0;

  const std::string penaltyName = "over_extension_penalty";

  OverExtensionPenalty penalty(interface, modelSettings, penaltySettings, modelInfo, 
    penaltyName);

  SwingTrajectoryPlanner swingPlanner(modelInfo, swingStaticSettings, 
    swingDynamicSettings, forwardKinematics, penalty);

  swingPlanner.updateInvertedPendulumHeight(invertedPendulumHeight);

  const auto modeSchedule = gaitPlanner.getModeSchedule(initTime, finalTime);

  std::vector<scalar_t> goodTimings = {0.0, 0.3, 0.35, 0.65, 0.7, 1, 1.05, 1.35, 1.4, 1.7, 1.75, 2.05, 2.1};
  std::vector<size_t> goodSequence = {15, 9, 15, 6, 15, 9, 15, 6, 15, 9, 15, 6, 15, 15};

  EXPECT_TRUE(modeSchedule.modeSequence == goodSequence);

  for(size_t i = 0; i < goodTimings.size(); ++i)
  {
    EXPECT_NEAR(modeSchedule.eventTimes[i], goodTimings[i], 1e-6);
  }

  const vector3_t initPosition = vector3_t{0.0, 0.0, 0.0};

  const vector3_t planeLocalEulerZyx = vector3_t{0.0, 0.0, 0.0};

  matrix3_t initRotationOnPlane = getRotationMatrixFromZyxEulerAngles(planeLocalEulerZyx);

  const vector3_t headingVector = initRotationOnPlane.col(0);
  const vector3_t xAxis = slopyTerrain.projectVectorInWorldOntoPlaneAlongGravity(headingVector).normalized();
  const vector3_t zAxis = slopyTerrain.getSurfaceNormalInWorld();
  const vector3_t yAxis = zAxis.cross(xAxis);

  matrix3_t initRotationMatrix;
  initRotationMatrix.col(0) = xAxis;
  initRotationMatrix.col(1) = yAxis;
  initRotationMatrix.col(2) = zAxis;

  const vector3_t initEulerZyx = quaterion_euler_transforms::getEulerAnglesFromRotationMatrix(
    initRotationMatrix);

  const vector2_t initPositionXY{initPosition.x(), initPosition.y()};

  vector3_t initialBasePosition(initPosition.x(), initPosition.y(),
    terrainModel.getSmoothedPosition(initPositionXY).z());
  
  initialBasePosition.z() += initialBaseHeight / slopyTerrain.getSurfaceNormalInWorld().z();
  
  SystemObservation initialObservation;
  initialObservation.state = vector_t::Zero(modelInfo.stateDim);
  initialObservation.input = vector_t::Zero(modelInfo.inputDim);
  initialObservation.state.block<3,1>(6, 0) = initialBasePosition;
  initialObservation.state.block<3,1>(9, 0) = initEulerZyx;

  auto& initialState = initialObservation.state;

  access_helper_functions::getJointPositions(initialState, modelInfo) << 0, -0.785398163, 1.570796326, 0, -0.785398163, 1.570796326, 0, -0.785398163, 1.570796326, 0, -0.785398163, 1.570796326;
  contact_flags_t contactFlag = modeSchedule.modeAtTime(initTime);
  
  basePlanner.updateTerrain(terrainModel);
  swingPlanner.updateTerrain(terrainModel);

  TargetTrajectories trajectory;

  basePlanner.updateTargetTrajectory(initTime, finalTime, command, initialObservation, 
    trajectory);
  swingPlanner.updateSwingMotions(initTime, finalTime, initialObservation, trajectory, 
    modeSchedule);
  
  scalar_t testTime = initTime;
  while(testTime < finalTime)
  { 
    const auto trajectoryPoint = swingPlanner.getEndEffectorTrajectoryPoint(testTime);
    const auto nextTrajectoryPoint = swingPlanner.getEndEffectorTrajectoryPoint(testTime + deltaTime);
    const auto flags = gaitPlanner.getContactFlagsAtTime(testTime);
    const auto nextFlags = gaitPlanner.getContactFlagsAtTime(testTime + deltaTime);

    const auto& positions = trajectoryPoint.positions;
    const auto& nextPositions = nextTrajectoryPoint.positions;
    const auto& velocities = trajectoryPoint.velocities;
    const auto& clearances = trajectoryPoint.clearances;
    const auto& surfaceNormals = trajectoryPoint.surfaceNormals;

    for(size_t i = 0; i < 4; ++i)
    {
      if(flags[i])
      {
        EXPECT_NEAR(velocities[i].x(), 0.0, 1e-6);
        EXPECT_NEAR(velocities[i].y(), 0.0, 1e-6);
        EXPECT_NEAR(clearances[i], 0.0, 1e-6);
        EXPECT_NEAR((surfaceNormals[i] - vector3_t{0.0, 0.0, 1.0}).norm(), 0.0, 1e-6);
      }

      if(!flags[i])
      {
        EXPECT_NEAR((surfaceNormals[i] - vector3_t{0.0, 0.0, 1.0}).norm(), 0.0, 1e-6);
      }

      if(flags[i] && nextFlags[i])
      {
        EXPECT_NEAR(nextPositions[i].x(), positions[i].x(), 1e-6);
        EXPECT_NEAR(nextPositions[i].y(), positions[i].y(), 1e-6);
      }

      // Not at touchdown, there tangential velocity is exactly 0 (sign is only rounding)
      if(!flags[i] && !nextFlags[i])
      {
        EXPECT_TRUE(velocities[i].x() > 0.0);
        EXPECT_TRUE(velocities[i].y() > 0.0);
        EXPECT_TRUE(nextPositions[i].x() > positions[i].x());
        EXPECT_TRUE(nextPositions[i].y() > positions[i].y());
      }
    }
    testTime += deltaTime;
  }

  const auto footTangentialConstraints = swingPlanner.getFootTangentialConstraintTrajectories();
  const auto& constraintTimes = footTangentialConstraints.times;
  const auto& constraintsTrajectory = footTangentialConstraints.constraints;

  const auto contactFlags = gaitPlanner.getContactFlagsAtTime(initTime);
  std::vector<bool> isInFirstContact(4);
  for(size_t i = 0; i < 4; ++i)
  {
    isInFirstContact[i] = contactFlag[i];
  }

  for(size_t index = 0; index < constraintTimes.size(); ++index)
  {
    const auto contactFlags = gaitPlanner.getContactFlagsAtTime(constraintTimes[index]);
    const auto& constraints = constraintsTrajectory[index];
    for(size_t i = 0; i < 4; ++i)
    {
      // When robot leg is already in contact at the start, constraint does not work
      if(contactFlags[i] && isInFirstContact[i])  EXPECT_TRUE(!constraints[i].isActive() && isInFirstContact[i]);
      
      // When robot legs in in motion after first contact, constraint does not work
      if(!contactFlags[i] && isInFirstContact[i])  
      {
        isInFirstContact[i] = !isInFirstContact[i];
        EXPECT_TRUE(!constraints[i].isActive());
      }

      // Later contacts (after first one, if leg started from contact)
      if(contactFlags[i] && !isInFirstContact[i])
      {
        EXPECT_TRUE(constraints[i].isActive() && constraints[i].A.rows() == 3);
      }

      // Later motions (after first one, if leg started from contact)
      if(!contactFlags[i] && !isInFirstContact[i])
      {
        EXPECT_TRUE(!constraints[i].isActive() && !isInFirstContact[i]);
      }
    }
  }
}

TEST(SwingTrajectoryPlannerTest, swingInProgressKeepsDynamicSettings)
{
  ocs2::PinocchioInterface interface = createPinocchioInterfaceFromUrdfFile(meldogWithBaseLinkUrdfFile, baseLink);
  const FloatingBaseModelInfo modelInfo = createFloatingBaseModelInfo(interface, meldog3DofContactNames,
    meldog6DofContactNames);
  PinocchioForwardEndEffectorKinematicsCppAd forwardKinematics(interface, modelInfo, "meldogForwardKinematics");

  ModelSettings modelSettings;
  modelSettings.baseLinkName = baseLink;
  modelSettings.endEffectorThreeDofNames = meldog3DofContactNames;
  modelSettings.endEffectorSixDofNames = meldog6DofContactNames;
  modelSettings.hipFrameNames = meldogHipNames;
  OverExtensionPenalty::Settings penaltySettings;
  OverExtensionPenalty penalty(interface, modelSettings, penaltySettings, modelInfo, "over_extension_penalty");

  SwingTrajectoryPlanner::StaticSettings staticSettings;
  staticSettings.endEffectorHeightsAboveTerrain.assign(4, 0.0);

  SwingTrajectoryPlanner::DynamicSettings lowSwing;
  lowSwing.phases.assign(4, 0.5);
  lowSwing.swingHeights.assign(4, 0.1);
  lowSwing.tangentialProgresses.assign(4, 0.5);
  lowSwing.tangentialVelocityFactors.assign(4, 1.0);
  SwingTrajectoryPlanner::DynamicSettings highSwing = lowSwing;
  highSwing.swingHeights.assign(4, 0.15);

  const PlanarTerrainModel terrainModel(TerrainPlane(vector3_t::Zero(), matrix3_t::Identity()));
  SwingTrajectoryPlanner swingPlanner(modelInfo, staticSettings, lowSwing, forwardKinematics, penalty);
  swingPlanner.updateInvertedPendulumHeight(0.35);
  swingPlanner.updateTerrain(terrainModel);

  // Robot stands in place
  SystemObservation observation;
  observation.state = vector_t::Zero(modelInfo.stateDim);
  observation.input = vector_t::Zero(modelInfo.inputDim);
  observation.state(8) = 0.35;
  access_helper_functions::getJointPositions(observation.state, modelInfo) << 0, -0.785398163, 1.570796326,
    0, -0.785398163, 1.570796326, 0, -0.785398163, 1.570796326, 0, -0.785398163, 1.570796326;
  const TargetTrajectories trajectory({0.0, 3.0}, {observation.state, observation.state},
    {observation.input, observation.input});

  // End effectors 1 and 2 swing in (0.3, 0.6) and (0.9, 1.2)
  const ModeSchedule fullModeSchedule({0.3, 0.6, 0.9, 1.2}, {15, 9, 15, 9, 15});
  const size_t swingIndex = 1;
  const scalar_t firstMidpoint = 0.45;
  const scalar_t secondMidpoint = 1.05;
  const auto update = [&](scalar_t initTime)
  {
    // Mode schedule starts with the current mode, as from the GaitPlanner
    ModeSchedule modeSchedule = fullModeSchedule;
    while(modeSchedule.eventTimes.front() < initTime)
    {
      modeSchedule.eventTimes.erase(modeSchedule.eventTimes.begin());
      modeSchedule.modeSequence.erase(modeSchedule.modeSequence.begin());
    }
    swingPlanner.updateSwingMotions(initTime, initTime + 1.0, observation, trajectory, modeSchedule);
  };
  const auto getHeight = [&](scalar_t time)
  {
    return swingPlanner.getEndEffectorPositions(time)[swingIndex].z();
  };

  update(0.1);
  const scalar_t lowHeight = getHeight(firstMidpoint);

  // Before lift off new settings change the next swing
  swingPlanner.updateDynamicSettings(highSwing);
  update(0.15);
  const scalar_t highHeight = getHeight(firstMidpoint);
  EXPECT_GT(highHeight, lowHeight + 0.04);
  swingPlanner.updateDynamicSettings(lowSwing);
  update(0.2);
  EXPECT_NEAR(getHeight(firstMidpoint), lowHeight, 1e-9);

  // Swing in progress keeps its settings, the next one uses the new ones
  swingPlanner.updateDynamicSettings(highSwing);
  update(0.4);
  EXPECT_NEAR(getHeight(firstMidpoint), lowHeight, 1e-9);
  EXPECT_GT(getHeight(secondMidpoint), lowHeight + 0.04);
  update(0.5);
  EXPECT_NEAR(getHeight(firstMidpoint), lowHeight, 1e-9);

  // After a contact the next swing has the new settings also when it is in progress
  update(0.7);
  update(1.0);
  EXPECT_GT(getHeight(secondMidpoint), lowHeight + 0.04);
}

TEST(SwingTrajectoryPlannerTest, loaders)
{
  const std::string filePath = meldogConfigFolder + "swing_trajectory_planner_settings.info";

  const auto staticSettings = loadSwingPlannerStaticSettings(filePath);

  EXPECT_TRUE(staticSettings.liftOffVelocity                 == 0.1);
  EXPECT_TRUE(staticSettings.touchDownVelocity               == -0.2);  
  EXPECT_TRUE(staticSettings.errorGain                       == 0.3);  
  EXPECT_TRUE(staticSettings.swingTimeScale                  == 0.4);
  EXPECT_TRUE(staticSettings.sdfMidswingMargin               == 0.5);
  EXPECT_TRUE(staticSettings.terrainMargin                   == 0.6);  
  EXPECT_TRUE(staticSettings.previousFootholdFactor          == 0.7);
  EXPECT_TRUE(staticSettings.previousFootholdDeadzone        == 0.8);
  EXPECT_TRUE(staticSettings.previousFootholdTimeDeadzone    == 0.9); 
  EXPECT_TRUE(staticSettings.referenceExtensionAfterHorizon  == 1.2);
  EXPECT_TRUE(staticSettings.maxSwingHeightAdaptation        == 1.3);
  EXPECT_TRUE(staticSettings.endEffectorHeightsAboveTerrain  == std::vector<scalar_t>({0.035, 0.0, 0.02}));

  // Just for test
  FloatingBaseModelInfo modelInfo;
  modelInfo.numThreeDofContacts = 3;
  modelInfo.numSixDofContacts = 0;

  const auto dynamicSettings = loadSwingPlannerDynamicSettings(filePath, modelInfo);

  const std::vector<scalar_t> trueSwingHeights{0.2, 0.3, 0.4};

  const std::vector<scalar_t> truePhases{0.5, 0.6, 0.7};

  const std::vector<scalar_t> trueTangentialProgresses{0.7, 0.8, 0.9};

  const std::vector<scalar_t> trueTangentialVelocityFactors{0.95, 0.97, 0.99};

  EXPECT_TRUE(dynamicSettings.swingHeights == trueSwingHeights);
  EXPECT_TRUE(dynamicSettings.phases == truePhases);
  EXPECT_TRUE(dynamicSettings.tangentialProgresses == trueTangentialProgresses);
  EXPECT_TRUE(dynamicSettings.tangentialVelocityFactors == trueTangentialVelocityFactors);
}

TEST(SwingTrajectoryPlannerTest, heightsAboveTerrainAreRequired)
{
  ocs2::PinocchioInterface interface = createPinocchioInterfaceFromUrdfFile(meldogWithBaseLinkUrdfFile, baseLink);
  const FloatingBaseModelInfo modelInfo = createFloatingBaseModelInfo(interface, meldog3DofContactNames,
    meldog6DofContactNames);
  PinocchioForwardEndEffectorKinematicsCppAd forwardKinematics(interface, modelInfo, "meldogForwardKinematics");

  ModelSettings modelSettings;
  modelSettings.baseLinkName = baseLink;
  modelSettings.endEffectorThreeDofNames = meldog3DofContactNames;
  modelSettings.endEffectorSixDofNames = meldog6DofContactNames;
  modelSettings.hipFrameNames = meldogHipNames;
  OverExtensionPenalty::Settings penaltySettings;
  OverExtensionPenalty penalty(interface, modelSettings, penaltySettings, modelInfo, "over_extension_penalty");

  SwingTrajectoryPlanner::DynamicSettings dynamicSettings;
  dynamicSettings.phases.assign(4, 0.5);
  dynamicSettings.swingHeights.assign(4, 0.1);
  dynamicSettings.tangentialProgresses.assign(4, 0.5);
  dynamicSettings.tangentialVelocityFactors.assign(4, 1.0);

  const auto create = [&](const std::vector<scalar_t>& heightsAboveTerrain)
  {
    SwingTrajectoryPlanner::StaticSettings staticSettings;
    staticSettings.endEffectorHeightsAboveTerrain = heightsAboveTerrain;
    SwingTrajectoryPlanner planner(modelInfo, staticSettings, dynamicSettings, forwardKinematics, penalty);
    return planner.getStaticSettings().endEffectorHeightsAboveTerrain;
  };

  // One height for each end effector, 0.0 for frames on the contact surface
  const std::vector<scalar_t> sphereRadiuses(4, 0.035);
  EXPECT_EQ(create(sphereRadiuses), sphereRadiuses);
  EXPECT_EQ(create(std::vector<scalar_t>(4, 0.0)), std::vector<scalar_t>(4, 0.0));
  EXPECT_THROW(create({}), std::invalid_argument);
  EXPECT_THROW(create({0.035, 0.035, 0.035}), std::invalid_argument);
  EXPECT_THROW(create({0.035, 0.035, -0.01, 0.035}), std::invalid_argument);
  EXPECT_THROW(create({0.035, std::numeric_limits<scalar_t>::quiet_NaN(), 0.035, 0.035}), std::invalid_argument);

  // Loader: key is required, missing or empty block is an error
  const auto load = [](const std::string& heights)
  {
    const std::string path = (std::filesystem::temp_directory_path()
      / "swing_planner_heights_above_terrain_test.info").string();
    std::ofstream file(path);
    file << "swing_planner_static_settings\n{\n  liftOffVelocity 0.0\n" << heights << "}\n";
    file.close();
    return loadSwingPlannerStaticSettings(path, "swing_planner_static_settings", false);
  };
  EXPECT_EQ(load("  endEffectorHeightsAboveTerrain\n  {\n    [0] 0.035\n    [1] 0.0\n  }\n")
    .endEffectorHeightsAboveTerrain, std::vector<scalar_t>({0.035, 0.0}));
  EXPECT_THROW(load(""), std::invalid_argument);
  EXPECT_THROW(load("  endEffectorHeightsAboveTerrain\n  {\n  }\n"), std::invalid_argument);
  EXPECT_THROW(load("  endEffectorHeightsAboveTerrain\n  {\n    [0] -0.01\n  }\n"), std::invalid_argument);
}
