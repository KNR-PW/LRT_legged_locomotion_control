#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <memory>
#include <random>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <terrain_model/core/TerrainPlane.hpp>
#include <terrain_model/planar_model/PlanarTerrainModel.hpp>

#include <legged_locomotion_rl/core/Definitions.hpp>
#include <legged_locomotion_rl/core/LeggedEnvironment.hpp>
#include <legged_locomotion_rl/core/LeggedEnvironmentSettings.hpp>
#include <legged_locomotion_rl/core/Simulator.hpp>
#include <legged_locomotion_rl/core/TerrainSampling.hpp>

using namespace ocs2;
using namespace legged_locomotion_rl;
using legged_locomotion_controller::LocomotionController;
using legged_locomotion_controller::vector3_t;

namespace
{
  // Robot configs of the ROS packages (MPC and WBC nodes)
  LocomotionController::Settings createControllerSettings()
  {
    LocomotionController::Settings settings;
    settings.taskFile = std::string(MPC_CONFIG_DIRECTORY) + "/task.info";
    settings.modelFile = std::string(MPC_CONFIG_DIRECTORY) + "/legged_model.info";
    settings.wbcFile = std::string(WBC_CONFIG_DIRECTORY) + "/legged_wbc.info";
    settings.urdfFile = std::string(MPC_CONFIG_DIRECTORY) + "/meldog.urdf";
    return settings;
  }

  // Height of the flat terrain of the simulator
  constexpr scalar_t terrainHeight = 0.5;

  terrain_model::PlanarTerrainModel createFlatTerrain(scalar_t height)
  {
    return terrain_model::PlanarTerrainModel(terrain_model::TerrainPlane(
      terrain_model::vector3_t(0.0, 0.0, height), terrain_model::matrix3_t::Identity()));
  }

  // Robot does not move (no physics): state of the reset with all feet in contact, time grows
  class StandingSimulator: public Simulator
  {
    public:
      StandingSimulator(std::vector<std::string> jointNames, std::vector<std::string> endEffectorNames):
        jointNames_(std::move(jointNames)), endEffectorNames_(std::move(endEffectorNames)),
        terrain_(createFlatTerrain(terrainHeight)) {}

      const std::vector<std::string>& getJointNames() const override { return jointNames_; }

      const std::vector<std::string>& getEndEffectorNames() const override { return endEffectorNames_; }

      const terrain_model::TerrainModel& getTerrain() const override { return terrain_; }

      const std::vector<StartPlace>& getStartPlaces() const override { return startPlaces; }

      void randomize(const UniformDistribution& /* uniform */) override
      {
        ++randomizations;
      }

      void reset(const RobotState& state) override
      {
        state_ = state;
        state_.contacts.reset();
        for(size_t i = 0; i < endEffectorNames_.size(); ++i) state_.contacts.set(i);
        state_.contactsValid = true;
        externalForce.setZero();
      }

      void setBaseExternalForce(const vector3_t& force) override
      {
        externalForce = force;
      }

      void step(const JointCommand& /* command */, scalar_t duration) override
      {
        state_.time += duration;
        ++steps;
      }

      const RobotState& getState() const override { return state_; }

      size_t steps = 0;
      size_t randomizations = 0;
      vector3_t externalForce = vector3_t::Zero();

      std::vector<StartPlace> startPlaces = {{"first", 0.0, 0.0, 0.0}, {"second", 2.0, -1.0, 0.5},
        {"third", -3.0, 0.0, 0.0}};

    private:
      std::vector<std::string> jointNames_;
      std::vector<std::string> endEffectorNames_;
      terrain_model::PlanarTerrainModel terrain_;
      RobotState state_;
  };

  std::unique_ptr<StandingSimulator> createSimulator(const LocomotionController& controller)
  {
    return std::make_unique<StandingSimulator>(controller.getJointNames(), controller.getEndEffectorNames());
  }

  std::string writeSettingsFile(const std::string& content)
  {
    const std::string path = (std::filesystem::temp_directory_path() / "legged_environment_test.info").string();
    std::ofstream file(path);
    file << content;
    return path;
  }
} // namespace

TEST(LeggedEnvironmentSettingsTest, loader)
{
  const auto settings = loadLeggedEnvironmentSettings(ENVIRONMENT_CONFIG_FILE, "legged_environment_settings", false);
  EXPECT_DOUBLE_EQ(settings.decisionPeriod, 0.1);
  EXPECT_EQ(settings.initialJointPositions.size(), Definitions::JOINT_NUMBER);
  EXPECT_DOUBLE_EQ(settings.phaseOffsetStep, 0.25);
  EXPECT_EQ(settings.maximumConsecutiveWbcFailures, 10u);
  EXPECT_DOUBLE_EQ(settings.mpcDivergencePenalty, 1.0);
  EXPECT_EQ(settings.maximumConsecutiveMpcDivergences, 10u);

  // Every key is required: file without the last key
  std::ifstream file(ENVIRONMENT_CONFIG_FILE);
  std::string content((std::istreambuf_iterator<char>(file)), std::istreambuf_iterator<char>());
  const size_t keyPosition = content.find("  maximumConsecutiveMpcDivergences");
  ASSERT_NE(keyPosition, std::string::npos);
  std::string missingKey = content;
  missingKey.erase(keyPosition, content.find('\n', keyPosition) - keyPosition);
  EXPECT_THROW(loadLeggedEnvironmentSettings(writeSettingsFile(missingKey), "legged_environment_settings", false),
    std::invalid_argument);

  // Joint block without its position
  const auto& firstJoint = settings.initialJointPositions.begin()->first;
  std::string missingPosition = content;
  const size_t jointPosition = missingPosition.find(firstJoint);
  ASSERT_NE(jointPosition, std::string::npos);
  const size_t positionPosition = missingPosition.find("position", jointPosition);
  missingPosition.replace(positionPosition, std::string("position").size(), "velocity");
  EXPECT_THROW(loadLeggedEnvironmentSettings(writeSettingsFile(missingPosition), "legged_environment_settings",
    false), std::invalid_argument);

  // Values are checked
  std::string wrongRange = content;
  const size_t swingPosition = wrongRange.find("maximumSwingRatio           0.6");
  ASSERT_NE(swingPosition, std::string::npos);
  wrongRange.replace(swingPosition, std::string("maximumSwingRatio           0.6").size(), "maximumSwingRatio 1.5");
  EXPECT_THROW(loadLeggedEnvironmentSettings(writeSettingsFile(wrongRange), "legged_environment_settings", false),
    std::invalid_argument);

  auto wrongFilter = settings;
  wrongFilter.actionFilterFactor = 1.0;
  EXPECT_THROW(checkLeggedEnvironmentSettings(wrongFilter), std::invalid_argument);

  auto wrongSwingPhase = settings;
  wrongSwingPhase.maximumSwingMidpointPhase = 1.0;
  EXPECT_THROW(checkLeggedEnvironmentSettings(wrongSwingPhase), std::invalid_argument);

  auto wrongResolution = settings;
  wrongResolution.terrainHeightResolution = 0.0;
  EXPECT_THROW(checkLeggedEnvironmentSettings(wrongResolution), std::invalid_argument);

  auto noDivergences = settings;
  noDivergences.maximumConsecutiveMpcDivergences = 0;
  EXPECT_THROW(checkLeggedEnvironmentSettings(noDivergences), std::invalid_argument);

  // Maximum accelerations of the command smoothing: positive
  EXPECT_DOUBLE_EQ(settings.maximumHeadingAcceleration, 1.0);
  EXPECT_DOUBLE_EQ(settings.maximumLateralAcceleration, 0.6);
  EXPECT_DOUBLE_EQ(settings.maximumYawAcceleration, 1.6);
  auto noAcceleration = settings;
  noAcceleration.maximumLateralAcceleration = 0.0;
  EXPECT_THROW(checkLeggedEnvironmentSettings(noAcceleration), std::invalid_argument);
  auto infiniteAcceleration = settings;
  infiniteAcceleration.maximumYawAcceleration = std::numeric_limits<scalar_t>::infinity();
  EXPECT_THROW(checkLeggedEnvironmentSettings(infiniteAcceleration), std::invalid_argument);

  auto negativePenalty = settings;
  negativePenalty.mpcDivergencePenalty = -1.0;
  EXPECT_THROW(checkLeggedEnvironmentSettings(negativePenalty), std::invalid_argument);

  auto wrongProbability = settings;
  wrongProbability.zeroCommandProbability = 1.5;
  EXPECT_THROW(checkLeggedEnvironmentSettings(wrongProbability), std::invalid_argument);

  auto noCommandDuration = settings;
  noCommandDuration.minimumCommandDuration = 0.0;
  EXPECT_THROW(checkLeggedEnvironmentSettings(noCommandDuration), std::invalid_argument);

  auto wrongPushForce = settings;
  wrongPushForce.minimumShortPushForce = 2.0 * wrongPushForce.maximumShortPushForce + 1.0;
  EXPECT_THROW(checkLeggedEnvironmentSettings(wrongPushForce), std::invalid_argument);

  auto noPushDuration = settings;
  noPushDuration.minimumLongPushDuration = 0.0;
  EXPECT_THROW(checkLeggedEnvironmentSettings(noPushDuration), std::invalid_argument);

  auto negativeNoise = settings;
  negativeNoise.jointVelocityObservationNoise = -0.1;
  EXPECT_THROW(checkLeggedEnvironmentSettings(negativeNoise), std::invalid_argument);
}

TEST(TerrainSamplingTest, heightsAroundBase)
{
  // Slope: height grows 0.2 m per 1 m of the world x axis
  const scalar_t slope = 0.2;
  const terrain_model::vector3_t normal = terrain_model::vector3_t(-slope, 0.0, 1.0).normalized();
  const terrain_model::PlanarTerrainModel terrain(terrain_model::TerrainPlane(
    terrain_model::vector3_t(0.0, 0.0, terrainHeight),
    terrain_model::TerrainPlane::getOrientationWorldToTerrainFromSurfaceNormalInWorld(normal)));

  const terrain_model::vector2_t basePosition(5.0, -2.0);
  EXPECT_NEAR(getGroundHeight(terrain, basePosition), terrainHeight + 5.0 * slope, 1e-9);
  EXPECT_NEAR(getTerrainHeight(terrain, basePosition), terrainHeight + 5.0 * slope, 1e-9);

  const size_t headingPoints = Definitions::TERRAIN_HEADING_POINT_NUMBER;
  const size_t lateralPoints = Definitions::TERRAIN_LATERAL_POINT_NUMBER;
  const scalar_t resolution = 0.1;
  const scalar_t frontOffset = 0.5 * static_cast<scalar_t>(headingPoints - 1) * resolution;
  const scalar_t leftOffset = 0.5 * static_cast<scalar_t>(lateralPoints - 1) * resolution;

  // Robot goes up the slope: higher in the front, level sideways
  auto heights = getTerrainHeightsAroundBase(terrain, basePosition, 0.0, resolution);
  EXPECT_NEAR(heights.front(), -slope * frontOffset, 1e-9);
  EXPECT_NEAR(heights[lateralPoints - 1], -slope * frontOffset, 1e-9);
  EXPECT_NEAR(heights.back(), slope * frontOffset, 1e-9);

  // Robot along the world y axis: its right side is higher
  heights = getTerrainHeightsAroundBase(terrain, basePosition, M_PI_2, resolution);
  EXPECT_NEAR(heights.front(), slope * leftOffset, 1e-9);
  EXPECT_NEAR(heights[lateralPoints - 1], -slope * leftOffset, 1e-9);
  EXPECT_NEAR(heights.back(), -slope * leftOffset, 1e-9);
}

TEST(LeggedEnvironmentTest, robotAndSimulatorChecks)
{
  const auto settings = loadLeggedEnvironmentSettings(ENVIRONMENT_CONFIG_FILE, "legged_environment_settings", false);
  const LocomotionController controller(createControllerSettings());

  // Joint order of the simulator differs
  auto jointNames = controller.getJointNames();
  std::swap(jointNames[0], jointNames[1]);
  EXPECT_THROW(LeggedEnvironment(settings, createControllerSettings(),
    std::make_unique<StandingSimulator>(jointNames, controller.getEndEffectorNames())), std::invalid_argument);

  EXPECT_THROW(LeggedEnvironment(settings, createControllerSettings(), nullptr), std::invalid_argument);

  // Simulator without start places
  auto noStartPlaces = createSimulator(controller);
  noStartPlaces->startPlaces.clear();
  EXPECT_THROW(LeggedEnvironment(settings, createControllerSettings(), std::move(noStartPlaces)),
    std::invalid_argument);

  // Initial position of a joint is missing or of an unknown joint
  auto missingJoint = settings;
  missingJoint.initialJointPositions.erase(controller.getJointNames().front());
  EXPECT_THROW(LeggedEnvironment(missingJoint, createControllerSettings(), createSimulator(controller)),
    std::invalid_argument);
  auto unknownJoint = settings;
  unknownJoint.initialJointPositions["unknown_joint"] = 0.0;
  EXPECT_THROW(LeggedEnvironment(unknownJoint, createControllerSettings(), createSimulator(controller)),
    std::invalid_argument);

  // Decision period is not a multiple of the WBC period
  auto wrongPeriod = settings;
  wrongPeriod.decisionPeriod = 0.101;
  EXPECT_THROW(LeggedEnvironment(wrongPeriod, createControllerSettings(), createSimulator(controller)),
    std::invalid_argument);
}

TEST(LeggedEnvironmentTest, episode)
{
  auto settings = loadLeggedEnvironmentSettings(ENVIRONMENT_CONFIG_FILE, "legged_environment_settings", false);
  settings.settleDuration = 0.1;
  settings.actionFilterFactor = 0.0;
  const LocomotionController controller(createControllerSettings());
  auto simulatorPointer = createSimulator(controller);
  StandingSimulator& simulator = *simulatorPointer;
  LeggedEnvironment environment(settings, createControllerSettings(), std::move(simulatorPointer));

  // Deterministic reset: midpoints of the ranges, robot stands during settling, simulator is randomized
  const auto midpoint = [](scalar_t minimum, scalar_t maximum) {return 0.5 * (minimum + maximum);};
  environment.reset(midpoint);
  EXPECT_FALSE(environment.isTerminated()) << environment.getTerminationReason();
  EXPECT_EQ(simulator.steps, 50u);
  EXPECT_EQ(simulator.randomizations, 1u);
  EXPECT_NEAR(environment.getSampledCommand()[0], 0.15, 1e-12);

  // Command of the controller starts from zero (standing robot), it is smoothed in the steps
  for(const scalar_t velocity: environment.getCommand()) EXPECT_EQ(velocity, 0.0);

  // Start place in the middle of the list, base above the terrain
  EXPECT_EQ(environment.getStartPlace().name, "second");
  const auto& initialState = simulator.getState();
  EXPECT_NEAR(initialState.basePosition.x(), 2.0, 1e-12);
  EXPECT_NEAR(initialState.basePosition.y(), -1.0, 1e-12);
  EXPECT_NEAR(initialState.basePosition.z(), terrainHeight + settings.initialBaseHeight, 1e-9);
  EXPECT_NEAR(initialState.baseOrientation.angularDistance(Eigen::Quaternion<scalar_t>(
    Eigen::AngleAxis<scalar_t>(0.5, Eigen::Matrix<scalar_t, 3, 1>::UnitZ()))), 0.0, 1e-9);

  // Trot with a small upward force
  LeggedEnvironment::Action action;
  action.fill(0.0);
  action[Definitions::STEPPING_FREQUENCY_INDEX] = -0.2;  // 1.6 Hz
  action[Definitions::SWING_RATIO_INDEX] = 0.0;           // swing ratio 0.4
  action[Definitions::PHASE_OFFSETS_INDEX] = -1.0;        // -0.5: trot
  action[Definitions::PHASE_OFFSETS_INDEX + 1] = -1.0;
  action[Definitions::PHASE_OFFSETS_INDEX + 2] = 0.0;
  action[Definitions::SWING_PARAMETERS_INDEX] = 0.5;      // swing height 0.12 m of the first end effector
  action[Definitions::WRENCH_INDEX + 2] = 0.1;            // 0.1 of the maximum force up

  simulator.steps = 0;
  environment.step(action, midpoint);
  EXPECT_EQ(simulator.steps, 50u);
  EXPECT_FALSE(environment.isTerminated()) << environment.getTerminationReason();
  EXPECT_TRUE(std::isfinite(environment.getReward()));
  EXPECT_EQ(environment.getMpcDivergences(), 0u);
  EXPECT_NEAR(environment.getCommand()[0], std::min(0.15, settings.maximumHeadingAcceleration
    * settings.decisionPeriod), 1e-9);

  const auto& gait = environment.getController().getGaitParameters();
  EXPECT_NEAR(gait.steppingFrequency, 1.6, 1e-12);
  EXPECT_NEAR(gait.swingRatio, 0.4, 1e-12);
  ASSERT_EQ(gait.phaseOffsets.size(), Definitions::PHASE_OFFSETS_DIM);
  EXPECT_NEAR(gait.phaseOffsets[0], -0.5, 1e-12);
  EXPECT_NEAR(gait.phaseOffsets[2], 0.0, 1e-12);
  EXPECT_NEAR(environment.getController().getExternalWrench()(2), 0.1 * settings.maximumForce, 1e-12);

  // Observation: finite, gravity of the standing robot, times in [0, 1], previous action
  LeggedEnvironment::Observation observation;
  environment.observe(observation);
  for(size_t i = 0; i < Definitions::OBSERVATION_DIM; ++i)
  {
    EXPECT_TRUE(std::isfinite(observation[i])) << "element " << i;
  }
  EXPECT_NEAR(observation[Definitions::GRAVITY_INDEX + 2], -1.0, 1e-9);
  for(size_t i = 0; i < Definitions::END_EFFECTOR_NUMBER; ++i)
  {
    const size_t index = Definitions::CONTACTS_INDEX + Definitions::CONTACT_DIM * i;
    EXPECT_GE(observation[index + 2], 0.0);
    EXPECT_LE(observation[index + 2], 1.0);
    EXPECT_GE(observation[index + 3], 0.0);
    EXPECT_LE(observation[index + 3], 1.0);
  }
  EXPECT_DOUBLE_EQ(observation[Definitions::PREVIOUS_ACTION_INDEX + Definitions::STEPPING_FREQUENCY_INDEX], -0.2);

  // Base height is above the terrain, terrain around the robot is flat
  EXPECT_NEAR(observation[Definitions::BASE_HEIGHT_INDEX], settings.initialBaseHeight, 1e-9);
  for(size_t i = 0; i < Definitions::TERRAIN_HEIGHTS_DIM; ++i)
  {
    EXPECT_NEAR(observation[Definitions::TERRAIN_HEIGHTS_INDEX + i], 0.0, 1e-9);
  }

  // Initial joint positions by names
  const auto& jointNames = environment.getController().getJointNames();
  for(size_t i = 0; i < Definitions::JOINT_NUMBER; ++i)
  {
    EXPECT_NEAR(observation[Definitions::JOINT_POSITIONS_INDEX + i], settings.initialJointPositions.at(jointNames[i]),
      settings.initialJointPositionNoise + 1e-12) << jointNames[i];
  }

  // Names of the elements with joint and end effector names, all different
  const auto& endEffectorNames = environment.getController().getEndEffectorNames();
  const auto& actionNames = environment.getActionNames();
  const auto& observationNames = environment.getObservationNames();
  EXPECT_EQ(actionNames[Definitions::PHASE_OFFSETS_INDEX], "phase_offset_" + endEffectorNames[1]);
  EXPECT_EQ(actionNames[Definitions::SWING_PARAMETERS_INDEX], "swing_height_" + endEffectorNames[0]);
  EXPECT_EQ(observationNames[Definitions::TERRAIN_HEIGHTS_INDEX], "terrain_height_0_0");
  EXPECT_EQ(observationNames[Definitions::JOINT_TORQUES_INDEX], "joint_torque_" + jointNames[0]);
  EXPECT_EQ(observationNames[Definitions::CONTACTS_INDEX + 2], "time_to_touchdown_" + endEffectorNames[0]);
  EXPECT_EQ(observationNames[Definitions::PREVIOUS_ACTION_INDEX + Definitions::WRENCH_INDEX],
    "previous_wrench_force_x");
  const std::set<std::string> uniqueNames(observationNames.begin(), observationNames.end());
  EXPECT_EQ(uniqueNames.size(), Definitions::OBSERVATION_DIM);
  for(const auto& name: observationNames) EXPECT_FALSE(name.empty());

  // Actions out of range are clipped
  action.fill(5.0);
  environment.step(action, midpoint);
  EXPECT_NEAR(environment.getController().getGaitParameters().steppingFrequency, 2.5, 1e-12);
  environment.observe(observation);
  EXPECT_DOUBLE_EQ(observation[Definitions::OBSERVATION_DIM - 1], 1.0);
}

// Gait of a policy changes in every decision, MPC has to work with all of them (also after many changes)
TEST(LeggedEnvironmentTest, randomGaits)
{
  auto settings = loadLeggedEnvironmentSettings(ENVIRONMENT_CONFIG_FILE, "legged_environment_settings", false);
  settings.settleDuration = 0.0;
  const LocomotionController controller(createControllerSettings());
  LeggedEnvironment environment(settings, createControllerSettings(), createSimulator(controller));

  std::mt19937 generator(0);
  const auto uniform = [&generator](scalar_t minimum, scalar_t maximum)
  {
    return std::uniform_real_distribution<scalar_t>(0.0, 1.0)(generator) * (maximum - minimum) + minimum;
  };

  LeggedEnvironment::Action action;
  action.fill(0.0);
  environment.reset(uniform);
  for(size_t i = 0; i < 150; ++i)
  {
    // Robot does not move, so the MPC can diverge and end the episode
    if(environment.isTerminated()) environment.reset(uniform);

    action[Definitions::STEPPING_FREQUENCY_INDEX] = uniform(-1.0, 1.0);
    action[Definitions::SWING_RATIO_INDEX] = uniform(-1.0, 1.0);
    for(size_t j = 0; j < Definitions::PHASE_OFFSETS_DIM; ++j)
    {
      action[Definitions::PHASE_OFFSETS_INDEX + j] = uniform(-1.0, 1.0);
    }
    environment.step(action, uniform);
    EXPECT_TRUE(std::isfinite(environment.getReward()));
  }
}

// Applied action is filtered, the first decision of an episode is not
TEST(LeggedEnvironmentTest, actionFilter)
{
  auto settings = loadLeggedEnvironmentSettings(ENVIRONMENT_CONFIG_FILE, "legged_environment_settings", false);
  settings.settleDuration = 0.0;
  settings.actionFilterFactor = 0.75;
  const LocomotionController controller(createControllerSettings());
  LeggedEnvironment environment(settings, createControllerSettings(), createSimulator(controller));
  const auto midpoint = [](scalar_t minimum, scalar_t maximum) {return 0.5 * (minimum + maximum);};
  const auto frequency = [&settings](scalar_t action)
  {
    return settings.minimumSteppingFrequency + 0.5 * (action + 1.0)
      * (settings.maximumSteppingFrequency - settings.minimumSteppingFrequency);
  };

  LeggedEnvironment::Action action;
  action.fill(0.0);
  environment.reset(midpoint);
  action[Definitions::STEPPING_FREQUENCY_INDEX] = -1.0;
  environment.step(action, midpoint);
  EXPECT_NEAR(environment.getController().getGaitParameters().steppingFrequency, frequency(-1.0), 1e-12);

  action[Definitions::STEPPING_FREQUENCY_INDEX] = 1.0;
  environment.step(action, midpoint);
  EXPECT_NEAR(environment.getController().getGaitParameters().steppingFrequency, frequency(-0.5), 1e-12);
  LeggedEnvironment::Observation observation;
  environment.observe(observation);
  EXPECT_NEAR(observation[Definitions::PREVIOUS_ACTION_INDEX + Definitions::STEPPING_FREQUENCY_INDEX], -0.5, 1e-12);

  // New episode starts without the filter
  environment.reset(midpoint);
  environment.step(action, midpoint);
  EXPECT_NEAR(environment.getController().getGaitParameters().steppingFrequency, frequency(1.0), 1e-12);
}

// Velocity command changes after its duration (rounded to decisions), the controller and the observation get it
TEST(LeggedEnvironmentTest, commandChanges)
{
  auto settings = loadLeggedEnvironmentSettings(ENVIRONMENT_CONFIG_FILE, "legged_environment_settings", false);
  settings.settleDuration = 0.0;
  settings.minimumCommandDuration = settings.maximumCommandDuration = 0.29;
  settings.zeroCommandProbability = 0.0;
  settings.maximumConsecutiveMpcDivergences = 1000000;
  settings.maximumConsecutiveWbcFailures = 1000000;
  // Small commands (the simulated robot does not move, the MPC plans from the standing robot) and accelerations,
  // so that the command reaches the sampled ones only after some decisions
  settings.minimumHeadingVelocity = -0.1;
  settings.maximumHeadingVelocity = 0.2;
  settings.minimumLateralVelocity = -0.1;
  settings.maximumLateralVelocity = 0.1;
  settings.minimumYawRate = -0.3;
  settings.maximumYawRate = 0.3;
  settings.maximumHeadingAcceleration = 0.5;
  settings.maximumLateralAcceleration = 0.3;
  settings.maximumYawAcceleration = 0.8;
  const LocomotionController controller(createControllerSettings());
  LeggedEnvironment environment(settings, createControllerSettings(), createSimulator(controller));

  // Minimum of the ranges first, then maximum
  bool maximum = false;
  const auto uniform = [&maximum](scalar_t minimumValue, scalar_t maximumValue)
  {
    return maximum ? maximumValue : minimumValue;
  };

  LeggedEnvironment::Action action;
  action.fill(0.0);
  action[Definitions::PHASE_OFFSETS_INDEX] = -1.0;
  action[Definitions::PHASE_OFFSETS_INDEX + 1] = -1.0;
  environment.reset(uniform);
  const std::array<scalar_t, 3> minimumCommand = {settings.minimumHeadingVelocity,
    settings.minimumLateralVelocity, settings.minimumYawRate};
  const std::array<scalar_t, 3> maximumCommand = {settings.maximumHeadingVelocity,
    settings.maximumLateralVelocity, settings.maximumYawRate};
  for(size_t i = 0; i < 3; ++i) EXPECT_DOUBLE_EQ(environment.getSampledCommand()[i], minimumCommand[i]);

  // Command of the controller starts from zero and moves towards the sampled command with the maximum accelerations
  // (in every controller step, so by the maximum acceleration times the decision period in a decision), it does not
  // pass the sampled command
  const std::array<scalar_t, 3> maximumChanges = {settings.maximumHeadingAcceleration * settings.decisionPeriod,
    settings.maximumLateralAcceleration * settings.decisionPeriod, settings.maximumYawAcceleration
    * settings.decisionPeriod};
  std::array<scalar_t, 3> expectedCommand = {0.0, 0.0, 0.0};
  for(const scalar_t velocity: environment.getCommand()) EXPECT_EQ(velocity, 0.0);
  const auto expectSmoothedCommand = [&](const std::array<scalar_t, 3>& sampledCommand, size_t decision)
  {
    for(size_t i = 0; i < 3; ++i)
    {
      const scalar_t difference = sampledCommand[i] - expectedCommand[i];
      expectedCommand[i] = std::abs(difference) <= maximumChanges[i] ? sampledCommand[i] :
        expectedCommand[i] + std::copysign(maximumChanges[i], difference);
      EXPECT_NEAR(environment.getCommand()[i], expectedCommand[i], 1e-9) << "decision " << decision << ", " << i;
    }
  };

  // 0.29 s: 3 decisions with the first command, then the maximum is sampled
  maximum = true;
  for(size_t i = 0; i < 3; ++i)
  {
    environment.step(action, uniform);
    ASSERT_FALSE(environment.isTerminated()) << environment.getTerminationReason();
    expectSmoothedCommand(minimumCommand, i);
  }
  for(size_t i = 0; i < 3; ++i) EXPECT_DOUBLE_EQ(environment.getSampledCommand()[i], maximumCommand[i]);

  // Observation has the smoothed command
  LeggedEnvironment::Observation observation;
  environment.observe(observation);
  EXPECT_NEAR(observation[Definitions::COMMAND_INDEX], expectedCommand[0] / settings.linearVelocityScale, 1e-9);
  EXPECT_NEAR(observation[Definitions::COMMAND_INDEX + 1], expectedCommand[1] / settings.linearVelocityScale, 1e-9);
  EXPECT_NEAR(observation[Definitions::COMMAND_INDEX + 5], expectedCommand[2] / settings.angularVelocityScale,
    1e-9);

  // Towards the maximum (sampled again after every 3 decisions), reached exactly after at most 7 decisions
  for(size_t i = 3; i < 13; ++i)
  {
    environment.step(action, uniform);
    ASSERT_FALSE(environment.isTerminated()) << environment.getTerminationReason();
    expectSmoothedCommand(maximumCommand, i);
  }
  for(size_t i = 0; i < 3; ++i) EXPECT_EQ(environment.getCommand()[i], maximumCommand[i]);

  // Zero command (standing in place): the command stays zero
  settings.zeroCommandProbability = 1.0;
  LeggedEnvironment standing(settings, createControllerSettings(), createSimulator(controller));
  maximum = false;
  standing.reset(uniform);
  for(const scalar_t velocity: standing.getSampledCommand()) EXPECT_EQ(velocity, 0.0);
  standing.step(action, uniform);
  for(const scalar_t velocity: standing.getCommand()) EXPECT_EQ(velocity, 0.0);
}

// Large maximum accelerations: the command of the controller is the sampled one after the first controller step
// (midpoints of the ranges: a small command, a step from standing to a large one can make the MPC fail)
TEST(LeggedEnvironmentTest, commandWithoutSmoothing)
{
  auto settings = loadLeggedEnvironmentSettings(ENVIRONMENT_CONFIG_FILE, "legged_environment_settings", false);
  settings.settleDuration = 0.0;
  settings.zeroCommandProbability = 0.0;
  settings.maximumHeadingAcceleration = settings.maximumLateralAcceleration = settings.maximumYawAcceleration = 1e9;
  const LocomotionController controller(createControllerSettings());
  LeggedEnvironment environment(settings, createControllerSettings(), createSimulator(controller));

  const auto midpoint = [](scalar_t minimum, scalar_t maximum) {return 0.5 * (minimum + maximum);};
  environment.reset(midpoint);
  LeggedEnvironment::Action action;
  action.fill(0.0);
  environment.step(action, midpoint);
  ASSERT_FALSE(environment.isTerminated()) << environment.getTerminationReason();
  for(size_t i = 0; i < 3; ++i) EXPECT_EQ(environment.getCommand()[i], environment.getSampledCommand()[i]);
  EXPECT_DOUBLE_EQ(environment.getCommand()[0], 0.5 * (settings.minimumHeadingVelocity
    + settings.maximumHeadingVelocity));
}

// Short pushes at the center of mass of the base: start after the time between pushes, end after their duration
TEST(LeggedEnvironmentTest, pushes)
{
  auto settings = loadLeggedEnvironmentSettings(ENVIRONMENT_CONFIG_FILE, "legged_environment_settings", false);
  settings.settleDuration = 0.0;
  settings.minimumTimeBetweenPushes = settings.maximumTimeBetweenPushes = 0.1;
  settings.shortPushProbability = 1.0;
  settings.minimumShortPushForce = settings.maximumShortPushForce = 50.0;
  settings.minimumShortPushDuration = settings.maximumShortPushDuration = 0.1;

  // Robot does not move, episodes are not ended by the controller
  settings.maximumConsecutiveMpcDivergences = 1000000;
  settings.maximumConsecutiveWbcFailures = 1000000;
  const LocomotionController controller(createControllerSettings());
  auto simulatorPointer = createSimulator(controller);
  StandingSimulator& simulator = *simulatorPointer;
  LeggedEnvironment environment(settings, createControllerSettings(), std::move(simulatorPointer));

  // Midpoint: direction 0, along the world x axis. Trot
  const auto midpoint = [](scalar_t minimum, scalar_t maximum) {return 0.5 * (minimum + maximum);};
  LeggedEnvironment::Action action;
  action.fill(0.0);
  action[Definitions::PHASE_OFFSETS_INDEX] = -1.0;
  action[Definitions::PHASE_OFFSETS_INDEX + 1] = -1.0;
  environment.reset(midpoint);
  EXPECT_EQ(environment.getPushForce(), vector3_t::Zero());

  // Decisions of 0.1 s: push in the second one, the next one starts 0.1 s after its end
  const std::vector<bool> pushed = {false, true, false, true};
  for(size_t i = 0; i < pushed.size(); ++i)
  {
    environment.step(action, midpoint);
    ASSERT_FALSE(environment.isTerminated()) << environment.getTerminationReason();
    const vector3_t expected = pushed[i] ? vector3_t(50.0, 0.0, 0.0) : vector3_t::Zero();
    EXPECT_LT((environment.getPushForce() - expected).norm(), 1e-9) << "decision " << i;
    EXPECT_LT((simulator.externalForce - expected).norm(), 1e-9) << "decision " << i;
  }

  // Long pushes last several decisions
  settings.shortPushProbability = 0.0;
  settings.minimumLongPushForce = settings.maximumLongPushForce = 20.0;
  settings.minimumLongPushDuration = settings.maximumLongPushDuration = 0.3;
  LeggedEnvironment longPushes(settings, createControllerSettings(), createSimulator(controller));
  longPushes.reset(midpoint);
  size_t pushedDecisions = 0;
  for(size_t i = 0; i < 5; ++i)
  {
    longPushes.step(action, midpoint);
    ASSERT_FALSE(longPushes.isTerminated()) << longPushes.getTerminationReason();
    if(!longPushes.getPushForce().isZero()) ++pushedDecisions;
  }
  EXPECT_EQ(pushedDecisions, 3u);
}

// Noise of the measured state in the observation, not of the command and actions, constant until the next step
TEST(LeggedEnvironmentTest, observationNoise)
{
  auto settings = loadLeggedEnvironmentSettings(ENVIRONMENT_CONFIG_FILE, "legged_environment_settings", false);
  settings.settleDuration = 0.0;
  settings.initialJointPositionNoise = 0.0;
  settings.minimumShortPushForce = settings.maximumShortPushForce = 0.0;
  settings.minimumLongPushForce = settings.maximumLongPushForce = 0.0;
  const LocomotionController controller(createControllerSettings());
  LeggedEnvironment environment(settings, createControllerSettings(), createSimulator(controller));

  // Maximum of every range: noise is its maximum
  const auto maximum = [](scalar_t, scalar_t maximumValue) {return maximumValue;};
  environment.reset(maximum);
  ASSERT_FALSE(environment.isTerminated()) << environment.getTerminationReason();

  LeggedEnvironment::Observation observation;
  environment.observe(observation);
  EXPECT_NEAR(observation[Definitions::BASE_VELOCITY_INDEX], settings.linearVelocityObservationNoise
    / settings.linearVelocityScale, 1e-9);
  EXPECT_NEAR(observation[Definitions::BASE_VELOCITY_INDEX + 5], settings.angularVelocityObservationNoise
    / settings.angularVelocityScale, 1e-9);
  EXPECT_NEAR(observation[Definitions::GRAVITY_INDEX + 2], -1.0 + settings.gravityObservationNoise, 1e-9);
  EXPECT_NEAR(observation[Definitions::BASE_HEIGHT_INDEX], settings.initialBaseHeight
    + settings.baseHeightObservationNoise, 1e-9);
  const auto& jointNames = environment.getController().getJointNames();
  EXPECT_NEAR(observation[Definitions::JOINT_POSITIONS_INDEX], settings.initialJointPositions.at(jointNames[0])
    + settings.jointPositionObservationNoise, 1e-9);
  EXPECT_NEAR(observation[Definitions::JOINT_VELOCITIES_INDEX], settings.jointVelocityObservationNoise
    / settings.jointVelocityScale, 1e-9);
  EXPECT_NEAR(observation[Definitions::TERRAIN_HEIGHTS_INDEX], settings.terrainHeightObservationNoise
    / settings.maximumTerrainHeight, 1e-9);
  // Command of the controller without noise (smoothed, zero after the reset)
  EXPECT_EQ(environment.getCommand()[0], 0.0);
  EXPECT_NEAR(observation[Definitions::COMMAND_INDEX], 0.0, 1e-12);

  // The same observation until the next step
  LeggedEnvironment::Observation again;
  environment.observe(again);
  EXPECT_EQ(observation, again);

  // No noise with midpoints
  LeggedEnvironment::Action action;
  action.fill(0.0);
  const auto midpoint = [](scalar_t minimum, scalar_t maximumValue) {return 0.5 * (minimum + maximumValue);};
  environment.step(action, midpoint);
  environment.observe(observation);
  EXPECT_NEAR(observation[Definitions::GRAVITY_INDEX + 2], -1.0, 1e-9);
  EXPECT_NEAR(observation[Definitions::BASE_HEIGHT_INDEX], settings.initialBaseHeight, 1e-9);
  EXPECT_GT(environment.getCommand()[0], 0.0);
  EXPECT_NEAR(observation[Definitions::COMMAND_INDEX], environment.getCommand()[0] / settings.linearVelocityScale,
    1e-12);
}

// Callback is called after every control step of a decision with the stepped simulator, an empty one is removed
TEST(LeggedEnvironmentTest, controlStepCallback)
{
  auto settings = loadLeggedEnvironmentSettings(ENVIRONMENT_CONFIG_FILE, "legged_environment_settings", false);
  settings.settleDuration = 0.0;
  settings.minimumShortPushForce = settings.maximumShortPushForce = 0.0;
  settings.minimumLongPushForce = settings.maximumLongPushForce = 0.0;
  settings.maximumConsecutiveMpcDivergences = 1000000;
  settings.maximumConsecutiveWbcFailures = 1000000;
  const LocomotionController controller(createControllerSettings());
  LeggedEnvironment environment(settings, createControllerSettings(), createSimulator(controller));

  const auto midpoint = [](scalar_t minimum, scalar_t maximum) {return 0.5 * (minimum + maximum);};
  LeggedEnvironment::Action action;
  action.fill(0.0);
  environment.reset(midpoint);
  ASSERT_FALSE(environment.isTerminated()) << environment.getTerminationReason();

  std::vector<scalar_t> times;
  environment.setControlStepCallback([&]() { times.push_back(environment.getSimulator().getState().time); });
  const scalar_t startTime = environment.getSimulator().getState().time;
  environment.step(action, midpoint);
  ASSERT_FALSE(environment.isTerminated()) << environment.getTerminationReason();

  const scalar_t controlPeriod = environment.getController().getControlPeriod();
  const auto stepNumber = static_cast<size_t>(std::lround(settings.decisionPeriod / controlPeriod));
  ASSERT_EQ(times.size(), stepNumber);
  for(size_t i = 0; i < stepNumber; ++i)
  {
    EXPECT_NEAR(times[i], startTime + static_cast<scalar_t>(i + 1) * controlPeriod, 1e-9);
  }

  environment.setControlStepCallback({});
  environment.step(action, midpoint);
  EXPECT_EQ(times.size(), stepNumber);
}

// Reward terms of a step sum to its reward, statistics of the episode sum its steps and are cleared by a reset
TEST(LeggedEnvironmentTest, episodeStatistics)
{
  auto settings = loadLeggedEnvironmentSettings(ENVIRONMENT_CONFIG_FILE, "legged_environment_settings", false);
  settings.settleDuration = 0.0;
  settings.minimumShortPushForce = settings.maximumShortPushForce = 0.0;
  settings.minimumLongPushForce = settings.maximumLongPushForce = 0.0;
  // Sampled command in the first controller step, so the mean velocity error is the norm of the command
  settings.maximumHeadingAcceleration = settings.maximumLateralAcceleration = settings.maximumYawAcceleration = 1e9;
  const LocomotionController controller(createControllerSettings());
  LeggedEnvironment environment(settings, createControllerSettings(), createSimulator(controller));

  const auto& names = LeggedEnvironment::getRewardTermNames();
  ASSERT_EQ(names.size(), LeggedEnvironment::REWARD_TERM_NUMBER);
  EXPECT_EQ(names.front(), "linear_velocity");
  EXPECT_EQ(names.back(), "termination");

  const auto midpoint = [](scalar_t minimum, scalar_t maximum) {return 0.5 * (minimum + maximum);};
  environment.reset(midpoint);
  ASSERT_FALSE(environment.isTerminated()) << environment.getTerminationReason();
  EXPECT_EQ(environment.getEpisodeStatistics().decisions, 0u);
  EXPECT_EQ(environment.getEpisodeStatistics().startPlace, environment.getStartPlace().name);

  LeggedEnvironment::Action action;
  action.fill(0.0);
  scalar_t rewardSum = 0.0;
  LeggedEnvironment::RewardTerms termSums{};
  size_t divergences = 0;
  for(size_t k = 0; k < 3; ++k)
  {
    environment.step(action, midpoint);
    ASSERT_FALSE(environment.isTerminated()) << environment.getTerminationReason();
    const auto& terms = environment.getRewardTerms();
    scalar_t termSum = 0.0;
    for(size_t i = 0; i < terms.size(); ++i)
    {
      termSum += terms[i];
      termSums[i] += terms[i];
      // Velocity tracking terms are rewards, the others are penalties
      if(i < 2) EXPECT_GE(terms[i], 0.0) << names[i];
      else EXPECT_LE(terms[i], 0.0) << names[i];
    }
    EXPECT_NEAR(termSum, environment.getReward(), 1e-12);
    EXPECT_GT(terms[0], 0.0);
    EXPECT_DOUBLE_EQ(terms.back(), 0.0);
    rewardSum += environment.getReward();
    divergences += environment.getMpcDivergences();
  }

  const auto& statistics = environment.getEpisodeStatistics();
  EXPECT_EQ(statistics.decisions, 3u);
  EXPECT_NEAR(statistics.reward, rewardSum, 1e-9);
  for(size_t i = 0; i < termSums.size(); ++i) EXPECT_NEAR(statistics.rewardTerms[i], termSums[i], 1e-9) << names[i];
  EXPECT_EQ(statistics.mpcDivergences, divergences);
  // Robot stands (no simulation): the velocity error is the norm of the command
  const auto& command = environment.getCommand();
  EXPECT_NEAR(statistics.linearVelocityError, std::hypot(command[0], command[1]), 1e-9);
  EXPECT_NEAR(statistics.angularVelocityError, std::abs(command[2]), 1e-9);
  EXPECT_FALSE(statistics.terminated);
  EXPECT_TRUE(statistics.terminationReason.empty());

  environment.reset(midpoint);
  EXPECT_EQ(environment.getEpisodeStatistics().decisions, 0u);
  EXPECT_DOUBLE_EQ(environment.getEpisodeStatistics().reward, 0.0);

  // Robot below the minimum height while it stands after the reset: the step only has the termination penalty
  settings.settleDuration = 0.1;
  settings.minimumBaseHeight = settings.initialBaseHeight + 1.0;
  LeggedEnvironment fallingEnvironment(settings, createControllerSettings(), createSimulator(controller));
  fallingEnvironment.reset(midpoint);
  ASSERT_TRUE(fallingEnvironment.isTerminated());
  EXPECT_TRUE(fallingEnvironment.getEpisodeStatistics().terminated);
  fallingEnvironment.step(action, midpoint);
  EXPECT_DOUBLE_EQ(fallingEnvironment.getReward(), -settings.terminationPenalty);
  EXPECT_DOUBLE_EQ(fallingEnvironment.getRewardTerms().back(), -settings.terminationPenalty);
  const auto& fallStatistics = fallingEnvironment.getEpisodeStatistics();
  EXPECT_EQ(fallStatistics.decisions, 1u);
  EXPECT_DOUBLE_EQ(fallStatistics.reward, -settings.terminationPenalty);
  EXPECT_TRUE(fallStatistics.terminated);
  EXPECT_EQ(fallStatistics.terminationReason, "base below the minimum height");

  // Robot falls in the first controller step of a decision: the termination penalty is a term of its reward
  settings.settleDuration = 0.0;
  LeggedEnvironment decisionFallEnvironment(settings, createControllerSettings(), createSimulator(controller));
  decisionFallEnvironment.reset(midpoint);
  ASSERT_FALSE(decisionFallEnvironment.isTerminated());
  decisionFallEnvironment.step(action, midpoint);
  ASSERT_TRUE(decisionFallEnvironment.isTerminated());
  const auto& fallTerms = decisionFallEnvironment.getRewardTerms();
  scalar_t fallTermSum = 0.0;
  for(const scalar_t term: fallTerms) fallTermSum += term;
  EXPECT_DOUBLE_EQ(fallTerms.back(), -settings.terminationPenalty);
  EXPECT_NEAR(fallTermSum, decisionFallEnvironment.getReward(), 1e-12);
  EXPECT_LE(decisionFallEnvironment.getReward(), -settings.terminationPenalty);
  EXPECT_TRUE(decisionFallEnvironment.getEpisodeStatistics().terminated);
  EXPECT_EQ(decisionFallEnvironment.getEpisodeStatistics().decisions, 1u);
}
