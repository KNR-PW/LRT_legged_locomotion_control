#include <gtest/gtest.h>

#include <cmath>
#include <filesystem>
#include <fstream>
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

      void reset(const RobotState& state) override
      {
        state_ = state;
        state_.contacts.reset();
        for(size_t i = 0; i < endEffectorNames_.size(); ++i) state_.contacts.set(i);
        state_.contactsValid = true;
      }

      void step(const JointCommand& /* command */, scalar_t duration) override
      {
        state_.time += duration;
        ++steps;
      }

      const RobotState& getState() const override { return state_; }

      size_t steps = 0;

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

  auto negativePenalty = settings;
  negativePenalty.mpcDivergencePenalty = -1.0;
  EXPECT_THROW(checkLeggedEnvironmentSettings(negativePenalty), std::invalid_argument);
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

  // Deterministic reset: midpoints of the ranges, robot stands during settling
  environment.reset([](scalar_t minimum, scalar_t maximum) {return 0.5 * (minimum + maximum);});
  EXPECT_FALSE(environment.isTerminated()) << environment.getTerminationReason();
  EXPECT_EQ(simulator.steps, 50u);
  EXPECT_NEAR(environment.getCommand()[0], 0.15, 1e-12);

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
  action[Definitions::WRENCH_INDEX + 2] = 0.1;            // 6 N up

  simulator.steps = 0;
  environment.step(action);
  EXPECT_EQ(simulator.steps, 50u);
  EXPECT_FALSE(environment.isTerminated()) << environment.getTerminationReason();
  EXPECT_TRUE(std::isfinite(environment.getReward()));
  EXPECT_EQ(environment.getMpcDivergences(), 0u);

  const auto& gait = environment.getController().getGaitParameters();
  EXPECT_NEAR(gait.steppingFrequency, 1.6, 1e-12);
  EXPECT_NEAR(gait.swingRatio, 0.4, 1e-12);
  ASSERT_EQ(gait.phaseOffsets.size(), Definitions::PHASE_OFFSETS_DIM);
  EXPECT_NEAR(gait.phaseOffsets[0], -0.5, 1e-12);
  EXPECT_NEAR(gait.phaseOffsets[2], 0.0, 1e-12);
  EXPECT_NEAR(environment.getController().getExternalWrench()(2), 6.0, 1e-12);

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
  environment.step(action);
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
    environment.step(action);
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
  environment.step(action);
  EXPECT_NEAR(environment.getController().getGaitParameters().steppingFrequency, frequency(-1.0), 1e-12);

  action[Definitions::STEPPING_FREQUENCY_INDEX] = 1.0;
  environment.step(action);
  EXPECT_NEAR(environment.getController().getGaitParameters().steppingFrequency, frequency(-0.5), 1e-12);
  LeggedEnvironment::Observation observation;
  environment.observe(observation);
  EXPECT_NEAR(observation[Definitions::PREVIOUS_ACTION_INDEX + Definitions::STEPPING_FREQUENCY_INDEX], -0.5, 1e-12);

  // New episode starts without the filter
  environment.reset(midpoint);
  environment.step(action);
  EXPECT_NEAR(environment.getController().getGaitParameters().steppingFrequency, frequency(1.0), 1e-12);
}
