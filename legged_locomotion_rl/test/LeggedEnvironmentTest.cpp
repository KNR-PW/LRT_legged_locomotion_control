#include <gtest/gtest.h>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <legged_locomotion_rl/core/Definitions.hpp>
#include <legged_locomotion_rl/core/LeggedEnvironment.hpp>
#include <legged_locomotion_rl/core/LeggedEnvironmentSettings.hpp>
#include <legged_locomotion_rl/core/Simulator.hpp>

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

  // Robot does not move (no physics): state of the reset with all feet in contact, time grows
  class StandingSimulator: public Simulator
  {
    public:
      StandingSimulator(std::vector<std::string> jointNames, std::vector<std::string> endEffectorNames):
        jointNames_(std::move(jointNames)), endEffectorNames_(std::move(endEffectorNames)) {}

      const std::vector<std::string>& getJointNames() const override { return jointNames_; }

      const std::vector<std::string>& getEndEffectorNames() const override { return endEffectorNames_; }

      void reset(const RobotState& state) override
      {
        state_ = state;
        state_.contacts = legged_locomotion_controller::contact_flags_t(0b1111);
        state_.contactsValid = true;
      }

      void step(const JointCommand& command, scalar_t duration) override
      {
        state_.time += duration;
        ++steps;
      }

      const RobotState& getState() const override { return state_; }

      size_t steps = 0;

    private:
      std::vector<std::string> jointNames_;
      std::vector<std::string> endEffectorNames_;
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

  // Values are checked
  std::string wrongRange = content;
  const size_t swingPosition = wrongRange.find("maximumSwingRatio           0.6");
  ASSERT_NE(swingPosition, std::string::npos);
  wrongRange.replace(swingPosition, std::string("maximumSwingRatio           0.6").size(), "maximumSwingRatio 1.5");
  EXPECT_THROW(loadLeggedEnvironmentSettings(writeSettingsFile(wrongRange), "legged_environment_settings", false),
    std::invalid_argument);

  auto noDivergences = settings;
  noDivergences.maximumConsecutiveMpcDivergences = 0;
  EXPECT_THROW(checkLeggedEnvironmentSettings(noDivergences), std::invalid_argument);

  auto negativePenalty = settings;
  negativePenalty.mpcDivergencePenalty = -1.0;
  EXPECT_THROW(checkLeggedEnvironmentSettings(negativePenalty), std::invalid_argument);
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
  const LocomotionController controller(createControllerSettings());
  auto simulatorPointer = createSimulator(controller);
  StandingSimulator& simulator = *simulatorPointer;
  LeggedEnvironment environment(settings, createControllerSettings(), std::move(simulatorPointer));

  // Deterministic reset: midpoints of the ranges, robot stands during settling
  environment.reset([](scalar_t minimum, scalar_t maximum) {return 0.5 * (minimum + maximum);});
  EXPECT_FALSE(environment.isTerminated()) << environment.getTerminationReason();
  EXPECT_EQ(simulator.steps, 50u);
  EXPECT_NEAR(environment.getCommand()[0], 0.15, 1e-12);

  // Trot with a small upward force
  LeggedEnvironment::Action action;
  action.fill(0.0);
  action[Definitions::STEPPING_FREQUENCY_INDEX] = -0.2;  // 1.6 Hz
  action[Definitions::SWING_RATIO_INDEX] = 0.0;           // swing ratio 0.4
  action[Definitions::PHASE_OFFSETS_INDEX] = -1.0;        // -0.5: trot
  action[Definitions::PHASE_OFFSETS_INDEX + 1] = -1.0;
  action[Definitions::PHASE_OFFSETS_INDEX + 2] = 0.0;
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
  ASSERT_EQ(gait.phaseOffsets.size(), 3u);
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

  // Actions out of range are clipped
  action.fill(5.0);
  environment.step(action);
  EXPECT_NEAR(environment.getController().getGaitParameters().steppingFrequency, 2.5, 1e-12);
  environment.observe(observation);
  EXPECT_DOUBLE_EQ(observation[Definitions::OBSERVATION_DIM - 1], 1.0);
}
