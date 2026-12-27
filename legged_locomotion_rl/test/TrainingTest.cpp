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

// RLtools headers first (operations of the logger before the algorithms)
#include <legged_locomotion_rl/rl_tools/SacTrainingConfig.hpp>

#include <gtest/gtest.h>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <terrain_model/core/TerrainPlane.hpp>
#include <terrain_model/planar_model/PlanarTerrainModel.hpp>

#include <legged_locomotion_rl/core/Definitions.hpp>
#include <legged_locomotion_rl/core/LeggedEnvironmentSettings.hpp>
#include <legged_locomotion_rl/core/Simulator.hpp>
#include <legged_locomotion_rl/core/TrainingLog.hpp>
#include <legged_locomotion_rl/core/TrainingSettings.hpp>

using namespace ocs2;
using namespace legged_locomotion_rl;
using legged_locomotion_controller::LocomotionController;
using legged_locomotion_controller::vector3_t;

namespace
{
  namespace fs = std::filesystem;
  namespace rlt = RL_TOOLS_NAMESPACE_WRAPPER ::rl_tools;

  // Small and short training: one environment, episodes of 5 decisions, small networks
  using SMALL_TRAINING = rl_tools_training::SacTrainingTypes<1, 5, 1000, 16, 3, 8, 8>;

  // New empty directory of a test
  fs::path createDirectory(const std::string& name)
  {
    const fs::path directory = fs::temp_directory_path() / ("legged_locomotion_rl_" + name);
    fs::remove_all(directory);
    fs::create_directories(directory);
    return directory;
  }

  std::string readFile(const fs::path& file)
  {
    std::ifstream input(file);
    return std::string((std::istreambuf_iterator<char>(input)), std::istreambuf_iterator<char>());
  }

  std::vector<std::string> readLines(const fs::path& file)
  {
    std::ifstream input(file);
    std::vector<std::string> lines;
    for(std::string line; std::getline(input, line);) lines.push_back(line);
    return lines;
  }

  std::string writeSettingsFile(const fs::path& directory, const std::string& content)
  {
    const fs::path path = directory / "training.info";
    std::ofstream file(path);
    file << content;
    return path.string();
  }

  // Robot does not move (no physics): state of the reset with all feet in contact, time grows
  class StandingSimulator: public Simulator
  {
    public:
      StandingSimulator(std::vector<std::string> jointNames, std::vector<std::string> endEffectorNames):
        jointNames_(std::move(jointNames)), endEffectorNames_(std::move(endEffectorNames)),
        terrain_(terrain_model::TerrainPlane(terrain_model::vector3_t::Zero(), terrain_model::matrix3_t::Identity()))
      {}

      const std::vector<std::string>& getJointNames() const override { return jointNames_; }

      const std::vector<std::string>& getEndEffectorNames() const override { return endEffectorNames_; }

      const terrain_model::TerrainModel& getTerrain() const override { return terrain_; }

      const std::vector<StartPlace>& getStartPlaces() const override { return startPlaces_; }

      void randomize(const UniformDistribution& /* uniform */) override {}

      void reset(const RobotState& state) override
      {
        state_ = state;
        state_.contacts.reset();
        for(size_t i = 0; i < endEffectorNames_.size(); ++i) state_.contacts.set(i);
        state_.contactsValid = true;
      }

      void setBaseExternalForce(const vector3_t& /* force */) override {}

      void step(const JointCommand& /* command */, scalar_t duration) override
      {
        state_.time += duration;
      }

      const RobotState& getState() const override { return state_; }

    private:
      std::vector<std::string> jointNames_;
      std::vector<std::string> endEffectorNames_;
      terrain_model::PlanarTerrainModel terrain_;
      std::vector<StartPlace> startPlaces_ = {{"first", 0.0, 0.0, 0.0}, {"second", 2.0, -1.0, 0.5}};
      RobotState state_;
  };

  LeggedEnvironment::EpisodeStatistics createStatistics()
  {
    LeggedEnvironment::EpisodeStatistics statistics;
    statistics.startPlace = "stairs_up_2";
    statistics.decisions = 17;
    statistics.reward = 12.5;
    for(size_t i = 0; i < statistics.rewardTerms.size(); ++i)
    {
      statistics.rewardTerms[i] = 0.25 * static_cast<scalar_t>(i);
    }
    statistics.mpcDivergences = 3;
    statistics.linearVelocityError = 0.125;
    statistics.angularVelocityError = 0.5;
    statistics.terminated = true;
    statistics.terminationReason = "WBC problem not solved 10 times in a row: primal, \"dual\" infeasible";
    return statistics;
  }
} // namespace

TEST(TrainingSettingsTest, loader)
{
  const auto settings = loadTrainingSettings(TRAINING_CONFIG_FILE, "training_settings", false);
  EXPECT_EQ(settings.stepLimit, 100000u);
  EXPECT_EQ(settings.evaluationInterval, 5000u);
  EXPECT_EQ(settings.evaluationEpisodes, 4u);
  EXPECT_EQ(settings.checkpointInterval, 10000u);
  EXPECT_EQ(settings.logInterval, 100u);
  EXPECT_EQ(settings.seed, 0u);
  EXPECT_EQ(settings.mpcThreadNumber, 1u);

  // Every key is required, invalid values are not accepted
  const std::string content = readFile(TRAINING_CONFIG_FILE);
  const fs::path directory = createDirectory("training_settings");
  const auto changed = [&](const std::string& key, const std::string& line)
  {
    const size_t position = content.find("  " + key + " ");
    EXPECT_NE(position, std::string::npos) << key;
    std::string changedContent = content;
    changedContent.replace(position, content.find('\n', position) - position, line);
    return writeSettingsFile(directory, changedContent);
  };
  for(const std::string key: {"stepLimit", "evaluationInterval", "evaluationEpisodes", "checkpointInterval",
    "logInterval", "seed", "mpcThreadNumber"})
  {
    EXPECT_THROW(loadTrainingSettings(changed(key, ""), "training_settings", false), std::invalid_argument) << key;
  }
  EXPECT_THROW(loadTrainingSettings(changed("stepLimit", "  stepLimit 0"), "training_settings", false),
    std::invalid_argument);
  EXPECT_THROW(loadTrainingSettings(changed("evaluationEpisodes", "  evaluationEpisodes 0"), "training_settings",
    false), std::invalid_argument);
  EXPECT_THROW(loadTrainingSettings(changed("logInterval", "  logInterval 0"), "training_settings", false),
    std::invalid_argument);
  EXPECT_EQ(loadTrainingSettings(changed("evaluationInterval", "  evaluationInterval 0"), "training_settings",
    false).evaluationInterval, 0u);
}

TEST(TrainingSettingsTest, controllerFiles)
{
  const fs::path directory = createDirectory("controller_files");
  EXPECT_THROW(findUrdfFile((directory / "missing").string()), std::invalid_argument);
  EXPECT_THROW(findUrdfFile(directory.string()), std::invalid_argument);

  std::ofstream(directory / "robot.urdf") << "<robot/>";
  std::ofstream(directory / "task.info") << "";
  EXPECT_EQ(findUrdfFile(directory.string()), (directory / "robot.urdf").string());
  const auto settings = createControllerSettings(directory.string(), "/wbc/legged_wbc.info");
  EXPECT_EQ(settings.taskFile, (directory / "task.info").string());
  EXPECT_EQ(settings.modelFile, (directory / "legged_model.info").string());
  EXPECT_EQ(settings.urdfFile, (directory / "robot.urdf").string());
  EXPECT_EQ(settings.wbcFile, "/wbc/legged_wbc.info");
  EXPECT_EQ(settings.mpcThreadNumber, 0u);

  // The URDF of the robot is not chosen from more files
  std::ofstream(directory / "other.urdf") << "<robot/>";
  EXPECT_THROW(findUrdfFile(directory.string()), std::invalid_argument);

  // Robot config of the MPC node
  EXPECT_EQ(fs::path(findUrdfFile(MPC_CONFIG_DIRECTORY)).extension(), ".urdf");
}

TEST(TrainingLogTest, files)
{
  EXPECT_EQ(TrainingLog::toCsvField("plain text"), "plain text");
  EXPECT_EQ(TrainingLog::toCsvField("a, \"b\""), "\"a, \"\"b\"\"\"");

  const fs::path directory = createDirectory("training_log");
  {
    TrainingLog log(directory.string(), LeggedEnvironment::getRewardTermNames());
    log.addTrainingEpisode(100, 1, 2.5, createStatistics());
    log.addEvaluationEpisode(200, 3, 4.5, createStatistics());
    TrainingLog::TrainingRow row;
    row.step = 300;
    row.decisions = 600;
    row.wallTime = 6.5;
    row.episodes = 7;
    row.entropyCoefficient = 0.25;
    log.addTrainingRow(row);
  }

  const auto episodes = readLines(directory / "episodes.csv");
  ASSERT_EQ(episodes.size(), 2u);
  EXPECT_EQ(episodes[0], "step,environment,wall_time,start_place,decisions,reward,reward_linear_velocity,"
    "reward_angular_velocity,reward_energy,reward_torque,reward_action_rate,reward_mpc_divergence,"
    "reward_termination,mpc_divergences,linear_velocity_error,angular_velocity_error,terminated,termination_reason");
  EXPECT_EQ(episodes[1], "100,1,2.5,stairs_up_2,17,12.5,0,0.25,0.5,0.75,1,1.25,1.5,3,0.125,0.5,1,"
    "\"WBC problem not solved 10 times in a row: primal, \"\"dual\"\" infeasible\"");

  const auto evaluations = readLines(directory / "evaluations.csv");
  ASSERT_EQ(evaluations.size(), 2u);
  EXPECT_EQ(evaluations[0].substr(0, 18), "step,episode,wall_");
  EXPECT_EQ(evaluations[1].substr(0, 21), "200,3,4.5,stairs_up_2");

  const auto training = readLines(directory / "training.csv");
  ASSERT_EQ(training.size(), 2u);
  EXPECT_EQ(training[0], "step,decisions,wall_time,episodes,entropy_coefficient,critic_loss,critic_value,"
    "critic_gradient_norm");
  EXPECT_EQ(training[1], "300,600,6.5,7,0.25,nan,nan,nan");

  EXPECT_THROW(TrainingLog((directory / "missing").string(), LeggedEnvironment::getRewardTermNames()),
    std::runtime_error);
}

TEST(ScalarLoggerTest, means)
{
  SMALL_TRAINING::DEVICE device;
  auto& logger = device.logger;
  rlt::set_step(device, logger, 100);
  EXPECT_EQ(rlt::get_step(device, logger), 100u);
  rlt::add_scalar(device, logger, "critic_loss", 1.0);
  rlt::add_scalar(device, logger, "critic_loss", 3.0f);
  // Cadence: only steps divisible by it
  rlt::add_scalar(device, logger, "critic_value", 5.0, 50);
  rlt::add_scalar(device, logger, "critic_gradient_norm", 7.0, 101);

  // Copies of the logger share the log (devices are copied by RLtools)
  auto copy = logger;
  rlt::add_scalar(device, copy, "critic_loss", 5.0);

  const auto means = logger.log->takeMeans();
  ASSERT_EQ(means.size(), 2u);
  EXPECT_DOUBLE_EQ(means.at("critic_loss"), 3.0);
  EXPECT_DOUBLE_EQ(means.at("critic_value"), 5.0);
  EXPECT_TRUE(logger.log->takeMeans().empty());
}

TEST(ActorCheckpointTest, saveAndLoad)
{
  using DEVICE = SMALL_TRAINING::DEVICE;
  using TI = typename DEVICE::index_t;
  using T = SMALL_TRAINING::T;
  using ACTOR = typename SMALL_TRAINING::CONFIG::NN::ACTOR_TYPE;
  using FORWARD_ACTOR = rl_tools_training::ForwardActor<ACTOR, TI, 2>;

  DEVICE device;
  SMALL_TRAINING::RNG rng;
  rlt::malloc(device, rng);
  rlt::init(device, rng, 7);

  ACTOR actor;
  rlt::malloc(device, actor);
  rlt::init_weights(device, actor, rng);

  const fs::path directory = createDirectory("actor_checkpoint");
  const std::string file = (directory / "actor.tar").string();
  rl_tools_training::saveActor(device, actor, file);
  ASSERT_TRUE(fs::exists(file));

  // Outputs of the trained actor and of the loaded one (inference with a batch of two) are equal
  FORWARD_ACTOR original;
  FORWARD_ACTOR loaded;
  rlt::malloc(device, original);
  rlt::malloc(device, loaded);
  rlt::copy(device, device, actor, original);
  rl_tools_training::loadActor(device, loaded, file);

  typename FORWARD_ACTOR::template Buffer<true> buffer;
  rlt::Tensor<rlt::tensor::Specification<T, TI, typename FORWARD_ACTOR::INPUT_SHAPE, true>> input;
  rlt::Tensor<rlt::tensor::Specification<T, TI, typename FORWARD_ACTOR::OUTPUT_SHAPE, true>> originalOutput;
  rlt::Tensor<rlt::tensor::Specification<T, TI, typename FORWARD_ACTOR::OUTPUT_SHAPE, true>> loadedOutput;
  rlt::malloc(device, buffer);
  rlt::malloc(device, input);
  rlt::malloc(device, originalOutput);
  rlt::malloc(device, loadedOutput);
  rlt::randn(device, input, rng);
  const rlt::Mode<rlt::mode::Evaluation<>> mode;
  rlt::evaluate(device, original, input, originalOutput, buffer, rng, mode);
  rlt::evaluate(device, loaded, input, loadedOutput, buffer, rng, mode);

  T outputNorm = 0;
  for(TI batch = 0; batch < 2; ++batch)
  {
    for(TI i = 0; i < Definitions::ACTION_DIM; ++i)
    {
      const T value = rlt::get(device, originalOutput, 0, batch, i);
      EXPECT_FLOAT_EQ(rlt::get(device, loadedOutput, 0, batch, i), value) << batch << " " << i;
      EXPECT_LE(std::abs(value), 1.0f);
      outputNorm += std::abs(value);
    }
  }
  EXPECT_GT(outputNorm, 0.0f);

  EXPECT_THROW(rl_tools_training::loadActor(device, loaded, (directory / "missing.tar").string()),
    std::runtime_error);

  rlt::free(device, actor);
  rlt::free(device, original);
  rlt::free(device, loaded);
  rlt::free(device, buffer);
  rlt::free(device, input);
  rlt::free(device, originalOutput);
  rlt::free(device, loadedOutput);
  rlt::free(device, rng);
}

// Short training with the real controller on a robot standing in place: logs, evaluations and checkpoints
TEST(SacTrainingTest, shortTraining)
{
  auto& configuration = environmentConfiguration();
  configuration.environmentSettings = loadLeggedEnvironmentSettings(ENVIRONMENT_CONFIG_FILE,
    "legged_environment_settings", false);
  configuration.environmentSettings.settleDuration = 0.0;
  configuration.controllerSettings = createControllerSettings(MPC_CONFIG_DIRECTORY,
    std::string(WBC_CONFIG_DIRECTORY) + "/legged_wbc.info");
  configuration.controllerSettings.mpcThreadNumber = 1;
  {
    const LocomotionController controller(configuration.controllerSettings);
    const auto jointNames = controller.getJointNames();
    const auto endEffectorNames = controller.getEndEffectorNames();
    configuration.simulatorFactory = [jointNames, endEffectorNames]()
    {
      return std::unique_ptr<Simulator>(new StandingSimulator(jointNames, endEffectorNames));
    };
  }

  TrainingSettings settings;
  settings.stepLimit = 20;
  settings.evaluationInterval = 10;
  settings.evaluationEpisodes = 2;
  settings.checkpointInterval = 10;
  settings.logInterval = 5;
  settings.seed = 3;

  const fs::path directory = createDirectory("sac_training");
  {
    auto training = std::make_unique<SMALL_TRAINING::TRAINING>(settings, directory.string());
    training->run();
    // Episodes of 5 decisions end by the time limit (the robot does not fall) and after the warmup of 8 steps
    // (RLtools ends all episodes when the policy starts to act): at steps 5, 8 (3 decisions), 13 and 18
    EXPECT_EQ(training->getTrainingEpisodes(), 4u);
    EXPECT_TRUE(std::isfinite(training->getBestEvaluationReward()));
  }

  const auto episodes = readLines(directory / "episodes.csv");
  ASSERT_EQ(episodes.size(), 5u);
  for(size_t i = 1; i < episodes.size(); ++i)
  {
    const std::string step = std::to_string(std::vector<size_t>{5, 8, 13, 18}[i - 1]);
    const std::string decisions = i == 2 ? "3" : "5";
    EXPECT_EQ(episodes[i].substr(0, step.size() + 3), step + ",0,") << episodes[i];
    // Start place, then the decisions
    EXPECT_NE(episodes[i].find("," + decisions + ","), std::string::npos) << episodes[i];
    EXPECT_EQ(episodes[i].substr(episodes[i].size() - 3), ",0,") << episodes[i];  // not terminated, no reason
  }

  // Evaluations at steps 10 and 20 (the last step), two episodes each
  const auto evaluations = readLines(directory / "evaluations.csv");
  ASSERT_EQ(evaluations.size(), 5u);
  EXPECT_EQ(evaluations[1].substr(0, 5), "10,0,");
  EXPECT_EQ(evaluations[4].substr(0, 5), "20,1,");

  const auto training = readLines(directory / "training.csv");
  ASSERT_EQ(training.size(), 5u);
  EXPECT_EQ(training[4].substr(0, 6), "20,20,");

  for(const std::string name: {"step_000000010", "step_000000020", "best", "last"})
  {
    EXPECT_TRUE(fs::exists(directory / "checkpoints" / name / "actor.tar")) << name;
  }
  EXPECT_TRUE(fs::exists(directory / "checkpoints" / "best" / "evaluation.txt"));
  EXPECT_EQ(readLines(directory / "observation_names.txt").size(), Definitions::OBSERVATION_DIM);
  EXPECT_EQ(readLines(directory / "action_names.txt").size(), Definitions::ACTION_DIM);
  EXPECT_NE(readFile(directory / "parameters.txt").find("environments 1\n"), std::string::npos);

  // The last checkpoint is an actor of the training architecture
  using DEVICE = SMALL_TRAINING::DEVICE;
  using ACTOR = typename SMALL_TRAINING::CONFIG::NN::ACTOR_TYPE;
  DEVICE device;
  rl_tools_training::ForwardActor<ACTOR, typename DEVICE::index_t> actor;
  rlt::malloc(device, actor);
  EXPECT_NO_THROW(rl_tools_training::loadActor(device, actor, (directory / "checkpoints" / "last" /
    "actor.tar").string()));
  rlt::free(device, actor);
}
