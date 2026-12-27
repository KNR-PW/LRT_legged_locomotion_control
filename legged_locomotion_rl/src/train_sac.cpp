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

/**
 * SAC training of the adaptive gait subsystem (RLtools) in the MuJoCo simulator.
 * Usage: train_sac [training directory] [training settings file] [environment settings file]
 *   [MPC config directory] [WBC config file] [MuJoCo simulator settings file] [MuJoCo scene file]
 *  - training directory: new or empty (default: training_<date>_<time> in the working directory), it gets the
 *    logs, the actor checkpoints (SacTraining), copies of the config files (config/) and run.txt (arguments),
 *  - MPC config directory: task.info, legged_model.info and one URDF file of the robot (default: config of the
 *    MPC node),
 *  - other defaults: configs of this package, WBC config of the WBC node, training scene.
 * Compile time parameters (parallel environments, episode length, replay buffer, networks, batch, warmup) are the
 * CMake options RL_* of the package, they are written to parameters.txt of the training directory.
 * Plots of the training: scripts/plot_training.py <training directory>.
 */

#include <legged_locomotion_rl/rl_tools/SacTrainingConfig.hpp>

#ifdef MUJOCO_SIMULATOR
#include <legged_locomotion_rl/mujoco/MujocoSimulator.hpp>
#include <legged_locomotion_rl/mujoco/MujocoSimulatorSettings.hpp>
#endif

#include <chrono>
#include <ctime>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>

#include <legged_locomotion_rl/core/LeggedEnvironmentSettings.hpp>
#include <legged_locomotion_rl/core/TrainingSettings.hpp>

using TRAINING_TYPES = legged_locomotion_rl::rl_tools_training::SacTrainingTypes<RL_ENVIRONMENT_NUMBER,
  RL_EPISODE_STEP_LIMIT, RL_REPLAY_BUFFER_CAPACITY, RL_HIDDEN_DIM, RL_LAYER_NUMBER, RL_BATCH_SIZE, RL_WARMUP_STEPS>;

namespace
{
  namespace fs = std::filesystem;

  std::string getDateTime(const char* format)
  {
    const std::time_t now = std::chrono::system_clock::to_time_t(std::chrono::system_clock::now());
    char text[64];
    std::strftime(text, sizeof(text), format, std::localtime(&now));
    return text;
  }

  // New or empty directory, a training is not written over another one
  void createTrainingDirectory(const fs::path& directory)
  {
    if(fs::exists(directory) && !(fs::is_directory(directory) && fs::is_empty(directory)))
    {
      throw std::invalid_argument("Training directory " + directory.string() + " exists and is not empty!");
    }
    fs::create_directories(directory);
  }

  // Copy of a config file in a subdirectory of config/ of the training directory
  void copyConfigFile(const fs::path& file, const fs::path& directory, const std::string& subdirectory)
  {
    const fs::path target = directory / "config" / subdirectory;
    fs::create_directories(target);
    fs::copy_file(file, target / file.filename(), fs::copy_options::overwrite_existing);
  }
} // namespace

int main(int argc, char** argv)
{
  try
  {
    const fs::path directory = argc > 1 ? argv[1] : "training_" + getDateTime("%Y%m%d_%H%M%S");
    const std::string trainingFile = argc > 2 ? argv[2] : TRAINING_CONFIG_FILE;
    const std::string environmentFile = argc > 3 ? argv[3] : ENVIRONMENT_CONFIG_FILE;
    const std::string mpcConfigDirectory = argc > 4 ? argv[4] : MPC_CONFIG_DIRECTORY;
    const std::string wbcFile = argc > 5 ? argv[5] : WBC_CONFIG_DIRECTORY "/legged_wbc.info";

    const auto trainingSettings = legged_locomotion_rl::loadTrainingSettings(trainingFile, "training_settings",
      true);

    auto& configuration = legged_locomotion_rl::environmentConfiguration();
    configuration.environmentSettings = legged_locomotion_rl::loadLeggedEnvironmentSettings(environmentFile,
      "legged_environment_settings", true);
    configuration.controllerSettings = legged_locomotion_rl::createControllerSettings(mpcConfigDirectory, wbcFile);
    configuration.controllerSettings.mpcThreadNumber = trainingSettings.mpcThreadNumber;

#ifdef MUJOCO_SIMULATOR
    const std::string simulatorFile = argc > 6 ? argv[6] : SIMULATOR_CONFIG_FILE;
    const std::string sceneFile = argc > 7 ? argv[7] : SCENE_FILE;
    {
      // Joint and end effector order of the controller, scene and its terrain are shared by all environments
      const legged_locomotion_controller::LocomotionController controller(configuration.controllerSettings);
      configuration.simulatorFactory = legged_locomotion_rl::createMujocoSimulatorFactory(sceneFile,
        legged_locomotion_rl::loadMujocoSimulatorSettings(simulatorFile), controller.getJointNames(),
        controller.getEndEffectorNames());
    }
#else
    std::cerr << "Built without MuJoCo (MUJOCO_DIRECTORY), there is no simulator of the robot!" << std::endl;
    return 1;
#endif

    // Files of the training: arguments and copies of the configs (the scene is only referenced, it can include
    // other files)
    createTrainingDirectory(directory);
    const auto& controllerSettings = configuration.controllerSettings;
    copyConfigFile(trainingFile, directory, "training");
    copyConfigFile(environmentFile, directory, "environment");
    copyConfigFile(controllerSettings.taskFile, directory, "mpc");
    copyConfigFile(controllerSettings.modelFile, directory, "mpc");
    copyConfigFile(controllerSettings.urdfFile, directory, "mpc");
    copyConfigFile(controllerSettings.wbcFile, directory, "wbc");
    {
      std::ofstream run(directory / "run.txt");
      run << "start " << getDateTime("%Y-%m-%d %H:%M:%S") << "\ncommand";
      for(int i = 0; i < argc; ++i) run << " " << argv[i];
      run << "\ntraining_settings " << fs::absolute(trainingFile).string()
        << "\nenvironment_settings " << fs::absolute(environmentFile).string()
        << "\nmpc_config_directory " << fs::absolute(mpcConfigDirectory).string()
        << "\nwbc_config " << fs::absolute(wbcFile).string();
#ifdef MUJOCO_SIMULATOR
      copyConfigFile(simulatorFile, directory, "simulator");
      run << "\nsimulator_settings " << fs::absolute(simulatorFile).string()
        << "\nscene " << fs::absolute(sceneFile).string();
#endif
      run << "\n";
    }

    std::cout << "Training directory: " << fs::absolute(directory).string() << std::endl;
    auto training = std::make_unique<TRAINING_TYPES::TRAINING>(trainingSettings, directory.string());
    training->run();
  }
  catch(const std::exception& e)
  {
    std::cerr << "Error of the training: " << e.what() << std::endl;
    return 1;
  }
  return 0;
}
