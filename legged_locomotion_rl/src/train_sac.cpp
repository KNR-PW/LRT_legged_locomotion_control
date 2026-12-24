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
 * SAC training of the adaptive gait subsystem (RLtools).
 * Usage: train_sac [environment settings file] [MPC config directory] [WBC config directory]
 *   [MuJoCo simulator settings file] [MuJoCo scene file]
 * (defaults: configs of this package, MPC and WBC configs of the ROS packages)
 */

#include <rl_tools/operations/cpu_mux.h>
// Needed by the off policy runner header (execution hints of the device)
#include <rl_tools/numeric_types/categories.h>
#include <rl_tools/numeric_types/policy.h>
#include <rl_tools/rl/components/off_policy_runner/off_policy_runner.h>

namespace rlt = RL_TOOLS_NAMESPACE_WRAPPER ::rl_tools;

// Environments are stepped in parallel threads, every one has its own MPC, WBC and simulator
// (use a task.info with sqp.nThreads 1 for training)
constexpr unsigned ENVIRONMENT_NUMBER = 2;

using DEV_SPEC_SUPER = rlt::devices::cpu::Specification<rlt::devices::math::CPU, rlt::devices::random::CPU,
  rlt::devices::logging::CPU>;
using TI = typename rlt::devices::DEVICE_FACTORY<DEV_SPEC_SUPER>::index_t;
namespace execution_hints
{
  struct HINTS: rlt::rl::components::off_policy_runner::ExecutionHints<TI, ENVIRONMENT_NUMBER> {};
} // namespace execution_hints
struct DEV_SPEC: DEV_SPEC_SUPER
{
  using EXECUTION_HINTS = execution_hints::HINTS;
};

using DEVICE = rlt::devices::DEVICE_FACTORY<DEV_SPEC>;
using RNG = DEVICE::SPEC::RANDOM::ENGINE<>;
using T = float;
using TYPE_POLICY = rlt::numeric_types::Policy<T>;

#include <rl_tools/nn/optimizers/adam/instance/operations_generic.h>
#include <rl_tools/nn/operations_cpu_mux.h>
#include <rl_tools/nn/layers/sample_and_squash/operations_generic.h>
#include <rl_tools/nn_models/mlp/operations_generic.h>
#include <rl_tools/nn_models/sequential/operations_generic.h>
#include <rl_tools/nn/optimizers/adam/operations_generic.h>

// Environment operations are needed by the off policy runner operations included afterwards
#include <legged_locomotion_rl/rl_tools/LeggedLocomotionEnvironment.hpp>

#include <rl_tools/rl/algorithms/sac/loop/core/config.h>
#include <rl_tools/rl/loop/steps/evaluation/config.h>
#include <rl_tools/rl/loop/steps/timing/config.h>
#include <rl_tools/rl/algorithms/sac/loop/core/operations_generic.h>
#include <rl_tools/rl/loop/steps/evaluation/operations_generic.h>
#include <rl_tools/rl/loop/steps/timing/operations_cpu.h>

#ifdef MUJOCO_SIMULATOR
#include <legged_locomotion_rl/mujoco/MujocoSimulator.hpp>
#include <legged_locomotion_rl/mujoco/MujocoSimulatorSettings.hpp>
#endif

#include <exception>
#include <iostream>
#include <string>

using ENVIRONMENT_SPEC = legged_locomotion_rl::rl_tools_environment::Specification<T, TI>;
using ENVIRONMENT = rlt::rl::environments::LeggedLocomotion<ENVIRONMENT_SPEC>;

struct LOOP_CORE_PARAMETERS: rlt::rl::algorithms::sac::loop::core::DefaultParameters<TYPE_POLICY, TI, ENVIRONMENT>
{
  static constexpr TI N_ENVIRONMENTS = ENVIRONMENT_NUMBER;
  // Decisions of all environments (100000 * 0.1 s = 10000 s of simulation)
  static constexpr TI STEP_LIMIT = 100000;
  static constexpr TI REPLAY_BUFFER_CAP = STEP_LIMIT;
  static constexpr TI ACTOR_NUM_LAYERS = 3;
  static constexpr TI ACTOR_HIDDEN_DIM = 256;
  static constexpr TI CRITIC_NUM_LAYERS = 3;
  static constexpr TI CRITIC_HIDDEN_DIM = 256;
};
using LOOP_CORE_CONFIG = rlt::rl::algorithms::sac::loop::core::Config<TYPE_POLICY, TI, RNG, ENVIRONMENT,
  LOOP_CORE_PARAMETERS>;

// Every evaluation episode creates a new MPC (slow), so there are few of them
using LOOP_EVALUATION_PARAMETERS = rlt::rl::loop::steps::evaluation::Parameters<TYPE_POLICY, TI, LOOP_CORE_CONFIG,
  2, 5000>;
using LOOP_EVALUATION_CONFIG = rlt::rl::loop::steps::evaluation::Config<LOOP_CORE_CONFIG, LOOP_EVALUATION_PARAMETERS>;
using LOOP_TIMING_CONFIG = rlt::rl::loop::steps::timing::Config<LOOP_EVALUATION_CONFIG>;
using LOOP_CONFIG = LOOP_TIMING_CONFIG;
using LOOP_STATE = LOOP_CONFIG::State<LOOP_CONFIG>;

int main(int argc, char** argv)
{
  const std::string environmentFile = argc > 1 ? argv[1] : std::string(ENVIRONMENT_CONFIG_FILE);
  const std::string mpcConfigDirectory = argc > 2 ? argv[2] : std::string(MPC_CONFIG_DIRECTORY);
  const std::string wbcConfigDirectory = argc > 3 ? argv[3] : std::string(WBC_CONFIG_DIRECTORY);

  auto& configuration = legged_locomotion_rl::environmentConfiguration();
  try
  {
    configuration.environmentSettings = legged_locomotion_rl::loadLeggedEnvironmentSettings(environmentFile,
      "legged_environment_settings", true);
  }
  catch(const std::exception& e)
  {
    std::cerr << "Error while loading environment settings: " << e.what() << std::endl;
    return 1;
  }

  configuration.controllerSettings.taskFile = mpcConfigDirectory + "/task.info";
  configuration.controllerSettings.modelFile = mpcConfigDirectory + "/legged_model.info";
  configuration.controllerSettings.wbcFile = wbcConfigDirectory + "/legged_wbc.info";
  configuration.controllerSettings.urdfFile = mpcConfigDirectory + "/meldog.urdf";

#ifdef MUJOCO_SIMULATOR
  const std::string simulatorFile = argc > 4 ? argv[4] : std::string(SIMULATOR_CONFIG_FILE);
  const std::string sceneFile = argc > 5 ? argv[5] : std::string(SCENE_FILE);
  try
  {
    // Joint and end effector order of the controller, scene and its terrain are shared by all environments
    const legged_locomotion_controller::LocomotionController controller(configuration.controllerSettings);
    configuration.simulatorFactory = legged_locomotion_rl::createMujocoSimulatorFactory(sceneFile,
      legged_locomotion_rl::loadMujocoSimulatorSettings(simulatorFile), controller.getJointNames(),
      controller.getEndEffectorNames());
  }
  catch(const std::exception& e)
  {
    std::cerr << "Error while creating the simulator: " << e.what() << std::endl;
    return 1;
  }
#else
  std::cerr << "Built without MuJoCo (MUJOCO_DIRECTORY), there is no simulator of the robot!" << std::endl;
  return 1;
#endif

  DEVICE device;
  LOOP_STATE ts;
  rlt::malloc(device, ts);
  rlt::init(device, ts, 0);
  while(!rlt::step(device, ts)) {}

  // Free of the off policy runner does not free its environments (MPC, WBC and simulators)
  for(TI environment_i = 0; environment_i < ENVIRONMENT_NUMBER; ++environment_i)
  {
    rlt::free(device, rlt::get(ts.off_policy_runner.envs, 0, environment_i));
  }
  rlt::free(device, ts);
  return 0;
}
