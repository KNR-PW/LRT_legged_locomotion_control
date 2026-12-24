#include <gtest/gtest.h>

#include <cmath>
#include <iostream>
#include <string>

#include <legged_locomotion_rl/core/LeggedEnvironment.hpp>
#include <legged_locomotion_rl/core/LeggedEnvironmentSettings.hpp>
#include <legged_locomotion_rl/core/TerrainSampling.hpp>
#include <legged_locomotion_rl/mujoco/MujocoScene.hpp>
#include <legged_locomotion_rl/mujoco/MujocoSimulator.hpp>
#include <legged_locomotion_rl/mujoco/MujocoSimulatorSettings.hpp>
#include <legged_locomotion_rl/mujoco/MujocoTerrain.hpp>

using namespace ocs2;
using namespace legged_locomotion_rl;
using legged_locomotion_controller::LocomotionController;

TEST(MujocoTerrainTest, stairs)
{
  const auto settings = loadMujocoSimulatorSettings(SIMULATOR_CONFIG_FILE, "mujoco_simulator_settings", false);
  const MujocoScene scene(SCENE_FILE);
  const auto terrain = createMujocoTerrain(scene, settings);

  // Ground, second step, platform, ground outside of the map
  EXPECT_NEAR(getTerrainHeight(*terrain, {0.0, 0.0}), 0.0, 0.005);
  EXPECT_NEAR(getTerrainHeight(*terrain, {3.45, 0.0}), 0.08, 0.005);
  EXPECT_NEAR(getTerrainHeight(*terrain, {5.25, 0.0}), 0.2, 0.005);
  EXPECT_NEAR(getTerrainHeight(*terrain, {15.0, 0.0}), 0.0, 0.005);

  // Horizontal planes for footholds
  for(const scalar_t x: {-2.0, 3.45, 5.25})
  {
    const auto plane = terrain->getLocalTerrainAtPositionInWorldAlongGravity(
      terrain_model::vector3_t(x, 0.0, getTerrainHeight(*terrain, {x, 0.0})));
    EXPECT_NEAR(plane.getSurfaceNormalInWorld().z(), 1.0, 0.01) << "x = " << x;
    EXPECT_NEAR(plane.getPosition().z(), scene.getTerrainHeight(x, 0.0), 0.01) << "x = " << x;
  }
  ASSERT_NE(terrain->getSignedDistanceField(), nullptr);
}

// MPC and WBC walk on flat ground without a learned policy: constant trot
TEST(MujocoEnvironmentTest, trot)
{
  LocomotionController::Settings controllerSettings;
  controllerSettings.taskFile = std::string(MPC_CONFIG_DIRECTORY) + "/task.info";
  controllerSettings.modelFile = std::string(MPC_CONFIG_DIRECTORY) + "/legged_model.info";
  controllerSettings.wbcFile = std::string(WBC_CONFIG_DIRECTORY) + "/legged_wbc.info";
  controllerSettings.urdfFile = std::string(MPC_CONFIG_DIRECTORY) + "/meldog.urdf";
  const LocomotionController controller(controllerSettings);

  // One command, no pushes and noise, nominal simulator model
  auto settings = loadLeggedEnvironmentSettings(ENVIRONMENT_CONFIG_FILE, "legged_environment_settings", false);
  settings.minimumHeadingVelocity = settings.maximumHeadingVelocity = 0.3;
  settings.minimumLateralVelocity = settings.maximumLateralVelocity = 0.0;
  settings.minimumYawRate = settings.maximumYawRate = 0.0;
  settings.minimumCommandDuration = settings.maximumCommandDuration = 100.0;
  settings.zeroCommandProbability = 0.0;
  settings.minimumShortPushForce = settings.maximumShortPushForce = 0.0;
  settings.minimumLongPushForce = settings.maximumLongPushForce = 0.0;
  auto simulatorSettings = loadMujocoSimulatorSettings(SIMULATOR_CONFIG_FILE, "mujoco_simulator_settings", false);
  simulatorSettings.randomization = MujocoSimulatorSettings::Randomization();

  const auto factory = createMujocoSimulatorFactory(SCENE_FILE, simulatorSettings, controller.getJointNames(),
    controller.getEndEffectorNames());
  LeggedEnvironment environment(settings, controllerSettings, factory());

  // Minimum of every range: first start place, heading velocity 0.3 m/s
  const auto minimum = [](scalar_t minimumValue, scalar_t) {return minimumValue;};
  environment.reset(minimum);
  ASSERT_FALSE(environment.isTerminated()) << environment.getTerminationReason();
  EXPECT_EQ(environment.getStartPlace().name, "flat");
  const scalar_t startPosition = environment.getSimulator().getState().basePosition.x();

  // Trot 1.375 Hz, swing ratio 0.4, default swing parameters, no virtual wrench. Order of end effectors: RFF, RRF,
  // LFF, LRF, diagonal pairs are (0, 3) and (1, 2)
  LeggedEnvironment::Action action;
  action.fill(0.0);
  action[Definitions::STEPPING_FREQUENCY_INDEX] = -0.5;
  action[Definitions::PHASE_OFFSETS_INDEX] = -1.0;
  action[Definitions::PHASE_OFFSETS_INDEX + 1] = -1.0;

  size_t divergences = 0;
  for(size_t i = 0; i < 40; ++i)
  {
    environment.step(action, minimum);
    divergences += environment.getMpcDivergences();
    ASSERT_FALSE(environment.isTerminated()) << "decision " << i << ": " << environment.getTerminationReason();
  }

  const auto& state = environment.getSimulator().getState();
  std::cout << "Distance in 4 s: " << state.basePosition.x() - startPosition << " m, lateral "
    << state.basePosition.y() << " m, base height " << state.basePosition.z() << " m, MPC divergences "
    << divergences << ", last reward " << environment.getReward() << std::endl;
  EXPECT_GT(state.basePosition.x() - startPosition, 0.6);
  EXPECT_LT(std::abs(state.basePosition.y()), 0.3);
}
