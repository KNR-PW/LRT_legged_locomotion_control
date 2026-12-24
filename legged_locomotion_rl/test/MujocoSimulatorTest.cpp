#include <gtest/gtest.h>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <terrain_model/core/TerrainPlane.hpp>
#include <terrain_model/planar_model/PlanarTerrainModel.hpp>

#include <legged_locomotion_rl/mujoco/MujocoScene.hpp>
#include <legged_locomotion_rl/mujoco/MujocoSimulator.hpp>
#include <legged_locomotion_rl/mujoco/MujocoSimulatorSettings.hpp>

using namespace ocs2;
using namespace legged_locomotion_rl;
using legged_locomotion_controller::vector3_t;

namespace
{
  constexpr scalar_t controlPeriod = 0.002;

  // Order different than in the scene
  const std::vector<std::string> jointNames = {"LFT_joint", "LFH_joint", "LFK_joint", "LRT_joint", "LRH_joint",
    "LRK_joint", "RFT_joint", "RFH_joint", "RFK_joint", "RRT_joint", "RRH_joint", "RRK_joint"};
  const std::vector<std::string> endEffectorNames = {"RFF_link", "RRF_link", "LFF_link", "LRF_link"};

  MujocoSimulatorSettings loadSettings()
  {
    return loadMujocoSimulatorSettings(SIMULATOR_CONFIG_FILE, "mujoco_simulator_settings", false);
  }

  std::unique_ptr<MujocoSimulator> createSimulator(const MujocoSimulatorSettings& settings = loadSettings(),
    const std::vector<std::string>& joints = jointNames, const std::vector<std::string>& feet = endEffectorNames)
  {
    static const auto scene = std::make_shared<const MujocoScene>(SCENE_FILE);
    static const auto terrain = std::make_shared<const terrain_model::PlanarTerrainModel>(
      terrain_model::TerrainPlane(terrain_model::vector3_t::Zero(), terrain_model::matrix3_t::Identity()));
    return std::make_unique<MujocoSimulator>(scene, terrain, settings, joints, feet);
  }

  // Robot with bent legs, feet on the ground for the height 0.383 m
  Simulator::RobotState createState(scalar_t height)
  {
    Simulator::RobotState state;
    state.basePosition = vector3_t(-3.0, 0.0, height);
    state.jointPositions = vector_t::Zero(12);
    state.jointVelocities = vector_t::Zero(12);
    for(size_t i = 0; i < 4; ++i)
    {
      state.jointPositions(3 * i + 1) = -0.8;
      state.jointPositions(3 * i + 2) = 1.6;
    }
    return state;
  }

  Simulator::JointCommand createCommand(const Simulator::RobotState& state)
  {
    Simulator::JointCommand command;
    command.jointTorques = vector_t::Zero(12);
    command.jointPositions = state.jointPositions;
    command.jointVelocities = vector_t::Zero(12);
    return command;
  }

  std::string writeScene(const std::string& content)
  {
    const std::string path = (std::filesystem::temp_directory_path() / "mujoco_scene_test.xml").string();
    std::ofstream file(path);
    file << "<mujoco><worldbody>" << content << "</worldbody></mujoco>";
    return path;
  }
} // namespace

TEST(MujocoSimulatorSettingsTest, loader)
{
  const auto settings = loadSettings();
  EXPECT_EQ(settings.jointGains.size(), 12u);
  EXPECT_DOUBLE_EQ(settings.jointGains.at("LFT_joint").position, 80.0);
  EXPECT_DOUBLE_EQ(settings.jointGains.at("RRK_joint").velocity, 4.5);

  auto wrongGain = settings;
  wrongGain.jointGains["LFT_joint"].position = -1.0;
  EXPECT_THROW(checkMujocoSimulatorSettings(wrongGain), std::invalid_argument);

  auto wrongResolution = settings;
  wrongResolution.terrainMapResolution = 0.0;
  EXPECT_THROW(checkMujocoSimulatorSettings(wrongResolution), std::invalid_argument);
}

TEST(MujocoSceneTest, terrainAndStartPlaces)
{
  const MujocoScene scene(SCENE_FILE);

  // Ground, middle of the second step, platform, last step down
  EXPECT_NEAR(scene.getTerrainHeight(0.0, 0.0), 0.0, 1e-9);
  EXPECT_NEAR(scene.getTerrainHeight(3.45, 1.0), 0.08, 1e-9);
  EXPECT_NEAR(scene.getTerrainHeight(5.0, -1.0), 0.2, 1e-9);
  EXPECT_NEAR(scene.getTerrainHeight(7.35, 0.0), 0.04, 1e-9);
  EXPECT_NEAR(scene.getTerrainHeight(5.0, 3.5), 0.2, 1e-9);
  EXPECT_NEAR(scene.getTerrainHeight(5.0, 4.5), 0.0, 1e-9);

  // Robot is not a part of the terrain (its initial position is x = y = 0), no terrain outside of the ground
  EXPECT_THROW(MujocoScene(writeScene("<geom group=\"2\" type=\"box\" size=\"1 1 1\"/><site name=\"start_a\"/>"))
    .getTerrainHeight(2.0, 0.0), std::runtime_error);

  ASSERT_EQ(scene.getStartPlaces().size(), 2u);
  EXPECT_EQ(scene.getStartPlaces()[0].name, "flat");
  EXPECT_EQ(scene.getStartPlaces()[1].name, "stairs");
  EXPECT_NEAR(scene.getStartPlaces()[0].x, -3.0, 1e-12);

  const auto& area = scene.getTerrainArea();
  EXPECT_NEAR(area.minimumX, -3.0, 1e-9);
  EXPECT_NEAR(area.maximumX, 7.5, 1e-9);
  EXPECT_NEAR(area.minimumY, -4.0, 1e-9);
  EXPECT_NEAR(area.maximumY, 4.0, 1e-9);

  // Heading of a start place and of a rotated box
  const MujocoScene rotated(writeScene("<geom group=\"2\" type=\"box\" size=\"2 1 1\" euler=\"0 0 90\"/>"
    "<site name=\"start_a\" euler=\"0 0 90\"/>"));
  EXPECT_NEAR(rotated.getStartPlaces()[0].yaw, M_PI_2, 1e-9);
  EXPECT_NEAR(rotated.getTerrainArea().maximumY, 2.0, 1e-9);

  // Rules of scenes
  EXPECT_THROW(MujocoScene("no_file.xml"), std::invalid_argument);
  EXPECT_THROW(MujocoScene(writeScene("<site name=\"start_a\"/>")), std::invalid_argument);
  EXPECT_THROW(MujocoScene(writeScene("<geom group=\"2\" type=\"box\" size=\"1 1 1\"/>")), std::invalid_argument);
  EXPECT_THROW(MujocoScene(writeScene("<geom type=\"box\" size=\"1 1 1\"/><site name=\"start_a\"/>")),
    std::invalid_argument);
}

TEST(MujocoSimulatorTest, checks)
{
  auto settings = loadSettings();
  settings.jointGains.erase("LFT_joint");
  EXPECT_THROW(createSimulator(settings), std::invalid_argument);
  settings = loadSettings();
  settings.jointGains["unknown_joint"] = {};
  EXPECT_THROW(createSimulator(settings), std::invalid_argument);

  auto wrongJoints = jointNames;
  wrongJoints[0] = "unknown_joint";
  EXPECT_THROW(createSimulator(loadSettings(), wrongJoints), std::invalid_argument);
  EXPECT_THROW(createSimulator(loadSettings(), jointNames, {"unknown_link"}), std::invalid_argument);

  const auto simulator = createSimulator();
  const auto state = createState(0.4);
  simulator->reset(state);
  EXPECT_THROW(simulator->step(createCommand(state), 0.0015), std::invalid_argument);
  auto command = createCommand(state);
  command.jointTorques(0) = std::nan("");
  EXPECT_THROW(simulator->step(command, controlPeriod), std::runtime_error);
}

TEST(MujocoSimulatorTest, resetState)
{
  const auto simulator = createSimulator();
  auto state = createState(1.0);
  state.time = 5.0;
  state.baseOrientation = Eigen::AngleAxis<scalar_t>(0.7, vector3_t(0.2, -0.5, 1.0).normalized());
  state.baseLinearVelocity = vector3_t(0.5, -0.2, 0.1);
  state.baseAngularVelocity = vector3_t(0.3, 0.4, -0.6);
  for(size_t i = 0; i < 12; ++i)
  {
    state.jointPositions(i) = 0.05 * static_cast<scalar_t>(i);
    state.jointVelocities(i) = -0.1 * static_cast<scalar_t>(i);
  }
  simulator->reset(state);

  const auto& simulated = simulator->getState();
  EXPECT_DOUBLE_EQ(simulated.time, 5.0);
  EXPECT_TRUE(simulated.basePosition.isApprox(state.basePosition, 1e-12));
  EXPECT_NEAR(simulated.baseOrientation.angularDistance(state.baseOrientation), 0.0, 1e-7);
  EXPECT_TRUE(simulated.baseLinearVelocity.isApprox(state.baseLinearVelocity, 1e-12));
  EXPECT_TRUE(simulated.baseAngularVelocity.isApprox(state.baseAngularVelocity, 1e-12));
  EXPECT_TRUE(simulated.jointPositions.isApprox(state.jointPositions, 1e-12));
  EXPECT_TRUE(simulated.jointVelocities.isApprox(state.jointVelocities, 1e-12));
  EXPECT_TRUE(simulated.contactsValid);
  EXPECT_TRUE(simulated.contacts.none());

  // Linear velocity is in the base frame: robot rotated by 90 degrees moves along the world y axis
  state = createState(1.0);
  state.baseOrientation = Eigen::AngleAxis<scalar_t>(M_PI_2, vector3_t::UnitZ());
  state.baseLinearVelocity = vector3_t(1.0, 0.0, 0.0);
  simulator->reset(state);
  for(size_t i = 0; i < 50; ++i) simulator->step(createCommand(state), controlPeriod);
  EXPECT_NEAR(simulator->getState().time, 0.1, 1e-9);
  EXPECT_NEAR(simulator->getState().basePosition.y(), 0.1, 2e-3);
  EXPECT_NEAR(simulator->getState().basePosition.x(), -3.0, 2e-3);
}

TEST(MujocoSimulatorTest, standing)
{
  const auto simulator = createSimulator();

  // Model of the robot as in its URDF: mass, joint limits in radians
  const MujocoScene scene(SCENE_FILE);
  EXPECT_NEAR(mj_getTotalmass(&scene.getModel()), 21.386, 1e-6);
  const int knee = mj_name2id(&scene.getModel(), mjOBJ_JOINT, "RRK_joint");
  EXPECT_NEAR(scene.getModel().jnt_range[2 * knee + 1], 2.79253, 1e-9);

  const auto state = createState(0.385);
  const auto command = createCommand(state);
  simulator->reset(state);
  for(size_t i = 0; i < 1000; ++i) simulator->step(command, controlPeriod);

  const auto& simulated = simulator->getState();
  EXPECT_NEAR(simulated.time, 2.0, 1e-9);
  EXPECT_EQ(simulated.contacts.to_ulong(), 0b1111u);
  EXPECT_LT(simulated.baseLinearVelocity.norm(), 0.01);
  EXPECT_GT(simulated.basePosition.z(), 0.33);
  EXPECT_NEAR(simulated.basePosition.x(), -3.0, 0.05);

  // The same start gives the same motion
  const vector3_t position = simulated.basePosition;
  simulator->reset(state);
  for(size_t i = 0; i < 1000; ++i) simulator->step(command, controlPeriod);
  EXPECT_EQ(simulator->getState().basePosition, position);
}

TEST(MujocoSimulatorTest, contactsAndTorques)
{
  const auto simulator = createSimulator();

  // One leg is lifted (end effector 2: LFF_link, joints 0-2), others stand
  const auto state = createState(0.385);
  auto command = createCommand(state);
  command.jointPositions(1) = -1.2;
  command.jointPositions(2) = 2.4;
  simulator->reset(state);
  for(size_t i = 0; i < 50; ++i) simulator->step(command, controlPeriod);
  EXPECT_FALSE(simulator->getState().contacts[2]);

  // Torques: command and feedback, limited
  simulator->reset(createState(1.0));
  command = createCommand(state);
  command.jointTorques(0) = 3.0;
  command.jointPositions(3) += 0.01;
  command.jointTorques(5) = 100.0;
  command.jointTorques(8) = -100.0;
  simulator->step(command, 0.001);
  const auto& torques = simulator->getAppliedJointTorques();
  EXPECT_NEAR(torques(0), 3.0, 1e-9);
  EXPECT_NEAR(torques(3), 0.8, 1e-9);
  EXPECT_NEAR(torques(5), 34.895, 1e-9);
  EXPECT_NEAR(torques(8), -34.895, 1e-9);
  EXPECT_GT(simulator->getState().jointVelocities(5), 0.0);
  EXPECT_LT(simulator->getState().jointVelocities(8), 0.0);
}
