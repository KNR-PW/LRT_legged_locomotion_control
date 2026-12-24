#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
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
#include <legged_locomotion_rl/mujoco/MujocoTerrain.hpp>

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
  EXPECT_DOUBLE_EQ(settings.terrainPlanePatchErrorThreshold, 0.001);
  EXPECT_DOUBLE_EQ(settings.terrainRansacDistanceThreshold, 0.005);
  auto wrongThreshold = settings;
  wrongThreshold.terrainPlaneFitDistanceThreshold = 0.0;
  EXPECT_THROW(checkMujocoSimulatorSettings(wrongThreshold), std::invalid_argument);

  // Transmissions of Meldog: gearboxes of the thigh joints, four bar linkages of hips and knees
  EXPECT_EQ(settings.jointTransmissions.simpleTransmissions.size(), 4u);
  EXPECT_EQ(settings.jointTransmissions.differentialTransmissions.size(), 0u);
  ASSERT_EQ(settings.jointTransmissions.fourBarLinkages.size(), 4u);
  EXPECT_EQ(settings.jointTransmissions.fourBarLinkages[0].firstJoint, "LFH_joint");

  // Randomization: keys of the block are required, scales are positive
  EXPECT_DOUBLE_EQ(settings.randomization.minimumBaseMassScale, 0.85);
  EXPECT_DOUBLE_EQ(settings.randomization.maximumJointFrictionScale, 2.0);
  auto wrongScale = settings;
  wrongScale.randomization.minimumFrictionScale = 0.0;
  EXPECT_THROW(checkMujocoSimulatorSettings(wrongScale), std::invalid_argument);
  auto wrongRange = settings;
  wrongRange.randomization.minimumMotorStrengthScale = 1.5;
  EXPECT_THROW(checkMujocoSimulatorSettings(wrongRange), std::invalid_argument);
  auto negativeOffset = settings;
  negativeOffset.randomization.maximumLinkComOffset = -0.01;
  EXPECT_THROW(checkMujocoSimulatorSettings(negativeOffset), std::invalid_argument);

  std::ifstream file(SIMULATOR_CONFIG_FILE);
  std::string content((std::istreambuf_iterator<char>(file)), std::istreambuf_iterator<char>());
  const size_t keyPosition = content.find("    maximumJointDampingScale");
  ASSERT_NE(keyPosition, std::string::npos);
  content.erase(keyPosition, content.find('\n', keyPosition) - keyPosition);
  const std::string path = (std::filesystem::temp_directory_path() / "mujoco_simulator_test.info").string();
  std::ofstream(path) << content;
  EXPECT_THROW(loadMujocoSimulatorSettings(path, "mujoco_simulator_settings", false), std::invalid_argument);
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
  settings = loadSettings();
  settings.jointTransmissions.fourBarLinkages[0].secondJoint = "unknown_joint";
  EXPECT_THROW(createSimulator(settings), std::invalid_argument);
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

  // Four bar linkage (joints 4 and 5: LRH_joint, LRK_joint): the hip torque is the sum of two actuators, the knee
  // torque is the second actuator, actuators are limited
  simulator->reset(createState(1.0));
  command = createCommand(state);
  command.jointTorques(4) = 60.0;
  command.jointTorques(5) = 30.0;
  command.jointTorques(7) = 60.0;
  simulator->step(command, 0.001);
  EXPECT_NEAR(simulator->getAppliedJointTorques()(4), 60.0, 1e-9);
  EXPECT_NEAR(simulator->getAppliedJointTorques()(5), 30.0, 1e-9);
  EXPECT_NEAR(simulator->getAppliedActuatorTorques()(4), 30.0, 1e-9);
  EXPECT_NEAR(simulator->getAppliedActuatorTorques()(5), 30.0, 1e-9);
  // Hip without the knee actuator (joints 7 and 8: RFH_joint, RFK_joint): only its own actuator
  EXPECT_NEAR(simulator->getAppliedJointTorques()(7), 34.895, 1e-9);
  EXPECT_NEAR(simulator->getAppliedJointTorques()(8), 0.0, 1e-9);
}

// Every body of the robot, every geom and joint get their own values from the nominal model of the scene
TEST(MujocoSimulatorTest, randomization)
{
  const auto settings = loadSettings();
  const auto& randomization = settings.randomization;
  const auto simulator = createSimulator(settings);
  const MujocoScene scene(SCENE_FILE);
  const mjModel& nominal = scene.getModel();
  const int base = mj_name2id(&nominal, mjOBJ_BODY, "trunk_link");
  const int link = mj_name2id(&nominal, mjOBJ_BODY, "RRLL_link");
  const int knee = mj_name2id(&nominal, mjOBJ_JOINT, "RRK_joint");
  const int kneeDof = nominal.jnt_dofadr[knee];
  const int foot = mj_name2id(&nominal, mjOBJ_GEOM, "RRF_link");
  const int ground = mj_name2id(&nominal, mjOBJ_GEOM, "ground");
  ASSERT_GE(base, 0);
  ASSERT_GE(link, 0);

  // Minimum of every range
  const auto minimum = [](scalar_t minimumValue, scalar_t) {return minimumValue;};
  simulator->randomize(minimum);
  const mjModel& model = simulator->getModel();

  scalar_t expectedMass = 0.0;
  for(int body = 1; body < nominal.nbody; ++body)
  {
    expectedMass += nominal.body_mass[body] * (body == base ? randomization.minimumBaseMassScale :
      randomization.minimumLinkMassScale);
  }
  EXPECT_NEAR(mj_getTotalmass(&model), expectedMass, 1e-9);
  EXPECT_NEAR(model.body_mass[base], randomization.minimumBaseMassScale * nominal.body_mass[base], 1e-12);
  EXPECT_NEAR(model.body_inertia[3 * link + 1], randomization.minimumLinkMassScale
    * nominal.body_inertia[3 * link + 1], 1e-12);
  EXPECT_NEAR(model.body_ipos[3 * base], nominal.body_ipos[3 * base] - randomization.maximumBaseComOffset, 1e-12);
  EXPECT_NEAR(model.body_ipos[3 * link + 2], nominal.body_ipos[3 * link + 2] - randomization.maximumLinkComOffset,
    1e-12);
  EXPECT_NEAR(model.geom_friction[3 * foot], randomization.minimumFrictionScale * nominal.geom_friction[3 * foot],
    1e-12);
  EXPECT_NEAR(model.geom_friction[3 * ground], randomization.minimumFrictionScale
    * nominal.geom_friction[3 * ground], 1e-12);
  EXPECT_NEAR(model.dof_damping[kneeDof], randomization.minimumJointDampingScale * nominal.dof_damping[kneeDof],
    1e-12);
  EXPECT_NEAR(model.dof_frictionloss[kneeDof], randomization.minimumJointFrictionScale
    * nominal.dof_frictionloss[kneeDof], 1e-12);
  for(const scalar_t strength: simulator->getMotorStrengths())
  {
    EXPECT_DOUBLE_EQ(strength, randomization.minimumMotorStrengthScale);
  }

  // Values are not accumulated, scene and other simulators keep the nominal model
  simulator->randomize(minimum);
  EXPECT_NEAR(mj_getTotalmass(&model), expectedMass, 1e-9);
  EXPECT_NEAR(mj_getTotalmass(&nominal), 21.386, 1e-6);
  EXPECT_NEAR(mj_getTotalmass(&createSimulator(settings)->getModel()), 21.386, 1e-6);

  // Ranges symmetric around the nominal model: midpoints give it
  auto symmetric = settings;
  symmetric.randomization.minimumBaseMassScale = 0.8;
  symmetric.randomization.maximumBaseMassScale = 1.2;
  symmetric.randomization.minimumLinkMassScale = 0.9;
  symmetric.randomization.maximumLinkMassScale = 1.1;
  const auto symmetricSimulator = createSimulator(symmetric);
  symmetricSimulator->randomize([](scalar_t minimumValue, scalar_t maximumValue)
  {
    return 0.5 * (minimumValue + maximumValue);
  });
  EXPECT_NEAR(mj_getTotalmass(&symmetricSimulator->getModel()), 21.386, 1e-6);
  EXPECT_NEAR(symmetricSimulator->getModel().body_ipos[3 * base], nominal.body_ipos[3 * base], 1e-12);

  // Motor strength scales the torque of the joint controller and its limits
  const auto state = createState(1.0);
  auto command = createCommand(state);
  command.jointTorques(0) = 3.0;
  command.jointTorques(5) = 100.0;
  simulator->reset(state);
  simulator->step(command, 0.001);
  EXPECT_NEAR(simulator->getAppliedJointTorques()(0), randomization.minimumMotorStrengthScale * 3.0, 1e-9);
  EXPECT_NEAR(simulator->getAppliedJointTorques()(5), randomization.minimumMotorStrengthScale * 34.895, 1e-9);
}

// Force at the center of mass of the base changes the momentum of the robot in the air, reset removes it
TEST(MujocoSimulatorTest, baseExternalForce)
{
  const auto simulator = createSimulator();
  const auto state = createState(2.0);
  const auto command = createCommand(state);
  simulator->reset(state);
  EXPECT_THROW(simulator->setBaseExternalForce(vector3_t(std::nan(""), 0.0, 0.0)), std::invalid_argument);

  // Velocity of the center of mass of the whole robot (subtree of the base)
  const mjModel& model = simulator->getModel();
  const int base = mj_name2id(&model, mjOBJ_BODY, "trunk_link");
  const auto getCenterOfMassVelocity = [&]()
  {
    std::unique_ptr<mjData, MujocoDataDeleter> data(mj_copyData(nullptr, &model, &simulator->getData()));
    mj_forward(&model, data.get());
    mj_subtreeVel(&model, data.get());
    return vector3_t(data->subtree_linvel[3 * base], data->subtree_linvel[3 * base + 1],
      data->subtree_linvel[3 * base + 2]);
  };

  // Momentum of the robot grows by force * time (no contacts)
  const scalar_t force = 50.0;
  simulator->setBaseExternalForce(vector3_t(0.0, force, 0.0));
  EXPECT_EQ(simulator->getBaseExternalForce(), vector3_t(0.0, force, 0.0));
  for(size_t i = 0; i < 50; ++i) simulator->step(command, controlPeriod);
  const scalar_t mass = mj_getTotalmass(&model);
  EXPECT_NEAR(getCenterOfMassVelocity().y(), force * 0.1 / mass, 1e-6);
  EXPECT_NEAR(getCenterOfMassVelocity().x(), 0.0, 1e-6);

  simulator->reset(state);
  EXPECT_EQ(simulator->getBaseExternalForce(), vector3_t::Zero());
  for(size_t i = 0; i < 50; ++i) simulator->step(command, controlPeriod);
  EXPECT_NEAR(getCenterOfMassVelocity().y(), 0.0, 1e-6);
}

// Training scene (scripts/generate_terrain_scene.py): ground under the robot is flat at every start place and the
// robot stands there on its joint controllers
TEST(MujocoSceneTest, trainingScene)
{
  const auto scene = std::make_shared<const MujocoScene>(TRAINING_SCENE_FILE);
  ASSERT_FALSE(scene->getStartPlaces().empty());
  const auto terrain = std::make_shared<const terrain_model::PlanarTerrainModel>(
    terrain_model::TerrainPlane(terrain_model::vector3_t::Zero(), terrain_model::matrix3_t::Identity()));
  MujocoSimulator simulator(scene, terrain, loadSettings(), jointNames, endEffectorNames);

  for(const auto& place: scene->getStartPlaces())
  {
    // Feet of the standing robot are less than 0.4 m from the base in x and y
    const scalar_t groundHeight = scene->getTerrainHeight(place.x, place.y);
    for(scalar_t dx = -0.5; dx <= 0.5; dx += 0.05)
    {
      for(scalar_t dy = -0.5; dy <= 0.5; dy += 0.05)
      {
        ASSERT_NEAR(scene->getTerrainHeight(place.x + dx, place.y + dy), groundHeight, 1e-9) << place.name;
      }
    }

    auto state = createState(groundHeight + 0.385);
    state.basePosition.x() = place.x;
    state.basePosition.y() = place.y;
    simulator.reset(state);
    for(size_t i = 0; i < 1000; ++i) simulator.step(createCommand(state), controlPeriod);
    EXPECT_EQ(simulator.getState().contacts.to_ulong(), 0b1111u) << place.name;
    EXPECT_GT(simulator.getState().basePosition.z() - groundHeight, 0.33) << place.name;
    EXPECT_LT(simulator.getState().baseLinearVelocity.norm(), 0.01) << place.name;
  }
}

// Terrain of the MPC agrees with the training scene on every tile: away from edges of steps and stones, the plane
// under a point is at the height of the scene and horizontal (the terrain of each tile is printed)
TEST(MujocoTerrainTest, trainingScene)
{
  const MujocoScene scene(TRAINING_SCENE_FILE);
  const auto terrain = createMujocoTerrain(scene, loadSettings());

  // Tiles of the scene are 6 m wide with the start place in the middle. Points closer to an edge than two grid
  // steps are skipped, cells of the height map there mix heights of both sides.
  constexpr scalar_t halfSize = 2.5;
  constexpr scalar_t gridStep = 0.05;
  constexpr int pointNumber = 101;
  constexpr int edgeSteps = 2;
  constexpr scalar_t heightTolerance = 0.01;
  constexpr scalar_t tiltTolerance = 0.05;
  for(const auto& place: scene.getStartPlaces())
  {
    const auto getX = [&place](int i) { return place.x - halfSize + i * gridStep; };
    const auto getY = [&place](int j) { return place.y - halfSize + j * gridStep; };
    std::vector<scalar_t> heights(pointNumber * pointNumber);
    for(int i = 0; i < pointNumber; ++i)
    {
      for(int j = 0; j < pointNumber; ++j)
      {
        heights[i * pointNumber + j] = scene.getTerrainHeight(getX(i), getY(j));
      }
    }

    size_t checkedPoints = 0;
    size_t wrongPoints = 0;
    scalar_t maximumError = 0.0;
    scalar_t maximumTilt = 0.0;
    terrain_model::vector2_t worstPoint = terrain_model::vector2_t::Zero();
    for(int i = edgeSteps; i < pointNumber - edgeSteps; ++i)
    {
      for(int j = edgeSteps; j < pointNumber - edgeSteps; ++j)
      {
        const scalar_t height = heights[i * pointNumber + j];
        bool nearEdge = false;
        for(int di = -edgeSteps; di <= edgeSteps && !nearEdge; ++di)
        {
          for(int dj = -edgeSteps; dj <= edgeSteps && !nearEdge; ++dj)
          {
            nearEdge = std::abs(heights[(i + di) * pointNumber + j + dj] - height) > 1e-6;
          }
        }
        if(nearEdge)
        {
          continue;
        }
        ++checkedPoints;

        // The plane can be found next to the point, its height is taken at the point
        const terrain_model::vector3_t point(getX(i), getY(j), height);
        const auto plane = terrain->getLocalTerrainAtPositionInWorldAlongGravity(point);
        const terrain_model::vector3_t normal = plane.getSurfaceNormalInWorld();
        const terrain_model::vector3_t& position = plane.getPosition();
        const scalar_t planeHeight = position.z() - (normal.x() * (point.x() - position.x())
          + normal.y() * (point.y() - position.y())) / normal.z();
        const scalar_t error = std::abs(planeHeight - height);
        maximumTilt = std::max(maximumTilt, std::acos(std::min(normal.z(), 1.0)));
        if(error > heightTolerance)
        {
          ++wrongPoints;
        }
        if(error > maximumError)
        {
          maximumError = error;
          worstPoint = point.head<2>();
        }
      }
    }

    const scalar_t startHeight = heights[(pointNumber / 2) * pointNumber + pointNumber / 2];
    const scalar_t smoothedError = terrain->getSmoothedPosition({place.x, place.y}).z() - startHeight;
    std::cout << place.name << ": " << checkedPoints << " points away from edges, " << wrongPoints
      << " with a plane error over " << heightTolerance << " m, largest error " << maximumError << " m at "
      << worstPoint.transpose() << ", largest tilt " << maximumTilt * 180.0 / M_PI
      << " deg, smoothed height error at the start " << smoothedError << " m" << std::endl;

    ASSERT_GT(checkedPoints, 0u) << place.name;
    EXPECT_LT(maximumError, heightTolerance) << place.name << " at " << worstPoint.transpose();
    EXPECT_LT(maximumTilt, tiltTolerance) << place.name;
  }
}
