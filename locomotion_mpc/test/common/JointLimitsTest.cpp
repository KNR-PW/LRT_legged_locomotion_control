#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <legged_locomotion_mpc/common/JointLimits.hpp>

#include "../include/definitions.hpp"

#include <floating_base_model/FactoryFunctions.hpp>
#include <floating_base_model/JointTransmissions.hpp>

using namespace ocs2;
using namespace floating_base_model;
using namespace legged_locomotion_mpc;

namespace
{
  const std::vector<std::string> jointNames = {"first_joint", "second_joint"};

  // Robot model (URDF) limits of the two joints
  JointLimits createRobotModelLimits()
  {
    JointLimits limits;
    limits.lowerPositions = (vector_t(2) << -1.0, 0.0).finished();
    limits.upperPositions = (vector_t(2) << 1.0, 2.0).finished();
    limits.velocities = (vector_t(2) << 10.0, 20.0).finished();
    limits.torques = (vector_t(2) << 5.0, 6.0).finished();
    return limits;
  }

  std::string jointBlock(const std::string& name, const std::string& lowerPosition,
    const std::string& upperPosition, const std::string& velocity, const std::string& torque)
  {
    std::string block = "  " + name + "\n  {\n";
    if(!lowerPosition.empty()) block += "    lowerPosition " + lowerPosition + "\n";
    if(!upperPosition.empty()) block += "    upperPosition " + upperPosition + "\n";
    if(!velocity.empty()) block += "    velocity " + velocity + "\n";
    if(!torque.empty()) block += "    torque " + torque + "\n";
    return block + "  }\n";
  }

  // Limits of the first joint within the robot model limits
  const std::string firstJoint = jointBlock("first_joint", "-0.5", "0.5", "8.0", "4.0");

  JointLimits load(const std::string& blocks, const JointLimits& robotModelLimits = createRobotModelLimits())
  {
    const std::string path = (std::filesystem::temp_directory_path() / "joint_limits_test.info").string();
    std::ofstream file(path);
    file << "joint_limits\n{\n" << blocks << "}\n";
    file.close();
    return loadJointLimits(path, jointNames, robotModelLimits, "joint_limits", false);
  }
} // namespace

TEST(JointLimitsTest, loader)
{
  // Tighter than the robot model limits, second joint equal to them
  const auto limits = load(firstJoint + jointBlock("second_joint", "0.0", "2.0", "20.0", "6.0"));
  EXPECT_DOUBLE_EQ(limits.lowerPositions(0), -0.5);
  EXPECT_DOUBLE_EQ(limits.upperPositions(0), 0.5);
  EXPECT_DOUBLE_EQ(limits.velocities(0), 8.0);
  EXPECT_DOUBLE_EQ(limits.torques(0), 4.0);
  EXPECT_DOUBLE_EQ(limits.lowerPositions(1), 0.0);
  EXPECT_DOUBLE_EQ(limits.upperPositions(1), 2.0);
  EXPECT_DOUBLE_EQ(limits.velocities(1), 20.0);
  EXPECT_DOUBLE_EQ(limits.torques(1), 6.0);

  // Order of the blocks does not matter
  const auto reversed = load(jointBlock("second_joint", "0.5", "1.5", "15.0", "5.5") + firstJoint);
  EXPECT_DOUBLE_EQ(reversed.lowerPositions(0), -0.5);
  EXPECT_DOUBLE_EQ(reversed.lowerPositions(1), 0.5);
}

TEST(JointLimitsTest, missingAndUnknownJoints)
{
  // No block, missing, unknown and repeated joint
  const std::string path = (std::filesystem::temp_directory_path() / "joint_limits_test_empty.info").string();
  std::ofstream(path) << "other_settings\n{\n  value 1.0\n}\n";
  EXPECT_THROW(loadJointLimits(path, jointNames, createRobotModelLimits(), "joint_limits", false),
    std::invalid_argument);
  EXPECT_THROW(load(firstJoint), std::invalid_argument);
  EXPECT_THROW(load(firstJoint + jointBlock("second_joint", "0.5", "1.5", "15.0", "5.5")
    + jointBlock("third_joint", "0.5", "1.5", "15.0", "5.5")), std::invalid_argument);
  EXPECT_THROW(load(firstJoint + firstJoint + jointBlock("second_joint", "0.5", "1.5", "15.0", "5.5")),
    std::invalid_argument);

  // Every value is required
  EXPECT_THROW(load(firstJoint + jointBlock("second_joint", "", "1.5", "15.0", "5.5")), std::invalid_argument);
  EXPECT_THROW(load(firstJoint + jointBlock("second_joint", "0.5", "", "15.0", "5.5")), std::invalid_argument);
  EXPECT_THROW(load(firstJoint + jointBlock("second_joint", "0.5", "1.5", "", "5.5")), std::invalid_argument);
  EXPECT_THROW(load(firstJoint + jointBlock("second_joint", "0.5", "1.5", "15.0", "")), std::invalid_argument);

  // Limits of the robot model have the size of the joint names
  auto wrongSize = createRobotModelLimits();
  wrongSize.torques = vector_t::Ones(3);
  EXPECT_THROW(load(firstJoint + jointBlock("second_joint", "0.5", "1.5", "15.0", "5.5"), wrongSize),
    std::invalid_argument);
}

TEST(JointLimitsTest, invalidValues)
{
  const auto second = [](const std::string& lower, const std::string& upper, const std::string& velocity,
    const std::string& torque)
  {
    return load(firstJoint + jointBlock("second_joint", lower, upper, velocity, torque));
  };
  EXPECT_NO_THROW(second("0.5", "1.5", "15.0", "5.5"));

  // Lower position not smaller than the upper one, velocity and torque not positive
  EXPECT_THROW(second("1.0", "1.0", "15.0", "5.5"), std::invalid_argument);
  EXPECT_THROW(second("1.5", "0.5", "15.0", "5.5"), std::invalid_argument);
  EXPECT_THROW(second("0.5", "1.5", "0.0", "5.5"), std::invalid_argument);
  EXPECT_THROW(second("0.5", "1.5", "15.0", "-1.0"), std::invalid_argument);

  // Wider than the robot model (URDF): lower position below, upper position, velocity and torque above
  EXPECT_THROW(second("-0.1", "1.5", "15.0", "5.5"), std::invalid_argument);
  EXPECT_THROW(second("0.5", "2.1", "15.0", "5.5"), std::invalid_argument);
  EXPECT_THROW(second("0.5", "1.5", "20.1", "5.5"), std::invalid_argument);
  EXPECT_THROW(second("0.5", "1.5", "15.0", "6.1"), std::invalid_argument);
}

TEST(JointLimitsTest, robotModelLimits)
{
  // Last elements of a model with a floating base (7 positions and 6 velocities of the base)
  struct Model
  {
    vector_t lowerPositionLimit;
    vector_t upperPositionLimit;
    vector_t velocityLimit;
    vector_t effortLimit;
  };
  Model model;
  model.lowerPositionLimit = (vector_t(9) << -9, -9, -9, -9, -9, -9, -9, -1.0, 0.0).finished();
  model.upperPositionLimit = (vector_t(9) << 9, 9, 9, 9, 9, 9, 9, 1.0, 2.0).finished();
  model.velocityLimit = (vector_t(8) << 9, 9, 9, 9, 9, 9, 10.0, 20.0).finished();
  model.effortLimit = (vector_t(8) << 9, 9, 9, 9, 9, 9, 5.0, 6.0).finished();

  const auto limits = getRobotModelJointLimits(model, 2);
  const auto expected = createRobotModelLimits();
  EXPECT_TRUE(limits.lowerPositions.isApprox(expected.lowerPositions));
  EXPECT_TRUE(limits.upperPositions.isApprox(expected.upperPositions));
  EXPECT_TRUE(limits.velocities.isApprox(expected.velocities));
  EXPECT_TRUE(limits.torques.isApprox(expected.torques));
}

// Limits of the test config (knees only bent, torques 0.75 of the URDF effort) against the test URDF of Meldog
TEST(JointLimitsTest, meldog)
{
  const PinocchioInterface interface = createPinocchioInterfaceFromUrdfFile(meldogWithBaseLinkUrdfFile, baseLink);
  const auto& model = interface.getModel();
  const auto names = getActuatedJointNames(model);
  ASSERT_EQ(names.size(), static_cast<size_t>(Meldog::ACTUATED_DOF_NUM));

  const auto robotModelLimits = getRobotModelJointLimits(model, names.size());
  const auto limits = loadJointLimits(meldogConfigFolder + "joint_limits_settings.info", names, robotModelLimits,
    "joint_limits", false);

  for(size_t i = 0; i < names.size(); ++i)
  {
    const auto index = static_cast<Eigen::Index>(i);
    EXPECT_DOUBLE_EQ(robotModelLimits.torques(index), 34.895) << names[i];
    EXPECT_DOUBLE_EQ(limits.torques(index), 0.75 * 34.895) << names[i];
    EXPECT_DOUBLE_EQ(limits.velocities(index), robotModelLimits.velocities(index)) << names[i];
    EXPECT_DOUBLE_EQ(limits.upperPositions(index), robotModelLimits.upperPositions(index)) << names[i];
    if(names[i][2] == 'K')
    {
      EXPECT_DOUBLE_EQ(limits.lowerPositions(index), 0.3) << names[i];
      EXPECT_LT(robotModelLimits.lowerPositions(index), 0.0) << names[i];
    }
    else
    {
      EXPECT_DOUBLE_EQ(limits.lowerPositions(index), robotModelLimits.lowerPositions(index)) << names[i];
    }
  }
}
