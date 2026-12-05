#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <string>

#include <legged_locomotion_mpc/soft_constraint/JointTorqueLimitsSoftConstraint.hpp>

#include "../test/include/definitions.hpp"

using namespace ocs2;
using namespace legged_locomotion_mpc;

TEST(JointTorqueLimitsSoftConstraintTest, loader)
{
  const std::string constraintFilePath = meldogConfigFolder + "joint_torque_limits_soft_constraint_settings.info";

  const auto constraintSettings = loadJointTorqueLimitsSoftConstraintSettings(constraintFilePath);

  EXPECT_TRUE(constraintSettings.barrierSettings.mu == 0.5);
  EXPECT_TRUE(constraintSettings.barrierSettings.delta == 0.6);
  EXPECT_TRUE(constraintSettings.torqueLimitScale == 0.9);
}

TEST(JointTorqueLimitsSoftConstraintTest, torqueLimitScaleIsRequired)
{
  const auto load = [](const std::string& scale)
  {
    const std::string path = (std::filesystem::temp_directory_path()
      / "joint_torque_limits_scale_test.info").string();
    std::ofstream file(path);
    file << "joint_torque_limits_soft_constraint_settings\n{\n  mu 0.1\n  delta 0.01\n" << scale << "}\n";
    file.close();
    return loadJointTorqueLimitsSoftConstraintSettings(path, "joint_torque_limits_soft_constraint_settings", false);
  };

  EXPECT_EQ(load("  torqueLimitScale 0.85\n").torqueLimitScale, 0.85);
  EXPECT_EQ(load("  torqueLimitScale 1.0\n").torqueLimitScale, 1.0);
  EXPECT_THROW(load(""), std::invalid_argument);
  EXPECT_THROW(load("  torqueLimitScale 0.0\n"), std::invalid_argument);
  EXPECT_THROW(load("  torqueLimitScale -0.5\n"), std::invalid_argument);
  EXPECT_THROW(load("  torqueLimitScale 1.2\n"), std::invalid_argument);
}