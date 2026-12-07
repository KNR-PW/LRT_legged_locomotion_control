#include <gtest/gtest.h>

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <stdexcept>

#include <floating_base_model/FactoryFunctions.hpp>
#include <floating_base_model/JointTransmissions.hpp>

#include "include/definitions.h"

using namespace ocs2;
using namespace floating_base_model;

namespace
{
  const std::vector<std::string> jointNames = {"T1", "H1", "K1", "T2", "H2", "K2"};

  TwoJointTransmissionSettings twoJoint(const std::string& first, const std::string& second,
    scalar_t nj1, scalar_t nj2, scalar_t na1, scalar_t na2)
  {
    TwoJointTransmissionSettings transmission;
    transmission.firstJoint = first;
    transmission.secondJoint = second;
    transmission.firstJointReduction = nj1;
    transmission.secondJointReduction = nj2;
    transmission.firstActuatorReduction = na1;
    transmission.secondActuatorReduction = na2;
    return transmission;
  }

  JointTransmissionsSettings allTransmissions()
  {
    JointTransmissionsSettings settings;
    settings.simpleTransmissions.push_back({"T1", 6.0});
    settings.fourBarLinkages.push_back(twoJoint("H1", "K1", 1.5, -2.0, 3.0, 0.5));
    settings.differentialTransmissions.push_back(twoJoint("H2", "K2", 2.0, 1.5, -0.5, 4.0));
    return settings;
  }

  // Effort and velocity maps from actuators to joints (equations of ros2_control transmission_interface)
  vector_t actuatorToJointEfforts(const vector_t& tauA)
  {
    vector_t tauJ = tauA;
    // Simple: tau_j = n tau_a
    tauJ(0) = 6.0 * tauA(0);
    // Four bar: tau_j1 = n_j1 n_a1 tau_a1 + n_a2 tau_a2, tau_j2 = n_j2 n_a2 tau_a2
    tauJ(1) = 1.5 * 3.0 * tauA(1) + 0.5 * tauA(2);
    tauJ(2) = -2.0 * 0.5 * tauA(2);
    // Differential: tau_j1 = n_j1 (n_a1 tau_a1 + n_a2 tau_a2), tau_j2 = n_j2 (n_a1 tau_a1 - n_a2 tau_a2)
    tauJ(4) = 2.0 * (-0.5 * tauA(4) + 4.0 * tauA(5));
    tauJ(5) = 1.5 * (-0.5 * tauA(4) - 4.0 * tauA(5));
    return tauJ;
  }

  vector_t actuatorToJointVelocities(const vector_t& dqA)
  {
    vector_t dqJ = dqA;
    // Simple: dq_j = dq_a / n
    dqJ(0) = dqA(0) / 6.0;
    // Differential: dq_j1 = (dq_a1 / n_a1 + dq_a2 / n_a2) / (2 n_j1), dq_j2 = (dq_a1 / n_a1 - dq_a2 / n_a2) / (2 n_j2)
    dqJ(4) = (dqA(4) / -0.5 + dqA(5) / 4.0) / (2.0 * 2.0);
    dqJ(5) = (dqA(4) / -0.5 - dqA(5) / 4.0) / (2.0 * 1.5);
    // Four bar (from the conservation of energy): dq_j1 = dq_a1 / (n_j1 n_a1),
    // dq_j2 = (dq_a2 / n_a2 - dq_j1) / n_j2
    dqJ(1) = dqA(1) / (1.5 * 3.0);
    dqJ(2) = (dqA(2) / 0.5 - dqJ(1)) / -2.0;
    return dqJ;
  }

  std::string writeFile(const std::string& content)
  {
    const std::string path = (std::filesystem::temp_directory_path() / "joint_transmissions_test.info").string();
    std::ofstream file(path);
    file << content;
    return path;
  }
} // namespace

TEST(JointTransmissions, identityWithoutTransmissions)
{
  const JointTransmissions transmissions(jointNames, JointTransmissionsSettings());
  EXPECT_TRUE(transmissions.getJointToActuatorEffortMap().isIdentity());
  EXPECT_TRUE(transmissions.getJointToActuatorVelocityMap().isIdentity());
}

TEST(JointTransmissions, mapsInvertTransmissionEquations)
{
  const JointTransmissions transmissions(jointNames, allTransmissions());
  const matrix_t& T = transmissions.getJointToActuatorEffortMap();
  const matrix_t& V = transmissions.getJointToActuatorVelocityMap();
  vector_t actuatorReductions(6);
  actuatorReductions << 6.0, 3.0, 0.5, 1.0, -0.5, 4.0;

  for(int k = 0; k < 10; ++k)
  {
    const vector_t tauA = vector_t::Random(6);
    const vector_t dqA = vector_t::Random(6);
    // Joint to actuator maps invert the actuator to joint equations, actuators at gearbox outputs
    EXPECT_TRUE((T * actuatorToJointEfforts(tauA) - actuatorReductions.cwiseProduct(tauA)).norm() < 1e-12);
    EXPECT_TRUE((V * actuatorToJointVelocities(dqA) - dqA.cwiseQuotient(actuatorReductions)).norm() < 1e-12);

    // Conservation of energy
    const vector_t tauJ = vector_t::Random(6);
    const vector_t dqJ = vector_t::Random(6);
    EXPECT_NEAR((T * tauJ).dot(V * dqJ), tauJ.dot(dqJ), 1e-12);
  }

  // Direct drive joint and simple transmission stay unchanged (actuator at the gearbox output)
  EXPECT_EQ(T(3, 3), 1.0);
  EXPECT_EQ(V(3, 3), 1.0);
  EXPECT_EQ(T.row(3).cwiseAbs().sum(), 1.0);
  EXPECT_NEAR(T(0, 0), 1.0, 1e-12);
  EXPECT_NEAR(V(0, 0), 1.0, 1e-12);
}

TEST(JointTransmissions, actuatorReductionsDoNotChangeMaps)
{
  // Meldog: actuators 9.81, linkage 1.0 gives the same maps as all reductions 1.0
  JointTransmissionsSettings unit, meldog;
  unit.fourBarLinkages.push_back(twoJoint("H1", "K1", 1.0, 1.0, 1.0, 1.0));
  meldog.simpleTransmissions.push_back({"T1", 9.81});
  meldog.fourBarLinkages.push_back(twoJoint("H1", "K1", 1.0, 1.0, 9.81, 9.81));
  const JointTransmissions unitTransmissions(jointNames, unit);
  const JointTransmissions meldogTransmissions(jointNames, meldog);
  EXPECT_LT((unitTransmissions.getJointToActuatorEffortMap()
    - meldogTransmissions.getJointToActuatorEffortMap()).norm(), 1e-12);
  EXPECT_LT((unitTransmissions.getJointToActuatorVelocityMap()
    - meldogTransmissions.getJointToActuatorVelocityMap()).norm(), 1e-12);
}

TEST(JointTransmissions, fourBarLinkageWithUnitReductions)
{
  JointTransmissionsSettings settings;
  settings.fourBarLinkages.push_back(twoJoint("H1", "K1", 1.0, 1.0, 1.0, 1.0));
  const JointTransmissions transmissions(jointNames, settings);

  // tau_a1 = tau_H - tau_K, tau_a2 = tau_K, dq_a1 = dq_H, dq_a2 = dq_H + dq_K
  vector_t tau = vector_t::Zero(6);
  tau(1) = 3.0;
  tau(2) = 5.0;
  const vector_t tauA = transmissions.getJointToActuatorEffortMap() * tau;
  EXPECT_NEAR(tauA(1), -2.0, 1e-12);
  EXPECT_NEAR(tauA(2), 5.0, 1e-12);

  const vector_t dqA = transmissions.getJointToActuatorVelocityMap() * tau;
  EXPECT_NEAR(dqA(1), 3.0, 1e-12);
  EXPECT_NEAR(dqA(2), 8.0, 1e-12);
}

TEST(JointTransmissions, wrongSettings)
{
  JointTransmissionsSettings unknown;
  unknown.simpleTransmissions.push_back({"X", 1.0});
  EXPECT_THROW(JointTransmissions(jointNames, unknown), std::invalid_argument);

  JointTransmissionsSettings twice;
  twice.simpleTransmissions.push_back({"H1", 1.0});
  twice.fourBarLinkages.push_back(twoJoint("H1", "K1", 1.0, 1.0, 1.0, 1.0));
  EXPECT_THROW(JointTransmissions(jointNames, twice), std::invalid_argument);

  JointTransmissionsSettings zero;
  zero.differentialTransmissions.push_back(twoJoint("H1", "K1", 1.0, 0.0, 1.0, 1.0));
  EXPECT_THROW(JointTransmissions(jointNames, zero), std::invalid_argument);

  JointTransmissionsSettings same;
  same.fourBarLinkages.push_back(twoJoint("H1", "H1", 1.0, 1.0, 1.0, 1.0));
  EXPECT_THROW(JointTransmissions(jointNames, same), std::invalid_argument);
}

TEST(JointTransmissions, actuatedJointNames)
{
  ocs2::PinocchioInterface interface = createPinocchioInterfaceFromUrdfFile(meldogWithBaseLinkUrdfFile, baseLink);
  const auto names = getActuatedJointNames(interface.getModel());
  ASSERT_EQ(names.size(), 12);
  EXPECT_NE(std::find(names.begin(), names.end(), "LFH_joint"), names.end());
  EXPECT_EQ(std::find(names.begin(), names.end(), "root_joint"), names.end());
  EXPECT_EQ(std::find(names.begin(), names.end(), "universe"), names.end());
}

TEST(JointTransmissions, loader)
{
  const std::string full = writeFile(
    "joint_transmissions\n{\n"
    "  simpleTransmissions\n  {\n    [0]\n    {\n      joint T1\n      reduction 6.0\n    }\n  }\n"
    "  differentialTransmissions\n  {\n  }\n"
    "  fourBarLinkages\n  {\n    [0]\n    {\n      firstJoint H1\n      secondJoint K1\n"
    "      firstJointReduction 1.5\n      secondJointReduction -2.0\n"
    "      firstActuatorReduction 3.0\n      secondActuatorReduction 0.5\n    }\n  }\n}\n");
  const auto settings = loadJointTransmissionsSettings(full, "joint_transmissions", false);
  ASSERT_EQ(settings.simpleTransmissions.size(), 1);
  EXPECT_EQ(settings.simpleTransmissions[0].joint, "T1");
  EXPECT_EQ(settings.simpleTransmissions[0].reduction, 6.0);
  EXPECT_TRUE(settings.differentialTransmissions.empty());
  ASSERT_EQ(settings.fourBarLinkages.size(), 1);
  EXPECT_EQ(settings.fourBarLinkages[0].firstJoint, "H1");
  EXPECT_EQ(settings.fourBarLinkages[0].secondJoint, "K1");
  EXPECT_EQ(settings.fourBarLinkages[0].secondJointReduction, -2.0);
  EXPECT_EQ(settings.fourBarLinkages[0].secondActuatorReduction, 0.5);

  // Field and every list are required
  EXPECT_THROW(loadJointTransmissionsSettings(writeFile("other\n{\n}\n"), "joint_transmissions", false),
    std::invalid_argument);
  EXPECT_THROW(loadJointTransmissionsSettings(writeFile(
    "joint_transmissions\n{\n  simpleTransmissions\n  {\n  }\n  fourBarLinkages\n  {\n  }\n}\n"),
    "joint_transmissions", false), std::invalid_argument);
  // Every value of a transmission is required
  EXPECT_THROW(loadJointTransmissionsSettings(writeFile(
    "joint_transmissions\n{\n  simpleTransmissions\n  {\n    [0]\n    {\n      joint T1\n    }\n  }\n"
    "  differentialTransmissions\n  {\n  }\n  fourBarLinkages\n  {\n  }\n}\n"),
    "joint_transmissions", false), std::invalid_argument);
  // Zero reduction
  EXPECT_THROW(loadJointTransmissionsSettings(writeFile(
    "joint_transmissions\n{\n  simpleTransmissions\n  {\n    [0]\n    {\n      joint T1\n      reduction 0.0\n"
    "    }\n  }\n  differentialTransmissions\n  {\n  }\n  fourBarLinkages\n  {\n  }\n}\n"),
    "joint_transmissions", false), std::invalid_argument);
}
