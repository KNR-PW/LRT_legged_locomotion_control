#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <map>
#include <string>
#include <vector>

#include <legged_state_estimator/contact_estimator.hpp>
#include <legged_state_estimator/legged_state_estimator.hpp>
#include <legged_state_estimator/robot_model.hpp>

using namespace ocs2;
using namespace legged_state_estimator;

namespace
{
  // Floating base with two 3 DoF legs (hip roll, hip pitch, knee), a second contact frame on the foot of
  // the first leg (toe) and a tail with one joint (tip). Order of joints in the model comes from the URDF
  // parser (joints of leg "first" are not the first ones), tests do not depend on it
  std::string writeUrdf()
  {
    const std::string path = (std::filesystem::temp_directory_path()
      / "legged_state_estimator_contact_estimator_test.urdf").string();
    std::ofstream file(path);
    const std::string inertial = "<inertial><mass value=\"0.5\"/><inertia ixx=\"0.01\" iyy=\"0.01\" izz=\"0.01\""
      " ixy=\"0\" ixz=\"0\" iyz=\"0\"/></inertial>";
    const auto revolute = [&](const std::string& name, const std::string& parent, const std::string& child,
      const std::string& origin, const std::string& axis)
    {
      file << "<link name=\"" << child << "\">" << inertial << "</link>"
           << "<joint name=\"" << name << "\" type=\"revolute\"><parent link=\"" << parent << "\"/>"
           << "<child link=\"" << child << "\"/><origin xyz=\"" << origin << "\"/><axis xyz=\"" << axis << "\"/>"
           << "<limit lower=\"-3\" upper=\"3\" effort=\"10\" velocity=\"10\"/></joint>";
    };
    const auto fixed = [&](const std::string& parent, const std::string& child, const std::string& origin)
    {
      file << "<link name=\"" << child << "\"/>"
           << "<joint name=\"" << child << "_joint\" type=\"fixed\"><parent link=\"" << parent << "\"/>"
           << "<child link=\"" << child << "\"/><origin xyz=\"" << origin << "\"/></joint>";
    };

    file << "<?xml version=\"1.0\"?><robot name=\"test\">"
         << "<link name=\"base_link\">" << inertial << "</link>";
    fixed("base_link", "imu_link", "0 0 0");
    for(const std::string leg: {"first", "second"})
    {
      const std::string hipOffset = (leg == "first") ? "0.2 0.1 0" : "-0.2 -0.1 0";
      revolute(leg + "_hip_roll", "base_link", leg + "_hip", hipOffset, "1 0 0");
      revolute(leg + "_hip_pitch", leg + "_hip", leg + "_upper", "0 0 0", "0 1 0");
      revolute(leg + "_knee", leg + "_upper", leg + "_lower", "0 0 -0.2", "0 1 0");
      fixed(leg + "_lower", leg + "_foot", "0 0 -0.2");
    }
    fixed("first_lower", "first_toe", "0.03 0 -0.2");
    revolute("tail_joint", "base_link", "tail", "-0.3 0 0", "0 1 0");
    fixed("tail", "tail_tip", "-0.1 0 0");
    file << "</robot>";
    return path;
  }

  ContactEstimatorSettings settings(size_t contactNumber)
  {
    ContactEstimatorSettings settings;
    settings.beta0.assign(contactNumber, -10.0);
    settings.beta1.assign(contactNumber, 0.7);
    settings.contact_force_covariance_alpha = 0.1;
    settings.contact_probability_threshold = 0.5;
    return settings;
  }
} // namespace

// Forces are estimated from the joints of the leg of each contact, for any order of contact frames
TEST(ContactEstimatorTest, contactForcesInAnyContactFrameOrder)
{
  const std::string urdf = writeUrdf();

  // Joint positions by name (joint vector order comes from the model), not singular legs
  const std::map<std::string, scalar_t> jointPositions{
    {"first_hip_roll", 0.1}, {"first_hip_pitch", -0.6}, {"first_knee", 1.2},
    {"second_hip_roll", -0.2}, {"second_hip_pitch", -0.4}, {"second_knee", 0.9}, {"tail_joint", 0.3}};

  // Stance force on the first leg (contact), small force on the second one (no contact)
  const std::map<std::string, vector3_t> trueForces{
    {"first_foot", vector3_t(5.0, -3.0, 60.0)}, {"second_foot", vector3_t(-1.0, 2.0, 4.0)}};

  for(const std::vector<std::string>& contactFrames: {std::vector<std::string>{"first_foot", "second_foot"},
    std::vector<std::string>{"second_foot", "first_foot"}})
  {
    RobotModel model(urdf, "base_link", "imu_link", contactFrames);
    const std::vector<std::string> jointNames = model.getJointNames();
    ASSERT_EQ(static_cast<int>(jointNames.size()), model.nJ());

    vector_t qJ(model.nJ());
    for(int j = 0; j < model.nJ(); ++j)
    {
      qJ(j) = jointPositions.at(jointNames[j]);
    }
    const vector_t dqJ = vector_t::Zero(model.nJ());
    const vector4_t baseQuaternion(0.0, 0.0, 0.0, 1.0);
    model.updateKinematics(vector3_t::Zero(), baseQuaternion, qJ);
    model.updateLegDynamics(qJ, dqJ, baseQuaternion);

    // Measured torques: inverse dynamics minus torques of contact forces (J^T f)
    vector_t tauJ = model.getJointInverseDynamics();
    for(int i = 0; i < model.numContacts(); ++i)
    {
      tauJ -= model.getJointContactJacobian(i).transpose() * trueForces.at(contactFrames[i]);
    }

    ContactEstimator estimator(model, settings(contactFrames.size()));
    estimator.update(model, tauJ);

    const std::string order = contactFrames[0] + ", " + contactFrames[1];
    for(size_t i = 0; i < contactFrames.size(); ++i)
    {
      const vector3_t& trueForce = trueForces.at(contactFrames[i]);
      EXPECT_LT((estimator.getContactForceEstimate()[i] - trueForce).norm(), 1e-9)
        << "contact " << contactFrames[i] << ", order " << order;
      EXPECT_NEAR(estimator.getNormalContactForceEstimate()[i], trueForce.z(), 1e-9)
        << "contact " << contactFrames[i] << ", order " << order;
      EXPECT_EQ(estimator.getContactState()[i].first, static_cast<int>(i));
      EXPECT_EQ(estimator.getContactState()[i].second, contactFrames[i] == "first_foot")
        << "contact " << contactFrames[i] << ", order " << order;
    }
  }
}

TEST(ContactEstimatorTest, wrongRobotModel)
{
  const std::string urdf = writeUrdf();

  // Contact moved by one joint (not a 3 DoF leg)
  EXPECT_THROW(ContactEstimator(RobotModel(urdf, "base_link", "imu_link", {"first_foot", "tail_tip"}), settings(2)),
    std::invalid_argument);

  // Two contacts on one leg, their forces cannot be separated
  EXPECT_THROW(ContactEstimator(RobotModel(urdf, "base_link", "imu_link", {"first_foot", "first_toe"}), settings(2)),
    std::invalid_argument);
  EXPECT_THROW(ContactEstimator(RobotModel(urdf, "base_link", "imu_link", {"first_toe", "second_foot", "first_foot"}),
    settings(3)), std::invalid_argument);

  EXPECT_NO_THROW(ContactEstimator(RobotModel(urdf, "base_link", "imu_link", {"second_foot", "first_foot"}), settings(2)));
}

// State estimator with contact estimator accepts contact frames in an order different than legs in the URDF
TEST(ContactEstimatorTest, stateEstimatorWithContactFramesNotInUrdfOrder)
{
  LeggedStateEstimatorSettings estimatorSettings;
  estimatorSettings.world_frame = "world";
  estimatorSettings.base_frame = "base_link";
  estimatorSettings.imu_frame = "imu_link";
  estimatorSettings.contact_frames = {"second_foot", "first_foot"};
  estimatorSettings.contact_sphere_radiuses = {0.0, 0.0};
  estimatorSettings.use_contact_estimator = true;
  estimatorSettings.contact_estimator_settings = settings(2);
  estimatorSettings.contact_position_noise = 0.01;
  estimatorSettings.contact_rotation_noise = 0.01;
  estimatorSettings.sampling_time = 0.002;
  estimatorSettings.lpf_gyro_accel_cutoff_frequency = 200.0;
  estimatorSettings.lpf_lin_accel_cutoff_frequency = 200.0;
  estimatorSettings.lpf_dqJ_cutoff_frequency = 30.0;
  estimatorSettings.lpf_ddqJ_cutoff_frequency = 30.0;
  estimatorSettings.lpf_tauJ_cutoff_frequency = 30.0;

  EXPECT_NO_THROW(LeggedStateEstimator(writeUrdf(), estimatorSettings));
}
