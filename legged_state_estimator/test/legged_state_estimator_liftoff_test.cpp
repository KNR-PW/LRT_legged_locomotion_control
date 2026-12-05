#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <string>

#include <legged_state_estimator/legged_state_estimator.hpp>

using namespace ocs2;
using namespace legged_state_estimator;

namespace
{
  const scalar_t IMU_PERIOD = 0.002;
  const scalar_t LEG_LENGTH = 0.3;

  // Two legs with vertical prismatic joints (positive joint position moves the foot up), point feet
  std::string writeUrdf()
  {
    const std::string path = (std::filesystem::temp_directory_path() / "legged_state_estimator_liftoff_test.urdf").string();
    std::ofstream file(path);
    const std::string inertial = "<inertial><mass value=\"1.0\"/><inertia ixx=\"0.1\" iyy=\"0.1\" izz=\"0.1\""
      " ixy=\"0\" ixz=\"0\" iyz=\"0\"/></inertial>";
    file << "<?xml version=\"1.0\"?><robot name=\"test\">"
         << "<link name=\"base_link\">" << inertial << "</link><link name=\"imu_link\"/>"
         << "<joint name=\"imu_joint\" type=\"fixed\"><parent link=\"base_link\"/><child link=\"imu_link\"/></joint>";
    for(const std::string leg: {"left", "right"})
    {
      file << "<link name=\"" << leg << "_leg\">" << inertial << "</link><link name=\"" << leg << "_foot\"/>"
           << "<joint name=\"" << leg << "_joint\" type=\"prismatic\"><parent link=\"base_link\"/><child link=\"" << leg << "_leg\"/>"
           << "<origin xyz=\"0 " << (leg == "left" ? 0.2 : -0.2) << " 0\"/><axis xyz=\"0 0 1\"/>"
           << "<limit lower=\"-0.2\" upper=\"0.2\" effort=\"1\" velocity=\"1\"/></joint>"
           << "<joint name=\"" << leg << "_foot_joint\" type=\"fixed\"><parent link=\"" << leg << "_leg\"/>"
           << "<child link=\"" << leg << "_foot\"/><origin xyz=\"0 0 " << -LEG_LENGTH << "\"/></joint>";
    }
    file << "</robot>";
    return path;
  }

  LeggedStateEstimatorSettings settings(scalar_t threshold, int samples, scalar_t noiseVelocity = 0.0)
  {
    LeggedStateEstimatorSettings settings;
    settings.world_frame = "world";
    settings.base_frame = "base_link";
    settings.imu_frame = "imu_link";
    settings.contact_frames = {"left_foot", "right_foot"};
    settings.contact_sphere_radiuses = {0.0, 0.0};
    settings.liftoff_velocity_threshold = threshold;
    settings.liftoff_samples = samples;
    settings.liftoff_noise_velocity = noiseVelocity;
    settings.contact_position_noise = 0.001;
    settings.contact_rotation_noise = 0.01;
    settings.sampling_time = IMU_PERIOD;
    settings.lpf_gyro_accel_cutoff_frequency = 200.0;
    settings.lpf_lin_accel_cutoff_frequency = 200.0;
    settings.lpf_dqJ_cutoff_frequency = 30.0;
    settings.lpf_ddqJ_cutoff_frequency = 30.0;
    settings.lpf_tauJ_cutoff_frequency = 30.0;
    settings.initial_gyroscope_bias_noise = 0.001;
    settings.initial_accelerometer_bias_noise = 0.1;
    // Kinematics is trusted much more than accelerometer, so estimate follows the contact model
    settings.inekf_noise_params.setGyroscopeNoise(0.01);
    settings.inekf_noise_params.setGyroscopeBiasNoise(0.0001);
    settings.inekf_noise_params.setAccelerometerNoise(1.0);
    settings.inekf_noise_params.setAccelerometerBiasNoise(0.001);
    settings.inekf_noise_params.setContactNoise(0.01);
    return settings;
  }

  struct Result
  {
    scalar_t heightError;       // at the end
    bool contactBeforeFlagOff;  // left foot, last correction before its contact flag is reset
    bool contactAtEnd;          // left foot after the next touchdown
  };

  /**
   * Base stands still. Left foot rises with riseVelocity from t = 0.3 s, its contact flag is reset 20 ms later
   * (late liftoff detection of contact sensors), it goes back down in swing and touches down again at t = 0.44 s.
   * Right foot is in contact all the time.
   */
  Result liftoff(scalar_t threshold, int samples, scalar_t riseVelocity, scalar_t noiseVelocity = 0.0)
  {
    LeggedStateEstimator estimator(writeUrdf(), settings(threshold, samples, noiseVelocity));
    const auto& jointNames = estimator.getRobotModel().getJointNames();
    const size_t left = std::find(jointNames.begin(), jointNames.end(), "left_joint") - jointNames.begin();

    const vector3_t basePosition(0.0, 0.0, LEG_LENGTH);
    estimator.init(basePosition, vector4_t(0.0, 0.0, 0.0, 1.0));

    const scalar_t riseStart = 0.3, flagOff = 0.32, swingEnd = 0.42, touchdown = 0.44, end = 0.5;
    const scalar_t peak = riseVelocity * (flagOff - riseStart) + 0.02;
    const auto jointPosition = [&](scalar_t t) -> scalar_t
    {
      if(t < riseStart) return 0.0;
      if(t < flagOff) return riseVelocity * (t - riseStart);
      if(t < swingEnd) return riseVelocity * (flagOff - riseStart) + (peak - riseVelocity * (flagOff - riseStart))
        * std::sin(M_PI * (t - flagOff) / (swingEnd - flagOff));
      return 0.0;
    };

    Result result{0.0, false, false};
    const size_t samplesNum = static_cast<size_t>(std::round(end / IMU_PERIOD));
    bool leftFlag = true;
    for(size_t k = 0; k <= samplesNum; ++k)
    {
      const scalar_t t = k * IMU_PERIOD;
      estimator.updateImu(vector3_t::Zero(), vector3_t(0.0, 0.0, PLUS_GRAVITY_VALUE), t);

      const bool newLeftFlag = t < flagOff - 1e-9 || t >= touchdown - 1e-9;
      if(k == 0 || newLeftFlag != leftFlag)
      {
        leftFlag = newLeftFlag;
        estimator.updateContacts({{0, leftFlag}, {1, true}}, t);
      }

      vector_t q = vector_t::Zero(2), dq = vector_t::Zero(2);
      q[left] = jointPosition(t);
      dq[left] = (jointPosition(t + 1e-6) - jointPosition(t - 1e-6)) / 2e-6;
      estimator.correct(q, dq, vector_t::Zero(2), t);

      if(std::abs(t - (flagOff - IMU_PERIOD)) < 1e-9)
      {
        result.contactBeforeFlagOff = estimator.getContactStates().at(0);
      }
    }

    result.heightError = estimator.getBasePositionEstimate().z() - basePosition.z();
    result.contactAtEnd = estimator.getContactStates().at(0);
    return result;
  }
} // namespace

TEST(LeggedStateEstimatorLiftoffTest, liftoffBeforeContactFlagMovesBaseDown)
{
  // Without anticipation the rising foot (2 mm while its flag is still set) moves the base estimate down
  const Result disabled = liftoff(0.0, 1, 0.1);
  EXPECT_LT(disabled.heightError, -0.5e-3);
  EXPECT_TRUE(disabled.contactBeforeFlagOff);
  EXPECT_TRUE(disabled.contactAtEnd);
}

TEST(LeggedStateEstimatorLiftoffTest, anticipatedLiftoff)
{
  const Result disabled = liftoff(0.0, 1, 0.1);
  const Result anticipated = liftoff(0.05, 2, 0.1);

  // Contact ends after two corrections above the threshold, before the contact flag is reset
  EXPECT_FALSE(anticipated.contactBeforeFlagOff);
  EXPECT_LT(std::abs(anticipated.heightError), 0.25 * std::abs(disabled.heightError))
    << "anticipated " << anticipated.heightError << ", disabled " << disabled.heightError;

  // Detection is reset with the contact flag, foot is in contact again after the next touchdown
  EXPECT_TRUE(anticipated.contactAtEnd);
}

TEST(LeggedStateEstimatorLiftoffTest, slowMotionKeepsContact)
{
  // Motion slower than the threshold (e.g. foot motion in stance) does not end the contact
  const Result slow = liftoff(0.05, 2, 0.02);
  EXPECT_TRUE(slow.contactBeforeFlagOff);
  EXPECT_TRUE(slow.contactAtEnd);
}

TEST(LeggedStateEstimatorLiftoffTest, softAnticipatedLiftoff)
{
  // Without the threshold, the rising foot is only trusted less: contact is kept until its flag is reset
  const Result disabled = liftoff(0.0, 1, 0.1);
  const Result soft = liftoff(0.0, 1, 0.1, 0.0075);
  EXPECT_TRUE(soft.contactBeforeFlagOff);
  EXPECT_LT(std::abs(soft.heightError), 0.5 * std::abs(disabled.heightError))
    << "soft " << soft.heightError << ", disabled " << disabled.heightError;
  EXPECT_TRUE(soft.contactAtEnd);

  // Both together are not worse than the threshold alone
  const Result threshold = liftoff(0.05, 2, 0.1);
  const Result both = liftoff(0.05, 2, 0.1, 0.0075);
  EXPECT_LE(std::abs(both.heightError), std::abs(threshold.heightError) + 1e-5);
}

TEST(LeggedStateEstimatorLiftoffTest, wrongSettings)
{
  const std::string urdf = writeUrdf();
  EXPECT_THROW(LeggedStateEstimator(urdf, settings(-0.1, 1)), std::invalid_argument);
  EXPECT_THROW(LeggedStateEstimator(urdf, settings(std::numeric_limits<scalar_t>::quiet_NaN(), 1)), std::invalid_argument);
  EXPECT_THROW(LeggedStateEstimator(urdf, settings(0.05, 0)), std::invalid_argument);
  EXPECT_THROW(LeggedStateEstimator(urdf, settings(0.05, 1, -0.01)), std::invalid_argument);
  EXPECT_THROW(LeggedStateEstimator(urdf, settings(0.05, 1, std::numeric_limits<scalar_t>::infinity())),
    std::invalid_argument);
}

TEST(LeggedStateEstimatorLiftoffTest, loader)
{
  const auto load = [](const std::string& liftoff)
  {
    const std::string path = (std::filesystem::temp_directory_path() / "legged_state_estimator_liftoff_test.info").string();
    std::ofstream file(path);
    file << "legged_state_estimator\n{\n  contactFrames\n  {\n    [0] left_foot\n    [1] right_foot\n  }\n"
         << "  contactSphereRadiuses\n  {\n    [0] 0.0\n    [1] 0.0\n  }\n" << liftoff << "}\n";
    file.close();
    return loadLeggedStateEstimatorSettings(path, "legged_state_estimator", false);
  };

  const auto loaded = load("  liftoffVelocityThreshold 0.08\n  liftoffSamples 2\n  liftoffNoiseVelocity 0.0075\n");
  EXPECT_DOUBLE_EQ(loaded.liftoff_velocity_threshold, 0.08);
  EXPECT_EQ(loaded.liftoff_samples, 2);
  EXPECT_DOUBLE_EQ(loaded.liftoff_noise_velocity, 0.0075);

  // All parameters are required
  EXPECT_THROW(load(""), std::invalid_argument);
  EXPECT_THROW(load("  liftoffSamples 2\n  liftoffNoiseVelocity 0.0075\n"), std::invalid_argument);
  EXPECT_THROW(load("  liftoffVelocityThreshold 0.08\n  liftoffNoiseVelocity 0.0075\n"), std::invalid_argument);
  EXPECT_THROW(load("  liftoffVelocityThreshold 0.08\n  liftoffSamples 2\n"), std::invalid_argument);
}
