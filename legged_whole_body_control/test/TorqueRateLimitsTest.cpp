#include <pinocchio/fwd.hpp>  // forward declarations must be included first.

#include <gtest/gtest.h>

#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <limits>
#include <string>
#include <utility>
#include <vector>

#include <legged_whole_body_control/WbcBase.hpp>
#include <legged_whole_body_control/WeightedWbc.hpp>

#include <floating_base_model/AccessHelperFunctions.hpp>

#include "LegTestModel.hpp"

using namespace ocs2;
using namespace legged_whole_body_control;
using namespace floating_base_model;
using namespace legged_whole_body_control::test;

namespace
{
  // Required block of the WBC base settings in config files written by the tests
  const std::string contactSearchSettings =
    "  contactSearchSettings\n  {\n    velocity 0.15\n    maximumDepth 0.05\n    freeContactForces true\n  }\n";

  WbcBase::Settings createSettings(bool useTorqueRateLimits, scalar_t maximumTorqueRate,
    scalar_t relaxedMaximumTorqueRate = -1.0)
  {
    WbcBase::Settings settings;
    settings.worldLinkName = "world";
    settings.baseLinkName = "trunk_link";
    settings.endEffectorThreeDofNames = {footName};
    settings.contactSphereRadiuses = {0.0};
    settings.desiredFrequency = 500.0;

    // Foot in contact, base and contact forces are tracked, joint accelerations come from the contact
    settings.useDynamicsTask = true;
    settings.useBaseTrackingTask = true;
    settings.useEndEffectorsTrackingTask = false;
    settings.useContactForceTrackingTask = true;
    settings.useTorqueLimitsTask = false;
    settings.useKinematicContactTask = true;
    settings.useFrictionConeTask = false;
    settings.useTorqueRegularizationTask = true;
    settings.useTorqueRateLimitsTask = useTorqueRateLimits;
    settings.torqueRateLimitsSettings.maximumTorqueRate = maximumTorqueRate;
    // Default: twice the maximum torque rate
    settings.torqueRateLimitsSettings.relaxedMaximumTorqueRate =
      relaxedMaximumTorqueRate < 0.0 ? 2.0 * maximumTorqueRate : relaxedMaximumTorqueRate;

    auto& base = settings.baseSettings;
    base.linearFeedForwardGain = base.angularFeedForwardGain = vector3_t::Ones();
    base.linearProportionalGain = base.angularProportionalGain = vector3_t::Constant(100.0);
    base.linearDerivativeGain = base.angularDerivativeGain = vector3_t::Constant(20.0);
    return settings;
  }

  class WbcBaseAccess: public WbcBase
  {
    public:
      using WbcBase::WbcBase;
      using WbcBase::formulateTorqueRateLimitsTask;
      using WbcBase::formulateTorqueLimitsTask;

      void setSolution(scalar_t time, const vector_t& jointTorques)
      {
        currentResult_.tail(info_.actuatedDofNum) = jointTorques;
        solutionTime_ = time;
        solutionAvailable_ = true;
      }
  };

  class WeightedWbcAccess: public WeightedWbc
  {
    public:
      using WeightedWbc::WeightedWbc;

      // Previous solution with given joint torques (e.g. computed for another contact state)
      void setSolution(scalar_t time, const vector_t& jointTorques)
      {
        currentResult_.tail(info_.actuatedDofNum) = jointTorques;
        solutionTime_ = time;
        solutionAvailable_ = true;
      }
  };

  class TorqueRateLimitsTest: public ::testing::Test
  {
    protected:
      TorqueRateLimitsTest(): model_(createLegModel()), interface_(model_), info_(createModelInfo(model_))
      {
        // Standing leg (foot below the base), base at rest
        state_ = vector_t::Zero(info_.stateDim);
        access_helper_functions::getBasePosition(state_, info_) = vector3_t(0.0, 0.0, 0.4);
        access_helper_functions::getJointPositions(state_, info_) = vector3_t(0.0, -0.6, 1.2);
      }

      /** Runs WBC for the force sequence (one solution per 2 ms), returns joint torques of every solution */
      std::vector<vector_t> run(WbcBase& wbc, const std::vector<scalar_t>& normalForces) const
      {
        std::vector<vector_t> torques;
        contact_flags_t contactFlags;
        contactFlags[0] = true;
        for(size_t k = 0; k < normalForces.size(); ++k)
        {
          const scalar_t time = 0.002 * k;
          vector_t input = vector_t::Zero(info_.inputDim);
          access_helper_functions::getContactForces(input, 0, info_) = vector3_t(0.0, 0.0, normalForces[k]);
          wbc.updateMeasured(time, state_, input);
          wbc.updateDesired(time, state_, input);
          wbc.updateContactFlags(time, contactFlags);
          wbc.updateTerrainNormals(time, {vector3_t::UnitZ()});
          EXPECT_TRUE(wbc.calculate(time)) << "time " << time;
          torques.push_back(wbc.getJointTorque());
        }
        return torques;
      }

      pinocchio::Model model_;
      PinocchioInterface interface_;
      FloatingBaseModelInfo info_;
      vector_t state_;
  };
} // namespace

TEST_F(TorqueRateLimitsTest, formulation)
{
  // 5000 Nm/s at 500 Hz: 10 Nm per solution
  WbcBaseAccess wbc(interface_, info_, createSettings(true, 5000.0));

  // No limits before the first solution
  EXPECT_EQ(wbc.formulateTorqueRateLimitsTask(0.0).d_.rows(), 0);

  const vector3_t previousTorques(1.0, -2.0, 3.0);
  wbc.setSolution(1.0, previousTorques);

  const auto satisfied = [&](const Task& task, const vector3_t& torques)
  {
    vector_t x = vector_t::Zero(task.d_.cols());
    x.tail(3) = torques;
    return ((task.d_ * x - task.f_).array() <= 1e-9).all();
  };

  // One WBC period later and with the same observation time (no new measurements): change of one period.
  // Three periods later (two unsolved problems, previous command kept): change of three periods
  using TimeAndChange = std::pair<scalar_t, scalar_t>;
  for(const auto& [time, maximumChange]: std::vector<TimeAndChange>{{1.002, 10.0}, {1.0, 10.0}, {1.006, 30.0}})
  {
    const Task task = wbc.formulateTorqueRateLimitsTask(time);
    ASSERT_EQ(task.d_.rows(), 6) << "time " << time;
    ASSERT_EQ(task.d_.cols(), static_cast<Eigen::Index>(info_.generalizedCoordinatesNum + 3 + info_.actuatedDofNum));
    EXPECT_EQ(task.a_.rows(), 0);
    const scalar_t inside = maximumChange - 0.1;
    const scalar_t outside = maximumChange + 0.1;
    EXPECT_TRUE(satisfied(task, previousTorques));
    EXPECT_TRUE(satisfied(task, previousTorques + vector3_t(inside, -inside, inside))) << "time " << time;
    EXPECT_FALSE(satisfied(task, previousTorques + vector3_t(outside, 0.0, 0.0))) << "time " << time;
    EXPECT_FALSE(satisfied(task, previousTorques - vector3_t(0.0, 0.0, outside))) << "time " << time;
  }

  // Outdated solution (more than 10 periods, e.g. after reactivation) or time going back: no limits
  EXPECT_EQ(wbc.formulateTorqueRateLimitsTask(1.03).d_.rows(), 0);
  EXPECT_EQ(wbc.formulateTorqueRateLimitsTask(0.99).d_.rows(), 0);
}

TEST_F(TorqueRateLimitsTest, torqueStepIsLimited)
{
  // Desired contact force steps from 40 N to 120 N
  std::vector<scalar_t> forces(5, 40.0);
  forces.resize(55, 120.0);

  const scalar_t rate = 2500.0;  // 5 Nm per 2 ms
  WeightedWbc::Weights weights;
  WeightedWbc unlimited(interface_, info_, createSettings(false, 0.0), weights);
  WeightedWbc limited(interface_, info_, createSettings(true, rate), weights);
  const auto unlimitedTorques = run(unlimited, forces);
  const auto limitedTorques = run(limited, forces);

  // Step without the limit is larger than the limit
  const scalar_t unlimitedStep = (unlimitedTorques[5] - unlimitedTorques[4]).cwiseAbs().maxCoeff();
  EXPECT_GT(unlimitedStep, 2.0 * rate * 0.002);

  // Constraints are satisfied up to the feasibility tolerance of the QP solver
  const scalar_t solverTolerance = 1e-4;
  for(size_t k = 1; k < limitedTorques.size(); ++k)
  {
    const scalar_t step = (limitedTorques[k] - limitedTorques[k - 1]).cwiseAbs().maxCoeff();
    EXPECT_LE(step, rate * 0.002 + solverTolerance) << "solution " << k << ": step " << step;
  }

  // Same torques before the step and after the transition
  EXPECT_LT((limitedTorques[4] - unlimitedTorques[4]).norm(), 1e-6);
  EXPECT_LT((limitedTorques.back() - unlimitedTorques.back()).norm(), 1e-6);
}

TEST_F(TorqueRateLimitsTest, allowedChangeGrowsAfterUnsolvedProblems)
{
  // Desired contact force steps from 40 N to 120 N, the step needs about 10.5 Nm (see torqueStepIsLimited)
  const scalar_t rate = 2500.0;  // 5 Nm per 2 ms
  WeightedWbc::Weights weights;
  WeightedWbc unlimited(interface_, info_, createSettings(false, 0.0), weights);
  WeightedWbc limited(interface_, info_, createSettings(true, rate), weights);

  contact_flags_t contactFlags;
  contactFlags[0] = true;
  vector_t notFiniteState = state_;
  notFiniteState(0) = std::numeric_limits<scalar_t>::quiet_NaN();

  const auto solve = [&](WeightedWbc& wbc, scalar_t time, const vector_t& measuredState, scalar_t normalForce)
  {
    vector_t input = vector_t::Zero(info_.inputDim);
    access_helper_functions::getContactForces(input, 0, info_) = vector3_t(0.0, 0.0, normalForce);
    wbc.updateMeasured(time, measuredState, input);
    wbc.updateDesired(time, state_, input);
    wbc.updateContactFlags(time, contactFlags);
    wbc.updateTerrainNormals(time, {vector3_t::UnitZ()});
    return wbc.calculate(time);
  };

  for(size_t k = 0; k < 5; ++k)
  {
    ASSERT_TRUE(solve(limited, 0.002 * k, state_, 40.0));
    ASSERT_TRUE(solve(unlimited, 0.002 * k, state_, 40.0));
  }
  const vector_t torquesBefore = limited.getJointTorque();

  // Two unsolved problems (previous command kept), then the step: change of three periods (15 Nm) is allowed
  ASSERT_FALSE(solve(limited, 0.010, notFiniteState, 120.0));
  ASSERT_FALSE(solve(limited, 0.012, notFiniteState, 120.0));
  ASSERT_TRUE(solve(limited, 0.014, state_, 120.0));
  ASSERT_TRUE(solve(unlimited, 0.014, state_, 120.0));

  // Step is bigger than the change of one period and the same as without the limit
  const scalar_t step = (limited.getJointTorque() - torquesBefore).cwiseAbs().maxCoeff();
  EXPECT_GT(step, rate * 0.002 + 1e-3);
  EXPECT_LE(step, 3.0 * rate * 0.002 + 1e-4);
  EXPECT_LT((limited.getJointTorque() - unlimited.getJointTorque()).norm(), 1e-6);
}

TEST_F(TorqueRateLimitsTest, solvedWithoutLimitsWhenInfeasible)
{
  // Friction cone: joint torques determine the contact force, torques far from the needed ones give
  // a tangential force outside the cone
  // Relaxed rate equal to the maximum rate: second try fails too, problem is solved without limits
  auto settings = createSettings(true, 2500.0, 2500.0);  // 5 Nm per 2 ms
  settings.useFrictionConeTask = true;
  auto unlimitedSettings = settings;
  unlimitedSettings.useTorqueRateLimitsTask = false;

  WeightedWbc::Weights weights;
  WeightedWbcAccess limited(interface_, info_, settings, weights);
  WeightedWbc unlimited(interface_, info_, unlimitedSettings, weights);

  contact_flags_t contactFlags;
  contactFlags[0] = true;
  const auto solve = [&](WbcBase& wbc, scalar_t time)
  {
    vector_t input = vector_t::Zero(info_.inputDim);
    access_helper_functions::getContactForces(input, 0, info_) = vector3_t(0.0, 0.0, 40.0);
    wbc.updateMeasured(time, state_, input);
    wbc.updateDesired(time, state_, input);
    wbc.updateContactFlags(time, contactFlags);
    wbc.updateTerrainNormals(time, {vector3_t::UnitZ()});
    return wbc.calculate(time);
  };

  // Torques within the limit: problem with limits is solved
  ASSERT_TRUE(solve(limited, 0.0));
  ASSERT_TRUE(solve(limited, 0.002));
  EXPECT_TRUE(limited.getTorqueRateLimitsRelaxationReason().empty());
  ASSERT_TRUE(solve(unlimited, 0.002));
  const vector_t neededTorques = unlimited.getJointTorque();

  // Previous command with a big hip roll torque: needed torques are outside of the allowed change
  vector_t previousTorques = neededTorques;
  previousTorques(0) += 30.0;
  limited.setSolution(0.002, previousTorques);

  // Solved without torque rate limits (same result as without them), reason of the relaxation is given
  ASSERT_TRUE(solve(limited, 0.004)) << limited.getFailureReason();
  EXPECT_EQ(limited.getTorqueRateLimitsRelaxationReason().rfind("solved without torque rate limits", 0), 0u)
    << limited.getTorqueRateLimitsRelaxationReason();
  EXPECT_TRUE(limited.getFailureReason().empty());
  ASSERT_TRUE(solve(unlimited, 0.004));
  EXPECT_LT((limited.getJointTorque() - unlimited.getJointTorque()).norm(), 1e-6);
  EXPECT_GT((limited.getJointTorque() - previousTorques).cwiseAbs().maxCoeff(), 2.0 * 2500.0 * 0.002);

  // Next problem is within the limits again
  ASSERT_TRUE(solve(limited, 0.006));
  EXPECT_TRUE(limited.getTorqueRateLimitsRelaxationReason().empty());
}

TEST_F(TorqueRateLimitsTest, relaxedRateBeforeDroppingLimits)
{
  // As solvedWithoutLimitsWhenInfeasible, relaxed rate twice bigger (10 Nm per solution)
  const scalar_t rate = 2500.0;
  auto settings = createSettings(true, rate, 2.0 * rate);
  settings.useFrictionConeTask = true;
  auto unlimitedSettings = settings;
  unlimitedSettings.useTorqueRateLimitsTask = false;

  WeightedWbc::Weights weights;
  WeightedWbcAccess limited(interface_, info_, settings, weights);
  WeightedWbc unlimited(interface_, info_, unlimitedSettings, weights);

  contact_flags_t contactFlags;
  contactFlags[0] = true;
  const auto solve = [&](WbcBase& wbc, scalar_t time)
  {
    vector_t input = vector_t::Zero(info_.inputDim);
    access_helper_functions::getContactForces(input, 0, info_) = vector3_t(0.0, 0.0, 40.0);
    wbc.updateMeasured(time, state_, input);
    wbc.updateDesired(time, state_, input);
    wbc.updateContactFlags(time, contactFlags);
    wbc.updateTerrainNormals(time, {vector3_t::UnitZ()});
    return wbc.calculate(time);
  };

  ASSERT_TRUE(solve(limited, 0.0));
  ASSERT_TRUE(solve(unlimited, 0.002));
  vector_t previousTorques = unlimited.getJointTorque();
  previousTorques(0) += 30.0;
  limited.setSolution(0.002, previousTorques);

  // Not solved with 5 Nm per solution, solved with 10 Nm: limits are not dropped, the jump stays limited
  // (without limits the hip roll torque would change by about 30 Nm)
  ASSERT_TRUE(solve(limited, 0.004)) << limited.getFailureReason();
  const std::string& reason = limited.getTorqueRateLimitsRelaxationReason();
  EXPECT_EQ(reason.rfind("solved with relaxed maximum torque rate", 0), 0u) << reason;
  EXPECT_LE((limited.getJointTorque() - previousTorques).cwiseAbs().maxCoeff(), 2.0 * rate * 0.002 + 1e-4);
  ASSERT_TRUE(solve(unlimited, 0.004));
  EXPECT_GT((unlimited.getJointTorque() - previousTorques).cwiseAbs().maxCoeff(), 2.0 * rate * 0.002 + 1.0);
}

TEST_F(TorqueRateLimitsTest, failureReason)
{
  WeightedWbc wbc(interface_, info_, createSettings(true, 5000.0), WeightedWbc::Weights());
  contact_flags_t contactFlags;
  contactFlags[0] = true;
  vector_t input = vector_t::Zero(info_.inputDim);

  // Not finite measured state: problem is not solved and the reason is given
  vector_t state = state_;
  state(0) = std::numeric_limits<scalar_t>::quiet_NaN();
  wbc.updateMeasured(0.0, state, input);
  wbc.updateDesired(0.0, state_, input);
  wbc.updateContactFlags(0.0, contactFlags);
  wbc.updateTerrainNormals(0.0, {vector3_t::UnitZ()});
  EXPECT_FALSE(wbc.calculate(0.0));
  EXPECT_EQ(wbc.getFailureReason(), "QP data is not finite");

  // Reason is cleared after a solved problem
  wbc.updateMeasured(0.002, state_, input);
  EXPECT_TRUE(wbc.calculate(0.002));
  EXPECT_TRUE(wbc.getFailureReason().empty());
}

TEST_F(TorqueRateLimitsTest, wrongSettings)
{
  EXPECT_THROW(WbcBaseAccess(interface_, info_, createSettings(true, 0.0)), std::invalid_argument);
  EXPECT_THROW(WbcBaseAccess(interface_, info_, createSettings(true, -1.0)), std::invalid_argument);
  EXPECT_THROW(WbcBaseAccess(interface_, info_, createSettings(true, std::numeric_limits<scalar_t>::quiet_NaN())),
    std::invalid_argument);
  EXPECT_THROW(WbcBaseAccess(interface_, info_, createSettings(true, 5000.0, 4000.0)), std::invalid_argument);
  EXPECT_THROW(WbcBaseAccess(interface_, info_, createSettings(true, 5000.0, std::numeric_limits<scalar_t>::infinity())),
    std::invalid_argument);
  EXPECT_NO_THROW(WbcBaseAccess(interface_, info_, createSettings(true, 5000.0, 5000.0)));
  EXPECT_NO_THROW(WbcBaseAccess(interface_, info_, createSettings(false, 0.0)));
}

TEST(TorqueRateLimitsSettingsTest, loader)
{
  const auto load = [](const std::string& rateLimits)
  {
    const std::string path = (std::filesystem::temp_directory_path() / "wbc_torque_rate_limits_test.info").string();
    std::ofstream file(path);
    file << "wbc_base_settings\n{\n  worldLinkName world\n  baseLinkName trunk_link\n"
         << "  endEffectorThreeDofNames\n  {\n    [0] foot_link\n  }\n  endEffectorSixDofNames\n  {\n  }\n"
         << "  contactSphereRadiuses\n  {\n    [0] 0.0\n  }\n"
         << "  useBaseTrackingTask false\n  useEndEffectorsTrackingTask false\n  useFrictionConeTask false\n"
         << "  useTorqueLimitsTask false\n"
         << "  desiredFrequency 500.0\n" << contactSearchSettings << rateLimits << "}\n"
         << "joint_transmissions\n{\n  simpleTransmissions\n  {\n  }\n  differentialTransmissions\n  {\n  }\n"
         << "  fourBarLinkages\n  {\n  }\n}\n";
    file.close();
    return loadWbcBaseSettings(path, "wbc_base_settings", false);
  };

  const auto loaded = load("  useTorqueRateLimitsTask true\n  torqueRateLimitsSettings\n  {\n    maximumTorqueRate 5000.0\n"
    "    relaxedMaximumTorqueRate 10000.0\n  }\n");
  EXPECT_TRUE(loaded.useTorqueRateLimitsTask);
  EXPECT_DOUBLE_EQ(loaded.torqueRateLimitsSettings.maximumTorqueRate, 5000.0);
  EXPECT_DOUBLE_EQ(loaded.torqueRateLimitsSettings.relaxedMaximumTorqueRate, 10000.0);

  // Relaxed rate is required when the task is used and not smaller than the maximum rate
  EXPECT_THROW(load("  useTorqueRateLimitsTask true\n  torqueRateLimitsSettings\n  {\n    maximumTorqueRate 5000.0\n  }\n"),
    std::invalid_argument);
  EXPECT_THROW(load("  useTorqueRateLimitsTask true\n  torqueRateLimitsSettings\n  {\n    maximumTorqueRate 5000.0\n"
    "    relaxedMaximumTorqueRate 4000.0\n  }\n"), std::invalid_argument);

  // Disabled by default, rate is required only when the task is used
  EXPECT_FALSE(load("").useTorqueRateLimitsTask);
  EXPECT_THROW(load("  useTorqueRateLimitsTask true\n"), std::invalid_argument);
  EXPECT_THROW(load("  useTorqueRateLimitsTask true\n  torqueRateLimitsSettings\n  {\n    maximumTorqueRate -1.0\n  }\n"),
    std::invalid_argument);
}

TEST_F(TorqueRateLimitsTest, torqueLimitScale)
{
  auto settings = createSettings(false, 0.0);
  settings.useTorqueLimitsTask = true;
  const WbcBaseAccess fullLimits(interface_, info_, settings);
  settings.torqueLimitsSettings.torqueLimitScale = 0.8;
  const WbcBaseAccess scaledLimits(interface_, info_, settings);

  // Bounds of the torque limits task are scaled
  const Task full = fullLimits.formulateTorqueLimitsTask();
  const Task scaled = scaledLimits.formulateTorqueLimitsTask();
  ASSERT_EQ(full.f_.size(), scaled.f_.size());
  EXPECT_GT(full.f_.cwiseAbs().minCoeff(), 0.0);
  EXPECT_LT((scaled.f_ - 0.8 * full.f_).norm(), 1e-12);
  EXPECT_LT((scaled.d_ - full.d_).norm(), 1e-12);

  for(const scalar_t wrongScale: {0.0, -0.5, 1.2, std::numeric_limits<scalar_t>::quiet_NaN()})
  {
    settings.torqueLimitsSettings.torqueLimitScale = wrongScale;
    EXPECT_THROW(WbcBaseAccess(interface_, info_, settings), std::invalid_argument) << "scale " << wrongScale;
  }
}

TEST(TorqueLimitsSettingsTest, loader)
{
  const auto load = [](const std::string& torqueLimits)
  {
    const std::string path = (std::filesystem::temp_directory_path() / "wbc_torque_limits_test.info").string();
    std::ofstream file(path);
    file << "wbc_base_settings\n{\n  worldLinkName world\n  baseLinkName trunk_link\n"
         << "  endEffectorThreeDofNames\n  {\n    [0] foot_link\n  }\n  endEffectorSixDofNames\n  {\n  }\n"
         << "  contactSphereRadiuses\n  {\n    [0] 0.0\n  }\n"
         << "  useBaseTrackingTask false\n  useEndEffectorsTrackingTask false\n  useFrictionConeTask false\n"
         << "  desiredFrequency 500.0\n" << contactSearchSettings << torqueLimits << "}\n"
         << "joint_transmissions\n{\n  simpleTransmissions\n  {\n  }\n  differentialTransmissions\n  {\n  }\n"
         << "  fourBarLinkages\n  {\n  }\n}\n";
    file.close();
    return loadWbcBaseSettings(path, "wbc_base_settings", false);
  };

  EXPECT_DOUBLE_EQ(load("  useTorqueLimitsTask true\n  torqueLimitsSettings\n  {\n    torqueLimitScale 0.9\n  }\n")
    .torqueLimitsSettings.torqueLimitScale, 0.9);

  // Required only when the task is used
  EXPECT_NO_THROW(load("  useTorqueLimitsTask false\n"));
  EXPECT_THROW(load("  useTorqueLimitsTask true\n"), std::invalid_argument);
  EXPECT_THROW(load(""), std::invalid_argument);  // task is used by default
  EXPECT_THROW(load("  torqueLimitsSettings\n  {\n    torqueLimitScale 1.5\n  }\n"), std::invalid_argument);
}

TEST_F(TorqueRateLimitsTest, softTorqueRateSmoothsSteps)
{
  // Desired contact force steps from 40 N to 120 N, no hard torque rate limits
  std::vector<scalar_t> forces(5, 40.0);
  forces.resize(400, 120.0);

  // Weights as in the robot config (legged_wbc.info)
  WeightedWbc::Weights weights;
  weights.weightBaseTrackingTask = 10.0;
  weights.weightEndEffectorsTrackingTask = 2.5;
  weights.weightContactForceTrackingTask = 0.05;
  weights.weightTorqueRegularizationTask = 0.01;
  // Weight 10: first step about 0.7 instead of 1.8 Nm, 90 % of the change after 4 solutions (8 ms)
  WeightedWbc::Weights rateWeights = weights;
  rateWeights.weightTorqueRateTask = 10.0;
  WeightedWbc unsmoothed(interface_, info_, createSettings(false, 0.0), weights);
  WeightedWbc smoothed(interface_, info_, createSettings(false, 0.0), rateWeights);
  const auto unsmoothedTorques = run(unsmoothed, forces);
  const auto smoothedTorques = run(smoothed, forces);

  // Step at the change of the desired force is smaller
  const scalar_t unsmoothedStep = (unsmoothedTorques[5] - unsmoothedTorques[4]).cwiseAbs().maxCoeff();
  const scalar_t smoothedStep = (smoothedTorques[5] - smoothedTorques[4]).cwiseAbs().maxCoeff();
  EXPECT_LT(smoothedStep, 0.5 * unsmoothedStep) << "steps " << smoothedStep << " " << unsmoothedStep;

  // Same torques before the step and after the transition (cost is zero for constant torques)
  EXPECT_LT((smoothedTorques[4] - unsmoothedTorques[4]).norm(), 1e-4);
  EXPECT_LT((smoothedTorques.back() - unsmoothedTorques.back()).norm(), 1e-3);
}

TEST(WeightedWbcSettingsTest, torqueRateWeightIsRequired)
{
  const auto load = [](const std::string& rateWeight)
  {
    const std::string path = (std::filesystem::temp_directory_path() / "weighted_wbc_rate_test.info").string();
    std::ofstream file(path);
    file << "weighted_wbc_settings\n{\n  weightBaseTrackingTask 1.0\n  weightEndEffectorsTrackingTask 1.0\n"
         << "  weightContactForceTrackingTask 1.0\n  weightTorqueRegularizationTask 0.01\n" << rateWeight << "}\n";
    file.close();
    return loadWeightedWbcSettings(path, "weighted_wbc_settings", false);
  };
  EXPECT_DOUBLE_EQ(load("  weightTorqueRateTask 0.1\n").weightTorqueRateTask, 0.1);
  EXPECT_DOUBLE_EQ(load("  weightTorqueRateTask 0.0\n").weightTorqueRateTask, 0.0);
  EXPECT_THROW(load(""), std::invalid_argument);
  EXPECT_THROW(load("  weightTorqueRateTask -1.0\n"), std::invalid_argument);
}

TEST_F(TorqueRateLimitsTest, fourBarLinkageActuatorTorques)
{
  // Knee driven by a four bar linkage: actuator torques tau_a1 = tau_thigh - tau_knee, tau_a2 = tau_knee
  auto settings = createSettings(true, 5000.0);
  settings.useTorqueLimitsTask = true;
  TwoJointTransmissionSettings linkage;
  linkage.firstJoint = "thigh_joint";
  linkage.secondJoint = "knee_joint";
  settings.jointTransmissions.fourBarLinkages.push_back(linkage);
  WbcBaseAccess wbc(interface_, info_, settings);

  matrix3_t T;
  T << 1.0, 0.0, 0.0,
       0.0, 1.0, -1.0,
       0.0, 0.0, 1.0;
  const Task limits = wbc.formulateTorqueLimitsTask();
  ASSERT_EQ(limits.d_.rows(), 6);
  EXPECT_LT((limits.d_.topRightCorner(3, 3) - T).norm(), 1e-12);
  EXPECT_LT((limits.d_.bottomRightCorner(3, 3) + T).norm(), 1e-12);

  // Torque rate limits of actuators: 10 Nm per solution
  const vector3_t previousTorques(0.0, 5.0, 5.0);
  wbc.setSolution(1.0, previousTorques);
  const Task rateLimits = wbc.formulateTorqueRateLimitsTask(1.002);
  const auto satisfied = [&](const vector3_t& torques)
  {
    vector_t x = vector_t::Zero(rateLimits.d_.cols());
    x.tail(3) = torques;
    return ((rateLimits.d_ * x - rateLimits.f_).array() <= 1e-9).all();
  };
  // Both joints +8 Nm: actuators change by 0 and 8 Nm
  EXPECT_TRUE(satisfied(previousTorques + vector3_t(0.0, 8.0, 8.0)));
  // Thigh +8 Nm, knee -8 Nm: joints change by 8 Nm only, first actuator by 16 Nm
  EXPECT_FALSE(satisfied(previousTorques + vector3_t(0.0, 8.0, -8.0)));

  // Unknown joint
  settings.jointTransmissions.fourBarLinkages[0].secondJoint = "unknown_joint";
  EXPECT_THROW(WbcBaseAccess(interface_, info_, settings), std::invalid_argument);
}

TEST(JointTransmissionsSettingsTest, requiredInWbcSettings)
{
  const std::string path = (std::filesystem::temp_directory_path() / "wbc_transmissions_test.info").string();
  std::ofstream file(path);
  file << "wbc_base_settings\n{\n  worldLinkName world\n  baseLinkName trunk_link\n"
       << "  endEffectorThreeDofNames\n  {\n    [0] foot_link\n  }\n  endEffectorSixDofNames\n  {\n  }\n"
       << "  contactSphereRadiuses\n  {\n    [0] 0.0\n  }\n"
       << "  useBaseTrackingTask false\n  useEndEffectorsTrackingTask false\n  useFrictionConeTask false\n"
       << "  useTorqueLimitsTask false\n  desiredFrequency 500.0\n" << contactSearchSettings << "}\n";
  file.close();
  EXPECT_THROW(loadWbcBaseSettings(path, "wbc_base_settings", false), std::invalid_argument);
}
