#include <gtest/gtest.h>

#include <functional>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <ocs2_core/control/FeedforwardController.h>

#include <legged_whole_body_control/MpcPolicyEvaluator.hpp>

using namespace ocs2;
using namespace legged_whole_body_control;

namespace
{
  constexpr size_t stateDim = 2;
  constexpr size_t inputDim = 2;
  constexpr size_t endEffectorNum = 2;

  struct PolicyData
  {
    std::unique_ptr<PrimalSolution> policy;
    std::vector<std::vector<vector3_t>> normals;
  };

  // Policy over [start, start + 0.2]: state (t, 2t), input (10t, 1), end effector 1 in swing after start + 0.15
  PolicyData createPolicy(scalar_t start)
  {
    PolicyData data;
    data.policy = std::make_unique<PrimalSolution>();
    auto& policy = *data.policy;
    for(size_t k = 0; k < 3; ++k)
    {
      const scalar_t time = start + 0.1 * k;
      policy.timeTrajectory_.push_back(time);
      policy.stateTrajectory_.push_back((vector_t(stateDim) << time, 2.0 * time).finished());
      policy.inputTrajectory_.push_back((vector_t(inputDim) << 10.0 * time, 1.0).finished());
      data.normals.push_back({vector3_t::UnitZ(), vector3_t(0.0, 0.1 * k, 1.0)});
    }
    policy.modeSchedule_ = ModeSchedule({start + 0.15}, {0b11, 0b01});
    policy.controllerPtr_ = std::make_unique<FeedforwardController>(policy.timeTrajectory_,
      policy.inputTrajectory_);
    return data;
  }

  bool setPolicy(MpcPolicyEvaluator& evaluator, PolicyData data, std::string& error)
  {
    return evaluator.setPolicy(std::move(data.policy), std::make_unique<CommandData>(),
      std::make_unique<PerformanceIndex>(), std::move(data.normals), error);
  }
} // namespace

TEST(MpcPolicyEvaluatorTest, constructor)
{
  EXPECT_THROW(MpcPolicyEvaluator(0, inputDim, endEffectorNum), std::invalid_argument);
  EXPECT_THROW(MpcPolicyEvaluator(stateDim, 0, endEffectorNum), std::invalid_argument);
  EXPECT_THROW(MpcPolicyEvaluator(stateDim, inputDim, 0), std::invalid_argument);
  EXPECT_THROW(MpcPolicyEvaluator(stateDim, inputDim, MAX_LEG_NUMBER + 1), std::invalid_argument);

  const MpcPolicyEvaluator evaluator(stateDim, inputDim, endEffectorNum);
  EXPECT_FALSE(evaluator.hasPolicy());
  EXPECT_EQ(evaluator.getStateDim(), stateDim);
  EXPECT_EQ(evaluator.getInputDim(), inputDim);
  EXPECT_EQ(evaluator.getEndEffectorNumber(), endEffectorNum);
}

TEST(MpcPolicyEvaluatorTest, evaluation)
{
  MpcPolicyEvaluator evaluator(stateDim, inputDim, endEffectorNum);
  std::string error;
  ASSERT_TRUE(setPolicy(evaluator, createPolicy(1.0), error)) << error;
  ASSERT_TRUE(evaluator.hasPolicy());

  EXPECT_DOUBLE_EQ(evaluator.getStartTime(), 1.0);
  EXPECT_DOUBLE_EQ(evaluator.getFinalTime(), 1.2);

  // Linear interpolation of the state and the feedforward input
  vector_t state, input;
  evaluator.evaluate(1.05, vector_t::Zero(stateDim), state, input);
  EXPECT_NEAR(state(0), 1.05, 1e-9);
  EXPECT_NEAR(state(1), 2.1, 1e-9);
  EXPECT_NEAR(input(0), 10.5, 1e-9);
  EXPECT_NEAR(input(1), 1.0, 1e-9);

  // Contact flags and times to touchdown from the mode schedule
  EXPECT_EQ(evaluator.getContactFlags(1.1), contact_flags_t(0b11));
  EXPECT_EQ(evaluator.getContactFlags(1.17), contact_flags_t(0b01));
  std::vector<scalar_t> timesToTouchdown;
  evaluator.getTimesToTouchdown(1.17, timesToTouchdown);
  ASSERT_EQ(timesToTouchdown.size(), endEffectorNum);
  EXPECT_EQ(timesToTouchdown[0], std::numeric_limits<scalar_t>::infinity());
  EXPECT_EQ(timesToTouchdown[1], std::numeric_limits<scalar_t>::infinity());
  std::vector<scalar_t> timesToLiftOff;
  evaluator.getTimesToLiftOff(1.1, timesToLiftOff);
  ASSERT_EQ(timesToLiftOff.size(), endEffectorNum);
  EXPECT_EQ(timesToLiftOff[0], std::numeric_limits<scalar_t>::infinity());
  EXPECT_NEAR(timesToLiftOff[1], 0.05, 1e-9);

  // Normals of the last time point not later than time, first point before the policy
  EXPECT_NEAR(evaluator.getTerrainNormals(1.15)[1].y(), 0.1, 1e-12);
  EXPECT_NEAR(evaluator.getTerrainNormals(1.25)[1].y(), 0.2, 1e-12);
  EXPECT_NEAR(evaluator.getTerrainNormals(0.5)[1].y(), 0.0, 1e-12);

  // New policy replaces the old one
  ASSERT_TRUE(setPolicy(evaluator, createPolicy(2.0), error)) << error;
  EXPECT_DOUBLE_EQ(evaluator.getStartTime(), 2.0);

  evaluator.reset();
  EXPECT_FALSE(evaluator.hasPolicy());
}

TEST(MpcPolicyEvaluatorTest, invalidPolicyKeepsPreviousOne)
{
  MpcPolicyEvaluator evaluator(stateDim, inputDim, endEffectorNum);
  std::string error;
  ASSERT_TRUE(setPolicy(evaluator, createPolicy(1.0), error)) << error;

  const std::vector<std::pair<std::string, std::function<void(PolicyData&)>>> corruptions = {
    {"empty", [](PolicyData& d) { d.policy->timeTrajectory_.clear(); }},
    {"lengths", [](PolicyData& d) { d.policy->inputTrajectory_.pop_back(); }},
    {"normals number", [](PolicyData& d) { d.normals.pop_back(); }},
    {"normals per point", [](PolicyData& d) { d.normals[1].pop_back(); }},
    {"zero normal", [](PolicyData& d) { d.normals[2][0].setZero(); }},
    {"controller", [](PolicyData& d) { d.policy->controllerPtr_.reset(); }},
    {"unsorted time", [](PolicyData& d) { std::swap(d.policy->timeTrajectory_[0], d.policy->timeTrajectory_[2]); }},
    {"non-finite time", [](PolicyData& d) { d.policy->timeTrajectory_[1] = std::numeric_limits<scalar_t>::quiet_NaN(); }},
    {"post event index", [](PolicyData& d) { d.policy->postEventIndices_ = {3}; }},
    {"mode sequence size", [](PolicyData& d) { d.policy->modeSchedule_.modeSequence.push_back(0b11); }},
    {"unsorted events", [](PolicyData& d) { d.policy->modeSchedule_ = ModeSchedule({2.15, 2.1}, {0b11, 0b01, 0b11}); }},
    {"mode out of range", [](PolicyData& d) { d.policy->modeSchedule_.modeSequence[1] = 0b100; }},
    {"state dimension", [](PolicyData& d) { d.policy->stateTrajectory_[1] = vector_t::Zero(stateDim + 1); }},
    {"non-finite input", [](PolicyData& d) { d.policy->inputTrajectory_[2](0) = std::numeric_limits<scalar_t>::infinity(); }},
  };

  for(const auto& [name, corrupt]: corruptions)
  {
    PolicyData data = createPolicy(5.0);
    corrupt(data);
    error.clear();
    EXPECT_FALSE(setPolicy(evaluator, std::move(data), error)) << name;
    EXPECT_FALSE(error.empty()) << name;
    ASSERT_TRUE(evaluator.hasPolicy()) << name;
    EXPECT_DOUBLE_EQ(evaluator.getStartTime(), 1.0) << name;
  }

  EXPECT_FALSE(evaluator.setPolicy(nullptr, std::make_unique<CommandData>(),
    std::make_unique<PerformanceIndex>(), {}, error));
  EXPECT_DOUBLE_EQ(evaluator.getStartTime(), 1.0);
}
