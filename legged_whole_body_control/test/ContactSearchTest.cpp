#include <pinocchio/fwd.hpp>  // forward declarations must be included first.

#include <gtest/gtest.h>

#include <cmath>
#include <cstdlib>
#include <string>
#include <utility>
#include <vector>

#include <pinocchio/algorithm/center-of-mass.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/multibody/model.hpp>

#include <legged_whole_body_control/WbcBase.hpp>

#include <floating_base_model/AccessHelperFunctions.hpp>
#include <floating_base_model/FloatingBaseModelPinocchioMapping.hpp>

#include "LegTestModel.hpp"

using namespace ocs2;
using namespace legged_whole_body_control;
using namespace floating_base_model;
using namespace legged_whole_body_control::test;

namespace
{
  constexpr scalar_t derivativeGain = 20.0;

  WbcBase::Settings createSettings(const std::vector<std::string>& feet, scalar_t searchVelocity,
    scalar_t maximumDepth, bool freeContactForces = false)
  {
    WbcBase::Settings settings;
    settings.worldLinkName = "world";
    settings.baseLinkName = "trunk_link";
    settings.endEffectorThreeDofNames = feet;
    settings.contactSphereRadiuses.assign(feet.size(), 0.0);
    settings.endEffectorSettings.linearFeedForwardGain.assign(feet.size(), vector3_t::Ones());
    settings.endEffectorSettings.linearProportionalGain.assign(feet.size(), vector3_t::Constant(100.0));
    settings.endEffectorSettings.linearDerivativeGain.assign(feet.size(), vector3_t::Constant(derivativeGain));
    settings.contactSearchSettings.velocity = searchVelocity;
    settings.contactSearchSettings.maximumDepth = maximumDepth;
    settings.contactSearchSettings.freeContactForces = freeContactForces;
    settings.desiredFrequency = 500.0;
    return settings;
  }

  class WbcBaseAccess: public WbcBase
  {
    public:
      using WbcBase::WbcBase;
      using WbcBase::formulateEndEffectorsTrackingTask;
      using WbcBase::formulateContactForceTrackingTask;
  };

  contact_flags_t flags(bool first, bool second = false)
  {
    contact_flags_t result;
    result[0] = first;
    result[1] = second;
    return result;
  }

  // Floating base with two legs of three joints (hip roll, hip pitch, knee pitch)
  pinocchio::Model createTwoLegModel()
  {
    pinocchio::Model model;
    const pinocchio::JointIndex root = model.addJoint(0, pinocchio::JointModelFreeFlyer(),
      pinocchio::SE3::Identity(), "root_joint");
    model.appendBodyToJoint(root, pinocchio::Inertia::FromBox(5.0, 0.4, 0.2, 0.1));
    model.addBodyFrame("trunk_link", root, pinocchio::SE3::Identity(),
      static_cast<int>(model.addJointFrame(root, 0)));

    for(const std::string side: {"left", "right"})
    {
      const scalar_t y = side == "left" ? 0.1 : -0.1;
      const pinocchio::JointIndex hip = model.addJoint(root, pinocchio::JointModelRX(),
        pinocchio::SE3(matrix3_t::Identity(), vector3_t(0.2, y, 0.0)), side + "_hip_joint");
      model.appendBodyToJoint(hip, pinocchio::Inertia::FromSphere(0.5, 0.04));
      const pinocchio::JointIndex thigh = model.addJoint(hip, pinocchio::JointModelRY(),
        pinocchio::SE3::Identity(), side + "_thigh_joint");
      model.appendBodyToJoint(thigh, pinocchio::Inertia::FromCylinder(0.8, 0.02, 0.2),
        pinocchio::SE3(matrix3_t::Identity(), vector3_t(0.0, 0.0, -0.1)));
      const pinocchio::JointIndex knee = model.addJoint(thigh, pinocchio::JointModelRY(),
        pinocchio::SE3(matrix3_t::Identity(), vector3_t(0.0, 0.0, -0.2)), side + "_knee_joint");
      model.appendBodyToJoint(knee, pinocchio::Inertia::FromCylinder(0.3, 0.015, 0.2),
        pinocchio::SE3(matrix3_t::Identity(), vector3_t(0.0, 0.0, -0.1)));
      model.addFrame(pinocchio::Frame(side + "_foot", knee,
        pinocchio::SE3(matrix3_t::Identity(), vector3_t(0.0, 0.0, -0.2)), pinocchio::OP_FRAME));
    }
    return model;
  }

  FloatingBaseModelInfo createTwoLegModelInfo(const pinocchio::Model& model)
  {
    FloatingBaseModelInfo info;
    info.numThreeDofContacts = 2;
    info.numSixDofContacts = 0;
    info.endEffectorFrameIndices = {model.getFrameId("left_foot"), model.getFrameId("right_foot")};
    info.endEffectorJointIndices = {model.getJointId("left_knee_joint"), model.getJointId("right_knee_joint")};
    info.generalizedCoordinatesNum = static_cast<size_t>(model.nv);
    info.actuatedDofNum = info.generalizedCoordinatesNum - 6;
    info.stateDim = 12 + info.actuatedDofNum;
    info.inputDim = 6 + info.actuatedDofNum;
    info.robotMass = pinocchio::computeTotalMass(model);
    return info;
  }

  class ContactSearchTest: public ::testing::Test
  {
    protected:
      ContactSearchTest(): model_(createLegModel()), interface_(model_), info_(createModelInfo(model_))
      {
        std::srand(0);
        state_ = vector_t::Random(info_.stateDim);
        input_ = vector_t::Random(info_.inputDim);
      }

      // Swing task of the foot (one row block of 3) for the given contact flags of the fusion
      vector_t getSwingTask(WbcBaseAccess& wbc, bool search, scalar_t searchDuration) const
      {
        return getSwingTask(wbc, search, searchDuration, state_);
      }

      vector_t getSwingTask(WbcBaseAccess& wbc, bool search, scalar_t searchDuration,
        const vector_t& desiredState) const
      {
        wbc.updateMeasured(0.0, state_, input_);
        wbc.updateDesired(0.0, desiredState, input_);
        wbc.updateTerrainNormals(0.0, {normal_});
        wbc.updateContactFlags(0.0, flags(false), flags(true), flags(search), {searchDuration});
        wbc.calculate(0.0);
        return wbc.formulateEndEffectorsTrackingTask().b_;
      }

      const vector3_t normal_ = vector3_t(0.2, -0.1, 1.0).normalized();
      pinocchio::Model model_;
      PinocchioInterface interface_;
      FloatingBaseModelInfo info_;
      vector_t state_;
      vector_t input_;
  };
} // namespace

// Joints between the base and every end effector are the joints of its leg
TEST(EndEffectorJointIndicesTest, legs)
{
  const pinocchio::Model model = createTwoLegModel();
  PinocchioInterface interface(model);
  const WbcBase wbc(interface, createTwoLegModelInfo(model), createSettings({"left_foot", "right_foot"}, 0.1, 0.05));
  const std::vector<std::vector<size_t>> expected = {{0, 1, 2}, {3, 4, 5}};
  EXPECT_EQ(wbc.getEndEffectorJointIndices(), expected);
}

// Searching foot: its acceleration along the normal tracks the search velocity down until the maximum depth,
// tangential acceleration is the planned one
TEST_F(ContactSearchTest, swingAcceleration)
{
  WbcBaseAccess slow(interface_, info_, createSettings({footName}, 0.1, 0.05));
  WbcBaseAccess fast(interface_, info_, createSettings({footName}, 0.2, 0.05));
  WbcBaseAccess disabled(interface_, info_, createSettings({footName}, 0.0, 0.05));

  const vector_t planned = getSwingTask(slow, false, 0.0);
  ASSERT_EQ(planned.size(), 3);
  const vector_t searchSlow = getSwingTask(slow, true, 0.1);
  const vector_t searchFast = getSwingTask(fast, true, 0.1);

  // Velocity 0.1 m/s faster down: acceleration derivativeGain * 0.1 down along the normal
  EXPECT_LT((searchFast - searchSlow + 0.1 * derivativeGain * normal_).norm(), 1e-9);

  // Tangential part as planned
  const matrix3_t tangential = matrix3_t::Identity() - normal_ * normal_.transpose();
  EXPECT_LT((tangential * (searchSlow - planned)).norm(), 1e-9);

  // Another planned foot position changes the planned acceleration, but not the normal one of the search
  vector_t otherDesiredState = state_;
  otherDesiredState.tail(3) += vector3_t(0.1, -0.2, 0.3);
  const vector_t otherPlanned = getSwingTask(slow, false, 0.0, otherDesiredState);
  const vector_t otherSearch = getSwingTask(slow, true, 0.1, otherDesiredState);
  EXPECT_GT(std::abs(normal_.dot(otherPlanned - planned)), 1e-3);
  EXPECT_LT(std::abs(normal_.dot(otherSearch - searchSlow)), 1e-9);
  EXPECT_GT((tangential * (otherSearch - searchSlow)).norm(), 1e-3);

  // After maximum depth / velocity (0.5 s) the foot stops: acceleration of the search velocity is removed
  const vector_t stopped = getSwingTask(slow, true, 0.6);
  EXPECT_LT((stopped - searchSlow - 0.1 * derivativeGain * normal_).norm(), 1e-9);

  // Velocity 0.0: no search, the foot is tracked to its planned position
  EXPECT_LT((getSwingTask(disabled, true, 0.1) - planned).norm(), 1e-12);
}

// Contact planned in swing (delayed lift off, early touchdown) has no force tracking, its force is free
TEST_F(ContactSearchTest, freeForceOfUnplannedContact)
{
  WbcBaseAccess wbc(interface_, info_, createSettings({footName}, 0.1, 0.05));
  wbc.updateMeasured(0.0, state_, input_);
  wbc.updateDesired(0.0, state_, input_);
  wbc.updateTerrainNormals(0.0, {normal_});

  wbc.updateContactFlags(0.0, flags(true));
  wbc.calculate(0.0);
  EXPECT_EQ(wbc.formulateContactForceTrackingTask().a_.rows(), 3);

  wbc.updateContactFlags(0.0, flags(true), flags(false), flags(false), {0.0});
  wbc.calculate(0.0);
  EXPECT_EQ(wbc.formulateContactForceTrackingTask().a_.rows(), 0);

  // Contact flags without the fusion: planned flags are the contact flags again
  wbc.updateContactFlags(0.0, flags(true));
  wbc.calculate(0.0);
  EXPECT_EQ(wbc.formulateContactForceTrackingTask().a_.rows(), 3);
}

// While a foot searches for the ground, forces of all contacts are free with freeContactForces (the other contacts
// carry the force planned for the searching foot), otherwise contacts as planned are tracked
TEST(FreeContactForcesTest, forceTrackingWhileSearching)
{
  const pinocchio::Model model = createTwoLegModel();
  PinocchioInterface interface(model);
  const FloatingBaseModelInfo info = createTwoLegModelInfo(model);
  const std::vector<std::string> feet = {"left_foot", "right_foot"};
  WbcBaseAccess freeForces(interface, info, createSettings(feet, 0.1, 0.05, true));
  WbcBaseAccess trackedForces(interface, info, createSettings(feet, 0.1, 0.05, false));

  std::srand(2);
  const vector_t state = vector_t::Random(info.stateDim);
  const vector_t input = vector_t::Random(info.inputDim);

  // Rows of the force tracking task and the tracked forces
  const auto getForceTracking = [&](WbcBaseAccess& wbc, const contact_flags_t& contactFlags,
    const contact_flags_t& searchFlags)
  {
    wbc.updateMeasured(0.0, state, input);
    wbc.updateDesired(0.0, state, input);
    wbc.updateTerrainNormals(0.0, {vector3_t::UnitZ(), vector3_t::UnitZ()});
    wbc.updateContactFlags(0.0, contactFlags, flags(true, true), searchFlags, {0.02, 0.0});
    wbc.calculate(0.0);
    return wbc.formulateContactForceTrackingTask();
  };

  // Left foot searches for the ground, right foot in contact as planned
  EXPECT_EQ(getForceTracking(freeForces, flags(false, true), flags(true, false)).a_.rows(), 0);
  const Task tracked = getForceTracking(trackedForces, flags(false, true), flags(true, false));
  ASSERT_EQ(tracked.a_.rows(), 3);
  EXPECT_LT((tracked.b_ - input.segment<3>(3)).norm(), 1e-12);
  EXPECT_TRUE(tracked.a_.block(0, info.generalizedCoordinatesNum + 3, 3, 3).isIdentity());

  // No search: both contacts tracked, also with freeContactForces
  EXPECT_EQ(getForceTracking(freeForces, flags(true, true), flags(false, false)).a_.rows(), 6);

  // Search ended with the contact: tracking again
  getForceTracking(freeForces, flags(false, true), flags(true, false));
  EXPECT_EQ(getForceTracking(freeForces, flags(true, true), flags(false, false)).a_.rows(), 6);

  // Contact flags without the fusion clear the search
  getForceTracking(freeForces, flags(false, true), flags(true, false));
  freeForces.updateContactFlags(0.0, flags(false, true));
  freeForces.calculate(0.0);
  EXPECT_EQ(freeForces.formulateContactForceTrackingTask().a_.rows(), 3);
}

// Joints of a leg whose contact differs from the plan or that searches for the ground get the measured joint state
// moved by the WBC accelerations (zero without a solved QP), other joints the planned state
TEST(JointCommandTest, measuredJointsOfCorrectedLegs)
{
  const pinocchio::Model model = createTwoLegModel();
  PinocchioInterface interface(model);
  const FloatingBaseModelInfo info = createTwoLegModelInfo(model);
  WbcBase wbc(interface, info, createSettings({"left_foot", "right_foot"}, 0.1, 0.05));

  std::srand(1);
  const vector_t state = vector_t::Random(info.stateDim);
  const vector_t input = vector_t::Random(info.inputDim);
  wbc.updateMeasured(0.0, state, input);
  wbc.updateDesired(0.0, state, input);
  wbc.updateTerrainNormals(0.0, {vector3_t::UnitZ(), vector3_t::UnitZ()});

  const vector_t plannedPositions = vector_t::Constant(6, 0.3);
  const vector_t plannedVelocities = vector_t::Constant(6, -0.7);
  const scalar_t duration = 0.002;
  const vector_t measuredPositions = access_helper_functions::getJointPositions(state, info);
  const vector_t measuredVelocities = access_helper_functions::getJointVelocities(input, info);
  vector_t positions(6);
  vector_t velocities(6);

  // As planned
  wbc.updateContactFlags(0.0, flags(true, true));
  wbc.calculate(0.0);
  wbc.getJointCommand(plannedPositions, plannedVelocities, duration, positions, velocities);
  EXPECT_EQ(positions, plannedPositions);
  EXPECT_EQ(velocities, plannedVelocities);

  // Right foot kept in contact against the plan (delayed lift off), left foot planned
  wbc.updateContactFlags(0.0, flags(true, true), flags(true, false), flags(false, false), {0.0, 0.0});
  wbc.calculate(0.0);
  wbc.getJointCommand(plannedPositions, plannedVelocities, duration, positions, velocities);
  EXPECT_EQ(positions.head(3), plannedPositions.head(3));
  EXPECT_EQ(velocities.head(3), plannedVelocities.head(3));
  EXPECT_LT((velocities.tail(3) - measuredVelocities.tail(3)).norm(), 1e-12);
  EXPECT_LT((positions.tail(3) - measuredPositions.tail(3) - duration * measuredVelocities.tail(3)).norm(), 1e-12);

  // Left foot searching for the ground (planned contact, not in contact)
  wbc.updateContactFlags(0.0, flags(false, true), flags(true, true), flags(true, false), {0.05, 0.0});
  wbc.calculate(0.0);
  wbc.getJointCommand(plannedPositions, plannedVelocities, duration, positions, velocities);
  EXPECT_LT((velocities.head(3) - measuredVelocities.head(3)).norm(), 1e-12);
  EXPECT_LT((positions.head(3) - measuredPositions.head(3) - duration * measuredVelocities.head(3)).norm(), 1e-12);
  EXPECT_EQ(positions.tail(3), plannedPositions.tail(3));
  EXPECT_EQ(velocities.tail(3), plannedVelocities.tail(3));
}

// Desired end effector positions are the frames of the desired state (forward kinematics), not of the measured one
TEST(DesiredEndEffectorPositionTest, framesOfDesiredState)
{
  const pinocchio::Model model = createTwoLegModel();
  PinocchioInterface interface(model);
  const FloatingBaseModelInfo info = createTwoLegModelInfo(model);
  WbcBase wbc(interface, info, createSettings({"left_foot", "right_foot"}, 0.1, 0.05));

  std::srand(2);
  const vector_t measuredState = vector_t::Random(info.stateDim);
  const vector_t desiredState = vector_t::Random(info.stateDim);
  const vector_t input = vector_t::Random(info.inputDim);
  wbc.updateMeasured(0.0, measuredState, input);
  wbc.updateDesired(0.0, desiredState, input);
  wbc.updateTerrainNormals(0.0, {vector3_t::UnitZ(), vector3_t::UnitZ()});
  wbc.updateContactFlags(0.0, flags(true, false));
  wbc.calculate(0.0);

  PinocchioInterface kinematics(model);
  FloatingBaseModelPinocchioMapping mapping(info);
  mapping.setPinocchioInterface(kinematics);
  for(const auto& [state, desired]: {std::make_pair(desiredState, true), std::make_pair(measuredState, false)})
  {
    pinocchio::Data data(model);
    pinocchio::framesForwardKinematics(model, data, mapping.getPinocchioJointPosition(state));
    for(size_t i = 0; i < 2; ++i)
    {
      const scalar_t error = (wbc.getDesiredEndEffectorPosition(i)
        - data.oMf[info.endEffectorFrameIndices[i]].translation()).norm();
      if(desired)
      {
        EXPECT_LT(error, 1e-12) << "end effector " << i;
      }
      else
      {
        EXPECT_GT(error, 1e-3) << "end effector " << i;
      }
    }
  }
}
