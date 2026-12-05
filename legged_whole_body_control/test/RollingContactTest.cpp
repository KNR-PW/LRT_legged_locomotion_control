#include <pinocchio/fwd.hpp>  // forward declarations must be included first.

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <vector>

#include <pinocchio/algorithm/center-of-mass.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/multibody/model.hpp>

#include <legged_whole_body_control/WbcBase.hpp>

#include <floating_base_model/FloatingBaseModelPinocchioMapping.hpp>

#include "LegTestModel.hpp"

using namespace ocs2;
using namespace legged_whole_body_control;
using namespace floating_base_model;
using namespace legged_whole_body_control::test;

namespace
{
  constexpr scalar_t sphereRadius = 0.035;

  WbcBase::Settings createSettings(std::vector<scalar_t> contactSphereRadiuses)
  {
    WbcBase::Settings settings;
    settings.worldLinkName = "world";
    settings.baseLinkName = "trunk_link";
    settings.endEffectorThreeDofNames = {footName};
    settings.contactSphereRadiuses = std::move(contactSphereRadiuses);
    settings.endEffectorSettings.linearFeedForwardGain = {vector3_t::Ones()};
    settings.endEffectorSettings.linearProportionalGain = {vector3_t::Constant(100.0)};
    settings.endEffectorSettings.linearDerivativeGain = {vector3_t::Constant(20.0)};
    settings.desiredFrequency = 500.0;
    return settings;
  }

  class WbcBaseAccess: public WbcBase
  {
    public:
      using WbcBase::WbcBase;
      using WbcBase::formulateDynamicsTask;
      using WbcBase::formulateKinematicContactTask;
      using WbcBase::formulateEndEffectorsTrackingTask;
  };

  // Linear Jacobian (LOCAL_WORLD_ALIGNED) of the point fixed to the foot that is at distance
  // offset below the foot frame along the normal in this configuration
  matrix_t pointJacobian(pinocchio::Model model, const vector_t& q, const vector3_t& normal,
    scalar_t offset)
  {
    pinocchio::Data data(model);
    pinocchio::framesForwardKinematics(model, data, q);

    const pinocchio::FrameIndex footId = model.getFrameId(footName);
    const pinocchio::JointIndex parentJoint = model.frames[footId].parentJoint;
    const vector3_t pointInWorld = data.oMf[footId].translation() - offset * normal;
    const pinocchio::SE3 pointPlacement(matrix3_t::Identity(), data.oMi[parentJoint].actInv(pointInWorld));
    const pinocchio::FrameIndex pointId = model.addFrame(pinocchio::Frame("point", parentJoint,
      pointPlacement, pinocchio::OP_FRAME));

    pinocchio::Data pointData(model);
    pinocchio::computeJointJacobians(model, pointData, q);
    pinocchio::updateFramePlacements(model, pointData);

    Eigen::Matrix<scalar_t, 6, Eigen::Dynamic> jacobian =
      Eigen::Matrix<scalar_t, 6, Eigen::Dynamic>::Zero(6, model.nv);
    pinocchio::getFrameJacobian(model, pointData, pointId, pinocchio::LOCAL_WORLD_ALIGNED, jacobian);
    return jacobian.topRows<3>();
  }

  // Rolling constraint: velocity of the point touching the ground v_c - r * omega x n
  vector3_t rollingConstraint(const pinocchio::Model& model, const vector_t& q, const vector_t& v,
    const vector3_t& normal)
  {
    pinocchio::Data data(model);
    pinocchio::forwardKinematics(model, data, q, v);
    pinocchio::updateFramePlacements(model, data);
    const pinocchio::Motion velocity = pinocchio::getFrameVelocity(model, data,
      model.getFrameId(footName), pinocchio::LOCAL_WORLD_ALIGNED);
    return velocity.linear() - sphereRadius * velocity.angular().cross(normal);
  }

  class RollingContactTest: public ::testing::Test
  {
    protected:
      RollingContactTest(): model_(createLegModel()), interface_(model_), info_(createModelInfo(model_)),
        mapping_(info_)
      {
        mapping_.setPinocchioInterface(interface_);

        std::srand(0);
        state_ = vector_t::Random(info_.stateDim);
        input_ = vector_t::Random(info_.inputDim);
        q_ = mapping_.getPinocchioJointPosition(state_);
        v_ = mapping_.getPinocchioJointVelocity(state_, input_);
      }

      void update(WbcBase& wbc, bool contact) const
      {
        contact_flags_t contactFlags;
        contactFlags[0] = contact;
        wbc.updateMeasured(0.0, state_, input_);
        wbc.updateDesired(0.0, state_, input_);
        wbc.updateContactFlags(0.0, contactFlags);
        wbc.updateTerrainNormals(0.0, {normal_});
        wbc.calculate(0.0);
      }

      const vector3_t normal_ = vector3_t(0.2, -0.1, 1.0).normalized();
      pinocchio::Model model_;
      PinocchioInterface interface_;
      FloatingBaseModelInfo info_;
      FloatingBaseModelPinocchioMapping mapping_;
      vector_t state_;
      vector_t input_;
      vector_t q_;
      vector_t v_;
  };
}

TEST_F(RollingContactTest, contactJacobianAndForceMapping)
{
  WbcBaseAccess wbc(interface_, info_, createSettings({sphereRadius}));
  update(wbc, true);

  const size_t nv = info_.generalizedCoordinatesNum;
  const matrix_t contactJacobian = wbc.formulateKinematicContactTask().a_.leftCols(nv);
  const matrix_t trueContactJacobian = pointJacobian(model_, q_, normal_, sphereRadius);
  const matrix_t frameJacobian = pointJacobian(model_, q_, normal_, 0.0);

  EXPECT_LT((contactJacobian - trueContactJacobian).norm(), 1e-9);
  // Rolling changes the Jacobian
  EXPECT_GT((contactJacobian - frameJacobian).norm(), 1e-3);

  // Contact force acts at the point touching the ground: generalized force J^T f
  const matrix_t forceMapping = wbc.formulateDynamicsTask().a_.block(0, nv, nv, 3);
  EXPECT_LT((forceMapping + trueContactJacobian.transpose()).norm(), 1e-9);
}

TEST_F(RollingContactTest, contactAccelerationBias)
{
  WbcBaseAccess wbc(interface_, info_, createSettings({sphereRadius}));
  update(wbc, true);

  // Task: J a = -bias, so derivative of the constraint is J a + bias = J a - b
  const size_t nv = info_.generalizedCoordinatesNum;
  const Task contactTask = wbc.formulateKinematicContactTask();

  const vector_t acceleration = vector_t::Random(nv);
  const vector3_t constraintDerivative = contactTask.a_.leftCols(nv) * acceleration - contactTask.b_;

  // Central difference of the rolling constraint along trajectory with constant acceleration
  const scalar_t dt = 1e-5;
  const vector_t qPlus = pinocchio::integrate(model_, q_, vector_t(v_ * dt + 0.5 * acceleration * dt * dt));
  const vector_t qMinus = pinocchio::integrate(model_, q_, vector_t(-v_ * dt + 0.5 * acceleration * dt * dt));
  const vector3_t trueConstraintDerivative = (rollingConstraint(model_, qPlus, v_ + acceleration * dt, normal_)
    - rollingConstraint(model_, qMinus, v_ - acceleration * dt, normal_)) / (2.0 * dt);

  EXPECT_LT((constraintDerivative - trueConstraintDerivative).norm(), 1e-6);
}

TEST_F(RollingContactTest, pointContactWithZeroRadius)
{
  WbcBaseAccess wbc(interface_, info_, createSettings({0.0}));
  update(wbc, true);

  const size_t nv = info_.generalizedCoordinatesNum;
  const Task contactTask = wbc.formulateKinematicContactTask();
  const matrix_t frameJacobian = pointJacobian(model_, q_, normal_, 0.0);
  EXPECT_LT((contactTask.a_.leftCols(nv) - frameJacobian).norm(), 1e-9);

  pinocchio::Data data(model_);
  pinocchio::forwardKinematics(model_, data, q_, v_, vector_t::Zero(nv));
  pinocchio::updateFramePlacements(model_, data);
  const vector3_t frameAccelerationBias = pinocchio::getFrameClassicalAcceleration(model_, data,
    model_.getFrameId(footName), pinocchio::LOCAL_WORLD_ALIGNED).linear();
  EXPECT_LT((contactTask.b_ + frameAccelerationBias).norm(), 1e-9);
}

TEST_F(RollingContactTest, swingTracksEndEffectorFrame)
{
  WbcBaseAccess wbc(interface_, info_, createSettings({sphereRadius}));
  update(wbc, false);

  const size_t nv = info_.generalizedCoordinatesNum;
  const matrix_t trackingJacobian = wbc.formulateEndEffectorsTrackingTask().a_.leftCols(nv);
  const matrix_t frameJacobian = pointJacobian(model_, q_, normal_, 0.0);
  EXPECT_LT((trackingJacobian - frameJacobian).norm(), 1e-9);
}

TEST_F(RollingContactTest, wrongRadiuses)
{
  // Radiuses are required, 0.0 for point contacts
  EXPECT_THROW(WbcBaseAccess wbc(interface_, info_, createSettings({})), std::invalid_argument);
  EXPECT_THROW(WbcBaseAccess wbc(interface_, info_, createSettings({0.01, 0.02})), std::invalid_argument);
  EXPECT_THROW(WbcBaseAccess wbc(interface_, info_, createSettings({-0.01})), std::invalid_argument);
  EXPECT_THROW(WbcBaseAccess wbc(interface_, info_,
    createSettings({std::numeric_limits<scalar_t>::quiet_NaN()})), std::invalid_argument);
}
