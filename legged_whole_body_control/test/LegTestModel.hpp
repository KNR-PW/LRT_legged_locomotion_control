#ifndef __LEGGED_WHOLE_BODY_CONTROL_LEG_TEST_MODEL__
#define __LEGGED_WHOLE_BODY_CONTROL_LEG_TEST_MODEL__

#include <pinocchio/fwd.hpp>

#include <string>

#include <pinocchio/algorithm/center-of-mass.hpp>
#include <pinocchio/multibody/model.hpp>

#include <floating_base_model/FloatingBaseModelInfo.hpp>

#include <legged_whole_body_control/Types.hpp>

// Test model of WBC tests: floating base with one leg
namespace legged_whole_body_control
{
  namespace test
  {
    using namespace ocs2;
    using namespace floating_base_model;

    const std::string footName = "foot_link";

    // Floating base with one leg (hip roll, hip pitch, knee pitch), end effector frame is the sphere center
    inline pinocchio::Model createLegModel()
    {
      pinocchio::Model model;
      const pinocchio::JointIndex root = model.addJoint(0, pinocchio::JointModelFreeFlyer(),
        pinocchio::SE3::Identity(), "root_joint");
      model.appendBodyToJoint(root, pinocchio::Inertia::FromBox(5.0, 0.4, 0.2, 0.1));
      model.addBodyFrame("trunk_link", root, pinocchio::SE3::Identity(), 
        static_cast<int>(model.addJointFrame(root, 0)));

      const pinocchio::JointIndex hip = model.addJoint(root, pinocchio::JointModelRX(),
        pinocchio::SE3(matrix3_t::Identity(), vector3_t(0.2, -0.1, 0.0)), "hip_joint");
      model.addJointFrame(hip, 0);
      model.appendBodyToJoint(hip, pinocchio::Inertia::FromSphere(0.5, 0.04));

      const pinocchio::JointIndex thigh = model.addJoint(hip, pinocchio::JointModelRY(),
        pinocchio::SE3(matrix3_t::Identity(), vector3_t(0.0, -0.05, 0.0)), "thigh_joint");
      model.addJointFrame(thigh, 0);
      model.appendBodyToJoint(thigh, pinocchio::Inertia::FromCylinder(0.8, 0.02, 0.2),
        pinocchio::SE3(matrix3_t::Identity(), vector3_t(0.0, 0.0, -0.1)));

      const pinocchio::JointIndex knee = model.addJoint(thigh, pinocchio::JointModelRY(),
        pinocchio::SE3(matrix3_t::Identity(), vector3_t(0.0, 0.0, -0.2)), "knee_joint");
      model.addJointFrame(knee, 0);
      model.appendBodyToJoint(knee, pinocchio::Inertia::FromCylinder(0.3, 0.015, 0.2),
        pinocchio::SE3(matrix3_t::Identity(), vector3_t(0.0, 0.0, -0.1)));

      model.addFrame(pinocchio::Frame(footName, knee,
        pinocchio::SE3(matrix3_t::Identity(), vector3_t(0.0, 0.0, -0.2)), pinocchio::OP_FRAME));

      return model;
    }

    inline FloatingBaseModelInfo createModelInfo(const pinocchio::Model& model)
    {
      FloatingBaseModelInfo info;
      info.numThreeDofContacts = 1;
      info.numSixDofContacts = 0;
      info.endEffectorFrameIndices = {model.getFrameId(footName)};
      info.endEffectorJointIndices = {model.getJointId("knee_joint")};
      info.generalizedCoordinatesNum = static_cast<size_t>(model.nv);
      info.actuatedDofNum = info.generalizedCoordinatesNum - 6;
      info.stateDim = 12 + info.actuatedDofNum;
      info.inputDim = 3 + info.actuatedDofNum;
      info.robotMass = pinocchio::computeTotalMass(model);
      return info;
    }

  } // namespace test
} // namespace legged_whole_body_control

#endif
