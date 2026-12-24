// Copyright (c) 2026, Bartłomiej Krajewski
//
// This program is free software: you can redistribute it and/or modify
// it under the terms of the GNU General Public License as published by
// the Free Software Foundation, either version 3 of the License, or
// (at your option) any later version.

// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU General Public License for more details.

// You should have received a copy of the GNU General Public License
// along with this program.  If not, see <http://www.gnu.org/licenses/>.

/*
 * Authors: Bartłomiej Krajewski (https://github.com/BartlomiejK2)
 */

#include <legged_locomotion_rl/mujoco/MujocoSimulator.hpp>

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

#include <terrain_model/core/TerrainModel.hpp>

namespace legged_locomotion_rl
{
  using namespace ocs2;
  using legged_locomotion_controller::quaternion_t;
  using legged_locomotion_controller::vector3_t;

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  MujocoSimulator::MujocoSimulator(std::shared_ptr<const MujocoScene> scene,
    std::shared_ptr<const terrain_model::TerrainModel> terrain, const MujocoSimulatorSettings& settings,
    std::vector<std::string> jointNames, std::vector<std::string> endEffectorNames):
      scene_(std::move(scene)), terrain_(std::move(terrain)), jointNames_(std::move(jointNames)),
      endEffectorNames_(std::move(endEffectorNames)), contactForceThreshold_(settings.contactForceThreshold)
  {
    checkMujocoSimulatorSettings(settings);
    if(!scene_ || !terrain_)
    {
      throw std::invalid_argument("[MujocoSimulator]: Scene or terrain is missing!");
    }

    const mjModel& model = scene_->getModel();

    int freeJointNumber = 0;
    for(int i = 0; i < model.njnt; ++i)
    {
      if(model.jnt_type[i] != mjJNT_FREE) continue;
      ++freeJointNumber;
      basePositionIndex_ = model.jnt_qposadr[i];
      baseVelocityIndex_ = model.jnt_dofadr[i];
    }
    if(freeJointNumber != 1 || static_cast<size_t>(model.njnt) != jointNames_.size() + 1)
    {
      throw std::invalid_argument("[MujocoSimulator]: Scene has to have one free joint and "
        + std::to_string(jointNames_.size()) + " joints of the robot!");
    }

    for(const auto& jointName: jointNames_)
    {
      const int index = mj_name2id(&model, mjOBJ_JOINT, jointName.c_str());
      if(index < 0 || model.jnt_type[index] != mjJNT_HINGE || !model.jnt_actfrclimited[index])
      {
        throw std::invalid_argument("[MujocoSimulator]: Scene has no hinge joint " + jointName
          + " with torque limits (actuatorfrcrange)!");
      }
      const auto gains = settings.jointGains.find(jointName);
      if(gains == settings.jointGains.end())
      {
        throw std::invalid_argument("[MujocoSimulator]: Gains of " + jointName + " are missing!");
      }
      joints_.push_back({model.jnt_qposadr[index], model.jnt_dofadr[index], gains->second.position,
        gains->second.velocity, model.jnt_actfrcrange[2 * index], model.jnt_actfrcrange[2 * index + 1]});
    }
    for(const auto& [jointName, gains]: settings.jointGains)
    {
      if(std::find(jointNames_.begin(), jointNames_.end(), jointName) == jointNames_.end())
      {
        throw std::invalid_argument("[MujocoSimulator]: Gains of unknown joint " + jointName + "!");
      }
    }

    endEffectorOfGeom_.assign(model.ngeom, -1);
    for(size_t i = 0; i < endEffectorNames_.size(); ++i)
    {
      const int index = mj_name2id(&model, mjOBJ_GEOM, endEffectorNames_[i].c_str());
      if(index < 0)
      {
        throw std::invalid_argument("[MujocoSimulator]: Scene has no geom of end effector " + endEffectorNames_[i]
          + "!");
      }
      endEffectorOfGeom_[index] = static_cast<int>(i);
    }
    normalForces_.assign(endEffectorNames_.size(), 0.0);

    data_.reset(mj_makeData(&model));
    if(!data_)
    {
      throw std::runtime_error("[MujocoSimulator]: MuJoCo data not created!");
    }

    state_.jointPositions = vector_t::Zero(jointNames_.size());
    state_.jointVelocities = vector_t::Zero(jointNames_.size());
    appliedTorques_ = vector_t::Zero(jointNames_.size());
    mj_forward(&model, data_.get());
    updateState();
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  MujocoSimulator::~MujocoSimulator() = default;

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  void MujocoSimulator::reset(const RobotState& state)
  {
    const auto jointNumber = static_cast<Eigen::Index>(joints_.size());
    if(state.jointPositions.size() != jointNumber || state.jointVelocities.size() != jointNumber)
    {
      throw std::invalid_argument("[MujocoSimulator]: Wrong number of joints of the state!");
    }

    const mjModel& model = scene_->getModel();
    mj_resetData(&model, data_.get());
    data_->time = state.time;

    const quaternion_t orientation = state.baseOrientation.normalized();
    mjtNum* basePosition = data_->qpos + basePositionIndex_;
    for(int i = 0; i < 3; ++i) basePosition[i] = state.basePosition(i);
    basePosition[3] = orientation.w();
    basePosition[4] = orientation.x();
    basePosition[5] = orientation.y();
    basePosition[6] = orientation.z();

    // Velocity of the free joint: linear in the world frame, angular in the base frame
    const vector3_t linearVelocity = orientation * state.baseLinearVelocity;
    mjtNum* baseVelocity = data_->qvel + baseVelocityIndex_;
    for(int i = 0; i < 3; ++i)
    {
      baseVelocity[i] = linearVelocity(i);
      baseVelocity[3 + i] = state.baseAngularVelocity(i);
    }

    for(size_t i = 0; i < joints_.size(); ++i)
    {
      data_->qpos[joints_[i].positionIndex] = state.jointPositions(i);
      data_->qvel[joints_[i].velocityIndex] = state.jointVelocities(i);
    }

    appliedTorques_.setZero();
    mj_forward(&model, data_.get());
    updateState();
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  void MujocoSimulator::step(const JointCommand& command, scalar_t duration)
  {
    const auto jointNumber = static_cast<Eigen::Index>(joints_.size());
    if(command.jointTorques.size() != jointNumber || command.jointPositions.size() != jointNumber ||
       command.jointVelocities.size() != jointNumber)
    {
      throw std::invalid_argument("[MujocoSimulator]: Wrong number of joints of the command!");
    }
    if(!command.jointTorques.allFinite() || !command.jointPositions.allFinite() ||
       !command.jointVelocities.allFinite())
    {
      throw std::runtime_error("[MujocoSimulator]: Joint command is not finite!");
    }

    const mjModel& model = scene_->getModel();
    const scalar_t timeStep = model.opt.timestep;
    const auto stepNumber = static_cast<long>(std::round(duration / timeStep));
    if(stepNumber < 1 || std::abs(static_cast<scalar_t>(stepNumber) * timeStep - duration) > 1e-9)
    {
      throw std::invalid_argument("[MujocoSimulator]: Step duration has to be a multiple of the physics time step "
        "(" + std::to_string(timeStep) + " s)!");
    }

    for(long k = 0; k < stepNumber; ++k)
    {
      for(size_t i = 0; i < joints_.size(); ++i)
      {
        const Joint& joint = joints_[i];
        const scalar_t torque = command.jointTorques(i)
          + joint.positionGain * (command.jointPositions(i) - data_->qpos[joint.positionIndex])
          + joint.velocityGain * (command.jointVelocities(i) - data_->qvel[joint.velocityIndex]);
        appliedTorques_(i) = std::clamp(torque, joint.minimumTorque, joint.maximumTorque);
        data_->qfrc_applied[joint.velocityIndex] = appliedTorques_(i);
      }
      mj_step(&model, data_.get());

      // MuJoCo only warns about wrong values
      for(const int warning: {mjWARN_BADQPOS, mjWARN_BADQVEL, mjWARN_BADQACC})
      {
        if(data_->warning[warning].number > 0)
        {
          throw std::runtime_error("[MujocoSimulator]: Simulation is unstable!");
        }
      }
    }
    updateState();
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  void MujocoSimulator::updateState()
  {
    state_.time = data_->time;

    const mjtNum* basePosition = data_->qpos + basePositionIndex_;
    const mjtNum* baseVelocity = data_->qvel + baseVelocityIndex_;
    state_.basePosition = vector3_t(basePosition[0], basePosition[1], basePosition[2]);
    state_.baseOrientation = quaternion_t(basePosition[3], basePosition[4], basePosition[5],
      basePosition[6]).normalized();
    state_.baseLinearVelocity = state_.baseOrientation.conjugate()
      * vector3_t(baseVelocity[0], baseVelocity[1], baseVelocity[2]);
    state_.baseAngularVelocity = vector3_t(baseVelocity[3], baseVelocity[4], baseVelocity[5]);

    for(size_t i = 0; i < joints_.size(); ++i)
    {
      state_.jointPositions(i) = data_->qpos[joints_[i].positionIndex];
      state_.jointVelocities(i) = data_->qvel[joints_[i].velocityIndex];
    }

    // Contact sensors: forces of the last physics step
    std::fill(normalForces_.begin(), normalForces_.end(), 0.0);
    for(int i = 0; i < data_->ncon; ++i)
    {
      mjtNum force[6];
      mj_contactForce(&scene_->getModel(), data_.get(), i, force);
      for(const int geom: {data_->contact[i].geom[0], data_->contact[i].geom[1]})
      {
        if(geom >= 0 && endEffectorOfGeom_[geom] >= 0) normalForces_[endEffectorOfGeom_[geom]] += force[0];
      }
    }
    state_.contacts.reset();
    for(size_t i = 0; i < normalForces_.size(); ++i)
    {
      state_.contacts[i] = normalForces_[i] > contactForceThreshold_;
    }
    state_.contactsValid = true;
  }
} // namespace legged_locomotion_rl
