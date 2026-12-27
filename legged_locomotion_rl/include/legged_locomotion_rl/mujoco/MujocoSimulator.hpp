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

#ifndef __MUJOCO_SIMULATOR_MUJOCO_LEGGED_LOCOMOTION_RL__
#define __MUJOCO_SIMULATOR_MUJOCO_LEGGED_LOCOMOTION_RL__

#include <memory>
#include <string>
#include <vector>

#include <legged_locomotion_rl/core/Simulator.hpp>
#include <legged_locomotion_rl/mujoco/MujocoScene.hpp>
#include <legged_locomotion_rl/mujoco/MujocoSimulatorSettings.hpp>

namespace legged_locomotion_rl
{
  /**
   * MuJoCo simulator of the robot. Base is the body with the only free joint of the scene, joints are found by
   * names, end effectors are geoms with the names of end effectors. Bodies of the robot are the base and all
   * bodies below it, other geoms are the terrain.
   *
   * Joint command is constant during step(), as the joint controller of the robot gets it. Joint torques (command
   * and feedback) are computed in every physics step, mapped to actuator torques with the transmissions of the
   * settings (e.g. a four bar linkage: torque of a hip joint is the sum of two actuators), limited to the limits of
   * the model (actuatorfrcrange of joint i is the limit of actuator i), scaled by the motor strengths of the
   * actuators and mapped back to joint torques.
   *
   * Every simulator has its own copy of the scene model, randomize() changes it (masses, inertias and centers of
   * mass of the robot bodies, friction of all geoms, damping and dry friction of the joints, motor strengths),
   * always from the nominal values of the scene.
   */
  class MujocoSimulator: public Simulator
  {
    public:

      /**
       * @param [in] scene: MuJoCo scene, shared by simulators (not nullptr)
       * @param [in] terrain: terrain of the scene (createMujocoTerrain()), shared by simulators (not nullptr)
       * @param [in] settings: simulator settings
       * @param [in] jointNames: joint names in the order of the LocomotionController
       * @param [in] endEffectorNames: end effector names in the order of the LocomotionController
       */
      MujocoSimulator(std::shared_ptr<const MujocoScene> scene,
        std::shared_ptr<const terrain_model::TerrainModel> terrain, const MujocoSimulatorSettings& settings,
        std::vector<std::string> jointNames, std::vector<std::string> endEffectorNames);

      ~MujocoSimulator() override;

      const std::vector<std::string>& getJointNames() const override { return jointNames_; }

      const std::vector<std::string>& getEndEffectorNames() const override { return endEffectorNames_; }

      const terrain_model::TerrainModel& getTerrain() const override { return *terrain_; }

      const std::vector<StartPlace>& getStartPlaces() const override { return scene_->getStartPlaces(); }

      void randomize(const UniformDistribution& uniform) override;

      void reset(const RobotState& state) override;

      void setBaseExternalForce(const vector3_t& force) override;

      /** Throws when the simulation is unstable or the duration is not a multiple of the physics time step */
      void step(const JointCommand& command, ocs2::scalar_t duration) override;

      const RobotState& getState() const override { return state_; }

      /** Joint torques of the last physics step (after limits of the actuators) [Nm] */
      const ocs2::vector_t& getAppliedJointTorques() const { return appliedTorques_; }

      /** Actuator torques of the last physics step (after limits, at the gearbox outputs) [Nm] */
      const ocs2::vector_t& getAppliedActuatorTorques() const { return actuatorTorques_; }

      /** MuJoCo model of the simulator (randomized), e.g. for visualization */
      const mjModel& getModel() const { return *model_; }

      /** MuJoCo data, e.g. for visualization */
      const mjData& getData() const { return *data_; }

      /** External force at the center of mass of the base in the world frame [N] */
      const vector3_t& getBaseExternalForce() const { return baseExternalForce_; }

      /** Motor strengths of the actuators (scales of their torques), actuator i has the index of joint i */
      const std::vector<ocs2::scalar_t>& getMotorStrengths() const { return motorStrengths_; }

      /** Scene of the simulator (nominal model), e.g. heights of its terrain */
      const MujocoScene& getScene() const { return *scene_; }

      /** Normal forces of the contacts of every end effector in the state of getState() [N] */
      const std::vector<ocs2::scalar_t>& getEndEffectorNormalForces() const { return normalForces_; }

    private:

      struct Joint
      {
        int positionIndex = 0;
        int velocityIndex = 0;
        ocs2::scalar_t positionGain = 0.0;
        ocs2::scalar_t velocityGain = 0.0;
        // Limits of the actuator with the index of the joint
        ocs2::scalar_t minimumTorque = 0.0;
        ocs2::scalar_t maximumTorque = 0.0;
      };

      // State of the robot from the MuJoCo data
      void updateState();

      const std::shared_ptr<const MujocoScene> scene_;
      const std::shared_ptr<const terrain_model::TerrainModel> terrain_;
      const std::vector<std::string> jointNames_;
      const std::vector<std::string> endEffectorNames_;
      const ocs2::scalar_t contactForceThreshold_;
      const MujocoSimulatorSettings::Randomization randomization_;

      // Copy of the scene model, randomized
      std::unique_ptr<mjModel, MujocoModelDeleter> model_;
      std::unique_ptr<mjData, MujocoDataDeleter> data_;

      // Indices of the free joint of the base and the base body
      int basePositionIndex_ = 0;
      int baseVelocityIndex_ = 0;
      int baseBody_ = 0;

      std::vector<Joint> joints_;
      std::vector<ocs2::scalar_t> motorStrengths_;

      // Effort maps of the transmissions: actuator torques from joint torques and back
      ocs2::matrix_t jointToActuatorEffortMap_;
      ocs2::matrix_t actuatorToJointEffortMap_;

      // External force at the center of mass of the base in the world frame
      vector3_t baseExternalForce_ = vector3_t::Zero();

      // End effector of every geom, -1: geom is not an end effector
      std::vector<int> endEffectorOfGeom_;
      std::vector<ocs2::scalar_t> normalForces_;

      RobotState state_;
      ocs2::vector_t jointTorques_;
      ocs2::vector_t actuatorTorques_;
      ocs2::vector_t appliedTorques_;
  };

  /**
   * Factory of simulators that share one scene and its terrain, both are created here (slow)
   * @param [in] sceneFile: MJCF file path of the scene
   * @param [in] settings: simulator settings
   * @param [in] jointNames: joint names in the order of the LocomotionController
   * @param [in] endEffectorNames: end effector names in the order of the LocomotionController
   */
  SimulatorFactory createMujocoSimulatorFactory(const std::string& sceneFile, const MujocoSimulatorSettings& settings,
    const std::vector<std::string>& jointNames, const std::vector<std::string>& endEffectorNames);
} // namespace legged_locomotion_rl

#endif
