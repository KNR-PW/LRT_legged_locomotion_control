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

#ifndef __SIMULATOR_CORE_LEGGED_LOCOMOTION_RL__
#define __SIMULATOR_CORE_LEGGED_LOCOMOTION_RL__

#include <functional>
#include <memory>
#include <string>
#include <vector>

#include <ocs2_core/Types.h>

#include <legged_locomotion_controller/LocomotionController.hpp>

// Full type is needed only by implementations of the simulator (terrain_model/core/TerrainModel.hpp)
namespace terrain_model
{
  class TerrainModel;
} // namespace terrain_model

namespace legged_locomotion_rl
{
  /** Place of the terrain where an episode starts, ground under the whole robot has to be flat and horizontal */
  struct StartPlace
  {
    // Name in the simulator scene, e.g. kind and difficulty of the terrain
    std::string name;

    // Base position [m] and yaw [rad] in the world frame
    ocs2::scalar_t x = 0.0;
    ocs2::scalar_t y = 0.0;
    ocs2::scalar_t yaw = 0.0;
  };

  /** Uniform random number in [minimum, maximum] (e.g. the midpoint of the range for deterministic values) */
  using UniformDistribution = std::function<ocs2::scalar_t(ocs2::scalar_t minimum, ocs2::scalar_t maximum)>;

  /**
   * Robot simulator used by the learning environment (e.g. MuJoCo). The state and the command use the joint and
   * end effector order of the LocomotionController (checked by the environment with the names).
   */
  class Simulator
  {
    public:

      using RobotState = legged_locomotion_controller::LocomotionController::Observation;
      using JointCommand = legged_locomotion_controller::LocomotionController::Command;
      using vector3_t = legged_locomotion_controller::vector3_t;

      virtual ~Simulator() = default;

      /** Names of joints in the order of the state and the command */
      virtual const std::vector<std::string>& getJointNames() const = 0;

      /** Names of end effectors (contact frames) in the order of the contact flags */
      virtual const std::vector<std::string>& getEndEffectorNames() const = 0;

      /**
       * Terrain of the simulator scene in the world frame, it does not change. The controller and the observations
       * use it, so it has to be the same terrain that the robot walks on. The environment gives a clone to the
       * controller in every episode (clones of SegmentedPlanesTerrainModel share its data).
       */
      virtual const terrain_model::TerrainModel& getTerrain() const = 0;

      /** Places where episodes start (at least one), they do not change */
      virtual const std::vector<StartPlace>& getStartPlaces() const = 0;

      /**
       * Samples new physical parameters of the simulated robot and terrain from the nominal ones (domain
       * randomization with ranges of the simulator settings), they are used until the next call. The controller
       * keeps its nominal model. Call it before reset().
       * @param [in] uniform: random numbers, midpoints of the ranges for deterministic parameters
       */
      virtual void randomize(const UniformDistribution& uniform) = 0;

      /**
       * Puts the robot in the state: time, base pose and velocity (base frame), joint positions and velocities.
       * Contacts of the state are not used, they are computed by the simulator. External force is zero after it.
       */
      virtual void reset(const RobotState& state) = 0;

      /**
       * External force acting at the center of mass of the base in the world frame [N] (e.g. a push), it acts in
       * every step until it is changed or the robot is reset
       */
      virtual void setBaseExternalForce(const vector3_t& force) = 0;

      /**
       * Applies the joint command for the duration with the joint controller of the robot (joint torques and
       * feedback on the desired joint positions and velocities), simulation time grows by the duration.
       * @param [in] command: joint command of the LocomotionController
       * @param [in] duration: duration [s], positive
       */
      virtual void step(const JointCommand& command, ocs2::scalar_t duration) = 0;

      /** Current state with the contacts of the simulated contact sensors (contactsValid true) */
      virtual const RobotState& getState() const = 0;
  };

  /** Creates a new simulator, every environment has its own one */
  using SimulatorFactory = std::function<std::unique_ptr<Simulator>()>;
} // namespace legged_locomotion_rl

#endif
