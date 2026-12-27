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

#ifndef __TRAINING_SETTINGS_CORE_LEGGED_LOCOMOTION_RL__
#define __TRAINING_SETTINGS_CORE_LEGGED_LOCOMOTION_RL__

#include <cstddef>
#include <string>

#include <legged_locomotion_controller/LocomotionController.hpp>

namespace legged_locomotion_rl
{
  /**
   * Runtime settings of the training (config/training.info). Sizes of the networks, of the replay buffer, the
   * number of parallel environments and the episode length are compile time parameters (CMake options of the
   * package).
   */
  struct TrainingSettings
  {
    // Steps of the training loop, one step is one decision of every training environment, positive
    size_t stepLimit = 1;

    // Evaluation of the deterministic policy (mean action, no exploration) every evaluationInterval steps and
    // after the last step, with evaluationEpisodes episodes (positive). 0: no evaluations
    size_t evaluationInterval = 0;
    size_t evaluationEpisodes = 1;

    // Actor checkpoint every checkpointInterval steps, 0: only the last checkpoint and the best one of
    // evaluations
    size_t checkpointInterval = 0;

    // Row of the training log (entropy coefficient, critic loss) every logInterval steps, positive
    size_t logInterval = 1;

    // Seed of the networks, the exploration and the training environments (evaluations have their own seeds)
    size_t seed = 0;

    // Threads of the MPC solver of every environment (LocomotionController::Settings::mpcThreadNumber),
    // 0: number of the task file
    size_t mpcThreadNumber = 0;
  };

  /**
   * Checks values of training settings, throws std::invalid_argument when they are invalid
   * @param [in] settings: training settings
   */
  void checkTrainingSettings(const TrainingSettings& settings);

  /**
   * Creates training settings, every value is required
   * @param [in] filename: file path with training settings
   * @param [in] fieldName: field where settings are defined
   * @param [in] verbose: verbose flag
   * @return TrainingSettings struct
   */
  TrainingSettings loadTrainingSettings(const std::string& filename,
    const std::string& fieldName = "training_settings", bool verbose = true);

  /**
   * The only URDF file (*.urdf) of a directory, e.g. of the MPC config directory
   * @param [in] directory: directory with one URDF file
   * @return path of the URDF file, throws std::invalid_argument when there is no URDF file or more than one
   */
  std::string findUrdfFile(const std::string& directory);

  /**
   * Settings of the LocomotionController with the files of a robot: task.info, legged_model.info and the only
   * URDF file of the MPC config directory, the WBC config file
   * @param [in] mpcConfigDirectory: MPC config directory
   * @param [in] wbcFile: WBC config file (legged_wbc.info)
   * @return settings of the controller (other values are defaults)
   */
  legged_locomotion_controller::LocomotionController::Settings createControllerSettings(
    const std::string& mpcConfigDirectory, const std::string& wbcFile);

} // namespace legged_locomotion_rl

#endif
