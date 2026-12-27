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

#include <legged_locomotion_rl/core/TrainingSettings.hpp>

#include <filesystem>
#include <iostream>
#include <stdexcept>
#include <vector>

#include <boost/property_tree/info_parser.hpp>
#include <boost/property_tree/ptree.hpp>

#include <ocs2_core/misc/LoadData.h>

namespace legged_locomotion_rl
{
  using namespace ocs2;

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  void checkTrainingSettings(const TrainingSettings& settings)
  {
    if(settings.stepLimit == 0)
    {
      throw std::invalid_argument("[TrainingSettings]: Step limit has to be positive!");
    }
    if(settings.evaluationEpisodes == 0)
    {
      throw std::invalid_argument("[TrainingSettings]: Evaluation episodes have to be positive!");
    }
    if(settings.logInterval == 0)
    {
      throw std::invalid_argument("[TrainingSettings]: Log interval has to be positive!");
    }
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  TrainingSettings loadTrainingSettings(const std::string& filename, const std::string& fieldName, bool verbose)
  {
    boost::property_tree::ptree pt;
    boost::property_tree::read_info(filename, pt);

    if(verbose)
    {
      std::cerr << "\n #### Legged Locomotion RL Training Settings:";
      std::cerr << "\n #### =============================================================================\n";
    }

    TrainingSettings settings;

    // Every value is required
    const auto load = [&](const std::string& name, auto& value)
    {
      const std::string key = fieldName + "." + name;
      if(!pt.get_child_optional(key))
      {
        throw std::invalid_argument("[TrainingSettings]: " + key + " must be set!");
      }
      loadData::loadPtreeValue(pt, value, key, verbose);
    };

    load("stepLimit", settings.stepLimit);
    load("evaluationInterval", settings.evaluationInterval);
    load("evaluationEpisodes", settings.evaluationEpisodes);
    load("checkpointInterval", settings.checkpointInterval);
    load("logInterval", settings.logInterval);
    load("seed", settings.seed);
    load("mpcThreadNumber", settings.mpcThreadNumber);

    if(verbose)
    {
      std::cerr << " #### =============================================================================" <<
        std::endl;
    }

    checkTrainingSettings(settings);
    return settings;
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  std::string findUrdfFile(const std::string& directory)
  {
    if(!std::filesystem::is_directory(directory))
    {
      throw std::invalid_argument("[findUrdfFile]: " + directory + " is not a directory!");
    }
    std::vector<std::string> urdfFiles;
    for(const auto& entry: std::filesystem::directory_iterator(directory))
    {
      if(entry.is_regular_file() && entry.path().extension() == ".urdf")
      {
        urdfFiles.push_back(entry.path().string());
      }
    }
    if(urdfFiles.size() != 1)
    {
      throw std::invalid_argument("[findUrdfFile]: " + directory + " has to have one URDF file, it has "
        + std::to_string(urdfFiles.size()) + "!");
    }
    return urdfFiles.front();
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  legged_locomotion_controller::LocomotionController::Settings createControllerSettings(
    const std::string& mpcConfigDirectory, const std::string& wbcFile)
  {
    legged_locomotion_controller::LocomotionController::Settings settings;
    settings.taskFile = (std::filesystem::path(mpcConfigDirectory) / "task.info").string();
    settings.modelFile = (std::filesystem::path(mpcConfigDirectory) / "legged_model.info").string();
    settings.wbcFile = wbcFile;
    settings.urdfFile = findUrdfFile(mpcConfigDirectory);
    return settings;
  }

} // namespace legged_locomotion_rl
