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

#include <legged_locomotion_rl/core/TrainingLog.hpp>

#include <filesystem>
#include <iomanip>
#include <stdexcept>

namespace legged_locomotion_rl
{
  namespace
  {
    std::ofstream openFile(const std::string& directory, const std::string& name)
    {
      const std::string path = (std::filesystem::path(directory) / name).string();
      std::ofstream file(path);
      if(!file)
      {
        throw std::runtime_error("[TrainingLog]: File " + path + " can not be created!");
      }
      // Enough digits to read the same values back
      file << std::setprecision(10);
      return file;
    }

    std::string episodeHeader(const std::string& indexName, const LeggedEnvironment::RewardTermNames& names)
    {
      std::string header = "step," + indexName + ",wall_time,start_place,decisions,reward";
      for(const auto& name: names) header += ",reward_" + name;
      header += ",mpc_divergences,linear_velocity_error,angular_velocity_error,terminated,termination_reason";
      return header;
    }
  } // namespace

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  TrainingLog::TrainingLog(const std::string& directory, const LeggedEnvironment::RewardTermNames& rewardTermNames):
    episodesFile_(openFile(directory, "episodes.csv")),
    evaluationsFile_(openFile(directory, "evaluations.csv")),
    trainingFile_(openFile(directory, "training.csv"))
  {
    episodesFile_ << episodeHeader("environment", rewardTermNames) << std::endl;
    evaluationsFile_ << episodeHeader("episode", rewardTermNames) << std::endl;
    trainingFile_ << "step,decisions,wall_time,episodes,entropy_coefficient,critic_loss,critic_value,"
      "critic_gradient_norm" << std::endl;
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  void TrainingLog::addTrainingEpisode(size_t step, size_t environment, double wallTime,
    const EpisodeStatistics& statistics)
  {
    writeEpisode(episodesFile_, step, environment, wallTime, statistics);
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  void TrainingLog::addEvaluationEpisode(size_t step, size_t episode, double wallTime,
    const EpisodeStatistics& statistics)
  {
    writeEpisode(evaluationsFile_, step, episode, wallTime, statistics);
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  void TrainingLog::addTrainingRow(const TrainingRow& row)
  {
    trainingFile_ << row.step << "," << row.decisions << "," << row.wallTime << "," << row.episodes << ","
      << row.entropyCoefficient << "," << row.criticLoss << "," << row.criticValue << ","
      << row.criticGradientNorm << std::endl;
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  std::string TrainingLog::toCsvField(const std::string& text)
  {
    if(text.find_first_of(",\"\n\r") == std::string::npos)
    {
      return text;
    }
    std::string field = "\"";
    for(const char character: text)
    {
      if(character == '"') field += '"';
      field += character;
    }
    return field + "\"";
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  void TrainingLog::writeEpisode(std::ofstream& file, size_t step, size_t index, double wallTime,
    const EpisodeStatistics& statistics)
  {
    file << step << "," << index << "," << wallTime << "," << toCsvField(statistics.startPlace) << ","
      << statistics.decisions << "," << statistics.reward;
    for(const auto term: statistics.rewardTerms) file << "," << term;
    file << "," << statistics.mpcDivergences << "," << statistics.linearVelocityError << ","
      << statistics.angularVelocityError << "," << (statistics.terminated ? 1 : 0) << ","
      << toCsvField(statistics.terminationReason) << std::endl;
  }

} // namespace legged_locomotion_rl
