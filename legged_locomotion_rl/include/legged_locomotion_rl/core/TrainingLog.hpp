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

#ifndef __TRAINING_LOG_CORE_LEGGED_LOCOMOTION_RL__
#define __TRAINING_LOG_CORE_LEGGED_LOCOMOTION_RL__

#include <cstddef>
#include <fstream>
#include <limits>
#include <string>

#include <legged_locomotion_rl/core/LeggedEnvironment.hpp>

namespace legged_locomotion_rl
{
  /**
   * CSV files of a training in its directory (scripts/plot_training.py makes plots of them), every row is written
   * at once (the files are complete when the training stops):
   *  - episodes.csv: ended episodes of the training environments,
   *  - evaluations.csv: episodes of evaluations of the deterministic policy,
   *  - training.csv: progress of the training (learning values of the algorithm).
   *
   * Episode columns: step (training loop step at the end of the episode), environment (index of the training
   * environment) or episode (index in the evaluation), wall_time [s], start_place, decisions, reward (sum of the
   * episode), reward_<term> (sums of the reward terms, LeggedEnvironment::getRewardTermNames()), mpc_divergences,
   * linear_velocity_error [m/s] and angular_velocity_error [rad/s] (means of the base velocity error norms),
   * terminated (1: fall or controller failure, 0: time limit), termination_reason.
   *
   * Training columns: step, decisions (of all training environments), wall_time [s], episodes (ended training
   * episodes), entropy_coefficient, critic_loss, critic_value, critic_gradient_norm (means since the previous row,
   * nan: not computed in the interval).
   */
  class TrainingLog
  {
    public:

      using EpisodeStatistics = LeggedEnvironment::EpisodeStatistics;

      /** Values of a row of training.csv */
      struct TrainingRow
      {
        size_t step = 0;
        size_t decisions = 0;
        double wallTime = 0.0;
        size_t episodes = 0;
        double entropyCoefficient = std::numeric_limits<double>::quiet_NaN();
        double criticLoss = std::numeric_limits<double>::quiet_NaN();
        double criticValue = std::numeric_limits<double>::quiet_NaN();
        double criticGradientNorm = std::numeric_limits<double>::quiet_NaN();
      };

      /**
       * Creates the files with their headers in an existing directory
       * @param [in] directory: directory of the training
       * @param [in] rewardTermNames: names of the reward terms
       */
      TrainingLog(const std::string& directory, const LeggedEnvironment::RewardTermNames& rewardTermNames);

      /** Ended episode of a training environment */
      void addTrainingEpisode(size_t step, size_t environment, double wallTime, const EpisodeStatistics& statistics);

      /** Episode of an evaluation */
      void addEvaluationEpisode(size_t step, size_t episode, double wallTime, const EpisodeStatistics& statistics);

      void addTrainingRow(const TrainingRow& row);

      /** Text of a CSV field: in quotes (doubled inside) if it has a comma, a quote or a line break */
      static std::string toCsvField(const std::string& text);

    private:

      void writeEpisode(std::ofstream& file, size_t step, size_t index, double wallTime,
        const EpisodeStatistics& statistics);

      std::ofstream episodesFile_;
      std::ofstream evaluationsFile_;
      std::ofstream trainingFile_;
  };

} // namespace legged_locomotion_rl

#endif
