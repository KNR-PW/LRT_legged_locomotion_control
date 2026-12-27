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

#ifndef __SAC_TRAINING_RL_TOOLS_LEGGED_LOCOMOTION_RL__
#define __SAC_TRAINING_RL_TOOLS_LEGGED_LOCOMOTION_RL__

/**
 * SAC training (core loop of RLtools) of the LeggedLocomotion environment with logs, evaluations of the
 * deterministic policy and actor checkpoints in the training directory:
 *  - episodes.csv, evaluations.csv, training.csv (TrainingLog), scripts/plot_training.py makes plots of them,
 *  - checkpoints/step_<step>/actor.tar every checkpointInterval steps, checkpoints/best/actor.tar (evaluation with
 *    the highest mean reward, its step and reward in checkpoints/best/evaluation.txt), checkpoints/last/actor.tar,
 *  - observation_names.txt and action_names.txt: names of the inputs and outputs of the actor (one per line),
 *  - parameters.txt: compile time parameters of the training (networks, replay buffer, environments).
 *
 * The environment configuration (legged_locomotion_rl::environmentConfiguration()) has to be set before. Include
 * this file after the operations of the RLtools SAC loop core, the logging type of the device has to be
 * devices::logging::ScalarLogger (ScalarLogger.hpp, included right after rl_tools/operations/cpu_mux.h).
 */

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <string>
#include <thread>
#include <type_traits>
#include <vector>

#include <legged_locomotion_rl/core/LeggedEnvironment.hpp>
#include <legged_locomotion_rl/core/TrainingLog.hpp>
#include <legged_locomotion_rl/core/TrainingSettings.hpp>
#include <legged_locomotion_rl/rl_tools/ActorCheckpoint.hpp>
#include <legged_locomotion_rl/rl_tools/LeggedLocomotionEnvironment.hpp>
#include <legged_locomotion_rl/rl_tools/ScalarLogger.hpp>

namespace legged_locomotion_rl::rl_tools_training
{
  /**
   * Calls the function with every index in [0, number) in parallel threads (index 0 in the calling thread),
   * an exception of a call is thrown after all calls ended
   */
  template <typename FUNCTION>
  void parallelFor(size_t number, const FUNCTION& function)
  {
    std::vector<std::exception_ptr> errors(number);
    const auto call = [&](size_t i)
    {
      try
      {
        function(i);
      }
      catch(...)
      {
        errors[i] = std::current_exception();
      }
    };
    std::vector<std::thread> threads;
    for(size_t i = 1; i < number; ++i) threads.emplace_back(call, i);
    if(number > 0) call(0);
    for(auto& thread: threads) thread.join();
    for(const auto& error: errors)
    {
      if(error) std::rethrow_exception(error);
    }
  }

  /**
   * @tparam CONFIG: config of the RLtools SAC loop core (rl::algorithms::sac::loop::core::Config) with the
   *  LeggedLocomotion environment, its step limit has to be at least the step limit of the settings
   * @tparam DEVICE: RLtools device with the ScalarLogger
   */
  template <typename CONFIG, typename DEVICE>
  class SacTraining
  {
    public:

      using TI = typename CONFIG::TI;
      using T = typename CONFIG::TYPE_POLICY::DEFAULT;
      using ENVIRONMENT = typename CONFIG::ENVIRONMENT;
      using RNG = typename CONFIG::RNG;
      using LOOP_STATE = typename CONFIG::template State<CONFIG>;
      using ACTOR = typename CONFIG::NN::ACTOR_TYPE;

      static constexpr TI ENVIRONMENT_NUMBER = CONFIG::CORE_PARAMETERS::N_ENVIRONMENTS;

      // Evaluation environments run in parallel (as the training ones), one batch of observations
      using EVALUATION_ACTOR = ForwardActor<ACTOR, TI, ENVIRONMENT_NUMBER>;

      // Seed of the evaluation episode i: seed of the settings + EVALUATION_SEED_OFFSET + i (the same episodes in
      // every evaluation for a deterministic policy, other than the training episodes)
      static constexpr size_t EVALUATION_SEED_OFFSET = 1000000;

      static_assert(std::is_same_v<typename DEVICE::SPEC::LOGGING,
        RL_TOOLS_NAMESPACE_WRAPPER ::rl_tools::devices::logging::ScalarLogger>,
        "Logging type of the device has to be the ScalarLogger");
      static_assert(RL_TOOLS_NAMESPACE_WRAPPER ::rl_tools::get_last(typename EVALUATION_ACTOR::OUTPUT_SHAPE{})
        == ENVIRONMENT::ACTION_DIM,
        "Actor output has to be the action");

      /**
       * Allocates the training (networks are initialized with the seed of the settings), creates the log files
       * and the checkpoint directory in the training directory
       * @param [in] settings: training settings
       * @param [in] directory: existing directory of the training
       */
      SacTraining(TrainingSettings settings, std::string directory):
        settings_(std::move(settings)), directory_(std::move(directory)),
        log_(directory_, LeggedEnvironment::getRewardTermNames()), startTime_(std::chrono::steady_clock::now())
      {
        namespace rlt = RL_TOOLS_NAMESPACE_WRAPPER ::rl_tools;
        checkTrainingSettings(settings_);
        if(settings_.stepLimit > CONFIG::CORE_PARAMETERS::STEP_LIMIT)
        {
          throw std::invalid_argument("[SacTraining]: Step limit of the settings is greater than the step limit of "
            "the loop config!");
        }
        std::filesystem::create_directories(std::filesystem::path(directory_) / "checkpoints");

        rlt::malloc(device_);
        rlt::init(device_);
        rlt::malloc(device_, ts_);
        rlt::init(device_, ts_, static_cast<TI>(settings_.seed));

        for(TI i = 0; i < ENVIRONMENT_NUMBER; ++i)
        {
          rlt::malloc(device_, evaluationEnvironments_[i]);
          rlt::init(device_, evaluationEnvironments_[i]);
          rlt::malloc(device_, evaluationRngs_[i]);
        }
        rlt::malloc(device_, evaluationActor_);
        rlt::malloc(device_, evaluationBuffer_);
        rlt::malloc(device_, evaluationInput_);
        rlt::malloc(device_, evaluationOutput_);
        rlt::malloc(device_, evaluationObservations_);
        rlt::malloc(device_, evaluationActions_);
        rlt::malloc(device_, actorRng_);
        rlt::init(device_, actorRng_, static_cast<TI>(settings_.seed));
        allocated_ = true;

        // Names of the policy inputs and outputs of the robot (environment of the evaluations, not reset)
        const LeggedEnvironment& environment =
          rlt::rl::environments::legged_locomotion::getEnvironment(evaluationEnvironments_[0]);
        writeLines("observation_names.txt", environment.getObservationNames());
        writeLines("action_names.txt", environment.getActionNames());
        writeParameters();
      }

      ~SacTraining()
      {
        namespace rlt = RL_TOOLS_NAMESPACE_WRAPPER ::rl_tools;
        if(!allocated_) return;
        // Free of the off policy runner does not free its environments (MPC, WBC and simulators)
        for(TI i = 0; i < ENVIRONMENT_NUMBER; ++i)
        {
          rlt::free(device_, rlt::get(ts_.off_policy_runner.envs, 0, i));
          rlt::free(device_, evaluationEnvironments_[i]);
          rlt::free(device_, evaluationRngs_[i]);
        }
        rlt::free(device_, evaluationActor_);
        rlt::free(device_, evaluationBuffer_);
        rlt::free(device_, evaluationInput_);
        rlt::free(device_, evaluationOutput_);
        rlt::free(device_, evaluationObservations_);
        rlt::free(device_, evaluationActions_);
        rlt::free(device_, actorRng_);
        rlt::free(device_, ts_);
      }

      SacTraining(const SacTraining&) = delete;
      SacTraining& operator=(const SacTraining&) = delete;

      /**
       * Training until the step limit of the settings: logs, evaluations and checkpoints in their intervals, then
       * the last evaluation (if evaluations are on and the last step had none) and the last checkpoint
       */
      void run()
      {
        namespace rlt = RL_TOOLS_NAMESPACE_WRAPPER ::rl_tools;
        bool evaluated = false;
        while(static_cast<size_t>(ts_.step) < settings_.stepLimit)
        {
          // After the warmup (random actions) the runner of RLtools ends all episodes before the first step of
          // the policy, they are logged as truncated (not terminated)
          if(ts_.step > 0 && ts_.step == CONFIG::CORE_PARAMETERS::N_WARMUP_STEPS)
          {
            logRunningEpisodes(static_cast<size_t>(ts_.step));
          }

          // Steps every training environment once (in parallel threads), then trains the networks
          rlt::step(device_, ts_);
          const size_t step = static_cast<size_t>(ts_.step);
          logEndedEpisodes(step);

          if(step % settings_.logInterval == 0)
          {
            logTraining(step);
          }
          evaluated = false;
          if(settings_.evaluationInterval > 0 && step % settings_.evaluationInterval == 0)
          {
            evaluate(step);
            evaluated = true;
          }
          if(settings_.checkpointInterval > 0 && step % settings_.checkpointInterval == 0)
          {
            saveCheckpoint(getStepName(step));
          }
        }

        const size_t step = static_cast<size_t>(ts_.step);
        if(settings_.evaluationInterval > 0 && !evaluated)
        {
          evaluate(step);
        }
        saveCheckpoint("last");
        std::cout << "[SacTraining]: Training ended after " << step << " steps, " << trainingEpisodes_
          << " episodes, " << std::fixed << std::setprecision(0) << getWallTime() << " s" << std::endl;
      }

      /** Mean reward of the best evaluation, nan without evaluations */
      double getBestEvaluationReward() const { return bestEvaluationReward_; }

      /** Ended training episodes */
      size_t getTrainingEpisodes() const { return trainingEpisodes_; }

      /** Mean reward of the evaluation episodes, also the next evaluation of run() */
      double evaluate(size_t step)
      {
        namespace rlt = RL_TOOLS_NAMESPACE_WRAPPER ::rl_tools;
        using OBSERVATION = typename ENVIRONMENT::Observation;
        rlt::copy(device_, device_, ts_.actor_critic.actor, evaluationActor_);
        const rlt::Mode<rlt::mode::Evaluation<>> mode;

        const size_t episodes = settings_.evaluationEpisodes;
        double rewardSum = 0.0;
        size_t terminations = 0;
        for(size_t first = 0; first < episodes; first += ENVIRONMENT_NUMBER)
        {
          const size_t number = std::min<size_t>(ENVIRONMENT_NUMBER, episodes - first);
          std::vector<char> ended(number, 0);

          parallelFor(number, [&](size_t i)
          {
            rlt::init(device_, evaluationRngs_[i], static_cast<TI>(settings_.seed + EVALUATION_SEED_OFFSET
              + first + i));
            rlt::sample_initial_state(device_, evaluationEnvironments_[i], evaluationParameters_[i],
              evaluationStates_[i], evaluationRngs_[i]);
          });

          for(TI k = 0; k < ENVIRONMENT::EPISODE_STEP_LIMIT; ++k)
          {
            if(std::all_of(ended.begin(), ended.end(), [](char value) {return value != 0;})) break;

            // Observations of all environments as one batch of the actor (ended environments give zeros)
            rlt::set_all(device_, evaluationInput_, static_cast<T>(0));
            for(size_t i = 0; i < number; ++i)
            {
              if(ended[i]) continue;
              auto observation = rlt::row(device_, evaluationObservations_, static_cast<TI>(i));
              rlt::observe(device_, evaluationEnvironments_[i], evaluationParameters_[i], evaluationStates_[i],
                OBSERVATION{}, observation, evaluationRngs_[i]);
              for(TI j = 0; j < OBSERVATION::DIM; ++j)
              {
                rlt::set(device_, evaluationInput_, rlt::get(evaluationObservations_, static_cast<TI>(i), j),
                  static_cast<TI>(0), static_cast<TI>(i), j);
              }
            }
            rlt::evaluate(device_, evaluationActor_, evaluationInput_, evaluationOutput_, evaluationBuffer_,
              actorRng_, mode);
            for(size_t i = 0; i < number; ++i)
            {
              for(TI j = 0; j < ENVIRONMENT::ACTION_DIM; ++j)
              {
                rlt::set(evaluationActions_, static_cast<TI>(i), j, rlt::get(device_, evaluationOutput_,
                  static_cast<TI>(0), static_cast<TI>(i), j));
              }
            }

            parallelFor(number, [&](size_t i)
            {
              if(ended[i]) return;
              typename ENVIRONMENT::State nextState;
              const auto action = rlt::row(device_, evaluationActions_, static_cast<TI>(i));
              rlt::step(device_, evaluationEnvironments_[i], evaluationParameters_[i], evaluationStates_[i],
                action, nextState, evaluationRngs_[i]);
              evaluationStates_[i] = nextState;
              if(rlt::terminated(device_, evaluationEnvironments_[i], evaluationParameters_[i], nextState,
                evaluationRngs_[i]))
              {
                ended[i] = 1;
              }
            });
          }

          for(size_t i = 0; i < number; ++i)
          {
            const auto& statistics = evaluationEnvironments_[i].environment->getEpisodeStatistics();
            log_.addEvaluationEpisode(step, first + i, getWallTime(), statistics);
            rewardSum += statistics.reward;
            if(statistics.terminated) ++terminations;
          }
        }

        const double meanReward = rewardSum / static_cast<double>(episodes);
        std::cout << "[SacTraining]: Evaluation at step " << step << ": mean reward " << std::setprecision(4)
          << meanReward << ", terminated " << terminations << " of " << episodes << " episodes" << std::endl;

        if(std::isnan(bestEvaluationReward_) || meanReward > bestEvaluationReward_)
        {
          bestEvaluationReward_ = meanReward;
          saveCheckpoint("best");
          std::ofstream file(std::filesystem::path(directory_) / "checkpoints" / "best" / "evaluation.txt");
          file << "step " << step << "\nmean_reward " << std::setprecision(10) << meanReward << "\n";
        }
        return meanReward;
      }

    private:

      // Name of a step checkpoint (sorted by name)
      static std::string getStepName(size_t step)
      {
        char name[32];
        std::snprintf(name, sizeof(name), "step_%09zu", step);
        return name;
      }

      double getWallTime() const
      {
        return std::chrono::duration<double>(std::chrono::steady_clock::now() - startTime_).count();
      }

      template <typename NAMES>
      void writeLines(const std::string& name, const NAMES& lines) const
      {
        std::ofstream file(std::filesystem::path(directory_) / name);
        for(const auto& line: lines) file << line << "\n";
      }

      void writeParameters() const
      {
        using PARAMETERS = typename CONFIG::CORE_PARAMETERS;
        using SAC_PARAMETERS = typename PARAMETERS::SAC_PARAMETERS;
        std::ofstream file(std::filesystem::path(directory_) / "parameters.txt");
        file << "environments " << ENVIRONMENT_NUMBER << "\n"
          << "episode_step_limit " << ENVIRONMENT::EPISODE_STEP_LIMIT << "\n"
          << "replay_buffer_capacity_per_environment " << PARAMETERS::REPLAY_BUFFER_CAP << "\n"
          << "actor_layers " << PARAMETERS::ACTOR_NUM_LAYERS << "\n"
          << "actor_hidden_dim " << PARAMETERS::ACTOR_HIDDEN_DIM << "\n"
          << "critic_layers " << PARAMETERS::CRITIC_NUM_LAYERS << "\n"
          << "critic_hidden_dim " << PARAMETERS::CRITIC_HIDDEN_DIM << "\n"
          << "warmup_steps " << PARAMETERS::N_WARMUP_STEPS << "\n"
          << "actor_batch_size " << SAC_PARAMETERS::ACTOR_BATCH_SIZE << "\n"
          << "critic_batch_size " << SAC_PARAMETERS::CRITIC_BATCH_SIZE << "\n"
          << "gamma " << SAC_PARAMETERS::GAMMA << "\n"
          << "observation_dim " << ENVIRONMENT::Observation::DIM << "\n"
          << "action_dim " << ENVIRONMENT::ACTION_DIM << "\n";
      }

      // Episodes of the training environments ended in this step (reset in the next step)
      void logEndedEpisodes(size_t step)
      {
        namespace rlt = RL_TOOLS_NAMESPACE_WRAPPER ::rl_tools;
        for(TI i = 0; i < ENVIRONMENT_NUMBER; ++i)
        {
          const auto* environment = rlt::get(ts_.off_policy_runner.envs, 0, i).environment;
          if(environment != nullptr && rlt::get(ts_.off_policy_runner.truncated, 0, i))
          {
            logTrainingEpisode(step, i, environment->getEpisodeStatistics());
          }
        }
      }

      // Episodes of the training environments that did not end (truncated by the runner in the next step)
      void logRunningEpisodes(size_t step)
      {
        namespace rlt = RL_TOOLS_NAMESPACE_WRAPPER ::rl_tools;
        for(TI i = 0; i < ENVIRONMENT_NUMBER; ++i)
        {
          const auto* environment = rlt::get(ts_.off_policy_runner.envs, 0, i).environment;
          if(environment != nullptr && !rlt::get(ts_.off_policy_runner.truncated, 0, i)
            && environment->getEpisodeStatistics().decisions > 0)
          {
            logTrainingEpisode(step, i, environment->getEpisodeStatistics());
          }
        }
      }

      void logTrainingEpisode(size_t step, TI environment, const LeggedEnvironment::EpisodeStatistics& statistics)
      {
        log_.addTrainingEpisode(step, static_cast<size_t>(environment), getWallTime(), statistics);
        ++trainingEpisodes_;
        recentRewardSum_ += statistics.reward;
        recentDecisionSum_ += statistics.decisions;
        ++recentEpisodes_;
      }

      void logTraining(size_t step)
      {
        namespace rlt = RL_TOOLS_NAMESPACE_WRAPPER ::rl_tools;
        TrainingLog::TrainingRow row;
        row.step = step;
        row.decisions = step * ENVIRONMENT_NUMBER;
        row.wallTime = getWallTime();
        row.episodes = trainingEpisodes_;
        const auto& logAlpha = rlt::get_last_layer(ts_.actor_critic.actor).log_alpha.parameters;
        row.entropyCoefficient = std::exp(static_cast<double>(rlt::get(device_, logAlpha, 0)));
        const auto means = device_.logger.log->takeMeans();
        const auto mean = [&means](const std::string& topic)
        {
          const auto value = means.find(topic);
          return value == means.end() ? std::numeric_limits<double>::quiet_NaN() : value->second;
        };
        row.criticLoss = mean("critic_loss");
        row.criticValue = mean("critic_value");
        row.criticGradientNorm = mean("critic_gradient_norm");
        log_.addTrainingRow(row);

        // Progress: episodes ended since the previous row, time to the end at the speed of the training so far
        const double remaining = row.wallTime / static_cast<double>(step)
          * static_cast<double>(settings_.stepLimit - step);
        std::cout << "[SacTraining]: step " << step << "/" << settings_.stepLimit << ", episodes "
          << trainingEpisodes_;
        if(recentEpisodes_ > 0)
        {
          std::cout << ", last " << recentEpisodes_ << ": mean reward " << std::setprecision(4)
            << recentRewardSum_ / static_cast<double>(recentEpisodes_) << ", mean decisions "
            << static_cast<double>(recentDecisionSum_) / static_cast<double>(recentEpisodes_);
        }
        std::cout << ", entropy coefficient " << std::setprecision(3) << row.entropyCoefficient << ", "
          << std::fixed << std::setprecision(0) << row.wallTime << " s, about " << remaining << " s left"
          << std::defaultfloat << std::endl;
        recentRewardSum_ = 0.0;
        recentDecisionSum_ = 0;
        recentEpisodes_ = 0;
      }

      void saveCheckpoint(const std::string& name)
      {
        const auto checkpointDirectory = std::filesystem::path(directory_) / "checkpoints" / name;
        std::filesystem::create_directories(checkpointDirectory);
        saveActor(device_, ts_.actor_critic.actor, (checkpointDirectory / "actor.tar").string());
      }

      const TrainingSettings settings_;
      const std::string directory_;
      TrainingLog log_;
      const std::chrono::steady_clock::time_point startTime_;

      DEVICE device_;
      LOOP_STATE ts_;
      bool allocated_ = false;

      std::array<ENVIRONMENT, ENVIRONMENT_NUMBER> evaluationEnvironments_;
      std::array<typename ENVIRONMENT::Parameters, ENVIRONMENT_NUMBER> evaluationParameters_;
      std::array<typename ENVIRONMENT::State, ENVIRONMENT_NUMBER> evaluationStates_;
      std::array<RNG, ENVIRONMENT_NUMBER> evaluationRngs_;
      EVALUATION_ACTOR evaluationActor_;
      typename EVALUATION_ACTOR::template Buffer<true> evaluationBuffer_;
      RL_TOOLS_NAMESPACE_WRAPPER ::rl_tools::Tensor<RL_TOOLS_NAMESPACE_WRAPPER ::rl_tools::tensor::Specification<T, TI,
        typename EVALUATION_ACTOR::INPUT_SHAPE, true>> evaluationInput_;
      RL_TOOLS_NAMESPACE_WRAPPER ::rl_tools::Tensor<RL_TOOLS_NAMESPACE_WRAPPER ::rl_tools::tensor::Specification<T, TI,
        typename EVALUATION_ACTOR::OUTPUT_SHAPE, true>> evaluationOutput_;
      RL_TOOLS_NAMESPACE_WRAPPER ::rl_tools::Matrix<RL_TOOLS_NAMESPACE_WRAPPER ::rl_tools::matrix::Specification<T, TI,
        ENVIRONMENT_NUMBER, ENVIRONMENT::Observation::DIM>> evaluationObservations_;
      RL_TOOLS_NAMESPACE_WRAPPER ::rl_tools::Matrix<RL_TOOLS_NAMESPACE_WRAPPER ::rl_tools::matrix::Specification<T, TI,
        ENVIRONMENT_NUMBER, ENVIRONMENT::ACTION_DIM>> evaluationActions_;
      RNG actorRng_;

      size_t trainingEpisodes_ = 0;
      double recentRewardSum_ = 0.0;
      size_t recentDecisionSum_ = 0;
      size_t recentEpisodes_ = 0;
      double bestEvaluationReward_ = std::numeric_limits<double>::quiet_NaN();
  };
} // namespace legged_locomotion_rl::rl_tools_training

#endif
