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

#ifndef __SAC_TRAINING_CONFIG_RL_TOOLS_LEGGED_LOCOMOTION_RL__
#define __SAC_TRAINING_CONFIG_RL_TOOLS_LEGGED_LOCOMOTION_RL__

/**
 * Types of the SAC training of the LeggedLocomotion environment (RLtools headers in the order they need) with
 * the compile time parameters: SacTrainingTypes<...>::DEVICE, ::CONFIG (core loop config) and ::TRAINING
 * (SacTraining). Include it as the first RLtools header of an executable.
 */

#include <limits>

#include <rl_tools/operations/cpu_mux.h>
// Operations of the logger have to be declared before the RLtools algorithms
#include <legged_locomotion_rl/rl_tools/ScalarLogger.hpp>
// Needed by the off policy runner header (execution hints of the device)
#include <rl_tools/numeric_types/categories.h>
#include <rl_tools/numeric_types/policy.h>
#include <rl_tools/rl/components/off_policy_runner/off_policy_runner.h>

#include <rl_tools/nn/optimizers/adam/instance/operations_generic.h>
#include <rl_tools/nn/operations_cpu_mux.h>
#include <rl_tools/nn/layers/sample_and_squash/operations_generic.h>
#include <rl_tools/nn_models/mlp/operations_generic.h>
#include <rl_tools/nn_models/sequential/operations_generic.h>
#include <rl_tools/nn/optimizers/adam/operations_generic.h>

// Environment operations are needed by the off policy runner operations included afterwards (generic ones of
// RLtools for the operations the environment does not have, e.g. log_reward)
#include <legged_locomotion_rl/rl_tools/LeggedLocomotionEnvironment.hpp>
#include <rl_tools/rl/environments/operations_generic.h>

#include <rl_tools/rl/algorithms/sac/loop/core/config.h>
#include <rl_tools/rl/algorithms/sac/loop/core/operations_generic.h>

#include <legged_locomotion_rl/rl_tools/SacTraining.hpp>

namespace legged_locomotion_rl::rl_tools_training
{
  namespace rlt = RL_TOOLS_NAMESPACE_WRAPPER ::rl_tools;

  /**
   * Compile time parameters of the training
   * @tparam T_ENVIRONMENT_NUMBER: environments of the training (and of evaluations) stepped in parallel threads
   * @tparam T_EPISODE_STEP_LIMIT: decisions of an episode (time limit, e.g. 200 * 0.1 s = 20 s)
   * @tparam T_REPLAY_BUFFER_CAPACITY: transitions in the replay buffer of every environment
   * @tparam T_HIDDEN_DIM: width of the hidden layers of the actor and the critics
   * @tparam T_LAYER_NUMBER: layers of the actor and the critics (with the output layer, RLtools MLP NUM_LAYERS)
   * @tparam T_BATCH_SIZE: batch of transitions of every training step of the actor and the critics
   * @tparam T_WARMUP_STEPS: steps of every environment with uniform random actions before the policy acts and is
   *  trained, at least the batch size
   */
  template <size_t T_ENVIRONMENT_NUMBER, size_t T_EPISODE_STEP_LIMIT, size_t T_REPLAY_BUFFER_CAPACITY,
    size_t T_HIDDEN_DIM, size_t T_LAYER_NUMBER, size_t T_BATCH_SIZE, size_t T_WARMUP_STEPS>
  struct SacTrainingTypes
  {
    static_assert(T_ENVIRONMENT_NUMBER > 0);
    static_assert(T_WARMUP_STEPS >= T_BATCH_SIZE, "Warmup steps have to fill a batch");

    using DEVICE_SPEC_BASE = rlt::devices::cpu::Specification<rlt::devices::math::CPU, rlt::devices::random::CPU,
      rlt::devices::logging::ScalarLogger>;
    using TI = typename rlt::devices::DEVICE_FACTORY<DEVICE_SPEC_BASE>::index_t;

    // Environments of the off policy runner are stepped in their threads
    struct RUNNER_EXECUTION_HINTS: rlt::rl::components::off_policy_runner::ExecutionHints<TI, T_ENVIRONMENT_NUMBER> {};
    struct DEVICE_SPEC: DEVICE_SPEC_BASE
    {
      using EXECUTION_HINTS = RUNNER_EXECUTION_HINTS;
    };
    using DEVICE = rlt::devices::DEVICE_FACTORY<DEVICE_SPEC>;
    using RNG = typename DEVICE::SPEC::RANDOM::template ENGINE<>;
    using T = float;
    using TYPE_POLICY = rlt::numeric_types::Policy<T>;

    struct ENVIRONMENT_PARAMETERS
    {
      static constexpr TI EPISODE_STEP_LIMIT = T_EPISODE_STEP_LIMIT;
    };
    using ENVIRONMENT_SPEC = rl_tools_environment::Specification<T, TI, ENVIRONMENT_PARAMETERS>;
    using ENVIRONMENT = rlt::rl::environments::LeggedLocomotion<ENVIRONMENT_SPEC>;

    using DEFAULT_PARAMETERS = rlt::rl::algorithms::sac::loop::core::DefaultParameters<TYPE_POLICY, TI, ENVIRONMENT>;
    struct BATCH_SAC_PARAMETERS: DEFAULT_PARAMETERS::SAC_PARAMETERS
    {
      static constexpr TI ACTOR_BATCH_SIZE = T_BATCH_SIZE;
      static constexpr TI CRITIC_BATCH_SIZE = T_BATCH_SIZE;
    };
    struct PARAMETERS: DEFAULT_PARAMETERS
    {
      using SAC_PARAMETERS = BATCH_SAC_PARAMETERS;
      static constexpr TI N_ENVIRONMENTS = T_ENVIRONMENT_NUMBER;
      // Steps are limited by the training settings
      static constexpr TI STEP_LIMIT = std::numeric_limits<TI>::max();
      static constexpr TI REPLAY_BUFFER_CAP = T_REPLAY_BUFFER_CAPACITY;
      static constexpr TI N_WARMUP_STEPS = T_WARMUP_STEPS;
      static constexpr TI N_WARMUP_STEPS_CRITIC = T_WARMUP_STEPS;
      static constexpr TI N_WARMUP_STEPS_ACTOR = T_WARMUP_STEPS;
      static constexpr TI ACTOR_NUM_LAYERS = T_LAYER_NUMBER;
      static constexpr TI ACTOR_HIDDEN_DIM = T_HIDDEN_DIM;
      static constexpr TI CRITIC_NUM_LAYERS = T_LAYER_NUMBER;
      static constexpr TI CRITIC_HIDDEN_DIM = T_HIDDEN_DIM;
    };
    using CONFIG = rlt::rl::algorithms::sac::loop::core::Config<TYPE_POLICY, TI, RNG, ENVIRONMENT, PARAMETERS>;
    using TRAINING = SacTraining<CONFIG, DEVICE>;
  };
} // namespace legged_locomotion_rl::rl_tools_training

#endif
