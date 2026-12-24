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

#ifndef __LEGGED_LOCOMOTION_ENVIRONMENT_RL_TOOLS_LEGGED_LOCOMOTION_RL__
#define __LEGGED_LOCOMOTION_ENVIRONMENT_RL_TOOLS_LEGGED_LOCOMOTION_RL__

/**
 * RLtools environment of the adaptive gait subsystem (LeggedEnvironment). Include it after the RLtools operations
 * (rl_tools/operations/cpu_mux.h), as the environments of RLtools.
 *
 * Robot state (MPC, WBC, simulator) can not be copied, so it lives in the LeggedEnvironment of the RLtools
 * environment and the RLtools state is only a step counter. It works with the off policy runner (every
 * environment is stepped by one thread at a time, states are not branched).
 *
 * RLtools allocates environments without constructors (::malloc) and makes more of them than it steps
 * (loop state, runner, evaluation), so the LeggedEnvironment is created at the first reset of the environment.
 * Settings and the simulator factory are taken from legged_locomotion_rl::environmentConfiguration(),
 * set it before the training loop is allocated.
 */

#include <memory>
#include <utility>

#include <rl_tools/rl/environments/environments.h>

#include <legged_locomotion_rl/core/Definitions.hpp>
#include <legged_locomotion_rl/core/LeggedEnvironment.hpp>
#include <legged_locomotion_rl/core/LeggedEnvironmentSettings.hpp>
#include <legged_locomotion_rl/core/Simulator.hpp>

namespace legged_locomotion_rl
{
  /** Settings of all environments of the training */
  struct EnvironmentConfiguration
  {
    LeggedEnvironmentSettings environmentSettings;
    legged_locomotion_controller::LocomotionController::Settings controllerSettings;
    SimulatorFactory simulatorFactory;
  };

  /** Configuration read by every environment at its first reset, set it once before training */
  inline EnvironmentConfiguration& environmentConfiguration()
  {
    static EnvironmentConfiguration configuration;
    return configuration;
  }

  namespace rl_tools_environment
  {
    template <typename T_T, typename T_TI>
    struct DefaultParameters
    {
      // Episode duration is EPISODE_STEP_LIMIT * decisionPeriod (e.g. 200 * 0.1 s = 20 s)
      static constexpr T_TI EPISODE_STEP_LIMIT = 200;
    };

    template <typename T_T, typename T_TI, typename T_PARAMETERS = DefaultParameters<T_T, T_TI>>
    struct Specification
    {
      using T = T_T;
      using TI = T_TI;
      using PARAMETERS = T_PARAMETERS;
    };

    // Robot state is in the LeggedEnvironment, this is only the step of the episode
    template <typename T_T, typename T_TI>
    struct State
    {
      using T = T_T;
      using TI = T_TI;
      static constexpr TI DIM = 1;
      TI step;
    };

    template <typename TI>
    struct Observation
    {
      static constexpr TI DIM = Definitions::OBSERVATION_DIM;
    };

    // Runtime settings are in the configuration (no parameters sampled by RLtools)
    struct Parameters {};
  } // namespace rl_tools_environment
} // namespace legged_locomotion_rl

RL_TOOLS_NAMESPACE_WRAPPER_START
namespace rl_tools::rl::environments
{
  template <typename T_SPEC>
  struct LeggedLocomotion: Environment<typename T_SPEC::T, typename T_SPEC::TI>
  {
    using SPEC = T_SPEC;
    using T = typename SPEC::T;
    using TI = typename SPEC::TI;
    using State = legged_locomotion_rl::rl_tools_environment::State<T, TI>;
    using Parameters = legged_locomotion_rl::rl_tools_environment::Parameters;
    using Observation = legged_locomotion_rl::rl_tools_environment::Observation<TI>;
    using ObservationPrivileged = Observation;
    static constexpr TI ACTION_DIM = legged_locomotion_rl::Definitions::ACTION_DIM;
    static constexpr TI EPISODE_STEP_LIMIT = SPEC::PARAMETERS::EPISODE_STEP_LIMIT;

    // Created at the first reset, owned by the environment (only trivial members, see the file comment)
    legged_locomotion_rl::LeggedEnvironment* environment;
  };
} // namespace rl_tools::rl::environments
RL_TOOLS_NAMESPACE_WRAPPER_END

RL_TOOLS_NAMESPACE_WRAPPER_START
namespace rl_tools
{
  namespace rl::environments::legged_locomotion
  {
    // Creates the LeggedEnvironment of the configuration if it does not exist yet
    template <typename SPEC>
    legged_locomotion_rl::LeggedEnvironment& getEnvironment(const LeggedLocomotion<SPEC>& env)
    {
      auto& environment = const_cast<LeggedLocomotion<SPEC>&>(env).environment;
      if(environment == nullptr)
      {
        const auto& configuration = legged_locomotion_rl::environmentConfiguration();
        if(!configuration.simulatorFactory)
        {
          throw std::runtime_error("[LeggedLocomotion]: Simulator factory of the environment configuration "
            "is not set!");
        }
        environment = new legged_locomotion_rl::LeggedEnvironment(configuration.environmentSettings,
          configuration.controllerSettings, configuration.simulatorFactory());
      }
      return *environment;
    }

    // Uniform distribution of RLtools for the reset of the LeggedEnvironment
    template <typename DEVICE, typename RNG>
    auto uniformDistribution(DEVICE& device, RNG& rng)
    {
      return [&device, &rng](ocs2::scalar_t minimum, ocs2::scalar_t maximum)
      {
        if(!(maximum > minimum)) return minimum;
        return static_cast<ocs2::scalar_t>(random::uniform_real_distribution(device.random, minimum, maximum, rng));
      };
    }
  } // namespace rl::environments::legged_locomotion

  template <typename DEVICE, typename SPEC>
  void malloc(DEVICE& device, rl::environments::LeggedLocomotion<SPEC>& env)
  {
    // Memory of the environment is not initialized
    env.environment = nullptr;
  }

  template <typename DEVICE, typename SPEC>
  void free(DEVICE& device, rl::environments::LeggedLocomotion<SPEC>& env)
  {
    delete env.environment;
    env.environment = nullptr;
  }

  template <typename DEVICE, typename SPEC>
  void init(DEVICE& device, rl::environments::LeggedLocomotion<SPEC>& env) {}

  template <typename DEVICE, typename SPEC, typename RNG>
  void sample_initial_parameters(DEVICE& device, const rl::environments::LeggedLocomotion<SPEC>& env,
    typename rl::environments::LeggedLocomotion<SPEC>::Parameters& parameters, RNG& rng) {}

  template <typename DEVICE, typename SPEC>
  void initial_parameters(DEVICE& device, const rl::environments::LeggedLocomotion<SPEC>& env,
    typename rl::environments::LeggedLocomotion<SPEC>::Parameters& parameters) {}

  template <typename DEVICE, typename SPEC, typename RNG>
  void sample_initial_state(DEVICE& device, const rl::environments::LeggedLocomotion<SPEC>& env,
    typename rl::environments::LeggedLocomotion<SPEC>::Parameters& parameters,
    typename rl::environments::LeggedLocomotion<SPEC>::State& state, RNG& rng)
  {
    auto& environment = rl::environments::legged_locomotion::getEnvironment(env);
    environment.reset(rl::environments::legged_locomotion::uniformDistribution(device, rng));
    state.step = 0;
  }

  template <typename DEVICE, typename SPEC>
  void initial_state(DEVICE& device, const rl::environments::LeggedLocomotion<SPEC>& env,
    typename rl::environments::LeggedLocomotion<SPEC>::Parameters& parameters,
    typename rl::environments::LeggedLocomotion<SPEC>::State& state)
  {
    // Deterministic: midpoints of the ranges (no noise, mean command)
    auto& environment = rl::environments::legged_locomotion::getEnvironment(env);
    environment.reset([](ocs2::scalar_t minimum, ocs2::scalar_t maximum) {return 0.5 * (minimum + maximum);});
    state.step = 0;
  }

  template <typename DEVICE, typename SPEC, typename ACTION_SPEC, typename RNG>
  typename SPEC::T step(DEVICE& device, const rl::environments::LeggedLocomotion<SPEC>& env,
    typename rl::environments::LeggedLocomotion<SPEC>::Parameters& parameters,
    const typename rl::environments::LeggedLocomotion<SPEC>::State& state, const Matrix<ACTION_SPEC>& action,
    typename rl::environments::LeggedLocomotion<SPEC>::State& next_state, RNG& rng)
  {
    using ENVIRONMENT = rl::environments::LeggedLocomotion<SPEC>;
    static_assert(ACTION_SPEC::ROWS == 1);
    static_assert(ACTION_SPEC::COLS == ENVIRONMENT::ACTION_DIM);

    auto& environment = rl::environments::legged_locomotion::getEnvironment(env);

    legged_locomotion_rl::LeggedEnvironment::Action environmentAction;
    for(typename SPEC::TI i = 0; i < ENVIRONMENT::ACTION_DIM; ++i)
    {
      environmentAction[i] = static_cast<ocs2::scalar_t>(get(action, 0, i));
    }
    // Pushes, command changes and observation noise of the step
    environment.step(environmentAction, rl::environments::legged_locomotion::uniformDistribution(device, rng));

    next_state.step = state.step + 1;
    return static_cast<typename SPEC::T>(environment.getSettings().decisionPeriod);
  }

  template <typename DEVICE, typename SPEC, typename ACTION_SPEC, typename RNG>
  typename SPEC::T reward(DEVICE& device, const rl::environments::LeggedLocomotion<SPEC>& env,
    typename rl::environments::LeggedLocomotion<SPEC>::Parameters& parameters,
    const typename rl::environments::LeggedLocomotion<SPEC>::State& state, const Matrix<ACTION_SPEC>& action,
    const typename rl::environments::LeggedLocomotion<SPEC>::State& next_state, RNG& rng)
  {
    return static_cast<typename SPEC::T>(rl::environments::legged_locomotion::getEnvironment(env).getReward());
  }

  template <typename DEVICE, typename SPEC, typename OBS_TYPE_SPEC, typename OBS_SPEC, typename RNG>
  void observe(DEVICE& device, const rl::environments::LeggedLocomotion<SPEC>& env,
    const typename rl::environments::LeggedLocomotion<SPEC>::Parameters& parameters,
    const typename rl::environments::LeggedLocomotion<SPEC>::State& state,
    const legged_locomotion_rl::rl_tools_environment::Observation<OBS_TYPE_SPEC>&, Matrix<OBS_SPEC>& observation,
    RNG& rng)
  {
    static_assert(OBS_SPEC::ROWS == 1);
    static_assert(OBS_SPEC::COLS == legged_locomotion_rl::Definitions::OBSERVATION_DIM);

    legged_locomotion_rl::LeggedEnvironment::Observation environmentObservation;
    rl::environments::legged_locomotion::getEnvironment(env).observe(environmentObservation);
    for(typename SPEC::TI i = 0; i < legged_locomotion_rl::Definitions::OBSERVATION_DIM; ++i)
    {
      set(observation, 0, i, static_cast<typename OBS_SPEC::T>(environmentObservation[i]));
    }
  }

  template <typename DEVICE, typename SPEC, typename RNG>
  bool terminated(DEVICE& device, const rl::environments::LeggedLocomotion<SPEC>& env,
    typename rl::environments::LeggedLocomotion<SPEC>::Parameters& parameters,
    const typename rl::environments::LeggedLocomotion<SPEC>::State& state, RNG& rng)
  {
    return rl::environments::legged_locomotion::getEnvironment(env).isTerminated();
  }
} // namespace rl_tools
RL_TOOLS_NAMESPACE_WRAPPER_END

#endif
