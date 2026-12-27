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

#ifndef __SCALAR_LOGGER_RL_TOOLS_LEGGED_LOCOMOTION_RL__
#define __SCALAR_LOGGER_RL_TOOLS_LEGGED_LOCOMOTION_RL__

/**
 * Logger of the scalars of RLtools algorithms (e.g. "critic_loss" of SAC) for the training log: means of the
 * values of every topic since the last ScalarLog::takeMeans().
 *
 * Use devices::logging::ScalarLogger as the LOGGING type of the RLtools CPU device specification. Include this
 * file right after rl_tools/operations/cpu_mux.h, before the RLtools algorithms: their unqualified calls of
 * add_scalar, set_step and get_step find these operations only when they are declared before.
 */

#include <cstddef>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <utility>

#include <rl_tools/operations/cpu_mux.h>

namespace legged_locomotion_rl::rl_tools_training
{
  /** Sums of the values of every topic (thread safe, environments of the RLtools runner log in their threads) */
  class ScalarLog
  {
    public:

      void add(const std::string& topic, double value)
      {
        const std::lock_guard<std::mutex> lock(mutex_);
        auto& sum = sums_[topic];
        sum.first += value;
        ++sum.second;
      }

      /** Means of every logged topic since the previous call, the sums are cleared */
      std::map<std::string, double> takeMeans()
      {
        const std::lock_guard<std::mutex> lock(mutex_);
        std::map<std::string, double> means;
        for(const auto& [topic, sum]: sums_)
        {
          if(sum.second > 0) means[topic] = sum.first / static_cast<double>(sum.second);
        }
        sums_.clear();
        return means;
      }

    private:

      std::mutex mutex_;
      std::map<std::string, std::pair<double, size_t>> sums_;
  };
} // namespace legged_locomotion_rl::rl_tools_training

RL_TOOLS_NAMESPACE_WRAPPER_START
namespace rl_tools::devices::logging
{
  /** Logging type of the device, copies share the log */
  struct ScalarLogger: CPU
  {
    std::shared_ptr<legged_locomotion_rl::rl_tools_training::ScalarLog> log =
      std::make_shared<legged_locomotion_rl::rl_tools_training::ScalarLog>();
    size_t step = 0;
  };
} // namespace rl_tools::devices::logging

namespace rl_tools
{
  template <typename DEVICE>
  void set_step(DEVICE& device, devices::logging::ScalarLogger& logger, typename DEVICE::index_t step)
  {
    logger.step = static_cast<size_t>(step);
  }

  template <typename DEVICE>
  typename DEVICE::index_t get_step(DEVICE& device, devices::logging::ScalarLogger& logger)
  {
    return static_cast<typename DEVICE::index_t>(logger.step);
  }

  template <typename DEVICE, typename TOPIC, typename VALUE>
  void add_scalar(DEVICE& device, devices::logging::ScalarLogger& logger, const TOPIC topic, const VALUE value)
  {
    if(logger.log) logger.log->add(std::string(topic), static_cast<double>(value));
  }

  // Value is logged in steps divisible by the cadence (as by the RLtools loggers)
  template <typename DEVICE, typename TOPIC, typename VALUE, typename CADENCE>
  void add_scalar(DEVICE& device, devices::logging::ScalarLogger& logger, const TOPIC topic, const VALUE value,
    const CADENCE cadence)
  {
    if(cadence > 0 && logger.step % static_cast<size_t>(cadence) == 0)
    {
      add_scalar(device, logger, topic, value);
    }
  }
} // namespace rl_tools
RL_TOOLS_NAMESPACE_WRAPPER_END

#endif
