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

#ifndef __ACTOR_CHECKPOINT_RL_TOOLS_LEGGED_LOCOMOTION_RL__
#define __ACTOR_CHECKPOINT_RL_TOOLS_LEGGED_LOCOMOTION_RL__

/**
 * Checkpoints of actors (policies) of RLtools as tar files (persist backend of RLtools without HDF5): the group
 * "actor" has the parameters of the actor of batch size one, forward only, as the checkpoints of the RLtools loop.
 * Include it after the RLtools operations of the actor model (e.g. of the SAC loop).
 */

#include <fstream>
#include <iterator>
#include <stdexcept>
#include <string>
#include <vector>

#include <rl_tools/persist/backends/tar/operations_cpu.h>
#include <rl_tools/nn/optimizers/adam/instance/persist.h>
#include <rl_tools/nn/parameters/persist.h>
#include <rl_tools/nn/layers/dense/persist.h>
#include <rl_tools/nn/layers/sample_and_squash/persist.h>
#include <rl_tools/nn_models/mlp/persist.h>
#include <rl_tools/nn_models/sequential/persist.h>

namespace legged_locomotion_rl::rl_tools_training
{
  /** Forward only actor (inference) of an actor type with the batch size, e.g. of a policy on the robot */
  template <typename ACTOR, typename TI, TI BATCH_SIZE = 1>
  using ForwardActor = typename ACTOR::template CHANGE_BATCH_SIZE<TI, BATCH_SIZE>::template CHANGE_CAPABILITY<
    RL_TOOLS_NAMESPACE_WRAPPER ::rl_tools::nn::capability::Forward<true>>;

  /**
   * Saves the parameters of an actor
   * @param [in] device: RLtools device
   * @param [in] actor: actor (any batch size and capability)
   * @param [in] file: tar file, its directory has to exist
   */
  template <typename DEVICE, typename ACTOR>
  void saveActor(DEVICE& device, ACTOR& actor, const std::string& file)
  {
    namespace rlt = RL_TOOLS_NAMESPACE_WRAPPER ::rl_tools;
    using TI = typename DEVICE::index_t;
    using WRITER = rlt::persist::backends::tar::Writer;

    ForwardActor<ACTOR, TI> forwardActor;
    rlt::malloc(device, forwardActor);
    rlt::copy(device, device, actor, forwardActor);

    WRITER writer;
    rlt::persist::backends::tar::WriterGroup<rlt::persist::backends::tar::WriterGroupSpecification<TI, WRITER>>
      rootGroup{"", &writer};
    auto actorGroup = rlt::create_group(device, rootGroup, "actor");
    rlt::save(device, forwardActor, actorGroup);
    rlt::persist::backends::tar::finalize(device, writer);
    rlt::free(device, forwardActor);

    std::ofstream output(file, std::ios::binary);
    output.write(writer.buffer.data(), static_cast<std::streamsize>(writer.buffer.size()));
    output.close();
    if(!output)
    {
      throw std::runtime_error("[saveActor]: Actor can not be written to " + file + "!");
    }
  }

  /**
   * Loads the parameters of an actor of the same architecture (e.g. ForwardActor of the training actor type)
   * @param [in] device: RLtools device
   * @param [out] actor: allocated actor
   * @param [in] file: tar file of saveActor
   */
  template <typename DEVICE, typename ACTOR>
  void loadActor(DEVICE& device, ACTOR& actor, const std::string& file)
  {
    namespace rlt = RL_TOOLS_NAMESPACE_WRAPPER ::rl_tools;
    using TI = typename DEVICE::index_t;

    std::ifstream input(file, std::ios::binary);
    if(!input)
    {
      throw std::runtime_error("[loadActor]: File " + file + " can not be opened!");
    }
    const std::vector<char> data((std::istreambuf_iterator<char>(input)), std::istreambuf_iterator<char>());

    rlt::persist::backends::tar::ReaderGroup<rlt::persist::backends::tar::ReaderGroupSpecification<TI>> rootGroup;
    rootGroup.data.data = data.data();
    rootGroup.data.size = static_cast<TI>(data.size());
    auto actorGroup = rlt::get_group(device, rootGroup, "actor");
    if(!rlt::load(device, actor, actorGroup))
    {
      throw std::runtime_error("[loadActor]: Actor can not be loaded from " + file + " (other architecture?)!");
    }
  }
} // namespace legged_locomotion_rl::rl_tools_training

#endif
