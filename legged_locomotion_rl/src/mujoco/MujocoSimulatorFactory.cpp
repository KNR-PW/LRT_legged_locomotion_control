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

#include <legged_locomotion_rl/mujoco/MujocoSimulator.hpp>
#include <legged_locomotion_rl/mujoco/MujocoTerrain.hpp>

namespace legged_locomotion_rl
{
  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  SimulatorFactory createMujocoSimulatorFactory(const std::string& sceneFile, const MujocoSimulatorSettings& settings,
    const std::vector<std::string>& jointNames, const std::vector<std::string>& endEffectorNames)
  {
    const auto scene = std::make_shared<const MujocoScene>(sceneFile);
    const std::shared_ptr<const terrain_model::TerrainModel> terrain = createMujocoTerrain(*scene, settings);
    return [=]() -> std::unique_ptr<Simulator>
    {
      return std::make_unique<MujocoSimulator>(scene, terrain, settings, jointNames, endEffectorNames);
    };
  }
} // namespace legged_locomotion_rl
