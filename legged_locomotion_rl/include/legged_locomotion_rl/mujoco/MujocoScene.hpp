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

#ifndef __MUJOCO_SCENE_MUJOCO_LEGGED_LOCOMOTION_RL__
#define __MUJOCO_SCENE_MUJOCO_LEGGED_LOCOMOTION_RL__

#include <memory>
#include <string>
#include <vector>

#include <mujoco/mujoco.h>

#include <ocs2_core/Types.h>

#include <legged_locomotion_rl/core/Simulator.hpp>

namespace legged_locomotion_rl
{
  struct MujocoModelDeleter
  {
    void operator()(mjModel* model) const { mj_deleteModel(model); }
  };

  struct MujocoDataDeleter
  {
    void operator()(mjData* data) const { mj_deleteData(data); }
  };

  /**
   * MuJoCo scene (MJCF file) with the robot, terrain and start places. It does not change after loading, so one
   * scene is shared by simulators of all environments (threads).
   *
   * Terrain geoms are in the world body and in the group TERRAIN_GROUP (other geoms are not in this group),
   * start places are sites of the world body with names START_PLACE_PREFIX*.
   */
  class MujocoScene
  {
    public:

      static constexpr int TERRAIN_GROUP = 2;
      static constexpr const char* START_PLACE_PREFIX = "start_";

      /** Area in the world frame [m] */
      struct Area
      {
        ocs2::scalar_t minimumX = 0.0;
        ocs2::scalar_t maximumX = 0.0;
        ocs2::scalar_t minimumY = 0.0;
        ocs2::scalar_t maximumY = 0.0;
      };

      /**
       * Loads the scene, throws when it is invalid
       * @param [in] filename: MJCF file path
       */
      explicit MujocoScene(const std::string& filename);

      const mjModel& getModel() const { return *model_; }

      const std::vector<StartPlace>& getStartPlaces() const { return startPlaces_; }

      /** Area with all terrain geoms (without infinite planes) and start places */
      const Area& getTerrainArea() const { return terrainArea_; }

      /**
       * Height of the highest terrain surface in the world frame [m], throws when there is no terrain
       * @param [in] x, y: position in the world frame [m]
       */
      ocs2::scalar_t getTerrainHeight(ocs2::scalar_t x, ocs2::scalar_t y) const;

    private:

      std::unique_ptr<mjModel, MujocoModelDeleter> model_;

      // Poses of the terrain geoms (they do not move)
      std::unique_ptr<mjData, MujocoDataDeleter> data_;

      std::vector<StartPlace> startPlaces_;
      Area terrainArea_;

      // Start of rays, above all terrain geoms
      ocs2::scalar_t rayHeight_ = 0.0;
  };
} // namespace legged_locomotion_rl

#endif
