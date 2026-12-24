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

#include <legged_locomotion_rl/mujoco/MujocoScene.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace legged_locomotion_rl
{
  using namespace ocs2;

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  MujocoScene::MujocoScene(const std::string& filename)
  {
    std::array<char, 1000> error{};
    model_.reset(mj_loadXML(filename.c_str(), nullptr, error.data(), static_cast<int>(error.size())));
    if(!model_)
    {
      throw std::invalid_argument("[MujocoScene]: " + filename + " not loaded: " + error.data());
    }

    data_.reset(mj_makeData(model_.get()));
    if(!data_)
    {
      throw std::runtime_error("[MujocoScene]: MuJoCo data not created!");
    }
    mj_kinematics(model_.get(), data_.get());

    constexpr scalar_t infinity = std::numeric_limits<scalar_t>::infinity();
    terrainArea_ = {infinity, -infinity, infinity, -infinity};
    const auto addToArea = [&](scalar_t x, scalar_t y)
    {
      terrainArea_.minimumX = std::min(terrainArea_.minimumX, x);
      terrainArea_.maximumX = std::max(terrainArea_.maximumX, x);
      terrainArea_.minimumY = std::min(terrainArea_.minimumY, y);
      terrainArea_.maximumY = std::max(terrainArea_.maximumY, y);
    };

    size_t terrainGeomNumber = 0;
    scalar_t maximumHeight = -infinity;
    for(int i = 0; i < model_->ngeom; ++i)
    {
      const bool isWorldGeom = model_->geom_bodyid[i] == 0;
      if(isWorldGeom != (model_->geom_group[i] == TERRAIN_GROUP))
      {
        const char* name = mj_id2name(model_.get(), mjOBJ_GEOM, i);
        throw std::invalid_argument("[MujocoScene]: Geom " + (name ? std::string(name) : std::to_string(i))
          + ": geoms of the world body (and only them) have to be in group " + std::to_string(TERRAIN_GROUP) + "!");
      }
      if(!isWorldGeom) continue;
      ++terrainGeomNumber;

      const mjtNum* position = data_->geom_xpos + 3 * i;
      if(model_->geom_type[i] == mjGEOM_PLANE)
      {
        maximumHeight = std::max<scalar_t>(maximumHeight, position[2]);
        continue;
      }

      // Corners of the bounding box of the geom (center, half sizes) in the world frame
      const mjtNum* box = model_->geom_aabb + 6 * i;
      for(int corner = 0; corner < 8; ++corner)
      {
        mjtNum local[3];
        mjtNum world[3];
        for(int k = 0; k < 3; ++k) local[k] = box[k] + ((corner >> k) & 1 ? box[3 + k] : -box[3 + k]);
        mju_mulMatVec3(world, data_->geom_xmat + 9 * i, local);
        addToArea(position[0] + world[0], position[1] + world[1]);
        maximumHeight = std::max<scalar_t>(maximumHeight, position[2] + world[2]);
      }
    }
    if(terrainGeomNumber == 0)
    {
      throw std::invalid_argument("[MujocoScene]: " + filename + " has no terrain!");
    }
    rayHeight_ = maximumHeight + 1.0;

    const std::string prefix = START_PLACE_PREFIX;
    for(int i = 0; i < model_->nsite; ++i)
    {
      const char* name = mj_id2name(model_.get(), mjOBJ_SITE, i);
      if(!name || model_->site_bodyid[i] != 0 || std::string(name).rfind(prefix, 0) != 0) continue;

      // Heading: x axis of the site (first column of its rotation matrix)
      const mjtNum* position = data_->site_xpos + 3 * i;
      const mjtNum* rotation = data_->site_xmat + 9 * i;
      startPlaces_.push_back({std::string(name).substr(prefix.size()), position[0], position[1],
        std::atan2(rotation[3], rotation[0])});
      addToArea(position[0], position[1]);
    }
    if(startPlaces_.empty())
    {
      throw std::invalid_argument("[MujocoScene]: " + filename + " has no start places (sites " + prefix + "*)!");
    }
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  scalar_t MujocoScene::getTerrainHeight(scalar_t x, scalar_t y) const
  {
    const mjtNum point[3] = {x, y, rayHeight_};
    const mjtNum direction[3] = {0.0, 0.0, -1.0};
    mjtByte groups[mjNGROUP] = {};
    groups[TERRAIN_GROUP] = 1;
    int geomIndex = -1;
    const scalar_t distance = mj_ray(model_.get(), data_.get(), point, direction, groups, 1, -1, &geomIndex, nullptr);
    if(geomIndex < 0)
    {
      throw std::runtime_error("[MujocoScene]: No terrain at x = " + std::to_string(x) + ", y = "
        + std::to_string(y) + "!");
    }
    return rayHeight_ - distance;
  }
} // namespace legged_locomotion_rl
