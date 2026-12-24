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

#include <legged_locomotion_rl/mujoco/MujocoTerrain.hpp>

#include <string>
#include <utility>

#include <grid_map_core/GridMap.hpp>
#include <grid_map_core/iterators/GridMapIterator.hpp>

#include <terrain_model/core/Types.hpp>
#include <terrain_model/segmented_planes_model/SegmentedPlanesFactoryFunctions.hpp>
#include <terrain_model/segmented_planes_model/SegmentedPlanesTerrainModel.hpp>

namespace legged_locomotion_rl
{
  using namespace ocs2;

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  std::unique_ptr<terrain_model::TerrainModel> createMujocoTerrain(const MujocoScene& scene,
    const MujocoSimulatorSettings& settings)
  {
    const auto& area = scene.getTerrainArea();
    const scalar_t resolution = settings.terrainMapResolution;
    const scalar_t margin = settings.terrainMapMargin;

    // At least a few cells, also when the area is one start place and the margin is zero
    const scalar_t minimumLength = 10.0 * resolution;
    const grid_map::Length length(
      std::max(area.maximumX - area.minimumX + 2.0 * margin, minimumLength),
      std::max(area.maximumY - area.minimumY + 2.0 * margin, minimumLength));
    const grid_map::Position center(0.5 * (area.minimumX + area.maximumX), 0.5 * (area.minimumY + area.maximumY));

    grid_map::GridMap gridMap;
    gridMap.setFrameId("world");
    gridMap.setGeometry(length, resolution, center);
    gridMap.add(terrain_model::elevationLayerName);
    auto& elevation = gridMap.get(terrain_model::elevationLayerName);
    for(grid_map::GridMapIterator iterator(gridMap); !iterator.isPastEnd(); ++iterator)
    {
      const grid_map::Index index = *iterator;
      grid_map::Position position;
      gridMap.getPosition(index, position);
      elevation(index(0), index(1)) = static_cast<float>(scene.getTerrainHeight(position.x(), position.y()));
    }

    // Thresholds of the segmentation from the settings, other parameters of the plane decomposition keep their
    // defaults, map is not resampled
    convex_plane_decomposition::PlaneDecompositionPipeline::Config config;
    config.preprocessingParameters.resolution = resolution;
    auto& slidingWindow = config.slidingWindowPlaneExtractorParameters;
    slidingWindow.plane_patch_error_threshold = settings.terrainPlanePatchErrorThreshold;
    slidingWindow.global_plane_fit_distance_error_threshold = settings.terrainPlaneFitDistanceThreshold;
    config.ransacPlaneExtractorParameters.epsilon = settings.terrainRansacDistanceThreshold;
    auto planarTerrain = terrain_model::computePlanarTerrain(std::move(gridMap), config);

    return std::make_unique<terrain_model::SegmentedPlanesTerrainModel>(std::move(planarTerrain), "world");
  }
} // namespace legged_locomotion_rl
