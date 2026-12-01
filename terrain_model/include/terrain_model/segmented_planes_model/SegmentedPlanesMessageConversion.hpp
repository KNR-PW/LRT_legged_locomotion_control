#ifndef __SEGMENTED_PLANES_MESSAGE_CONVERSION_TERRAIN_MODEL__
#define __SEGMENTED_PLANES_MESSAGE_CONVERSION_TERRAIN_MODEL__

#include <memory>
#include <string>

#include <convex_plane_decomposition_msgs/msg/planar_terrain.hpp>

#include <terrain_model/core/TerrainModel.hpp>

namespace terrain_model
{
  /**
   * Creates segmented planes terrain model from planar terrain message (output of the plane
   * decomposition node, convex_plane_decomposition_ros). Terrain is not transformed, the grid map
   * of the message has to be in the reference frame.
   * @param [in] message: planar terrain message
   * @param [in] referenceFrameName: reference (world) frame of the terrain model
   * @param [in] computeSignedDistanceField: false if the distance field is not used (only planes
   * and heights are queried), it is the most expensive part of the construction
   * @return segmented planes terrain model
   * @throw std::invalid_argument if the message can not be used: other frame, no planar regions,
   * missing elevation or ground layer, no finite elevation
   */
  std::unique_ptr<TerrainModel> createSegmentedPlanesTerrainModel(
    const convex_plane_decomposition_msgs::msg::PlanarTerrain& message,
    const std::string& referenceFrameName,
    bool computeSignedDistanceField = true);

} // namespace terrain_model

#endif
