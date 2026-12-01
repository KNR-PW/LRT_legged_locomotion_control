#include <terrain_model/segmented_planes_model/SegmentedPlanesMessageConversion.hpp>

#include <stdexcept>
#include <utility>

#include <convex_plane_decomposition_ros/MessageConversion.h>

#include <terrain_model/segmented_planes_model/SegmentedPlanesGridMapUtils.hpp>
#include <terrain_model/segmented_planes_model/SegmentedPlanesTerrainModel.hpp>

namespace terrain_model
{
  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  std::unique_ptr<TerrainModel> createSegmentedPlanesTerrainModel(
    const convex_plane_decomposition_msgs::msg::PlanarTerrain& message,
    const std::string& referenceFrameName,
    bool computeSignedDistanceField)
  {
    const std::string& frameId = message.gridmap.header.frame_id;
    if(frameId != referenceFrameName)
    {
      throw std::invalid_argument("[createSegmentedPlanesTerrainModel]: Planar terrain frame " + frameId
        + " is different than " + referenceFrameName + "!");
    }

    if(message.planar_regions.empty())
    {
      throw std::invalid_argument("[createSegmentedPlanesTerrainModel]: Planar terrain without planar regions!");
    }

    convex_plane_decomposition::PlanarTerrain planarTerrain = convex_plane_decomposition::fromMessage(message);

    // Layers are checked after conversion, it also fails for invalid grid map messages
    for(const std::string& layer: {elevationLayerName, groundLayerName})
    {
      if(!planarTerrain.gridMap.exists(layer))
      {
        throw std::invalid_argument("[createSegmentedPlanesTerrainModel]: Planar terrain without layer "
          + layer + "!");
      }
    }

    if(!planarTerrain.gridMap.get(elevationLayerName).array().isFinite().any())
    {
      throw std::invalid_argument("[createSegmentedPlanesTerrainModel]: Planar terrain without finite elevation!");
    }

    return std::make_unique<SegmentedPlanesTerrainModel>(std::move(planarTerrain), referenceFrameName,
      computeSignedDistanceField);
  }

} // namespace terrain_model
