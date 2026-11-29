#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

#include <grid_map_core/iterators/GridMapIterator.hpp>

#include <convex_plane_decomposition/PlanarRegion.h>
#include <convex_plane_decomposition_ros/MessageConversion.h>

#include <terrain_model/segmented_planes_model/SegmentedPlanesGridMapUtils.hpp>
#include <terrain_model/segmented_planes_model/SegmentedPlanesMessageConversion.hpp>

using namespace ocs2;
using namespace terrain_model;
using namespace convex_plane_decomposition;

namespace
{
  const std::string worldFrame = "world";

  CgalPolygon2d getSquare(double halfSize)
  {
    CgalPolygon2d square;
    square.push_back(CgalPoint2d(-halfSize, -halfSize));
    square.push_back(CgalPoint2d(halfSize, -halfSize));
    square.push_back(CgalPoint2d(halfSize, halfSize));
    square.push_back(CgalPoint2d(-halfSize, halfSize));
    return square;
  }

  /** 2 x 2 m map with one sloped planar region through the origin, as published by the decomposition node */
  convex_plane_decomposition_msgs::msg::PlanarTerrain getMessage(const vector3_t& normal)
  {
    grid_map::GridMap gridMap({elevationLayerName, groundLayerName});
    gridMap.setFrameId(worldFrame);
    gridMap.setGeometry(grid_map::Length(2.0, 2.0), 0.1, grid_map::Position(0.0, 0.0));
    for(grid_map::GridMapIterator iterator(gridMap); !iterator.isPastEnd(); ++iterator)
    {
      grid_map::Position position;
      gridMap.getPosition(*iterator, position);
      const double height = -(normal.x() * position.x() + normal.y() * position.y()) / normal.z();
      gridMap.at(elevationLayerName, *iterator) = height;
      gridMap.at(groundLayerName, *iterator) = height;
    }

    PlanarRegion region;
    region.transformPlaneToWorld = getTransformLocalToGlobal(NormalAndPosition{vector3_t::Zero(), normal});
    const CgalPolygon2d boundary = getSquare(1.5);
    region.boundaryWithInset.boundary = CgalPolygonWithHoles2d(boundary);
    region.boundaryWithInset.insets.push_back(CgalPolygonWithHoles2d(getSquare(1.4)));
    region.bbox2d = boundary.bbox();

    PlanarTerrain planarTerrain;
    planarTerrain.planarRegions.push_back(std::move(region));
    planarTerrain.gridMap = std::move(gridMap);
    return toMessage(planarTerrain);
  }

  size_t getLayerIndex(const convex_plane_decomposition_msgs::msg::PlanarTerrain& message,
    const std::string& layer)
  {
    const auto& layers = message.gridmap.layers;
    return std::distance(layers.cbegin(), std::find(layers.cbegin(), layers.cend(), layer));
  }

  const vector3_t slopeNormal = vector3_t(0.3, -0.2, 1.0).normalized();
}

TEST(TestSegmentedPlanesMessageConversion, withoutSignedDistanceField)
{
  const auto terrainModel = createSegmentedPlanesTerrainModel(getMessage(slopeNormal), worldFrame, false);

  EXPECT_EQ(terrainModel->getSignedDistanceField(), nullptr);

  const auto plane = terrainModel->getLocalTerrainAtPositionInWorldAlongGravity(vector3_t(0.2, -0.3, 0.5));
  EXPECT_LT((plane.getSurfaceNormalInWorld() - slopeNormal).norm(), 1e-6);
}

TEST(TestSegmentedPlanesMessageConversion, withSignedDistanceField)
{
  const auto terrainModel = createSegmentedPlanesTerrainModel(getMessage(slopeNormal), worldFrame, true);

  EXPECT_NE(terrainModel->getSignedDistanceField(), nullptr);

  const auto plane = terrainModel->getLocalTerrainAtPositionInWorldAlongGravity(vector3_t(0.2, -0.3, 0.5));
  EXPECT_LT((plane.getSurfaceNormalInWorld() - slopeNormal).norm(), 1e-6);
}

TEST(TestSegmentedPlanesMessageConversion, invalidMessages)
{
  EXPECT_THROW(createSegmentedPlanesTerrainModel(getMessage(slopeNormal), "odom", false), std::invalid_argument);

  auto withoutRegions = getMessage(slopeNormal);
  withoutRegions.planar_regions.clear();
  EXPECT_THROW(createSegmentedPlanesTerrainModel(withoutRegions, worldFrame, false), std::invalid_argument);

  auto withoutGround = getMessage(slopeNormal);
  const size_t groundIndex = getLayerIndex(withoutGround, groundLayerName);
  ASSERT_LT(groundIndex, withoutGround.gridmap.layers.size());
  withoutGround.gridmap.layers.erase(withoutGround.gridmap.layers.begin() + groundIndex);
  withoutGround.gridmap.data.erase(withoutGround.gridmap.data.begin() + groundIndex);
  EXPECT_THROW(createSegmentedPlanesTerrainModel(withoutGround, worldFrame, false), std::invalid_argument);

  auto notFinite = getMessage(slopeNormal);
  const size_t elevationIndex = getLayerIndex(notFinite, elevationLayerName);
  ASSERT_LT(elevationIndex, notFinite.gridmap.layers.size());
  auto& elevation = notFinite.gridmap.data[elevationIndex].data;
  std::fill(elevation.begin(), elevation.end(), std::numeric_limits<float>::quiet_NaN());
  EXPECT_THROW(createSegmentedPlanesTerrainModel(notFinite, worldFrame, false), std::invalid_argument);
}
