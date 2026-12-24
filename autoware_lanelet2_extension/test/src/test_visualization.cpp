// Copyright 2026 TIER IV, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "autoware_lanelet2_extension/regulatory_elements/autoware_traffic_light.hpp"
#include "autoware_lanelet2_extension/visualization/visualization.hpp"

#include <gtest/gtest.h>
#include <lanelet2_core/LaneletMap.h>

#include <string>
#include <vector>

using lanelet::LineString3d;
using lanelet::Point3d;
using lanelet::autoware::AutowareTrafficLight;
using lanelet::utils::getId;
using visualization_msgs::msg::Marker;

namespace
{
LineString3d make_light(const double x)
{
  LineString3d light(getId(), {Point3d(getId(), x, 0.0, 5.0), Point3d(getId(), x + 1.0, 0.0, 5.0)});
  light.attributes()["height"] = 0.5;
  return light;
}

LineString3d make_bulbs(const double x, const std::vector<std::string> & colors)
{
  LineString3d bulbs(getId());
  for (size_t i = 0; i < colors.size(); ++i) {
    Point3d bulb(getId(), x + 0.3 * static_cast<double>(i), 0.0, 5.2);
    bulb.attributes()["color"] = colors[i];
    bulbs.push_back(bulb);
  }
  return bulbs;
}

std::vector<Marker> convert(
  const std::vector<lanelet::AutowareTrafficLightConstPtr> & reg_elems, const std::string & ns)
{
  std::vector<Marker> markers;
  for (const auto & marker : lanelet::visualization::autowareTrafficLightsAsMarkerArray(
                               reg_elems, std_msgs::msg::ColorRGBA())
                               .markers) {
    if (marker.ns == ns) {
      markers.push_back(marker);
    }
  }
  return markers;
}
}  // namespace

TEST(TrafficLightMarkers, EachLightIsDrawnOnce)  // NOLINT for gtest
{
  const auto shared = make_light(20.0);
  const auto markers = convert(
    {AutowareTrafficLight::make(getId(), {}, {make_light(0.0)}),
     AutowareTrafficLight::make(getId(), {}, {make_light(10.0), shared}),
     AutowareTrafficLight::make(getId(), {}, {shared})},
    "traffic_light_triangle");

  ASSERT_EQ(markers.size(), 2U);
  EXPECT_EQ(markers[0].points.size(), 6U);
  EXPECT_EQ(markers[1].points.size(), 12U);
  EXPECT_NE(markers[0].id, markers[1].id);
}

TEST(TrafficLightMarkers, BulbsAreBatchedAndDrawnOnce)  // NOLINT for gtest
{
  const auto shared = make_bulbs(10.0, {"red", "yellow", "green"});
  const auto markers = convert(
    {AutowareTrafficLight::make(
       getId(), {}, {make_light(0.0)}, {}, {make_bulbs(0.0, {"red", "green"})}),
     AutowareTrafficLight::make(getId(), {}, {make_light(10.0)}, {}, {shared}),
     AutowareTrafficLight::make(getId(), {}, {make_light(20.0)}, {}, {shared})},
    "traffic_light");

  ASSERT_EQ(markers.size(), 1U);
  const auto & marker = markers.front();
  EXPECT_EQ(marker.type, Marker::SPHERE_LIST);
  ASSERT_EQ(marker.points.size(), 5U);
  ASSERT_EQ(marker.colors.size(), 5U);
  EXPECT_DOUBLE_EQ(marker.points[2].x, 10.0);
  EXPECT_GT(marker.colors[1].g, 0.0F);
  EXPECT_FLOAT_EQ(marker.colors[1].r, 0.0F);
}

TEST(TrafficLightMarkers, NoBulbMarkerWithoutBulbs)  // NOLINT for gtest
{
  const auto markers =
    convert({AutowareTrafficLight::make(getId(), {}, {make_light(0.0)})}, "traffic_light");
  EXPECT_TRUE(markers.empty());
}
