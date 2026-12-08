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

#include "autoware/trajectory/path_point_with_lane_id.hpp"
#include "autoware/trajectory/utils/reference_path.hpp"

#include <autoware/lanelet2_utils/conversion.hpp>
#include <autoware_utils_geometry/geometry.hpp>

#include <gtest/gtest.h>
#include <lanelet2_core/LaneletMap.h>
#include <lanelet2_core/primitives/Lanelet.h>

#include <array>
#include <vector>

namespace autoware::experimental
{

// A closed circuit of 4 lanelets (L0 -> L1 -> L2 -> L3 -> L0, counterclockwise) whose centerline is
// a square of side 30m, so the circuit (120m) is shorter than the requested path length.
class TestReferencePathOnLoop : public ::testing::Test
{
protected:
  static constexpr double inner = 13.25;
  static constexpr double outer = 16.75;

  lanelet::Lanelets lanelets_;
  lanelet::LaneletMapConstPtr lanelet_map_{nullptr};
  lanelet::routing::RoutingGraphConstPtr routing_graph_{nullptr};
  lanelet::traffic_rules::TrafficRulesPtr traffic_rules_{nullptr};

  void SetUp() override
  {
    const std::array<std::array<double, 2>, 4> corners{{{-1, -1}, {1, -1}, {1, 1}, {-1, 1}}};
    std::vector<lanelet::Point3d> inner_points;
    std::vector<lanelet::Point3d> outer_points;
    for (const auto & [x, y] : corners) {
      inner_points.emplace_back(lanelet::utils::getId(), x * inner, y * inner, 0.0);
      outer_points.emplace_back(lanelet::utils::getId(), x * outer, y * outer, 0.0);
    }
    for (size_t i = 0; i < 4; ++i) {
      const auto next = (i + 1) % 4;
      lanelet::Lanelet lanelet(
        lanelet::utils::getId(),
        lanelet::LineString3d(lanelet::utils::getId(), {inner_points[i], inner_points[next]}),
        lanelet::LineString3d(lanelet::utils::getId(), {outer_points[i], outer_points[next]}));
      lanelet.setAttribute(lanelet::AttributeName::Type, lanelet::AttributeValueString::Lanelet);
      lanelet.setAttribute(lanelet::AttributeName::Subtype, lanelet::AttributeValueString::Road);
      lanelet.setAttribute(lanelet::AttributeName::Location, lanelet::AttributeValueString::Urban);
      lanelet.setAttribute(lanelet::AttributeName::OneWay, true);
      lanelets_.push_back(lanelet);
    }
    lanelet_map_ = lanelet::utils::createMap(lanelets_);
    std::tie(routing_graph_, traffic_rules_) =
      lanelet2_utils::instantiate_routing_graph_and_traffic_rules(lanelet_map_);
  }

  // ego is at the middle of L0, and the route is L0 -> L1
  auto build(const double forward_length, const double backward_length) const
  {
    const auto ego_pose = geometry_msgs::build<geometry_msgs::msg::Pose>()
                            .position(autoware_utils_geometry::create_point(0.0, -15.0, 0.0))
                            .orientation(autoware_utils_geometry::create_quaternion(0, 0, 0, 1));
    return trajectory::build_reference_path(
      {lanelets_[0], lanelets_[1]}, lanelets_[0], ego_pose, lanelet_map_, routing_graph_,
      traffic_rules_, forward_length, backward_length);
  }
};

TEST_F(TestReferencePathOnLoop, ForwardExtensionDoesNotRevisitLanelets)
{
  // the forward extension comes back to L3 and L0, which are already in the sequence
  const auto reference_path_opt = build(200.0, 15.0);
  ASSERT_TRUE(reference_path_opt.has_value()) << reference_path_opt.error();

  // the path must stop at the end of L2: (-15, 15), which is 75m ahead of ego
  const auto points = reference_path_opt.value().restore();
  ASSERT_FALSE(points.empty());
  const auto & end = points.back().point.pose.position;
  EXPECT_NEAR(end.x, -15.0, 0.1);
  EXPECT_NEAR(end.y, 15.0, 0.1);
  EXPECT_GT(reference_path_opt.value().length(), 75.0);
}

TEST_F(TestReferencePathOnLoop, BackwardExtensionDoesNotRevisitLanelets)
{
  // the backward extension comes back to L1, which is already in the sequence
  const auto reference_path_opt = build(30.0, 200.0);
  ASSERT_TRUE(reference_path_opt.has_value()) << reference_path_opt.error();

  // the path must keep 30m ahead of ego: 15m on L0 and 15m on L1, ending at (15, 0)
  const auto points = reference_path_opt.value().restore();
  ASSERT_FALSE(points.empty());
  const auto & end = points.back().point.pose.position;
  EXPECT_NEAR(end.x, 15.0, 0.1);
  EXPECT_GT(end.y, -1.0);
}

}  // namespace autoware::experimental
