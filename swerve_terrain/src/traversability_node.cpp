// Copyright 2026 ETM2097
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

// traversability -- ROS wrapper around the pure traversability_core.
//
// Consumes an elevation GridMap, derives the slope / step / roughness / cost
// layers from it, and republishes the result in the three forms the rest of
// the stack consumes: a full GridMap for inspection, an OccupancyGrid for the
// Nav2 costmap layer, and a hazard point cloud as a fallback for STVL.
//
// The node holds no state between messages. Every callback rebuilds the whole
// derived map from the elevation map it was handed, which is what allows the
// same executable to be instantiated more than once (see "Two instances").
//
// ---------------------------------------------------------------------------
// ROS interface
// ---------------------------------------------------------------------------
// Subscribes
//   elevation_map              grid_map_msgs/GridMap    transient local, depth 1
//
// Publishes
//   traversability_map         grid_map_msgs/GridMap    transient local, depth 1
//                              full layer stack, for RViz and debugging
//   /traversability_costmap    nav_msgs/OccupancyGrid   transient local, depth 1
//                              cost rescaled to 0..100, -1 = unknown; this is
//                              what TraversabilityLayer paints into Nav2
//   /terrain_hazards           sensor_msgs/PointCloud2  volatile, depth 5
//                              xyz of every cell at or above hazard_cost_min
//
// Parameters
//   slope_window       (double, 0.24 m)   plane-fit window DIAMETER
//   step_window        (double, 0.25 m)   step window DIAMETER, sized to the wheel
//   lethal_slope_deg   (double, 28.0 deg) converted to radians on read
//   lethal_step        (double, 0.12 m)
//   lethal_roughness   (double, 0.06 m)
//   soft_knee          (double, 0.6)      see hazardToCost()
//   min_neighbors      (int,    6)        observed cells needed for a plane fit
//   hazard_cost_min    (double, 200.0)    cost above which a cell becomes a
//                                         hazard point, on the 0..254 scale
//   min_finite_ratio   (double, 0.05)     coverage floor, see checkCoverage()
//
// Frames
//   None of its own. Every output inherits the frame of the incoming elevation
//   map (`odom` for the local map, and likewise for the global one), so this
//   node needs no TF at all.
//
// QoS
//   The subscription is transient_local to MATCH elevation_mapping's publisher.
//   With the default volatile QoS the subscription would not match and nothing
//   would ever arrive -- a failure that looks exactly like a dead upstream.
//
// Two instances
//   swerve_gazebo.launch.py runs this executable twice: once on the local
//   robot-centric map, and once (as `traversability_global`, with every topic
//   remapped) on `elevation_map_global`, because Nav2's global costmap needs
//   terrain beyond the local window's 12 m. Both read their own YAML, so the
//   two can be tuned independently for their different resolutions.
//
//   Note when adding topics: `traversability_map` is a relative name while
//   `/traversability_costmap` and `/terrain_hazards` are absolute. Today the
//   node runs in the root namespace so they resolve identically, but pushing
//   it into a namespace would move only the relative one.
//
// Threading
//   Single-threaded spin (see main): one message is processed at a time and no
//   member is touched concurrently, so nothing here needs a lock.

#include <array>
#include <cmath>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <grid_map_ros/grid_map_ros.hpp>
#include <grid_map_core/iterators/CircleIterator.hpp>
#include <grid_map_msgs/msg/grid_map.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <std_msgs/msg/header.hpp>

#include "swerve_terrain/traversability.hpp"

namespace swerve_terrain
{

class TraversabilityNode : public rclcpp::Node
{
public:
  TraversabilityNode()
  : Node("traversability")
  {
    p_.slope_window = declare_parameter("slope_window", 0.24);
    p_.step_window = declare_parameter("step_window", 0.25);
    // The YAML speaks degrees because that is how slope limits are specified
    // and argued about; everything downstream works in radians.
    p_.lethal_slope = declare_parameter("lethal_slope_deg", 28.0) * M_PI / 180.0;
    p_.lethal_step = declare_parameter("lethal_step", 0.12);
    p_.lethal_roughness = declare_parameter("lethal_roughness", 0.06);
    p_.soft_knee = declare_parameter("soft_knee", 0.6);
    p_.min_neighbors = static_cast<int>(declare_parameter("min_neighbors", 6));
    hazard_cost_min_ = declare_parameter("hazard_cost_min", 200.0);
    // Minimum fraction of OBSERVED cells that must end up with a finite cost
    // before the published map is considered to be saying anything. See
    // checkCoverage().
    min_finite_ratio_ = declare_parameter("min_finite_ratio", 0.05);

    // transient_local on both map outputs so a consumer that starts late (RViz,
    // or a Nav2 costmap coming up after this node) still gets the last map
    // instead of waiting for the next elevation update.
    map_pub_ = create_publisher<grid_map_msgs::msg::GridMap>(
      "traversability_map", rclcpp::QoS(1).transient_local());
    grid_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>(
      "/traversability_costmap", rclcpp::QoS(1).transient_local());
    hazard_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      "/terrain_hazards", rclcpp::QoS(5));

    // SAME QoS as elevation_mapping's publisher (transient_local); with the
    // default volatile QoS the subscription would not match and nothing would
    // ever arrive.
    sub_ = create_subscription<grid_map_msgs::msg::GridMap>(
      "elevation_map", rclcpp::QoS(1).transient_local(),
      std::bind(&TraversabilityNode::onMap, this, std::placeholders::_1));
  }

private:
  /// Whole pipeline for one elevation map: derive, sanity-check, publish.
  void onMap(const grid_map_msgs::msg::GridMap::ConstSharedPtr & msg)
  {
    grid_map::GridMap map;
    grid_map::GridMapRosConverter::fromMessage(*msg, map);
    // A GridMap without "elevation" is not this node's map. Dropping it
    // silently is deliberate: the only way to get here is a topic remapped
    // onto the wrong publisher, and that is a launch bug, not a runtime one.
    if (!map.exists("elevation")) {return;}
    computeTraversability(map, p_);
    checkCoverage(map);

    auto out = grid_map::GridMapRosConverter::toMessage(map);
    map_pub_->publish(std::move(*out));

    // Fixed 0..254 -> 0..100 scaling, NOT the layer's own min/max. An
    // auto-scaled conversion would make the mapping depend on whatever the
    // worst cell in this particular frame happened to be, so the same terrain
    // would change occupancy from message to message and kLethalOcc downstream
    // would mean nothing.
    nav_msgs::msg::OccupancyGrid grid;
    grid_map::GridMapRosConverter::toOccupancyGrid(map, "cost", 0.0, 254.0, grid);
    grid_pub_->publish(grid);

    publishHazards(map, msg->header);
  }

  /// Number of cells a CircleIterator returns at this radius: the REAL stencil
  /// the windows work with, which depends on the map resolution and not on the
  /// value in metres typed into the YAML.
  ///
  /// Centred on a CELL CENTRE, exactly as computeTraversability does. The map
  /// centre falls on a corner between cells when the cell count is even, and
  /// measuring there yields a different stencil (4 instead of 5 at 0.10 m with
  /// radius 0.12, measured) -- which would make this diagnostic lie about the
  /// very thing it exists to diagnose.
  static size_t stencilCells(const grid_map::GridMap & map, double radius)
  {
    grid_map::Index c;
    map.getIndex(map.getPosition(), c);
    grid_map::Position centre;
    map.getPosition(c, centre);
    size_t n = 0;
    for (grid_map::CircleIterator it(map, centre, radius); !it.isPastEnd(); ++it) {
      ++n;
    }
    return n;
  }

  /// Detect the failure mode Task 14 found by accident: a window mis-sized for
  /// the map resolution leaves the stencil below min_neighbors,
  /// computeTraversability discards EVERY cell, and the node publishes an
  /// OccupancyGrid that is entirely -1 without complaining. The topic stays
  /// alive and on its usual cadence, so nothing downstream notices: Nav2
  /// simply never sees any terrain.
  ///
  /// The denominator is the cells with OBSERVED elevation, not the whole map.
  /// On the global map 98 % is unvisited and that is perfectly healthy; only
  /// the ratio of "observed" to "costed" says whether the derivation works.
  ///
  /// This warns rather than throws: an empty map is genuinely normal during
  /// bringup (elevation_mapping's settle hold), so the operator gets a loud,
  /// throttled, self-explaining log line instead of a dead node.
  void checkCoverage(const grid_map::GridMap & map)
  {
    const grid_map::Matrix & E = map["elevation"];
    const grid_map::Matrix & C = map["cost"];
    const auto n_elev = static_cast<size_t>(E.array().isFinite().count());
    const auto n_cost = static_cast<size_t>(C.array().isFinite().count());
    const double ratio = n_elev > 0 ?
      static_cast<double>(n_cost) / static_cast<double>(n_elev) : 0.0;
    if (n_elev == 0) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 30000,
        "El mapa de elevacion de entrada no tiene ni una celda observada (%dx%d a %.3f m): "
        "se publica un mapa de traversabilidad entero a desconocido. Es normal en el "
        "arranque (settle_delay); si persiste, el problema esta aguas arriba.",
        static_cast<int>(map.getSize()(0)), static_cast<int>(map.getSize()(1)),
        map.getResolution());
    } else if (ratio < min_finite_ratio_) {
      // The message carries the computed stencil sizes on purpose: the numbers
      // needed to diagnose this are the resolution-dependent ones, and asking
      // an operator to derive them from the YAML at 3 a.m. is how the failure
      // stayed hidden the first time.
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 10000,
        "Traversabilidad casi vacia: solo %zu de %zu celdas observadas tienen coste finito "
        "(%.2f %% < %.2f %%). A resolucion %.3f m el estencil real de slope_window=%.3f es de "
        "%zu celdas y min_neighbors=%d: si %zu < %d, el ajuste de plano se descarta SIEMPRE y "
        "el costmap sale entero a desconocido. El de step_window=%.3f es de %zu celdas (con 1 "
        "el criterio de escalon queda anulado: max==min).",
        n_cost, n_elev, 100.0 * ratio, 100.0 * min_finite_ratio_, map.getResolution(),
        p_.slope_window, stencilCells(map, p_.slope_window / 2.0), p_.min_neighbors,
        stencilCells(map, p_.slope_window / 2.0), p_.min_neighbors,
        p_.step_window, stencilCells(map, p_.step_window / 2.0));
    }
  }

  /// Publish the high-cost cells as an xyz cloud.
  ///
  /// This is the belt-and-braces path to Nav2: the OccupancyGrid above goes
  /// through our own costmap layer, while this cloud can be consumed by STVL
  /// as an ordinary obstacle source. Two independent routes for the same
  /// hazards, so a misconfigured layer does not leave the planner blind.
  void publishHazards(const grid_map::GridMap & map, const std_msgs::msg::Header & h)
  {
    std::vector<std::array<float, 3>> pts;
    const grid_map::Matrix & C = map["cost"];
    const grid_map::Matrix & E = map["elevation"];
    for (grid_map::GridMapIterator it(map); !it.isPastEnd(); ++it) {
      const grid_map::Index i = *it;
      const float c = C(i(0), i(1));
      if (!std::isfinite(c) || c < hazard_cost_min_) {continue;}
      grid_map::Position p;
      map.getPosition(i, p);
      // Elevation is finite wherever cost is: computeTraversability only ever
      // writes a cost for an observed cell.
      pts.push_back({static_cast<float>(p.x()), static_cast<float>(p.y()),
          E(i(0), i(1))});
    }
    sensor_msgs::msg::PointCloud2 cloud;
    // Keep the input stamp so downstream consumers can age the data; the frame
    // comes from the map itself, which is authoritative over the message header.
    cloud.header = h;
    cloud.header.frame_id = map.getFrameId();
    cloud.height = 1;
    cloud.width = pts.size();
    cloud.is_dense = true;  // only finite points are ever pushed
    sensor_msgs::PointCloud2Modifier mod(cloud);
    mod.setPointCloud2FieldsByString(1, "xyz");
    mod.resize(pts.size());
    // With pts empty, constructing the iterators would touch data.front()/back()
    // of an empty vector (undefined behaviour). The empty cloud (width = 0) IS
    // still published: STVL reads it as "no new hazards", and suppressing it
    // would instead read as a stalled sensor.
    if (!pts.empty()) {
      sensor_msgs::PointCloud2Iterator<float> ix(cloud, "x"), iy(cloud, "y"), iz(cloud, "z");
      for (const auto & q : pts) {
        *ix = q[0]; *iy = q[1]; *iz = q[2];
        ++ix; ++iy; ++iz;
      }
    }
    hazard_pub_->publish(cloud);
  }

  TraversabilityParams p_;
  double hazard_cost_min_{200.0};
  double min_finite_ratio_{0.05};
  rclcpp::Publisher<grid_map_msgs::msg::GridMap>::SharedPtr map_pub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr grid_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr hazard_pub_;
  rclcpp::Subscription<grid_map_msgs::msg::GridMap>::SharedPtr sub_;
};

}  // namespace swerve_terrain

// Single-threaded spin: the work is one map at a time and the node is stateless
// between messages, so there is nothing for extra threads to overlap.
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<swerve_terrain::TraversabilityNode>());
  rclcpp::shutdown();
  return 0;
}
