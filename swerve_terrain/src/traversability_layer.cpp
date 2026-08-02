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

// Implementation of the Nav2 traversability costmap layer.
// See traversability_layer.hpp for the threading contract.

#include "swerve_terrain/traversability_layer.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <stdexcept>
#include <string>
#include <utility>

#include <pluginlib/class_list_macros.hpp>
#include <tf2/utils.hpp>
// tf2::getYaw over a geometry_msgs::Quaternion needs the fromMsg specialisation
// that lives here (header-only); without it the .so is left with an unresolved
// symbol that would only happen to bind when loaded alongside Nav2.
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include "swerve_terrain/grid_paint.hpp"

namespace swerve_terrain
{

void TraversabilityLayer::onInitialize()
{
  // Layer holds the node weakly, because the costmap owns both. A dead node
  // here means the plugin outlived its owner, which is not recoverable: throw
  // rather than run as a layer that can never subscribe to anything.
  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error{"TraversabilityLayer: no se pudo bloquear el nodo"};
  }
  declareParameter("enabled", rclcpp::ParameterValue(true));
  declareParameter("grid_topic", rclcpp::ParameterValue(std::string("/traversability_costmap")));
  // -1 = disabled (the historical overlay semantics). >= 0 turns the master's
  // unknown into FREE_SPACE wherever the terrain sees occ <= this value.
  //
  // This used to claim it was "indispensable when this layer is the only source
  // of the costmap". The Task 15 review measured it and that is FALSE: without
  // it, the only cells left as NO_INFORMATION are those with occ == 0, 819 of
  // 360000 (0.23 %) in the real global costmap. 0 is still the right value,
  // but for a different reason.
  declareParameter("free_max_occ", rclcpp::ParameterValue(-1));
  node->get_parameter(name_ + ".enabled", enabled_);
  node->get_parameter(name_ + ".grid_topic", grid_topic_);
  node->get_parameter(name_ + ".free_max_occ", free_max_occ_);
  // Upper bound on the threshold. occ >= kLethalOcc (99) is painted LETHAL, so
  // free_max_occ >= 99 would ask to mark as free exactly what is lethal: that
  // is not an aggressive configuration, it is the typo of someone who reads
  // "occupancy 0..100" and types 100.
  //
  // REJECTED rather than clamped: there is no reasonable intent to approximate
  // (clamping to 98 would leave a second silent failure alive -- erasing ALL
  // the graded cost), and -1 is the only value that cannot invent free space.
  // The ROS parameter keeps whatever was typed; the effective value is the one
  // this message states.
  if (free_max_occ_ >= kLethalOcc) {
    RCLCPP_ERROR(
      node->get_logger(),
      "%s.free_max_occ = %d es >= %d (LETHAL): marcaria como LIBRE toda celda "
      "letal sobre master desconocido. Valor RECHAZADO, se usa -1 "
      "(desactivado). Rango util: 0..%d, y 0 es el valor recomendado.",
      name_.c_str(), free_max_occ_, kLethalOcc, kLethalOcc - 1);
    free_max_occ_ = -1;
  }
  // SAME QoS as the traversability node's publisher (transient_local, depth 1):
  // the layer gets the last grid even when it starts afterwards, which it
  // normally does -- Nav2's lifecycle brings costmaps up well after the
  // terrain pipeline.
  sub_ = node->create_subscription<nav_msgs::msg::OccupancyGrid>(
    grid_topic_, rclcpp::QoS(1).transient_local(),
    std::bind(&TraversabilityLayer::onGrid, this, std::placeholders::_1));
  current_ = true;
}

/// Swap in the newest grid. Deliberately the whole callback: no processing
/// happens on the subscription thread, so a slow costmap update can never
/// back-pressure the terrain pipeline.
void TraversabilityLayer::onGrid(const nav_msgs::msg::OccupancyGrid::ConstSharedPtr & msg)
{
  std::lock_guard<std::mutex> lock(mutex_);
  grid_ = msg;
}

/// Grow the update window to cover the terrain grid.
///
/// The robot pose arguments are unused: this layer's data is world-fixed, so
/// the region it can change is the grid's extent and not a footprint-sized
/// patch around the robot.
void TraversabilityLayer::updateBounds(
  double /*robot_x*/, double /*robot_y*/, double /*robot_yaw*/,
  double * min_x, double * min_y, double * max_x, double * max_y)
{
  if (!enabled_) {return;}
  // Copy the pointer under the mutex and release it: the message is immutable
  // and the callback only swaps the pointer, so there is no need to hold the
  // lock across the TF lookup (which can block for milliseconds).
  nav_msgs::msg::OccupancyGrid::ConstSharedPtr grid;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    grid = grid_;
  }
  if (!grid) {return;}
  // Transformed extent of the grid (conservative: bounding box of the 4
  // corners). A rotated rectangle's axis-aligned bounding box is larger than
  // the rectangle, which is the safe direction to err -- Nav2 updates a
  // slightly bigger window than needed rather than clipping real terrain.
  geometry_msgs::msg::TransformStamped t;
  try {
    t = tf_->lookupTransform(
      layered_costmap_->getGlobalFrameID(), grid->header.frame_id, tf2::TimePointZero);
  } catch (const tf2::TransformException &) {
    // No transform: leave the bounds untouched, so this layer simply does not
    // contribute to this cycle. updateCosts() bails on the same condition.
    return;
  }
  const double yaw = tf2::getYaw(t.transform.rotation);
  const double c = std::cos(yaw), s = std::sin(yaw);
  const double gx0 = grid->info.origin.position.x;
  const double gy0 = grid->info.origin.position.y;
  const double w = grid->info.width * grid->info.resolution;
  const double h = grid->info.height * grid->info.resolution;
  for (const auto & p : {std::pair<double, double>{gx0, gy0}, {gx0 + w, gy0},
      {gx0, gy0 + h}, {gx0 + w, gy0 + h}})
  {
    const double wx = t.transform.translation.x + c * p.first - s * p.second;
    const double wy = t.transform.translation.y + s * p.first + c * p.second;
    *min_x = std::min(*min_x, wx);
    *min_y = std::min(*min_y, wy);
    *max_x = std::max(*max_x, wx);
    *max_y = std::max(*max_y, wy);
  }
}

/// Paint the terrain grid into the master costmap over Nav2's window.
///
/// TimePointZero on the lookup, i.e. the latest available transform rather than
/// the grid's own stamp. The terrain map and the costmap live in the same
/// drifting `odom`-rooted tree, so the newest transform is the one consistent
/// with where the costmap believes the robot is now; asking for the grid's
/// stamp would fail outright whenever TF has not yet caught up.
void TraversabilityLayer::updateCosts(
  nav2_costmap_2d::Costmap2D & master_grid,
  int min_i, int min_j, int max_i, int max_j)
{
  if (!enabled_) {return;}
  nav_msgs::msg::OccupancyGrid::ConstSharedPtr grid;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    grid = grid_;
  }
  if (!grid) {return;}
  geometry_msgs::msg::TransformStamped t;
  try {
    t = tf_->lookupTransform(
      layered_costmap_->getGlobalFrameID(), grid->header.frame_id, tf2::TimePointZero);
  } catch (const tf2::TransformException &) {
    return;
  }
  // Flattened to 2D: the costmap has no way to represent the roll and pitch
  // this transform may carry, so they are dropped here rather than silently
  // inside the painting core.
  Transform2D t2;
  t2.x = t.transform.translation.x;
  t2.y = t.transform.translation.y;
  t2.yaw = tf2::getYaw(t.transform.rotation);
  paintMaxFromGrid(*grid, t2, master_grid, min_i, min_j, max_i, max_j, free_max_occ_);
  // Restore currency after a reset(): Costmap2DROS::resetLayers() calls reset()
  // on ALL plugins ignoring isClearable(), and without this line current_ would
  // stay false forever -> LayeredCostmap::isCurrent() false -> the planner and
  // controller reject every request until the lifecycle is restarted. Same
  // pattern as StaticLayer in Jazzy (static_layer.cpp:485).
  current_ = true;
}

}  // namespace swerve_terrain

PLUGINLIB_EXPORT_CLASS(swerve_terrain::TraversabilityLayer, nav2_costmap_2d::Layer)
