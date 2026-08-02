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

// Nav2 costmap layer that paints the terrain traversability grid into the
// master costmap. Loaded through pluginlib; see traversability_layer_plugin.xml.

#ifndef SWERVE_TERRAIN__TRAVERSABILITY_LAYER_HPP_
#define SWERVE_TERRAIN__TRAVERSABILITY_LAYER_HPP_

#include <memory>
#include <mutex>
#include <string>

#include <nav2_costmap_2d/layer.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <rclcpp/rclcpp.hpp>

namespace swerve_terrain
{

/// Thin ROS wrapper: it subscribes, resolves TF and delegates every per-cell
/// decision to paintMaxFromGrid() in grid_paint.hpp. Nothing about the cost
/// rules lives here, so they can be tested without a costmap.
///
/// Threading. Nav2 calls updateBounds() and updateCosts() from the costmap's
/// own update thread, while onGrid() runs on the costmap node's executor.
/// `mutex_` therefore guards `grid_`, and only `grid_` -- the message it points
/// at is immutable, so the update methods copy the pointer out and drop the
/// lock before doing any real work.
class TraversabilityLayer : public nav2_costmap_2d::Layer
{
public:
  void onInitialize() override;
  void updateBounds(
    double robot_x, double robot_y, double robot_yaw,
    double * min_x, double * min_y, double * max_x, double * max_y) override;
  void updateCosts(
    nav2_costmap_2d::Costmap2D & master_grid,
    int min_i, int min_j, int max_i, int max_j) override;

  /// Drop out of "current" until the next successful paint. There is nothing
  /// to erase: this layer owns no accumulated buffer, only the last grid it
  /// received, and that stays valid across a reset.
  void reset() override {current_ = false;}

  /// Not clearable. Clearing services target sensor layers that accumulate
  /// stale obstacles; this layer republishes whatever the terrain node last
  /// said, so wiping it would only blind the planner until the next message.
  bool isClearable() override {return false;}

private:
  void onGrid(const nav_msgs::msg::OccupancyGrid::ConstSharedPtr & msg);

  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr sub_;
  nav_msgs::msg::OccupancyGrid::ConstSharedPtr grid_;  ///< guarded by mutex_
  std::mutex mutex_;
  std::string grid_topic_;
  /// Effective value, already validated in onInitialize(); may differ from the
  /// ROS parameter, which keeps whatever was typed. -1 disables the promotion.
  int free_max_occ_{-1};
};

}  // namespace swerve_terrain

#endif  // SWERVE_TERRAIN__TRAVERSABILITY_LAYER_HPP_
