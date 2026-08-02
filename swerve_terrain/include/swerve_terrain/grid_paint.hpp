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

// Pure C++ core of the OccupancyGrid -> Costmap2D painting.


#ifndef SWERVE_TERRAIN__GRID_PAINT_HPP_
#define SWERVE_TERRAIN__GRID_PAINT_HPP_

#include <nav2_costmap_2d/costmap_2d.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>

namespace swerve_terrain
{

/// 2D pose of the grid's frame expressed in the costmap's global frame.
///
/// Only x, y and yaw: a Costmap2D has no way to represent roll or pitch, so
/// carrying the full 3D transform would invite callers to believe an out-of-plane
/// component was being honoured when it can only ever be discarded.
struct Transform2D
{
  double x{0}, y{0}, yaw{0};
};

/// Occupancy at or above which a cell is painted LETHAL_OBSTACLE (254) instead
/// of a linearly rescaled cost.
///
/// It sits one step below the top of the OccupancyGrid's 0..100 range so that
/// the quantisation of the traversability node's 0..254 -> 0..100 conversion
/// cannot silently demote a lethal cell to merely expensive. It is also the
/// bound that `free_max_occ` is validated against, in both this core and the
/// layer's parameter check.
constexpr int kLethalOcc = 99;

/// Paint `grid` into `master` over the [min_i, max_i) x [min_j, max_j) window.
///
/// The window is clamped to the master costmap, so out-of-range bounds are a
/// no-op rather than a buffer overrun; Nav2 passes bounds derived from
/// updateBounds(), which are only as trustworthy as the TF that produced them.
///
/// Three rules decide each cell, in this order:
///   - `grid` says unknown (occ < 0)          -> leave the master untouched
///   - master is NO_INFORMATION and the terrain says "observed and at most
///     `free_max_occ`"                        -> write FREE_SPACE
///   - otherwise                              -> take the max of the existing
///                                               cost and the terrain cost
/// The asymmetry matters: this layer may raise a cost or resolve an unknown,
/// but it never lowers a cost another layer has already asserted.
///
/// \param grid           terrain costmap, 0..100 occupancy, -1 = unknown.
/// \param grid_to_costmap pose of `grid`'s frame in the master's global frame.
/// \param master         costmap written in place; caller holds its lock.
/// \param min_i,min_j    inclusive lower bound of the update window, in cells.
/// \param max_i,max_j    exclusive upper bound of the update window, in cells.
/// \param free_max_occ   -1 disables the unknown -> FREE_SPACE promotion.
///                       >= 0 promotes cells whose occupancy is at most this.
///                       Values >= kLethalOcc are refused by the core itself.
void paintMaxFromGrid(
  const nav_msgs::msg::OccupancyGrid & grid,
  const Transform2D & grid_to_costmap,
  nav2_costmap_2d::Costmap2D & master,
  int min_i, int min_j, int max_i, int max_j,
  int free_max_occ = -1);

}  // namespace swerve_terrain

#endif  // SWERVE_TERRAIN__GRID_PAINT_HPP_
