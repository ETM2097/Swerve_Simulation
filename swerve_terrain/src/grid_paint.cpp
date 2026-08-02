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

// Implementation of the OccupancyGrid -> Costmap2D painting core.
// See grid_paint.hpp for the contract; this file documents how it is met.

#include "swerve_terrain/grid_paint.hpp"
#include <cmath>
#include <algorithm>

namespace swerve_terrain
{

void paintMaxFromGrid(
  const nav_msgs::msg::OccupancyGrid & grid,
  const Transform2D & t,
  nav2_costmap_2d::Costmap2D & master,
  int min_i, int min_j, int max_i, int max_j,
  int free_max_occ)
{
  const double res = grid.info.resolution;
  const double ox = grid.info.origin.position.x;
  const double oy = grid.info.origin.position.y;
  const double c = std::cos(t.yaw), s = std::sin(t.yaw);

  // Clamp to the master. Nav2 derives these bounds from updateBounds(), which
  // is only as good as the TF that produced it: a bad transform must degrade
  // into painting less, never into indexing outside the costmap buffer.
  min_i = std::max(min_i, 0);
  min_j = std::max(min_j, 0);
  max_i = std::min(max_i, static_cast<int>(master.getSizeInCellsX()));
  max_j = std::min(max_j, static_cast<int>(master.getSizeInCellsY()));

  // Iterate over the MASTER and sample the grid, not the other way round: it
  // guarantees every master cell in the window is visited exactly once, so the
  // max rule is applied consistently and no cell is written twice.
  //
  // The cost of that choice is nearest-neighbour sampling. Where the master is
  // coarser than the terrain grid, terrain cells falling between two sample
  // points are never read -- a hazard narrower than one master cell can be
  // missed. Keep the costmap resolution at or below the terrain grid's, which
  // is what the deployed configs do.
  for (int j = min_j; j < max_j; ++j) {
    for (int i = min_i; i < max_i; ++i) {
      double wx, wy;
      master.mapToWorld(i, j, wx, wy);
      // World -> grid: the inverse of `t`, i.e. translate then rotate by -yaw.
      const double dx = wx - t.x, dy = wy - t.y;
      const double gx = c * dx + s * dy;
      const double gy = -s * dx + c * dy;
      const int u = static_cast<int>(std::floor((gx - ox) / res));
      const int v = static_cast<int>(std::floor((gy - oy) / res));
      if (u < 0 || v < 0 || u >= static_cast<int>(grid.info.width) ||
        v >= static_cast<int>(grid.info.height))
      {
        continue;
      }
      const int8_t occ = grid.data[v * grid.info.width + u];
      // -1 is "the terrain layer has nothing to say here", which is not the
      // same as "here is free". Saying nothing must leave the master alone.
      if (occ < 0) {continue;}
      // 0..100 occupancy -> 0..254 cost. Integer division truncates, which
      // only ever rounds a cost DOWN by one unit; the lethal band is handled
      // by kLethalOcc above rather than left to that rounding.
      const unsigned char cost = occ >= kLethalOcc ? 254 :
        static_cast<unsigned char>(occ * 254 / 100);
      const unsigned char cur = master.getCost(i, j);
      const bool unknown = (cur == 255);       // 255 = NO_INFORMATION
      // `occ < kLethalOcc` is the upper bound that free_max_occ is missing:
      // without it a threshold of 100 (or 99) would mark as free exactly the
      // cells this same line paints LETHAL. The invariant lives here and not
      // only in the layer's parameter validation because this core has more
      // than one caller.
      if (unknown && free_max_occ >= 0 && occ <= free_max_occ && occ < kLethalOcc) {
        // OBSERVED free: the terrain says this cell is traversable, so it stops
        // being unknown. Applies only over NO_INFORMATION, which is not a cost
        // but the absence of data: this branch never lowers anything already
        // painted by another layer.
        master.setCost(i, j, 0);               // FREE_SPACE
      } else if (cost > cur && !unknown) {     // ordinary max over a known cost
        master.setCost(i, j, cost);
      } else if (unknown && cost > 0) {
        // NO_INFORMATION is numerically 255, above every real cost, so a plain
        // `cost > cur` max would let unknown swallow every terrain observation.
        // Unknown therefore has to be handled as its own case: the terrain DOES
        // know, so its cost wins outright.
        master.setCost(i, j, cost);
      }
    }
  }
}

}  // namespace swerve_terrain
