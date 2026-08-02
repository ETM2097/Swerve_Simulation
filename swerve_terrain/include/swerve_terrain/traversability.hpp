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

// Pure C++ core that turns an elevation map into a traversability cost map.
//
// TraversabilityNode is the ROS wrapper: it owns the subscriptions, the
// publishers and the coverage warnings, and calls straight into here.

#ifndef SWERVE_TERRAIN__TRAVERSABILITY_HPP_
#define SWERVE_TERRAIN__TRAVERSABILITY_HPP_

#include <grid_map_core/GridMap.hpp>

namespace swerve_terrain
{

/// Geometry of the vehicle, expressed as what the terrain is allowed to do.
///
/// The window sizes are DIAMETERS in metres and are halved into radii before
/// use. They must be read together with the map resolution: what the code
/// actually works with is the integer stencil a CircleIterator returns at that
/// radius, and a window narrower than roughly two cells collapses the criterion
/// it feeds. TraversabilityNode::checkCoverage() exists to catch exactly that.
struct TraversabilityParams
{
  /// Diameter of the plane-fit window, in metres. Sets the spatial scale of
  /// both slope and roughness: too small and every measurement dip reads as a
  /// slope, too large and a real step is averaged into a gentle ramp.
  double slope_window{0.24};
  /// Diameter of the step window, in metres. Sized to the wheel, because what
  /// makes a height discontinuity lethal is whether the wheel can climb it.
  double step_window{0.25};
  /// Slope at which a cell is fully lethal, in radians (28 degrees).
  double lethal_slope{0.4887};
  /// Max-minus-min height inside the step window at which a cell is fully
  /// lethal, in metres.
  double lethal_step{0.12};
  /// Standard deviation of the residual about the fitted plane at which a cell
  /// is fully lethal, in metres.
  double lethal_roughness{0.06};
  /// Fraction of the lethal value at which the cost curve stops being gentle
  /// and starts climbing hard. See hazardToCost().
  double soft_knee{0.6};
  /// Minimum number of observed cells inside the plane-fit window. Below this
  /// the fit is discarded and the cell is left unknown (NaN), because a plane
  /// through too few points is not an estimate of anything.
  int min_neighbors{6};
};

/// Derive "slope", "step", "roughness" and "cost" from `map`'s "elevation"
/// layer, creating the layers if absent and overwriting them if present.
///
/// Cells whose elevation is unobserved, or whose window holds fewer than
/// `p.min_neighbors` observed cells, or whose normal system is singular, are
/// left NaN in all four layers. Unknown stays unknown -- this function never
/// guesses terrain it has no evidence for.
///
/// Costs are on the Nav2 scale: 0 free, 253 the top of the graded ramp,
/// 254 lethal.
void computeTraversability(grid_map::GridMap & map, const TraversabilityParams & p);

/// Map a normalised hazard onto a Nav2 cost.
///
/// `h` is the hazard relative to the lethal limit: 0 is perfectly benign, 1 is
/// exactly at the limit. `knee` is where the curve changes character.
///
///   h <= 0      -> 0     free
///   h <  knee   -> quadratic ramp up to 40; mild terrain stays cheap, so the
///                  planner is not pushed off usable ground by minor relief
///   h <  1      -> linear 40 -> 253; 253 is INSCRIBED_INFLATED_OBSTACLE, one
///                  below lethal, so the graded ramp never quite claims a cell
///                  is fatal
///   h >= 1      -> 254   LETHAL_OBSTACLE, reached only by crossing the limit
double hazardToCost(double h, double knee);

}  // namespace swerve_terrain

#endif  // SWERVE_TERRAIN__TRAVERSABILITY_HPP_
