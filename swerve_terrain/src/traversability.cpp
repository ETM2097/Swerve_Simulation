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

// Implementation of the elevation -> traversability core.
// See traversability.hpp for the contract; this file documents the geometry.

#include "swerve_terrain/traversability.hpp"
#include <cmath>
#include <grid_map_core/iterators/GridMapIterator.hpp>
#include <grid_map_core/iterators/CircleIterator.hpp>

namespace swerve_terrain
{

double hazardToCost(double h, double knee)
{
  if (h >= 1.0) {return 254.0;}
  if (h <= 0.0) {return 0.0;}
  if (h < knee) {
    // Quadratic below the knee. The point is that it starts FLAT: terrain at
    // 20 % of the limit costs 40 * 0.11 = 4, not 40 * 0.33 = 13, so ordinary
    // relief barely registers and the planner is free to use it. A linear ramp
    // here made mildly uneven but perfectly drivable ground expensive enough
    // that routes bent around it.
    const double t = h / knee;
    return 40.0 * t * t;
  }
  // Linear from the knee to 253 = INSCRIBED_INFLATED_OBSTACLE. Stopping one
  // short of 254 keeps LETHAL_OBSTACLE meaning "this crossed the limit"
  // rather than "this got close", which is what the h >= 1.0 branch asserts.
  const double t = (h - knee) / (1.0 - knee);
  return 40.0 + t * 213.0;
}

void computeTraversability(grid_map::GridMap & map, const TraversabilityParams & p)
{
  // Reset to NaN every pass, and do it whether or not the layers already
  // exist. The input is a robot-centric map that scrolls: a cell that has
  // fallen out of view must go back to unknown, not keep the cost it had when
  // it was last seen.
  for (const auto * layer : {"slope", "step", "roughness", "cost"}) {
    if (!map.exists(layer)) {map.add(layer, NAN);}
    map[layer].setConstant(NAN);
  }
  // Cache the layer matrices once. GridMap::at(layer, index) does a string
  // lookup per call, which over a whole map times four layers dominates.
  const grid_map::Matrix & E = map["elevation"];
  grid_map::Matrix & S = map["slope"];
  grid_map::Matrix & ST = map["step"];
  grid_map::Matrix & R = map["roughness"];
  grid_map::Matrix & C = map["cost"];

  // The YAML gives diameters; the iterators want radii.
  const double slope_r = p.slope_window / 2.0;
  const double step_r = p.step_window / 2.0;

  for (grid_map::GridMapIterator it(map); !it.isPastEnd(); ++it) {
    const grid_map::Index i = *it;
    // Never invent terrain: an unobserved centre cell stays unknown in all
    // four output layers, even if its whole neighbourhood is observed.
    if (!std::isfinite(E(i(0), i(1)))) {continue;}
    grid_map::Position centre;
    map.getPosition(i, centre);

    // ------------------------------------------------------------------
    // Least-squares plane fit z = ax + by + c over the window.
    //
    // Coordinates are taken RELATIVE to the centre cell, which keeps the
    // normal equations well conditioned: with absolute map coordinates the
    // sums grow with the robot's distance from the map origin and the
    // determinant loses precision the further it drives.
    // ------------------------------------------------------------------
    double sx = 0, sy = 0, sz = 0, sxx = 0, syy = 0, sxy = 0, sxz = 0, syz = 0;
    int n = 0;
    double zmin = INFINITY, zmax = -INFINITY;
    for (grid_map::CircleIterator ci(map, centre, slope_r); !ci.isPastEnd(); ++ci) {
      const grid_map::Index j = *ci;
      const double z = E(j(0), j(1));
      if (!std::isfinite(z)) {continue;}
      grid_map::Position q;
      map.getPosition(j, q);
      const double x = q.x() - centre.x(), y = q.y() - centre.y();
      sx += x; sy += y; sz += z;
      sxx += x * x; syy += y * y; sxy += x * y;
      sxz += x * z; syz += y * z;
      ++n;
    }
    // Too little evidence for a plane. Leaving the cell unknown is the safe
    // outcome; a fit through three or four points on a rock reads as a
    // perfectly good flat surface.
    if (n < p.min_neighbors) {continue;}
    // Solve the 3x3 normal system (including the intercept) by Cramer's rule.
    // Closed form rather than an Eigen solve because it runs once per map
    // cell and needs no allocation.
    const double nD = static_cast<double>(n);
    const double det = sxx * (syy * nD - sy * sy) - sxy * (sxy * nD - sy * sx) +
      sx * (sxy * sy - syy * sx);
    // Singular: the observed cells are collinear (a single scan line across an
    // otherwise unseen window), so they constrain a plane in one direction
    // only. There is no slope to report, and reporting the arbitrary one that
    // falls out of a near-zero determinant would be worse than saying nothing.
    if (std::abs(det) < 1e-12) {continue;}
    const double a = (sxz * (syy * nD - sy * sy) - sxy * (syz * nD - sy * sz) +
      sx * (syz * sy - syy * sz)) / det;
    const double b = (sxx * (syz * nD - sz * sy) - sxz * (sxy * nD - sy * sx) +
      sx * (sxy * sz - syz * sx)) / det;
    const double c = (sxx * (syy * sz - syz * sy) - sxy * (sxy * sz - syz * sx) +
      sxz * (sxy * sy - syy * sx)) / det;

    // Slope of the fitted plane: the angle between its normal and vertical.
    const double slope = std::atan(std::hypot(a, b));

    // ------------------------------------------------------------------
    // Roughness: RMS residual about the fitted plane.
    //
    // Second pass over the same stencil, because the residuals need the plane
    // that the first pass produced. Slope and roughness are deliberately
    // separate criteria: a smooth 25-degree ramp is drivable and a flat field
    // of fist-sized rocks is not, and only their combination distinguishes the
    // two.
    //
    // Divided by nr rather than by (nr - 3) degrees of freedom, so this is an
    // RMS and not an unbiased standard deviation: with nr near min_neighbors
    // it UNDER-reports roughness, because three of the residuals were spent
    // fitting the plane. Keep that in mind when tuning lethal_roughness at
    // coarse resolutions, where the stencil is small.
    // ------------------------------------------------------------------
    double ss = 0; int nr = 0;
    for (grid_map::CircleIterator ci(map, centre, slope_r); !ci.isPastEnd(); ++ci) {
      const grid_map::Index j = *ci;
      const double z = E(j(0), j(1));
      if (!std::isfinite(z)) {continue;}
      grid_map::Position q;
      map.getPosition(j, q);
      const double pred = a * (q.x() - centre.x()) + b * (q.y() - centre.y()) + c;
      ss += (z - pred) * (z - pred);
      ++nr;
    }
    const double rough = nr > 1 ? std::sqrt(ss / nr) : 0.0;

    // ------------------------------------------------------------------
    // Step: peak-to-peak height over the wheel-sized window.
    //
    // Max minus min and not a fitted quantity, because what stops a wheel is
    // the single worst discontinuity it has to climb, not the average one.
    // Note the degenerate case: if step_window is small enough that the
    // stencil is a single cell, max == min and this criterion is silently
    // disabled -- which is one of the failure modes checkCoverage() reports.
    // ------------------------------------------------------------------
    for (grid_map::CircleIterator ci(map, centre, step_r); !ci.isPastEnd(); ++ci) {
      const grid_map::Index j = *ci;
      const double z = E(j(0), j(1));
      if (!std::isfinite(z)) {continue;}
      zmin = std::min(zmin, z);
      zmax = std::max(zmax, z);
    }
    const double step = std::isfinite(zmin) ? (zmax - zmin) : 0.0;

    S(i(0), i(1)) = static_cast<float>(slope);
    ST(i(0), i(1)) = static_cast<float>(step);
    R(i(0), i(1)) = static_cast<float>(rough);
    // Combine by MAX, not by sum or average: a cell is as dangerous as its
    // worst property. Summing would let three individually harmless criteria
    // add up to a lethal verdict, and averaging would let two good ones hide a
    // genuinely lethal third.
    const double h = std::max({slope / p.lethal_slope, step / p.lethal_step,
        rough / p.lethal_roughness});
    C(i(0), i(1)) = static_cast<float>(hazardToCost(h, p.soft_knee));
  }
}

}  // namespace swerve_terrain
