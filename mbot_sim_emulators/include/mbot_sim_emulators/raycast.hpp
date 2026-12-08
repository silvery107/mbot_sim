// Exact 2D ray casting through an occupancy grid (ROS-free).
#ifndef MBOT_SIM_EMULATORS__RAYCAST_HPP_
#define MBOT_SIM_EMULATORS__RAYCAST_HPP_

#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>

#include "mbot_sim_emulators/occupancy_grid.hpp"

namespace mbot_sim_emulators
{

struct RayHit
{
  double distance;       // [m] from the ray origin to the boundary of the first occupied cell
  double cos_incidence;  // |cos| of the angle between the ray and the normal of that boundary
};

// Casts a ray from world point (x, y) at world angle `angle` with the
// Amanatides-Woo traversal. Every crossing time is computed from the origin and
// the boundary index, so no error accumulates along the ray. A ray that starts
// inside an occupied cell hits at distance 0. Cells outside the grid are free.
inline std::optional<RayHit> castRay(
  const OccupancyGrid & grid, double x, double y, double angle, double max_range)
{
  constexpr double kInf = std::numeric_limits<double>::infinity();
  if (grid.width <= 0 || grid.height <= 0 || grid.resolution <= 0.0) {
    return std::nullopt;
  }

  // Ray in grid coordinates, measured in cells.
  const double c = std::cos(grid.origin.yaw);
  const double s = std::sin(grid.origin.yaw);
  const double rx = x - grid.origin.x;
  const double ry = y - grid.origin.y;
  const double gx = (c * rx + s * ry) / grid.resolution;
  const double gy = (-s * rx + c * ry) / grid.resolution;
  const double dx = std::cos(angle - grid.origin.yaw);
  const double dy = std::sin(angle - grid.origin.yaw);
  const double max_t = max_range / grid.resolution;

  // Advance a ray that starts outside the grid to where it enters it (slab test).
  double t = 0.0;
  bool crossed_x = true;  // axis of the last boundary crossed
  if (gx < 0.0 || gx >= grid.width || gy < 0.0 || gy >= grid.height) {
    double t_exit = max_t;
    const double p[2] = {gx, gy};
    const double d[2] = {dx, dy};
    const double size[2] = {static_cast<double>(grid.width), static_cast<double>(grid.height)};
    for (int axis = 0; axis < 2; ++axis) {
      if (d[axis] == 0.0) {
        if (p[axis] < 0.0 || p[axis] >= size[axis]) {
          return std::nullopt;
        }
        continue;
      }
      const double t_a = (0.0 - p[axis]) / d[axis];
      const double t_b = (size[axis] - p[axis]) / d[axis];
      const double t_near = std::min(t_a, t_b);
      if (t_near > t) {
        t = t_near;
        crossed_x = axis == 0;
      }
      t_exit = std::min(t_exit, std::max(t_a, t_b));
    }
    if (t > t_exit) {
      return std::nullopt;
    }
  }

  int ix = std::clamp(static_cast<int>(std::floor(gx + t * dx)), 0, grid.width - 1);
  int iy = std::clamp(static_cast<int>(std::floor(gy + t * dy)), 0, grid.height - 1);
  const int step_x = dx > 0.0 ? 1 : (dx < 0.0 ? -1 : 0);
  const int step_y = dy > 0.0 ? 1 : (dy < 0.0 ? -1 : 0);

  while (true) {
    if (grid.occupied(ix, iy)) {
      return RayHit{t * grid.resolution, crossed_x ? std::abs(dx) : std::abs(dy)};
    }
    const double t_x = step_x == 0 ? kInf : (ix + (step_x > 0 ? 1 : 0) - gx) / dx;
    const double t_y = step_y == 0 ? kInf : (iy + (step_y > 0 ? 1 : 0) - gy) / dy;
    if (t_x <= t_y) {
      t = t_x;
      ix += step_x;
      crossed_x = true;
    } else {
      t = t_y;
      iy += step_y;
      crossed_x = false;
    }
    if (t > max_t || ix < 0 || ix >= grid.width || iy < 0 || iy >= grid.height) {
      return std::nullopt;
    }
  }
}

}  // namespace mbot_sim_emulators

#endif  // MBOT_SIM_EMULATORS__RAYCAST_HPP_
