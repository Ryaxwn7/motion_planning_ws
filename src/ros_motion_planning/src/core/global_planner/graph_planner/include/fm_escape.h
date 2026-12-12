#pragma once
#include <algorithm>
#include <cmath>
#include <costmap_2d/cost_values.h>
#include <costmap_2d/costmap_2d.h>
#include <geometry_msgs/PoseStamped.h>
#include <vector>

namespace graph_planner
{
namespace escape
{
using Map = costmap_2d::Costmap2D;
using Pose = geometry_msgs::PoseStamped;

// Distance to occupied cell squares, including unknown space and map edges.
// Cost 253 is inflation, not a measured obstacle. Never modify the map.
inline double clearance(const Map& map, double x, double y, double limit)
{
  const double h = map.getResolution();
  x -= map.getOriginX();
  y -= map.getOriginY();
  const int w = map.getSizeInCellsX(), n = map.getSizeInCellsY();
  double best = std::min({ limit, x, y, w * h - x, n * h - y });
  if (!(best > 0))
    return 0;
  const int left = std::max(0, int((x - best) / h)), right = std::min(w - 1, int((x + best) / h));
  const int bottom = std::max(0, int((y - best) / h)), top = std::min(n - 1, int((y + best) / h));
  for (int j = bottom; j <= top; ++j)
    for (int i = left; i <= right; ++i)
    {
      if (map.getCost(i, j) < costmap_2d::LETHAL_OBSTACLE)
        continue;
      const double dx = std::max({ 0., i * h - x, x - (i + 1) * h });
      const double dy = std::max({ 0., j * h - y, y - (j + 1) * h });
      best = std::min(best, std::hypot(dx, dy));
    }
  return best;
}

// Clearance is 1-Lipschitz. Reserve half a sample interval to cover
// the entire swept disk, including the space between sample points.
inline bool segment(const Map& map, const geometry_msgs::Point& a, const geometry_msgs::Point& b, double floor,
                    double normal, bool outward)
{
  const double length = std::hypot(b.x - a.x, b.y - a.y);
  if (!std::isfinite(length) || length > std::max(0.4, map.getResolution() * 4))
    return false;
  const int count = std::max(1, int(std::ceil(length / (map.getResolution() / 12))));
  const double margin = length / (2 * count);
  // Start with the largest admissible local radius and restore the
  // normal planning envelope over the straight connector.
  const double initial = std::min(normal, clearance(map, a.x, a.y, normal + margin) - margin);
  double previous = 0;
  for (int i = 0; i <= count; ++i)
  {
    double t = double(i) / count;
    double gap = clearance(map, a.x + t * (b.x - a.x), a.y + t * (b.y - a.y), normal + margin);
    const double radius = outward ? initial + t * (normal - initial) : floor;
    if (!(gap > floor + margin) || (outward && (gap + 1e-8 < previous || gap + 1e-8 < radius + margin)))
      return false;
    previous = gap;
  }
  return !outward || previous >= normal;
}

// One bounded retry. Select a nearby cell already in the normal FM velocity field.
template <class Free>
bool findExit(const Map& map, const Pose& start, double floor, double normal, Free free_cell, unsigned& ex,
              unsigned& ey)
{
  const auto& p = start.pose.position;
  unsigned sx, sy;
  if (!(floor > 0 && normal > floor && std::isfinite(normal)) || !std::isfinite(p.x) || !std::isfinite(p.y) ||
      !map.worldToMap(p.x, p.y, sx, sy) || map.getCost(sx, sy) >= costmap_2d::LETHAL_OBSTACLE)
    return false;
  const double gap = clearance(map, p.x, p.y, normal + map.getResolution());
  if (!(gap > floor && gap <= normal))
    return false;
  double best = std::min(0.20, 4 * map.getResolution());
  bool found = false;
  for (int j = int(sy) - 4; j <= int(sy) + 4; ++j)
    for (int i = int(sx) - 4; i <= int(sx) + 4; ++i)
    {
      if (i < 0 || j < 0 || unsigned(i) >= map.getSizeInCellsX() || unsigned(j) >= map.getSizeInCellsY() ||
          !free_cell(i, j))
        continue;
      geometry_msgs::Point q;
      map.mapToWorld(i, j, q.x, q.y);
      const double length = std::hypot(q.x - p.x, q.y - p.y);
      if (length >= best || clearance(map, q.x, q.y, normal) <= normal - 1e-9 ||
          !segment(map, p, q, floor, normal, true))
        continue;
      best = length;
      ex = i;
      ey = j;
      found = true;
    }
  return found;
}
}  // namespace escape
}  // namespace graph_planner
