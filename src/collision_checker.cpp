#include "hybrid_astar/collision_checker.hpp"
#include "primitive_checks.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <utility>

namespace hybrid_astar {
namespace {

struct Vector2 {
    long double x;
    long double y;
};

struct Interval {
    long double min;
    long double max;

    bool overlaps(const Interval& other) const
    {
        return min <= other.max && other.min <= max;
    }
};

Interval projectCorners(const std::array<Vector2, 4>& corners, Vector2 axis)
{
    const auto dot = [axis](Vector2 point) { return point.x * axis.x + point.y * axis.y; };
    const auto first = dot(corners.front());
    Interval projection{first, first};
    for (const auto corner : corners) {
        const auto value = dot(corner);
        projection.min = std::min(projection.min, value);
        projection.max = std::max(projection.max, value);
    }
    return projection;
}

Interval projectCell(Interval x, Interval y, Vector2 axis)
{
    const auto x1 = x.min * axis.x;
    const auto x2 = x.max * axis.x;
    const auto y1 = y.min * axis.y;
    const auto y2 = y.max * axis.y;
    return {std::min(x1, x2) + std::min(y1, y2), std::max(x1, x2) + std::max(y1, y2)};
}

template <typename Predicate>
std::size_t firstMatchingCell(std::size_t size, Predicate matches)
{
    std::size_t first = 0;
    while (first < size) {
        const auto middle = first + (size - first) / 2;
        if (matches(middle)) {
            size = middle;
        } else {
            first = middle + 1;
        }
    }
    return first;
}

struct GridAxis {
    long double origin_from_axle;
    long double end_from_axle;
    double resolution;
    std::size_t size;

    long double edge(std::size_t index) const
    {
        // The last cell reaches the published bound when it is representable.
        if (index == size && std::isfinite(end_from_axle)) {
            return end_from_axle;
        }
        // Round grid offsets at map precision before translating them. Keeping the
        // translation relative to the axle preserves small cells at large origins.
        const double offset = static_cast<double>(index) * resolution;
        if (std::isfinite(offset)) {
            return origin_from_axle + offset;
        }
        return std::fma(static_cast<long double>(index), static_cast<long double>(resolution),
                        origin_from_axle);
    }

    std::pair<std::size_t, std::size_t> intersectingCells(Interval extent) const
    {
        const auto begin = firstMatchingCell(size, [&](std::size_t cell) {
            return edge(cell + 1) >= extent.min;
        });
        const auto end = firstMatchingCell(size, [&](std::size_t cell) {
            return edge(cell) > extent.max;
        });
        return {begin, end};
    }
};

}  // namespace

CollisionChecker::CollisionChecker(const GridMap& map, const VehicleModel& vehicle,
                                   bool unknown_is_obstacle, double safety_margin)
    : map_(map), local_corners_(localFootprint(vehicle, safety_margin)),
      unknown_is_obstacle_(unknown_is_obstacle)
{
}

bool CollisionChecker::isPoseCollision(const Pose2D& pose) const
{
    if (!std::isfinite(pose.x) || !std::isfinite(pose.y) || !std::isfinite(pose.yaw)) {
        return true;
    }

    const auto cosine = std::cos(static_cast<long double>(pose.yaw));
    const auto sine = std::sin(static_cast<long double>(pose.yaw));
    const Vector2 longitudinal_axis{cosine, sine};
    const Vector2 lateral_axis{-sine, cosine};
    std::array<Vector2, 4> rotated_corners;
    std::transform(local_corners_.begin(), local_corners_.end(), rotated_corners.begin(),
                   [&](Point2D corner) -> Vector2 {
                       return {corner.x * cosine - corner.y * sine,
                               corner.x * sine + corner.y * cosine};
                   });

    const auto world_x = projectCorners(rotated_corners, {1, 0});
    const auto world_y = projectCorners(rotated_corners, {0, 1});
    const GridAxis grid_x{static_cast<long double>(map_.originX()) - pose.x,
                          static_cast<long double>(map_.worldMaxX()) - pose.x,
                          map_.resolution(), map_.width()};
    const GridAxis grid_y{static_cast<long double>(map_.originY()) - pose.y,
                          static_cast<long double>(map_.worldMaxY()) - pose.y,
                          map_.resolution(), map_.height()};
    if (world_x.min < grid_x.origin_from_axle || world_x.max >= grid_x.edge(grid_x.size) ||
        world_y.min < grid_y.origin_from_axle || world_y.max >= grid_y.edge(grid_y.size)) {
        return true;
    }

    // The candidate ranges enforce overlap along both world axes. A cell
    // intersects the body if it also overlaps along the two vehicle axes.
    const auto [first_x, end_x] = grid_x.intersectingCells(world_x);
    const auto [first_y, end_y] = grid_y.intersectingCells(world_y);
    const auto body_length = projectCorners(rotated_corners, longitudinal_axis);
    const auto body_width = projectCorners(rotated_corners, lateral_axis);
    const auto& cells = map_.cells();
    for (auto y = first_y; y < end_y; ++y) {
        const Interval cell_y{grid_y.edge(y), grid_y.edge(y + 1)};
        for (auto x = first_x; x < end_x; ++x) {
            const auto state = cells[y * grid_x.size + x];
            if (state == CellState::Occupied ||
                (unknown_is_obstacle_ && state == CellState::Unknown)) {
                const Interval cell_x{grid_x.edge(x), grid_x.edge(x + 1)};
                if (body_length.overlaps(projectCell(cell_x, cell_y, longitudinal_axis)) &&
                    body_width.overlaps(projectCell(cell_x, cell_y, lateral_axis))) {
                    return true;
                }
            }
        }
    }
    return false;
}

bool CollisionChecker::isPrimitiveCollision(const MotionPrimitive& primitive) const
{
    return detail::primitiveCollision(*this, primitive, {});
}

bool detail::primitiveCollision(const CollisionChecker& checker, const MotionPrimitive& primitive,
                                const Checkpoint& check)
{
    for (std::size_t i = 0; i < primitive.samples.size(); ++i) {
        if (i != 0 && i % 256 == 0 && check) {
            check();
        }
        if (checker.isPoseCollision(primitive.samples[i])) {
            return true;
        }
    }
    return false;
}

}  // namespace hybrid_astar
