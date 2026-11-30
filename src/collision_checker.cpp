#include "hybrid_astar/collision_checker.hpp"
#include "primitive_checks.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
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
    long double origin_from_start;
    long double origin_residual;
    long double end_from_start;
    double origin;
    double resolution;
    std::size_t size;

    GridAxis(double origin, long double end, long double start, double step, std::size_t count)
        : origin_from_start(origin - start), end_from_start(end - start),
          origin(origin), resolution(step), size(count)
    {
        // Error-free sum of origin and -start (FastTwoSum, larger magnitude first).
        // Cancellation with an interior cell offset can expose these low bits.
        origin_residual = std::abs(origin) >= std::abs(start)
            ? -start - (origin_from_start - origin) : origin - (origin_from_start + start);
    }

    Interval edge(std::size_t index, long double axle_offset) const
    {
        // The last cell reaches the published bound when it is representable.
        if (index == size && std::isfinite(end_from_start)) {
            const auto edge = end_from_start - axle_offset;
            return {edge, edge};
        }
        const double cell_index = static_cast<double>(index);
        const double rounded_offset = cell_index * resolution;
        constexpr auto max_exact_index = 1ULL << std::numeric_limits<double>::digits;
        const bool finite_offset = index <= max_exact_index && std::isfinite(rounded_offset);
        const bool exact_offset = finite_offset && std::fma(cell_index, resolution, -rounded_offset) == 0;
        // Fuse an inexact product with the translation before subtracting the
        // subarc displacement. Cancellation can expose the product's low bits.
        const auto edge_from_start = exact_offset ? origin_from_start + rounded_offset
            : std::fma(static_cast<long double>(index), static_cast<long double>(resolution),
                       origin_from_start);
        const auto translated = (edge_from_start + origin_residual) - axle_offset;
        // Preserve closed contact at the old rounded-offset line when it
        // agrees with the fused world line at public coordinate precision.
        if (!exact_offset && finite_offset && index < size) {
            const double world_line = origin + rounded_offset;
            if (std::isfinite(world_line) && world_line == std::fma(cell_index, resolution, origin)) {
                const auto rounded = (origin_from_start + rounded_offset + origin_residual) - axle_offset;
                return {std::min(translated, rounded), std::max(translated, rounded)};
            }
        }
        return {translated, translated};
    }

    std::pair<std::size_t, std::size_t> intersectingCells(Interval extent, long double axle_offset) const
    {
        const auto begin = firstMatchingCell(size, [&](std::size_t cell) {
            return edge(cell + 1, axle_offset).max >= extent.min;
        });
        const auto end = firstMatchingCell(size, [&](std::size_t cell) {
            return edge(cell, axle_offset).min > extent.max;
        });
        return {begin, end};
    }
};

struct Box {
    Interval x, y;

    Box padded(long double by) const
    {
        return {{x.min - by, x.max + by}, {y.min - by, y.max + by}};
    }
};

Box footprintBox(const std::array<Point2D, 4>& corners)
{
    return {{corners[0].x, corners[1].x}, {corners[0].y, corners[2].y}};
}

Box rotatedBounds(Box box, Vector2 heading)
{
    return {projectCell(box.x, box.y, {heading.x, -heading.y}),
            projectCell(box.x, box.y, {heading.y, heading.x})};
}

struct Placement {
    Vector2 offset;   // World-axis displacement relative to the primitive start.
    Vector2 heading;  // Unit vector along the vehicle length.
};

Vector2 rotate(Vector2 p, Vector2 heading)
{
    return {p.x * heading.x - p.y * heading.y, p.x * heading.y + p.y * heading.x};
}

Placement compose(Placement start, Placement displacement)
{
    const auto delta = rotate(displacement.offset, start.heading);
    return {{start.offset.x + delta.x, start.offset.y + delta.y},
            rotate(displacement.heading, start.heading)};
}

// Constant-curvature transform in the start frame. The chord form also works
// close to zero steering; the signed, unwrapped turn retains complete circles.
Placement arcTransform(long double distance, long double curvature)
{
    if (curvature == 0) {
        return {{distance, 0}, {1, 0}};
    }
    const long double half = curvature * distance / 2;
    const auto c = std::cos(half);
    const auto s = std::sin(half);
    const auto chord = half == 0 ? distance : distance * (s / half);
    return {{chord * c, chord * s}, {c * c - s * s, 2 * s * c}};
}

struct MapQuery {
    const GridMap& map;
    GridAxis grid_x, grid_y;
    bool unknown_is_obstacle;
    const detail::Checkpoint& check;

    MapQuery(const GridMap& map, const Pose2D& origin, bool unknown, const detail::Checkpoint& check)
        : map(map), grid_x(map.originX(), map.worldMaxX(), origin.x, map.resolution(), map.width()),
          grid_y(map.originY(), map.worldMaxY(), origin.y, map.resolution(), map.height()),
          unknown_is_obstacle(unknown), check(check) {}

    bool intersects(Box box, Placement pose) const;
};

bool MapQuery::intersects(Box box, Placement pose) const
{
    const auto [world_x, world_y] = rotatedBounds(box, pose.heading);
    if (!(world_x.min >= grid_x.edge(0, pose.offset.x).min &&
          world_x.max < grid_x.edge(grid_x.size, pose.offset.x).max &&
          world_y.min >= grid_y.edge(0, pose.offset.y).min &&
          world_y.max < grid_y.edge(grid_y.size, pose.offset.y).max)) {
        return true;
    }

    // The candidate ranges enforce overlap along both world axes. A cell
    // intersects the body if it also overlaps along the two vehicle axes.
    const auto [first_x, end_x] = grid_x.intersectingCells(world_x, pose.offset.x);
    const auto [first_y, end_y] = grid_y.intersectingCells(world_y, pose.offset.y);
    const Vector2 lateral_axis{-pose.heading.y, pose.heading.x};
    const auto& cells = map.cells();
    std::size_t visited = 0;
    for (auto y = first_y; y < end_y; ++y) {
        // Clip to the query's AABB before projecting a potentially enormous cell.
        const Interval cell_y{std::max(world_y.min, grid_y.edge(y, pose.offset.y).min),
                              std::min(world_y.max, grid_y.edge(y + 1, pose.offset.y).max)};
        for (auto x = first_x; x < end_x; ++x) {
            if (++visited % 256 == 0 && check) {
                check();
            }
            const auto state = cells[y * grid_x.size + x];
            if (state == CellState::Occupied ||
                (unknown_is_obstacle && state == CellState::Unknown)) {
                const Interval cell_x{std::max(world_x.min, grid_x.edge(x, pose.offset.x).min),
                                      std::min(world_x.max, grid_x.edge(x + 1, pose.offset.x).max)};
                if (box.x.overlaps(projectCell(cell_x, cell_y, pose.heading)) &&
                    box.y.overlaps(projectCell(cell_x, cell_y, lateral_axis))) {
                    return true;
                }
            }
        }
    }
    return false;
}

struct ArcSweep {
    const MapQuery& query;
    Box body;
    long double radius;
    long double curvature;

    Box enclosure(long double distance) const
    {
        const auto end = arcTransform(distance, curvature);
        const auto bounds = rotatedBounds(body, end.heading);
        const Box hull{{std::min(body.x.min, end.offset.x + bounds.x.min),
                        std::max(body.x.max, end.offset.x + bounds.x.max)},
                       {std::min(body.y.min, end.offset.y + bounds.y.min),
                        std::max(body.y.max, end.offset.y + bounds.y.max)}};
        // For every body point |p''(s)| <= |k| (1 + |k| radius).
        // Its maximum deviation from linear endpoint interpolation is M ds²/8.
        const auto turn = std::abs(distance * curvature);
        return hull.padded(turn * (std::abs(distance) + radius * turn) / 8);
    }

    bool collision(Placement start, long double distance, Box bounds, long double uncertainty,
                   unsigned depth = 0) const
    {
        if (!query.intersects(bounds.padded(uncertainty), start)) {
            return false;
        }
        // The straight extrusion is a rectangle in the start frame. Curved
        // leaves that still overlap are blocked, including tangencies.
        const auto motion = std::abs(distance) * (1 + std::abs(curvature) * radius);
        const auto tolerance = 1e-6L * std::min<long double>(query.map.resolution(), radius);
        if (curvature == 0 || depth == 20 || motion <= tolerance) {
            return true;
        }
        if (query.check) {
            query.check();
        }
        const auto half = distance / 2;
        const auto middle = compose(start, arcTransform(half, curvature));
        if (query.intersects(body, middle)) {
            return true;
        }
        const auto child = enclosure(half);
        return collision(start, half, child, uncertainty, depth + 1) ||
               collision(middle, half, child, uncertainty, depth + 1);
    }
};

bool finitePose(const Pose2D& pose)
{
    return std::isfinite(pose.x) && std::isfinite(pose.y) && std::isfinite(pose.yaw);
}

}  // namespace

CollisionChecker::CollisionChecker(const GridMap& map, const VehicleModel& vehicle,
                                   bool unknown_is_obstacle, double safety_margin)
    : map_(map), local_corners_(localFootprint(vehicle, safety_margin)),
      wheelbase_(vehicle.wheelbase), unknown_is_obstacle_(unknown_is_obstacle)
{
}

bool CollisionChecker::isPoseCollision(const Pose2D& pose) const
{
    if (!finitePose(pose)) {
        return true;
    }
    const auto yaw = static_cast<long double>(pose.yaw);
    return MapQuery{map_, pose, unknown_is_obstacle_, {}}.intersects(
        footprintBox(local_corners_), {{0, 0}, {std::cos(yaw), std::sin(yaw)}});
}

bool CollisionChecker::isPrimitiveCollision(const MotionPrimitive& primitive) const
{
    return detail::PrimitiveChecks::collision(*this, primitive, {});
}

bool detail::PrimitiveChecks::collision(const CollisionChecker& checker,
                                        const MotionPrimitive& primitive, const Checkpoint& check)
{
    const auto& samples = primitive.samples;
    if (samples.size() < 2 || !finitePose(samples.front()) ||
        !std::isfinite(primitive.arc_length) || primitive.arc_length <= 0 ||
        !std::isfinite(primitive.steering_angle) ||
        (primitive.direction != Direction::Forward && primitive.direction != Direction::Reverse)) {
        return true;
    }

    const MapQuery query{checker.map_, samples.front(), checker.unknown_is_obstacle_, check};
    const auto body = footprintBox(checker.local_corners_);
    const long double radius = std::hypot(std::max(-body.x.min, body.x.max), body.y.max);
    // Use the same steering curvature as the sampler.
    const auto curvature = std::tan(primitive.steering_angle) / static_cast<long double>(checker.wheelbase_);
    const ArcSweep sweep{query, body, radius, curvature};
    const long double length = primitive.arc_length;
    const auto step = (primitive.direction == Direction::Forward ? length : -length) / (samples.size() - 1);
    const auto bounds = sweep.enclosure(step);
    const long double yaw = samples.front().yaw;
    const Placement root{{0, 0}, {std::cos(yaw), std::sin(yaw)}};
    auto start = root;
    long double start_error = 0;
    // Account for the precision of the public double commands as well as
    // the translated long-double transforms and recursive projections.
    const auto roundoff = 64 * std::numeric_limits<double>::epsilon() *
                          (length + radius) * (1 + std::abs(curvature * length));
    const auto revolution = 2 * std::acos(-1.0L);
    for (std::size_t i = 1; i < samples.size(); ++i) {
        if (i % 256 == 0 && check) {
            check();
        }
        const auto& sample = samples[i];
        if (!finitePose(sample)) {
            return true;
        }
        const auto end = compose(root, arcTransform(i * step, curvature));
        const long double dx = (static_cast<long double>(sample.x) - samples.front().x) - end.offset.x;
        const long double dy = (static_cast<long double>(sample.y) - samples.front().y) - end.offset.y;
        // Enclose both the ideal primitive and each returned pose's outgoing
        // arc. A heading discrepancy shifts points within radius + |step|
        // of the axle by at most that radius times the angular discrepancy.
        const long double turn_error = std::remainder(
            (static_cast<long double>(sample.yaw) - yaw) - curvature * (i * step), revolution);
        const auto end_error = std::abs(dx) + std::abs(dy) +
                               std::abs(turn_error) * (radius + std::abs(step));
        const auto uncertainty = roundoff + std::max(start_error, end_error);
        if (!std::isfinite(end_error) || !std::isfinite(uncertainty) ||
            sweep.collision(start, step, bounds, uncertainty)) {
            return true;
        }
        start = end;
        start_error = end_error;
    }
    return false;
}

}  // namespace hybrid_astar
