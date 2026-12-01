#include "hybrid_astar/collision_checker.hpp"
#include "hybrid_astar/math_utils.hpp"
#include "grid_coordinates.hpp"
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

using detail::Interval;

Interval projectCell(Interval x, Interval y, Vector2 axis)
{
    const auto x1 = x.min * axis.x;
    const auto x2 = x.max * axis.x;
    const auto y1 = y.min * axis.y;
    const auto y2 = y.max * axis.y;
    return {std::min(x1, x2) + std::min(y1, y2), std::max(x1, x2) + std::max(y1, y2)};
}

struct Box {
    Interval x, y;

    Box padded(long double by) const
    {
        return {{x.min - by, x.max + by}, {y.min - by, y.max + by}};
    }
};

Box footprintBox(detail::FootprintExtents extents)
{
    return {{-extents.rear, extents.front}, {-extents.side, extents.side}};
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
    detail::AnchoredGridAxis grid_x, grid_y;
    bool unknown_is_obstacle;
    const detail::Checkpoint& check;

    MapQuery(const GridMap& map, const Pose2D& origin, bool unknown, const detail::Checkpoint& check)
        : map(map), grid_x({map.originX(), map.resolution(), map.width()}, origin.x),
          grid_y({map.originY(), map.resolution(), map.height()}, origin.y),
          unknown_is_obstacle(unknown), check(check) {}

    bool intersects(Box box, Placement pose) const;
};

bool MapQuery::intersects(Box box, Placement pose) const
{
    const auto rotated = rotatedBounds(box, pose.heading);
    const auto world_x = detail::translate(rotated.x, pose.offset.x);
    const auto world_y = detail::translate(rotated.y, pose.offset.y);
    // Each outer edge encloses one exact translated limit. A representable
    // maximum is strictly inside iff it is below the limit rounded upward,
    // including equality to the lower of two adjacent rounding endpoints.
    if (!(world_x.min >= grid_x.edge(0).max && world_x.max < grid_x.edge(grid_x.size()).max &&
          world_y.min >= grid_y.edge(0).max && world_y.max < grid_y.edge(grid_y.size()).max)) {
        return true;
    }

    // The candidate ranges enforce overlap along both world axes. A cell
    // intersects the body if it also overlaps along the two vehicle axes.
    const auto [first_x, end_x] = grid_x.intersectingCells(world_x);
    const auto [first_y, end_y] = grid_y.intersectingCells(world_y);
    const Vector2 lateral_axis{-pose.heading.y, pose.heading.x};
    const auto& cells = map.cells();
    std::size_t visited = 0;
    for (auto y = first_y; y < end_y; ++y) {
        // Clip to the query's AABB before projecting a potentially enormous cell.
        const auto cell_y = detail::translate({std::max(world_y.min, grid_y.edge(y).min),
                                               std::min(world_y.max, grid_y.edge(y + 1).max)},
                                              -pose.offset.y);
        for (auto x = first_x; x < end_x; ++x) {
            if (++visited % 256 == 0 && check) {
                check();
            }
            const auto state = cells[y * grid_x.size() + x];
            if (state == CellState::Occupied ||
                (unknown_is_obstacle && state == CellState::Unknown)) {
                const auto cell_x = detail::translate({std::max(world_x.min, grid_x.edge(x).min),
                                                       std::min(world_x.max, grid_x.edge(x + 1).max)},
                                                      -pose.offset.x);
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
    : map_(map), extents_(detail::footprintExtents(vehicle, safety_margin)),
      wheelbase_(vehicle.wheelbase), unknown_is_obstacle_(unknown_is_obstacle)
{
}

bool CollisionChecker::isPoseCollision(const Pose2D& pose) const
{
    if (!finitePose(pose)) {
        return true;
    }
    const long double yaw = normalizeAngle(pose.yaw);
    return MapQuery{map_, pose, unknown_is_obstacle_, {}}.intersects(
        footprintBox(extents_), {{0, 0}, {std::cos(yaw), std::sin(yaw)}});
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
    const auto body = footprintBox(checker.extents_);
    const long double radius = checker.extents_.radius();
    // Use the same steering curvature as the sampler.
    const auto curvature = std::tan(primitive.steering_angle) / static_cast<long double>(checker.wheelbase_);
    const ArcSweep sweep{query, body, radius, curvature};
    const long double length = primitive.arc_length;
    const auto step = (primitive.direction == Direction::Forward ? length : -length) / (samples.size() - 1);
    const auto bounds = sweep.enclosure(step);
    const long double yaw = normalizeAngle(samples.front().yaw);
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
            (static_cast<long double>(normalizeAngle(sample.yaw)) - yaw) - curvature * (i * step), revolution);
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
