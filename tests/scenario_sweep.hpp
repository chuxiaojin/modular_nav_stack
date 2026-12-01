#pragma once

#include "hybrid_astar/grid_map.hpp"
#include "hybrid_astar/planner_config.hpp"
#include "hybrid_astar/vehicle_model.hpp"
#include "test_support.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

namespace scenario_test::sweep {

using namespace hybrid_astar;

inline Pose2D integrateArc(const PathPoint& start, long double distance, long double curvature)
{
    const long double yaw = start.yaw;
    if (curvature == 0.0L) {
        return {static_cast<double>(start.x + distance * std::cos(yaw)),
                static_cast<double>(start.y + distance * std::sin(yaw)), start.yaw};
    }
    const long double end_yaw = yaw + distance * curvature;
    return {static_cast<double>(start.x + (std::sin(end_yaw) - std::sin(yaw)) / curvature),
            static_cast<double>(start.y + (std::cos(yaw) - std::cos(end_yaw)) / curvature),
            static_cast<double>(end_yaw)};
}

// Keep the polygon on the indicated side of a cell edge, including contact.
inline void clip(std::vector<Point2D>& polygon, double Point2D::*axis, double edge, double side)
{
    if (polygon.empty()) {
        return;
    }
    std::vector<Point2D> clipped;
    auto previous = polygon.back();
    for (const auto current : polygon) {
        const double before = side * (previous.*axis - edge);
        const double after = side * (current.*axis - edge);
        if ((before >= 0) != (after >= 0)) {
            const double t = before / (before - after);
            clipped.push_back({previous.x + t * (current.x - previous.x),
                               previous.y + t * (current.y - previous.y)});
        }
        if (after >= 0) {
            clipped.push_back(current);
        }
        previous = current;
    }
    polygon.swap(clipped);
}

// The V1.0 scenario fixtures use small, axis-aligned maps and nonempty arcs.
// Integrate and check geometry directly from the public path and map data.
inline void checkPath(const PlanResult& result, const GridMap& map, const VehicleModel& vehicle,
                      const PlannerConfig& config)
{
    constexpr double tolerance = 1e-10;
    constexpr double max_slice_length = 0.005;
    CHECK(result.success());
    CHECK(result.path.size() >= 2);

    const double front = vehicle.wheelbase + vehicle.front_overhang + config.safety_margin;
    const double rear = vehicle.rear_overhang + config.safety_margin;
    const double half_width = vehicle.width / 2 + config.safety_margin;
    const double radius = std::hypot(std::max(front, rear), half_width);
    const double resolution = map.resolution();
    const double max_x = map.originX() + map.width() * resolution;
    const double max_y = map.originY() + map.height() * resolution;
    std::vector<Point2D> blocked_cells;
    for (std::size_t y = 0; y < map.height(); ++y) {
        for (std::size_t x = 0; x < map.width(); ++x) {
            const auto cell = map.cells()[y * map.width() + x];
            if (cell == CellState::Occupied ||
                (cell == CellState::Unknown && config.unknown_is_obstacle)) {
                blocked_cells.push_back({map.originX() + x * resolution, map.originY() + y * resolution});
            }
        }
    }

    for (std::size_t i = 1; i < result.path.size(); ++i) {
        const auto& start = result.path[i - 1];
        const auto& end = result.path[i];
        const double length = end.accumulated_length - start.accumulated_length;
        CHECK(std::isfinite(length) && length > 0);
        CHECK(start.direction == Direction::Forward || start.direction == Direction::Reverse);
        CHECK(std::abs(start.steering_angle) <= vehicle.max_steering_angle);
        const double direction = start.direction == Direction::Forward ? 1.0 : -1.0;
        const long double curvature = std::tan(static_cast<long double>(start.steering_angle)) /
                                      vehicle.wheelbase;
        const auto predicted = integrateArc(start, direction * length, curvature);
        CHECK_NEAR(predicted.x, end.x, tolerance);
        CHECK_NEAR(predicted.y, end.y, tolerance);
        CHECK_NEAR(std::remainder(predicted.yaw - end.yaw, 2 * kPi), 0.0, tolerance);

        const double slice_count = std::ceil(length / max_slice_length);
        CHECK(slice_count <= std::numeric_limits<int>::max());
        const int slices = static_cast<int>(slice_count);
        const double step = length / slices;
        // A body point moves at most (1 + |curvature| * radius) per unit arc length.
        // Pad the midpoint rectangle by the displacement bound for half a slice.
        const double padding = (1 + std::abs(curvature) * radius) * step / 2 + tolerance;
        const std::array<Point2D, 4> corners{{
            {-rear - padding, -half_width - padding}, {front + padding, -half_width - padding},
            {front + padding, half_width + padding}, {-rear - padding, half_width + padding}}};
        for (int j = 0; j < slices; ++j) {
            const auto mid = integrateArc(start, direction * step * (j + 0.5), curvature);
            const double cosine = std::cos(mid.yaw);
            const double sine = std::sin(mid.yaw);
            std::vector<Point2D> polygon;
            for (const auto corner : corners) {
                const Point2D point{mid.x + cosine * corner.x - sine * corner.y,
                                    mid.y + sine * corner.x + cosine * corner.y};
                CHECK(point.x >= map.originX() && point.x < max_x);
                CHECK(point.y >= map.originY() && point.y < max_y);
                polygon.push_back(point);
            }
            for (const auto cell : blocked_cells) {
                auto overlap = polygon;
                clip(overlap, &Point2D::x, cell.x, 1);
                clip(overlap, &Point2D::x, cell.x + resolution, -1);
                clip(overlap, &Point2D::y, cell.y, 1);
                clip(overlap, &Point2D::y, cell.y + resolution, -1);
                CHECK(overlap.empty());
            }
        }
    }
}

}  // namespace scenario_test::sweep
