#pragma once

#include "hybrid_astar/collision_checker.hpp"
#include "hybrid_astar/planner.hpp"
#include "test_support.hpp"

#include <chrono>
#include <cmath>
#include <cstddef>
#include <utility>
#include <vector>

namespace scenario_test {

using namespace hybrid_astar;

inline constexpr VehicleModel vehicle{1.0, 0.6, 0.2, 0.2, kPi / 6.0};

inline PlannerConfig scenarioConfig()
{
    PlannerConfig config;
    config.primitive_length = 0.5;
    config.theta_bins = 36;
    config.steering_fractions = {-1.0, -0.5, 0.0, 0.5, 1.0};
    config.max_expansions = 500000;
    config.max_planning_time = std::chrono::seconds{30};
    config.heuristic_type = HeuristicType::ObstacleAware;
    return config;
}

// The predicate specifies interior obstacles using cell indices from the lower left.
template <class IsObstacle>
GridMap borderedMap(int width, int height, IsObstacle is_obstacle)
{
    std::vector<CellState> cells(static_cast<std::size_t>(width) * height, CellState::Free);
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            if (x == 0 || x == width - 1 || y == 0 || y == height - 1 || is_obstacle(x, y)) {
                cells.at(static_cast<std::size_t>(y) * width + x) = CellState::Occupied;
            }
        }
    }
    return GridMap(width, height, 0.5, 0.0, 0.0, std::move(cells));
}

inline GridMap openMap(int width, int height)
{
    return borderedMap(width, height, [](int, int) { return false; });
}

inline GridMap wallMap(int height, int gap_first, int gap_last)
{
    return borderedMap(30, height, [=](int x, int y) {
        return x == 15 && (y < gap_first || y > gap_last);
    });
}

inline GridMap sealedMap()
{
    return borderedMap(30, 30, [](int x, int y) {
        return ((x == 17 || x == 25) && y >= 17 && y <= 25) ||
               ((y == 17 || y == 25) && x >= 17 && x <= 25);
    });
}

inline Pose2D poseOf(const PathPoint& point)
{
    return {point.x, point.y, point.yaw};
}

inline void checkValidPath(const PlanResult& result, const GridMap& map, const Pose2D& start,
                           const Pose2D& goal, const PlannerConfig& config)
{
    constexpr double epsilon = 1e-12;
    CHECK(result.status == PlanStatus::SUCCESS);
    CHECK(!result.path.empty());
    const auto& first = result.path.front();
    const auto& last = result.path.back();
    CHECK_NEAR(first.x, start.x, epsilon);
    CHECK_NEAR(first.y, start.y, epsilon);
    CHECK_NEAR(shortestAngleDifference(first.yaw, start.yaw), 0.0, epsilon);
    CHECK(first.accumulated_length == 0.0);
    CHECK(last.direction == Direction::None);
    CHECK(last.steering_angle == 0.0);
    const double position_error = std::hypot(last.x - goal.x, last.y - goal.y);
    const double yaw_error = std::abs(shortestAngleDifference(last.yaw, goal.yaw));
    CHECK(position_error <= config.position_tolerance);
    CHECK(yaw_error <= config.yaw_tolerance);

    const CollisionChecker checker(map, vehicle, config.unknown_is_obstacle, config.safety_margin);
    double reverse_distance = 0.0;
    std::size_t switches = 0;
    Direction previous = Direction::None;
    for (std::size_t i = 0; i < result.path.size(); ++i) {
        const auto& source = result.path[i];
        const auto pose = poseOf(source);
        CHECK(std::isfinite(source.accumulated_length));
        CHECK(!checker.isPoseCollision(pose));
        if (i + 1 == result.path.size()) {
            break;
        }
        const auto& dest = result.path[i + 1];
        const double length = dest.accumulated_length - source.accumulated_length;
        CHECK(std::isfinite(length) && length > 0.0);
        CHECK(source.direction == Direction::Forward || source.direction == Direction::Reverse);
        CHECK(std::abs(source.steering_angle) <= vehicle.max_steering_angle);
        const auto predicted = propagate(pose, source.direction, source.steering_angle, length, vehicle);
        CHECK_NEAR(predicted.x, dest.x, epsilon);
        CHECK_NEAR(predicted.y, dest.y, epsilon);
        CHECK_NEAR(shortestAngleDifference(predicted.yaw, dest.yaw), 0.0, epsilon);
        const auto segment = samplePrimitive(pose, source.direction, source.steering_angle, length,
                                             vehicle, config.max_body_point_motion, config.safety_margin);
        CHECK(!checker.isPrimitiveCollision(segment));
        // A short arc may have only its two endpoints in the configured primitive.
        const auto midpoint = propagate(pose, source.direction, source.steering_angle, length / 2.0, vehicle);
        CHECK(!checker.isPoseCollision(midpoint));
        if (source.direction == Direction::Reverse) {
            reverse_distance += length;
        }
        if (previous != Direction::None && source.direction != previous) {
            ++switches;
        }
        previous = source.direction;
    }
    for (const double value : {result.planning_time_ms, result.path_length, result.reverse_distance,
                               result.goal_position_error, result.goal_yaw_error}) {
        CHECK(std::isfinite(value) && value >= 0.0);
    }
    CHECK_NEAR(result.path_length, last.accumulated_length, epsilon);
    CHECK_NEAR(result.reverse_distance, reverse_distance, epsilon);
    CHECK(result.gear_switch_count == switches);
    CHECK_NEAR(result.goal_position_error, position_error, epsilon);
    CHECK_NEAR(result.goal_yaw_error, yaw_error, epsilon);
}

}  // namespace scenario_test
