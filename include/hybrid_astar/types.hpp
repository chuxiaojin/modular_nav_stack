#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace hybrid_astar {

enum class Direction : std::int8_t { Reverse = -1, None = 0, Forward = 1 };
enum class CellState : std::uint8_t { Free = 0, Occupied = 1, Unknown = 2 };

struct Point2D {
    double x;
    double y;
};

constexpr bool operator==(const Point2D& lhs, const Point2D& rhs) noexcept
{
    return lhs.x == rhs.x && lhs.y == rhs.y;
}

struct Pose2D {
    double x;
    double y;
    double yaw;
};

constexpr bool operator==(const Pose2D& lhs, const Pose2D& rhs) noexcept
{
    return lhs.x == rhs.x && lhs.y == rhs.y && lhs.yaw == rhs.yaw;
}

struct GridIndex {
    int x;
    int y;
};

constexpr bool operator==(const GridIndex& lhs, const GridIndex& rhs) noexcept
{
    return lhs.x == rhs.x && lhs.y == rhs.y;
}

struct StateKey {
    int x_index;
    int y_index;
    int theta_bin;
    Direction previous_direction;
    int previous_steering_index;
};

constexpr bool operator==(const StateKey& lhs, const StateKey& rhs) noexcept
{
    return lhs.x_index == rhs.x_index && lhs.y_index == rhs.y_index &&
           lhs.theta_bin == rhs.theta_bin && lhs.previous_direction == rhs.previous_direction &&
           lhs.previous_steering_index == rhs.previous_steering_index;
}

struct PathPoint {
    double x;
    double y;
    double yaw;
    Direction direction;
    double steering_angle;
    double accumulated_length;
};

constexpr bool operator==(const PathPoint& lhs, const PathPoint& rhs) noexcept
{
    return lhs.x == rhs.x && lhs.y == rhs.y && lhs.yaw == rhs.yaw &&
           lhs.direction == rhs.direction && lhs.steering_angle == rhs.steering_angle &&
           lhs.accumulated_length == rhs.accumulated_length;
}

enum class PlanStatus {
    SUCCESS,
    INVALID_INPUT,
    START_IN_COLLISION,
    GOAL_IN_COLLISION,
    NO_PATH_FOUND,
    MAX_EXPANSIONS_REACHED,
    TIMEOUT,
    INTERNAL_ERROR
};

struct PlanResult {
    PlanStatus status{PlanStatus::INTERNAL_ERROR};
    std::vector<PathPoint> path;
    double path_length{0.0};
    double planning_time_ms{0.0};
    std::size_t expanded_nodes{0};
    double reverse_distance{0.0};
    std::size_t gear_switch_count{0};
    double goal_position_error{0.0};
    double goal_yaw_error{0.0};
    std::string message;

    bool success() const noexcept
    {
        return status == PlanStatus::SUCCESS;
    }
};

}  // namespace hybrid_astar
