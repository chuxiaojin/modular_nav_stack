#include "hybrid_astar/planner.hpp"

#include "hybrid_astar/collision_checker.hpp"
#include "hybrid_astar/cost_function.hpp"
#include "hybrid_astar/heuristic.hpp"
#include "path_reconstruction.hpp"

#include <chrono>
#include <cmath>
#include <exception>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>

namespace hybrid_astar {

namespace {

using Clock = std::chrono::steady_clock;

bool finitePose(const Pose2D& pose)
{
    return isFinite(pose.x) && isFinite(pose.y) && isFinite(pose.yaw);
}

bool withinGoalTolerance(const Pose2D& pose, const Pose2D& goal, const PlannerConfig& config)
{
    return std::hypot(pose.x - goal.x, pose.y - goal.y) <= config.position_tolerance &&
           std::abs(shortestAngleDifference(goal.yaw, pose.yaw)) <= config.yaw_tolerance;
}

void recordPathStatistics(PlanResult& result, const Pose2D& goal)
{
    const auto& path = result.path;
    const auto& end = path.back();
    result.path_length = end.accumulated_length;
    result.goal_position_error = std::hypot(end.x - goal.x, end.y - goal.y);
    result.goal_yaw_error = std::abs(shortestAngleDifference(goal.yaw, end.yaw));

    // Each point carries the command for the following arc; the terminal point has none.
    for (std::size_t i = 0; i + 1 < path.size(); ++i) {
        if (path[i].direction == Direction::Reverse) {
            result.reverse_distance += path[i + 1].accumulated_length - path[i].accumulated_length;
        }
        if (i > 0 && path[i - 1].direction != path[i].direction) {
            ++result.gear_switch_count;
        }
    }
}

}  // namespace

HybridAStarPlanner::HybridAStarPlanner(PlannerConfig config, VehicleModel vehicle)
    : config_(std::move(config)), vehicle_(vehicle)
{
}

PlanResult HybridAStarPlanner::plan(const GridMap& map, const Pose2D& start, const Pose2D& goal) const
{
    const auto started = Clock::now();
    const auto elapsedMs = [&] {
        return std::chrono::duration<double, std::milli>(Clock::now() - started).count();
    };
    std::size_t expanded = 0;
    const auto failure = [&](PlanStatus status, std::string message) {
        PlanResult result;
        result.status = status;
        result.message = std::move(message);
        result.expanded_nodes = expanded;
        result.planning_time_ms = elapsedMs();
        return result;
    };
    const auto deadlineReached = [&] { return Clock::now() - started >= config_.max_planning_time; };
    const auto timeout = [&] { return failure(PlanStatus::TIMEOUT, "Planning time limit reached"); };

    if (!finitePose(start) || !finitePose(goal)) {
        return failure(PlanStatus::INVALID_INPUT, "Start and goal poses must be finite");
    }
    if (const auto error = validateVehicleModel(vehicle_)) {
        return failure(PlanStatus::INVALID_INPUT, *error);
    }
    if (const auto error = validatePlannerConfig(config_)) {
        return failure(PlanStatus::INVALID_INPUT, *error);
    }

    std::optional<CollisionChecker> collision;
    try {
        collision.emplace(map, vehicle_, config_.unknown_is_obstacle, config_.safety_margin);
    } catch (const std::overflow_error& error) {
        // Individually finite dimensions and margin can overflow in combination.
        return failure(PlanStatus::INVALID_INPUT, error.what());
    }
    const Pose2D root{start.x, start.y, normalizeAngle(start.yaw)};
    const Pose2D target{goal.x, goal.y, normalizeAngle(goal.yaw)};
    const StateDiscretizer discretizer(map, config_.theta_bins);
    const auto start_key = discretizer.makeKey(root, Direction::None, -1);
    if (!start_key || collision->isPoseCollision(root)) {
        return failure(PlanStatus::START_IN_COLLISION, "Start pose is outside the map or in collision");
    }
    if (!map.worldToGrid(target.x, target.y) || collision->isPoseCollision(target)) {
        return failure(PlanStatus::GOAL_IN_COLLISION, "Goal pose is outside the map or in collision");
    }

    try {
        const auto heuristic = makeHeuristic(config_.heuristic_type, map, target, config_.unknown_is_obstacle);
        if (!withinGoalTolerance(root, target, config_)) {
            if (deadlineReached()) {
                return timeout();
            }
            const bool disconnected = heuristic->isDefinitelyDisconnected(root, config_.position_tolerance);
            if (deadlineReached()) {
                return timeout();
            }
            if (disconnected) {
                return failure(PlanStatus::NO_PATH_FOUND, "Start is disconnected from goal region");
            }
        }
        detail::SearchContext context;
        context.tryRelax(*start_key, 0.0, {root, std::nullopt, 0.0, 0.0, heuristic->estimate(root)});
        while (!context.open.empty()) {
            const auto current_index = context.open.top().node_index;
            context.open.pop();
            // Relaxing children may reallocate the pool.
            const auto current = context.nodes[current_index];
            const bool is_current = context.isCurrent(current.key, current.g);
            if (is_current && withinGoalTolerance(current.pose, target, config_)) {
                PlanResult result;
                result.path = detail::reconstructPath(context.nodes, current_index, config_, vehicle_);
                recordPathStatistics(result, target);
                result.expanded_nodes = expanded;
                result.planning_time_ms = elapsedMs();
                result.status = PlanStatus::SUCCESS;
                return result;
            }

            if (deadlineReached()) {
                return timeout();
            }
            if (!is_current) {
                continue;
            }
            if (expanded >= config_.max_expansions) {
                return failure(PlanStatus::MAX_EXPANSIONS_REACHED, "Expansion limit reached");
            }
            context.markExpanded(current.key, current.g);
            ++expanded;
            const std::optional<double> previous_steering = current.parent
                ? std::optional<double>(current.steering_angle) : std::nullopt;
            // Steering order comes from the configuration. Forward precedes Reverse at each steering.
            for (std::size_t i = 0; i < config_.steering_fractions.size(); ++i) {
                const double steering = config_.steering_fractions[i] * vehicle_.max_steering_angle;
                for (Direction direction : {Direction::Forward, Direction::Reverse}) {
                    const auto primitive = samplePrimitive(current.pose, direction, steering,
                                                           config_.primitive_length, vehicle_,
                                                           config_.max_body_point_motion, config_.safety_margin);
                    if (collision->isPrimitiveCollision(primitive)) {
                        continue;
                    }
                    const double cost = transitionCost(primitive.arc_length, direction, steering,
                                                       current.key.previous_direction, previous_steering,
                                                       vehicle_, config_.cost_weights);
                    const auto& end = primitive.samples.back();
                    const auto key = discretizer.makeKey(end, direction, static_cast<int>(i));
                    if (key) {
                        context.tryRelax(*key, current.g + cost,
                                         {end, current_index, steering, primitive.arc_length, heuristic->estimate(end)});
                    }
                }
            }
        }
        return failure(PlanStatus::NO_PATH_FOUND, "Open list exhausted");
    } catch (const std::exception&) {
        // Fault-only: internal search or reconstruction failed after input validation.
        return failure(PlanStatus::INTERNAL_ERROR, "Internal planner error");
    }
}

}  // namespace hybrid_astar
