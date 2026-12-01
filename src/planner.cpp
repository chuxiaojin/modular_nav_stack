#include "hybrid_astar/planner.hpp"

#include "hybrid_astar/collision_checker.hpp"
#include "hybrid_astar/heuristic.hpp"
#include "path_reconstruction.hpp"
#include "planning_work.hpp"

#include <algorithm>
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
struct DeadlineExceeded {};

bool finitePose(const Pose2D& pose)
{
    return isFinite(pose.x) && isFinite(pose.y) && isFinite(pose.yaw);
}

bool withinGoalTolerance(const Pose2D& pose, const Pose2D& goal, const PlannerConfig& config)
{
    return std::hypot(pose.x - goal.x, pose.y - goal.y) <= config.position_tolerance &&
           std::abs(shortestAngleDifference(goal.yaw, pose.yaw)) <= config.yaw_tolerance;
}

void recordPathStatistics(PlanResult& result, const Pose2D& goal, const detail::Checkpoint& check)
{
    const auto& path = result.path;
    const auto& end = path.back();
    result.path_length = end.accumulated_length;
    result.goal_position_error = std::hypot(end.x - goal.x, end.y - goal.y);
    result.goal_yaw_error = std::abs(shortestAngleDifference(goal.yaw, end.yaw));

    // Each point carries the command for the following arc; the terminal point has none.
    for (std::size_t i = 0; i + 1 < path.size(); ++i) {
        if (i % 256 == 0) {
            check();
        }
        if (path[i].direction == Direction::Reverse) {
            result.reverse_distance += path[i + 1].accumulated_length - path[i].accumulated_length;
            if (!isFinite(result.reverse_distance)) {
                throw detail::UnrepresentablePath("Reverse distance exceeds the public result range");
            }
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
    return detail::planWithClock(config_, vehicle_, map, start, goal,
                                 [](detail::PlanningStage) { return Clock::now(); });
}

PlanResult detail::planWithClock(const PlannerConfig& config, const VehicleModel& vehicle,
                                 const GridMap& map, const Pose2D& start, const Pose2D& goal,
                                 const PlanningClock& now)
{
    const auto started = now(PlanningStage::Start);
    const auto elapsedMs = [&] {
        return std::chrono::duration<double, std::milli>(now(PlanningStage::Finish) - started).count();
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
    const auto check = [&](PlanningStage stage) {
        if (now(stage) - started >= config.max_planning_time) {
            throw DeadlineExceeded{};
        }
    };
    const auto timeout = [&] { return failure(PlanStatus::TIMEOUT, "Planning time limit reached"); };

    if (!finitePose(start) || !finitePose(goal)) {
        return failure(PlanStatus::INVALID_INPUT, "Start and goal poses must be finite");
    }
    if (const auto error = validateVehicleModel(vehicle)) {
        return failure(PlanStatus::INVALID_INPUT, *error);
    }
    if (const auto error = validatePlannerConfig(config)) {
        return failure(PlanStatus::INVALID_INPUT, *error);
    }

    std::optional<CollisionChecker> collision;
    try {
        collision.emplace(map, vehicle, config.unknown_is_obstacle, config.safety_margin);
    } catch (const std::overflow_error& error) {
        // Individually finite dimensions and margin can overflow in combination.
        return failure(PlanStatus::INVALID_INPUT, error.what());
    }
    const Pose2D root{start.x, start.y, normalizeAngle(start.yaw)};
    const Pose2D target{goal.x, goal.y, normalizeAngle(goal.yaw)};
    const StateDiscretizer discretizer(map, config.theta_bins);
    const auto start_key = discretizer.makeKey(root, Direction::None, -1);
    if (!start_key || collision->isPoseCollision(root)) {
        return failure(PlanStatus::START_IN_COLLISION, "Start pose is outside the map or in collision");
    }
    if (!map.worldToGrid(target.x, target.y) || collision->isPoseCollision(target)) {
        return failure(PlanStatus::GOAL_IN_COLLISION, "Goal pose is outside the map or in collision");
    }

    try {
        if (withinGoalTolerance(root, target, config)) {
            PlanResult result;
            result.path.push_back({root.x, root.y, root.yaw, Direction::None, 0, 0});
            recordPathStatistics(result, target, {});
            result.planning_time_ms = elapsedMs();
            result.status = PlanStatus::SUCCESS;
            return result;
        }
        check(PlanningStage::Prepare);
        auto [heuristic, disconnected] = HeuristicPreparation::prepare(
            map, root, target, config, [&] { check(PlanningStage::Field); });
        check(PlanningStage::Prepare);
        if (disconnected) {
            return failure(PlanStatus::NO_PATH_FOUND, "Start is disconnected from goal region");
        }
        const Checkpoint checkSampling = [&] { check(PlanningStage::Sampling); };
        const Checkpoint checkGoal = [&] { check(PlanningStage::Goal); };
        const double motion_limit = std::min(config.max_body_point_motion, map.resolution());
        detail::SearchContext context;
        context.tryRelax(*start_key, 0.0, {root, std::nullopt, 0.0, 0.0, heuristic->estimate(root)});
        while (!context.open.empty()) {
            check(PlanningStage::Search);
            const auto current_index = context.open.top().node_index;
            context.open.pop();
            // Relaxing children may reallocate the pool.
            const auto current = context.nodes[current_index];
            const bool is_current = context.isCurrent(current.key, current.g);
            if (is_current && withinGoalTolerance(current.pose, target, config)) {
                checkGoal();
                PlanResult result;
                result.path = detail::reconstructPath(context.nodes, current_index, vehicle,
                                                      motion_limit, config.safety_margin, *collision, checkGoal);
                recordPathStatistics(result, target, checkGoal);
                result.expanded_nodes = expanded;
                const auto duration = now(PlanningStage::Finish) - started;
                if (duration >= config.max_planning_time) {
                    return timeout();
                }
                result.planning_time_ms = std::chrono::duration<double, std::milli>(duration).count();
                result.status = PlanStatus::SUCCESS;
                return result;
            }

            if (!is_current) {
                continue;
            }
            if (expanded >= config.max_expansions) {
                return failure(PlanStatus::MAX_EXPANSIONS_REACHED, "Expansion limit reached");
            }
            context.markExpanded(current.key, current.g);
            ++expanded;
            const std::optional<Direction> previous_direction = current.parent
                ? std::optional<Direction>(current.key.previous_direction) : std::nullopt;
            const std::optional<double> previous_steering = current.parent
                ? std::optional<double>(current.steering_angle) : std::nullopt;
            // Steering order comes from the configuration. Forward precedes Reverse at each steering.
            for (std::size_t i = 0; i < config.steering_fractions.size(); ++i) {
                const double steering = config.steering_fractions[i] * vehicle.max_steering_angle;
                for (Direction direction : {Direction::Forward, Direction::Reverse}) {
                    checkSampling();
                    MotionPrimitive primitive;
                    try {
                        primitive = sampleWithCheck(current.pose, direction, steering, config.primitive_length,
                                                    vehicle, motion_limit, config.safety_margin, checkSampling);
                    } catch (const UnrepresentableMotion&) {
                        continue;
                    }
                    if (PrimitiveChecks::collision(*collision, primitive, checkSampling)) {
                        continue;
                    }
                    const auto cost = transitionCostForSearch(primitive.arc_length, direction, steering,
                                                              previous_direction, previous_steering,
                                                              vehicle, config.cost_weights);
                    const auto& end = primitive.samples.back();
                    const auto key = discretizer.makeKey(end, direction, static_cast<int>(i));
                    if (key) {
                        context.tryRelax(*key, addCosts(current.g, cost),
                                         {end, current_index, steering, primitive.arc_length, heuristic->estimate(end)});
                    }
                }
            }
        }
        check(PlanningStage::Search);
        return failure(PlanStatus::NO_PATH_FOUND, "Open list exhausted");
    } catch (const DeadlineExceeded&) {
        return timeout();
    } catch (const UnrepresentablePath& error) {
        return failure(PlanStatus::INTERNAL_ERROR, error.what());
    } catch (const std::exception&) {
        // Fault-only: internal search or reconstruction failed after input validation.
        return failure(PlanStatus::INTERNAL_ERROR, "Internal planner error");
    }
}

}  // namespace hybrid_astar
