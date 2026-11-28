#include "hybrid_astar/planner.hpp"

#include "hybrid_astar/collision_checker.hpp"
#include "hybrid_astar/cost_function.hpp"
#include "hybrid_astar/heuristic.hpp"
#include "path_reconstruction.hpp"

#include <cmath>
#include <optional>
#include <utility>

namespace hybrid_astar {

HybridAStarPlanner::HybridAStarPlanner(PlannerConfig config, VehicleModel vehicle)
    : config_(std::move(config)), vehicle_(vehicle)
{
}

PlanResult HybridAStarPlanner::plan(const GridMap& map, const Pose2D& start, const Pose2D& goal) const
{
    PlanResult result;
    if (config_.heuristic_type != HeuristicType::Euclidean) {
        result.status = PlanStatus::INVALID_INPUT;
        result.message = "Only the Euclidean heuristic is supported";
        return result;
    }
    const StateDiscretizer discretizer(map, config_.theta_bins);
    const auto start_key = discretizer.makeKey(start, Direction::None, -1);
    if (!start_key) {
        result.status = PlanStatus::INVALID_INPUT;
        result.message = "Start pose has no grid state";
        return result;
    }
    const EuclideanHeuristic heuristic(goal);
    const CollisionChecker collision(map, vehicle_, config_.unknown_is_obstacle, config_.safety_margin);
    detail::SearchContext context;
    const Pose2D root{start.x, start.y, normalizeAngle(start.yaw)};
    context.tryRelax(*start_key, 0.0, {root, std::nullopt, 0.0, 0.0, heuristic.estimate(root)});
    while (!context.open.empty()) {
        const auto current_index = context.open.top().node_index;
        context.open.pop();
        // Relaxing children may reallocate the pool.
        const auto current = context.nodes[current_index];
        if (!context.isCurrent(current.key, current.g)) {
            continue;
        }
        const double position_error = std::hypot(current.pose.x - goal.x, current.pose.y - goal.y);
        const double yaw_error = std::abs(shortestAngleDifference(goal.yaw, current.pose.yaw));
        if (position_error <= config_.position_tolerance && yaw_error <= config_.yaw_tolerance) {
            result.path = detail::reconstructPath(context.nodes, current_index, config_, vehicle_);
            result.path_length = result.path.back().accumulated_length;
            result.goal_position_error = position_error;
            result.goal_yaw_error = yaw_error;
            result.status = PlanStatus::SUCCESS;
            return result;
        }

        context.markExpanded(current.key, current.g);
        ++result.expanded_nodes;
        const std::optional<double> previous_steering = current.parent
            ? std::optional<double>(current.steering_angle) : std::nullopt;
        // Steering order comes from the configuration. Forward precedes Reverse at each steering.
        for (std::size_t i = 0; i < config_.steering_fractions.size(); ++i) {
            const double steering = config_.steering_fractions[i] * vehicle_.max_steering_angle;
            for (Direction direction : {Direction::Forward, Direction::Reverse}) {
                const auto primitive = samplePrimitive(current.pose, direction, steering,
                                                       config_.primitive_length, vehicle_,
                                                       config_.max_body_point_motion, config_.safety_margin);
                if (collision.isPrimitiveCollision(primitive)) {
                    continue;
                }
                const double cost = transitionCost(primitive.arc_length, direction, steering,
                                                   current.key.previous_direction, previous_steering,
                                                   vehicle_, config_.cost_weights);
                const auto& end = primitive.samples.back();
                const auto key = discretizer.makeKey(end, direction, static_cast<int>(i));
                if (key) {
                    context.tryRelax(*key, current.g + cost,
                                     {end, current_index, steering, primitive.arc_length, heuristic.estimate(end)});
                }
            }
        }
    }

    result.status = PlanStatus::NO_PATH_FOUND;
    result.message = "Open list exhausted";
    return result;
}

}  // namespace hybrid_astar
