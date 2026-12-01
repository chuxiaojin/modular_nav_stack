#include "hybrid_astar/planner_config.hpp"

#include <limits>

namespace hybrid_astar {

std::optional<std::string> validatePlannerConfig(const PlannerConfig& config)
{
    if (config.theta_bins == 0) {
        return "theta_bins must be positive";
    }
    if (config.theta_bins > static_cast<std::size_t>(std::numeric_limits<int>::max())) {
        return "theta_bins must fit in an int";
    }
    if (config.steering_fractions.empty()) {
        return "steering_fractions must contain at least one value";
    }
    for (double fraction : config.steering_fractions) {
        if (!isFinite(fraction) || fraction < -1.0 || fraction > 1.0) {
            return "steering_fractions must contain only finite values in [-1, 1]";
        }
    }
    if (!isFinite(config.primitive_length) || config.primitive_length <= 0.0) {
        return "primitive_length must be finite and positive";
    }
    if (!isFinite(config.max_body_point_motion) || config.max_body_point_motion <= 0.0) {
        return "max_body_point_motion must be finite and positive";
    }
    if (!isFinite(config.safety_margin) || config.safety_margin < 0.0) {
        return "safety_margin must be finite and nonnegative";
    }
    if (!isFinite(config.position_tolerance) || config.position_tolerance <= 0.0) {
        return "position_tolerance must be finite and positive";
    }
    if (!isFinite(config.yaw_tolerance) || config.yaw_tolerance <= 0.0 ||
        config.yaw_tolerance > kPi) {
        return "yaw_tolerance must be finite and in (0, pi]";
    }

    const CostWeights& weights = config.cost_weights;
    for (double weight : {weights.reverse, weights.steering, weights.gear_switch,
                          weights.steering_change}) {
        if (!isFinite(weight) || weight < 0.0) {
            return "cost_weights must be finite and nonnegative";
        }
    }
    if (config.max_expansions == 0) {
        return "max_expansions must be positive";
    }
    if (config.max_planning_time <= std::chrono::nanoseconds::zero()) {
        return "max_planning_time must be positive";
    }
    if (config.heuristic_type != HeuristicType::Euclidean &&
        config.heuristic_type != HeuristicType::ObstacleAware) {
        return "heuristic_type must be Euclidean or ObstacleAware";
    }
    return std::nullopt;
}

}  // namespace hybrid_astar
