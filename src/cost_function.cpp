#include "hybrid_astar/cost_function.hpp"

#include "hybrid_astar/math_utils.hpp"
#include "search_cost.hpp"

#include <cmath>
#include <limits>
#include <stdexcept>

namespace hybrid_astar {

double transitionCost(double length, Direction direction, double steering_angle,
                      std::optional<Direction> previous_direction,
                      std::optional<double> previous_steering_angle,
                      const VehicleModel& vehicle, const CostWeights& weights)
{
    const auto cost = detail::transitionCostForSearch(length, direction, steering_angle,
        previous_direction, previous_steering_angle, vehicle, weights);
    if (!std::isfinite(cost) || cost > std::numeric_limits<double>::max()) {
        throw std::overflow_error("transition cost exceeds the finite double range");
    }
    return static_cast<double>(cost);
}

long double detail::transitionCostForSearch(double length, Direction direction, double steering_angle,
                                            std::optional<Direction> previous_direction,
                                            std::optional<double> previous_steering_angle,
                                            const VehicleModel& vehicle, const CostWeights& weights)
{
    for (double weight : {weights.reverse, weights.steering, weights.gear_switch,
                          weights.steering_change}) {
        if (!isFinite(weight) || weight < 0.0) {
            throw std::invalid_argument("cost weights must be finite and nonnegative");
        }
    }
    if (direction != Direction::Forward && direction != Direction::Reverse) {
        throw std::invalid_argument("direction must be Forward or Reverse");
    }
    if (previous_direction && *previous_direction != Direction::None &&
        *previous_direction != Direction::Forward && *previous_direction != Direction::Reverse) {
        throw std::invalid_argument("previous_direction must be None, Forward or Reverse");
    }
    if (!isFinite(length) || length <= 0.0) {
        throw std::invalid_argument("length must be finite and positive");
    }
    const double max_steering = vehicle.max_steering_angle;
    if (!isFinite(max_steering) || max_steering <= 0.0) {
        throw std::invalid_argument("max_steering_angle must be finite and positive");
    }
    if (!isFinite(steering_angle) || std::abs(steering_angle) > max_steering) {
        throw std::invalid_argument("steering_angle must be finite and within steering limits");
    }
    if (previous_steering_angle &&
        (!isFinite(*previous_steering_angle) || std::abs(*previous_steering_angle) > max_steering)) {
        throw std::invalid_argument(
            "previous_steering_angle must be finite and within steering limits");
    }

    const long double steering = steering_angle;
    const long double distance = length;
    const long double normalized_steering = std::abs(steering) / max_steering;
    const long double steering_rate = weights.steering * (normalized_steering * normalized_steering);
    // Scale each rate before adding it. Keep the intermediate products in extended precision.
    long double cost = distance + distance * steering_rate;
    if (direction == Direction::Reverse) {
        cost += distance * weights.reverse;
    }
    if (previous_direction && *previous_direction != Direction::None && *previous_direction != direction) {
        cost += weights.gear_switch;
    }
    if (previous_steering_angle) {
        const long double normalized_change =
            std::abs(steering - *previous_steering_angle) / (2.0L * max_steering);
        cost += weights.steering_change * normalized_change;
    }
    return cost;
}

}  // namespace hybrid_astar
