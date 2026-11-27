#include "hybrid_astar/cost_function.hpp"

#include "hybrid_astar/math_utils.hpp"

#include <cmath>
#include <stdexcept>

namespace hybrid_astar {

double transitionCost(double length, Direction direction, double steering_angle,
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
    const double max_steering = vehicle.max_steering_angle;
    if (!isFinite(max_steering) || max_steering <= 0.0) {
        throw std::invalid_argument("max_steering_angle must be finite and positive");
    }

    const double normalized_steering = std::abs(steering_angle) / max_steering;
    const double reverse_penalty = direction == Direction::Reverse ? weights.reverse : 0.0;
    double cost = length * (1.0 + reverse_penalty +
                            weights.steering * (normalized_steering * normalized_steering));
    if (previous_direction && *previous_direction != direction) {
        cost += weights.gear_switch;
    }
    if (previous_steering_angle) {
        const double normalized_change =
            std::abs(steering_angle - *previous_steering_angle) / (2.0 * max_steering);
        cost += weights.steering_change * normalized_change;
    }
    return cost;
}

}  // namespace hybrid_astar
