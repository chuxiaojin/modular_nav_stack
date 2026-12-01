#pragma once

#include "hybrid_astar/cost_function.hpp"

#include <limits>

namespace hybrid_astar::detail {

// All search cost terms are nonnegative. Preserve a finite ordering at the
// representational ceiling; h and the insertion sequence still break ties.
inline long double addCosts(long double a, long double b) noexcept
{
    constexpr auto ceiling = std::numeric_limits<long double>::max();
    return b >= ceiling - a ? ceiling : a + b;
}

long double transitionCostForSearch(double length, Direction direction, double steering_angle,
                                    std::optional<Direction> previous_direction,
                                    std::optional<double> previous_steering_angle,
                                    const VehicleModel& vehicle, const CostWeights& weights);

}  // namespace hybrid_astar::detail
