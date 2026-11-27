#pragma once

#include "hybrid_astar/planner_config.hpp"
#include "hybrid_astar/types.hpp"
#include "hybrid_astar/vehicle_model.hpp"

#include <optional>

namespace hybrid_astar {

// Each absent history value suppresses its corresponding change penalty.
// Length must be finite and positive. Steering angles must be finite and within the vehicle limit.
// Throws std::invalid_argument for invalid inputs and std::overflow_error for a cost out of range.
double transitionCost(double length, Direction direction, double steering_angle,
                      std::optional<Direction> previous_direction,
                      std::optional<double> previous_steering_angle,
                      const VehicleModel& vehicle, const CostWeights& weights);

}  // namespace hybrid_astar
