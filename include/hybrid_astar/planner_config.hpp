#pragma once

#include "hybrid_astar/math_utils.hpp"

#include <chrono>
#include <cstddef>
#include <optional>
#include <string>
#include <vector>

namespace hybrid_astar {

enum class HeuristicType { Euclidean, ObstacleAware };

struct CostWeights {
    double reverse;
    double steering;
    double gear_switch;
    double steering_change;
};

struct PlannerConfig {
    // Initial experimental defaults. Distances are in meters and angles are in radians.
    std::size_t theta_bins{72};
    std::vector<double> steering_fractions{-1.0, -0.5, 0.0, 0.5, 1.0};
    double primitive_length{0.5};
    double max_body_point_motion{0.1};
    double safety_margin{0.0};
    double position_tolerance{0.3};
    double yaw_tolerance{10.0 * kPi / 180.0};
    CostWeights cost_weights{1.0, 0.1, 5.0, 0.2};
    std::size_t max_expansions{200000};
    std::chrono::nanoseconds max_planning_time{std::chrono::seconds{5}};
    bool unknown_is_obstacle{true};
    HeuristicType heuristic_type{HeuristicType::Euclidean};
};

// Return the first validation error, or std::nullopt for a valid configuration.
std::optional<std::string> validatePlannerConfig(const PlannerConfig& config);

}  // namespace hybrid_astar
