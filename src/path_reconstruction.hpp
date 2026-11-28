#pragma once

#include "hybrid_astar/planner_config.hpp"
#include "hybrid_astar/vehicle_model.hpp"
#include "search_context.hpp"

namespace hybrid_astar::detail {

std::vector<PathPoint> reconstructPath(const std::vector<SearchNode>& nodes, std::size_t goal_index,
                                       const PlannerConfig& config, const VehicleModel& vehicle);

}  // namespace hybrid_astar::detail
