#pragma once

#include "hybrid_astar/vehicle_model.hpp"
#include "search_context.hpp"
#include "primitive_checks.hpp"

namespace hybrid_astar::detail {

std::vector<PathPoint> reconstructPath(const std::vector<SearchNode>& nodes, std::size_t goal_index,
                                       const VehicleModel& vehicle, double motion_limit, double margin,
                                       const Checkpoint& check);

}  // namespace hybrid_astar::detail
