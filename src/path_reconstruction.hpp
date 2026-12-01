#pragma once

#include "hybrid_astar/vehicle_model.hpp"
#include "search_context.hpp"
#include "primitive_checks.hpp"

#include <stdexcept>

namespace hybrid_astar::detail {

struct UnrepresentablePath : std::range_error {
    using std::range_error::range_error;
};

std::vector<PathPoint> reconstructPath(const std::vector<SearchNode>& nodes, std::size_t goal_index,
                                       const VehicleModel& vehicle, double motion_limit, double margin,
                                       const CollisionChecker& collision, const Checkpoint& check);

}  // namespace hybrid_astar::detail
