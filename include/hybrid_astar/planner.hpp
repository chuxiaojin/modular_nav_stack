#pragma once

#include "hybrid_astar/grid_map.hpp"
#include "hybrid_astar/planner_config.hpp"
#include "hybrid_astar/vehicle_model.hpp"

namespace hybrid_astar {

class HybridAStarPlanner {
public:
    HybridAStarPlanner(PlannerConfig config, VehicleModel vehicle);

    PlanResult plan(const GridMap& map, const Pose2D& start, const Pose2D& goal) const;

private:
    PlannerConfig config_;
    VehicleModel vehicle_;
};

}  // namespace hybrid_astar
