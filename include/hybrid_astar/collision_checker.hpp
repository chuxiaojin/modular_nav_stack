#pragma once

#include "hybrid_astar/grid_map.hpp"
#include "hybrid_astar/motion_model.hpp"

#include <array>

namespace hybrid_astar {

class CollisionChecker {
public:
    // The map must outlive the checker.
    CollisionChecker(const GridMap& map, const VehicleModel& vehicle,
                     bool unknown_is_obstacle, double safety_margin);
    CollisionChecker(const GridMap&&, const VehicleModel&, bool, double) = delete;

    bool isPoseCollision(const Pose2D& pose) const;
    bool isPrimitiveCollision(const MotionPrimitive& primitive) const;

private:
    const GridMap& map_;
    std::array<Point2D, 4> local_corners_;
    bool unknown_is_obstacle_;
};

}  // namespace hybrid_astar
