#pragma once

#include "hybrid_astar/detail/footprint_extents.hpp"
#include "hybrid_astar/grid_map.hpp"
#include "hybrid_astar/motion_model.hpp"

namespace hybrid_astar {
namespace detail { struct PrimitiveChecks; }

class CollisionChecker {
public:
    // The map must outlive the checker.
    CollisionChecker(const GridMap& map, const VehicleModel& vehicle,
                     bool unknown_is_obstacle, double safety_margin);
    CollisionChecker(const GridMap&&, const VehicleModel&, bool, double) = delete;

    bool isPoseCollision(const Pose2D& pose) const;
    // Samples partition the constant-steering command into equal arc lengths.
    bool isPrimitiveCollision(const MotionPrimitive& primitive) const;

private:
    friend struct detail::PrimitiveChecks;
    const GridMap& map_;
    detail::FootprintExtents extents_;
    double wheelbase_;
    bool unknown_is_obstacle_;
};

}  // namespace hybrid_astar
