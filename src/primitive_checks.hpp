#pragma once

#include "hybrid_astar/motion_model.hpp"

#include <functional>

namespace hybrid_astar {
class CollisionChecker;

namespace detail {
using Checkpoint = std::function<void()>;

MotionPrimitive sampleWithCheck(const Pose2D& start, Direction direction, double steering_angle,
                                double arc_length, const VehicleModel& vehicle, double motion_limit,
                                double margin, const Checkpoint& check);

struct PrimitiveChecks {
    static bool collision(const CollisionChecker& checker, const MotionPrimitive& primitive,
                          const Checkpoint& check);
};
}  // namespace detail
}  // namespace hybrid_astar
