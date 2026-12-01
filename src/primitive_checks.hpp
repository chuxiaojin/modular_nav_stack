#pragma once

#include "hybrid_astar/motion_model.hpp"
#include "hybrid_astar/math_utils.hpp"

#include <functional>
#include <stdexcept>

namespace hybrid_astar {
class CollisionChecker;

namespace detail {
using Checkpoint = std::function<void()>;

// A property of this action at this pose. Allocation and deadline errors propagate separately.
struct UnrepresentableMotion : std::range_error {
    using std::range_error::range_error;
};

inline bool sameSamplePose(const Pose2D& a, const Pose2D& b)
{
    // Absolute tolerances in metres and radians, independent of map origin.
    constexpr double tolerance = 1e-12;
    return std::abs(a.x - b.x) <= tolerance && std::abs(a.y - b.y) <= tolerance &&
           std::abs(shortestAngleDifference(a.yaw, b.yaw)) <= tolerance;
}

bool samplesWithinMotionLimit(const MotionPrimitive& primitive, const VehicleModel& vehicle,
                              double motion_limit, double margin, const Checkpoint& check);

MotionPrimitive sampleWithCheck(const Pose2D& start, Direction direction, double steering_angle,
                                double arc_length, const VehicleModel& vehicle, double motion_limit,
                                double margin, const Checkpoint& check);

struct PrimitiveChecks {
    static bool collision(const CollisionChecker& checker, const MotionPrimitive& primitive,
                          const Checkpoint& check);
};
}  // namespace detail
}  // namespace hybrid_astar
