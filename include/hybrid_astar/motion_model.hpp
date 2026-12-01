#pragma once

#include "hybrid_astar/vehicle_model.hpp"

#include <vector>

namespace hybrid_astar {

struct MotionPrimitive {
    Direction direction;
    double steering_angle;
    double arc_length;
    std::vector<Pose2D> samples;
};

// Arc length is positive in both directions. Steering is signed, positive to the left.
// Returns a normalized yaw in [-pi, pi). Throws std::range_error on world-coordinate overflow.
Pose2D propagate(const Pose2D& start, Direction direction, double steering_angle,
                 double arc_length, const VehicleModel& vehicle);

// Includes the start with normalized yaw, half-arc pose and propagated endpoint. The bound
// applies to all points of the footprint inflated by safety_margin. A rounding
// violation triggers a further subdivision of each half. Throws std::range_error when
// world coordinates overflow, successive samples cannot replay their outgoing arc,
// or the refined samples still exceed the bound.
MotionPrimitive samplePrimitive(const Pose2D& start, Direction direction, double steering_angle,
                                double arc_length, const VehicleModel& vehicle,
                                double max_body_point_motion, double safety_margin = 0.0);

}  // namespace hybrid_astar
