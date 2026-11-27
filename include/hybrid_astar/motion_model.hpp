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
Pose2D propagate(const Pose2D& start, Direction direction, double steering_angle,
                 double arc_length, const VehicleModel& vehicle);

// Includes the supplied start and propagated endpoint. The bound applies to all
// points of the footprint inflated by safety_margin.
MotionPrimitive samplePrimitive(const Pose2D& start, Direction direction, double steering_angle,
                                double arc_length, const VehicleModel& vehicle,
                                double max_body_point_motion, double safety_margin = 0.0);

}  // namespace hybrid_astar
