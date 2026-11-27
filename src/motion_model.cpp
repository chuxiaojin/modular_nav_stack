#include "hybrid_astar/motion_model.hpp"

#include "hybrid_astar/math_utils.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <stdexcept>

namespace hybrid_astar {
namespace {

long double checkedCurvature(const Pose2D& start, Direction direction, double steering_angle,
                             double arc_length, const VehicleModel& vehicle)
{
    if (const auto error = validateVehicleModel(vehicle)) {
        throw std::invalid_argument(*error);
    }
    if (!isFinite(start.x) || !isFinite(start.y) || !isFinite(start.yaw)) {
        throw std::invalid_argument("start pose must be finite");
    }
    if (direction != Direction::Forward && direction != Direction::Reverse) {
        throw std::invalid_argument("direction must be Forward or Reverse");
    }
    if (!isFinite(arc_length) || arc_length <= 0.0) {
        throw std::invalid_argument("arc_length must be finite and positive");
    }
    if (!isFinite(steering_angle) || std::abs(steering_angle) > vehicle.max_steering_angle) {
        throw std::invalid_argument("steering_angle must be finite and within steering limits");
    }
    return std::tan(steering_angle) / static_cast<long double>(vehicle.wheelbase);
}

Pose2D poseAtDistance(const Pose2D& start, long double curvature, double signed_distance)
{
    const double yaw = normalizeAngle(start.yaw);
    const double turn = static_cast<double>(curvature * signed_distance);
    if (!isFinite(turn)) {
        throw std::overflow_error("heading change exceeds numeric range");
    }
    const double half_turn = turn / 2.0;
    // The exact circular arc's chord lies along the midpoint heading. This form
    // avoids subtracting nearly equal sines or cosines for tiny steering angles.
    const double chord = half_turn == 0.0 ? signed_distance
                                          : signed_distance * (std::sin(half_turn) / half_turn);
    return {start.x + chord * std::cos(yaw + half_turn),
            start.y + chord * std::sin(yaw + half_turn), normalizeAngle(yaw + turn)};
}

}  // namespace

Pose2D propagate(const Pose2D& start, Direction direction, double steering_angle,
                 double arc_length, const VehicleModel& vehicle)
{
    const auto curvature = checkedCurvature(start, direction, steering_angle, arc_length, vehicle);
    const double signed_length = direction == Direction::Forward ? arc_length : -arc_length;
    return poseAtDistance(start, curvature, signed_length);
}

MotionPrimitive samplePrimitive(const Pose2D& start, Direction direction, double steering_angle,
                                double arc_length, const VehicleModel& vehicle,
                                double max_body_point_motion, double safety_margin)
{
    const auto curvature = checkedCurvature(start, direction, steering_angle, arc_length, vehicle);
    if (!isFinite(max_body_point_motion) || max_body_point_motion <= 0.0) {
        throw std::invalid_argument("max_body_point_motion must be finite and positive");
    }
    const double radius = footprintRadius(vehicle, safety_margin);
    const long double max_arc_step = max_body_point_motion / (1.0 + std::abs(curvature) * radius);
    const long double substeps = std::ceil(arc_length / max_arc_step);
    MotionPrimitive primitive{direction, steering_angle, arc_length, {}};
    if (!std::isfinite(substeps) || substeps >= primitive.samples.max_size()) {
        throw std::length_error("motion primitive has too many samples");
    }
    const auto count = static_cast<std::size_t>(std::max(1.0L, substeps));
    primitive.samples.reserve(count + 1);
    primitive.samples.push_back(start);
    const double signed_length = direction == Direction::Forward ? arc_length : -arc_length;
    for (std::size_t i = 1; i <= count; ++i) {
        const double fraction = static_cast<double>(i) / static_cast<double>(count);
        primitive.samples.push_back(poseAtDistance(start, curvature, signed_length * fraction));
    }
    return primitive;
}

}  // namespace hybrid_astar
