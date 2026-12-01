#include "hybrid_astar/motion_model.hpp"

#include "hybrid_astar/math_utils.hpp"
#include "hybrid_astar/detail/footprint_extents.hpp"
#include "primitive_checks.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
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
    const Pose2D result{start.x + chord * std::cos(yaw + half_turn),
                        start.y + chord * std::sin(yaw + half_turn), normalizeAngle(yaw + turn)};
    if (!isFinite(result.x) || !isFinite(result.y)) {
        throw detail::UnrepresentableMotion("world pose exceeds coordinate range");
    }
    return result;
}

std::array<Point2D, 4> worldCorners(const Pose2D& pose, const std::array<Point2D, 4>& local)
{
    const double cosine = std::cos(pose.yaw);
    const double sine = std::sin(pose.yaw);
    std::array<Point2D, 4> world;
    for (std::size_t i = 0; i < local.size(); ++i) {
        const auto& p = local[i];
        world[i] = {pose.x + (p.x * cosine - p.y * sine),
                    pose.y + (p.x * sine + p.y * cosine)};
        if (!isFinite(world[i].x) || !isFinite(world[i].y)) {
            throw detail::UnrepresentableMotion("world footprint exceeds coordinate range");
        }
    }
    return world;
}

bool samplesRespectMotionLimit(const MotionPrimitive& primitive, long double curvature,
                               const std::array<Point2D, 4>& local, long double radius, double limit,
                               const detail::Checkpoint& check)
{
    const auto& samples = primitive.samples;
    const double step = primitive.arc_length / static_cast<double>(samples.size() - 1);
    const double signed_step = primitive.direction == Direction::Forward ? step : -step;
    auto previous_corners = worldCorners(samples.front(), local);
    for (std::size_t i = 1; i < samples.size(); ++i) {
        if (i % 256 == 0 && check) {
            check();
        }
        const auto& previous = samples[i - 1];
        const auto& current = samples[i];
        if ((previous.x == current.x && previous.y == current.y) ||
            !detail::sameSamplePose(poseAtDistance(previous, curvature, signed_step), current)) {
            return false;
        }
        // Bound every point of the rigid body using the actual returned poses.
        const double translation = std::hypot(current.x - previous.x, current.y - previous.y);
        const double turn = shortestAngleDifference(current.yaw, previous.yaw);
        const long double rotation = 2.0L * std::abs(std::sin(turn / 2.0)) * radius;
        if (translation + rotation > limit) {
            return false;
        }
        // A world-coordinate double can round a corner farther than this rigid transform.
        const auto current_corners = worldCorners(current, local);
        for (std::size_t j = 0; j < local.size(); ++j) {
            if (std::hypot(current_corners[j].x - previous_corners[j].x,
                           current_corners[j].y - previous_corners[j].y) > limit) {
                return false;
            }
        }
        previous_corners = current_corners;
    }
    return true;
}

}  // namespace

Pose2D propagate(const Pose2D& start, Direction direction, double steering_angle,
                 double arc_length, const VehicleModel& vehicle)
{
    const auto curvature = checkedCurvature(start, direction, steering_angle, arc_length, vehicle);
    const double signed_length = direction == Direction::Forward ? arc_length : -arc_length;
    return poseAtDistance(start, curvature, signed_length);
}

bool detail::samplesWithinMotionLimit(const MotionPrimitive& primitive, const VehicleModel& vehicle,
                                      double motion_limit, double margin, const Checkpoint& check)
{
    const auto curvature = checkedCurvature(primitive.samples.front(), primitive.direction,
                                            primitive.steering_angle, primitive.arc_length, vehicle);
    const auto body = footprintExtents(vehicle, margin);
    return samplesRespectMotionLimit(primitive, curvature, body.roundedCorners(), body.radius(),
                                     motion_limit, check);
}

MotionPrimitive samplePrimitive(const Pose2D& start, Direction direction, double steering_angle,
                                double arc_length, const VehicleModel& vehicle,
                                double max_body_point_motion, double safety_margin)
{
    return detail::sampleWithCheck(start, direction, steering_angle, arc_length, vehicle,
                                   max_body_point_motion, safety_margin, {});
}

MotionPrimitive detail::sampleWithCheck(const Pose2D& start, Direction direction, double steering_angle,
                                        double arc_length, const VehicleModel& vehicle,
                                        double max_body_point_motion, double safety_margin,
                                        const Checkpoint& check)
{
    const auto curvature = checkedCurvature(start, direction, steering_angle, arc_length, vehicle);
    if (!isFinite(max_body_point_motion) || max_body_point_motion <= 0.0) {
        throw std::invalid_argument("max_body_point_motion must be finite and positive");
    }
    MotionPrimitive primitive{direction, steering_angle, arc_length, {}};
    // The length/limit lower bound applies even with zero steering and must precede action-local checks.
    if (std::ceil(static_cast<long double>(arc_length) / max_body_point_motion) >=
        primitive.samples.max_size()) {
        throw std::length_error("motion primitive has too many samples");
    }
    if (std::abs(curvature * arc_length) > std::numeric_limits<double>::max()) {
        throw UnrepresentableMotion("heading change exceeds numeric range");
    }
    const auto body = footprintExtents(vehicle, safety_margin);
    const auto radius = body.radius();
    const long double max_arc_step = max_body_point_motion / (1.0 + std::abs(curvature) * radius);
    const long double substeps = std::ceil(arc_length / max_arc_step);
    if (!std::isfinite(substeps) || substeps >= primitive.samples.max_size()) {
        throw UnrepresentableMotion("curvature requires too many samples for this action");
    }
    const auto needed = static_cast<std::size_t>(std::max(2.0L, substeps));
    const auto count = needed + needed % 2;  // Include the exact half-arc pose.
    const auto corners = body.roundedCorners();
    const Pose2D canonical_start{start.x, start.y, normalizeAngle(start.yaw)};
    const double signed_length = direction == Direction::Forward ? arc_length : -arc_length;
    const Pose2D half_pose = poseAtDistance(canonical_start, curvature, signed_length * 0.5);
    const Pose2D end_pose = poseAtDistance(canonical_start, curvature, signed_length);
    constexpr std::size_t max_refinements = 16;
    // Refine both halves if rounded world coordinates violate the limit or outgoing replay.
    for (std::size_t attempt = 0; attempt < max_refinements; ++attempt) {
        if (attempt > 0 && check) {
            check();
        }
        const std::size_t extra = 2 * attempt;
        if (extra >= primitive.samples.max_size() - count) {
            break;
        }
        const std::size_t intervals = count + extra;
        primitive.samples.clear();
        primitive.samples.reserve(std::min<std::size_t>(intervals + 1, 4096));
        primitive.samples.push_back(canonical_start);
        for (std::size_t i = 1; i <= intervals; ++i) {
            if (i % 256 == 0 && check) {
                check();
            }
            const double fraction = static_cast<double>(i) / static_cast<double>(intervals);
            primitive.samples.push_back(poseAtDistance(canonical_start, curvature, signed_length * fraction));
        }
        if (samplesRespectMotionLimit(primitive, curvature, corners, radius, max_body_point_motion, check)) {
            return primitive;
        }

        // Fall back to sequential propagation when root-relative rounding misses adjacent replay by 1 ULP.
        primitive.samples.clear();
        primitive.samples.reserve(std::min<std::size_t>(intervals + 1, 4096));
        primitive.samples.push_back(canonical_start);
        const double step = arc_length / static_cast<double>(intervals);
        const double signed_step = direction == Direction::Forward ? step : -step;
        for (std::size_t i = 1; i < intervals; ++i) {
            if (i % 256 == 0 && check) {
                check();
            }
            primitive.samples.push_back(poseAtDistance(primitive.samples.back(), curvature, signed_step));
        }
        primitive.samples.push_back(end_pose);
        if (sameSamplePose(primitive.samples[intervals / 2], half_pose) &&
            samplesRespectMotionLimit(primitive, curvature, corners, radius, max_body_point_motion, check)) {
            return primitive;
        }
    }
    throw detail::UnrepresentableMotion("world coordinates cannot represent the sampled motion");
}

}  // namespace hybrid_astar
