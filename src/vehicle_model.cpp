#include "hybrid_astar/vehicle_model.hpp"

#include "hybrid_astar/math_utils.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace hybrid_astar {

std::optional<std::string> validateVehicleModel(const VehicleModel& vehicle)
{
    if (!isFinite(vehicle.wheelbase) || vehicle.wheelbase <= 0.0) {
        return "wheelbase must be finite and positive";
    }
    if (!isFinite(vehicle.width) || vehicle.width <= 0.0) {
        return "width must be finite and positive";
    }
    if (!isFinite(vehicle.front_overhang) || vehicle.front_overhang < 0.0) {
        return "front_overhang must be finite and nonnegative";
    }
    if (!isFinite(vehicle.rear_overhang) || vehicle.rear_overhang < 0.0) {
        return "rear_overhang must be finite and nonnegative";
    }
    if (!isFinite(vehicle.max_steering_angle) || vehicle.max_steering_angle <= 0.0 ||
        vehicle.max_steering_angle >= kPi / 2.0) {
        return "max_steering_angle must be finite and in (0, pi/2)";
    }
    return std::nullopt;
}

double minimumTurningRadius(const VehicleModel& vehicle)
{
    if (const auto error = validateVehicleModel(vehicle)) {
        throw std::invalid_argument(*error);
    }
    return vehicle.wheelbase / std::tan(vehicle.max_steering_angle);
}

std::array<Point2D, 4> localFootprint(const VehicleModel& vehicle, double safety_margin)
{
    if (const auto error = validateVehicleModel(vehicle)) {
        throw std::invalid_argument(*error);
    }
    if (!isFinite(safety_margin) || safety_margin < 0.0) {
        throw std::invalid_argument("safety_margin must be finite and nonnegative");
    }
    const double rear = -vehicle.rear_overhang - safety_margin;
    const double front = vehicle.wheelbase + vehicle.front_overhang + safety_margin;
    const double side = vehicle.width / 2.0 + safety_margin;
    if (!isFinite(rear) || !isFinite(front) || !isFinite(side)) {
        throw std::overflow_error("inflated footprint exceeds coordinate range");
    }
    return {{{rear, -side}, {front, -side}, {front, side}, {rear, side}}};
}

double footprintRadius(const VehicleModel& vehicle, double safety_margin)
{
    const auto corners = localFootprint(vehicle, safety_margin);
    return std::hypot(std::max(-corners[0].x, corners[1].x), corners[1].y);
}

}  // namespace hybrid_astar
