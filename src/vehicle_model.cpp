#include "hybrid_astar/vehicle_model.hpp"

#include "hybrid_astar/math_utils.hpp"
#include "hybrid_astar/detail/footprint_extents.hpp"
#include "grid_coordinates.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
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

detail::FootprintExtents detail::footprintExtents(const VehicleModel& vehicle, double safety_margin)
{
    if (const auto error = validateVehicleModel(vehicle)) {
        throw std::invalid_argument(*error);
    }
    if (!isFinite(safety_margin) || safety_margin < 0.0) {
        throw std::invalid_argument("safety_margin must be finite and nonnegative");
    }
    // All inputs are binary64. Preserve the residual before rounding each
    // physical extent outwards, even when an overhang is below one wide ULP.
    const auto wheel_and_nose = twoSum(vehicle.wheelbase, vehicle.front_overhang);
    long double front = outward(wheel_and_nose).max;
    if (safety_margin != 0) {
        SumExpansion nose;
        nose.add(wheel_and_nose.error);
        nose.add(wheel_and_nose.value);
        nose.add(safety_margin);
        front = nose.bounds().max;
    }
    const FootprintExtents extents{outward(twoSum(vehicle.rear_overhang, safety_margin)).max,
                                   front, outward(twoSum(0.5L * vehicle.width, safety_margin)).max};
    constexpr auto limit = std::numeric_limits<double>::max();
    if (extents.rear > limit || extents.front > limit || extents.side > limit) {
        throw std::overflow_error("inflated footprint exceeds coordinate range");
    }
    return extents;
}

static double roundExtentUp(long double extent)
{
    const auto rounded = static_cast<double>(extent);
    return rounded < extent ? std::nextafter(rounded, std::numeric_limits<double>::infinity()) : rounded;
}

std::array<Point2D, 4> detail::FootprintExtents::roundedCorners() const
{
    const double x_min = -roundExtentUp(rear), x_max = roundExtentUp(front);
    const double y_max = roundExtentUp(side);
    return {{{x_min, -y_max}, {x_max, -y_max}, {x_max, y_max}, {x_min, y_max}}};
}

long double detail::FootprintExtents::radius() const
{
    return std::hypot(std::max(rear, front), side);
}

std::array<Point2D, 4> localFootprint(const VehicleModel& vehicle, double safety_margin)
{
    return detail::footprintExtents(vehicle, safety_margin).roundedCorners();
}

double footprintRadius(const VehicleModel& vehicle, double safety_margin)
{
    const auto extents = detail::footprintExtents(vehicle, safety_margin);
    const long double longitudinal = std::max(roundExtentUp(extents.rear), roundExtentUp(extents.front));
    const long double lateral = roundExtentUp(extents.side);
    return roundExtentUp(std::hypot(longitudinal, lateral));
}

}  // namespace hybrid_astar
